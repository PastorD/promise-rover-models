// Sparse soil contact model for the Moon course. Each touched 25 cm terrain
// cell gets its own grid of soil columns. Nodes on a seam belong to the tile
// on their east/north side. Depth is positive down from the virgin surface.
export const subdivisions = 24;

// Lunar Sourcebook, Table 9.14, in SI (n = 1). See web/README.md for the
// additional numerical assumptions about unloading, damping and tread relief.
export const lunarSoil = {
  kc:1400, kPhi:820000, cohesion:170, friction:Math.tan(35*Math.PI/180),
  shearLength:.018, elastic:3.2e6, damping:10000
};

// Use the same SW-NE triangle diagonal as MuJoCo for contact and rendering.
function baseHeight(h, east, north, ne, u, v) {
  return h + (u>v ? u*(east-h)+v*(ne-east) : u*(ne-north)+v*(north-h))/subdivisions;
}

export function createSoil({n, half, low, span}, samples) {
  const count = n-1, cell = 2*half/count, step = cell/subdivisions;
  const heights = Float64Array.from(samples, h => low+span*h);
  const tiles = new Array(count*count), dirty = new Set();
  const patches = new Array(count*count);
  let observer;
  const stats = {sinkage:0, rut:0, loaded:0, load:0};
  const size = subdivisions*subdivisions;
  let tick = 0, dt;

  function tileAt(i, j) {
    const key = j*count+i;
    if (!tiles[key]) {
      tiles[key] = {depth:new Float32Array(size), last:new Uint32Array(size),
                    shearX:new Float32Array(size), shearY:new Float32Array(size)};
    }
    return tiles[key];
  }
  function reset() {
    observer?.clear();
    tiles.fill(undefined);
    patches.fill(undefined);
    dirty.clear();
    tick = 0;
    stats.rut = 0;
    begin();
  }

  // Expand the affected coarse cells once per displayed frame or scan.
  // Shared edge vertices read the same soil column even at tile corners.
  function depthAt(x, y) {
    const i = Math.floor(x/subdivisions), j = Math.floor(y/subdivisions);
    if (i<0 || j<0 || i>=count || j>=count) return 0;
    return tiles[j*count+i]?.depth[(y%subdivisions)*subdivisions+x%subdivisions] ?? 0;
  }
  function flush() {
    if (!dirty.size) return;
    for (const key of dirty) {
      const i = key%count, j = Math.floor(key/count), k = j*n+i;
      const h = heights[k], east = heights[k+1], north = heights[k+n], ne = heights[k+n+1];
      const patch = patches[key] ??= new Float32Array((subdivisions+1)**2);
      for (let v=0; v<=subdivisions; v++) for (let u=0; u<=subdivisions; u++) {
        const base = baseHeight(h,east,north,ne,u,v);
        patch[v*(subdivisions+1)+u] = base-depthAt(i*subdivisions+u,j*subdivisions+v);
      }
      observer?.update(key, i, j, patch);
    }
    dirty.clear();
  }
  function begin() {
    tick++;
    stats.sinkage = stats.load = stats.loaded = 0;
  }

  // Integrate a wheel's wrench about its centre of mass. MuJoCo supplies
  // world-frame angular and linear velocities and the rotating wheel frame.
  function contact(x, y, z, rotation, k, velocity, radius, width, wrench, offset) {
    const {kc, kPhi, cohesion, friction, shearLength, elastic, damping} = lunarSoil;
    const stiffness = kc/width+kPhi;
    const [wx,wy,wz,vx,vy,vz] = velocity;
    // Local +Y is the axle. Project it onto the horizontal, preserving
    // camber in the lower cylinder intersections and in the force normals.
    const s = rotation[k+7], c = Math.hypot(rotation[k+1],rotation[k+4]);
    if (c < .01) {
      wrench.fill(0,offset,offset+6);
      return;
    }
    const lx = rotation[k+1]/c, ly = rotation[k+4]/c;
    const fx = ly, fy = -lx;
    const phase = Math.atan2(-rotation[k+6],rotation[k+8]);
    const reach = width*.5*c+radius*Math.abs(s);
    const dx = Math.abs(fx)*radius + Math.abs(lx)*reach;
    const dy = Math.abs(fy)*radius + Math.abs(ly)*reach;
    const i0 = Math.max(0,Math.floor((x+half-dx)/cell));
    const i1 = Math.min(count-1,Math.floor((x+half+dx)/cell));
    const j0 = Math.max(0,Math.floor((y+half-dy)/cell));
    const j1 = Math.min(count-1,Math.floor((y+half+dy)/cell));
    let X=0, Y=0, Z=0, Mx=0, My=0, Mz=0;
    for (let j=j0; j<=j1; j++) for (let i=i0; i<=i1; i++) {
      const index = j*n+i, h = heights[index];
      const east = heights[index+1], north = heights[index+n], ne = heights[index+n+1];
      const top = Math.max(h,east,north,ne)-z;
      if (top < -radius*c - Math.abs(s)*width/2) continue;
      const key = j*count+i;
      let tile = tiles[key];
      const left = i*cell-half-x, bottom = j*cell-half-y;
      const x0 = Math.max(0,Math.ceil((-dx-left)/step));
      const x1 = Math.min(subdivisions-1,Math.floor((dx-left)/step));
      const y0 = Math.max(0,Math.ceil((-dy-bottom)/step));
      const y1 = Math.min(subdivisions-1,Math.floor((dy-bottom)/step));
      for (let v=y0; v<=y1; v++) {
        const ry = bottom+v*step;
        for (let u=x0; u<=x1; u++) {
          const rx = left+u*step;
          const a = rx*fx+ry*fy;
          if (Math.abs(a) >= radius) continue;
          const b = rx*lx+ry*ly;
          const down = Math.sqrt(radius*radius-a*a);
          const side = (b-s*down)/c;
          const rz = (b*s-down)/c;
          if (Math.abs(side) >= width/2 || rz >= top) continue;
          const ground = baseHeight(h,east,north,ne,u,v);
          const depth = ground-z-rz;
          if (depth <= 0) continue;
          // Approximate the 48 curved grousers with a shallow periodic
          // envelope. Wheel phase, including slip, determines the spacing.
          const across = 2*side/width;
          const angle = 48*(phase+Math.atan2(a,down))+.65*Math.sin(4*across);
          const gap = .002*(1-Math.cos(angle))+.006*across**8;
          const penetration = depth-gap;
          if (penetration <= 0) continue;
          tile ??= tileAt(i,j);
          const id = v*subdivisions+u;
          const old = tile.depth[id];
          if (penetration <= old) continue;

          // Elastic unloading/reloading up to the Bekker yield envelope.
          // Only exceeding the historical load can deepen the permanent rut.
          const yieldStress = stiffness*penetration;
          const pressure = Math.min(yieldStress, elastic*(penetration-old));
          const plastic = penetration-yieldStress/elastic;
          if (plastic > old+1e-7) {
            tile.depth[id] = plastic;
            stats.rut = Math.max(stats.rut,plastic);
            dirty.add(key);
            if (!u && i) dirty.add(key-1);
            if (!v && j) dirty.add(key-count);
            if (!u && !v && i && j) dirty.add(key-count-1);
            // Adjacent meshes also use these samples for edge slopes.
            if (u===1 && i && patches[key-1]) dirty.add(key-1);
            if (v===1 && j && patches[key-count]) dirty.add(key-count);
            if (u===subdivisions-1 && i<count-1 && patches[key+1]) dirty.add(key+1);
            if (v===subdivisions-1 && j<count-1 && patches[key+count]) dirty.add(key+count);
          }

          const nx = (-a*fx-s*down*lx)/radius, ny = (-a*fy-s*down*ly)/radius;
          const nz = c*down/radius;
          const px = vx+wy*rz-wz*ry, py = vy+wz*rx-wx*rz, pz = vz+wx*ry-wy*rx;
          const normalSpeed = px*nx+py*ny+pz*nz;
          const stress = Math.max(0,pressure-damping*normalSpeed);
          if (!stress) continue;
          // Janosi-Hanamoto shear builds only during continuous contact.
          // Store two tangential displacement components in the world frame.
          const touching = tile.last[id] === tick-1;
          const jx = (touching ? tile.shearX[id] : 0) + (px-nx*normalSpeed)*dt;
          const jy = (touching ? tile.shearY[id] : 0) + (py-ny*normalSpeed)*dt;
          const jz = -(nx*jx+ny*jy)/Math.max(.2,nz);
          const slip = Math.sqrt(jx*jx+jy*jy+jz*jz);
          const clip = Math.min(1,4*shearLength/(slip+1e-12));
          tile.shearX[id] = jx*clip;
          tile.shearY[id] = jy*clip;
          tile.last[id] = tick;
          const shear = (cohesion+stress*friction)*(-Math.expm1(-slip/shearLength))/(slip+1e-12);
          const area = step*step/Math.max(.2,nz);
          const ax = (stress*nx-shear*jx)*area, ay = (stress*ny-shear*jy)*area;
          const az = (stress*nz-shear*jz)*area;
          X += ax; Y += ay; Z += az;
          Mx += ry*az-rz*ay; My += rz*ax-rx*az; Mz += rx*ay-ry*ax;
          stats.sinkage = Math.max(stats.sinkage,penetration);
        }
      }
    }
    if (Z > 0) stats.loaded++;
    stats.load += Z;
    wrench[offset] = X; wrench[offset+1] = Y; wrench[offset+2] = Z;
    wrench[offset+3] = Mx; wrench[offset+4] = My; wrench[offset+5] = Mz;
  }

  function bind(mj, model, data, id) {
    dt = model.opt.timestep;
    const geom = name => id(mj.mjtObj.mjOBJ_GEOM, name);
    const ground = geom('ground');
    const wheels = [];
    for (const end of ['front','middle','rear']) for (const side of ['left','right']) {
      const g = geom(end+'_'+side+'_wheel_collision_0');
      wheels.push({g, body:model.geom_bodyid[g], r:model.geom_size[3*g], width:2*model.geom_size[3*g+1]});
    }
    const velocity = new mj.DoubleBuffer(6);
    function enable(on) {
      // Only wheel/ground is replaced. Keep all rock and chassis contacts.
      model.geom_contype[ground] = on ? 0 : 1;
      for (const {g} of wheels) {
        model.geom_contype[g] = on ? 2 : 1;
        model.geom_conaffinity[g] = on ? 3 : 1;
      }
    }
    function apply() {
      begin();
      const p = data.xipos, rotation = data.xmat, wrench = data.xfrc_applied;
      for (const {body,r,width} of wheels) {
        mj.mj_objectVelocity(model,data,mj.mjtObj.mjOBJ_BODY.value,body,velocity,0);
        contact(p[3*body], p[3*body+1], p[3*body+2], rotation,9*body,velocity.GetView(),r,width,wrench,6*body);
      }
    }
    enable(true);
    return {enable, apply, dispose:() => velocity.delete()};
  }
  return {bind, reset, stats, patches, flush, step, depthAt,
          observe(listener) { observer = listener; }};
}
