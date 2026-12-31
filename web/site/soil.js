// Sparse soil contact model. Each touched 25 cm terrain tile gets
// its own grid of soil columns. Nodes on a seam belong to the tile
// on their east/north side. Positive depth is a rut, negative is a berm.
export const subdivisions = 24;

// Lunar Sourcebook, Table 9.14, in SI (n = 1). See web/README.md for the
// additional numerical assumptions about unloading, damping and tread relief.
export const lunarSoil = {
  exponent:1, kc:1400, kPhi:820000, cohesion:170, friction:Math.tan(35*Math.PI/180),
  shearLength:.018, elastic:3.2e6, damping:10000
};

// Dry sand, NASA/TM-20250006958, Table 1. Use the loose end of the
// published shear displacement range. All presets use the same solver.
export const beachSand = {
  exponent:1.1, kc:990, kPhi:1528430, cohesion:1040, friction:Math.tan(28*Math.PI/180),
  shearLength:.025, elastic:3.2e6, damping:10000
};

// Illustrative loose bed. Transport a fraction of each *new* plastic
// indentation. The remainder represents irreversible pore collapse.
export const looseSand = {
  exponent:1.1, kc:400, kPhi:78000, cohesion:90, friction:Math.tan(31*Math.PI/180),
  shearLength:.021, elastic:3.2e6, damping:5500, transport:.75,
  looseDepth:.035, crestDepth:.035, substrate:1.95e6
};

export function createSoil({n, half, low, span, tileCells=1}, samples) {
  const count = (n-1)/tileCells, cell = 2*half/count, step = cell/subdivisions;
  const stride = subdivisions/tileCells;
  if (!Number.isInteger(stride) || !Number.isInteger(count)) throw Error('Misaligned soil grid');
  const heights = Float64Array.from(samples, h => low+span*h);
  const tiles = new Array(count*count), dirty = new Set();
  const patches = new Array(count*count);
  let observer, properties = lunarSoil, wheels = [];
  const stats = {sinkage:0, rut:0, loaded:0, load:0, moved:0};
  const size = subdivisions*subdivisions;
  let tick = 0, dt, maxRise = 0;

  // One tile covers 1x1 Moon cells or 4x4 playground cells. Use all
  // interior samples for the contact bound, including narrow ripple crests.
  const tops = new Float64Array(count*count).fill(-Infinity);
  for (let j=0; j<count; j++) for (let i=0; i<count; i++) {
    const key = j*count+i, first = (j*n+i)*tileCells;
    for (let v=0; v<=tileCells; v++) for (let u=0; u<=tileCells; u++) {
      tops[key] = Math.max(tops[key], heights[first+v*n+u]);
    }
  }
  // Same SW-NE triangle diagonal as MuJoCo in every base cell.
  function baseHeight(x,y) {
    const i = Math.min(n-2, Math.floor(x/stride)), j = Math.min(n-2, Math.floor(y/stride));
    const u = x-i*stride, v = y-j*stride, k = j*n+i;
    const h = heights[k], east = heights[k+1], north = heights[k+n], ne = heights[k+n+1];
    return h + (u>v ? u*(east-h)+v*(ne-east) : u*(ne-north)+v*(north-h))/stride;
  }

  function tileAt(i, j) {
    const key = j*count+i;
    if (!tiles[key]) {
      // Reuse the undeformed elevation at 500 Hz without allocating a dense
      // fine grid over the entire course. Keep the interpolation in double precision.
      const base = new Float64Array(size);
      for (let v=0; v<subdivisions; v++) for (let u=0; u<subdivisions; u++) {
        base[v*subdivisions+u] = baseHeight(i*subdivisions+u,j*subdivisions+v);
      }
      tiles[key] = {base, depth:new Float32Array(size), last:new Uint32Array(size), top:tops[key],
                    shearX:new Float32Array(size), shearY:new Float32Array(size)};
    }
    return tiles[key];
  }
  function reset(preset = properties) {
    properties = preset;
    observer?.clear();
    tiles.fill(undefined);
    patches.fill(undefined);
    dirty.clear();
    for (const wheel of wheels) wheel.displaced = 0;
    tick = 0;
    maxRise = 0;
    stats.rut = stats.moved = 0;
    begin();
  }

  // Expand the affected coarse cells once per displayed frame or scan.
  // Shared edge vertices read the same soil column even at tile corners.
  function depthAt(x, y) {
    const i = Math.floor(x/subdivisions), j = Math.floor(y/subdivisions);
    if (i<0 || j<0 || i>=count || j>=count) return 0;
    return tiles[j*count+i]?.depth[(y%subdivisions)*subdivisions+x%subdivisions] ?? 0;
  }
  // The renderer uses central differences. Share one padded depth grid
  // across synchronous updates instead of looking up five tiles per vertex.
  const pitch = subdivisions+3, depths = new Float32Array(pitch*pitch);
  function flush() {
    if (!dirty.size) return;
    for (const key of dirty) {
      const i = key%count, j = Math.floor(key/count);
      const patch = patches[key] ??= new Float32Array((subdivisions+1)**2);
      const tile = tiles[key];
      let top = -Infinity;
      for (let v=0; v<=subdivisions; v++) for (let u=0; u<=subdivisions; u++) {
        const k = v*(subdivisions+1)+u, id = v*subdivisions+u;
        let depth;
        if (tile && v<subdivisions && u<subdivisions) {
          depth = tile.depth[id];
          patch[k] = tile.base[id]-depth;
        } else {
          const x = i*subdivisions+u, y = j*subdivisions+v;
          depth = depthAt(x,y);
          patch[k] = baseHeight(x,y)-depth;
        }
        depths[(v+1)*pitch+u+1] = depth;
        top = Math.max(top,patch[k]);
      }
      patch.top = top;
      if (observer) {
        const x = i*subdivisions, y = j*subdivisions, edge = subdivisions+1;
        for (let k=0; k<=subdivisions; k++) {
          depths[k+1] = depthAt(x+k,y-1);
          depths[(pitch-1)*pitch+k+1] = depthAt(x+k,y+edge);
          depths[(k+1)*pitch] = depthAt(x-1,y+k);
          depths[(k+2)*pitch-1] = depthAt(x+edge,y+k);
        }
        observer.update(key, i, j, patch, depths, pitch);
      }
    }
    dirty.clear();
  }
  function begin() {
    tick++;
    stats.sinkage = stats.load = stats.loaded = 0;
  }

  function changed(key, i, j, u, v) {
    dirty.add(key);
    if (!u && i) dirty.add(key-1);
    if (!v && j) dirty.add(key-count);
    if (!u && !v && i && j) dirty.add(key-count-1);
    // Adjacent meshes also use these samples for edge slopes.
    if (u===1 && i && patches[key-1]) dirty.add(key-1);
    if (v===1 && j && patches[key-count]) dirty.add(key-count);
    if (u===subdivisions-1 && i<count-1 && patches[key+1]) dirty.add(key+1);
    if (v===subdivisions-1 && j<count-1 && patches[key+count]) dirty.add(key+count);
    // A vertex at a four-way seam also belongs to the diagonal mesh. Its
    // height can be unchanged while a neighbouring column changes its slope.
    if ((!u && v===1 || !v && u===1) && i && j && patches[key-count-1]) dirty.add(key-count-1);
    if (!u && v===subdivisions-1 && i && j<count-1 && patches[key+count-1]) dirty.add(key+count-1);
    if (!v && u===subdivisions-1 && j && i<count-1 && patches[key-count+1]) dirty.add(key-count+1);
  }

  // Move the unloaded reference surface too. Later wheels can load,
  // compact and move a bank even above the original bed.
  function moveSoil(a,b,amount) {
    const i = Math.floor(a/subdivisions), j = Math.floor(b/subdivisions);
    const u = a%subdivisions, v = b%subdivisions, id = v*subdivisions+u;
    const tile = tileAt(i,j);
    tile.depth[id] -= amount;
    tile.rise ??= new Float32Array(size);
    tile.rise[id] = Math.max(0,-tile.depth[id]);
    // Conservative padding for the static lidar bounds, including slumped banks.
    maxRise = Math.max(maxRise,tile.rise[id]);
    tile.top = Math.max(tile.top,tile.base[id]-tile.depth[id]);
    changed(j*count+i,i,j,u,v);
  }

  // Approximate soil flow by spreading displaced volume over smooth, oriented
  // lobes. Integrate the weights on the actual grid so rotation, clipping and
  // seams cannot create material. Limit unsupported piles to 12 cm.
  function deposit(x,y,fx,fy,along,across,amount) {
    if (amount <= 0) return;
    const dx = Math.hypot(along*fx,across*fy), dy = Math.hypot(along*fy,across*fx);
    const end = count*subdivisions-1;
    const x0 = Math.max(0,Math.ceil((x+half-dx)/step)), x1 = Math.min(end,Math.floor((x+half+dx)/step));
    const y0 = Math.max(0,Math.ceil((y+half-dy)/step)), y1 = Math.min(end,Math.floor((y+half+dy)/step));
    let total = 0;
    for (let pass=0; pass<2; pass++) for (let b=y0; b<=y1; b++) for (let a=x0; a<=x1; a++) {
      const rx = a*step-half-x, ry = b*step-half-y;
      const w = 1-((rx*fx+ry*fy)/along)**2-((ry*fx-rx*fy)/across)**2;
      if (w<=0) continue;
      if (!pass) { total += w*w; continue; }
      const add = Math.min(amount*w*w/total, .12+depthAt(a,b));
      if (add<=0) continue;
      moveSoil(a,b,add);
      stats.moved += add*step*step;
    }
  }

  // Once the tire clears a rut, let over-steep walls slump inward. Sweep
  // short cross sections just behind both shoulders. Pairwise transfers
  // conserve volume, independently of the advance direction and tile seams.
  function settle(x,y,fx,fy,width) {
    const end = count*subdivisions;
    for (const side of [-1,1]) for (let row=0; row<12; row++) {
      let a, b, h = -Infinity;
      for (let k=8; k>=-7; k--) {
        const edge = side*(width/2/step+k);
        const u = Math.round((x+half)/step-row*fx-edge*fy);
        const v = Math.round((y+half)/step-row*fy+edge*fx);
        if (u<0 || v<0 || u>=end || v>=end) break;
        let z = baseHeight(u,v)-depthAt(u,v);
        if (h>z) {
          const excess = h-z-properties.friction*step*Math.hypot(u-a,v-b);
          if (excess>1e-6) {
            moveSoil(a,b,-excess/2);
            moveSoil(u,v,excess/2);
            z += excess/2;
          }
        }
        a = u; b = v; h = z;
      }
    }
  }

  // Integrate a wheel's wrench about its centre of mass. MuJoCo supplies
  // world-frame angular and linear velocities and the rotating wheel frame.
  function contact(x, y, z, rotation, k, velocity, wheel, wrench, offset) {
    const {r:radius,width} = wheel;
    const {exponent, kc, kPhi, cohesion, friction, shearLength, elastic, damping} = properties;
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
      const key = j*count+i, top = (tiles[key]?.top ?? tops[key])-z;
      if (top < -radius*c - Math.abs(s)*width/2) continue;
      let tile = tiles[key];
      const left = i*cell-half-x, bottom = j*cell-half-y;
      // Only a chord of the wheel can reach this tile. Even at the lower
      // edge of a cambered tread, rz = s*side - c*down must be below top.
      const minDown = Math.max(0,(-top-Math.abs(s)*width/2)/c);
      const chord = Math.sqrt(Math.max(0,radius*radius-minDown*minDown))+1e-8;
      const spanX = Math.abs(fx)*chord + Math.abs(lx)*reach;
      const spanY = Math.abs(fy)*chord + Math.abs(ly)*reach;
      const x0 = Math.max(0,Math.ceil((-spanX-left)/step));
      const x1 = Math.min(subdivisions-1,Math.floor((spanX-left)/step));
      const y0 = Math.max(0,Math.ceil((-spanY-bottom)/step));
      const y1 = Math.min(subdivisions-1,Math.floor((spanY-bottom)/step));
      for (let v=y0; v<=y1; v++) {
        const ry = bottom+v*step;
        for (let u=x0; u<=x1; u++) {
          const rx = left+u*step;
          const a = rx*fx+ry*fy;
          if (Math.abs(a) >= radius || Math.abs(a) > chord) continue;
          const b = rx*lx+ry*ly;
          const down = Math.sqrt(radius*radius-a*a);
          const side = (b-s*down)/c;
          const rz = (b*s-down)/c;
          if (Math.abs(side) >= width/2 || rz >= top) continue;
          const id = v*subdivisions+u;
          const rise = tile?.rise?.[id] ?? 0;
          const ground = tile ? tile.base[id]+rise : baseHeight(i*subdivisions+u,j*subdivisions+v);
          const depth = ground-z-rz;
          // Grouser relief can only reduce penetration. Skip the angular
          // profile entirely for unloaded columns in an existing track.
          const old = tile ? tile.depth[id]+rise : 0;
          if (depth <= old) continue;
          // Approximate the 48 curved grousers with a shallow periodic
          // envelope. Wheel phase, including slip, determines the spacing.
          const across = 2*side/width;
          const angle = 48*(phase+Math.atan2(a,down))+.65*Math.sin(4*across);
          const gap = .002*(1-Math.cos(angle))+.006*across**8;
          const penetration = depth-gap;
          if (penetration <= old) continue;
          tile ??= tileAt(i,j);

          // Elastic unloading/reloading up to the Bekker yield envelope.
          // Only exceeding the historical load can deepen the permanent rut.
          let yieldStress = stiffness*(exponent === 1 ? penetration : penetration**exponent);
          // The playground's loose cover is deeper on raised features. The
          // firmer bed stays level under small ripples so wheels cut through
          // the crests. Freshly deposited ridges also add to the cover.
          if (properties.substrate) {
            const cover = properties.looseDepth+Math.min(properties.crestDepth,Math.max(0,ground-rise));
            yieldStress += properties.substrate*Math.max(0,penetration-rise-cover);
          }
          const pressure = Math.min(yieldStress, elastic*(penetration-old));
          const plastic = penetration-yieldStress/elastic;
          if (plastic > old+1e-7) {
            tile.depth[id] = plastic-rise;
            stats.rut = Math.max(stats.rut,plastic-rise);
            if (properties.transport) wheel.displaced += plastic-old;
            changed(key,i,j,u,v);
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
    // Batch ten 2 ms steps, independent of the camera frame rate. The
    // leading wedge changes ends in reverse. A stationary wheel only
    // displaces its initial indentation out to the two shoulders.
    if (properties.transport && tick%10===0) {
      const volume = wheel.displaced*properties.transport;
      const speed = vx*fx+vy*fy;
      const leading = volume*.4*Math.min(1,Math.abs(speed)/.25);
      const front = Math.sign(speed)*radius*.84;
      deposit(x+fx*front,y+fy*front,fx,fy,.105,width*.65,leading);
      for (const b of [-1,1]) {
        const edge = b*(width/2+.105);
        deposit(x+lx*edge,y+ly*edge,fx,fy,radius,.115,(volume-leading)/2);
      }
      if (Z>0 && Math.abs(speed)>.025) {
        const sign = Math.sign(speed);
        settle(x-sign*fx*radius,y-sign*fy*radius,sign*fx,sign*fy,width);
      }
      wheel.displaced = 0;
    }
    if (Z > 0) stats.loaded++;
    stats.load += Z;
    wrench[offset] = X; wrench[offset+1] = Y; wrench[offset+2] = Z;
    wrench[offset+3] = Mx; wrench[offset+4] = My; wrench[offset+5] = Mz;
  }

  function bind(mj, model, data, id, hubs) {
    dt = model.opt.timestep;
    const ground = id(mj.mjtObj.mjOBJ_GEOM, 'ground');
    wheels = hubs;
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
      for (const wheel of wheels) {
        const {body} = wheel;
        mj.mj_objectVelocity(model,data,mj.mjtObj.mjOBJ_BODY.value,body,velocity,0);
        contact(p[3*body], p[3*body+1], p[3*body+2], rotation,9*body,velocity.GetView(),wheel,wrench,6*body);
      }
    }
    enable(true);
    return {enable, apply, dispose:() => velocity.delete()};
  }
  return {bind, reset, stats, patches, flush, step, depthAt, get maxRise() { return maxRise; },
          observe(listener) { observer = listener; }};
}
