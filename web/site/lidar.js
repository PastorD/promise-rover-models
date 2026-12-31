// Same ray groups as scripts/mujoco_sensors.py. Only the world is visible
// to the scanner. The physical rover collision proxies are in group 3.
export function worldGroups(fieldRay) {
  // The terrain is in group 4. Test it separately when using grid traversal.
  return [1, 1, 1, 0, fieldRay ? 0 : 1, 0];
}

// Project conservative bounds into the two angular coordinates of the
// forward-facing OS1 aperture. A bin can admit extra rays, never remove a
// possible obstacle hit. MuJoCo still resolves the exact mesh intersections.
function obstacleMask(model, groups, rays, ground) {
  const side = 128, mask = new Uint8Array(side*side);
  const bin = (lateral,forward) => Math.max(0, Math.min(side-1,
    Math.floor((Math.atan2(lateral,forward)/Math.PI+.5)*side)));
  const bins = new Uint16Array(rays.length/3);
  for (let i=0; i<bins.length; i++) {
    const k = 3*i;
    if (rays[k]<=0) return null; // A wider sensor needs the full native path.
    bins[i] = bin(rays[k+1],rays[k]) + side*bin(rays[k+2],rays[k]);
  }
  const boxes = [], low = new Float64Array(3), high = new Float64Array(3);
  for (let g=0; g<model.ngeom; g++) {
    if (g===ground || !groups[model.geom_group[g]]) continue;
    if (!(model.geom_rbound[g]>0)) return null;
    boxes.push({g, box:model.geom_aabb.slice(6*g,6*g+6)});
  }
  return {
    bins, mask,
    update(data, origin, R) {
      mask.fill(0);
      // Reproject on every scan, including any stones moved by the wheels.
      const p = data.geom_xpos, M = data.geom_xmat;
      for (const {g,box} of boxes) {
        const k = 9*g, dx = p[3*g]-origin[0], dy = p[3*g+1]-origin[1], dz = p[3*g+2]-origin[2];
        // Each row of RᵀM transforms the box centre and projects its three
        // half-extents onto one sensor axis. Round outwards by a micrometre.
        for (let j=0; j<3; j++) {
          const x = R[j], y = R[j+3], z = R[j+6];
          const a = x*M[k]+y*M[k+3]+z*M[k+6];
          const b = x*M[k+1]+y*M[k+4]+z*M[k+7];
          const c = x*M[k+2]+y*M[k+5]+z*M[k+8];
          const center = x*dx+y*dy+z*dz + a*box[0]+b*box[1]+c*box[2];
          const radius = Math.abs(a)*box[3]+Math.abs(b)*box[4]+Math.abs(c)*box[5]+1e-6;
          low[j] = center-radius;
          high[j] = center+radius;
        }
        const near = Math.max(0,low[0]), far = high[0];
        if (far<=0) continue;
        // A negative lower angle is most extreme at the near face. A
        // positive lower angle is smallest at the far face, and vice versa.
        const lo = bin(low[1],low[1]<0 ? near : far), hi = bin(high[1],high[1]>0 ? near : far);
        const bottom = bin(low[2],low[2]<0 ? near : far), top = bin(high[2],high[2]>0 ? near : far);
        for (let j=bottom; j<=top; j++) mask.fill(1, j*side+lo, j*side+hi+1);
      }
    }
  };
}

export function createScanner(mj, model, data, site, ground, config, rays, fieldRay) {
  const count = rays.length / 3;
  const groups = worldGroups(fieldRay);
  const directions = new Float64Array(rays.length);
  // Keep the native path for arbitrary ground types and tilted planes.
  // The ramp and bridge use a world-fixed, bounded horizontal floor.
  const floor = model.geom_type[ground] === mj.mjtGeom.mjGEOM_PLANE.value &&
    model.geom_bodyid[ground] === 0 && model.geom_quat[4*ground] === 1;
  const halfX = model.geom_size[3*ground] || Infinity, halfY = model.geom_size[3*ground+1] || Infinity;
  const filter = (fieldRay || floor) ? obstacleMask(model, groups, rays, ground) : null;
  const candidates = filter ? new Float64Array(rays.length) : directions;
  let ids = new mj.IntBuffer(count), ranges = new mj.DoubleBuffer(count);
  const body = model.site_bodyid[site];
  const points = new Float32Array(rays.length);
  const hits = new Uint8Array(count);
  let nextScan = 0;
  return {
    update(force = false) {
      if (!force && data.time + 1e-9 < nextScan) return null;
      mj.mj_fwdPosition(model, data);
      const origin = data.site_xpos.slice(site*3, site*3+3);
      const R = data.site_xmat.subarray(site*9, site*9+9);
      filter?.update(data, origin, R);
      let n = 0;
      for (let i = 0; i < rays.length; i += 3) {
        const x = rays[i], y = rays[i+1], z = rays[i+2];
        directions[i]   = R[0]*x + R[1]*y + R[2]*z;
        directions[i+1] = R[3]*x + R[4]*y + R[5]*z;
        directions[i+2] = R[6]*x + R[7]*y + R[8]*z;
        if (filter && filter.mask[filter.bins[i/3]]) {
          candidates[n++] = directions[i];
          candidates[n++] = directions[i+1];
          candidates[n++] = directions[i+2];
        }
      }
      const batch = filter ? candidates.subarray(0,n) : directions;
      // The WASM wrapper requires exact output sizes, even for a shorter scan.
      if (batch.length && batch.length/3 !== ids.GetElementCount()) {
        ids.delete();
        ranges.delete();
        ids = new mj.IntBuffer(batch.length/3);
        ranges = new mj.DoubleBuffer(batch.length/3);
      }
      if (batch.length) {
        mj.mj_multiRay(model, data, origin, batch, groups, true, body,
                       ids, ranges, null, batch.length/3, config.max_range_m);
      }
      const distance = ranges.GetView(), geoms = ids.GetView();
      const plane = floor && data.geom_xpos.subarray(3*ground,3*ground+3);
      let size = 0, index = 0;
      for (let i = 0; i < count; i++) {
        const tested = !filter || filter.mask[filter.bins[i]];
        let d = tested ? distance[index] : -1, obstacle = tested && geoms[index] !== ground;
        if (tested) index++;
        else if (floor && directions[3*i+2]<0) {
          d = (plane[2]-origin[2])/directions[3*i+2];
          if (Math.abs(origin[0]-plane[0]+directions[3*i]*d)>halfX ||
              Math.abs(origin[1]-plane[1]+directions[3*i+1]*d)>halfY) continue;
        }
        if (fieldRay) {
          const soil = fieldRay(origin, directions, i*3, d >= 0 ? d : config.max_range_m);
          if (Number.isFinite(soil) && (d < 0 || soil < d)) {
            d = soil;
            obstacle = false;
          }
        }
        if (!(d >= config.min_range_m && d <= config.max_range_m)) continue;
        for (let axis = 0; axis < 3; axis++) {
          points[3*size+axis] = origin[axis] + directions[3*i+axis]*d;
        }
        hits[size++] = obstacle;
      }
      // Align with the simulation clock even when the renderer skips a frame.
      const tick = Math.floor((data.time + 1e-9) * config.rate_hz);
      nextScan = (tick + 1) / config.rate_hz;
      return {points, hits, size};
    },
    dispose() { ids.delete(); ranges.delete(); }
  };
}
