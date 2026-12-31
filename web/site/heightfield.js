import { subdivisions } from './soil.js';

// MuJoCo's regular grid uses a SW-to-NE diagonal in each cell. A 2D DDA
// visits only cells crossed by the ray, in order, stopping at the first hit.
// Both indices increase from the southwest corner, just as in mjModel.
export function terrainRay({n, half, low, span, tileCells=1}, samples, soil) {
  const scale = (n-1) / (2*half);
  const z = Float64Array.from(samples, h => low + span*h);
  // Skip the empty prefix of a ray in blocks. Include the shared east and
  // north edges: either triangle in a cell can reach any of its four corners.
  const block = 8, side = Math.ceil((n-1)/block);
  const tops = new Float64Array(side*side).fill(-Infinity);
  for (let j=0; j<n-1; j++) for (let i=0; i<n-1; i++) {
    const b = Math.floor(j/block)*side+Math.floor(i/block), k = j*n+i;
    tops[b] = Math.max(tops[b], z[k], z[k+1], z[k+n], z[k+n+1]);
  }
  return (origin, directions, offset, limit) => {
    if (Math.abs(origin[0]) > half || Math.abs(origin[1]) > half) return Infinity;
    soil?.flush();
    const u = (origin[0]+half)*scale, v = (origin[1]+half)*scale;
    const x = directions[offset]*scale, y = directions[offset+1]*scale, dz = directions[offset+2];
    const height = origin[2], rise = soil?.maxRise ?? 0;
    let i = Math.min(side-1, Math.floor(u/block)), j = Math.min(side-1, Math.floor(v/block));
    const sx = Math.sign(x), sy = Math.sign(y);
    const dx = block/Math.abs(x), dy = block/Math.abs(y);
    let tx = x ? ((i+(x>0))*block-u)/x : Infinity;
    let ty = y ? ((j+(y>0))*block-v)/y : Infinity;
    let enter = 0;
    while (enter < limit && i>=0 && i<side && j>=0 && j<side) {
      const exit = Math.min(tx,ty,limit);
      if (height + dz*(dz<0 ? exit : enter) <= tops[j*side+i]+rise+1e-6) {
        // Back up across the boundary by more than the triangle tolerance.
        return trace(z, n, u, v, height, x, y, dz, Math.max(0,enter-1e-7), limit,
                     soil?.patches, tileCells);
      }
      enter = exit;
      if (tx < ty) { i += sx; tx += dx; }
      else { j += sy; ty += dy; }
    }
    return Infinity;
  };
}

function trace(z, n, u, v, height, x, y, dz, enter, limit, patches, cells=1) {
  const sx = Math.sign(x), sy = Math.sign(y);
  const dx = x ? 1/Math.abs(x) : Infinity, dy = y ? 1/Math.abs(y) : Infinity;
  // A ray entering a refined tile from the right or top starts at n-1.
  let i = Math.max(0, Math.min(n-2, Math.floor(u+x*enter)));
  let j = Math.max(0, Math.min(n-2, Math.floor(v+y*enter)));
  let tx = x ? (i + (x > 0) - u)/x : Infinity;
  let ty = y ? (j + (y > 0) - v)/y : Infinity;
  while (enter < limit && i >= 0 && i < n-1 && j >= 0 && j < n-1) {
    const k = j*n+i, exit = Math.min(tx, ty, limit);
    const h = z[k], base = h - height;
    const tile = patches?.[Math.floor(j/cells)*((n-1)/cells)+Math.floor(i/cells)];
    if (tile) {
      // Bulldozed soil can rise above the original height field.
      if (height+dz*(dz<0 ? exit : enter) <= tile.top+1e-6) {
        const m = subdivisions/cells;
        const d = trace(tile, subdivisions+1, (u-i+i%cells)*m, (v-j+j%cells)*m,
                        height, x*m, y*m, dz, enter, exit);
        if (Number.isFinite(d)) return d;
      }
    } else {
      const a = z[k+1]-h, b = z[k+n+1]-z[k+1];
      const c = z[k+n+1]-z[k+n], d = z[k+n]-h;
      const p = (base + a*(u-i) + b*(v-j)) / (dz-a*x-b*y);
      const q = (base + c*(u-i) + d*(v-j)) / (dz-c*x-d*y);
      const diag = (u-i)-(v-j);
      const first = p >= enter-1e-8 && p <= exit+1e-8 && diag+p*(x-y) >= -1e-8;
      const second = q >= enter-1e-8 && q <= exit+1e-8 && diag+q*(x-y) <= 1e-8;
      if (first || second) return Math.min(first ? p : Infinity, second ? q : Infinity);
    }
    enter = exit;
    if (tx < ty) { i += sx; tx += dx; }
    else { j += sy; ty += dy; }
  }
  return Infinity;
}
