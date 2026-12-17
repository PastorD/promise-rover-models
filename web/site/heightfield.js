import { subdivisions } from './soil.js';

// MuJoCo's regular grid uses a SW-to-NE diagonal in each cell. A 2D DDA
// visits only cells crossed by the ray, in order, stopping at the first hit.
// Both indices increase from the southwest corner, just as in mjModel.
export function terrainRay({n, half, low, span, tileCells=1}, samples, soil) {
  const scale = (n-1) / (2*half);
  const z = Float64Array.from(samples, h => low + span*h);
  return (origin, directions, offset, limit) => {
    if (Math.abs(origin[0]) > half || Math.abs(origin[1]) > half) return Infinity;
    soil?.flush();
    return trace(z, n, (origin[0]+half)*scale, (origin[1]+half)*scale, origin[2],
                 directions[offset]*scale, directions[offset+1]*scale, directions[offset+2],
                 0, limit, soil?.patches, tileCells);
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
      // Ruts only lower the surface. Skip the fine traversal high above it.
      if (height+dz*(dz<0 ? exit : enter) <= Math.max(h,z[k+1],z[k+n],z[k+n+1])+1e-6) {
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
