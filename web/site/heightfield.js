// MuJoCo's regular grid uses a SW-to-NE diagonal in each cell. A 2D DDA
// visits only cells crossed by the ray, in order, stopping at the first hit.
// Both indices increase from the southwest corner, just as in mjModel.
export function terrainRay({n, half, low, span}, samples) {
  const scale = (n-1) / (2*half);
  const z = Float64Array.from(samples, h => low + span*h);
  return (origin, directions, offset, limit) => {
    const u = (origin[0]+half)*scale, v = (origin[1]+half)*scale;
    const x = directions[offset]*scale, y = directions[offset+1]*scale, dz = directions[offset+2];
    const sx = Math.sign(x), sy = Math.sign(y);
    const dx = x ? 1/Math.abs(x) : Infinity, dy = y ? 1/Math.abs(y) : Infinity;
    let i = Math.floor(u), j = Math.floor(v), enter = 0;
    let tx = x ? (i + (x > 0) - u)/x : Infinity;
    let ty = y ? (j + (y > 0) - v)/y : Infinity;
    while (enter < limit && i >= 0 && i < n-1 && j >= 0 && j < n-1) {
      const k = j*n+i, exit = Math.min(tx, ty, limit);
      const h = z[k], base = h - origin[2];
      const a = z[k+1]-h, b = z[k+n+1]-z[k+1];
      const c = z[k+n+1]-z[k+n], d = z[k+n]-h;
      const p = (base + a*(u-i) + b*(v-j)) / (dz-a*x-b*y);
      const q = (base + c*(u-i) + d*(v-j)) / (dz-c*x-d*y);
      const diag = (u-i)-(v-j);
      const first = p >= enter-1e-8 && p <= exit+1e-8 && diag+p*(x-y) >= -1e-8;
      const second = q >= enter-1e-8 && q <= exit+1e-8 && diag+q*(x-y) <= 1e-8;
      if (first || second) return Math.min(first ? p : Infinity, second ? q : Infinity);
      enter = exit;
      if (tx < ty) { i += sx; tx += dx; }
      else { j += sy; ty += dy; }
    }
    return Infinity;
  };
}
