// East, north, up. A 24-division local solar day on the Moon spans one
// synodic month. Fix the subsolar latitude for a southern summer example.
export function sunPosition(latitude, hour) {
  const rad = Math.PI / 180;
  const phi = latitude*rad, delta = -1.5*rad, hourAngle = (hour-12)*15*rad;
  const projected = Math.cos(delta)*Math.cos(hourAngle);
  const east = -Math.cos(delta)*Math.sin(hourAngle);
  const north = Math.cos(phi)*Math.sin(delta) - Math.sin(phi)*projected;
  const up = Math.sin(phi)*Math.sin(delta) + Math.cos(phi)*projected;
  return {
    east, north, up,
    elevation: Math.asin(up) / rad,
    azimuth: (Math.atan2(east, north) / rad + 360) % 360,
    // Approximate partial emergence of a 0.53 degree solar disc.
    daylight: Math.max(0, Math.min(1, .5 + Math.asin(up)/(.53*rad)))
  };
}

// The contact grid is intentionally coarse. Reconstruct a continuous surface
// for light transport, interpolating every original height at its exact node.
export function lightGrid(z, n, factor = 4) {
  const width = (n-1)*factor+1;
  function expand(input, rows) {
    const result = new Float32Array(rows*width);
    for (let y=0; y<rows; y++) {
      const start = y*n;
      for (let i=0; i<n-1; i++) {
        const b = input[start+i], c = input[start+i+1];
        const a = i > 0 ? input[start+i-1] : 2*b-c;
        const d = i+2 < n ? input[start+i+2] : 2*c-b;
        for (let j=0; j<factor; j++) {
          const t = j/factor;
          // Separable Catmull-Rom. Transpose each pass for the next axis.
          result[(i*factor+j)*rows+y] = b + .5*t*(c-a +
            t*(2*a-5*b+4*c-d + t*(3*(b-c)+d-a)));
        }
      }
      result[(width-1)*rows+y] = input[start+n-1];
    }
    return result;
  }
  return {z:expand(expand(z, n), width), n:width};
}

// Sweep parallel rays from the Sun. A ray keeps its own highest projected
// point, avoiding the cumulative blur of passing an interpolated shadow from
// cell to cell. Only the terrain and the final receiver lookup interpolate.
export function sunlight(z, n, step, sun, light = new Float32Array(n*n), recordHorizon) {
  if (!sun.daylight) return light.fill(0);
  const flip = Math.abs(sun.north) > Math.abs(sun.east);
  const major = flip ? sun.north : sun.east, minor = flip ? sun.east : sun.north;
  const stride = flip ? n : 1, side = flip ? 1 : n;
  const run = step / Math.abs(major), slope = run*sun.up;
  const ridge = new Float32Array(3*n).fill(-1e6);
  const caster = new Int32Array(3*n);
  for (let line=0; line<n; line++) {
    const base = (major > 0 ? n-1-line : line)*stride;
    const shift = -line*minor/Math.abs(major), whole = Math.floor(shift);
    const f = shift-whole, start = n-whole;
    for (let j=0; j<n; j++) {
      const k = base+j*side, ray = start+j;
      const horizon = ridge[ray]*(1-f) + ridge[ray-1]*f;
      // The Sun has an angular radius of about 0.265 degrees. Widen the
      // penumbra with distance, with a small minimum for subpixel coverage.
      const distance = (line-caster[ray])*run;
      const feather = Math.max(.012, distance*.00463);
      // Undo the projection to get the height in world metres where a
      // receiver clears the rim. Open rays start at the terrain surface.
      const top = Math.max(z[k], horizon-line*slope);
      if (recordHorizon) recordHorizon(k, top, feather);
      const u = Math.max(0, 1+(z[k]-top)/feather);
      light[k] = sun.daylight*u*u*(3-2*u);
    }
    for (let j=0; j<n; j++) {
      const k = base+j*side, ray = start+j;
      const projected = z[k]*(1-f) + z[j+1<n ? k+side : k]*f + line*slope;
      if (projected > ridge[ray]) {
        ridge[ray] = projected;
        caster[ray] = line;
      }
    }
  }
  return light;
}

// Canvas counterpart of the linearly filtered RG texture. Interpolate the
// shadow height and penumbra before testing the height of the visible point.
export function terrainLight({profile, n, half, scale}, x, y, z) {
  const fx = (x+half)*scale, fy = (y+half)*scale;
  if (fx<0 || fy<0 || fx>=n-1 || fy>=n-1) return 1;
  const i = Math.floor(fx), j = Math.floor(fy);
  const u = fx-i, v = fy-j, a = 2*(j*n+i), b = a+2*n;
  const top = (1-v)*((1-u)*profile[a]+u*profile[a+2]) + v*((1-u)*profile[b]+u*profile[b+2]);
  if (z >= top) return 1;
  const feather = (1-v)*((1-u)*profile[a+1]+u*profile[a+3]) + v*((1-u)*profile[b+1]+u*profile[b+3]);
  const t = Math.max(0, 1+(z-top)/feather);
  return t*t*(3-2*t);
}

// Filter *coverage*, independent of the terrain triangulation. A separable
// five-tap kernel resolves a diagonal edge across neighbouring light rays.
// The renderer reconstructs the contour after bilinear sampling.
export function filterShadow(light, n, work, pixels) {
  for (let pass=0; pass<2; pass++) {
    const src = pass ? work : light, dst = pass ? pixels : work;
    const factor = (pass ? 255 : 1)/16;
    for (let y=0; y<n; y++) {
      for (let x=0; x<n; x++) {
        const k = y*n+x;
        const a = src[x>=2 ? k-2 : k-x], b = src[x ? k-1 : k];
        const c = src[x<n-1 ? k+1 : k], d = src[x<n-2 ? k+2 : k+n-1-x];
        dst[x*n+y] = (a+d+4*(b+c)+6*src[k])*factor;
      }
    }
  }
}

// Reduced Hapke radiance factor. Rounded Apollo 17 WAC 566 nm parameters
// serve as an analogue, outside the latitude coverage of the parameter map.
export function regolith(mu0, mu, phaseCos) {
  if (mu0 <= 0 || mu <= 0) return 0;
  const b = .264, c = .070, w = .191;
  const x = 1+b*b, y = 2*b*phaseCos;
  const phase = .5*(1-b*b)*((1+c)/(x-y)**1.5 + (1-c)/(x+y)**1.5);
  const opposition = 2.187/(1+Math.sqrt(Math.max(0, 1-phaseCos)/Math.max(1e-6, 1+phaseCos))/.071);
  const H = v => (1+2*v)/(1+2*v*Math.sqrt(1-w));
  return w/4 * mu0/(mu0+mu) * ((1+opposition)*phase + H(mu0)*H(mu)-1);
}
