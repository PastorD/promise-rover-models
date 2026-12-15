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

// Project the up-sun horizon across the height field in one pass. Interpolate
// between two upstream samples along the minor axis of the solar direction.
export function sunlight(z, n, step, sun) {
  const light = new Float32Array(n*n);
  if (!sun.daylight) return light;
  const flip = Math.abs(sun.north) > Math.abs(sun.east);
  const major = flip ? sun.north : sun.east, minor = flip ? sun.east : sun.north;
  const stride = flip ? n : 1, side = flip ? 1 : n;
  const mix = Math.abs(minor/major), slope = step*sun.up/Math.abs(major);
  const skyline = new Float32Array(z.length);
  for (let line = 0; line < n; line++) {
    const base = (major > 0 ? n-1-line : line) * stride;
    for (let j = 0; j < n; j++) {
      const k = base+j*side;
      const previous = k + Math.sign(major)*stride;
      const adjacent = previous + (j+Math.sign(minor) < 0 || j+Math.sign(minor) >= n ? 0 : Math.sign(minor)*side);
      const horizon = line ? skyline[previous]*(1-mix) + skyline[adjacent]*mix - slope : -Infinity;
      skyline[k] = Math.max(z[k], horizon);
      light[k] = sun.daylight * Math.max(0, Math.min(1, 1 + (z[k]-horizon)/.024));
    }
  }
  return light;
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
