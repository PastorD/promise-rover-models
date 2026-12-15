import * as T from 'three';
import { sunPosition, sunlight, regolith } from './solar.js';

// The interior and MuJoCo share samples and triangle diagonals. Join the
// perimeter to successively coarser visual rings without open seams.
function landscape({n, half, low, span, rings}, samples, horizon) {
  const positions = [], triangles = [], border = [];
  const step = 2*half/(n-1);
  const z = Float32Array.from(samples, h => low+span*h);
  for (let j = 0; j < n; j++) {
    for (let i = 0; i < n; i++) {
      const k = j*n+i;
      positions.push(i*step-half, j*step-half, z[k]);
      if (j && i) triangles.push(k-n-1, k-n, k, k-n-1, k, k-1);
    }
  }
  for (let i=0; i<n-1; i++) border.push(i);
  for (let j=0; j<n-1; j++) border.push(j*n+n-1);
  for (let i=n-1; i>0; i--) border.push(n*(n-1)+i);
  for (let j=n-1; j>0; j--) border.push(j*n);
  let previous = border, cursor = 0;
  for (const radius of rings) {
    const row = border.map(k => {
      positions.push(positions[3*k]*radius/half, positions[3*k+1]*radius/half, horizon[cursor++]);
      return positions.length/3-1;
    });
    for (let i = 0; i < row.length; i++) {
      const next = (i+1)%row.length;
      triangles.push(previous[i], row[i], row[next], previous[i], row[next], previous[next]);
    }
    previous = row;
  }
  const g = new T.BufferGeometry();
  g.setAttribute('position', new T.Float32BufferAttribute(positions, 3));
  g.setIndex(triangles);
  g.computeVertexNormals();
  return {geometry:g, z, step};
}

// Shade centimetre-scale roughness with the same solar azimuth. The tiled
// normal detail only modulates the image, never the contact patch or ranges.
function finesMap(slopes) {
  const pixels = new Uint8Array(512*512*4);
  const map = new T.DataTexture(pixels, 512, 512);
  map.wrapS = map.wrapT = T.RepeatWrapping;
  map.magFilter = T.LinearFilter;
  map.minFilter = T.LinearMipmapLinearFilter;
  map.generateMipmaps = true;
  map.anisotropy = 4;
  function shade(sun) {
    for (let i=0; i<pixels.length; i+=4) {
      const dot = slopes[i/2]*sun.east + slopes[i/2+1]*sun.north;
      const light = T.MathUtils.clamp(196 + dot*2.3*sun.daylight, 40, 255);
      pixels[i] = pixels[i+1] = pixels[i+2] = light;
      pixels[i+3] = 255;
    }
    map.needsUpdate = true;
  }
  return {map, shade};
}

// In Canvas mode approximate the rover's shadow with body and mast
// volumes. The WebGL renderer uses the meshes themselves in a shadow pass.
function proxyShade(x, y, z, sun, base) {
  const dx = x-base.x, dy = y-base.y;
  const along = -(dx*sun.east + dy*sun.north);
  if (along < 0) return 1;
  const across = Math.abs(dx*sun.north - dy*sun.east);
  const h = z + along*sun.up - base.z;
  if (across < .13 && h > .38 && h < 1.12) return .24;
  if (across < .94 && h > -.25 && h < .38) return .17;
  return 1;
}

// Compute view-dependent radiance for each camera, including the software
// renderer. Only recompute the more expensive shadow sweep on a Sun change.
function soil(geometry, detail, proxy) {
  const {position, normal} = geometry.attributes;
  const tint = new T.BufferAttribute(new Float32Array(position.count*3), 3);
  geometry.setAttribute('color', tint);
  const uv = new T.BufferAttribute(new Float32Array(position.count*2), 2);
  for (let k=0; k<position.count; k++) uv.setXY(k, position.getX(k)/5.12, position.getY(k)/5.12);
  geometry.setAttribute('uv', uv);
  const mesh = new T.Mesh(geometry, new T.MeshBasicMaterial({map:detail.map, vertexColors:true, toneMapped:false}));
  mesh.castShadow = false;
  mesh.userData.surface = true;
  const grain = Float32Array.from({length:position.count}, (_, i) =>
    .87 + .26 * ((Math.imul(i, 2654435761) >>> 0) / 4294967296));
  function shade(camera, sun, mask) {
    const {east, north, up, daylight} = sun;
    const p = position.array, n = normal.array;
    const view = camera.position;
    for (let i = 0, k = 0; i < position.count; i++, k+=3) {
      const x = view.x-p[k], y = view.y-p[k+1], z = view.z-p[k+2];
      const inv = 1 / Math.sqrt(x*x + y*y + z*z + 1e-9);
      const mu0 = n[k]*east + n[k+1]*north + n[k+2]*up;
      const mu = (n[k]*x + n[k+1]*y + n[k+2]*z)*inv;
      let weight = i < mask.length ? mask[i] : daylight;
      if (proxy && weight) weight *= proxyShade(p[k],p[k+1],p[k+2],sun,proxy);
      const r = weight > 0 ? weight*regolith(mu0, mu, (east*x+north*y+up*z)*inv) : 0;
      // A small display floor keeps shadowed slopes legible at night.
      const value = grain[i] * (.002 + .006*Math.max(0,n[k+2]) + .82*r/(.022+r));
      tint.setXYZ(i, value, value*.985, value*.95);
    }
    tint.needsUpdate = true;
  }
  return {mesh, shade};
}

export function moonWorld(scene, config, samples, horizon, fines, base) {
  const {geometry, z, step} = landscape(config, samples, horizon);
  const detail = finesMap(fines);
  const ground = soil(geometry, detail, scene.lite && base.position);
  scene.show(ground.mesh);
  ground.mesh.castShadow = false;
  if (!scene.lite) {
    const shade = new T.Mesh(geometry, new T.ShadowMaterial({opacity:.87, depthWrite:false}));
    scene.show(shade);
    shade.castShadow = false;
  }
  const rock = new T.BufferGeometry();
  rock.setAttribute('position', new T.Float32BufferAttribute(config.vertices.flat(), 3));
  rock.setIndex(config.faces.flat());
  rock.computeVertexNormals();
  const basalt = new T.MeshStandardMaterial({color:0x726e68, roughness:1, flatShading:true});
  for (const [x,y,h,r,a] of config.rocks) {
    const block = new T.Mesh(rock, basalt);
    block.position.set(x,y,h);
    block.scale.setScalar(r);
    block.rotation.z = a;
    scene.show(block);
    if (scene.lite) {
      // Raise the software horizon at the rock footprints.
      const ix = Math.round((x+config.half)/step), iy = Math.round((y+config.half)/step);
      z[iy*config.n+ix] += r*.64;
    }
  }
  const disc = new T.Mesh(new T.SphereGeometry(6000*Math.tan(.265*Math.PI/180), 16, 12),
                          new T.MeshBasicMaterial({color:0xfff9ee, toneMapped:false}));
  scene.show(disc);
  disc.castShadow = disc.receiveShadow = false;
  let sun, mask;
  scene.onView(camera => ground.shade(camera, sun, mask));
  return hour => {
    sun = sunPosition(config.latitude, hour);
    detail.shade(sun);
    mask = sunlight(z, config.n, step, sun);
    disc.position.set(sun.east, sun.north, sun.up).multiplyScalar(6000);
    disc.visible = sun.daylight > 0;
    scene.illuminate(sun);
    return sun;
  };
}
