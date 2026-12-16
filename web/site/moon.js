import * as T from 'three';
import { rockField } from './rocks.js';
import { frontLights, lampShader } from './lamps.js';
import { trackSurface } from './tracks.js';
import { sunPosition, sunlight, lightGrid, filterShadow, regolith } from './solar.js';

// The interior and MuJoCo share samples and triangle diagonals. Join the
// perimeter to successively coarser visual rings without open seams.
function landscape({n, half, low, span, rings, ringSide}, samples, horizon) {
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
  const stride = (n-1)/ringSide;
  const rim = border.filter((_, i) => i%stride === 0);
  if (!Number.isInteger(stride) || horizon.length !== rings.length*rim.length) {
    throw new Error('Invalid lunar horizon dimensions');
  }
  let previous = border, cursor = 0;
  for (const radius of rings) {
    const row = rim.map(k => {
      positions.push(positions[3*k]*radius/half, positions[3*k+1]*radius/half, horizon[cursor++]);
      return positions.length/3-1;
    });
    // Stitch every vertex on the dense inner edge into the coarser ring.
    const ratio = previous.length/row.length;
    for (let i = 0; i < row.length; i++) {
      const next = row[(i+1)%row.length];
      triangles.push(previous[i*ratio], row[i], next);
      for (let j=i*ratio; j<(i+1)*ratio; j++) {
        triangles.push(previous[j], next, previous[(j+1)%previous.length]);
      }
    }
    previous = row;
  }
  const g = new T.BufferGeometry();
  g.setAttribute('position', new T.Float32BufferAttribute(positions, 3));
  g.setIndex(triangles);
  g.computeVertexNormals();
  return {geometry:g, z};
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
      pixels[i] = light;
      // Keep the local slopes for lights that move independently of the Sun.
      pixels[i+1] = 128+slopes[i/2];
      pixels[i+2] = 128+slopes[i/2+1];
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

// Interpolate near-field slopes independently of the SW-NE contact edges.
// A centred derivative over one contact cell follows the original grade.
function slopeMap({z, n}, scale) {
  const slopes = new Uint8Array(n*n*2);
  for (let y=0; y<n; y++) {
    for (let x=0; x<n; x++) {
      const k = y*n+x;
      const dx = (z[x>1 ? k-2 : k]-z[x<n-2 ? k+2 : k])*scale/4;
      const dy = (z[y>1 ? k-2*n : k]-z[y<n-2 ? k+2*n : k])*scale/4;
      slopes[2*k] = Math.round(128+127*Math.max(-1,Math.min(1,dx)));
      slopes[2*k+1] = Math.round(128+127*Math.max(-1,Math.min(1,dy)));
    }
  }
  const map = new T.DataTexture(slopes, n, n, T.RGFormat);
  map.minFilter = map.magFilter = T.LinearFilter;
  map.needsUpdate = true;
  return map;
}

// The contact mesh stays at 25 cm. Rebuild a 6.25 cm shadow map only on a
// change in solar hour, then sample it independently of the ground triangles.
function shadowField(z, {n, half, rocks}, lite) {
  const grid = lightGrid(z, n);
  let proxy;
  if (lite) {
    // Software rock proxies cast onto soil only. Keep them out of the
    // terrain horizon so a rock cannot be shaded by its own proxy.
    const proxyZ = z.slice(), step = 2*half/(n-1);
    for (const [x,y,,r] of rocks) {
      const ix = Math.round((x+half)/step), iy = Math.round((y+half)/step);
      proxyZ[iy*n+ix] += r*.64;
    }
    proxy = lightGrid(proxyZ, n);
  }
  const visibility = new Float32Array(grid.z.length);
  const work = new Float32Array(grid.z.length);
  const pixels = new Uint8Array(grid.z.length);
  const map = new T.DataTexture(pixels, grid.n, grid.n, T.RedFormat);
  map.minFilter = map.magFilter = T.LinearFilter;
  const scale = (grid.n-1)/(2*half);
  // Store the horizon once per solar hour. WebGL 2 can linearly filter
  // half floats. Canvas reads the two channels as ordinary floats.
  const profile = lite ? new Float32Array(2*grid.z.length) : new Uint16Array(2*grid.z.length);
  const encode = lite ? v => v : T.DataUtils.toHalfFloat;
  function record(k, top, feather) {
    profile[2*k] = encode(top);
    profile[2*k+1] = encode(feather);
  }
  const heights = !lite && new T.DataTexture(profile, grid.n, grid.n, T.RGFormat, T.HalfFloatType);
  if (heights) heights.minFilter = heights.magFilter = T.LinearFilter;
  function update(sun) {
    if (sun.daylight) {
      const direction = {...sun, daylight:1};
      sunlight(grid.z, grid.n, 1/scale, direction, visibility, record);
      if (heights) heights.needsUpdate = true;
      if (proxy) sunlight(proxy.z, grid.n, 1/scale, direction, visibility);
      filterShadow(visibility, grid.n, work, pixels);
    } else pixels.fill(0);
    map.needsUpdate = true;
  }
  return {map, scale, half, update, grid, heights, profile};
}

// Only the directional Sun is occluded. Preserve fill light, material
// response and the ordinary mesh shadows on rocks and moving rover parts.
function receiveTerrainShadow(material, {heights, profile, grid, half, scale}, lamps) {
  if (!heights) {
    material.userData.terrain = {profile, n:grid.n, half, scale};
    return;
  }
  material.onBeforeCompile = shader => {
    Object.assign(shader.uniforms, lamps.uniforms);
    shader.uniforms.terrainHorizon = {value:heights};
    shader.uniforms.terrainScale = {value:scale/grid.n};
    // 'transformed' includes the basalt displacement and the model matrix
    // puts each articulated link in the same frame as the terrain.
    shader.vertexShader = 'varying vec3 terrainPoint;\n' + shader.vertexShader.replace(
      '#include <project_vertex>', `#include <project_vertex>
      terrainPoint = (modelMatrix * vec4(transformed, 1.)).xyz;`);
    shader.fragmentShader = `
      ${lampShader}
      varying vec3 terrainPoint;
      uniform sampler2D terrainHorizon;
      uniform float terrainScale;
    ` + shader.fragmentShader.replace('#include <lights_fragment_end>', `
      #include <lights_fragment_end>
      vec2 rim = texture2D(terrainHorizon, terrainPoint.xy * terrainScale + .5).rg;
      float visibleSun = smoothstep(rim.x - max(rim.y, .001), rim.x, terrainPoint.z);
      reflectedLight.directDiffuse *= visibleSun;
      reflectedLight.directSpecular *= visibleSun;
      reflectedLight.directDiffuse += diffuseColor.rgb *
        lampLight(terrainPoint, inverseTransformDirection(normal, viewMatrix));`);
  };
}

// Evaluate the reduced Hapke model at the pixel, including at very shallow
// viewing angles. The camera can see a slope even when a smoothed vertex
// normal points just beyond grazing. Clamping the emission cosine there
// avoids black triangles on the skyline. Both cameras use this same pass.
function surfaceMaterial(detail, field, lamps) {
  return new T.ShaderMaterial({
    lights:true,
    uniforms:{
      ...T.UniformsUtils.clone(T.UniformsLib.lights),
      ...lamps.uniforms, fill:{value:1},
      grain:{value:detail.map}, visibility:{value:field.map},
      slopes:{value:slopeMap(field.grid, field.scale)},
      extent:{value:field.half}, scale:{value:field.scale/field.map.image.width},
      solar:{value:new T.Vector4()}
    },
    vertexShader:`
      #include <common>
      #include <shadowmap_pars_vertex>
      attribute vec3 rut;
      varying vec3 surfacePoint, surfaceNormal, track;
      void main() {
        vec4 worldPosition = modelMatrix * vec4(position, 1.);
        vec3 transformedNormal = normalMatrix * normal;
        surfacePoint = worldPosition.xyz;
        surfaceNormal = normal;
        track = rut;
        gl_Position = projectionMatrix * viewMatrix * worldPosition;
        #include <shadowmap_vertex>
      }`,
    fragmentShader:`
      #include <common>
      #include <packing>
      #include <bsdfs>
      #include <lights_pars_begin>
      #include <shadowmap_pars_fragment>
      #include <shadowmask_pars_fragment>
      ${lampShader}
      varying vec3 surfacePoint, surfaceNormal, track;
      uniform vec4 solar;
      uniform sampler2D grain, visibility, slopes;
      uniform float extent, scale, fill;
      // Same Apollo 17 analogue as regolith() in solar.js.
      float H(float v) { return (1.+2.*v)/(1.+2.*v*sqrt(1.-.191)); }
      float regolith(float mu0, float mu, float phaseCos) {
        const float b=.264, c=.070, w=.191;
        float x=1.+b*b, y=2.*b*phaseCos;
        float phase=.5*(1.-b*b)*((1.+c)/pow(x-y,1.5)+(1.-c)/pow(x+y,1.5));
        float opposition=2.187/(1.+sqrt(max(0.,1.-phaseCos)/max(1e-6,1.+phaseCos))/.071);
        return w*.25*mu0/(mu0+mu)*((1.+opposition)*phase+H(mu0)*H(mu)-1.);
      }
      void main() {
        vec2 xy = surfacePoint.xy;
        float radius = max(abs(xy.x),abs(xy.y));
        vec2 localUV = xy*scale+.5;
        float edge = smoothstep(extent-1., extent, radius);
        vec2 slope = (texture2D(slopes, localUV).rg*255.-128.)/127.;
        vec3 n = normalize(mix(vec3(slope+track.xy,1.),surfaceNormal,edge));
        vec3 eye = normalize(cameraPosition - surfacePoint);
        float mu = max(.015, dot(n,eye));
        float mu0 = max(0., dot(n,solar.xyz));
        float r = regolith(mu0, mu, dot(eye,solar.xyz));
        float light = texture2D(visibility, localUV).r;
        light = mix(smoothstep(.15,.85,light), 1., edge);
        light *= solar.w;
        vec3 fine = texture2D(grain,xy/5.12).rgb;
        float grain1 = fine.r;
        float grain2 = texture2D(grain,mat2(.8,.6,-.6,.8)*xy/14.4).r;
        // Larger-scale fines take over as the centimetre map fades into
        // its mip levels. Rotate each band to break up repeated features.
        float grain3 = texture2D(grain,mat2(.28,-.96,.96,.28)*xy/83.).r;
        float grain4 = texture2D(grain,xy/387.).r;
        float farField = smoothstep(19., 58., radius);
        float surface = grain1*(.68+.41*grain2) * mix(1., (.20+grain3)*(.37+.72*grain4), farField);
        // Compaction darkens disturbed fines, including in diffuse fill.
        surface *= 1.-.46*smoothstep(0.,.012,track.z);
        float value = .007*fill + .82*r/(.022+r) * light * getShadowMask();
        vec3 localNormal = normalize(n + vec3((fine.gb*255.-128.)*.003, 0.));
        vec3 lamps = lampLight(surfacePoint, localNormal);
        gl_FragColor = vec4((vec3(1.,.985,.95)*value + lamps)*surface, 1.);
        #include <colorspace_fragment>
      }`
  });
}

// Canvas interpolates the view-dependent brightness and samples the same
// fine visibility map in its pixel loop. Keep that work out of WebGL.
function canvasSoil(geometry, detail, field, base, material) {
  const {position, normal} = geometry.attributes;
  const tint = new T.BufferAttribute(new Float32Array(position.count*3), 3);
  geometry.setAttribute('color', tint);
  const uv = new T.BufferAttribute(new Float32Array(position.count*2), 2);
  for (let k=0; k<position.count; k++) uv.setXY(k, position.getX(k)/5.12, position.getY(k)/5.12);
  geometry.setAttribute('uv', uv);
  const mesh = new T.Mesh(geometry, material ?? new T.MeshBasicMaterial({map:detail.map}));
  mesh.userData.surface = field;
  function shade(camera, sun) {
    const {east, north, up} = sun;
    const p = position.array, n = normal.array, view = camera.position;
    for (let i=0, k=0; i<position.count; i++, k+=3) {
      const x = view.x-p[k], y = view.y-p[k+1], z = view.z-p[k+2];
      const inv = 1 / Math.sqrt(x*x + y*y + z*z + 1e-9);
      const mu0 = n[k]*east + n[k+1]*north + n[k+2]*up;
      const mu = Math.max(.015, (n[k]*x + n[k+1]*y + n[k+2]*z)*inv);
      const r = regolith(mu0, mu, (east*x+north*y+up*z)*inv);
      tint.setX(i, .82*r/(.022+r)*proxyShade(p[k],p[k+1],p[k+2],sun,base));
      tint.setY(i, sun.lamps.sample(p[k],p[k+1],p[k+2],n[k],n[k+1],n[k+2]));
    }
  }
  return {mesh, shade};
}

export function moonWorld(scene, config, samples, horizon, fines, basalt, base, soil) {
  const {geometry, z} = landscape(config, samples, horizon);
  const detail = finesMap(fines);
  const field = shadowField(z, config, scene.lite);
  const rocks = rockField(scene, config.rocks, basalt);
  const lamps = frontLights(base, config.lenses, geometry, rocks, scene.lite);
  const materials = new Set([rocks.material]);
  base.traverse(node => {
    if (node.isMesh && node.material.isMeshStandardMaterial) materials.add(node.material);
  });
  for (const material of materials) receiveTerrainShadow(material, field, lamps);
  const canvas = scene.lite && canvasSoil(geometry, detail, field, base.position);
  const ground = canvas ? canvas.mesh : new T.Mesh(geometry, surfaceMaterial(detail, field, lamps));
  if (!canvas) {
    geometry.setAttribute('rut', new T.BufferAttribute(new Float32Array(geometry.attributes.position.count*3),3));
  }
  const shadeTracks = trackSurface(soil,ground,config,lamps,canvas ?
    g => canvasSoil(g, detail, field, base.position, ground.material) : null);
  scene.show(ground);
  ground.castShadow = false;
  const disc = new T.Mesh(new T.SphereGeometry(6000*Math.tan(.265*Math.PI/180), 16, 12),
                          new T.MeshBasicMaterial({color:0xfff9ee, toneMapped:false}));
  scene.show(disc);
  disc.castShadow = disc.receiveShadow = false;
  let sun, lastHour;
  scene.onView((camera, renderer) => {
    lamps.prepare(renderer);
    if (canvas) {
      canvas.shade(camera, sun);
      shadeTracks(camera, sun);
    }
  });
  return (hour, fill, enabled) => {
    if (hour !== lastHour) {
      sun = sunPosition(config.latitude, hour);
      detail.shade(sun);
      field.update(sun);
      if (!canvas) ground.material.uniforms.solar.value.set(sun.east, sun.north, sun.up, sun.daylight);
      disc.position.set(sun.east, sun.north, sun.up).multiplyScalar(6000);
      disc.visible = sun.daylight > 0;
      lastHour = hour;
    }
    sun.fill = fill;
    sun.lamps = lamps;
    lamps.set(enabled, sun.daylight);
    if (!canvas) ground.material.uniforms.fill.value = Number(fill);
    scene.illuminate(sun);
    return sun;
  };
}
