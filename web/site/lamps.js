import * as T from 'three';

// VIPER HazLight (Beyer et al., LPSC 2022, abstract 2466). Approximate the
// reflector with a flat centre and a smooth falloff over the outer 15°.
// Integrating smoothstep in cos(theta) gives the solid angle below.
const field = 100, watts = 32;
const outer = Math.cos(T.MathUtils.degToRad(field/2));
const inner = Math.cos(T.MathUtils.degToRad(field/2-15));
const peak = watts / (2*Math.PI*(1-(outer+inner)/2)); // W/sr
const range = 22, size = 512;
export function radiantIntensity(cosine) {
  return peak*T.MathUtils.smoothstep(cosine, outer, inner);
}

// Shadow maps are independent of the solar horizon. Use one depth pass per
// lamp and pose, shared by the observer and the left stereo camera.
function shadowScene(ground, {material, blocks}, wheels) {
  const scene = new T.Scene();
  const depth = new T.MeshDepthMaterial({side:T.DoubleSide, colorWrite:false});
  scene.add(new T.Mesh(ground, depth));
  const {displacementMap, displacementScale, displacementBias} = material;
  const stone = new T.MeshDepthMaterial({side:T.DoubleSide, colorWrite:false,
    displacementMap, displacementScale, displacementBias});
  for (const block of blocks) {
    const mesh = new T.Mesh(block.levels[1].object.geometry, stone);
    mesh.position.copy(block.position);
    mesh.quaternion.copy(block.quaternion);
    mesh.scale.copy(block.scale);
    scene.add(mesh);
  }
  for (const wheel of wheels) {
    wheel.traverse(node => {
      if (!node.isMesh) return;
      const mesh = new T.Mesh(node.geometry, depth);
      mesh.matrixAutoUpdate = false;
      mesh.matrix = node.matrixWorld;
      scene.add(mesh);
    });
  }
  return {scene, depth};
}

function illuminator({vertices, origin, aim}, base, lite) {
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', new T.Float32BufferAttribute(vertices, 3));
  const panel = new T.Mesh(geometry, new T.MeshBasicMaterial({
    color:0x98c6ff, side:T.DoubleSide, toneMapped:false
  }));
  panel.material.userData.emitter = true;
  const axis = new T.Vector3().fromArray(aim).normalize();
  panel.position.copy(axis).multiplyScalar(.001); // clear the original quantized glass
  base.add(panel);
  const anchor = new T.Vector3().fromArray(origin);
  const lamp = {panel, anchor, axis, origin:new T.Vector3(), aim:new T.Vector3()};
  if (!lite) {
    const depth = new T.DepthTexture(size, size);
    depth.compareFunction = T.LessEqualCompare;
    depth.minFilter = depth.magFilter = T.LinearFilter;
    lamp.target = new T.WebGLRenderTarget(size, size, {depthTexture:depth});
    lamp.projection = new T.Matrix4();
  }
  return lamp;
}

export function frontLights(base, lenses, ground, rocks, lite) {
  const lamps = lenses.map(lens => illuminator(lens, base, lite));
  const wheels = lite ? [] : ['left','right'].map(side => base.getObjectByName('front_'+side+'_wheel'));
  const casters = !lite && shadowScene(ground, rocks, wheels);
  const camera = new T.PerspectiveCamera(field, 1, .06, range);
  camera.up.set(0, 0, 1);
  const moving = [base, ...wheels].map(node => ({node, last:new T.Matrix4().multiplyScalar(0)}));
  const target = new T.Vector3();
  const uniforms = {
    lampOrigin:{value:lamps.map(l => l.origin)}, lampAim:{value:lamps.map(l => l.aim)},
    lampGain:{value:0}, lampProjection:{value:lamps.map(l => l.projection)},
    leftDepth:{value:lamps[0].target?.depthTexture}, rightDepth:{value:lamps[1].target?.depthTexture}
  };

  function set(enabled, daylight) {
    // Constant optical power. Increase display exposure as the Sun sets.
    uniforms.lampGain.value = enabled ? .012 + .48*(1-daylight)**2 : 0;
    for (const lamp of lamps) lamp.panel.visible = enabled;
  }
  let terrainChanged = false;
  function addSurface(geometry) {
    if (lite) return;
    const mesh = new T.Mesh(geometry, casters.depth);
    casters.scene.add(mesh);
    return mesh;
  }
  function prepare(renderer) {
    if (!uniforms.lampGain.value) return;
    let changed = false;
    for (const {node, last} of moving) {
      node.updateWorldMatrix(true, false);
      if (last.equals(node.matrixWorld)) continue;
      last.copy(node.matrixWorld);
      changed = true;
    }
    if (!changed && !terrainChanged) return;
    terrainChanged = false;
    for (const wheel of wheels) wheel.updateMatrixWorld(true);
    const previous = !lite && renderer.getRenderTarget();
    for (const lamp of lamps) {
      lamp.origin.copy(lamp.anchor).applyMatrix4(base.matrixWorld);
      lamp.aim.copy(lamp.axis).transformDirection(base.matrixWorld);
      if (lite) continue;
      camera.position.copy(lamp.origin);
      camera.lookAt(target.addVectors(lamp.origin, lamp.aim));
      camera.updateMatrixWorld();
      lamp.projection.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
      renderer.setRenderTarget(lamp.target);
      renderer.render(casters.scene, camera);
    }
    if (!lite) renderer.setRenderTarget(previous);
  }
  // Canvas interpolates irradiance per vertex, without the WebGL depth maps.
  function sample(x, y, z, nx, ny, nz) {
    if (!uniforms.lampGain.value) return 0;
    let sum = 0;
    for (const {origin, aim} of lamps) {
      const dx = x-origin.x, dy = y-origin.y, dz = z-origin.z;
      const d2 = dx*dx + dy*dy + dz*dz;
      if (d2 < .0036 || d2 >= range*range) continue;
      const d = Math.sqrt(d2);
      const cosine = (dx*aim.x+dy*aim.y+dz*aim.z)/d;
      const incidence = -(dx*nx+dy*ny+dz*nz)/d;
      if (cosine > outer && incidence > 0) {
        sum += radiantIntensity(cosine)*incidence*(1-T.MathUtils.smoothstep(d,range-4,range))/d2;
      }
    }
    return sum*uniforms.lampGain.value;
  }
  return {uniforms, set, prepare, sample, addSurface, invalidate() { terrainChanged = true; }};
}

export const lampShader = `
  uniform vec3 lampOrigin[2], lampAim[2];
  uniform mat4 lampProjection[2];
  uniform highp sampler2DShadow leftDepth, rightDepth;
  uniform float lampGain;
  float beam(vec3 p, vec3 n, vec3 origin, vec3 aim, mat4 proj, highp sampler2DShadow depthMap) {
    vec3 delta = p-origin;
    float d = length(delta);
    if (d < .06 || d >= ${range}.) return 0.;
    vec3 dir = delta/d;
    float incidence = -dot(n,dir);
    float cone = smoothstep(${outer}, ${inner}, dot(dir,aim));
    if (incidence <= 0. || cone <= 0.) return 0.;
    vec4 clip = proj * vec4(p+n*(.004+.0035*d)-.004*dir, 1.);
    vec3 uv = clip.xyz/clip.w*.5+.5;
    // Filter the projected edge across neighbouring depth texels.
    vec3 a = vec3(.6,.2,0.)/${size}.;
    vec3 b = vec3(-a.y,a.x,0.);
    float visible = .25*(texture(depthMap,uv+a)+texture(depthMap,uv-a)
                        +texture(depthMap,uv+b)+texture(depthMap,uv-b));
    return ${peak}*incidence*cone*visible*(1.-smoothstep(${range-4}.,${range}.,d))/(d*d);
  }
  vec3 lampLight(vec3 p, vec3 n) {
    if (lampGain == 0.) return vec3(0.);
    float e = beam(p,n,lampOrigin[0],lampAim[0],lampProjection[0],leftDepth)
            + beam(p,n,lampOrigin[1],lampAim[1],lampProjection[1],rightDepth);
    // Display approximation of the 457 nm LEDs with highlight compression.
    vec3 rgb = vec3(.025,.10,1.) * (e*lampGain);
    return rgb/(1.+rgb);
  }
`;
