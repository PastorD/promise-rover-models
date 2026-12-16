import * as T from 'three';

const width = 512, height = 256;
const relief = .14, bias = -relief*128/255;

// Generate all material channels from the same pits and fractures. Textures
// repeat in longitude. V is clamped so the poles never sample each other.
function texture(pixels, format = T.RGBAFormat) {
  const map = new T.DataTexture(pixels, width, height, format);
  map.wrapS = T.RepeatWrapping;
  map.magFilter = T.LinearFilter;
  map.minFilter = T.LinearMipmapLinearFilter;
  map.generateMipmaps = true;
  map.anisotropy = 4;
  map.needsUpdate = true;
  return map;
}

export function basaltMaterial(packed) {
  if (packed.length !== width*height*4) throw new Error('Incomplete basalt texture');
  const albedo = new Uint8Array(packed.length), normals = new Uint8Array(packed.length);
  const elevation = new Uint8Array(width*height);
  for (let i=0; i<packed.length; i+=4) {
    const c = packed[i], x = (packed[i+1]-128)/127, y = (packed[i+2]-128)/127;
    albedo[i] = albedo[i+1] = albedo[i+2] = c;
    normals[i] = packed[i+1];
    normals[i+1] = packed[i+2];
    normals[i+2] = 128+127*Math.sqrt(Math.max(0, 1-x*x-y*y));
    normals[i+3] = albedo[i+3] = 255;
    elevation[i/4] = packed[i+3];
  }
  const map = texture(albedo);
  map.colorSpace = T.SRGBColorSpace;
  return new T.MeshStandardMaterial({
    color:0xfaf8f5, roughness:1, map, normalMap:texture(normals),
    displacementMap:texture(elevation, T.RedFormat),
    displacementScale:relief, displacementBias:bias
  });
}

// A bevelled fracture plane, in units of the original collision radius.
function cut(value, plane) {
  const d = Math.max(.10-Math.abs(plane-value), 0);
  return Math.min(value, plane)-2.5*d*d;
}

function shape(columns, seed, material, lite) {
  const rows = Math.round(columns*.625);
  const mesh = new T.SphereGeometry(1, columns, rows);
  const {position:p, normal, uv} = mesh.attributes;
  const phase = seed*2.39996;
  for (let i=0; i<p.count; i++) {
    const x = p.getX(i), y = p.getY(i), z = p.getZ(i);
    // Keep the inclination and envelope of the MJCF proxy. Vary the broken
    // faces, silhouette and texture orientation independently of world pose.
    const s = 1 + .048*Math.sin(5*x+2*y+phase)*Math.cos(6*z-phase) +
              .027*Math.sin(7*y-3*z+phase)*Math.sin(9*x+phase);
    const a = cut(x*s, .90+.15*y+.08*Math.cos(phase)*z);
    const b = -cut(-y*s, .92-.16*z+.06*x);
    const h = cut(z*s*.78, .62+.11*b+.09*Math.sin(phase)*a);
    p.setXYZ(i, a+.24*h, .73*b, h);
    uv.setX(i, uv.getX(i) + (seed*.38197)%1);
  }
  mesh.computeVertexNormals();
  // Sphere UV seams have duplicate vertices. Weld their normals before
  // displacement so neither the outline nor the highlights split there.
  const n = new T.Vector3(), v = new T.Vector3();
  for (let j=0; j<=rows; j++) {
    const start = j*(columns+1);
    const stride = (j === 0 || j === rows) ? 1 : columns;
    n.set(0, 0, 0);
    for (let i=0; i<=columns; i+=stride) n.add(v.fromBufferAttribute(normal, start+i));
    n.normalize();
    for (let i=0; i<=columns; i+=stride) normal.setXYZ(start+i, n.x, n.y, n.z);
  }
  if (lite) {
    // Canvas has no vertex shader. Displace once and cache the tangent frame.
    const pixels = material.displacementMap.image.data;
    for (let i=0; i<p.count; i++) {
      const u = Math.floor(uv.getX(i)*width) & (width-1);
      const t = Math.min(height-1, Math.floor(uv.getY(i)*height));
      const d = pixels[t*width+u]/255*relief+bias;
      v.fromBufferAttribute(p, i).addScaledVector(n.fromBufferAttribute(normal, i), d);
      p.setXYZ(i, v.x, v.y, v.z);
    }
    mesh.computeTangents();
  }
  return mesh;
}

export function rockField(scene, rocks, packed) {
  const material = basaltMaterial(packed);
  const cache = new Map();
  function level(columns, seed) {
    const key = columns*10+seed;
    if (!cache.has(key)) cache.set(key, shape(columns, seed, material, scene.lite));
    return new T.Mesh(cache.get(key), material);
  }
  const blocks = rocks.map(([x, y, h, radius, angle], i) => {
    const block = new T.LOD(), seed = i%8;
    const close = radius >= .36 ? 64 : radius >= .24 ? 44 : 32;
    block.addLevel(level(scene.lite ? Math.min(close, 36) : close, seed), 0);
    block.addLevel(level(26, seed), radius*14, .12);
    block.addLevel(level(16, seed), radius*36, .12);
    block.position.set(x, y, h);
    block.scale.setScalar(radius);
    block.rotation.z = angle;
    scene.show(block);
    return block;
  });
  return {material, blocks};
}
