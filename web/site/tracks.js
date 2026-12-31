import * as T from 'three';
import { subdivisions as m } from './soil.js';

// All regular grids use the same SW-to-NE diagonal as the collision field.
export function gridIndices(cells) {
  const width = cells+1, Type = cells<256 ? Uint16Array : Uint32Array;
  const indices = new Type(6*cells*cells);
  for (let j=0; j<cells; j++) for (let i=0; i<cells; i++) {
    const k = j*width+i;
    indices.set([k,k+1,k+width+1,k,k+width+1,k+width],6*(j*cells+i));
  }
  return indices;
}

// Replace just the triangles of each disturbed terrain tile. This keeps
// the depth test, close-up silhouettes and both cameras on the same surface.
export function trackSurface(soil, ground, config, lamps, makeSurface, blockSize = config.n-1) {
  const cells = config.tileCells ?? 1;
  const patches = new Map();
  const blocks = (config.n-1)/blockSize;
  const sources = ground.isGroup ? ground.children.map(mesh => mesh.geometry.index) : [ground.geometry.index];
  // Every block uses the same local grid. Save only one copy for reset.
  const original = sources[0].array.slice(0, 6*blockSize**2);
  const modified = new Set();
  const stride = m+1, size = stride*stride;
  const triangles = gridIndices(m);

  function makePatch(key,i,j) {
    const g = new T.BufferGeometry();
    g.setIndex(new T.BufferAttribute(triangles, 1));
    for (const name of ['position','normal','rut']) {
      g.setAttribute(name, new T.BufferAttribute(new Float32Array(3*size),3));
    }
    for (let v=0; v<=m; v++) for (let u=0; u<=m; u++) {
      g.attributes.position.setXY(v*stride+u, (i*m+u)*soil.step-config.half, (j*m+v)*soil.step-config.half);
    }
    const surface = makeSurface?.(g);
    const mesh = surface?.mesh ?? new T.Mesh(g, ground.material);
    mesh.receiveShadow = true;
    ground.add(mesh);
    const patch = {mesh, shadow:lamps?.addSurface(g), shade:surface?.shade, refresh:surface?.refresh};
    patches.set(key, patch);
    const x = i*cells, y = j*cells;
    const source = sources[Math.floor(y/blockSize)*blocks+Math.floor(x/blockSize)];
    modified.add(source);
    for (let row=0; row<cells; row++) {
      const first = 6*((y%blockSize+row)*blockSize+x%blockSize);
      source.array.fill(0,first,first+6*cells);
      source.addUpdateRange(first,6*cells);
    }
    source.needsUpdate = true;
    return patch;
  }

  function update(key,i,j,heights,depths,pitch) {
    const {mesh,refresh} = patches.get(key) ?? makePatch(key,i,j);
    const g = mesh.geometry, {position, rut} = g.attributes;
    const gap = 2*soil.step;
    for (let v=0; v<=m; v++) for (let u=0; u<=m; u++) {
      const k = v*stride+u, d = (v+1)*pitch+u+1;
      position.setZ(k,heights[k]);
      const dx = (depths[d+1]-depths[d-1])/gap;
      const dy = (depths[d+pitch]-depths[d-pitch])/gap;
      rut.setXYZ(k,dx,dy,depths[d]);
    }
    position.needsUpdate = rut.needsUpdate = true;
    // Three also uses these normals for the Sun shadow map's receiver bias.
    g.computeVertexNormals();
    g.computeBoundingSphere();
    refresh?.();
    lamps?.invalidate();
  }

  function clear() {
    for (const {mesh,shadow} of patches.values()) {
      mesh.removeFromParent();
      shadow?.removeFromParent();
      mesh.geometry.dispose();
    }
    patches.clear();
    for (const source of modified) {
      source.array.set(original);
      source.clearUpdateRanges();
      source.addUpdateRange(0,original.length);
      source.needsUpdate = true;
    }
    modified.clear();
    lamps?.invalidate();
  }

  soil.observe({update,clear});
  const frustum = new T.Frustum(), view = new T.Matrix4();
  return (camera,sun) => {
    // Match WebGL culling in the software view. In particular, the mast
    // camera should not rescan an entire trail behind the vehicle.
    camera.updateMatrixWorld();
    frustum.setFromProjectionMatrix(view.multiplyMatrices(camera.projectionMatrix,camera.matrixWorldInverse));
    for (const {mesh,shade} of patches.values()) {
      mesh.visible = frustum.intersectsSphere(mesh.geometry.boundingSphere);
      if (mesh.visible) shade?.(camera,sun);
    }
  };
}
