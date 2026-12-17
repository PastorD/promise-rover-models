import * as T from 'three';
import { subdivisions as m } from './soil.js';

// Replace just the triangles of each disturbed terrain tile. This keeps
// the depth test, close-up silhouettes and both cameras on the same surface.
export function trackSurface(soil, ground, config, lamps, makeSurface) {
  const cells = config.tileCells ?? 1;
  const patches = new Map();
  const source = ground.geometry.index;
  const original = source.array.slice(0, 6*(config.n-1)**2);
  const stride = m+1, size = stride*stride;
  const triangles = new Uint16Array(6*m*m);
  for (let v=0; v<m; v++) for (let u=0; u<m; u++) {
    const k = v*stride+u;
    triangles.set([k,k+1,k+stride+1,k,k+stride+1,k+stride], 6*(v*m+u));
  }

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
    for (let row=0; row<cells; row++) {
      const first = 6*((j*cells+row)*(config.n-1)+i*cells);
      source.array.fill(0,first,first+6*cells);
    }
    source.needsUpdate = true;
    return patch;
  }

  function update(key,i,j,heights) {
    const {mesh,refresh} = patches.get(key) ?? makePatch(key,i,j);
    const g = mesh.geometry, {position, rut} = g.attributes;
    const {depthAt, step} = soil;
    for (let v=0; v<=m; v++) for (let u=0; u<=m; u++) {
      const k = v*stride+u, x = i*m+u, y = j*m+v;
      position.setZ(k,heights[k]);
      const dx = (depthAt(x+1,y)-depthAt(x-1,y))/(2*step);
      const dy = (depthAt(x,y+1)-depthAt(x,y-1))/(2*step);
      rut.setXYZ(k,dx,dy,depthAt(x,y));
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
    source.array.set(original);
    source.needsUpdate = true;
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
