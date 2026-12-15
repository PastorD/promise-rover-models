import * as T from 'three';

// The extruded profile and the MJCF collision hull come from the same eight vertices.
function platform(scene, {profile, sides, paint}) {
  const shape = new T.Shape(profile.map(([x, z]) => new T.Vector2(x, z)));
  const deck = new T.ExtrudeGeometry(shape, {depth: sides[1] - sides[0], bevelEnabled: false});
  deck.rotateX(Math.PI / 2);
  deck.translate(0, sides[1], 0);
  scene.show(new T.Mesh(deck, new T.MeshStandardMaterial({color:paint, roughness:.85})));
  // Paint narrow edge stripes along the slopes and tops, visible from the mast.
  for (let i = 1; i < profile.length; i++) {
    const [x, z] = profile[i-1], [end, height] = profile[i];
    if (end <= x) continue;
    const span = Math.hypot(end-x, height-z);
    const strip = new T.BoxGeometry(span, .04, .003);
    for (const y of [sides[0]+.06, sides[1]-.06]) {
      const mark = new T.Mesh(strip, new T.MeshStandardMaterial({color:0xffe9b0}));
      mark.rotation.y = -Math.atan2(height-z, end-x);
      mark.position.set((x+end)/2, y, (height+z)/2+.002);
      scene.show(mark);
      mark.castShadow = false;
    }
  }
}

export function addCourse(scene, parts, rayCount) {
  for (const part of parts) platform(scene, part);

  // Match the native viewer's display stride. Keep all hits for the counter.
  const stride = 4;
  const layers = [0x58e4da, 0xffea94].map(color => {
    const geometry = new T.BufferGeometry();
    const xyz = new Float32Array(3 * Math.ceil(rayCount / stride));
    geometry.setAttribute('position', new T.BufferAttribute(xyz, 3).setUsage(T.DynamicDrawUsage));
    geometry.setDrawRange(0, 0);
    const layer = new T.Points(geometry, new T.PointsMaterial({
      color, size: 1.6, sizeAttenuation: false, toneMapped: false, depthWrite: false
    }));
    layer.frustumCulled = false;
    layer.layers.set(1);  // Exclude inspection overlays from the stereo image.
    scene.show(layer);
    return geometry;
  });
  return scan => {
    const counts = [0, 0];
    if (scan) {
      for (let i = 0; i < scan.size; i += stride) {
        const surface = scan.hits[i];
        // Raise the rendered dot slightly to avoid z-fighting. Scan coordinates are unmodified.
        layers[surface].attributes.position.setXYZ(counts[surface]++, scan.points[3*i],
          scan.points[3*i+1], scan.points[3*i+2] + .008);
      }
    }
    layers.forEach((geometry, i) => {
      geometry.setDrawRange(0, counts[i]);
      geometry.attributes.position.needsUpdate = true;
    });
    scene.redraw();
  };
}
