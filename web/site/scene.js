import * as T from 'three';
import { canvasRenderer } from './canvas.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const $ = id => document.getElementById(id);
const colors = ['#ff6455', '#79df91', '#5cb2ff'];
const axes = [new T.Vector3(1, 0, 0), new T.Vector3(0, 1, 0), new T.Vector3(0, 0, 1)];

// Draw the orientation indicator in screen space so it survives zoom and pan.
function compass(camera) {
  const ctx = $('axis').firstElementChild.getContext('2d');
  ctx.clearRect(0, 0, 160, 160);
  ctx.font = 'bold 21px monospace';
  ctx.textAlign = 'center';
  ctx.lineWidth = 4;
  const rotation = camera.quaternion.clone().invert();
  axes.forEach((axis, i) => {
    const {x, y} = axis.clone().applyQuaternion(rotation);
    ctx.fillStyle = ctx.strokeStyle = colors[i];
    ctx.beginPath();
    ctx.moveTo(80, 80);
    ctx.lineTo(80 + 46*x, 80 - 46*y);
    ctx.stroke();
    ctx.fillText('XYZ'[i], 80 + 64*x, 87 - 64*y);
  });
}

export function viewport(course) {
  const driving = Boolean(course), lunar = course === 'moon';
  const bridge = course === 'bridge', field = course === 'playground';
  const canvas = $('scene'), scene = new T.Scene();
  const context = canvas.getContext('webgl2', {antialias: true, alpha: true});
  const renderer = context
    ? new T.WebGLRenderer({canvas, context, antialias: true, alpha: true})
    : canvasRenderer(canvas, axes, colors);
  if (context) {
    renderer.setPixelRatio(Math.min(devicePixelRatio, 1.75));
    renderer.toneMapping = T.NeutralToneMapping;
    const pmrem = new T.PMREMGenerator(renderer);
    const room = new RoomEnvironment();
    scene.environment = pmrem.fromScene(room, .04).texture;
    scene.environmentIntensity = .5;
    room.dispose();
    pmrem.dispose();
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = T.PCFSoftShadowMap;
  }
  const camera = new T.PerspectiveCamera(39, 1, lunar || field ? .05 : .015, lunar ? 8500 : 180);
  camera.layers.enable(1);
  if (lunar) scene.background = new T.Color(0x020306);
  if (lunar || field) {
    $('grid').hidden = true;
    $('angle').add(new Option('Wheel tracks','tracks'),1);
    if (field) $('angle').add(new Option('Course map','map'),2);
  }
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  controls.minDistance = .18;
  controls.maxDistance = field ? 95 : 26;
  // A half-metre ground grid. Fade at grazing angles to keep the horizon clear.
  const grid = new T.Mesh(new T.PlaneGeometry(160, 160), new T.ShaderMaterial({
    transparent: true, depthWrite: false, side: T.DoubleSide,
    vertexShader: `varying vec3 world;
      void main() {
        world = (modelMatrix * vec4(position, 1.)).xyz;
        gl_Position = projectionMatrix * viewMatrix * vec4(world, 1.);
      }`,
    fragmentShader: `varying vec3 world;
      void main() {
        vec2 p = world.xy * 2.;
        vec2 line = abs(fract(p + .5) - .5) / fwidth(p);
        float fade = 1. - smoothstep(3., 14., distance(cameraPosition, world));
        float strength = 1. - min(min(line.x, line.y), 1.);
        gl_FragColor = vec4(.51, .62, .75, .30 * strength * fade);
      }`
  }));
  const sky = new T.HemisphereLight(0xe8f2ff, 0xb9c8e2, .72);
  sky.position.set(0, 0, 1);
  const sun = new T.DirectionalLight(0xfff1db, 2.3);
  const rim = new T.DirectionalLight(0xbadaff, 1.35);
  rim.position.set(-3, 4, 3);
  scene.add(grid, sky, sun, sun.target, rim);
  const offset = new T.Vector3(4, -3, 6);
  grid.visible = !lunar && !field;
  if (lunar) {
    rim.visible = false;
    sun.color.set(0xfff9f0);
  }
  sun.castShadow = true;
  // Orbiting a paused simulation normally changes only the eye, not the
  // Sun's depth map. Animated clips and the joint explorer update as usual.
  sun.shadow.autoUpdate = !driving;
  const shadowLODs = [], center = new T.Vector3();
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, {left:-3, right:3, top:3, bottom:-3, near:.5, far:16});
  sun.shadow.normalBias = .008;
  const floor = new T.Mesh(new T.PlaneGeometry(100, 100), new T.ShadowMaterial({opacity:.5}));
  floor.material.depthWrite = false;
  floor.position.z = -.004;
  floor.receiveShadow = true;
  if (lunar) {
    Object.assign(sun.shadow.camera, {left:-12, right:12, top:7, bottom:-7, near:1, far:130});
    sun.shadow.camera.up.set(0, 0, 1);
    sun.shadow.mapSize.set(2048, 1024);
  } else if (field) {
    // Raking light brings out the ripples and the newly compacted tread.
    offset.set(18,-6,6);
    scene.environmentIntensity = .22;
    sky.intensity = .34;
    rim.intensity = .24;
    sun.intensity = 4.4;
    Object.assign(sun.shadow.camera, {left:-9, right:9, top:8, bottom:-8, near:1, far:44});
    sun.shadow.mapSize.set(2048, 2048);
  } else scene.add(floor);
  sun.shadow.camera.updateProjectionMatrix();
  let dirty = true;
  const redraw = () => { dirty = true; };
  let elevation = 0, yaw = 0;
  const origin = new T.Vector3(0, 0, .68);
  const angles = {iso:lunar ? [-8,5,3.2] : field ? [-8,6,5.5] : bridge ? [-9,6,6] : driving ? [-5,8,6.5] : [4.8,-6,3.1], top:[.0001,0,1], front:[1,0,0], rear:[-1,0,0],
                  left:[0,1,0], right:[0,-1,0]};
  // Look over the ruts toward the back of the rover, including on turns.
  function trackView() {
    controls.target.set(-1.55,0,-.44).applyAxisAngle(camera.up,yaw).add(origin);
    camera.position.set(-4.2,-2.6,3.4).setLength(Math.max(5.4,5.7/camera.aspect))
      .applyAxisAngle(camera.up,yaw).add(controls.target);
    controls.update();
    $('angle').value = 'tracks';
    redraw();
  }
  function home(angle = 'iso') {
    if (angle === 'tracks') {
      origin.z = .68 + elevation;
      return trackView();
    }
    const courseView = driving && angle === 'iso';
    const distance = courseView ? Math.max(bridge ? 13 : field ? 11 : 9.5, (bridge ? 16 : 13.3) / camera.aspect)
                                : Math.max(angle === 'top' ? 6.7 : 5.92, 6.7 / camera.aspect);
    origin.z = (angle === 'iso' ? .68 : .97) + elevation;
    controls.target.copy(origin);
    if (courseView) controls.target.x += bridge ? 3.6 : 2.14;
    if (angle === 'map') {
      controls.target.set(0,0,0);
      const padding = $('viewport').clientHeight < 500 ? 65 : 58;
      camera.position.set(0,-.001,padding/Math.min(1,camera.aspect));
    } else camera.position.set(...angles[angle]).setLength(distance).add(controls.target);
    controls.update();
    $('angle').value = angle;
    redraw();
  }
  function resize() {
    const {clientWidth:w, clientHeight:h} = $('viewport');
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    if ($('angle').value !== 'free') home($('angle').value);
    redraw();
  }
  new ResizeObserver(resize).observe($('viewport'));
  resize();
  controls.addEventListener('change', () => { $('angle').value = 'free'; redraw(); });
  $('angle').onchange = e => home(e.target.value);
  $('home').onclick = () => home();
  function zoom(ratio) {
    camera.position.sub(controls.target).multiplyScalar(ratio).add(controls.target);
    controls.update();
  }
  $('closer').onclick = () => zoom(.8);
  $('farther').onclick = () => zoom(1.25);
  $('grid').onclick = () => {
    grid.visible = !grid.visible;
    $('grid').setAttribute('aria-pressed', grid.visible);
    redraw();
  };

  const markers = [];
  function frame(link) {
    const triad = new T.Group();
    axes.forEach((dir, i) => {
      const arrow = new T.ArrowHelper(dir, new T.Vector3(), .28, colors[i], .055, .026);
      for (const child of arrow.children) {
        child.material.depthTest = child.material.depthWrite = false;
        child.material.transparent = true;
        child.renderOrder = 5;
      }
      triad.add(arrow);
    });
    link.add(triad);
    triad.visible = false;
    const label = document.createElement('span');
    label.className = 'label';
    label.textContent = link.name;
    label.hidden = true;
    $('viewport').append(label);
    markers.push({triad, label});
    return triad;
  }

  const overlays = [];
  let prepareView = () => {}, snapshot, sensorDirty = false;
  function illuminate(solar) {
    scene.userData.sun = solar;
    scene.environmentIntensity = solar.fill ? .075 : 0;
    sky.intensity = solar.fill ? .12 : 0;
    scene.background.setHex(solar.fill ? 0x020306 : 0);
    offset.set(solar.east, solar.north, solar.up).multiplyScalar(65);
    sun.position.copy(origin).add(offset);
    sun.intensity = solar.daylight*3.6;
    sun.castShadow = solar.daylight > 0;
    sun.shadow.needsUpdate = true;
    sensorDirty = true;
    redraw();
  }

  // Match the MJCF pinhole projection, independent of the orbit camera.
  // Render once per sensor tick and reuse that image during orbit or zoom.
  function stereo(calibration, rover) {
    const sensor = new T.PerspectiveCamera(calibration.fov, calibration.aspect, .04, camera.far);
    const basis = new T.Matrix4();
    const out = $('camera-image');
    const ctx = out.getContext('2d');
    const software = !context && canvasRenderer(out, axes, colors, true);
    if (software) software.setSize(384, 216);
    $('feed').hidden = false;
    $('feed').onclick = () => {
      const expanded = $('feed').classList.toggle('expanded');
      $('feed').setAttribute('aria-pressed', expanded);
      $('feed').setAttribute('aria-label', (expanded ? 'Shrink' : 'Enlarge') + ' left stereo camera');
    };
    $('camera-on').onchange = () => {
      $('feed').hidden = !$('camera-on').checked;
      sensorDirty = true;
      redraw();
    };
    snapshot = () => {
      const {position, rotation:r} = calibration.pose();
      sensor.position.fromArray(position);
      basis.set(r[0], r[1], r[2], 0, r[3], r[4], r[5], 0, r[6], r[7], r[8], 0, 0, 0, 0, 1);
      sensor.quaternion.setFromRotationMatrix(basis);
      prepareView(sensor, renderer);
      // The optical centre is ahead of the housing. Omit the rover and
      // inspection overlays from the outward-facing view.
      rover.visible = false;
      if (context) {
        const width = Math.min(out.width, canvas.width, canvas.height * sensor.aspect);
        const height = width/sensor.aspect, ratio = renderer.getPixelRatio();
        renderer.setViewport(0, 0, width/ratio, height/ratio);
        // The rover is hidden only for this pass. Both maps must be fresh.
        sun.shadow.needsUpdate = true;
        renderer.render(scene, sensor);
        sun.shadow.needsUpdate = true;
        ctx.clearRect(0, 0, out.width, out.height);
        ctx.drawImage(canvas, 0, canvas.height-height, width, height, 0, 0, out.width, out.height);
        renderer.setViewport(0, 0, canvas.width/ratio, canvas.height/ratio);
      } else software.render(scene, sensor, grid, [], origin);
      rover.visible = true;
      if (!lunar) {
        // Place the training-ground horizon in the calibrated camera plane.
        // r[6..8] is world up expressed in camera coordinates.
        const focal = out.height / (2*Math.tan(T.MathUtils.degToRad(sensor.fov/2)));
        ctx.save();
        ctx.globalCompositeOperation = 'destination-over';
        ctx.translate(out.width/2, out.height/2);
        ctx.rotate(Math.atan2(r[6], r[7]));
        const horizon = -focal*r[8]/Math.max(.001, Math.hypot(r[6], r[7]));
        const backdrop = ctx.createLinearGradient(0, horizon-out.height/2, 0, horizon+out.height/2);
        backdrop.addColorStop(0, '#0e141d');
        backdrop.addColorStop(.497, '#273645');
        backdrop.addColorStop(.503, '#394450');
        backdrop.addColorStop(1, '#26313e');
        ctx.fillStyle = backdrop;
        ctx.fillRect(-out.width, -out.height, out.width*2, out.height*2);
        ctx.restore();
      }
    };
    let next = 0;
    return (time, force) => {
      if (force || time >= next) {
        sensorDirty = true;
        next = (Math.floor(time*10+1e-8)+1)/10;
      }
    };
  }
  function draw() {
    if (!dirty) return;
    dirty = false;
    if (sensorDirty && snapshot && !$('feed').hidden) {
      sensorDirty = false;
      snapshot();
    }
    prepareView(camera, renderer);
    if (context) {
      // Zooming can change a rock's silhouette even while physics is paused.
      if (!sun.shadow.needsUpdate && sun.castShadow) {
        sun.shadow.needsUpdate = shadowLODs.some(lod => {
          const d = camera.position.distanceTo(center.setFromMatrixPosition(lod.matrixWorld))/camera.zoom;
          return lod.getObjectForDistance(d) !== lod.levels[lod.getCurrentLevel()].object;
        });
      }
      renderer.render(scene, camera);
    } else renderer.render(scene, camera, grid, markers, origin);
    compass(camera);
    for (const drawOverlay of overlays) drawOverlay(camera);
    const placed = [];
    for (const {triad, label} of markers) {
      label.hidden = true;
      if (!triad.visible || !$('labels').checked) continue;
      const pos = triad.getWorldPosition(new T.Vector3()).project(camera);
      if (Math.abs(pos.z) > 1) continue;
      const x = (1 + pos.x) * $('viewport').clientWidth / 2;
      const y = (1 - pos.y) * $('viewport').clientHeight / 2;
      if (placed.some(([u,v]) => Math.abs(u-x) < 144 && Math.abs(v-y) < 19)) continue;
      placed.push([x, y]);
      label.style.transform = 'translate(' + (x+5) + 'px,' + (y+6) + 'px)';
      label.hidden = false;
    }
  }

  function track(x, y, follow, height = 0, heading = 0) {
    const next = new T.Vector3(x, y, origin.z + height - elevation);
    elevation = height;
    yaw = heading;
    if (follow && $('angle').value !== 'map') {
      const delta = next.clone().sub(origin);
      camera.position.add(delta);
      controls.target.add(delta);
    }
    origin.copy(next);
    if (follow && $('angle').value === 'tracks') trackView();
    sun.target.position.copy(origin);
    sun.position.copy(origin).add(offset);
    sun.shadow.needsUpdate = true;
    grid.position.set(Math.round(x/10)*10, Math.round(y/10)*10, 0);
    floor.position.set(x, y, -.004);
    redraw();
  }
  track(0, 0, false);
  function show(object) {
    object.traverse(node => {
      if (node.isLOD && driving) shadowLODs.push(node);
      if (node.isMesh) {
        node.castShadow = node.receiveShadow = true;
      }
    });
    scene.add(object);
    sun.shadow.needsUpdate = true;
    redraw();
  }
  function fitFrustums(points,forward) {
    // A three-quarter view makes both the lens separation and ground cut visible.
    const box = new T.Box3().setFromPoints(points);
    box.expandByPoint(origin.clone().add(new T.Vector3(1.6,1.6,1.6)));
    box.expandByPoint(origin.clone().sub(new T.Vector3(1.6,1.6,.68)));
    box.getCenter(controls.target);
    const angle = Math.atan2(forward.y,forward.x);
    const direction = new T.Vector3(-.8,-1,.83).applyAxisAngle(camera.up,angle).normalize();
    const halfFov = Math.atan(Math.tan(T.MathUtils.degToRad(camera.fov/2))*Math.min(1,camera.aspect));
    const distance = box.getBoundingSphere(new T.Sphere()).radius*1.06/Math.sin(halfFov);
    controls.maxDistance = Math.max(controls.maxDistance,distance);
    camera.position.copy(controls.target).addScaledVector(direction,distance);
    controls.update();
    redraw();
  }
  return {show, frame, redraw, draw, track, home, stereo, illuminate, fitFrustums, lite: !context,
          onOverlay(fn) { overlays.push(fn); },
          onView(fn) { prepareView = fn; }};
}
