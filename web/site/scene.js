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

export function viewport(driving) {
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
  const camera = new T.PerspectiveCamera(39, 1, .015, 180);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  controls.minDistance = .18;
  controls.maxDistance = 26;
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
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, {left:-3, right:3, top:3, bottom:-3, near:.5, far:16});
  sun.shadow.normalBias = .008;
  const floor = new T.Mesh(new T.PlaneGeometry(100, 100), new T.ShadowMaterial({opacity:.5}));
  floor.material.depthWrite = false;
  floor.position.z = -.004;
  floor.receiveShadow = true;
  scene.add(floor);
  let dirty = true;
  const redraw = () => { dirty = true; };
  const origin = new T.Vector3(0, 0, .68);
  const angles = {iso:driving ? [-5,8,6.5] : [4.8,-6,3.1], top:[.0001,0,1], front:[1,0,0], rear:[-1,0,0],
                  left:[0,1,0], right:[0,-1,0]};
  function home(angle = 'iso') {
    const courseView = driving && angle === 'iso';
    const distance = courseView ? Math.max(9.2, 12.6 / camera.aspect) : Math.max(angle === 'top' ? 6.7 : 5.92, 6.7 / camera.aspect);
    origin.z = angle === 'iso' ? .68 : .97;
    controls.target.copy(origin);
    if (courseView) controls.target.x += 1.8;
    camera.position.set(...angles[angle]).setLength(distance).add(controls.target);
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

  function draw() {
    if (!dirty) return;
    dirty = false;
    if (context) renderer.render(scene, camera);
    else renderer.render(scene, camera, grid, markers, origin);
    compass(camera);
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

  function track(x, y, follow) {
    const next = new T.Vector3(x, y, origin.z);
    if (follow) {
      const delta = next.clone().sub(origin);
      camera.position.add(delta);
      controls.target.add(delta);
    }
    origin.copy(next);
    sun.target.position.copy(origin);
    sun.position.copy(origin).add(new T.Vector3(4, -3, 6));
    grid.position.set(Math.round(x/10)*10, Math.round(y/10)*10, 0);
    floor.position.set(x, y, -.004);
    redraw();
  }
  track(0, 0, false);
  function show(object) {
    object.traverse(node => {
      if (node.isMesh) {
        node.castShadow = node.receiveShadow = true;
      }
    });
    scene.add(object);
    redraw();
  }
  return {show, frame, redraw, draw, track, lite: !context};
}
