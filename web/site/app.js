import * as T from 'three';
import { createDrive } from './drive.js';
import { wheelForces } from './forces.js';
import { frustumControls, opticalLens, mujocoLens } from './frustums.js';
import { viewport } from './scene.js';
import { addCourse } from './course.js';
import { moonWorld } from './moon.js';
import { playgroundWorld } from './playground.js';
import { terrainRay } from './heightfield.js';
import { createSoil } from './soil.js';
import { driveKeys } from './controls.js';
import { asset, glb, read, robot } from './robot.js';

const $ = id => document.getElementById(id);
const params = new URLSearchParams(location.search);
const mode = ['mujoco', 'clip'].find(name => params.get('view') === name) ?? 'explore';
const course = mode === 'mujoco' && (['bridge','moon','playground'].find(id => id === params.get('course')) || 'ramp');
const name = document.querySelector('nav [data-view="' + mode + '"]');
name.setAttribute('aria-current', 'page');
document.title = 'PROMISE rover · ' + name.textContent;

function presets(poses, apply) {
  const group = $(mode).querySelector('.presets');
  function select(pose) {
    [...group.children].forEach((btn, i) => btn.setAttribute('aria-pressed', pose === poses[i]));
  }
  for (const pose of poses) {
    const btn = document.createElement('button');
    btn.textContent = pose.label;
    btn.onclick = () => { select(pose); apply(pose); };
    group.append(btn);
  }
  select(poses[0]);
  return select;
}

function explorer(scene, {joints, links, presets:poses, stereo}) {
  const updateFrustums = frustumControls(scene, () => stereo.map(opticalLens));
  const jointTab = $('joint-tab'), frameTab = $('frame-tab');
  jointTab.querySelector('span').textContent = joints.size;
  frameTab.querySelector('span').textContent = links.size;
  const setTab = frames => {
    jointTab.setAttribute('aria-pressed', !frames);
    frameTab.setAttribute('aria-pressed', frames);
    $('joints').hidden = frames;
    $('frames').hidden = !frames;
  };
  jointTab.onclick = () => setTab(false);
  frameTab.onclick = () => setTab(true);
  const checkboxes = [];
  for (const [name, link] of links) {
    const triad = scene.frame(link);
    const row = document.createElement('label');
    const check = document.createElement('input');
    check.type = 'checkbox';
    check.onchange = () => { triad.visible = check.checked; scene.redraw(); };
    checkboxes.push(check);
    row.append(check, name);
    $('links').append(row);
  }
  $('labels').onchange = scene.redraw;
  for (const id of ['all','none']) {
    $(id).onclick = () => checkboxes.forEach(box => {
      box.checked = id === 'all';
      box.onchange();
    });
  }
  $('search').oninput = e => {
    for (const row of $('links').children) row.hidden = !row.textContent.includes(e.target.value.toLowerCase());
  };

  // Editing either rocker changes its partner. Use the URDF multiplier and offset in both directions.
  function update(joint, value) {
    value = T.MathUtils.clamp(value, joint.min, joint.max);
    if (joint.source) {
      update(joints.get(joint.source), (value - joint.offset) / joint.gain);
      return;
    }
    joint.move(value);
    for (const follower of joints.values()) {
      if (follower.source === joint.name) follower.move(value * follower.gain + follower.offset);
    }
  }
  function redraw() {
    for (const joint of joints.values()) joint.refresh();
    updateFrustums();
    scene.redraw();
  }
  function apply(pose) {
    for (const j of joints.values()) if (!j.source) update(j, 0);
    for (const [key, angle] of Object.entries(pose.steering)) update(joints.get(key + '_steer_joint'), angle);
    redraw();
  }
  const select = presets(poses, apply);
  $('reset').onclick = () => { select(poses[0]); apply(poses[0]); };

  const groups = [
    ['Steering', /_steer_joint$/], ['Mast & head', /^(mast|head)_/],
    ['Suspension', /^(rocker|bogie)_/], ['Wheel rotation', /_wheel_joint$/], ['Other', /.*/]
  ];
  const remaining = new Set(joints.values());
  for (const [title, pattern] of groups) {
    const subset = [...remaining].filter(j => pattern.test(j.name));
    if (!subset.length) continue;
    const details = document.createElement('details');
    const summary = document.createElement('summary');
    details.open = true;
    summary.textContent = title;
    details.append(summary);
    $('groups').append(details);
    for (const joint of subset) {
      remaining.delete(joint);
      const field = document.createElement('div');
      field.className = 'joint';
      field.title = joint.name + (joint.source ? ' · coupled to ' + joint.source : '');
      const factor = joint.type === 'prismatic' ? 1000 : 180 / Math.PI;
      const unit = joint.type === 'prismatic' ? 'mm' : '°';
      const label = document.createElement('label');
      label.textContent = joint.name.replace(/(_steer|_wheel)?_joint$/, '').replaceAll('_', ' ');
      label.htmlFor = joint.name;
      const slider = document.createElement('input'), input = document.createElement('input');
      slider.type = 'range';
      slider.id = joint.name;
      input.type = 'number';
      input.setAttribute('aria-label', joint.name + ' (' + unit + ')');
      for (const control of [slider, input]) {
        control.min = joint.min * factor;
        control.max = joint.max * factor;
        control.step = 'any';
      }
      function edit(control) {
        if (Number.isFinite(control.valueAsNumber)) {
          update(joint, control.valueAsNumber / factor);
          select(null);
        }
        redraw();
      }
      slider.oninput = () => edit(slider);
      input.onchange = () => edit(input);
      slider.ondblclick = () => { slider.value = 0; edit(slider); };
      joint.refresh = () => {
        slider.value = joint.value * factor;
        input.value = Number((joint.value * factor).toFixed(1));
      };
      field.append(label, slider, input, unit);
      details.append(field);
    }
  }
  $('reset').click();
}

async function binary(file, Type = Float32Array) {
  const response = await fetch(asset(file));
  if (!response.ok) throw new Error(file + ' · HTTP ' + response.status);
  return new Type(await response.arrayBuffer());
}

function solarControl(config, setHour) {
  $('sun-controls').hidden = false;
  $('course-note').textContent = 'Mons Mouton · ' + Math.abs(config.latitude).toFixed(4) + '° S · ' +
    config.longitude.toFixed(4) + '° E';
  $('hour').oninput = () => {
    const hour = $('hour').valueAsNumber;
    const sun = setHour(hour, $('fill-light').checked, $('headlights').checked);
    const pad = v => String(v).padStart(2, '0');
    $('solar-time').textContent = pad(Math.floor(hour)) + ':' + pad(Math.round(hour%1 * 60));
    $('solar-angles').textContent = 'Azimuth ' + sun.azimuth.toFixed(1) + '° · Elevation ' +
      sun.elevation.toFixed(1) + '°';
  };
  $('hour').onpointerup = () => $('hour').blur();
  $('fill-light').onchange = $('headlights').onchange = $('hour').oninput;
  $('hour').oninput();
}

// Compile WebAssembly and load only the selected course while the rover GLB
// downloads and decodes. Other tabs never request these simulation assets.
function simulationAssets() {
  const lunar = course === 'moon', field = course === 'playground';
  return Promise.all([
    import('./vendor/mujoco.js').then(({default: load}) => load()),
    read(course === 'ramp' ? 'dynamics.xml' : course + '.xml'),
    binary('os1.bin'), (lunar || field) && binary(course+'.bin'), lunar && binary('horizon.bin'),
    lunar && binary('fines.bin', Int8Array), (lunar || field) && binary('basalt.bin', Uint8Array)
  ]);
}

function simulation(scene, {base, joints, presets:poses, courses, lidar}, assets) {
  document.querySelector('[data-course="' + course + '"]').setAttribute('aria-current', 'page');
  const lunar = course === 'moon', field = course === 'playground', config = courses[course];
  const [mj, xml, rays, heights, horizon, fines, basalt] = assets;
  if (course === 'bridge') {
    $('course-note').textContent = 'Climb 56 cm, cross the two 4 m planks, then tackle staggered slopes.';
    $('objects').textContent = 'Bridge & slopes';
  }
  const soil = heights ? createSoil(config, heights) : null;
  if (lunar) {
    solarControl(config, moonWorld(scene, config, heights, horizon, fines, basalt, base, soil));
    $('objects').textContent = 'Rocks';
  }
  if (soil) {
    $('ground-controls').hidden = false;
    $('lidar').checked = false;
    $('returns').textContent = 'Off';
  }
  // The single-thread build works on Pages without cross-origin isolation headers.
  const drive = createDrive(mj, xml, heights, soil);
  wheelForces(scene,drive);
  const playground = field && playgroundWorld(scene,config,heights,soil,drive,basalt);
  const {data, dt} = drive;
  const cameraTick = scene.stereo(drive.camera, base);
  const hfov = 2 * Math.atan(Math.tan(T.MathUtils.degToRad(drive.camera.fov/2)) * drive.camera.aspect);
  $('fov').textContent = Math.round(T.MathUtils.radToDeg(hfov)) + '° HFOV';
  const qpos = [...joints.values()].map(j => [j, drive.address(j.name)]);
  const rocker = drive.address('rocker_left_joint'), bogie = drive.address('bogie_left_joint');
  const fieldRay = soil ? terrainRay(config, heights, soil) : undefined;
  const scanner = drive.scanner(lidar, rays, fieldRay);
  $('camera-on').closest('.row').after($('frustum-controls'));
  const updateFrustums = frustumControls(scene, () => drive.stereoPoses().map(mujocoLens), drive.surfaceRay(fieldRay));
  const cloud = addCourse(scene, soil ? [] : config, rays.length / 3);
  window.addEventListener('pagehide', e => {
    if (!e.persisted) { scanner.dispose(); drive.dispose(); }
  });
  function scan(force = false) {
    if (!$('lidar').checked) return;
    const returns = scanner.update(force);
    if (!returns) return;
    cloud(returns);
    $('returns').textContent = returns.size.toLocaleString('en-US') + ' hits';
  }
  $('lidar').onchange = () => {
    if ($('lidar').checked) scan(true);
    else {
      cloud(null);
      $('returns').textContent = 'Off';
    }
  };

  let running = false, accumulator = 0, manual = null, brakeUntil = null;
  let pose, limit, atEdge = false;
  const byAngle = new Map(poses.map(p => [p.angle, p]));
  const select = presets(poses, p => {
    clearKeys();
    manual = brakeUntil = null;
    choose(p);
  });
  function target() {
    if (brakeUntil !== null) return 0;
    const speed = $('speed').valueAsNumber;
    return manual ? manual.direction * Math.abs(speed) : speed;
  }
  function refresh() {
    const speed = T.MathUtils.clamp(target(), -limit, limit);
    $('rate').textContent = speed.toFixed(2) + (pose.angle === null ? ' rad/s' : ' m/s');
    $('command').textContent = manual?.label ?? (brakeUntil !== null ? 'Braking' : running ? 'Cruise' : 'Ready');
    $('run').textContent = running ? 'Pause' : 'Run simulation';
    $('run').disabled = atEdge;
    if (atEdge) $('command').textContent = 'Edge · reset';
  }
  function choose(p) {
    pose = p;
    limit = drive.setPose(p);
    select(p);
    refresh();
  }
  function pause(reset = false) {
    clearKeys();
    running = false;
    if (reset || manual || brakeUntil !== null) {
      manual = brakeUntil = null;
      choose(poses[0]);
    } else refresh();
  }
  const clearKeys = driveKeys($('keys'), command => {
    if (atEdge) { clearKeys(); return; }
    manual = command;
    running = true;
    // Let the servos center and the wheels brake before pausing the solver.
    brakeUntil = command ? null : data.time + .75;
    choose(command ? byAngle.get(command.angle) : poses[0]);
  }, () => pause());
  $('pitch').value = lunar ? 0 : 12;
  function tilt() {
    const degrees = $('pitch').valueAsNumber;
    $('pitch-value').textContent = degrees ? Math.abs(degrees) + '° ' + (degrees > 0 ? 'down' : 'up') : 'Level';
    drive.setTilt(T.MathUtils.degToRad(degrees), !running);
  }
  $('pitch').oninput = () => { tilt(); if (!running) display(true); };
  $('pitch').onpointerup = () => $('pitch').blur();
  $('speed').oninput = refresh;
  // Return arrow keys to driving after dragging the slider with a pointer.
  $('speed').onpointerup = () => $('speed').blur();
  $('gravity').onchange = () => drive.setGravity(Number($('gravity').value));
  function display(force = false) {
    const q = data.qpos;
    if (!q.every(Number.isFinite)) throw new Error('MuJoCo returned a non-finite state');
    base.position.fromArray(q);
    base.quaternion.set(q[4], q[5], q[6], q[3]);
    for (const [joint, adr] of qpos) joint.move(q[adr]);
    if (field) playground.update(q);
    const euler = new T.Euler().setFromQuaternion(base.quaternion, 'ZYX');
    scene.track(q[0], q[1], $('follow').checked, soil ? q[2] - .92 : 0, euler.z);
    cameraTick(data.time, force);
    updateFrustums();
    $('clock').textContent = data.time.toFixed(2) + ' s';
    $('position').textContent = q[0].toFixed(3) + ' / ' + q[1].toFixed(3);
    $('heading').textContent = T.MathUtils.radToDeg(euler.z).toFixed(1) + '°';
    $('roll').textContent = T.MathUtils.radToDeg(euler.x).toFixed(1) + '°';
    $('body-pitch').textContent = T.MathUtils.radToDeg(-euler.y).toFixed(1) + '°';
    const motion = field
      ? Math.hypot(data.qvel[0],data.qvel[1]).toFixed(2)+' m/s · Pitch '+$('body-pitch').textContent
      : 'X ' + q[0].toFixed(2) + ' m';
    $('stats').textContent = motion + ' · Roll ' + $('roll').textContent + (scene.lite ? ' · CPU view' : '');
    $('articulation').textContent = T.MathUtils.radToDeg(q[rocker]).toFixed(1) + '° / ' +
      T.MathUtils.radToDeg(q[bogie]).toFixed(1) + '°';
    $('contacts').textContent = data.ncon;
    if (soil) {
      soil.flush();
      const {sinkage, rut, loaded} = soil.stats;
      $('soil-stats').textContent = $('soil').value !== 'rigid'
        ? 'Sinkage ' + Math.round(1000*sinkage) + ' mm · Deepest rut ' + Math.round(1000*rut) + ' mm'
        : 'Rigid surface · No wheel tracks';
      $('contacts').textContent = data.ncon + ' rigid · ' + loaded + ' on soil';
      if (!$('soil-moved').hidden) $('soil-moved').textContent = 'Sand moved · '+(soil.stats.moved*1000).toFixed(1)+' L';
    }
    scan(force);
  }
  $('run').onclick = () => {
    if (running) pause();
    else { running = true; refresh(); }
  };
  $('follow').onchange = () => { if ($('follow').checked) $('home').click(); };
  $('restart').onclick = () => {
    atEdge = false;
    pause(true);
    drive.reset($('soil').value !== 'rigid', field ? playground.start() : undefined);
    tilt();
    accumulator = 0;
    display(true);
    const angle = $('angle').value;
    scene.home(field && ['tracks','map'].includes(angle) ? angle : 'iso');
  };
  if (soil) $('soil').onchange = () => $('restart').click();
  $('restart').click();
  return elapsed => {
    if (!running) return;
    accumulator += elapsed;
    const speed = target();
    if (accumulator < dt) return;
    while (accumulator >= dt) {
      drive.step(speed);
      accumulator -= dt;
    }
    drive.measureForces();
    display();
    // The coarse skyline beyond the active height field is visual context.
    // Pause at the perimeter. Reset returns the rover to its launch pad.
    if (soil && Math.max(Math.abs(data.qpos[0]), Math.abs(data.qpos[1])) > config.half - 2.5) {
      atEdge = true;
      pause();
    }
    if (brakeUntil !== null && data.time >= brakeUntil) pause();
  };
}

async function animation(scene) {
  const {scene:object, animations} = await glb('wheels.glb', scene.lite);
  object.rotation.x = Math.PI / 2;
  const mixer = new T.AnimationMixer(object);
  const clip = animations[0];
  mixer.clipAction(clip).play();
  scene.show(object);
  let playing = false;
  $('scrub').max = clip.duration;
  function seek(t) {
    mixer.setTime(t);
    $('scrub').value = t;
    $('elapsed').textContent = t.toFixed(2) + ' / ' + clip.duration.toFixed(2) + ' s';
    scene.redraw();
  }
  function toggle(value) {
    playing = value;
    $('play').textContent = playing ? 'Pause' : 'Play animation';
  }
  $('play').onclick = () => toggle(!playing);
  $('scrub').oninput = e => { toggle(false); seek(e.target.valueAsNumber); };
  $('rewind').onclick = () => { toggle(false); seek(0); };
  seek(0);
  $('stats').textContent = 'GLB · ' + clip.duration.toFixed(1) + ' s loop';
  return elapsed => {
    if (playing) seek((mixer.time + elapsed * Number($('pace').value)) % clip.duration);
  };
}

function failed(error) {
  console.error(error);
  $('loading').hidden = false;
  $('loading').textContent = 'Could not display the rover. ' + error.message;
}

// Scripted runs can advance the same simulation clock between renders.
// MuJoCo always integrates at the timestep specified by the model.
export let step;

async function start() {
  const scene = viewport(course);
  if (mode !== 'explore') {
    const file = mode === 'clip' ? 'glb/promise.glb' : 'mujoco/promise.xml';
    $('file').href = $('file').href.replace(/ros2\/promise_description\/urdf\/.+$/, file);
    $('file').textContent = file;
  }
  if (mode === 'clip') step = await animation(scene);
  else {
    const [rover, assets] = await Promise.all([robot(scene.lite), mode === 'mujoco' && simulationAssets()]);
    scene.show(rover.base);
    $('stats').textContent = rover.joints.size + ' joints · ' + rover.links.size + ' frames';
    if (mode === 'mujoco') step = simulation(scene, rover, assets);
    else explorer(scene, rover);
  }
  if (scene.lite && mode !== 'mujoco') $('stats').textContent += ' · CPU view';
  $(mode).hidden = false;
  $('loading').hidden = true;
  let last = performance.now();
  function frame(now) {
    try {
      step?.(Math.min(Math.max(0, now - last) / 1000, course ? .25 : .1));
      last = now;
      scene.draw();
      requestAnimationFrame(frame);
    } catch (error) { failed(error); }
  }
  requestAnimationFrame(frame);
  // A tab left open across deployments should pick up edits to included URDF files too.
  if (mode === 'explore') setInterval(async () => {
    if (document.hidden) return;
    try {
      const response = await fetch('version.txt', {cache: 'no-store'});
      if (response.ok && (await response.text()).trim() !== document.body.dataset.version) location.reload();
    } catch { /* Keep the working local scene if disconnected. */ }
  }, 60000);
}

start().catch(failed);
