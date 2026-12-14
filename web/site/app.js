import * as T from 'three';
import { createDrive } from './drive.js';
import { viewport } from './scene.js';
import { glb, read, robot } from './robot.js';

const $ = id => document.getElementById(id);
const mode = ['mujoco', 'clip'].find(name => new URLSearchParams(location.search).get('view') === name) ?? 'explore';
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

function explorer(scene, {joints, links, presets:poses}) {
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

async function simulation(scene, {base, joints, presets:poses}) {
  $('loading').textContent = 'Starting MuJoCo WebAssembly…';
  const [{default: load}, xml] = await Promise.all([import('./vendor/mujoco.js'), read('dynamics.xml')]);
  // The single-thread build works on Pages without cross-origin isolation headers.
  const drive = createDrive(await load(), xml);
  const {data, dt} = drive;
  const qpos = [...joints.values()].map(j => [j, drive.address(j.name)]);
  let turning;
  function change(pose) {
    drive.setPose(pose);
    turning = pose.wheels.middle_left * pose.wheels.middle_right < 0;
    $('speed').oninput();
  }
  presets(poses, change);
  $('speed').oninput = () => {
    $('rate').textContent = Number($('speed').value).toFixed(2) + (turning ? ' rad/s' : ' m/s');
  };
  change(poses[0]);
  $('gravity').onchange = () => drive.setGravity(Number($('gravity').value));
  let running = false, accumulator = 0;
  function toggle(value) {
    running = value;
    $('run').textContent = running ? 'Pause' : 'Run simulation';
  }
  function display() {
    const q = data.qpos;
    if (!q.every(Number.isFinite)) throw new Error('MuJoCo returned a non-finite state');
    base.position.fromArray(q);
    base.quaternion.set(q[4], q[5], q[6], q[3]);
    for (const [joint, adr] of qpos) joint.move(q[adr]);
    scene.track(q[0], q[1], $('follow').checked);
    $('clock').textContent = data.time.toFixed(2) + ' s';
    $('position').textContent = q[0].toFixed(3) + ' / ' + q[1].toFixed(3);
    const yaw = new T.Euler().setFromQuaternion(base.quaternion, 'ZYX').z;
    $('heading').textContent = T.MathUtils.radToDeg(yaw).toFixed(1) + '°';
    $('contacts').textContent = data.ncon;
  }
  $('run').onclick = () => toggle(!running);
  $('follow').onchange = () => { if ($('follow').checked) $('home').click(); };
  $('restart').onclick = () => {
    toggle(false);
    drive.reset();
    accumulator = 0;
    display();
    $('home').click();
  };
  $('restart').click();
  return elapsed => {
    if (!running) return;
    accumulator += elapsed;
    const speed = Number($('speed').value);
    while (accumulator >= dt) {
      drive.step(speed);
      accumulator -= dt;
    }
    display();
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

async function start() {
  const scene = viewport();
  let step;
  if (mode !== 'explore') {
    const file = mode === 'clip' ? 'glb/promise.glb' : 'mujoco/promise.xml';
    $('file').href = $('file').href.replace(/ros2\/promise_description\/urdf\/.+$/, file);
    $('file').textContent = file;
  }
  if (mode === 'clip') step = await animation(scene);
  else {
    const rover = await robot(scene.lite);
    scene.show(rover.base);
    $('stats').textContent = rover.joints.size + ' joints · ' + rover.links.size + ' frames';
    if (mode === 'mujoco') {
      $('stats').textContent = 'WebAssembly · 12 actuators';
      step = await simulation(scene, rover);
    } else explorer(scene, rover);
  }
  if (scene.lite) $('stats').textContent += ' · CPU view';
  $(mode).hidden = false;
  $('loading').hidden = true;
  let last = performance.now();
  function frame(now) {
    try {
      step?.(Math.min(Math.max(0, now - last) / 1000, .1));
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
