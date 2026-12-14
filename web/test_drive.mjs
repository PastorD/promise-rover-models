import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import load from '@mujoco/mujoco';
import { manualCommand } from './site/controls.js';
import { createDrive } from './site/drive.js';

const asset = file => readFileSync(new URL('../.build-pages/' + file, import.meta.url));
const drive = createDrive(await load(), asset('dynamics.xml').toString());
const {data, dt} = drive;
const {presets, ramp, lidar} = JSON.parse(asset('model.json'));
const byAngle = angle => presets.find(p => p.angle === angle);
function heading(q) {
  return Math.atan2(2 * (q[3]*q[6] + q[4]*q[5]), 1 - 2 * (q[5]**2 + q[6]**2));
}
for (const pose of presets) {
  drive.reset();
  drive.setPose(pose);
  for (let i = 0; i < Math.round(12 / dt); i++) {
    // Replay the original native forward command, including its 2 s settle and 2 s acceleration.
    const factor = pose.angle === 0 ? Math.max(0, Math.min(1, (data.time - 2) / 2)) : 1;
    drive.step(.10 * factor);
  }
  const q = data.qpos, yaw = heading(q);
  console.log(pose.label, 'x', q[0], 'y', q[1], 'yaw', yaw);
  assert(q.every(Number.isFinite) && data.ncon > 0);
  if (pose.angle === 0) {
    // Native 12 s forward run recorded by scripts/validate.py.
    assert(Math.abs(q[0] - .86149) < .01 && Math.abs(q[1]) < .01);
  } else if (pose.angle === null) {
    assert(Math.abs(yaw) > .25 && Math.hypot(q[0], q[1]) < .18);
  } else {
    assert(q[0] > .4 && yaw * Math.sign(pose.steering.front_left) > .05);
  }
}

// Steering at rest, combined throttle and steering, and opposite spins.
for (const [keys, angle, sign] of [['a',30,0], ['d',-30,0], ['wa',30,1], ['sd',-30,-1],
                                   ['q',null,1], ['e',null,-1]]) {
  const cmd = manualCommand(new Set(keys));
  assert.equal(cmd.angle, angle);
  assert.equal(cmd.direction, sign);
  drive.reset();
  drive.setPose(byAngle(cmd.angle));
  for (let i = 0; i < Math.round(3 / dt); i++) drive.step(cmd.direction);
  const q = data.qpos;
  assert(data.ctrl.every(value => Math.abs(value) <= 4.00001));
  if (angle === null) {
    assert(sign * heading(q) > .5 && Math.hypot(q[0], q[1]) < .15);
  } else {
    assert(q[drive.address('front_left_steer_joint')] * Math.sign(angle) > .1);
    if (sign) assert(q[0] * sign > .5 && heading(q) * sign * Math.sign(angle) > .05);
    else assert(Math.hypot(q[0], q[1]) < .05);
  }
}

drive.reset();
assert(drive.setPose(byAngle(0)) >= 1);
const buffer = asset('os1.bin');
const scanner = drive.scanner(lidar, new Float32Array(buffer.buffer, buffer.byteOffset, buffer.length / 4));
const scan = scanner.update();
assert(scan.size > 10000);
assert.equal(scanner.update(), null);
let onRamp = 0;
const [a, b, c, d] = ramp.profile, [lo, hi] = ramp.sides;
for (let i = 0; i < scan.size; i++) {
  const [x, y, z] = scan.points.subarray(i*3, i*3+3);
  if (!scan.hits[i]) {
    assert(Math.abs(z) < 1e-4);
    continue;
  }
  const top = b[1] * Math.min(1, (x-a[0]) / (b[0]-a[0]), (d[0]-x) / (d[0]-c[0]));
  assert(y >= lo - 1e-4 && y <= hi + 1e-4 && z >= -1e-4 && z <= top + 1e-4);
  assert(Math.min(Math.abs(z-top), Math.abs(y-lo), Math.abs(y-hi)) < 1e-4);
  onRamp++;
}
assert(onRamp > 100);
console.log('OS1 returns', scan.size, 'on ramp', onRamp);

// Check actual contact pairs for the entire crossing at the new slider maximum.
const obstacle = data.geom('left_ramp').id;
const left = ['front', 'middle', 'rear'].map(name => data.geom(name + '_left_wheel_collision_0'));
const touched = new Set(), peaks = [0, 0, 0];
let firstContact, lastScan, scans = 0;
for (let i = 0; i < Math.round(10 / dt); i++) {
  drive.step(1);
  const current = scanner.update();
  if (current) { lastScan = current; scans++; }
  const contacts = data.contact;
  for (let k = 0; k < data.ncon; k++) {
    const contact = contacts.get(k);
    if (contact.geom1 === obstacle || contact.geom2 === obstacle) {
      firstContact ??= data.qpos[0];
      touched.add(contact.geom1 === obstacle ? contact.geom2 : contact.geom1);
    }
    contact.delete();
  }
  contacts.delete();
  left.forEach((wheel, j) => { peaks[j] = Math.max(peaks[j], wheel.xpos[2]); });
}
console.log('Ramp contact at', firstContact, 'm, left wheel heights', peaks);
assert(Math.abs(firstContact - 2) < .06);
assert.deepEqual(touched, new Set(left.map(w => w.id)));
assert(peaks.every(z => z > .37) && data.qpos[0] > 8);
assert.equal(scans, 10 * lidar.rate_hz);
assert(lastScan.size > 0 && !lastScan.hits.subarray(0, lastScan.size).some(Boolean));
drive.reset();
assert.equal(scanner.update(true).size, scan.size);
scanner.dispose();
