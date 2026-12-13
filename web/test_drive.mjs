import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import load from '@mujoco/mujoco';
import { createDrive } from './site/drive.js';

const asset = file => readFileSync(new URL('../.build-pages/' + file, import.meta.url), 'utf8');
const drive = createDrive(await load(), asset('dynamics.xml'));
const {presets} = JSON.parse(asset('model.json'));
for (const pose of presets) {
  drive.reset();
  drive.setPose(pose);
  for (let i = 0; i < Math.round(12 / drive.dt); i++) drive.step(.10);
  const q = drive.data.qpos;
  const yaw = Math.atan2(2 * (q[3]*q[6] + q[4]*q[5]), 1 - 2 * (q[5]**2 + q[6]**2));
  console.log(pose.label, 'x', q[0], 'y', q[1], 'yaw', yaw);
  assert(q.every(Number.isFinite) && drive.data.ncon > 0);
  if (pose.label === 'Default') {
    // Native 12 s forward run recorded by scripts/validate.py.
    assert(Math.abs(q[0] - .86149) < .01 && Math.abs(q[1]) < .01);
  } else if (pose.label === 'In place') {
    assert(Math.abs(yaw) > .25 && Math.hypot(q[0], q[1]) < .18);
  } else {
    assert(q[0] > .4 && yaw * Math.sign(pose.steering.front_left) > .05);
  }
}
