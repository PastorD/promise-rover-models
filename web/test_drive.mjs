import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import load from '@mujoco/mujoco';
import { BufferAttribute, BufferGeometry, Group, Mesh, Vector3 } from 'three';
import { manualCommand } from './site/controls.js';
import { frustum, mujocoLens, opticalLens } from './site/frustums.js';
import { frontLights, radiantIntensity } from './site/lamps.js';
import { rockField } from './site/rocks.js';
import { sunPosition, sunlight, lightGrid, filterShadow, terrainLight, regolith } from './site/solar.js';
import { terrainRay } from './site/heightfield.js';
import { gridIndices, trackSurface } from './site/tracks.js';
import { beachSand, createSoil, looseSand, lunarSoil, subdivisions } from './site/soil.js';
import { createDrive } from './site/drive.js';

const asset = file => readFileSync(new URL('../.build-pages/' + file, import.meta.url));
const mj = await load();
const drive = createDrive(mj, asset('dynamics.xml').toString());
const {data, dt} = drive;
const {presets, courses, lidar} = JSON.parse(asset('model.json'));
const [ramp] = courses.ramp;
const byAngle = angle => presets.find(p => p.angle === angle);
function checkStaticForces(sim) {
  sim.reset();
  sim.setPose(byAngle(0));
  for (let i=0; i<Math.round(3/sim.dt); i++) sim.step(0);
  sim.measureForces();
  assert.deepEqual(sim.hubs.map(w=>w.label),['FL','FR','ML','MR','RL','RR']);
  assert(sim.hubs.every(w=>w.force[2]>0 && w.center.every(Number.isFinite)));
  const load = sim.hubs.reduce((sum,w)=>sum+w.force[2],0);
  assert(Math.abs(load-900.55*1.62)<15, 'Upward wheel reactions must balance rover weight, got '+load);
  sim.reset();
  assert(sim.hubs.every(w=>w.force.every(x=>x===0)));
}
checkStaticForces(drive);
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
const rays = new Float32Array(buffer.buffer, buffer.byteOffset, buffer.length/4);
const subset = rays.filter((_, i) => Math.floor(i/3) % 32 === 0);

// Independently trace each beam through MuJoCo, bypassing the batch mask.
// Check the return order and finite floor edges as well as obstacle ranges.
function checkRanges(sim, terrain) {
  const scanner = sim.scanner(lidar,subset,terrain);
  const {size,points} = scanner.update(true);
  const site = sim.data.site(lidar.frame), origin = site.xpos.slice(), R = site.xmat.slice();
  const ray = sim.surfaceRay(terrain);
  let count = 0;
  for (let i=0; i<subset.length; i+=3) {
    const direction = [0,3,6].map(k => R[k]*subset[i]+R[k+1]*subset[i+1]+R[k+2]*subset[i+2]);
    const d = ray(origin,direction,lidar.max_range_m);
    if (d<lidar.min_range_m || !Number.isFinite(d)) continue;
    for (let j=0; j<3; j++) {
      assert.equal(points[3*count+j],Math.fround(origin[j]+direction[j]*d),'OS1 beam '+i/3);
    }
    count++;
  }
  assert.equal(size,count);
  site.delete();
  scanner.dispose();
}

checkRanges(drive);
const scanner = drive.scanner(lidar, rays);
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
const rocker = drive.address('rocker_left_joint'), bogie = drive.address('bogie_left_joint');
let firstContact, lastScan, scans = 0, maxRocker = 0, maxBogie = 0;
for (let i = 0; i < Math.round(10 / dt); i++) {
  drive.step(1);
  maxRocker = Math.max(maxRocker, Math.abs(data.qpos[rocker]));
  maxBogie = Math.max(maxBogie, Math.abs(data.qpos[bogie]));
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
assert(maxRocker > .1 && maxBogie > .2);
assert(peaks.every(z => z > .69) && data.qpos[0] > 8);
assert.equal(scans, 10 * lidar.rate_hz);
assert(lastScan.size > 0 && !lastScan.hits.subarray(0, lastScan.size).some(Boolean));
drive.reset();
assert.equal(scanner.update(true).size, scan.size);
scanner.dispose();

// Left pinhole camera in MJCF convention. A tilt moves the optical axis and origin.
const cam = drive.camera;
const level = cam.pose().position.slice();
assert(Math.abs(cam.fov-43) < .01 && cam.aspect === 16/9);
assert(Math.abs(level[1]-.036) < .001 && cam.pose().rotation[2] < -.99);

// Both camera conventions must produce the same level, 70° horizontal view.
const pair = drive.stereoPoses().map(mujocoLens);
assert(Math.abs(pair[0].origin.y-pair[1].origin.y-.4)<1e-6);
const tanX = Math.tan(35*Math.PI/180), tanY = tanX*9/16;
for (const lens of pair) {
  const frame = new Group();
  frame.position.copy(lens.origin);
  frame.rotation.set(-Math.PI/2,0,-Math.PI/2,'ZYX');
  const optical = opticalLens({frame,tanX,tanY});
  for (const key of ['origin','forward','right','up']) assert(lens[key].distanceTo(optical[key])<1e-6);
  const short = frustum(lens,.75);
  assert.equal(short.contacts.length,0);
  const corners = short.edges.filter(([a]) => a === lens.origin);
  assert.equal(corners.length,4);
  for (const [,point] of corners) {
    const d = point.clone().sub(lens.origin);
    assert(Math.abs(d.x-.75)<1e-6 && Math.abs(Math.abs(d.y)-.75*tanX)<1e-6);
    assert(Math.abs(Math.abs(d.z)-.75*tanY)<1e-6);
  }
  // On level ground the near boundary is set by the bottom image row.
  const footprint = frustum(lens,7).contacts.flat();
  assert(footprint.length && footprint.every(p => Math.abs(p.z)<1e-6));
  const distances = footprint.map(p => p.x-lens.origin.x);
  assert(Math.abs(Math.min(...distances)-lens.origin.z/tanY)<1e-5);
  assert(Math.abs(Math.max(...distances)-7)<1e-6);
}
function terrainFootprint(sim, fieldRay) {
  const lens = mujocoLens(sim.stereoPoses()[0]);
  const points = frustum(lens,7,sim.surfaceRay(fieldRay)).contacts.flat();
  assert(points.length && points.every(p => p.toArray().every(Number.isFinite)));
  return points.map(p => p.z);
}
assert(Math.abs(Math.max(...terrainFootprint(drive))-.46)<1e-5);
drive.setTilt(Math.PI/6, true);
checkRanges(drive);
const tilted = cam.pose();
assert(tilted.position[2] < level[2] && Math.abs(tilted.rotation[8]-.5) < 1e-5);
for (const lens of drive.stereoPoses().map(mujocoLens)) {
  assert(Math.abs(lens.forward.z+.5)<1e-6);
  assert(frustum(lens,3).contacts.length>0);
}

const bridge = createDrive(mj, asset('bridge.xml').toString());
checkStaticForces(bridge);
const ids = courses.bridge.map(part => bridge.data.geom(part.name).id);
bridge.reset();
assert(Math.abs(Math.max(...terrainFootprint(bridge))-.56)<1e-5);
bridge.setTilt(Math.PI/15, true);
checkRanges(bridge);
bridge.setPose(byAngle(0));
const crossed = new Set();
for (let i=0; i<Math.round(30/dt); i++) {
  bridge.step(.8);
  if (i % 10) continue;
  const contacts = bridge.data.contact;
  for (let j=0; j<bridge.data.ncon; j++) {
    const pair = contacts.get(j);
    for (const geom of [pair.geom1, pair.geom2]) if (ids.includes(geom)) crossed.add(geom);
    pair.delete();
  }
  contacts.delete();
}
assert.deepEqual(crossed, new Set(ids));
assert(bridge.data.qpos[0] > 20 && Math.abs(bridge.data.qpos[1]) < 1);
console.log('Crossed both planks, approach, exit and staggered slopes');

const moon = courses.moon, raw = asset('moon.bin');
// A horizontal ray clears the original flat grid, but must still see sand
// pushed above it in another block. Check both directions and the range cap.
{
  const config = {n:25, half:12, low:0, span:1};
  const patches = [], m = subdivisions;
  const bank = new Float32Array((m+1)**2);
  for (let j=0; j<=m; j++) bank[j*(m+1)+m/2] = .125;
  bank.top = .125;
  patches[12*24+12] = bank;
  const ray = terrainRay(config,new Float32Array(25**2),{patches,maxRise:.125,flush() {}});
  for (const sign of [-1,1]) {
    const start = [.5-sign*11,.5,.0625], dir = [sign,0,0];
    assert(Math.abs(ray(start,dir,0,22)-(11-.5/m))<1e-8);
    assert.equal(ray(start,dir,0,10),Infinity);
  }
}
// Integrate the angular intensity over one hemisphere, in W/sr × sr.
let power = 0;
for (let i=0; i<10000; i++) power += radiantIntensity((i+.5)/10000)*2*Math.PI/10000;
assert(Math.abs(power-32) < .001);
assert.equal(radiantIntensity(Math.cos(50*Math.PI/180)), 0);
assert(radiantIntensity(Math.cos(45*Math.PI/180)) > 0);
assert.equal(moon.lenses.length, 2);
const chassis = new Group();
chassis.position.z = .92;
const lamps = frontLights(chassis, moon.lenses, null, null, true);
lamps.set(true, 0);
lamps.prepare();
for (const [i, panel] of chassis.children.entries()) {
  assert.equal(panel.geometry.attributes.position.count, 9*2*3);
  const p = lamps.uniforms.lampOrigin.value[i], axis = lamps.uniforms.lampAim.value[i];
  assert(p.x > .8 && p.x < .9 && p.z > .72 && p.z < .8 && p.y*(1-2*i) > .35);
  assert(axis.x > .95 && axis.z < -.2 && Math.abs(axis.y) < .03);
}
const lit = lamps.sample(3,0,0,0,0,1);
assert(lit > lamps.sample(6,0,0,0,0,1) && lit > 0);
assert.equal(lamps.sample(-3,0,0,0,0,1), 0);
chassis.position.x = 2;
chassis.rotation.set(0,.25,Math.PI/2,'ZYX');
lamps.prepare();
const hit = new Vector3(3,0,-.92).applyMatrix4(chassis.matrixWorld);
const up = new Vector3(0,0,1).transformDirection(chassis.matrixWorld);
assert(Math.abs(lamps.sample(...hit, ...up)-lit) < 1e-6);
lamps.set(false, 0);
assert.equal(lamps.sample(...hit, ...up), 0);
assert(chassis.children.every(panel => !panel.visible));
console.log('Both chassis lights, beam power, falloff and moving mounts passed');
const heights = new Float32Array(raw.buffer, raw.byteOffset, raw.length/4);
assert.equal(heights.length, moon.n**2);
assert.equal(asset('horizon.bin').length, moon.rings.length * moon.ringSide * 4 * 4);
assert.equal((moon.n-1)%moon.ringSide, 0);
for (const [i, r] of moon.rings.entries()) {
  const before = i === 0 ? moon.half : moon.rings[i-1];
  const aspect = (r-before)/(2*r/moon.ringSide);
  assert(aspect > .4 && aspect < 2, 'Stretched skyline triangles');
}
assert.equal(asset('fines.bin').length, 512*512*2);
const basalt = asset('basalt.bin');
assert.equal(basalt.length, 512*256*4);
const blocks = [];
rockField({show:obj => blocks.push(obj)}, moon.rocks, basalt);
assert.equal(blocks.length, moon.rocks.length);
const material = blocks[0].levels[0].object.material;
for (const map of [material.map, material.normalMap, material.displacementMap]) {
  const {data, width, height} = map.image;
  let lo = 255, hi = 0;
  for (let i=0; i<data.length; i+=data.length/(width*height)) {
    lo = Math.min(lo, data[i]);
    hi = Math.max(hi, data[i]);
  }
  assert(hi-lo > 80, 'Expected textured basalt');
}
assert(material.displacementScale > 0 && !material.flatShading);
for (const [i, block] of blocks.entries()) {
  const counts = block.levels.map(({object}) => {
    assert.equal(object.material, material);
    assert(object.geometry.attributes.normal.array.every(Number.isFinite));
    return object.geometry.index.count/3;
  });
  assert(counts[0] > counts[1] && counts[1] > counts[2] && counts[2] <= 320);
  if (moon.rocks[i][3] >= .36) assert(counts[0] >= 4000 && counts[0] <= 5000);
}
console.log('Validated shared albedo, normal and displacement maps and rock detail budgets');

const field = terrainRay(moon, heights);
const rover = createDrive(mj, asset('moon.xml').toString(), heights);
checkStaticForces(rover);
rover.reset();
const lunarFootprint = terrainFootprint(rover,field);
assert(Math.min(...lunarFootprint)<-.1 && Math.max(...lunarFootprint)>.1);
rover.setPose(byAngle(0));
const native = rover.scanner(lidar, subset);
const fast = rover.scanner(lidar, subset, field);
function compareLidar() {
  const a = native.update(true), b = fast.update(true);
  assert(a.size > 500 && a.size === b.size);
  assert.deepEqual(a.hits.subarray(0,a.size), b.hits.subarray(0,b.size));
  for (let j=0; j<3*a.size; j++) assert(Math.abs(a.points[j]-b.points[j]) < 1e-4);
  console.log('Matched', a.size, 'lunar hits against MuJoCo');
}
compareLidar();
let motion = 0;
for (let i=0; i<Math.round(20/dt); i++) {
  rover.step(.8);
  motion = Math.max(motion, Math.abs(rover.data.qpos[rover.address('bogie_left_joint')]));
}
assert(rover.data.qpos[0] > 12 && rover.data.ncon > 0 && motion > .04);
compareLidar();
native.dispose();
fast.dispose();

// In the deformable mode only wheel-ground contact is supplied by SCM.
const soil = createSoil(moon,heights);
const scm = createDrive(mj,asset('moon.xml').toString(),heights,soil);
const terrain = terrainRay(moon,heights,soil);
scm.reset();
scm.setPose(byAngle(0));
const initial = scm.data.qpos.slice();
function press(z) {
  scm.data.qpos.set(initial);
  scm.data.qpos[2] = z;
  scm.data.qvel.fill(0);
  scm.step(0);
  return {...soil.stats};
}
const first = press(.887), deep = press(.879);
assert(first.loaded === 6 && first.load > 0 && deep.load > first.load);
const residual = 1-(lunarSoil.kPhi+lunarSoil.kc/.34)/lunarSoil.elastic;
assert(Math.abs(deep.rut/deep.sinkage-residual) < .001);
assert.equal(press(.92).load, 0);
assert.equal(press(.887).load, 0, 'The same pose clears the previously compacted soil');
const repeat = press(.879);
assert(Math.abs(deep.load-repeat.load)<.1 && deep.rut === repeat.rut);
assert(press(.865).rut > deep.rut);

function advance(speed,seconds) {
  for (let i=0; i<Math.round(seconds/scm.dt); i++) scm.step(speed);
  assert(scm.data.qpos.every(Number.isFinite));
}
scm.reset();
advance(0,3);
const settled = soil.stats.rut;
advance(0,2);
scm.measureForces();
assert(Math.abs(scm.hubs.reduce((s,w)=>s+w.force[2],0)-soil.stats.load)<1e-6);
assert(Math.abs(soil.stats.load-900.55*1.62)<15 && soil.stats.loaded === 6);
assert.equal(scm.data.ncon,0,'No duplicate rigid ground reactions');
assert(Math.abs(soil.stats.rut-settled)<1e-5 && Math.abs(scm.data.qpos[0])<.01);

// Ranges change inside both tracks, including across tile boundaries.
function depression(x,y,dx=0) {
  const from = [x,y,1], ray = [dx,0,-1];
  return terrain(from,ray,0,3)-field(from,ray,0,3);
}
scm.reset();
advance(.8,5);
assert(scm.data.qpos[0]>2 && scm.data.qpos[0]<3.5);
const leftRut = depression(0,1.0625);
assert(leftRut>.003 && leftRut<.04 && depression(0,-1.0625)>.003);
assert.equal(depression(0,0),0);
for (const sign of [-1,1]) assert(depression(sign*.25,1.0625,-sign*.25)>.003);
const row = (moon.n-1)/2;
for (const patch of [soil.patches[(row+4)*(moon.n-1)+row],soil.patches[(row+4)*(moon.n-1)+row-1]]) {
  assert(patch && patch.length === (subdivisions+1)**2);
}
const path = Array.from({length:80}, (_,i) => depression((i-40)*soil.step,1.0625));
assert(Math.max(...path)-Math.min(...path)>.001, 'Tread relief should survive repeated passes');
advance(.8,1);
assert.equal(depression(0,1.0625),leftRut);
scm.reset(false);
assert.equal(depression(0,1.0625),0);
advance(.8,1);
assert(scm.data.ncon > 0 && soil.stats.rut === 0 && !soil.patches.some(Boolean));
scm.reset(true);
scm.setPose(byAngle(null));
advance(.5,4);
assert(heading(scm.data.qpos)>1 && Math.hypot(...scm.data.qpos.slice(0,2))<.25);
assert(soil.stats.rut>0);
scm.dispose();
console.log('SCM load, reloading, persistent wheel tracks, lidar, reset, rigid mode and pivot passed');

function testPlayground(config) {
  const {n, lanes, sections, run, deck} = config;
  const bytes = asset('playground.bin');
  const samples = new Float32Array(bytes.buffer, bytes.byteOffset, bytes.length/4);
  assert.equal(samples.length, n*n);
  const soil = createSoil(config,samples);
  const drive = createDrive(mj,asset('playground.xml').toString(),samples,soil);
  const ray = terrainRay(config,samples,soil);
  const z = (x,y) => 4-ray([x,y,4],[0,0,-1],0,8);
  const [bands,moguls,...ramps] = lanes;
  const {toe,spawn} = sections[0];
  assert.deepEqual(ramps.map(l => l.angle),[5,15,25]);
  for (const lane of ramps) {
    const slope = (z(toe+run-1,lane.y)-z(toe+1,lane.y))/(run-2);
    assert(Math.abs(Math.atan(slope)*180/Math.PI-lane.angle)<1e-4);
    assert(Math.abs(z(toe+run+deck/2,lane.y)-lane.height)<1e-6);
    assert.equal(z(toe+2*run+deck+.1,lane.y),0);
  }
  assert.deepEqual(sections.map(s => s.wavelength.toFixed(2)),['0.53','1.19','2.79']);
  for (const s of sections) {
    for (const lane of [bands,moguls]) {
      assert.equal(z(s.spawn-1.2,lane.y),0);
      assert.equal(z(s.spawn+1.2,lane.y),0);
      assert.equal(z(s.end+.1,lane.y),0);
    }
    for (let i=0; i<s.cycles; i++) {
      const crest = s.toe+(i+.5)*s.wavelength;
      for (const side of [-1,1]) assert(z(crest,bands.y+side*1.065)>.94*s.height);
      const left = z(crest,moguls.y+1.065), right = z(crest,moguls.y-1.065);
      assert(Math.abs(left-right)>.75*s.height,'Mogul rows must be out of phase');
      assert(z(crest-.5*s.wavelength,bands.y)<.05*s.height);
    }
  }

  // Check the two pressure laws under identical loads and on identical geometry.
  drive.setPose(byAngle(0));
  drive.reset(true,{x:spawn,y:bands.y,properties:beachSand});
  const sandFootprint = terrainFootprint(drive,ray);
  assert(Math.max(...sandFootprint)-Math.min(...sandFootprint)>.02);
  const y = bands.y+1.0625, ruts = [];
  for (const properties of [beachSand,lunarSoil]) {
    const start = {x:spawn,y:bands.y,properties};
    drive.reset(true,start);
    drive.data.qpos[2] = .879;
    drive.step(0);
    const {kc,kPhi,exponent,elastic} = properties;
    const {sinkage,rut,loaded} = soil.stats;
    assert.equal(loaded,6);
    assert(Math.abs(rut-(sinkage-(kc/.34+kPhi)*sinkage**exponent/elastic))<1e-6);
    drive.reset(true,start);
    assert.equal(z(spawn,y),0);
    for (let i=0; i<Math.round(6/drive.dt); i++) drive.step(.8);
    assert(drive.data.qpos.every(Number.isFinite) && drive.data.qpos[0]>toe+1);
    assert(z(spawn,y)<-.003 && z(spawn,bands.y)===0);
    assert(z(toe+sections[0].wavelength/2,y)<sections[0].height-.003);
    for (const dx of [-.3,.3]) assert(ray([spawn-dx,y,1],[dx,0,-1],0,2)>1.003);
    ruts.push(z(spawn,y));
  }
  assert(Math.abs(ruts[0]-ruts[1])>.001);
  drive.reset(true,{x:sections[2].spawn,y:moguls.y,properties:beachSand});
  assert.equal(z(spawn,y),0);
  assert(!soil.patches.some(Boolean));

  // A range return above the original surface distinguishes a real berm
  // from darkening a texture or simply lowering columns in the wheel path.
  const virgin = terrainRay(config,samples);
  const rise = (x,y) => z(x,y)-(4-virgin([x,y,4],[0,0,-1],0,8));
  // Use the real mesh observer and verify the padded samples against direct
  // lookups, including slopes across terrain block and SCM tile boundaries.
  const ground = new Group(), block = 64, indices = gridIndices(block);
  const blocks = ((n-1)/block)**2;
  for (let i=0; i<blocks; i++) {
    const g = new BufferGeometry().setIndex(new BufferAttribute(indices.slice(),1));
    ground.add(new Mesh(g));
  }
  trackSurface(soil,ground,config,null,null,block);
  for (const gravity of [1.62,9.81]) {
    drive.setGravity(gravity);
    drive.reset(true,{x:spawn,y:bands.y,properties:looseSand});
    for (let i=0; i<Math.round(3/drive.dt); i++) drive.step(.8);
    drive.measureForces();
    const front = drive.hubs[0].center;
    const wedge = Array.from({length:25},(_,i) => rise(front[0]+.1+i*soil.step,front[1]));
    assert(Math.max(...wedge)>.01, 'Wheel should push sand ahead');
    for (let i=0; i<Math.round(6/drive.dt); i++) drive.step(.8);
    assert(drive.data.qpos[0]>toe+2 && soil.stats.moved>.05);
    const profile = Array.from({length:50},(_,i)=>z(toe+i*soil.step,y));
    assert(Math.max(...profile)-Math.min(...profile)<sections[0].height*.6, 'Band should flatten');
    assert(z(spawn,y)<-.025);
    const tiles = ground.children.slice(0,blocks);
    assert(tiles.filter(t=>t.geometry.index.array.some((v,i)=>v!==indices[i])).length>1);
    for (const mesh of ground.children.slice(blocks)) {
      const {position,rut} = mesh.geometry.attributes;
      for (let k=0; k<position.count; k++) {
        const x = Math.round((position.getX(k)+config.half)/soil.step);
        const y = Math.round((position.getY(k)+config.half)/soil.step);
        const depth = soil.depthAt, gap = 2*soil.step;
        assert.equal(rut.getZ(k),depth(x,y));
        assert.equal(rut.getX(k),Math.fround((depth(x+1,y)-depth(x-1,y))/gap));
        assert.equal(rut.getY(k),Math.fround((depth(x,y+1)-depth(x,y-1))/gap));
      }
    }
    // Axles use different tracks, so search for the bank on each shoulder.
    for (const side of [-1,1]) {
      const bank = Array.from({length:28},(_,i)=>z(spawn,y+side*(.15+i*soil.step)));
      assert(Math.max(...bank)>.02);
    }
  }

  const {pile} = config;
  const start = {x:pile.spawn,y:0,properties:beachSand};
  drive.setGravity(1.62);
  drive.reset(true,start);
  assert.equal(soil.stats.moved,0);
  assert.equal(ground.children.length,blocks);
  for (const mesh of ground.children) assert.deepEqual(mesh.geometry.index.array,indices);
  assert.equal(z(spawn,y+.28),0);
  const scan = drive.scanner(lidar,subset,ray);
  const rockScan = scan.update(true);
  assert(rockScan.hits.subarray(0,rockScan.size).some(Boolean),'OS1 should detect the pile');
  checkRanges(drive,ray);
  scan.dispose();
  const free = pile.stones.flatMap((s,i) => s.radius ? [drive.address('cobble_'+i)] : []);
  const initial = drive.data.qpos.slice();
  const travel = () => Math.max(...free.map(i => Math.hypot(drive.data.qpos[i]-initial[i],
                                                            drive.data.qpos[i+1]-initial[i+1])));
  let mixed = false;
  for (let i=0; i<Math.round(11/drive.dt); i++) {
    drive.step(i<1/drive.dt ? 0 : .8);
    if (i%10) continue;
    drive.measureForces();
    const support = drive.hubs.reduce((s,w)=>s+w.force[2],0);
    if (soil.stats.loaded && support>soil.stats.load+100) mixed = true;
  }
  assert(mixed && travel()>.08 && drive.data.qpos[0]>pile.x+1.5);
  checkRanges(drive,ray);
  drive.reset(true,start);
  assert.equal(travel(),0);
  assert.equal(soil.maxRise,0);
  drive.dispose();
  console.log('Playground grades, wavelengths, three SCM presets, berms, rock pile, lidar and wheel forces passed');
}
testPlayground(courses.playground);

const sun = hour => sunPosition(moon.latitude, hour);
assert(sun(6).east > .99 && sun(18).east < -.99);
assert(Math.abs(sun(12).elevation-6.07912) < .001 && sun(0).daylight === 0);
assert(sun(12).north > .99 && Math.abs(sun(24).up-sun(0).up) < 1e-9);
const ridge = new Float32Array(25);
ridge[12] = 1;
assert(sunlight(ridge, 5, .25, sun(6))[11] === 0);
assert(sunlight(ridge, 5, .25, sun(18))[13] === 0);
// A metre-high ridge with a 1:5 solar slope casts a shadow 95 cm high
// at the next sample. Test a receiver crossing the edge and the penumbra.
const testField = {profile:new Float32Array(50), n:5, half:.5, scale:4};
function record(k, top, feather) {
  testField.profile[2*k] = top;
  testField.profile[2*k+1] = feather;
}
sunlight(ridge, 5, .25, {east:1, north:0, up:.2, daylight:1}, undefined, record);
assert.equal(terrainLight(testField, -.25, 0, .9), 0);
assert(Math.abs(terrainLight(testField, -.25, 0, .944)-.5) < .001);
assert.equal(terrainLight(testField, -.25, 0, .96), 1);
assert.equal(terrainLight(testField, -.375, 0, .93), 1);
assert.equal(terrainLight(testField, -.25, .125, .6), 1);
sunlight(ridge, 5, .25, sun(18), undefined, record);
assert.equal(terrainLight(testField, -.25, 0, .9), 1);
assert.equal(terrainLight(testField, .25, 0, .9), 0);
assert(regolith(0,.4,.5) === 0 && regolith(.3,.3,1) > regolith(.3,.3,0));
// A sub-cell shadow field must preserve heights and the orientation of
// every contact node, including the boundary. Check a diagonal cast as well.
const fine = lightGrid(heights, moon.n);
assert.equal(fine.n, 1025);
for (let y=0; y<moon.n; y++) {
  for (let x=0; x<moon.n; x++) {
    assert.equal(fine.z[y*4*fine.n+x*4], heights[y*moon.n+x]);
  }
}
const edge = new Float32Array(33*33);
edge[24*33+24] = 2;
const diagonal = sunlight(edge, 33, .1, {daylight:1, east:.7, north:.7, up:.1});
assert.equal(diagonal[8*33+8], 0);
assert.equal(diagonal[8*33+10], 1);
const coverage = new Uint8Array(edge.length);
filterShadow(diagonal, 33, new Float32Array(edge.length), coverage);
assert(coverage[8*33+8] > 0 && coverage[8*33+8] < coverage[8*33+9]);
assert.equal(coverage[8*33+13], 255);
assert(sunlight(edge, 33, .1, sun(0)).every(v => v === 0));
console.log('Validated solar path, sub-cell shadows and opposition brightening');
