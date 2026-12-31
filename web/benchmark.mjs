// Fixed-time replays of the built web simulator, independent of display FPS.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { pathToFileURL } from 'node:url';
import { parseArgs } from 'node:util';
import load from '@mujoco/mujoco';

const {values, positionals} = parseArgs({allowPositionals:true, options:{
  baseline:{type:'string'}, runs:{type:'string', default:'3'}, seconds:{type:'string', default:'4'}
}});
const runs = Number(values.runs), seconds = Number(values.seconds);
for (const n of [runs,seconds]) assert(Number.isSafeInteger(n) && n>0, 'Use positive integer runs and seconds');
const cases = ['ramp','bridge','moon','sand','loose','pile'];
for (const name of positionals) assert(cases.includes(name), 'Choose from '+cases.join(', '));
const mj = await load();
const now = () => performance.now();

async function build(folder) {
  const root = pathToFileURL(resolve(folder)+'/');
  const asset = name => readFileSync(new URL(name, root));
  const floats = name => {
    const b = asset(name);
    return new Float32Array(b.buffer, b.byteOffset, b.length/4);
  };
  const {createDrive} = await import(new URL('drive.js', root));
  const {terrainRay} = await import(new URL('heightfield.js', root));
  const {createSoil, looseSand, beachSand} = await import(new URL('soil.js', root));
  const {presets, courses, lidar} = JSON.parse(asset('model.json'));
  const rays = floats('os1.bin');

  return name => {
    const field = ['sand','loose','pile'].includes(name);
    const world = field ? 'playground' : name;
    const config = courses[world];
    const heights = (world === 'moon' || field) ? floats(world+'.bin') : null;
    const soil = heights && createSoil(config, heights);
    const start = name === 'pile' ? {x:config.pile.spawn, y:0, properties:beachSand} :
      field ? {x:config.sections[0].spawn, y:config.lanes[0].y,
               properties:name === 'loose' ? looseSand : beachSand} : undefined;

    // Time the contact callback inside the real split-step solver. Keep
    // instrumentation out of the production loop and out of individual rays.
    let scm = 0;
    if (soil) {
      const bind = soil.bind;
      soil.bind = (...args) => {
        const contact = bind(...args), apply = contact.apply;
        contact.apply = () => { const t = now(); apply(); scm += now()-t; };
        return contact;
      };
    }
    const xml = asset((name === 'ramp' ? 'dynamics' : world)+'.xml').toString();
    const drive = createDrive(mj, xml, heights, soil);
    const scanner = drive.scanner(lidar, rays, soil && terrainRay(config, heights, soil));
    const steps = Math.round(.02/drive.dt);
    assert(Math.abs(steps*drive.dt-.02)<1e-10);
    function replay() {
      drive.reset(true, start);
      drive.setPose(presets.find(p => p.angle === 0));
      drive.setTilt(name === 'moon' ? 0 : Math.PI/15, true);
      scanner.update(true);
      scm = 0;
      let physics = 0, tracks = 0, scan = 0, scans = 0;
      const hash = createHash('sha256');
      for (let frame=0; frame<seconds*50; frame++) {
        const t0 = now();
        for (let i=0; i<steps; i++) drive.step(.8);
        drive.measureForces();
        const t1 = now();
        soil?.flush();
        const t2 = now();
        const cloud = scanner.update();
        const t3 = now();
        physics += t1-t0;
        tracks += t2-t1;
        scan += t3-t2;
        // Hash outside the timed sections. Exclude unused capacity in the scanner buffers.
        hash.update(drive.data.qpos).update(drive.data.qvel);
        for (const hub of drive.hubs) hash.update(hub.force);
        if (cloud) {
          scans++;
          hash.update(String(cloud.size)).update(cloud.points.subarray(0, 3*cloud.size))
            .update(cloud.hits.subarray(0, cloud.size));
        }
      }
      assert.equal(scans, seconds*lidar.rate_hz);
      assert(drive.data.qpos.every(Number.isFinite) && drive.data.qpos[0] > (start?.x ?? 0));
      soil?.patches.forEach((v,key) => { if (v) hash.update(String(key)).update(v); });
      return {hash:hash.digest('hex'), times:{solver:physics-scm, scm, tracks, lidar:scan, total:physics+tracks+scan}};
    }
    return {folder, replay, dispose() { scanner.dispose(); drive.dispose(); }};
  };
}

function median(samples) {
  const sorted = samples.toSorted((a,b) => a-b), i = Math.floor(samples.length/2);
  return (sorted[i]+sorted[sorted.length-1-i])/2;
}

const builds = await Promise.all([values.baseline, '.build-pages'].filter(Boolean).map(build));
console.log(`Median ms per simulated second, ${runs} × ${seconds}s after one warm-up, no graphics`);
for (const name of positionals.length ? positionals : cases) {
  const sims = builds.map(make => ({...make(name), samples:[]}));
  let reference;
  for (let r=0; r<=runs; r++) {
    for (const sim of r%2 ? sims.toReversed() : sims) {
      const {times,hash} = sim.replay();
      reference ??= hash;
      assert.equal(hash, reference, name+' state, forces, terrain or scan changed in '+sim.folder);
      if (r) sim.samples.push(times);
    }
  }
  for (const {folder,samples,dispose} of sims) {
    const summary = Object.keys(samples[0]).map(k =>
      k+' '+(median(samples.map(t => t[k]))/seconds).toFixed(1));
    console.log(name,folder,summary.join(' | '),reference.slice(0,16));
    dispose();
  }
}
