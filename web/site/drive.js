// The browser and numerical tests share the same MuJoCo WebAssembly instance per drive.
export function createDrive(mj, xml) {
  const model = mj.MjModel.from_xml_string(xml);
  const data = new mj.MjData(model);
  const options = model.opt;
  const dt = options.timestep;
  function id(type, name) {
    const index = mj.mj_name2id(model, type.value, name);
    if (index < 0) throw new Error('Missing MJCF name ' + name);
    return index;
  }
  function commands(values, suffix) {
    return Object.entries(values).map(([key, value]) => [id(mj.mjtObj.mjOBJ_ACTUATOR, key + suffix), value]);
  }
  let wheels, steer, limit, spinning, velocity = 0;
  return {
    data, dt,
    setPose(pose) {
      // Linear and angular speed have different units. Start each mode from rest.
      if (spinning !== (pose.angle === null)) velocity = 0;
      spinning = pose.angle === null;
      wheels = commands(pose.wheels, '_wheel_drive');
      steer = commands(pose.steering, '_steer_joint_servo');
      // Each preset is calculated at 0.10 m/s or 0.10 rad/s. Limit the whole
      // twist together so an outer wheel never clips and changes the turn radius.
      const bounds = model.actuator_ctrlrange;
      limit = Math.min(...wheels.map(([i, omega]) =>
        .10 * Math.min(-bounds[2*i], bounds[2*i+1]) / Math.abs(omega)));
      return limit;
    },
    setGravity(value) { options.gravity[2] = -value; },
    address(name) { return model.jnt_qposadr[id(mj.mjtObj.mjOBJ_JOINT, name)]; },
    scanner(config, rays) {
      return createScanner(mj, model, data, id(mj.mjtObj.mjOBJ_SITE, config.frame),
                           id(mj.mjtObj.mjOBJ_GEOM, 'left_ramp'), config, rays);
    },
    reset() {
      velocity = 0;
      mj.mj_resetData(model, data);
      mj.mj_forward(model, data);
    },
    step(speed) {
      const target = data.time < .2 ? 0 : Math.max(-limit, Math.min(limit, speed));
      // Ease into motion, but send zero wheel commands immediately on key release.
      if (velocity * target <= 0) velocity = 0;
      velocity += Math.max(-dt, Math.min(dt, target - velocity));
      velocity = Math.max(-limit, Math.min(limit, velocity));
      const ctrl = data.ctrl;
      for (const [index, omega] of wheels) ctrl[index] = omega * velocity / .10;
      for (const [index, angle] of steer) ctrl[index] = angle;
      mj.mj_step(model, data);
    }
  };
}

// Same ray groups as scripts/mujoco_sensors.py. Only the world is visible
// to the scanner. The physical rover collision proxies are in group 3.
function createScanner(mj, model, data, site, ramp, config, rays) {
  const count = rays.length / 3;
  const directions = new Float64Array(rays.length);
  const ids = new mj.IntBuffer(count), ranges = new mj.DoubleBuffer(count);
  const body = model.site_bodyid[site];
  const points = new Float32Array(rays.length);
  const hits = new Uint8Array(count);
  let nextScan = 0;
  return {
    update(force = false) {
      if (!force && data.time + 1e-9 < nextScan) return null;
      mj.mj_fwdPosition(model, data);
      const origin = data.site_xpos.slice(site*3, site*3+3);
      const R = data.site_xmat.subarray(site*9, site*9+9);
      for (let i = 0; i < rays.length; i += 3) {
        const x = rays[i], y = rays[i+1], z = rays[i+2];
        directions[i]   = R[0]*x + R[1]*y + R[2]*z;
        directions[i+1] = R[3]*x + R[4]*y + R[5]*z;
        directions[i+2] = R[6]*x + R[7]*y + R[8]*z;
      }
      mj.mj_multiRay(model, data, origin, directions, [1,1,1,0,0,0], true, body,
                     ids, ranges, null, count, config.max_range_m);
      const distance = ranges.GetView(), geoms = ids.GetView();
      let size = 0;
      for (let i = 0; i < count; i++) {
        const d = distance[i];
        if (!(d >= config.min_range_m && d <= config.max_range_m)) continue;
        for (let axis = 0; axis < 3; axis++) {
          points[3*size+axis] = origin[axis] + directions[3*i+axis]*d;
        }
        hits[size++] = geoms[i] === ramp;
      }
      // Align with the simulation clock even when the renderer skips a frame.
      const tick = Math.floor((data.time + 1e-9) * config.rate_hz);
      nextScan = (tick + 1) / config.rate_hz;
      return {points, hits, size};
    },
    dispose() { ids.delete(); ranges.delete(); }
  };
}
