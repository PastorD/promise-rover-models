// The browser and numerical tests share the same MuJoCo WebAssembly instance per drive.
export function createDrive(mj, xml, heights, soil) {
  const model = mj.MjModel.from_xml_string(xml);
  if (model.nhfield) {
    if (heights?.length !== model.nhfielddata) throw new Error('Missing or invalid lunar height field');
    model.hfield_data.set(heights);
  }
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
  const camera = id(mj.mjtObj.mjOBJ_CAMERA, 'stereo_left');
  const servo = id(mj.mjtObj.mjOBJ_ACTUATOR, 'head_pitch_joint_servo');
  const tilt = id(mj.mjtObj.mjOBJ_JOINT, 'head_pitch_joint');
  const [width, height] = model.cam_resolution.subarray(2*camera, 2*camera+2);
  const contact = soil?.bind(mj, model, data, id);
  let deformable = Boolean(contact);
  let wheels, steer, limit, spinning, velocity = 0;
  return {
    data, dt,
    camera: {
      fov: model.cam_fovy[camera], aspect: width/height,
      pose() {
        // MuJoCo and Three.js cameras both look along local -Z with +Y up.
        mj.mj_fwdPosition(model, data);
        return {position: data.cam_xpos.subarray(camera*3, camera*3+3),
                rotation: data.cam_xmat.subarray(camera*9, camera*9+9)};
      }
    },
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
    setTilt(radians, paused) {
      data.ctrl[servo] = radians;
      if (paused) {
        data.qpos[model.jnt_qposadr[tilt]] = radians;
        data.qvel[model.jnt_dofadr[tilt]] = 0;
        mj.mj_forward(model, data);
      }
    },
    setGravity(value) { options.gravity[2] = -value; },
    dispose() { contact?.dispose(); },
    address(name) { return model.jnt_qposadr[id(mj.mjtObj.mjOBJ_JOINT, name)]; },
    scanner(config, rays, fieldRay) {
      return createScanner(mj, model, data, id(mj.mjtObj.mjOBJ_SITE, config.frame),
                           id(mj.mjtObj.mjOBJ_GEOM, 'ground'), config, rays, fieldRay);
    },
    reset(useSoil = deformable, start) {
      deformable = Boolean(contact && useSoil);
      contact?.enable(deformable);
      soil?.reset(start?.properties);
      velocity = 0;
      mj.mj_resetData(model, data);
      if (start) {
        data.qpos[0] = start.x;
        data.qpos[1] = start.y;
      }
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
      if (deformable) {
        mj.mj_step1(model, data);
        contact.apply();
        mj.mj_step2(model, data);
      } else mj.mj_step(model, data);
    }
  };
}

// Same ray groups as scripts/mujoco_sensors.py. Only the world is visible
// to the scanner. The physical rover collision proxies are in group 3.
function createScanner(mj, model, data, site, ground, config, rays, fieldRay) {
  const count = rays.length / 3;
  // The terrain is in group 4. Test it separately when using grid traversal.
  const groups = [1, 1, 1, 0, fieldRay ? 0 : 1, 0];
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
      mj.mj_multiRay(model, data, origin, directions, groups, true, body,
                     ids, ranges, null, count, config.max_range_m);
      const distance = ranges.GetView(), geoms = ids.GetView();
      let size = 0;
      for (let i = 0; i < count; i++) {
        let d = distance[i], obstacle = geoms[i] !== ground;
        if (fieldRay) {
          const soil = fieldRay(origin, directions, i*3, d >= 0 ? d : config.max_range_m);
          if (Number.isFinite(soil) && (d < 0 || soil < d)) {
            d = soil;
            obstacle = false;
          }
        }
        if (!(d >= config.min_range_m && d <= config.max_range_m)) continue;
        for (let axis = 0; axis < 3; axis++) {
          points[3*size+axis] = origin[axis] + directions[3*i+axis]*d;
        }
        hits[size++] = obstacle;
      }
      // Align with the simulation clock even when the renderer skips a frame.
      const tick = Math.floor((data.time + 1e-9) * config.rate_hz);
      nextScan = (tick + 1) / config.rate_hz;
      return {points, hits, size};
    },
    dispose() { ids.delete(); ranges.delete(); }
  };
}
