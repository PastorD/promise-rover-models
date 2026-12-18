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
  const stereo = ['stereo_left','stereo_right'].map(name => {
    const index = id(mj.mjtObj.mjOBJ_CAMERA, name);
    const [w,h] = model.cam_resolution.subarray(2*index,2*index+2);
    return {index, fov:model.cam_fovy[index], aspect:w/h};
  });
  function cameraPose({index:i}) {
    return {position:data.cam_xpos.subarray(3*i,3*i+3), rotation:data.cam_xmat.subarray(9*i,9*i+9)};
  }
  const servo = id(mj.mjtObj.mjOBJ_ACTUATOR, 'head_pitch_joint_servo');
  const tilt = id(mj.mjtObj.mjOBJ_JOINT, 'head_pitch_joint');
  const hubs = [];
  for (const end of ['front','middle','rear']) for (const side of ['left','right']) {
    const g = id(mj.mjtObj.mjOBJ_GEOM, end+'_'+side+'_wheel_collision_0');
    hubs.push({g, body:model.geom_bodyid[g], r:model.geom_size[3*g], width:2*model.geom_size[3*g+1],
               label:(end[0]+side[0]).toUpperCase(), center:new Float64Array(3), force:new Float64Array(3)});
  }
  const contact = soil?.bind(mj, model, data, id, hubs);
  const byGeom = new Map(hubs.map(w => [w.g,w]));
  const wrench = new mj.DoubleBuffer(6);
  // Sample once per displayed step, before mj_fwdPosition for the sensors
  // rebuilds the contact list. Keep that sample available while paused.
  function measureForces() {
    const p = data.xipos, applied = data.xfrc_applied;
    for (const {body,center,force} of hubs) {
      center.set(p.subarray(3*body,3*body+3));
      // SCM contributes a world-space wrench in place of wheel/ground
      // constraints. A wheel can still be touching a rigid rock as well.
      force.set(applied.subarray(6*body,6*body+3));
    }
    if (!data.ncon) return;
    const contacts = data.contact;
    for (let i=0; i<data.ncon; i++) {
      const c = contacts.get(i);
      const first = byGeom.get(c.geom1), second = byGeom.get(c.geom2);
      if ((first || second) && c.efc_address >= 0) {
        mj.mj_contactForce(model,data,i,wrench);
        // The rows of frame are the contact axes. The returned force
        // acts on geom2, with the opposite reaction on geom1.
        const f = wrench.GetView(), R = c.frame;
        for (let k=0; k<3; k++) {
          const value = R[k]*f[0]+R[k+3]*f[1]+R[k+6]*f[2];
          if (first) first.force[k] -= value;
          if (second) second.force[k] += value;
        }
      }
      c.delete();
    }
    contacts.delete();
  }
  let deformable = Boolean(contact);
  let wheels, steer, limit, spinning, velocity = 0;
  return {
    data, dt, hubs, measureForces,
    camera: {
      ...stereo[0],
      pose() {
        // MuJoCo and Three.js cameras both look along local -Z with +Y up.
        mj.mj_fwdPosition(model, data);
        return cameraPose(stereo[0]);
      }
    },
    stereoPoses() {
      mj.mj_fwdPosition(model,data);
      return stereo.map(lens => ({...lens, ...cameraPose(lens)}));
    },
    surfaceRay(fieldRay) {
      const groups = worldGroups(fieldRay);
      return (origin,direction,limit) => {
        const hit = mj.mj_ray(model,data,origin,direction,groups,true,-1,null,null);
        const nearest = hit >= 0 && hit <= limit ? hit : Infinity;
        if (!fieldRay) return nearest;
        return Math.min(nearest,fieldRay(origin,direction,0,Math.min(limit,nearest)));
      };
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
    dispose() { contact?.dispose(); wrench.delete(); },
    address(name) { return model.jnt_qposadr[id(mj.mjtObj.mjOBJ_JOINT, name)]; },
    scanner(config, rays, fieldRay) {
      return createScanner(mj, model, data, id(mj.mjtObj.mjOBJ_SITE, config.frame),
                           id(mj.mjtObj.mjOBJ_GEOM, 'ground'), config, rays, fieldRay);
    },
    reset(useSoil = deformable, start) {
      deformable = Boolean(contact && useSoil);
      contact?.enable(deformable);
      soil?.reset(start?.properties);
      for (const hub of hubs) hub.force.fill(0);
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
function worldGroups(fieldRay) {
  // The terrain is in group 4. Test it separately when using grid traversal.
  return [1, 1, 1, 0, fieldRay ? 0 : 1, 0];
}

function createScanner(mj, model, data, site, ground, config, rays, fieldRay) {
  const count = rays.length / 3;
  const groups = worldGroups(fieldRay);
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
