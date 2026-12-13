// Share the same WASM driver between the interactive page and the numerical CI test.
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
  let wheels, steer;
  return {
    data, dt,
    setPose(pose) {
      wheels = commands(pose.wheels, '_wheel_drive');
      steer = commands(pose.steering, '_steer_joint_servo');
    },
    setGravity(value) { options.gravity[2] = -value; },
    address(name) { return model.jnt_qposadr[id(mj.mjtObj.mjOBJ_JOINT, name)]; },
    reset() {
      mj.mj_resetData(model, data);
      mj.mj_forward(model, data);
    },
    step(speed) {
      // Match scripts/mujoco_demo.py. The table is generated at 0.10 m/s (0.10 rad/s for spins).
      const ramp = Math.min(1, Math.max(0, (data.time - 2) / 2));
      const ctrl = data.ctrl;
      for (const [index, omega] of wheels) ctrl[index] = omega * ramp * speed / .10;
      for (const [index, angle] of steer) ctrl[index] = angle * ramp;
      mj.mj_step(model, data);
    }
  };
}
