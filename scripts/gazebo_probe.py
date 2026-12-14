"""Exercise the public ROS topics in simulation time, including on slow CPU renders."""
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from std_msgs.msg import Float64MultiArray

from kinematics import WHEEL_ORDER


def probe(node):
    messages = {}
    cameras = ("stereo_left", "stereo_right", "dashcam_left", "dashcam_right")
    topics = {"/joint_states": JointState, "/promise/os1/points": PointCloud2}
    for camera in cameras:
        topics[f"/promise/{camera}/image"] = Image
        topics[f"/promise/{camera}/camera_info"] = CameraInfo
    for topic, msg_type in topics.items():
        node.create_subscription(msg_type, topic, lambda msg, t=topic: messages.update({t: msg}),
                                 qos_profile_sensor_data)
    drive = node.create_publisher(Twist, "/cmd_vel", 10)
    mast = node.create_publisher(Float64MultiArray, "/mast_controller/commands", 10)
    now = lambda: node.get_clock().now().nanoseconds / 1e9
    deadline = time.monotonic() + 150
    while topics.keys() - messages.keys() or now() == 0:
        if time.monotonic() > deadline:
            raise TimeoutError(f"Clock {now()}, missing topics {topics.keys() - messages.keys()}")
        rclpy.spin_once(node, timeout_sec=.1)

    def spin(seconds, speed=0., aim=False):
        start = now()
        cmd = Twist()
        cmd.linear.x = speed
        next_send = start
        while now() - start < seconds:
            if now() >= next_send:
                drive.publish(cmd)
                if aim:
                    mast.publish(Float64MultiArray(data=[.4, -.2]))
                next_send = now() + .05
            rclpy.spin_once(node, timeout_sec=.05)
        state = messages["/joint_states"]
        assert all(map(math.isfinite, state.position))
        return dict(zip(state.name, state.position))

    initial = spin(.5)
    seconds = float(os.environ.get("PROMISE_DRIVE_SECONDS", "15"))
    moving = spin(seconds, .10)
    final = spin(2, aim=True)
    turns = {key: moving[key] - initial[key] for key in (n + "_wheel_joint" for n in WHEEL_ORDER)}
    residual = moving["rocker_left_joint"] + moving["rocker_right_joint"]
    angles = [final["mast_yaw_joint"], final["head_pitch_joint"]]
    cloud = messages["/promise/os1/points"]
    offsets = {f.name: f.offset for f in cloud.fields}
    xyz = [np.ndarray((cloud.height, cloud.width), dtype=">f4" if cloud.is_bigendian else "<f4",
                      buffer=cloud.data, offset=offsets[n], strides=(cloud.row_step, cloud.point_step))
           for n in "xyz"]
    count = int(np.isfinite(xyz).all(axis=0).sum())
    result = dict(wheel_rotation_rad=turns, rocker_sum_rad=residual, mast_rad=angles,
                  cloud=dict(frame=cloud.header.frame_id, finite_points=count), cameras=cameras)
    report = json.dumps(result, indent=2)
    print(report, flush=True)
    Path(sys.argv[1]).write_text(report + "\n")
    assert min(turns.values()) > .1 * seconds, turns
    assert abs(residual) < .02, residual
    assert np.allclose(angles, [.4, -.2], atol=.04), angles
    assert count > 0 and cloud.header.frame_id.lstrip("/") == "os1_lidar_frame"
    for camera in cameras:
        image = messages[f"/promise/{camera}/image"]
        info = messages[f"/promise/{camera}/camera_info"]
        assert (image.width, image.height) == (info.width, info.height) == (1280, 720)
        assert image.data and info.p[0] > 0 and info.header.frame_id == camera + "_optical_frame"
        assert (info.p[3] < 0) == camera.endswith("_right")


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("promise_runtime_probe", parameter_overrides=[
        rclpy.parameter.Parameter("use_sim_time", value=True)])
    try:
        probe(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
