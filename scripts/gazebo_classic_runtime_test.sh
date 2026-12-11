#!/usr/bin/env bash
# Headless Gazebo Classic 11 + ROS 2 Jazzy runtime test of promise_description.
# Build the package in a colcon workspace first (see README), with Gazebo Classic, gazebo_ros_pkgs and
# gazebo_ros2_control sourced, then:
#   bash scripts/gazebo_classic_runtime_test.sh <workspace> <out_dir>
# Drives 0.10 m/s for 15 s, lifts the front-left wheel for 1 s to exercise the rocker differential linkage,
# commands the mast, and checks the OS1 cloud and cameras.
# Results: <out_dir>/probe.json, controllers.txt, launch.log
set +u
WS=$1; OUT=$2; rm -rf "$OUT"; mkdir -p "$OUT"
source "$WS/install/setup.bash"
if pgrep -x gzserver >/dev/null; then echo "stale gzserver running; aborting"; exit 2; fi
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
setsid ros2 launch promise_description gazebo_classic.launch.py gui:=false rviz:=false > "$OUT/launch.log" 2>&1 &
LAUNCH=$!
cleanup() { kill -INT -- -$LAUNCH 2>/dev/null; sleep 5; kill -9 -- -$LAUNCH 2>/dev/null; wait $LAUNCH 2>/dev/null; ros2 daemon stop >/dev/null 2>&1; }
trap cleanup EXIT
for i in $(seq 1 180); do
  ros2 control list_controllers 2>/dev/null | grep -c active > "$OUT/active_count" ; [ "$(cat "$OUT/active_count")" -ge 4 ] && break; sleep 1
done
echo "controllers after ${i}s:"; ros2 control list_controllers 2>&1 | tee "$OUT/controllers.txt"
timeout 25 ros2 topic echo --once /promise/os1/points --field header > "$OUT/os1_header.txt" 2>&1
timeout 20 ros2 topic echo --once /promise/stereo_left/image --field encoding > "$OUT/img.txt" 2>&1
timeout 20 ros2 topic echo --once /promise/stereo_right/camera_info --field p > "$OUT/caminfo.txt" 2>&1
python3 - "$OUT" <<'PY' &
import sys, json, time, math, rclpy, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState, PointCloud2, Image
from gazebo_msgs.srv import GetEntityState, ApplyLinkWrench
from builtin_interfaces.msg import Duration
out = sys.argv[1]; rclpy.init(); n = Node('promise_runtime_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
state = {'js': None, 'cloud': None, 'images': {}}
n.create_subscription(JointState, '/joint_states', lambda m: state.__setitem__('js', m), 10)
n.create_subscription(PointCloud2, '/promise/os1/points', lambda m: state.__setitem__('cloud', m), qos_profile_sensor_data)
for cam in ['stereo_left', 'stereo_right', 'dashcam_left', 'dashcam_right']:
    n.create_subscription(Image, f'/promise/{cam}/image', lambda m, cam=cam: state['images'].__setitem__(cam, (m.width, m.height, m.encoding, m.header.frame_id)), qos_profile_sensor_data)
pub = n.create_publisher(Twist, '/cmd_vel', 10); mast = n.create_publisher(Float64MultiArray, '/mast_controller/commands', 10)
get_state = n.create_client(GetEntityState, '/gazebo/get_entity_state'); wrench = n.create_client(ApplyLinkWrench, '/apply_link_wrench')
def call(client, request):
    client.wait_for_service(timeout_sec=10); future = client.call_async(request); rclpy.spin_until_future_complete(n, future, timeout_sec=10); return future.result()
def pose():
    r = call(get_state, GetEntityState.Request(name='promise', reference_frame='world')); p, q = r.state.pose.position, r.state.pose.orientation
    return [round(p.x, 4), round(p.y, 4), round(p.z, 4)], [round(math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y)), 5), round(math.asin(max(-1, min(1, 2*(q.w*q.y-q.z*q.x)))), 5), round(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)), 5)]
def spin(sec, cmd=None):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if cmd: pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=.05)
def joints(): return dict(zip(state['js'].name, state['js'].position)) if state['js'] else {}
spin(3); js0 = joints(); p0 = pose()
t = Twist(); t.linear.x = .10; spin(15, t); js1 = joints(); v1 = dict(zip(state['js'].name, state['js'].velocity)); p1 = pose()
spin(2, Twist())
# Lift the front-left wheel with 350 N for 1 s (about the wheel's share of the 1460 N lunar weight): the left
# rocker turns nose-up and the linkage must turn the right rocker the opposite way. Then let it settle.
req = ApplyLinkWrench.Request(link_name='promise::front_left_wheel', reference_frame='world'); req.wrench.force.z = 350.
req.start_time = n.get_clock().now().to_msg(); req.duration = Duration(sec=1); call(wrench, req)
peak = [0., 0.]; worst = 0.; end = n.get_clock().now().nanoseconds / 1e9 + 2
while n.get_clock().now().nanoseconds / 1e9 < end:
    rclpy.spin_once(n, timeout_sec=.02); j = joints()
    if abs(j['rocker_left_joint']) > abs(peak[0]): peak = [j['rocker_left_joint'], j['rocker_right_joint']]
    worst = max(worst, abs(j['rocker_left_joint'] + j['rocker_right_joint']))
spin(4); js2 = joints()
end = time.monotonic() + 6
while time.monotonic() < end: mast.publish(Float64MultiArray(data=[.4, -.2])); rclpy.spin_once(n, timeout_sec=.05)
js3 = joints()
res = {'wheel_rotation_rad': {k: round(js1[k] - js0[k], 3) for k in js1 if k.endswith('wheel_joint')},
       'wheel_velocity': {k: round(v1[k], 3) for k in v1 if k.endswith('wheel_joint')},
       'start_base_position_m': p0[0], 'final_base_position_m': p1[0], 'final_base_rpy_rad': p1[1],
       'rocker_sum_after_drive_rad': round(js1['rocker_left_joint'] + js1['rocker_right_joint'], 5),
       'wheel_lift_peak_rockers_rad': [round(peak[0], 4), round(peak[1], 4)], 'wheel_lift_max_rocker_sum_rad': round(worst, 5),
       'rockers_after_lift_rad': [round(js2['rocker_left_joint'], 4), round(js2['rocker_right_joint'], 4)],
       'all_finite': all(math.isfinite(x) for x in js1.values()),
       'mast_after_command_[0.4,-0.2]': [round(js3['mast_yaw_joint'], 3), round(js3['head_pitch_joint'], 3)],
       'images': state['images']}
if state['cloud'] is not None:
    c = state['cloud']; dt = np.dtype({'names': ['x','y','z'], 'formats': ['<f4']*3, 'offsets': [f.offset for f in c.fields if f.name in 'xyz'][:3], 'itemsize': c.point_step})
    a = np.frombuffer(bytes(c.data), dtype=np.uint8).reshape(c.height, c.row_step)[:, :c.width*c.point_step].copy().view(dt).reshape(c.height, c.width)
    xyz = np.stack([a['x'], a['y'], a['z']], -1).reshape(-1, 3); fin = np.isfinite(xyz).all(1)
    res['cloud'] = dict(frame=c.header.frame_id, height=c.height, width=c.width, finite_points=int(fin.sum()), min_range=float(np.linalg.norm(xyz[fin], axis=1).min()) if fin.any() else None, median_range=float(np.median(np.linalg.norm(xyz[fin], axis=1))) if fin.any() else None)
json.dump(res, open(out + '/probe.json', 'w'), indent=1); n.destroy_node(); rclpy.shutdown()
PY
PROBE=$!; wait $PROBE
echo "== probe:"; cat "$OUT/probe.json"; echo; echo "== os1 header:"; head -8 "$OUT/os1_header.txt"; echo "== image: $(head -1 "$OUT/img.txt")"; echo "== stereo_right camera_info p: $(head -12 "$OUT/caminfo.txt" | tr '\n' ' ')"
echo "== log errors:"; grep -i -E 'error|exception|traceback|fatal|segmentation|failed' "$OUT/launch.log" | sort | uniq -c | sort -rn | head -15
