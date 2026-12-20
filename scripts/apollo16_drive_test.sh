#!/usr/bin/env bash
# PROMISE in an Apollo 16 lunar world (Gazebo Classic 11 + ROS 2 Jazzy): settle, drive forward, check the sensors.
# Build promise_description in the same colcon workspace as apollo16_worlds first (see README), then:
#   bash scripts/apollo16_drive_test.sh <workspace> <out_dir> [gui]
# Settles 5 s, drives 0.10 m/s for 30 s, and reports distance, attitude, rocker differential and sensor rates.
# With "gui", also opens gzclient and RViz and saves screenshots of both (needs xwininfo and ImageMagick's import).
# Results: <out_dir>/probe.json, launch.log, gzclient.png, rviz.png
set +u
WS=$1; OUT=$2; GUI=false; [ "$3" = gui ] && GUI=true; rm -rf "$OUT"; mkdir -p "$OUT"
source "$WS/install/setup.bash"
if pgrep -x gzserver >/dev/null; then echo "stale gzserver running; aborting"; exit 2; fi
export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1 QT_X11_NO_MITSHM=1
setsid ros2 launch promise_description apollo16.launch.py gui:=$GUI rviz:=$GUI > "$OUT/launch.log" 2>&1 &
LAUNCH=$!
cleanup() { kill -INT -- -$LAUNCH 2>/dev/null; sleep 8; kill -9 -- -$LAUNCH 2>/dev/null; wait $LAUNCH 2>/dev/null; ros2 daemon stop >/dev/null 2>&1; }
trap cleanup EXIT
for i in $(seq 1 300); do
  [ "$(ros2 control list_controllers 2>/dev/null | grep -c active)" -ge 4 ] && break; sleep 1
done
echo "controllers after ${i}s:"; ros2 control list_controllers 2>&1 | tee "$OUT/controllers.txt"
python3 - "$OUT" "$GUI" <<'PY'
import sys, json, time, math, struct, subprocess, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, PointCloud2, CameraInfo
from gazebo_msgs.srv import GetEntityState
out, gui = sys.argv[1], sys.argv[2] == 'true'
rclpy.init(); n = Node('promise_apollo16_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
js = {}; n.create_subscription(JointState, '/joint_states', lambda m: js.update(dict(zip(m.name, m.position))), 10)
stamps = {'os1_points_raw': [], 'os1_points': [], 'stereo_left_camera_info': []}
def stamp(raw): s, ns = struct.unpack_from('<iI', raw, 4); return s + ns * 1e-9  # header.stamp after the CDR header
def record(key): return lambda raw: stamps[key].append(stamp(raw))
reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(PointCloud2, '/promise/os1/points_raw', record('os1_points_raw'), reliable, raw=True)
n.create_subscription(PointCloud2, '/promise/os1/points', record('os1_points'), qos_profile_sensor_data, raw=True)
n.create_subscription(CameraInfo, '/promise/stereo_left/camera_info', record('stereo_left_camera_info'), qos_profile_sensor_data, raw=True)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
state = n.create_client(GetEntityState, '/get_entity_state')  # gazebo_ros_state in the Apollo 16 worlds
def call(client, request):
    client.wait_for_service(timeout_sec=10); future = client.call_async(request); rclpy.spin_until_future_complete(n, future, timeout_sec=10); return future.result()
def sim(): return n.get_clock().now().nanoseconds / 1e9
def pose(name='promise'):
    p = call(state, GetEntityState.Request(name=name, reference_frame='world')).state.pose; q = p.orientation
    rpy = [math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y)), math.asin(max(-1, min(1, 2*(q.w*q.y-q.z*q.x)))), math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
    return [round(v, 4) for v in (p.position.x, p.position.y, p.position.z)], [round(math.degrees(v), 2) for v in rpy]
def spin(sec, cmd=None):
    end = sim() + sec
    while sim() < end:
        if cmd: pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=.02)
spin(5); p0, r0 = pose(); j0 = dict(js); sun = pose('irg_sun')[0]
t = Twist(); t.linear.x = .10; trace = []; max_rocker_sum = 0.; w0 = time.monotonic(); s0 = sim()
for k in range(6):
    end = sim() + 5
    while sim() < end:
        pub.publish(t); rclpy.spin_once(n, timeout_sec=.02)
        if js: max_rocker_sum = max(max_rocker_sum, abs(js['rocker_left_joint'] + js['rocker_right_joint']))
    p, r = pose(); trace.append({'t_s': round(sim() - s0, 1), 'position_m': p, 'rpy_deg': r}); print('drive', trace[-1], flush=True)
rtf = (sim() - s0) / (time.monotonic() - w0)
if gui:  # screenshot both windows while the rover is driving
    tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout.splitlines()
    for key, out_name in [('"Gazebo": ("gazebo"', 'gzclient.png'), ('RViz": ("rviz2"', 'rviz.png')]:
        ids = [line.split()[0] for line in tree if key in line]
        if ids: subprocess.run(['import', '-window', ids[0], f'{out}/{out_name}'])
spin(1, t); spin(2, Twist()); p1, r1 = pose(); j1 = dict(js)
rate = lambda v: round((len(v) - 1) / (v[-1] - v[0]), 2) if len(v) > 2 and v[-1] > v[0] else None
res = {'settled_position_m': p0, 'settled_rpy_deg': r0, 'final_position_m': p1, 'final_rpy_deg': r1, 'trace_0.10_m_s': trace,
       'distance_m': round(math.hypot(p1[0]-p0[0], p1[1]-p0[1]), 3), 'real_time_factor': round(rtf, 3),
       'wheel_rotation_rad': {k: round(j1[k]-j0[k], 3) for k in j1 if k.endswith('wheel_joint')},
       'max_rocker_sum_while_driving_rad': round(max_rocker_sum, 5), 'final_rockers_rad': [round(j1['rocker_left_joint'], 4), round(j1['rocker_right_joint'], 4)],
       'sim_time_rates_hz': {k: rate(v) for k, v in stamps.items()}, 'sun_position_m': sun}
json.dump(res, open(out + '/probe.json', 'w'), indent=1); n.destroy_node(); rclpy.shutdown()
PY
echo "== probe:"; cat "$OUT/probe.json"; echo
echo "== log errors:"; grep -i -E 'error|exception|traceback|fatal|segmentation|failed|died' "$OUT/launch.log" | grep -v -E 'LCP internal|LinkTracksPlugin|Missing element description for \[param\]' | sort | uniq -c | sort -rn | head -15
