#!/usr/bin/env bash
# Run after colcon build. Usage: bash scripts/gazebo_runtime_test.sh <workspace> <out_dir>
set -eo pipefail
WS=${1:?Expected colcon workspace}
OUT=${2:?Expected output directory}
mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=promise_test_$$ QT_QPA_PLATFORM=offscreen
SHARE=$(ros2 pkg prefix --share promise_description)
setsid ros2 launch promise_description gazebo.launch.py rviz:=false \
  gz_args:="-r -s --headless-rendering $SHARE/worlds/moon.sdf" > "$OUT/launch.log" 2>&1 &
LAUNCH=$!
cleanup() {
  status=$?
  set +e
  kill -INT -- -"$LAUNCH" 2>/dev/null
  sleep 3
  kill -KILL -- -"$LAUNCH" 2>/dev/null
  wait "$LAUNCH" 2>/dev/null
  timeout 5 ros2 daemon stop >/dev/null 2>&1
  if [ "$status" -ne 0 ]; then tail -120 "$OUT/launch.log"; fi
  exit "$status"
}
trap cleanup EXIT
deadline=$((SECONDS + 210))
while (( SECONDS < deadline )); do
  kill -0 "$LAUNCH"
  if timeout 15 ros2 control list_controllers > "$OUT/controllers.txt" 2>&1; then
    # Match 'active' exactly, even when ros2controlcli emits terminal colours.
    if [ "$(sed -E 's/\x1b\[[0-9;]*m//g' "$OUT/controllers.txt" | grep -cw active)" -ge 4 ]; then
      cat "$OUT/controllers.txt"
      timeout 600 python3 "$(dirname "$0")/gazebo_probe.py" "$OUT/probe.json"
      timeout 20 gz model -m promise -p | tee "$OUT/pose.txt"
      exit 0
    fi
  fi
  sleep 2
done
cat "$OUT/controllers.txt"
echo "Timed out waiting for all four active controllers" >&2
exit 1
