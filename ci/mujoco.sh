#!/usr/bin/env bash
# Run the documented CLI, and check the measured result rather than just its exit code.
set -euo pipefail
mkdir -p .build-results
export MUJOCO_GL=egl
uv run --python 3.12 --with mujoco==4.0.0 scripts/mujoco_demo.py \
  --headless --seconds 12 --output .build-results/drive.json
python3 - <<'PY'
import json
from pathlib import Path
drive = json.loads(Path(".build-results/drive.json").read_text())
x, y, z = drive["position_m"]
assert drive["finite"] and not any(drive["warning_counts"]), drive
assert .65 < x < 1.05 and abs(y) < .15 and .6 < z < 1.2, drive
assert drive["contacts"] and abs(drive["differential_residual_rad"]) < .01, drive
PY
uv run --python 3.12 --with mujoco==4.0.0 --with pillow \
  scripts/mujoco_obstacles.py --headless --screenshot .build-results/ramp.png
test -s .build-results/ramp.png
