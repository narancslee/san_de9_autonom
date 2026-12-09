#!/usr/bin/env bash
# Build and verify the recorded slalom scenario using an existing ROS installation.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ $# -ne 0 ]]; then
    echo "Usage: bash scripts/run_demo.sh" >&2
    exit 2
fi
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo "ROS 2 Humble is required. See README.md for installation instructions." >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
command -v colcon >/dev/null || { echo "colcon is required." >&2; exit 1; }

# Keep build products, logs and new measurements outside the source checkout.
work=$(mktemp -d "${TMPDIR:-/tmp}/san-de9-demo.XXXXXX")
src="$work/src/san_de9_autonom"
mkdir -p "$src" "$work/evidence"
echo "Demo workspace: $work"
cp -a "$root"/{package.xml,setup.py,setup.cfg,resource,san_de9_autonom,launch,rviz,test} "$src/"
# Limit discovery to this host and use a separate domain by default.
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((20 + RANDOM % 80))}"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"

cd "$work"
colcon build --packages-select san_de9_autonom --symlink-install
source "$work/install/setup.bash"
cd "$src"
# Reuse the integration observer rather than introduce a second validator.
export EVIDENCE_DIR="$work/evidence"
export PYTHONPATH="$src/test${PYTHONPATH:+:$PYTHONPATH}"
unset PYTHONOPTIMIZE
python3 -u - <<'PY' 2>&1 | tee "$work/evidence/run.log"
import rclpy
from check_obstacle_demo import check

rclpy.init()
try:
    check("slalom", 4.3, algorithm="sector", label="slalom_sector")
finally:
    rclpy.try_shutdown()
PY
test -s "$work/evidence/slalom_sector.csv"
echo "PASS: slalom navigation verified; evidence: $work/evidence"
