#!/usr/bin/env bash
# Headless validation using the installed ROS 2 Humble environment.
set -euo pipefail
if [[ $# -ne 1 ]]; then
    echo "Usage: bash scripts/ci_validate.sh /absolute/evidence/directory" >&2
    exit 2
fi
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
mkdir -p -- "$1"
evidence=$(cd -- "$1" && pwd)
case "$evidence/" in
    "$root/"*) echo "Use an evidence directory outside the source checkout." >&2; exit 2 ;;
esac
export PYTHONDONTWRITEBYTECODE=1
unset PYTHONOPTIMIZE
cd "$root"
python3 -m unittest discover -s test -v 2>&1 | tee "$evidence/unit-tests.log"
python3 -m experiments.compare --output "$evidence/offline" 2>&1 | tee "$evidence/offline.log"
cmp "$evidence/offline/summary.csv" data/comparison/summary.csv
cmp "$evidence/offline/trajectories.csv" data/comparison/trajectories.csv
echo "PASS: deterministic comparison matches both committed CSVs"
# Keep the container's private workspace out of the runner's artifact directory.
demo_workspace=$(mktemp -d /tmp/san-de9-ci-demo.XXXXXX)
TMPDIR="$demo_workspace" bash scripts/run_demo.sh 2>&1 | tee "$evidence/demo.log"
install -m 0644 "$demo_workspace"/san-de9-demo.*/evidence/slalom_sector.csv "$evidence/slalom_sector.csv"
install -m 0644 "$demo_workspace"/san-de9-demo.*/evidence/run.log "$evidence/slalom-run.log"
echo "PASS: unit, deterministic comparison and ROS slalom validation"
