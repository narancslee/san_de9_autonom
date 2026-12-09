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
TMPDIR="$evidence" bash scripts/run_demo.sh 2>&1 | tee "$evidence/demo.log"
echo "PASS: unit, deterministic comparison and ROS slalom validation"
