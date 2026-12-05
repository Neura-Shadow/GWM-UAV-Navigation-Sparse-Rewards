#!/usr/bin/env bash
# Offline only: the P9 evaluation (`evaluate`) or classification (`classify`) of one finalized P9 run.
# It runs in the accepted evaluators' environment (venv-px4 holds pyulog). The P9 install is never sourced, so the
# evaluator cannot import the stack (H8).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../px4_gazebo/scripts/common.sh"
P9_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ $# == 0 || ${1:-} == --help ]]; then
  echo 'Offline only: verify_p9_evidence.sh evaluate|classify ABSOLUTE_P9_RUN_DIRECTORY'
  exit 0
fi
[[ $# == 2 && ( $1 == evaluate || $1 == classify ) && -f $2/summary.json ]] || fail 'evaluate|classify and one existing P9 run required'
clean_linux_env
set +u
source /opt/ros/jazzy/setup.bash
source "$ROS_WS/install/setup.bash"
for receipt in p2-built.json p3-built.json p4-built.json; do
  install=$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["install"])' "$SIM_ROOT/state/$receipt")
  source "$install/setup.bash"
done
set -u
export PYTHONNOUSERSITE=1
if [[ $1 == evaluate ]]; then
  exec "$SIM_ROOT/venv-px4/bin/python" "$P9_DIR/validation/p9_flight_evaluate.py" "$2"
fi
exec "$SIM_ROOT/venv-px4/bin/python" "$P9_DIR/validation/p9_classify.py" "$2"
