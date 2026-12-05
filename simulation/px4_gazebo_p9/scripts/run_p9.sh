#!/usr/bin/env bash
# One P9 flight inside a fresh private namespace. Invoked by run_p9_block.py only.
# Mirrors simulation/px4_gazebo_p8/scripts/run_p8.sh, with the P9 build receipt and install in place of P5's and P8's.
# It execs the byte-identical owner copy in ../owner (which dispatches to p9_runner.py). Without --run nothing starts.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../px4_gazebo/scripts/common.sh"
P9_OWNER=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../owner" && pwd)
if [[ $# == 0 || ${1:-} == --help ]]; then
  echo 'No runtime started. Use run_p9_block.py; it invokes: --run --item ... --scope ...'
  exit 0
fi
[[ $1 == --run ]] || fail 'Explicit --run required'
for gate in GWM_ALLOW_OPTIONAL_RUNTIME GWM_RUN_GAZEBO_PX4_TESTS GWM_ALLOW_PX4_LAUNCH; do
  [[ ${!gate:-} == 1 ]] || fail "Missing $gate=1"
done
check_root
verify_checkout "$PX4_DIR" px4
verify_checkout "$ROS_WS/src/px4_msgs" px4_msgs
verify_checkout "$AGENT_DIR" dds_agent
for receipt in p2-built.json p3-built.json p4-built.json p9-built.json px4-mc-trace-built.json qgc-unattended-built.json p3-dds-agent-built.json; do
  [[ -f $SIM_ROOT/state/$receipt ]] || fail "Missing build receipt: $receipt"
done
exec 9> "$SIM_ROOT/state/p1.lock"
flock -n 9 || fail 'P1-P9 validation already owns this workspace'
clean_linux_env
set +u
source /opt/ros/jazzy/setup.bash
source "$ROS_WS/install/setup.bash"
for receipt in p2-built.json p3-built.json p4-built.json p9-built.json; do
  install=$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["install"])' "$SIM_ROOT/state/$receipt")
  source "$install/setup.bash"
done
set -u
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
exec unshare --user --map-current-user --keep-caps --net --mount --pid --fork --mount-proc \
  bash -c 'ip link set lo up; ip link set lo multicast on; exec /usr/bin/python3 "$@"' bash \
  "$P9_OWNER/p9_namespace_owner.py" "$@"
