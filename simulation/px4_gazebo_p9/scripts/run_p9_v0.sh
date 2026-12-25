#!/usr/bin/env bash
# One P9 V0 ground run inside a fresh private namespace. Invoked by p9_v0_sequence.py execute only.
# Gazebo server only: no PX4, no flight API. Without --run nothing starts. --kill-child: if the sequence has to kill
# this wrapper (the run deadline), the whole namespace goes with it.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../px4_gazebo/scripts/common.sh"
P9_SCRIPTS=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ $# == 0 || ${1:-} == --help ]]; then
  echo 'No runtime started. Use p9_v0_sequence.py execute; it invokes: --run --config Ck --index i --run-id ID --consumed MARKER'
  exit 0
fi
[[ $1 == --run ]] || fail 'Explicit --run required'
for gate in GWM_ALLOW_OPTIONAL_RUNTIME GWM_ALLOW_P9_V0; do
  [[ ${!gate:-} == 1 ]] || fail "Missing $gate=1"
done
check_root
verify_checkout "$PX4_DIR" px4
exec 9> "$SIM_ROOT/state/p1.lock"
flock -n 9 || fail 'Another validation already owns this workspace'
clean_linux_env
set +u
source /opt/ros/jazzy/setup.bash
set -u
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
exec unshare --user --map-current-user --keep-caps --net --mount --pid --fork --mount-proc --kill-child \
  bash -c 'ip link set lo up; ip link set lo multicast on; exec /usr/bin/python3 "$@"' bash \
  "$P9_SCRIPTS/p9_v0_runner.py" "$@"
