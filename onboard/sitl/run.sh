#!/usr/bin/env bash
# One M4A flight or rehearsal in a private environment of its own. Started by sequencer.py only; without --run nothing starts.
# As simulation/px4_gazebo_p9/scripts/run_p9.sh, with the onboard side's processor and memory limits around it.
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/../../simulation/px4_gazebo/scripts/common.sh"
[[ ${1:-} == --run ]] || { echo 'No runtime started. Use sequencer.py.'; exit 0; }
for gate in GWM_ALLOW_OPTIONAL_RUNTIME GWM_RUN_GAZEBO_PX4_TESTS GWM_ALLOW_PX4_LAUNCH; do
  [[ ${!gate:-} == 1 ]] || fail "Missing $gate=1"
done
if [[ ${GWM_ONBOARD_SCOPE:-} != 1 ]]; then  # a part of the group tree for this command (tools/limits.py)
  export GWM_ONBOARD_SCOPE=1
  exec systemd-run --user --scope --quiet --collect -p Delegate=yes bash "$HERE/run.sh" "$@"
fi
own=/sys/fs/cgroup$(sed 's/^0:://' /proc/self/cgroup)
mkdir "$own/outside"
echo $$ > "$own/outside/cgroup.procs"
check_root
verify_checkout "$PX4_DIR" px4
verify_checkout "$ROS_WS/src/px4_msgs" px4_msgs
verify_checkout "$AGENT_DIR" dds_agent
exec 9> "$SIM_ROOT/state/p1.lock"
flock -n 9 || fail 'another simulation already owns this workspace'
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
  "$HERE/owner/p10_namespace_owner.py" "$@"
