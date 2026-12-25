"""Try the sealed onboard side, the cable and the two faults with a recorded flight (P10-M4A step 1). No PX4, no Gazebo.

  offline.py RUN_DIR --image DIR --out DIR [--fault kill|cut]

The player (`tools/player.py`) stands for the simulator's side. The onboard side is the real one: the sealed image, its limits,
the DDS agent and the three processes, on the other end of the virtual cable.
* `kill`: every onboard process dies after 2.0 m of the way, as when the board loses its power.
* `cut`: the cable is cut for 3 s after 2.0 m of the way.
`evaluate.py` then judges the onboard records. Here also: after the fault PX4's inputs must stay silent.
The recorded vehicle cannot react, so PX4's own landing is not shown here; the flights 4 and 5 show it.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "tools")]
import box  # noqa: E402
import cable  # noqa: E402
import evaluate  # noqa: E402
import limits  # noqa: E402

FAULT_AFTER_M, CUT_S, WATCH_S = 2.0, 3.0, 8.0
PRIVATE = ["unshare", "--user", "--map-current-user", "--keep-caps", "--net", "--mount", "--pid", "--fork", "--mount-proc"]
IN_FLIGHT_S = 0.05  # a message that was on its way when the fault came


def private(argv):
    """Start again with a network and processes of our own. Returns only there."""
    if os.environ.get("GWM_ONBOARD_PRIVATE") != "1":
        os.environ["GWM_ONBOARD_PRIVATE"] = "1"
        limits.step_aside()
        os.execvp(PRIVATE[0], [*PRIVATE, sys.executable, "-B", *argv])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--image", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--fault", choices=("kill", "cut"))
    args = parser.parse_args(argv)
    again = [str(Path(__file__).resolve()), *(argv if argv is not None else sys.argv[1:])]
    limits.enter(again)
    private(again)
    groups = limits.Groups(("onboard",), box.LIMITS["processors"], box.LIMITS["memory_bytes"])
    args.out.mkdir(parents=True)
    log = open(args.out / "events.jsonl", "w", buffering=1)
    events = []

    def note(event):
        events.append(event)
        log.write(json.dumps(event) + "\n")
    cable.ip("link", "set", "lo", "up", "multicast", "on")
    line = cable.Cable(note)
    env = {**os.environ, "ROS_DOMAIN_ID": "71", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
           "FASTRTPS_DEFAULT_PROFILES_FILE": str(HERE.parent / "configs/network_fastdds.xml")}
    env.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
    player = subprocess.Popen([sys.executable, "-B", str(HERE.parent / "tools/player.py"), str(args.run), "--wait", "--mark", str(FAULT_AFTER_M),
                               "--out", str(args.out / "player.json")], env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=open(args.out / "player.log", "w"), text=True)
    if player.stdout.readline().strip() != "loaded":
        raise SystemExit("the player did not load its flight; see its log")
    board = box.Box(args.image, args.out / "onboard", line, {"mode": "replay"}, {}, open(args.out / "onboard.log", "w"), groups.prefix("onboard"))
    player.stdin.write("0\n")
    player.stdin.flush()
    marked = float(player.stdout.readline().split()[1])
    note({"event": "two_metres", "monotonic_s": marked})
    if args.fault == "kill":
        note({"event": "onboard_killed", "monotonic_s": board.kill()})
        time.sleep(WATCH_S)
        note({"event": "after_the_kill", "monotonic_s": time.monotonic(), "onboard_exit_code": board.process.poll(),
              "processes_left": int((groups.groups["onboard"] / "cgroup.procs").read_text().strip() != ""), "simulator_end": cable.counters()})
        player.send_signal(signal.SIGINT)
    elif args.fault == "cut":
        line.cut()
        time.sleep(CUT_S)
        line.restore()
        time.sleep(WATCH_S)
        player.send_signal(signal.SIGINT)
    player.wait(300)
    if args.fault != "kill":
        end = time.monotonic() + (60 if args.fault else 15)
        while board.event("runtime_ended") is None and time.monotonic() < end:
            time.sleep(0.1)
        board.stop_runtime(90)
        board.shut_down()
    code = board.process.wait(30)
    note({"event": "onboard_side_ended", "monotonic_s": time.monotonic(), "exit_code": code, "limits": groups.result()})
    line.close()
    played = json.loads((args.out / "player.json").read_text())
    ending = {"kill": "killed", "cut": "cut", None: "completed"}[args.fault]
    fault = next((e["monotonic_s"] for e in events if e["event"] in ("onboard_killed", "cable_cut")), None)
    restored = next((e["monotonic_s"] for e in events if e["event"] == "cable_restored"), None)
    failures, facts = evaluate.onboard_side(args.out / "onboard", ending, fault, restored, mode="replay")
    last = max(played["last_received_wall_s"].values())
    if args.fault:
        facts["silent_after_the_fault"] = last <= fault + IN_FLIGHT_S
        facts["last_message_after_fault_s"] = last - fault
        if not facts["silent_after_the_fault"]:
            failures.append("a_message_reached_px4_after_the_fault")
    elif played["error"]:
        failures.append("player:" + played["error"])
    if args.fault == "kill" and any(e.get("processes_left") for e in events):
        failures.append("an_onboard_process_survived")
    result = {"passed": not failures, "failures": failures, "fault": args.fault, "facts": facts, "exit_code": code,
              "images_sent": played["sent"]["depth"], "player": {k: played[k] for k in ("error", "sent", "received", "commands", "repeated_segments")}}
    (args.out / "judged.json").write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps(result, indent=1))
    return 0 if not failures else 1


if __name__ == "__main__":
    raise SystemExit(main())
