"""Start the three onboard processes together, each with the transport settings it needs:

  python3 start.py --mode replay|sitl --config configs/<mode>.json --records DIR [--rehearse SECONDS]

ROS 2 Jazzy and `px4_msgs` must be sourced. Control flies one mission and ends. This program then stops the other two, waits
until their records are written, and returns control's exit code. If perception or the monitor ends first, control is NOT
stopped: it notices the missing data itself and hovers, then lands (specification §10). In `sitl` mode control also needs
P2's four permission variables; nothing here sets them. With `--rehearse` control ends that long after the start gate has passed
and never sends anything to PX4 (P10-M4A's ground rehearsal).
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ONBOARD = Path(__file__).resolve().parent
sys.path.insert(0, str(ONBOARD))
import gwm_onboard  # noqa: E402,F401
from gwm_onboard import accepted  # noqa: E402
from gwm_px4_control.execution_timing import controller_transport_env  # noqa: E402

SENSOR_PROFILE = ONBOARD / "configs/network_fastdds.xml"


def environments(base=None):
    """(for perception, for control and the monitor)."""
    base = {**(os.environ if base is None else base), "PYTHONDONTWRITEBYTECODE": "1"}
    base["PYTHONPATH"] = os.pathsep.join([str(ONBOARD), base.get("PYTHONPATH", "")])
    timing = json.loads(accepted.config_path("timing").read_text())
    return {**base, "FASTRTPS_DEFAULT_PROFILES_FILE": str(SENSOR_PROFILE)}, {**base, **controller_transport_env(timing)}


def command(process, mode, config, records):
    return [sys.executable, "-m", "gwm_onboard", process, "--mode", mode, "--config", str(config), "--records", str(records)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mode", required=True, choices=("replay", "sitl"))
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--records", required=True, type=Path)
    parser.add_argument("--rehearse", type=float, metavar="SECONDS")
    args = parser.parse_args(argv)
    sensor, other = environments()
    started, stop = {}, []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.append(True))
    for name, env in (("monitor", other), ("perception", sensor), ("control", other)):
        extra = ["--rehearse", str(args.rehearse)] if name == "control" and args.rehearse else []
        started[name] = subprocess.Popen(command(name, args.mode, args.config, args.records) + extra, env=env, start_new_session=True)
    while started["control"].poll() is None and not stop:
        time.sleep(0.1)
    for name in ("control", "perception", "monitor"):
        if started[name].poll() is None:
            started[name].send_signal(signal.SIGINT)
    for name, process in started.items():
        try:
            process.wait(70)  # the writers may need up to 60 s to finish on a slow disk
        except subprocess.TimeoutExpired:
            print("start: %s did not end; it is stopped now and its records may be incomplete" % name, file=sys.stderr)
            process.kill()
            process.wait()
    print(json.dumps({"exit_codes": {name: p.returncode for name, p in started.items()}}))
    return started["control"].returncode


if __name__ == "__main__":
    raise SystemExit(main())
