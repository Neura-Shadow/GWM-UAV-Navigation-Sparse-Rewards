"""Start one onboard process:  python3 -m gwm_onboard <perception|control|monitor> --mode MODE --config FILE --records DIR

There is no default mode. `vehicle` is refused by every P10 build. `--rehearse SECONDS` (control, `sitl` only): wait for the
start gate, stay that long, and end. No publisher to PX4 is created and nothing is sent.
"""
import argparse
from pathlib import Path

import gwm_onboard
from gwm_onboard import accepted, config


def main(argv=None):
    parser = argparse.ArgumentParser(prog="gwm_onboard", description=__doc__)
    parser.add_argument("process", choices=("perception", "control", "monitor"))
    parser.add_argument("--mode", required=True, choices=config.MODES)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--records", required=True, type=Path, help="one new directory per run, shared by the processes")
    parser.add_argument("--rehearse", type=float, metavar="SECONDS")
    args = parser.parse_args(argv)
    settings = config.load(args.config, args.mode)
    if args.rehearse is not None and (args.process != "control" or args.mode != "sitl" or not args.rehearse > 0):
        parser.error("--rehearse is for control in sitl mode, with a time above 0")
    settings.rehearse = args.rehearse
    from gwm_onboard import ros_nodes
    accepted.verify()  # after the imports, so that it also sees where each module came from
    return getattr(ros_nodes, args.process)(settings, args.records)


if __name__ == "__main__":
    raise SystemExit(main())
