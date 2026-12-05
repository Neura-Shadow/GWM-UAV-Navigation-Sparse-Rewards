"""One-way content-addressed build of the P9 package; never launches runtime (mirrors `p8_build.py`).

* Mirrors `gwm_dynamic_navigation` into ~/uav_autonomy/p9_ws/<package-hash>.
* Runs colcon build (the P2-P4 installs are sourced by `build_p9.sh`).
* Writes state/p9-built.json, whose `package_hash` the P9 manifest compares with the package source.

The build is a P9-M3 step and needs its own operator authorization (contract §13).
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

P9 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(P9 / "scripts"))
import p9_manifest  # noqa: E402


def build():
    root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))).resolve()
    if Path.home().resolve() not in root.parents:
        raise ValueError("Linux HOME workspace required")
    manifest = p9_manifest.package_manifest()
    identity = p9_manifest.package_hash(manifest)
    workspace = root / "p9_ws" / identity
    source = workspace / "src/gwm_dynamic_navigation"
    if source.exists():
        for name, value in manifest.items():
            if p9_manifest.digest(source / name) != value:
                raise ValueError("Existing build mirror modified: " + name)
    else:
        for name in manifest:
            destination = source / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(p9_manifest.PACKAGE / name, destination)
    subprocess.run(["colcon", "build", "--packages-select", "gwm_dynamic_navigation", "--executor", "sequential"],
                   cwd=workspace, check=True)
    installed = next((workspace / "install").rglob("site-packages/gwm_dynamic_navigation/__init__.py")).parent
    receipt = {"contract": "p9-dynamic-navigation-build-v1", "package_hash": identity, "source_files": manifest,
               "workspace": str(workspace), "install": str(workspace / "install"),
               "installed_source_files": {p.relative_to(installed).as_posix(): p9_manifest.digest(p)
                                          for p in sorted(installed.rglob("*.py"))}}
    (root / p9_manifest.BUILD_RECEIPT).write_text(json.dumps(receipt, indent=2, allow_nan=False) + "\n")
    print("P9 package built: " + identity, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", action="store_true")
    if parser.parse_args().build:
        build()
    else:
        print("No build/runtime action. Use build_p9.sh --build (a P9-M3 step, separately authorized).")
