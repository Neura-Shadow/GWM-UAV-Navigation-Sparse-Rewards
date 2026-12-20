"""Build the onboard runtime as one folder that needs nothing else from this repository, and check it (P10-M3A).

  package.py build --out DIR [--tested COMMIT]
  package.py check DIR RUN_DIR [RUN_DIR ...]

**build** copies the runtime, the start file, the settings and the accepted files, each at the same place as in the repository,
and writes two lists:
* `PACKAGE.json`: the SHA-256 of every file. With `--tested`, also which runtime files differ from that commit.
* `REQUIRED_PACKAGES.txt`: the Ubuntu and ROS packages that the running processes really loaded, with their versions.
**check** builds a small root directory from only those packages and what they depend on. Inside it there is no repository,
no home directory and no network. There it repeats recorded flights exactly, and starts the three real processes once.
It needs Linux, `dpkg` and `bwrap`.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

REPO = Path(__file__).resolve().parents[2]
OWN = ("onboard/start.py", "onboard/configs/*.json", "onboard/gwm_onboard/*.py", "onboard/gwm_onboard/*.json")
DATA = ("simulation/px4_gazebo/configs/p3_fastdds.xml",)  # the sensor transport profile, which no code file names
LISTS = ("PACKAGE.json", "REQUIRED_PACKAGES.txt")
LOADED = """
import json, sys
extras = {{f for f in (getattr(m, "__file__", None) for m in list(sys.modules.values())) if f and "/dist-packages/" in f}}
sys.path.insert(0, {onboard!r})
import gwm_onboard
from gwm_onboard import control, perception, fast, records, monitor, replay
if {ros!r}:
    import rclpy
    from gwm_onboard import ros_nodes
    from px4_msgs import msg
    from sensor_msgs.msg import Image, CameraInfo, LaserScan
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node("package_list")
    kept = [node.create_publisher(t, "x%d" % n, 1) for n, t in enumerate((Image, CameraInfo, LaserScan, Clock, String, msg.VehicleCommand))]
files = {{getattr(m, "__file__", None) for m in list(sys.modules.values())}} | {{sys.executable}}
files |= {{line.split(None, 5)[5].strip() for line in open("/proc/self/maps") if len(line.split(None, 5)) > 5}}
print("FILES " + json.dumps(sorted(f for f in files - extras if f and f.startswith("/"))))
"""  # `extras`: what other installed programs add to every Python start on this computer
TRY_PROCESSES = """
import json, signal, subprocess, sys, time
started = subprocess.Popen([sys.executable, "start.py", "--mode", "replay", "--config", "configs/replay.json", "--records", "/tmp/r"])
time.sleep(8)
started.send_signal(signal.SIGINT)
print("start.py ended with", started.wait(100))
for name in ("monitor", "perception", "control"):
    r = json.load(open("/tmp/r/%s/result.json" % name))
    print(name, {k: r[k] for k in ("records_complete", "outcome", "failure", "maps", "board_samples") if k in r})
"""


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def files():
    """Every repository-relative path of the folder."""
    accepted = json.loads((REPO / "onboard/gwm_onboard/accepted_sha256.json").read_text(encoding="utf-8"))["files"]
    own = [p.relative_to(REPO).as_posix() for pattern in OWN for p in REPO.glob(pattern)]
    return sorted({*own, *accepted, *DATA})


def run(command, **kwargs):
    return subprocess.run(command, capture_output=True, text=True, **kwargs)


def owners(paths):
    """The installed packages that own these files; files without one are returned separately."""
    found, unknown = set(), set()
    for path in paths:
        for name in dict.fromkeys((path, os.path.realpath(path), re.sub("^/usr/lib", "/lib", os.path.realpath(path)))):
            out = run(["dpkg-query", "--search", name])
            if out.returncode == 0:
                found |= {p.strip().split(":")[0] for p in out.stdout.split(": ")[0].split(",")}
                break
        else:
            unknown.add(path)
    return found, unknown


def loaded_packages(onboard, ros):
    out = run([sys.executable, "-B", "-c", LOADED.format(onboard=str(onboard), ros=ros)])
    listed = [line for line in out.stdout.splitlines() if line.startswith("FILES ")]
    if not listed:
        raise RuntimeError(out.stderr)
    return owners([p for p in json.loads(listed[0][6:]) if not p.startswith(str(onboard.parent)) and not p.startswith("/dev")])


def versions(names):
    """{name: (version, dependencies)} of installed packages."""
    out = run(["dpkg-query", "-W", "-f", "${binary:Package}\t${Version}\t${Depends}, ${Pre-Depends}\n", *sorted(names)])
    rows = (line.split("\t") for line in out.stdout.splitlines())
    return {r[0].split(":")[0]: (r[1], [[c.split("(")[0].strip().split(":")[0] for c in d.split("|")] for d in r[2].split(",") if d.strip()])
            for r in rows}


def closure(names):
    """These packages and the installed ones they depend on."""
    done, new = {}, set(names)
    while new:
        found = versions(new)
        done.update(found)
        wanted = {c for _, depends in found.values() for choice in depends for c in choice}
        new = {n for n in versions(wanted) if n not in done} if wanted else set()
    return done


def build(out, tested):
    out.mkdir(parents=True)
    for path in files():
        (out / path).parent.mkdir(parents=True, exist_ok=True)
        (out / path).write_bytes((REPO / path).read_bytes().replace(b"\r\n", b"\n"))
    plain, _ = loaded_packages(out / "onboard", False)
    ros, unknown = loaded_packages(out / "onboard", True)
    own = sorted({re.split(r"/(?:lib|share)/", p)[0] for p in unknown})
    lines = ["# Loaded by the onboard processes on this computer (package, version). apt adds what these depend on.",
             "# numbers only (gwm_onboard.replay)"]
    lines += ["%s %s" % (n, v) for n, (v, _) in sorted(versions(plain).items())]
    lines += ["# also needed by the three processes"]
    lines += ["%s %s" % (n, v) for n, (v, _) in sorted(versions(ros - plain).items())]
    lines += ["# not from a package: px4_msgs for PX4 v1.17.0, built from source"]
    (out / LISTS[1]).write_text("\n".join(lines) + "\n")
    package = {"files": {p: sha(out / p) for p in files()}, "required_packages_sha256": sha(out / LISTS[1]), "built_from_source": len(own)}
    if tested:
        git = run(["git", "-C", str(REPO), "ls-tree", "-r", "--name-only", tested])
        if git.returncode:
            raise RuntimeError(git.stderr)
        listed, package["tested_commit"] = set(git.stdout.splitlines()), tested
        package["different_from_tested"] = sorted(p for p in files() if p not in listed or hashlib.sha256(subprocess.run(
            ["git", "-C", str(REPO), "show", tested + ":" + p], capture_output=True).stdout.replace(b"\r\n", b"\n")).hexdigest() != package["files"][p])
    (out / LISTS[0]).write_text(json.dumps(package, indent=1) + "\n")
    return package, own


def root_of(names, root):
    """A root directory with only the files of these packages."""
    for link in ("bin", "lib", "lib64", "sbin"):
        (root / "usr" / link).mkdir(parents=True, exist_ok=True)
        (root / link).symlink_to("usr/" + link)
    listed = run(["dpkg-query", "--listfiles", *sorted(names)]).stdout.splitlines()
    for path in dict.fromkeys(listed):
        if not path.startswith(("/usr/", "/lib", "/bin/", "/opt/")) or path.startswith(("/usr/share/doc", "/usr/share/man")):
            continue
        source, target = Path(path), root / re.sub("^/(bin|lib|lib64|sbin)/", r"usr/\1/", path).lstrip("/")
        if source.is_symlink() or source.is_file():
            target.parent.mkdir(parents=True, exist_ok=True)
            if not os.path.lexists(target):
                shutil.copy2(source, target, follow_symlinks=False)
    shutil.copytree("/etc/alternatives", root / "etc/alternatives", symlinks=True)
    for link in Path("/usr/lib/x86_64-linux-gnu").iterdir():  # an installation makes these links: which BLAS library NumPy uses
        target = os.readlink(link) if link.is_symlink() else ""
        if target.startswith("/etc/alternatives/") and (root / os.path.realpath(link).lstrip("/")).exists():
            (root / str(link).lstrip("/")).symlink_to(target)


def check(folder, runs):
    package = json.loads((folder / LISTS[0]).read_text())
    here = {p.relative_to(folder).as_posix() for p in folder.rglob("*") if p.is_file()} - set(LISTS)
    result = {"files": len(here), "files_unchanged": here == set(package["files"]) and all(sha(folder / p) == s for p, s in package["files"].items())}
    parts = (folder / LISTS[1]).read_text().split("# also needed")
    names = [{line.split()[0] for line in text.splitlines() if line and line[0] != "#" and not line.startswith(" ")} for text in
             (parts[0], "\n".join(p.split("\n", 1)[1] if n else p for n, p in enumerate(parts)))]
    px4_msgs = next(Path(p) for p in os.environ.get("AMENT_PREFIX_PATH", "").split(":") if p.endswith("/px4_msgs"))
    with tempfile.TemporaryDirectory(dir=Path.home()) as tmp:
        for kind, packages in zip(("numbers", "processes"), names):
            root = Path(tmp) / kind
            root.mkdir()
            all_of_them = closure(packages)
            root_of(all_of_them, root)
            box = ["bwrap", "--unshare-all", "--die-with-parent", "--ro-bind", str(root / "usr"), "/usr", "--ro-bind", str(root / "etc"), "/etc",
                   *(x for link in ("bin", "lib", "lib64", "sbin") for x in ("--symlink", "usr/" + link, "/" + link)),
                   "--proc", "/proc", "--dev", "/dev", "--tmpfs", "/tmp", "--ro-bind", str(folder), "/runtime", "--chdir", "/runtime/onboard",
                   "--clearenv", "--setenv", "PYTHONDONTWRITEBYTECODE", "1", "--setenv", "PATH", "/usr/bin", "--setenv", "HOME", "/tmp"]
            if kind == "numbers":
                box += [x for n, r in enumerate(runs) for x in ("--ro-bind", str(r), "/runs/%d/%s" % (n, r.name))]
                out = run([*box, "python3", "-m", "gwm_onboard.replay", *("/runs/%d/%s" % (n, r.name) for n, r in enumerate(runs))])
            else:
                (root / "opt").mkdir(exist_ok=True)
                paths = [str(p) for p in ("/px4_msgs", "/opt/ros/jazzy")]
                box += ["--ro-bind", str(root / "opt"), "/opt", "--ro-bind", str(px4_msgs), "/px4_msgs",
                        "--setenv", "AMENT_PREFIX_PATH", ":".join(paths), "--setenv", "ROS_DISTRO", "jazzy",
                        "--setenv", "LD_LIBRARY_PATH", "/px4_msgs/lib:/opt/ros/jazzy/lib:/opt/ros/jazzy/lib/x86_64-linux-gnu",
                        "--setenv", "PYTHONPATH", ":".join(p + "/lib/python3.12/site-packages" for p in paths)]
                out = run([*box, "python3", "-c", TRY_PROCESSES])
            result[kind] = {"packages": len(all_of_them), "exit_code": out.returncode, "output": out.stdout[-6000:], "errors": out.stderr[-3000:]}
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    one = commands.add_parser("build")
    one.add_argument("--out", required=True, type=Path)
    one.add_argument("--tested")
    two = commands.add_parser("check")
    two.add_argument("folder", type=Path)
    two.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args(argv)
    if args.command == "build":
        package, own = build(args.out.resolve(), args.tested)
        print(len(package["files"]), "files; different from the tested commit:", package.get("different_from_tested"), "; not from a package:", own)
        return 0
    result = check(args.folder.resolve(), [r.resolve() for r in args.runs])
    for kind in ("numbers", "processes"):
        print("==", kind, result[kind]["packages"], "packages, exit code", result[kind]["exit_code"])
        print(result[kind]["output"], result[kind]["errors"])
    print("files unchanged:", result["files_unchanged"])
    return 0 if result["files_unchanged"] and result["numbers"]["exit_code"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
