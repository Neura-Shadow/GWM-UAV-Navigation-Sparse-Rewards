"""The disk of the onboard computer for M4A: one folder with only what the onboard side needs (P10-M4A).

  image.py build --out DIR [--tested COMMIT]
  image.py verify DIR

It holds the portable package (`tools/package.py`), the Ubuntu and ROS packages that the package lists, `px4_msgs`, the DDS
agent that P3 to P9 used, and `inside.py`. No Gazebo, no PX4, no repository. `IMAGE.json` has the version of every package and
one hash over all files. The candidate binds it, and every flight checks it again.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tools"))
import package  # noqa: E402

AGENT_RECEIPT = "state/p3-dds-agent-built.json"
GAZEBO = re.compile(r"(^|[/_\-.])(gz|gazebo|ign|ignition|libgz|libignition|sdformat)([\-_0-9.]|$)", re.I)


def tree(folder):
    """(hash over every path, content and link, number of files, bytes)"""
    total, count, size = hashlib.sha256(), 0, 0
    for directory, folders, names in os.walk(folder):
        folders.sort()
        for name in sorted(names + [f for f in folders if os.path.islink(os.path.join(directory, f))]):
            path = os.path.join(directory, name)
            if os.path.relpath(path, folder) == "IMAGE.json":
                continue
            if os.path.islink(path):
                content = "link " + os.readlink(path)
            else:
                with open(path, "rb") as stream:
                    content = hashlib.file_digest(stream, "sha256").hexdigest()
                size += os.path.getsize(path)
            total.update(("%s\0%s\n" % (os.path.relpath(path, folder), content)).encode())
            count += 1
    return total.hexdigest(), count, size


def gazebo_parts(folder):
    """Installed files whose name says Gazebo. A name that only ends in `.gz` is a compressed file. The runtime's own folder
    is left out: `simulation/px4_gazebo` is only where P2's and P3's accepted files live in the repository."""
    return sorted({os.path.relpath(os.path.join(d, n), folder) for part in ("root", "px4_msgs", "agent")
                   for d, ds, ns in os.walk(Path(folder) / part) for n in ds + ns if GAZEBO.search(n.removesuffix(".gz"))})


def agent_files(root):
    receipt = json.loads((root / AGENT_RECEIPT).read_text())
    if receipt.get("status") != "built" or package.sha(receipt["binary"]) != receipt["binary_sha256"]:
        raise ValueError("the DDS agent of P3 to P9 is missing or changed")
    return Path(receipt["binary"]), sorted(Path(receipt["library_dir"]).glob("*.so*")), receipt["binary_sha256"]


def build(out, root, tested=None):
    out.mkdir(parents=True)
    listed, _ = package.build(out / "runtime", tested)
    names = {line.split()[0] for line in (out / "runtime" / package.LISTS[1]).read_text().splitlines() if line and line[0] not in "# "}
    binary, libraries, agent_sha = agent_files(root)
    used = package.run(["ldd", str(binary)], env={**os.environ, "LD_LIBRARY_PATH": str(libraries[0].parent) + ":" + os.environ["LD_LIBRARY_PATH"]})
    found, unknown = package.owners([line.split()[2] for line in used.stdout.splitlines() if "=> /" in line])
    if [p for p in unknown if Path(p).parent != libraries[0].parent]:
        raise ValueError("the agent uses a library that no package owns: %s" % sorted(unknown))
    all_of_them = package.closure(names | found)
    package.root_of(all_of_them, out / "root")
    px4_msgs = next(Path(p) for p in os.environ.get("AMENT_PREFIX_PATH", "").split(":") if p.endswith("/px4_msgs"))
    shutil.copytree(px4_msgs, out / "px4_msgs", ignore=shutil.ignore_patterns("*.a", "include"))
    (out / "agent/lib").mkdir(parents=True)
    shutil.copy2(binary, out / "agent/MicroXRCEAgent")
    for library in libraries:
        shutil.copy2(library, out / "agent/lib" / library.name, follow_symlinks=False)
    (out / "side").mkdir()
    (out / "side/inside.py").write_bytes((HERE / "inside.py").read_bytes().replace(b"\r\n", b"\n"))
    parts = gazebo_parts(out)
    if parts:
        raise ValueError("Gazebo on the onboard side: " + ", ".join(parts[:10]))
    sha, count, size = tree(out)
    image = {"schema": "gwm-onboard-image-v1", "tree_sha256": sha, "files": count, "bytes": size, "agent_sha256": agent_sha,
             "runtime": listed, "inside_sha256": package.sha(out / "side/inside.py"),
             "packages": {n: v for n, (v, _) in sorted(all_of_them.items())}}
    (out / "IMAGE.json").write_text(json.dumps(image, indent=1) + "\n")
    return image


def verify(folder):
    """The image's record, if every file is as built and the runtime inside is today's; otherwise an error."""
    folder = Path(folder)
    image = json.loads((folder / "IMAGE.json").read_text())
    if tree(folder)[0] != image["tree_sha256"]:
        raise ValueError("a file of the onboard image has changed")
    plain = lambda path: hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    now = {p: plain(package.REPO / p) for p in package.files()}
    if now != image["runtime"]["files"] or plain(HERE / "inside.py") != image["inside_sha256"]:
        raise ValueError("the onboard image holds other files than the repository")
    return image


def installed_differences(image):
    """Packages whose installed version is no longer the one in the image: {name: [image, installed]}."""
    now = package.versions(image["packages"])
    return {n: [v, now[n][0] if n in now else None] for n, v in image["packages"].items() if n not in now or now[n][0] != v}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    one = commands.add_parser("build")
    one.add_argument("--out", required=True, type=Path)
    one.add_argument("--tested")
    two = commands.add_parser("verify")
    two.add_argument("folder", type=Path)
    args = parser.parse_args(argv)
    root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
    image = build(args.out.resolve(), root, args.tested) if args.command == "build" else verify(args.folder.resolve())
    print(json.dumps({**{k: image[k] for k in ("tree_sha256", "files", "bytes", "agent_sha256")}, "packages": len(image["packages"]),
                      "runtime_files": len(image["runtime"]["files"]), "changed_since": installed_differences(image)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
