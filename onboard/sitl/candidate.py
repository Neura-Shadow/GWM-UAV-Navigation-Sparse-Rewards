"""The M4A candidate: everything that the rehearsals and the five flights depend on, with its SHA-256 (P10-M4A step 3).

  candidate.py freeze --image DIR --policy-approval FILE --output FILE [--development]
  candidate.py verify FILE

It holds P9's accepted candidate (verified again as a whole, and P3 to P8 inside it), M4A's own files, the onboard image, the
installed package versions, the flights and the one world that P9 does not have. A development candidate can only rehearse on
the ground. Every flight also needs an authorization that names it, and is used up when it starts: nothing flies twice.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
P9 = REPO / "simulation/px4_gazebo_p9"
sys.path[:0] = [str(HERE), str(P9 / "scripts"), str(REPO / "simulation/px4_gazebo/validation")]
import image  # noqa: E402
import p9_flight_assets as FA  # noqa: E402
import p9_manifest  # noqa: E402
import p9_worlds  # noqa: E402
from p3_mavlink import load_policy  # noqa: E402
from p3_provenance import atomic_json, canonical_sha256, digest, strict_json  # noqa: E402

CONTRACT, PHASE = "p10-m4a-candidate-v1", "P10-M4A"
AUTHORIZATION = "p10-m4a-authorization-v1"
P9_CANDIDATE, P9_SHA256 = "state/p9-candidate-d1e6247.json", "d84db4246fcde3980f66548a691a3e948e5c420af2c49ce6587c410f0fb0d7bc"
OWNER, P3_OWNER = HERE / "owner/p10_namespace_owner.py", REPO / "simulation/px4_gazebo/scripts/p3_namespace_owner.py"
SOURCES = ("onboard/start.py", "onboard/gwm_onboard/*.py", "onboard/configs/*", "onboard/tools/*.py", "onboard/sitl/*",
           "onboard/sitl/owner/*", "tools/evidence_recorder/*.py")


def flights():
    return strict_json(HERE / "flights.json")


def flight(name):
    return next(f for f in flights()["rehearsals"] + flights()["flights"] if f["name"] == name)


def scenarios():
    """P9's scenarios, unchanged, and M4A's one."""
    doc = FA.scenarios()
    return {**doc, "scenarios": doc["scenarios"] + strict_json(HERE / "scenarios.json")["scenarios"]}


def worlds(root):
    """What P9's candidate records for each of its worlds, for M4A's."""
    base = (p9_manifest.px4_gz_dirs(root)[0] / "default.sdf").read_text()
    sha = lambda text: hashlib.sha256(text.encode()).hexdigest()
    return {s["id"]: {"world_sha256": sha(FA.world(s, base, scenarios()["envelope"])[0]), "scenario_sha256": s["sha256"],
                      "trajectories_sha256": sha(p9_worlds.trajectories(s["obstacles"])) if s["obstacles"] else None}
            for s in strict_json(HERE / "scenarios.json")["scenarios"]}


def sources():
    files = {p for pattern in SOURCES for p in REPO.glob(pattern) if p.is_file()}
    return {p.relative_to(REPO).as_posix(): digest(p) for p in sorted(files)}


def onboard_image(folder):
    built = image.verify(folder)
    changed = image.installed_differences(built)
    if changed:
        raise ValueError("installed packages are no longer those of the onboard image: " + json.dumps(changed))
    return {"folder": str(folder), "record_sha256": digest(Path(folder) / "IMAGE.json"), "tree_sha256": built["tree_sha256"]}


def candidate(root, folder, approval, development):
    root = Path(root)
    p9, p9_sha = p9_manifest.verify_current(root, root / P9_CANDIDATE)
    if p9_sha != P9_SHA256:
        raise ValueError("not the accepted P9 candidate")
    if digest(OWNER) != digest(P3_OWNER):
        raise ValueError("the owner copy differs from P3's")
    policy = load_policy(REPO / "simulation/px4_gazebo/configs/p3_native_command_policy.json", "A", approval)
    if not str(policy["approval"].get("candidate_phase", "")).startswith(PHASE) or policy["approval"].get("development_only") is not development:
        raise PermissionError("the approval of the ground station's commands is not for this kind of M4A candidate")
    return {"contract": CONTRACT, "development": development, "p9": {"path": P9_CANDIDATE, "sha256": p9_sha}, "sources": sources(),
            "image": onboard_image(folder), "flights": flights(), "worlds": worlds(root), "native_command_policy": policy}


def identity(doc):
    return canonical_sha256({k: v for k, v in doc.items() if k != "frozen_unix_ns"})


def freeze(root, output, folder, approval, development):
    doc = {**candidate(root, folder, approval, development), "frozen_unix_ns": time.time_ns()}
    atomic_json(output, doc, exclusive=True)
    return identity(doc)


def verify_current(root, path):
    doc = strict_json(path)
    if doc.get("contract") != CONTRACT:
        raise ValueError("not an M4A candidate")
    now = candidate(root, doc["image"]["folder"], doc["native_command_policy"]["approval_path"], doc["development"])
    different = sorted(k for k in set(now) | set(doc) if k != "frozen_unix_ns" and now.get(k) != doc.get(k))
    if different:
        raise ValueError("changed since the candidate was frozen: " + ", ".join(different))
    return doc, identity(doc)


def p9_view(root, doc):
    """P9's candidate as P9's runner reads it, with M4A's world and approval added."""
    p9 = strict_json(Path(root) / doc["p9"]["path"])
    p9["runtime"]["native_command_policy"] = doc["native_command_policy"]
    p9["worlds"]["scenarios"].update(doc["worlds"])
    return p9


# ---- authorization ---------------------------------------------------------------------------------------------------------
def require_authorization(path, sha, doc, name=None):
    """The operator's word for certain flights of exactly this candidate."""
    value = strict_json(path)
    kind = "rehearsals" if doc["development"] else "flights"
    if value.get("contract") != AUTHORIZATION or value.get("candidate_sha256") != sha:
        raise PermissionError("the authorization is not for this candidate")
    if value.get("authorized") is not True or not value.get("authorized_by") or value.get("simulation_only") is not True:
        raise PermissionError("not an explicit authorization for simulated flight")
    allowed = [f["name"] for f in doc["flights"][kind]]
    if not value.get("flights") or not set(value["flights"]) <= set(allowed) or (name and name not in value["flights"]):
        raise PermissionError("this candidate may only do its %s, and only those that the authorization names" % kind)
    return value


def marker(root, sha, authorization, name):
    return Path(root) / "state" / ("p10-m4a-%s-%s-%s.consumed.json" % (sha[:12], digest(authorization)[:12], name))


def consume(root, sha, authorization, name):
    """Use up the authorization for one flight. A second start fails here."""
    path = marker(root, sha, authorization, name)
    atomic_json(path, {"candidate_sha256": sha, "authorization_sha256": digest(authorization), "flight": name,
                       "consumed_unix_ns": time.time_ns()}, exclusive=True)
    return path


def workspace():
    return Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="action", required=True)
    make = sub.add_parser("freeze")
    make.add_argument("--image", required=True, type=Path)
    make.add_argument("--policy-approval", required=True, type=Path)
    make.add_argument("--output", required=True, type=Path)
    make.add_argument("--development", action="store_true")
    sub.add_parser("verify").add_argument("candidate", type=Path)
    args = parser.parse_args(argv)
    if args.action == "freeze":
        print(freeze(workspace(), args.output, args.image, args.policy_approval, args.development))
    else:
        print(verify_current(workspace(), args.candidate)[1])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
