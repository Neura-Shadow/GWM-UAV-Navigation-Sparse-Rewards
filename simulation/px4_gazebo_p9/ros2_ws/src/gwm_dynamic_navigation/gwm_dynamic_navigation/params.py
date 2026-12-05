"""P9 stack parameters: the bound `p9_stack_params.json` (bound by the P9 specs) and the M2 `p9_impl_params.json`.

`load` returns one read-only view. The contract-derived values come only from the bound file. The implementation
values are the bound file's `initial_implementation`, updated by the M2 file's explicit overrides, plus the M2-only
fields. No P9 module reads a scenario, trajectory or truth topic (B4): these files hold declared parameters only.
"""
import copy
import hashlib
import json
from pathlib import Path

P9 = Path(__file__).resolve().parents[4]
STACK = P9 / "configs/p9_stack_params.json"
IMPL = P9 / "configs/p9_impl_params.json"


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(stack=STACK, impl=IMPL):
    s = json.loads(Path(stack).read_text())
    m = json.loads(Path(impl).read_text())
    if s.get("contract") != "p9-stack-params-v1" or m.get("contract") != "p9-impl-params-v1":
        raise ValueError("unexpected P9 parameter contracts")
    implementation = copy.deepcopy(s["initial_implementation"])
    for section, values in m["overrides_of_initial_implementation"].items():
        implementation.setdefault(section, {}).update(values)
    for section in ("fusion", "tracker", "planner", "topics"):
        implementation.setdefault(section, {}).update(m.get(section, {}))
    return {"contract": copy.deepcopy(s["contract_derived"]), "impl": implementation,
            "sha256": {"stack": digest(stack), "impl": digest(impl)}}


def load_bound(stack, impl, stack_sha256, impl_sha256):
    """`load`, refusing files that differ from the hashes the run is bound to (B5, FC-8)."""
    if digest(stack) != stack_sha256 or digest(impl) != impl_sha256:
        raise ValueError("p9_parameters_differ_from_their_bound_hashes")
    return load(stack, impl)
