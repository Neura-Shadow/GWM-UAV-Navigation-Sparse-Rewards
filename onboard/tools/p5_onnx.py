"""P5's frozen candidate ranker as an ONNX model, compared with its recorded flights (M1 §9, §11).

  python3 p5_onnx.py --out DIR RUN...

Needs the packages `onnx` and `onnxruntime`; use a virtual environment, not the flight interpreter. The model is not part
of the accepted P9 stack and nothing on board loads it. This only shows that an ONNX export can keep P5's choices.
Passes when every choice is equal and every score is within 1e-9, P5's own parity tolerance.
"""
import argparse
import json
from pathlib import Path
import platform
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
P5 = ROOT / "simulation/px4_gazebo_p5"
sys.path[:0] = [str(P5 / "ros2_ws/src/gwm_policy_control"), str(ROOT / "simulation/px4_gazebo_p4/ros2_ws/src/gwm_obstacle_avoidance")]
from gwm_policy_control import contracts  # noqa: E402
from gwm_policy_control.candidate_ranker import TIE_EPSILON  # noqa: E402
from gwm_policy_control.policy_ledger import decode_array  # noqa: E402
from gwm_policy_control.policy_runtime import FrozenPolicy  # noqa: E402

TOLERANCE = 1e-9  # PARITY_TOLERANCE in P5's training/p5_m3.py


def load_policy():
    path = next((P5 / "models").glob("p5-ranker-*.npz"))
    schema = contracts.schema_sha256(contracts.load_schema(P5 / "configs/p5_model_schema.json"))
    return FrozenPolicy.load(path, path.stem[len("p5-ranker-"):], schema, require_trained=True)


def export(policy, path):
    """The same arithmetic in float64: x W1 + b1, ReLU, W2 + b2, ReLU, W3 + b3."""
    import onnx
    from onnx import TensorProto, helper, numpy_helper
    nodes, last = [], "features"
    for n in (1, 2, 3):
        nodes.append(helper.make_node("MatMul", [last, "W%d" % n], ["m%d" % n]))
        nodes.append(helper.make_node("Add", ["m%d" % n, "b%d" % n], ["a%d" % n if n < 3 else "scores"]))
        if n < 3:
            nodes.append(helper.make_node("Relu", ["a%d" % n], ["h%d" % n]))
            last = "h%d" % n
    graph = helper.make_graph(
        nodes, "p5_ranker",
        [helper.make_tensor_value_info("features", TensorProto.DOUBLE, [contracts.SLOTS, contracts.FEATURES])],
        [helper.make_tensor_value_info("scores", TensorProto.DOUBLE, [contracts.SLOTS, 1])],
        [numpy_helper.from_array(np.array(policy._weights[k]), k) for k in sorted(contracts.LAYER_SHAPES)])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)], producer_name="gwm_onboard")
    model.ir_version = 8
    helper.set_model_props(model, {"p5_checkpoint_sha256": policy.sha256})
    onnx.checker.check_model(model, full_check=True)
    onnx.save(model, path)


def choices(scores, allowed):
    """The slots P5's rule chooses from: the best allowed score and everything within its tie distance."""
    return [int(i) for i in np.flatnonzero(allowed) if scores[i] >= scores[allowed].max() - TIE_EPSILON]


def compare(session, policy, run):
    out = {"inputs": 0, "choices_different": 0, "ties": 0, "scores_over_tolerance": 0, "largest_difference": 0.0,
           "bit_identical": 0, "numpy_differs_from_the_record": 0}
    for r in map(json.loads, (run / "p5/policy-ledger.jsonl").open()):
        if not (r.get("invoked") and r.get("features")):
            continue
        x, allowed, recorded = decode_array(r["features"]), np.array(r["allowed"], dtype=bool), np.array(r["scores"])
        scores = session.run(["scores"], {"features": x})[0][:, 0]
        worst = float(np.abs(scores - recorded).max())
        ours, theirs = choices(scores, allowed), choices(recorded, allowed)
        out["inputs"] += 1
        out["choices_different"] += ours != theirs or r["choice_slot"] not in ours
        out["ties"] += len(theirs) > 1
        out["scores_over_tolerance"] += not worst <= TOLERANCE
        out["largest_difference"] = max(out["largest_difference"], worst)
        out["bit_identical"] += bool(np.array_equal(scores, recorded))
        out["numpy_differs_from_the_record"] += not np.array_equal(policy.scores(x), recorded)
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("runs", nargs="+", type=Path)
    a = p.parse_args()
    import onnx
    import onnxruntime as ort
    a.out.mkdir(parents=True, exist_ok=True)
    policy, path = load_policy(), a.out / "p5-ranker.onnx"
    export(policy, path)
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
    result = {"checkpoint_sha256": policy.sha256, "onnx": onnx.__version__, "onnxruntime": ort.__version__,
              "numpy": np.__version__, "machine": platform.machine(), "tolerance": TOLERANCE,
              "flights": {run.name: compare(session, policy, run) for run in a.runs}}
    x, times = np.zeros((contracts.SLOTS, contracts.FEATURES)), []
    for _ in range(2000):
        t = time.perf_counter()
        session.run(["scores"], {"features": x})
        times.append(time.perf_counter() - t)
    result["run_ms_p50"], result["run_ms_p99"] = (round(float(v) * 1e3, 4) for v in np.percentile(times, [50, 99]))
    flights = result["flights"].values()
    result["passed"] = all(f["inputs"] and not f["choices_different"] and not f["scores_over_tolerance"] for f in flights)
    (a.out / "comparison.json").write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps(result, indent=1))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
