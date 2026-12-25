"""Evidence Recorder V2 benchmark (spec §1.7), step R2-2. Read-only on runs; writes only in temporary directories and
the result file.

`replay`: one retained V1 recording is replayed through the full pipeline (`recorder.Recorder`, FULL_VALIDATION,
`hds-zlib1`) at its recorded cadence: each frame is submitted at its V1 acquisition time offset (30 Hz). Then:
* the stream is read back and verified (every CRC, every decoded `raw_sha256`);
* the decoded `raw_sha256` sequence must equal the V1 index;
* `v2_to_v1` must restore a `depth.bin` with the V1 SHA-256.

**Measured:** drops; encode latency p50/p99/max; end-to-end latency; recorder CPU (the encoder and writer threads'
CPU time plus the submit calls', over the replay wall time); process CPU; peak RSS (the process high-water mark at
close, source included, so an upper bound for the recorder); queue high-water; fsync latency; stored size against V1;
pacing lateness.

`all`: three recordings, each in a fresh process (so each peak RSS is its own), against the approved thresholds.

Usage (WSL, from /tmp): `python3 bench.py all --runs RUN RUN RUN --out RESULT.json`
"""
import argparse
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import sys
import tempfile
import time
import zlib

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import gws_format as F  # noqa: E402
import recorder as R  # noqa: E402
import v1_compat as V  # noqa: E402

THRESHOLDS = {"drops": 0, "encode_p99_ms": 15.0, "encode_max_ms": 33.0, "recorder_cpu_fraction": 0.35,
              "peak_rss_mb": 300.0, "stored_over_v1": 0.35}  # approved by the operator ("Approve, start R2-2")


def replay(run, work):
    run, work = Path(run), Path(work)
    rows = V.v1_index(run)
    width, height = rows[0]["width"], rows[0]["height"]
    depth = run / "sensors/depth.bin"
    source = {"v1_run": run.name, "v1_depth_bin_bytes": depth.stat().st_size, "v1_depth_bin_sha256": F.file_sha(depth),
              "v1_index_sha256": F.file_sha(run / "sensors/depth-index.jsonl"), "v1_frames": len(rows)}
    rec = R.Recorder(work / "stream", "depth", "depth_f32", (height, width), rate_hz=30, profile="FULL_VALIDATION",
                     codec="hds-zlib1", source=source, producer={"tool": "tools/evidence_recorder/bench.py"})
    stamp0 = rows[0]["acquisition_stamp_ns"]
    submit_cpu, late_max, n = 0.0, 0.0, 0
    cpu0, t_start = time.process_time(), time.perf_counter()
    for row, _stored, raw in V.v1_frames(run, rows):
        due = t_start + (row["acquisition_stamp_ns"] - stamp0) / 1e9
        now = time.perf_counter()
        if now < due:
            time.sleep(due - now)
        late_max = max(late_max, time.perf_counter() - due)
        c0 = time.thread_time()
        rec.submit(row["receipt_id"], raw, int(row["acquisition_stamp_ns"]), round(row["receipt_sim_s"] * 1e9),
                   round(row["receipt_wall_s"] * 1e9), accepted=bool(row.get("accepted")), extra={"v1": row})
        submit_cpu += time.thread_time() - c0
        n += 1
    closed = rec.close()
    wall = time.perf_counter() - t_start
    process_cpu = time.process_time() - cpu0
    peak_rss_mb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
    h = closed["extra"]["recorder"]
    v2_bytes = sum(s["bytes"] for s in closed["segments"])
    decoded = [r["raw_sha256"] for r, raw in F.read_stream(work / "stream", decode=True) if raw is not None]
    restored = V.v2_to_v1(work / "stream", work / "depth.bin")
    rec_cpu = h["encoder_cpu_s"] + h["writer_cpu_s"] + submit_cpu
    return {"run": run.name, "frames": n, "stored": h["stored"], "drops": h["dropped"], "complete": closed["complete"],
            "error": closed.get("error"), "replay_wall_s": wall, "pacing_late_max_ms": late_max * 1000.0,
            "encode_ms": h["encode_ms"], "e2e_ms": h["e2e_ms"], "fsync_ms_max": h["fsync_ms_max"], "fsyncs": h["fsyncs"],
            "submit_ms_max": h["submit_ms_max"], "raw_q_high_frames": h["raw_q_high_frames"], "raw_q_high_bytes": h["raw_q_high_bytes"],
            "enc_q_high": h["enc_q_high"], "queue_frames_limit": h["queue_frames_limit"],
            "recorder_cpu_s": rec_cpu, "recorder_cpu_fraction": rec_cpu / wall, "process_cpu_fraction": process_cpu / wall,
            "peak_rss_mb": peak_rss_mb, "v1_bytes": source["v1_depth_bin_bytes"], "v2_bytes": v2_bytes,
            "stored_over_v1": v2_bytes / source["v1_depth_bin_bytes"], "writer_mb_per_s": v2_bytes / 1e6 / wall,
            "round_trip_frames": len(decoded), "raw_sha256_equal_v1": decoded == [r["raw_sha256"] for r in rows],
            "restored_sha256": restored["sha256"], "restored_identical": restored["sha256"] == source["v1_depth_bin_sha256"]}


def judge(r):
    return {"drops": r["drops"] <= THRESHOLDS["drops"],
            "round_trip": r["complete"] and r["round_trip_frames"] == r["frames"] and r["raw_sha256_equal_v1"],
            "encode_p99_ms": r["encode_ms"]["p99"] <= THRESHOLDS["encode_p99_ms"],
            "encode_max_ms": r["encode_ms"]["max"] <= THRESHOLDS["encode_max_ms"],
            "recorder_cpu_fraction": r["recorder_cpu_fraction"] <= THRESHOLDS["recorder_cpu_fraction"],
            "peak_rss_mb": r["peak_rss_mb"] <= THRESHOLDS["peak_rss_mb"],
            "stored_over_v1": r["stored_over_v1"] <= THRESHOLDS["stored_over_v1"],
            "v2_to_v1": r["restored_identical"]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("replay")
    one.add_argument("--run", type=Path, required=True)
    one.add_argument("--out", type=Path, required=True)
    many = sub.add_parser("all")
    many.add_argument("--runs", nargs="+", type=Path, required=True)
    many.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.command == "replay":
        with tempfile.TemporaryDirectory(prefix="gws-bench-", dir="/tmp") as work:
            result = replay(args.run, work)
        args.out.write_text(json.dumps(result, indent=1, sort_keys=True) + "\n")
        return 0
    if args.out.exists():
        raise SystemExit("result exists: %s" % args.out)
    results = []
    with tempfile.TemporaryDirectory(prefix="gws-bench-results-", dir="/tmp") as tmp:
        for i, run in enumerate(args.runs):
            out = Path(tmp) / ("%d.json" % i)
            done = subprocess.run([sys.executable, str(Path(__file__)), "replay", "--run", str(run), "--out", str(out)],
                                  env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"))
            if done.returncode != 0:
                raise SystemExit("replay failed for %s" % run)
            r = json.loads(out.read_text())
            r["passed"] = judge(r)
            print(json.dumps({k: r[k] for k in ("run", "frames", "drops", "encode_ms", "recorder_cpu_fraction", "peak_rss_mb",
                                                "stored_over_v1", "restored_identical", "passed")}), flush=True)
            results.append(r)
    passed = {k: all(r["passed"][k] for r in results) for k in results[0]["passed"]}
    record = {"contract": "gwm-recorder-v2-r22-bench-v1", "step": "R2-2", "thresholds": THRESHOLDS,
              "tools": {p.name: F.file_sha(p) for p in sorted(HERE.glob("*.py")) if not p.name.startswith("test_")},
              "environment": {"python": platform.python_version(), "zlib": zlib.ZLIB_RUNTIME_VERSION, "machine": platform.machine(),
                              "cpus": os.cpu_count()},
              "recordings": results, "passed_by_threshold": passed, "passed": all(passed.values()),
              "frames": sum(r["frames"] for r in results)}
    with open(args.out, "x", encoding="utf-8") as stream:
        stream.write(json.dumps(record, indent=1, sort_keys=True) + "\n")
    print(json.dumps({"passed": record["passed"], "passed_by_threshold": passed, "frames": record["frames"]}, indent=1))
    return 0 if record["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
