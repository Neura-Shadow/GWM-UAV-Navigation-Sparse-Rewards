# v3-SIM Evidence Recorder V2 and retention integration: implementation specification

**Status (2026-11-28, operator request "Post-P8 Engineering Maintenance and Storage Optimization"):**
* **Recorder V2 (§1):**
  * **R2-1 DONE** ("Start R2-1"): the format, the codecs and V1 compatibility, with 31 tests (§1.10).
  * **R2-2 DONE** ("Approve, start R2-2"; the §1.7 thresholds were approved as written): the asynchronous pipeline
    and the benchmark. Every threshold is met on 3 recordings (§1.11).
  * **R2-3 DONE** ("Start R2-3"): the independent `stream_eval_v2` (§1.12).
* **The maintenance milestone is CLOSED (2026-11-29):** closure criteria C1–C5 are all met (§4). P9 is next, under
  its own request and authorizations.
* **The P8 lineage (§2, §3): IMPLEMENTED, rehearsed and EXECUTED** ("Implement P8 lineage", "Execute P8 set"):
  29.58 GB reclaimed. Closure criteria C1, C2 and C4 are met (§4).
* **It builds on** the [retention design](v3_sim_evidence_retention_design.md): profiles §3.2, artifact classes
  §3.3, triggers §3.4, lifecycle §3.5, the executor §3.6, and the measurements §2 and §4. It does not repeat them.
* **Frozen and untouched:** every P2–P8 source, recorder, evaluator, manifest and acceptance record. V1 recordings
  stay readable by the frozen evaluators. V2 is for P9 onwards only.

## 1. Recorder V2 (M3)

### 1.1 Layout of a recording

Location: `streams/<stream_id>/` inside a run directory.

| File | Content |
|---|---|
| `stream.json` | the header: contract `gwm-evidence-stream-v2`, format version, stream id and type, dtype, shape, byte order (little-endian), codec id and parameters, profile, producer code hash, clock domains |
| `segment-NNNNN.gws` | segments of at most 1,024 frames or 64 MiB. Each starts with a segment header (magic `GWS2`, version, stream id hash). Each frame is a 64-byte frame header followed by the encoded payload. |
| `index.jsonl` | one row per **received** frame: `seq`, `sensor_stamp_ns`, `sim_ns`, `receipt_wall_ns`, `status` (`stored` / `dropped` / `not_stored_by_profile`), `drop_reason`, `segment`, `offset`, `enc_len`, `enc_crc32`, `raw_len`, `raw_sha256`, `codec`, `processed` |
| `closed.json` | the close marker. It carries counts (received = stored + dropped + not stored), the first and last stamps, each segment's SHA-256, the index SHA-256, the queue high-water mark and the zlib version. |

**The frame header** (fixed 64 bytes): magic, `seq` u64, `sensor_stamp_ns` i64, `sim_ns` i64, `codec` u16, `flags` u16,
`raw_len` u32, `enc_len` u32, `enc_crc32` u32, and the first 16 bytes of `raw_sha256`. The full `raw_sha256` is in
the index.

**What this gives:**
* every received frame is accounted for, as V1's stream accounting is;
* a frame is self-describing and can be recovered without the index;
* corruption is caught by the CRC (fast) or by `raw_sha256` (proof).

### 1.2 Codecs (lossless only)

| id | Encode | Measured (§4.1 of the design) |
|---|---|---|
| `raw` | none | 1.00 of raw |
| `zlib1` | zlib level 1, exactly as V1 | 1.00 of V1 |
| **`hds-zlib1`** (default for `depth_f32`) | float32 bit patterns as uint32 → row-wise difference mod 2³² → 4 byte planes → zlib level 1 | **0.24–0.29 of V1; 197–245 MB/s encode on one core** |

* **Decode:** inflate → unshuffle → cumulative sum mod 2³² → float32.
* **Bytes, not values:** NaN payloads, ±inf, −0.0 and denormals are preserved bit for bit.
* **New codecs:** zstd, brotli, or filters for RGB and LiDAR each get a new id and are measured before adoption. A
  lossy codec is never an evidence codec (it would break `raw_sha256`).

### 1.3 Asynchronous pipeline with explicit backpressure

`sensor callback → [bounded queue] → encoder workers → [bounded queue] → writer`

* **The callback** only stamps the frame, takes a reference to its bytes and enqueues it. It never blocks and never
  encodes.
* **The queue** is bounded by bytes and by frames. The default is 3 s at the stream rate, about 110 MB raw for
  640×480 float32 at 30 Hz.
* **When the queue is full,** the new frame is not stored: its index row gets `status: dropped` and
  `drop_reason: queue_full`, and its `raw_sha256` is still recorded. Dropped frames are counted, never silent.
* **Encoder workers** (1 by default) use numpy and zlib, which both release the GIL.
* **The writer** appends sequentially, fsyncs at each segment close and every 2 s, and writes `closed.json` last.
* **Health topic:** queue occupancy, drops, encode latency and writer lag, at 1 Hz.
* **OPERATIONAL_MONITORING** keeps an encoded pre-trigger ring of ≥ 3 s (about 30 MB). A trigger flushes the ring and
  records until the window ends. Outside windows it stores 1 Hz key frames and indexes every receipt
  (`not_stored_by_profile`), as in design §4.3.

### 1.4 Profiles (design §3.2) as recorder settings

| | FULL_VALIDATION | SELECTIVE_RETENTION | OPERATIONAL_MONITORING |
|---|---|---|---|
| Payload stored | every frame | every frame | event windows + 1 Hz key frames |
| Codec | `hds-zlib1` | `hds-zlib1` | `hds-zlib1` |
| Drops allowed | 0 (evaluator fails) | 0 (evaluator fails) | reported, budgeted by the phase contract |
| After evaluation | keep all | §3.4 triggers decide removal | nothing more to remove |

### 1.5 Independent evaluator `stream_eval_v2` (contract `gwm-stream-eval-v2`, own version)

**It verifies:**
* the header and the format version;
* every index row against its segment bytes;
* `enc_crc32`, and decode + `raw_sha256` for **every** stored frame;
* the accounting identity (received = stored + dropped + not stored);
* strictly increasing `seq`, and monotonic `sensor_stamp_ns`, with the maximum gap reported;
* the profile's drop budget;
* `closed.json` against the segments and the index.

**It writes** a verdict JSON (status, failures, metrics), written once. It never trusts the recorder's own counters.
A phase evaluator for P9+ consumes this verdict as it consumes V1's stream items today.

### 1.6 Compatibility with retained V1 evidence and the reversible archive

* **`v1_read`:** reads `sensors/depth.bin` + `depth-index.jsonl` and checks every V1 `stored_sha256`.
* **`v1_to_v2`:** writes a V2 `hds-zlib1` archive with the V1 index embedded. It verifies `raw_sha256` per frame.
* **`v2_to_v1`:** recompresses each frame with zlib level 1 and restores `depth.bin` **byte-identically**. It checks
  each frame's `stored_sha256` and the whole-file SHA-256.
* **Why the restore is exact:** recompression was measured byte-identical on 4,076 of 4,076 frames (design §4.4).
* **The pinned zlib version** is recorded in the archive. A different zlib refuses the restore instead of producing
  different bytes.
* **This enables R-4:** a reversible archive of protected V1 raw depth at about 25–30 % of its size. After a restore,
  the frozen evaluators run unchanged.

### 1.7 Benchmarks and acceptance thresholds (proposed; for approval before implementation)

**The bench:** `bench.py` replays real V1 recordings at 30 Hz real-time pacing through the full pipeline and records:
* CPU (process and per thread), peak RSS;
* encode latency p50/p99/max;
* queue high-water mark;
* writer MB/s, fsync latency, drops;
* stored size against V1.

**Thresholds** on this host, with 640×480 float32 depth at 30 Hz, FULL_VALIDATION, over 3 replayed flights (≥ 10,000
frames):

| Metric | Threshold |
|---|---|
| Drops | 0 |
| Round trip | 100 % byte-exact; every `raw_sha256` equal to V1's |
| Encode latency | p99 ≤ 15 ms, max ≤ 33 ms (one frame period) |
| Recorder CPU | mean ≤ 35 % of one core |
| Peak RSS | ≤ 300 MB |
| Stored size | ≤ 0.35 × the V1 `depth.bin` of the same flights |
| `v2_to_v1` | whole-file SHA-256 equal to the original `depth.bin` on all 3 |

**Jetson/ARM64:** the same bench runs unchanged. Its thresholds are set after the first measurement on that hardware,
before any embedded use.

### 1.8 Extensibility and embedded suitability

* **Streams:** a registry of stream types, each with its own codec ids and evaluator checks:
  * `depth_f32` now;
  * reserved: `rgb8` (a PNG-style sub filter + zlib, to be measured), `lidar_xyzi` (delta + shuffle + zlib),
    `telemetry` (JSONL segments + zlib).
* **One recorder, several streams:** a queue per stream and a shared writer pool, so one slow stream cannot stall
  another.
* **Dependencies:** Python 3 + numpy + zlib only; no CUDA and no ROS inside the core. A ROS adapter is a thin
  subscriber.
* **Embedded:** bounded memory, little-endian declared, and an optional C accelerator later with the same format.

### 1.9 Code and tests

**Location:** `tools/evidence_recorder/`, a new directory outside every frozen manifest.

| File | Role |
|---|---|
| `gws_format.py` | header, frame header, segment I/O |
| `gws_codecs.py` | `raw`, `zlib1`, `hds-zlib1`. It is not named `codecs.py`, which would shadow Python's standard `codecs` module. |
| `recorder.py` | the bounded asynchronous pipeline and the profiles |
| `stream_eval_v2.py` | the independent evaluator |
| `v1_compat.py` | `v1_read`, `v1_to_v2`, `v2_to_v1` |
| `bench.py` | the benchmarks of §1.7 |
| `test_*.py` | offline tests |

**The offline tests:**
* round trip on synthetic edge cases (NaN payloads, ±inf, −0.0, denormals, constant and noise frames, odd widths,
  one row);
* round trip on every frame of 3 retained V1 recordings;
* the evaluator rejects a truncated segment, a flipped byte, a missing index row, a duplicate `seq`, a hidden drop
  and a bad `closed.json`;
* queue-full drops are recorded, not silent;
* `v2_to_v1` restores byte-identically.

**P9 integration:** P9's own runner and adapter. P3–P8 adapters are not changed.

**Steps, one authorization and one commit each:**

| Step | Content |
|---|---|
| R2-1 | format, codecs, `v1_compat`, round-trip tests |
| R2-2 | recorder pipeline, profiles, bench, and the §1.7 thresholds measured |
| R2-3 | `stream_eval_v2` and its tests |
| R2-4 | optional (R-4): the archive action in the executor |

### 1.10 R2-1 result (2026-11-29, operator "Start R2-1")

**Code:** `tools/evidence_recorder/` holds `gws_codecs.py`, `gws_format.py` and `v1_compat.py`. The format, the
codecs, the verifying reader, `v1_read`, `v1_to_v2` and `v2_to_v1` are as specified. The writer is synchronous; the
asynchronous pipeline is R2-2.

**Offline tests:** 31 pass (`test_recorder_v2.py`).
* Every codec round-trips byte-exactly on the edge cases: random bits, NaN payloads, ±inf, −0.0, denormals, constant
  frames, a rendered-depth pattern, and shapes 1×1, 1×641, 3×641 and 480×640.
* The reader rejects:
  * a flipped payload byte (by the segment hash, and by the CRC with the hash forged);
  * a truncated segment, a missing index row and a duplicate `seq`;
  * a hidden drop, trailing bytes, an incomplete close marker and another format version.
* V1 compatibility:
  * the V1 reader applies the frozen reader's five checks;
  * `zlib-1` and `none` recordings restore byte-identically, and the V1 rows are kept;
  * the restore refuses another zlib or an existing output, and leaves nothing behind when the archive is damaged.
* 300 frames of a real recording round-trip, each `raw_sha256` equal to V1's.

**The full round trip on real recordings**
([`v3_sim_recorder_v2_r21_roundtrip.json`](evidence/v3_sim_recorder_v2_r21_roundtrip.json), `d0038112…`; read-only
on the runs, in temporary directories):

| Recording | Frames | V2 / V1 | Encode (one core) | Restored `depth.bin` |
|---|---:|---:|---:|---|
| P8 V5 slot 21 P8-P4R (regression reference) | 4,023 | 0.246 | 375 MB/s | SHA-256 identical |
| P8 V3 slot 3 P8-P4R (hover-timeout failure) | 3,570 | 0.270 | 365 MB/s | SHA-256 identical |
| P7-E `e9561f05` slot 3 P4 (same layout) | 3,558 | 0.269 | 358 MB/s | SHA-256 identical |
| **All** | **11,151** | **0.261** | | **3 of 3** |

* All 11,151 frames decode byte-exactly; the reader verified each `raw_sha256` and CRC.
* The source recordings are unchanged.
* At 30 Hz, the raw stream is 36.9 MB/s, so encoding takes about 10 % of one core (environment: Python 3.12,
  numpy 1.26.4, zlib 1.3, x86-64).
* **C3 so far:** the round-trip parts (≥ 10,000 real frames; `v2_to_v1` exact on 3 recordings) are met. The
  pipeline thresholds (R2-2) and the evaluator negative tests (R2-3) are still open.

### 1.11 R2-2 result (2026-11-29, operator "Approve, start R2-2")

**Code:**
* `recorder.py`: the pipeline of §1.3.
  * `submit()` never blocks.
  * The raw queue is bounded by frames and by bytes (default 3 s).
  * Each drop is indexed in place (`dropped`, `queue_full`) with its `raw_sha256`.
  * Encoder workers run in parallel, and the writer restores the submission order.
  * The writer fsyncs every 2 s, and an error makes the close marker `complete: false`.
  * OPERATIONAL_MONITORING uses a delay line of `pre_s`: it keeps key frames and trigger windows, and indexes
    everything else as `not_stored_by_profile`.
  * `health()` reports the metrics.
* `bench.py`: the §1.7 benchmark.
* `gws_format.py` gained `write_encoded()`, `sync()`, an error-aware close marker, and `NO_SIM` (−1) for a frame
  without a simulation stamp.

**Tests:** 9 pipeline tests (`test_recorder_pipeline.py`), 40 recorder tests in all.
* Every frame is stored in order, with 1 or 3 encoder workers.
* A full queue drops without blocking: 40 submits against a 20 ms encoder take under 0.5 s, and every drop is
  indexed with its hash.
* The byte bound drops too.
* OPERATIONAL_MONITORING keeps exactly the key frames and the window [t − pre, t + post].
* A writer error makes the recording incomplete and unreadable.
* A submit after close is refused, `health()` reports, and submits from another thread work.

**The benchmark** ([`v3_sim_recorder_v2_r22_bench.json`](evidence/v3_sim_recorder_v2_r22_bench.json),
`175b23e0…`): 3 retained recordings replayed through the full pipeline at their recorded 30 Hz cadence, each in a
fresh process. The runs were only read, and their `depth.bin` is unchanged.

| Threshold (approved) | P8 V5 slot 21 | P8 V3 slot 3 | P7-E slot 3 | Limit |
|---|---:|---:|---:|---|
| Drops | 0 | 0 | 0 | 0 |
| Round trip (every frame, `raw_sha256` = V1) | 4,023 | 3,570 | 3,558 | 100 % |
| Encode p99 / max | 5.8 / 10.4 ms | 6.5 / 13.2 ms | 5.4 / 6.5 ms | ≤ 15 / ≤ 33 ms |
| Recorder CPU (one core) | 13.2 % | 14.0 % | 13.4 % | ≤ 35 % |
| Peak RSS (process, source included) | 60.7 MB | 58.2 MB | 58.8 MB | ≤ 300 MB |
| Stored / V1 | 0.246 | 0.270 | 0.269 | ≤ 0.35 |
| `v2_to_v1` | identical | identical | identical | identical |

**Other measurements:**
* pacing within 2.9 ms of the recorded cadence;
* `submit()` at most 1.1 ms;
* end-to-end p99 5.9–7.2 ms;
* process CPU 0.23–0.24 of one core (V1 decompression of the source included).

**A host I/O stall, absorbed:**
* In the P7-E replay one `fsync` took **481 ms**, so the end-to-end maximum was 454 ms.
* The writer thread absorbed it: the encoded queue reached 14 of 90, nothing was dropped, and `submit()` stayed under
  0.5 ms.
* This is the class of stall that caused P8's F-B2-1, where a 0.785 s write inside the control callback forced a
  fail-closed landing. V2 keeps disk stalls out of the sensor callback.
* Up to the queue's 3 s, a stall costs no frame. Beyond that, frames are dropped and recorded.

**C3:** the thresholds and the round trip are met. Only `stream_eval_v2` (R2-3) is open.

### 1.12 R2-3 result (2026-11-29, operator "Start R2-3")

**Code:** `stream_eval_v2.py`, contract `gwm-stream-eval-v2`, evaluator version 2.0.0.
* It implements §1.5.
* It parses the format from the specification and decodes with its own decoder. It imports neither the writer and
  reader (`gws_format`) nor the codecs module; a test checks this.
* It recomputes every count from the bytes and streams the segments (one frame in memory).
* Its verdict lists failures by code (`stream:`, `closed:`, `index:`, `segment:`, `frame:`, `order:`, `accounting:`,
  `profile:`) and is written once.
* FULL_VALIDATION, SELECTIVE_RETENTION and ARCHIVE_OF_V1 allow no drop and no unstored frame. OPERATIONAL_MONITORING
  applies the phase's drop budget.

**Tests:** 21 (`test_stream_eval_v2.py`), so 61 recorder tests in all.
* **Valid streams pass:** a recorder stream, a V1 archive, and OPERATIONAL_MONITORING within its budget.
* **Each defect fails with its code:**
  * a payload byte flipped under a forged segment hash, a truncated segment, a missing index row, a duplicate
    `seq`;
  * a hidden drop, an incomplete close marker, trailing bytes, another format version, a changed index, an extra
    segment;
  * a drop or an unstored frame under FULL_VALIDATION.
* **The R2-1 reader agrees** on every defect it also checks.
* **Stricter than the reader:** it also catches a sensor clock going backwards and a drop row without its hash.
* **Decoder:** the evaluator's own decoder equals the codecs module on every edge case.

**Real data** ([`v3_sim_recorder_v2_r23_eval.json`](evidence/v3_sim_recorder_v2_r23_eval.json), `d4772e6c…`):
* For each of the 3 retained recordings, two streams were evaluated: a pipeline stream (FULL_VALIDATION) and a V1
  archive.
* **6 of 6 passed**, and the reader agrees on all 6. Each stream's `raw_sha256` sequence equals V1's.
* 22,302 frames were evaluated, about 12–13 s per stream of 3,600–4,000 frames.
* The source recordings are unchanged.

**C3 is met:** the round trip (R2-1), every §1.7 threshold (R2-2) and the evaluator's negative tests (R2-3).

## 2. Retention lifecycle integration (M4)

`Record → Evaluate → Verify → Classify → Retain or Approved Cleanup → Permanent Receipt`

| Stage | Component (existing unless marked new) |
|---|---|
| Record | frozen V1 recorders (P3–P8); **new** recorder V2 for P9+, the profile named in the phase contract |
| Evaluate | the phase's frozen evaluators; **new** `stream_eval_v2` for V2 streams |
| Verify | the phase manifest's `verify_current` and the report's hard criteria |
| Classify | the §3.4 triggers, implemented once in **new** `tools/evidence_retention/triggers.py` and used by every lineage |
| Retain / cleanup | `retention.py prepare / rehearse / execute`, unchanged. A lineage module per phase supplies runs, protections, the manifests to verify and the after-check. |
| Permanent receipt | the existing receipt, write-ahead ledger and `docs/evidence` copy |

**What is new, and nothing else:**
* `triggers.py`: the generic triggers;
* `p8_lineage.py`: the P8 lineage (§3);
* an optional record-name prefix per lineage, so that P8 receipts are not called `p7e-cleanup-*`. This is a small,
  tested executor change.
* If R-4 is adopted, an `archive` action that calls `v1_to_v2` and keeps the receipt chain.
* There is no new contract for cleanup: the authorization, receipt and ledger contracts stay `-v1`.

## 3. The P8 cleanup set (M2) and its implementation

**The proposed set:** `docs/evidence/v3_sim_retention_p8_cleanup_set.json`, read-only, 2026-11-28.
* **Eligible:** 25 flights (V3 1, V4 6, V5 18) and 200 files.
  * 25 `depth.bin`, every frame verified against its index, 29,582,475,622 bytes;
  * 175 `tmp/` files, 2,248,100 bytes;
  * **29,584,723,722 bytes in all.**
* **Protected:** 37 flights, 56.64 GB, by the triggers:
  * every failure (25, the dry-run failure included);
  * integrity events of the §3.4 kinds (3);
  * FC-4 refusals (4);
  * the slot 14 P8-P5R mission failure (F-B2-1);
  * the two dry-run flights;
  * the 2 runs named by docs and tests.
* **Protected as reference, by proposal** (decision D1):
  * every recovery-assisted success (9), the evidence that recovery works;
  * the V5 slot 21 pair (2), the regression reference.
* **Not protecting:** `policy:ledger:decision_mismatch`, which D-M3-1 reconciles exactly on every flight where it
  appears. No safety event, R4 firing or FC stop occurred.

**Dependency proof (read-only, 3 sampled eligible flights):** on views without `depth.bin` and `tmp/`, these
reproduce exactly, and no run file changed:
* the frozen classifier (through its own wrapper);
* FC-3 under the addendum's rule C;
* H10.

**What removal ends:** the raw re-evaluation of those 25 flights by the P4/P5 evaluators, by design (D4-B).

**Implementation: DONE** (2026-11-28, operator "Implement P8 lineage"; D1 kept as proposed).

**New and changed code:**
* `tools/evidence_retention/triggers.py`: the shared §3.4 triggers. Run names are matched by containment, so
  punctuation cannot hide a reference; an unreadable source protects every run.
* `tools/evidence_retention/p8_lineage.py`: the lineage. It provides:
  * the classification, re-derived from the records, with the record hashes checked against the block results;
  * the inventory reconciliation, and the `build-set` command that wrote the set file;
  * the preconditions reused from the v3 lineage: live locks, FC-2, P8 `fe2a0c6e` and P7-E `38e23bad` verifying;
  * the after-check: on a sample of removed flights, the classifier, FC-3 rule C and H10 must reproduce.
* `retention.py`: a lineage may name its records (`RECORD_PREFIX = "p8-cleanup"`). The one cleanup lock stays shared.
* `test_p8_lineage.py`: 17 tests. They cover each trigger, determinism, an unreconciled inventory, changed records,
  the end-to-end prepare and execute, refusals when a protection appears, the after-check failure and the default
  prefix. A read-only test checks the set file against the real records. **46 retention tests pass** (17 new + 29
  existing).

**The set file:** rebuilt by `p8_lineage.py build-set` (`c2b7f21a…`). It equals the read-only proposal: the same 200
files and bytes, and the same 25/37 split. The two reference runs also show "named by `p8_lineage.py`".

**The rehearsal** ([`v3_sim_retention_p8_rehearsal.json`](evidence/v3_sim_retention_p8_rehearsal.json), receipt
`765f6160…`):
* it ran on copies of 2 eligible runs (V4 slot 14 P8-P4R, V5 slot 26 P8-P4R), in `~/retention-rehearsal/p8`;
* status `completed`: 16 files (2.03 GB) removed in the copies, each frame verified;
* the manifests verify before and after, the retained records are unchanged, and the classifier, FC-3 rule C and H10
  reproduce on both copies.
* The originals are untouched.

**The real set: EXECUTED** (2026-11-29, operator "Execute P8 set", with the exact phrase).
* The authorization `state/p8-cleanup-authorization-p8-depth-c2b7f21a7aef.json`
  (`649692e0e2664dc4d80aaef6cdae9a5b6de3b3628daae06884da80c0434341c7`) covered 25 runs, 200 files and
  29,584,723,722 bytes.
* The receipt `state/p8-cleanup-receipt-p8-depth-649692e0e266.json` (`28fb8333…`; copy
  [`v3_sim_retention_p8_receipt.json`](evidence/v3_sim_retention_p8_receipt.json)) reads `completed`:
  * 200 of 200 removed, equal to the authorized set, each frame verified; the ledger has 200 intents and 200 dones;
  * the classification re-derived unchanged; manifests P8 `fe2a0c6e` and P7-E `38e23bad` verify before and after;
  * the retained records of the 25 runs are unchanged; the classifier, FC-3 rule C and H10 reproduced 3 of 3 sampled
    flights;
  * the run took 2 min 22 s.
* **Checked afterwards:**
  * none of the 200 files is left;
  * all 37 protected flights keep their `depth.bin`;
  * all 25 cleaned flights keep every key record;
  * the report and the addendum are unchanged, and the addendum re-derives "explained" on all 60 flights;
  * the 210 acceptance records are unchanged, and 148 tests pass (P8 74, addendum 28, retention 46).
* **Storage:** WSL free space went from 649.59 to 679.17 GB; `runs/` from 291.17 to 261.58 GB. The WSL disk file
  keeps its size until compaction (C-9).

## 4. Closure criteria (M5)

The maintenance milestone closes when all of these hold. P9 then starts.

| # | Criterion | Measure | Status |
|---|---|---|---|
| C1 | P8 cleanup executed | receipt `completed`; removed = authorized; 0 not removed; after-checks passed; manifests verify; P8, addendum and retention tests pass | **met** (receipt `28fb8333…`) |
| C2 | Storage reclaimed | WSL free space grows by the receipt's bytes (± 1 %); runs/ re-measured | **met**: +29.585 GB for 29.585 GB removed |
| C3 | Recorder V2 R2-1 to R2-3 | §1.7 thresholds met on this host; ≥ 10,000 real frames round-trip byte-exact; `v2_to_v1` exact on 3 recordings; evaluator negative tests pass | **met**: the round trip (R2-1: 11,151 frames, 3 of 3 restores), every §1.7 threshold (R2-2, on 3 recordings), and `stream_eval_v2`'s negative tests with 6 of 6 real streams passing (R2-3) |
| C4 | Lifecycle | `triggers.py` + `p8_lineage.py` tested; retention tests pass | **met** (46 tests) |
| C5 | Records | this spec and the retention design updated in the same commits as the code | **met** |

**The maintenance milestone is CLOSED (2026-11-29).** C1–C5 are met.
* **Storage:** 29.58 GB of P8 raw depth was reclaimed under a permanent receipt, and the original report and the H9
  addendum still re-derive.
* **Recorder V2:** the recorder, the benchmark and the independent evaluator are ready for P9–P12. They store 26 % of
  V1's bytes, with no drop at 30 Hz.
* **Tests:** 209 pass (recorder 61, retention 46, addendum 28, P8 74). No frozen P2–P8 file changed.

**Not blocking P9:**
* R-4/C-8, the archive of protected evidence;
* C-9, vhdx compaction;
* C-10, caches;
* the C-3 lift;
* the REVIEW resolution;
* the Jetson bench.
