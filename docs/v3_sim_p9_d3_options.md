# v3-SIM P9: D3 lidar configuration options after V0

**Status: OPTIONS FOR THE OPERATOR (2026-11-29).**
* The operator chose V0b with C3, C4 and C5 and the order C3 > C4 > C5.
* **V0b ran 12 of 12 valid. By its pre-registered rule, D3 is C3 (O3): lidar 30 Hz, 1,080 beams, ±134.5°.** Results:
  `docs/v3_sim_p9_v0b_plan.md` §9.
* V0 (`docs/v3_sim_p9_v0_plan.md` §12, report `1f5355d9…`, commit 7a0f30d) adopted neither lidar rate, so D3 returns
  to the operator.
* This note sets out the evidence, the options and one bounded follow-up measurement (V0b).
* Any measurement needs its own plan, harness and authorization. The V0 limits are not changed here.

## 1. What V0 established

| | C0 depth only | C1 lidar 30 Hz | C2 lidar 10 Hz |
|---|---|---|---|
| RTF mean (3 runs each) | 0.99992 | 0.97384 | 0.91164 |
| configuration L-1 (≥ C0 − 0.02 = 0.97992) | — | missed by 0.0061 | missed (and per-run L-1 missed in 3 of 3) |
| every other limit (L-2..L-7, per run and configuration) | met | met | met |
| distinct render instants per sim second | 30.3 | 30.3 | 38.8 |
| Gazebo CPU (cores, median) | 0.61 | 1.04 | 0.75 |
| GPU utilization (mean) | ≈ 19.5 % | ≈ 33 % | ≈ 28 % |
| Gazebo RSS (median of maxima) | 523 MiB | 747 MiB | 599 MiB |

The lidar data itself was correct in every run: 0 self-hit beams, every box seen within 0.0088 m, 0 recorder drops.
The problem is only the cost to the simulation step.

## 2. Why each rate cost what it did

**Render scheduling** (measured from the V0 ledgers):
* The physics step is 4 ms. A 30 Hz sensor is due every 33 ms, and it renders at the next step: every 32 or 36 ms,
  30.3 Hz.
* In C0 and C1, every depth stamp is the first step after a multiple of 33 ms, and the 30 Hz lidar shared all 5,455
  of its instants with the depth camera.
* The 10 Hz lidar rendered at exact multiples of 100 ms, and only 273 of its 1,800 instants coincided with a depth
  instant. That is 38.8 render cycles per second instead of 30.3.
* Every render cycle holds the step. So C2 lost RTF while Gazebo used less CPU than in C1: it was waiting for
  rendering, not computing.
* **Lower rates are not automatically cheaper. Only a rate whose instants fall on the depth camera's avoids extra
  cycles.**

**Render work per lidar update** (gz-rendering8 `Ogre2GpuRays.cc`, read from source; the conclusions are inferred):
* **Faces:** the first pass renders only the cube-map faces its beam directions land on. A horizontal scan never
  touches the top or bottom face, so at most 4 horizontal faces are drawn.
  * ±135° reaches exactly the boundary of the rear face; the plan's 2.356195 rad is 5 × 10⁻⁷ rad past 3π/4. Whether
    the edge beams make the rear face a 4th face is a numerical tie that only a run can settle.
  * A field just inside ±135° (for example ±134.5°) touches only 3 faces: front and both sides.
* **Texture size:** square, from the horizontal range count and the field, rounded up to a power of 2 and clamped to
  128–1024.
  * 270° with 1,080 beams gives 512² per face.
  * 540 beams gives 256², a quarter of the pixels with the same faces and draw calls.
* **Second pass:** it scales with the beam count (the summary part of the source reading; not verified verbatim).
* **Implication:** in C1 the GPU averaged only 33 %, so the 30 Hz cost may be dominated by the scene draws per face
  rather than by pixel fill.
  * If so, fewer faces would help more than fewer beams.
  * This is a hypothesis; V0 cannot separate the two.

## 3. Options

| # | Option | What changes | Expected effect | Risks and D5 implications |
|---|---|---|---|---|
| O1 | **15 Hz lidar**, 1,080 beams, ±135° | rate only | Half the lidar renders. Aligned with every second depth instant only if the lidar's schedule phase matches the depth camera's. The V0 stamps fit both 100 % and 50 % alignment, so only a run can tell. | 66 ms between scans: an obstacle at 1 m/s moves 6.6 cm per scan. L-4 scaled to 15 Hz: ≥ 12.5 Hz delivered, source gap ≤ 0.24 s. |
| O2 | **30 Hz, 540 beams** (0.5°), ±135° | beam count | First-pass pixels down 4×, second pass about 2×; faces unchanged. Saves fill, not draws. | Beam spacing 4.4 cm at 5 m and 8.7 cm at 10 m. A 0.4 m obstacle at 10 m still spans about 4–5 beams. |
| O3 | **30 Hz, 1,080 beams, ±134.5°** (269°) | field, by 0.5° each side | If the rear face is drawn today, it drops from 4 faces to 3: about 25 % less first-pass scene work. If it is not drawn today, no gain. | The rear blind sector grows from 90° to 91°. M1 defines blind zones anyway (D5), and the rear is outside the depth camera's view in every option. |
| O4 | **Start M1 depth-only**, lidar deferred | no lidar | The accepted C0 cost: RTF 0.9999. | Contradicts D2 (depth + lidar). Leaves the rear and sides blind, and D5 says HOLD is not automatically safe. The D7 comparison would need the lidar later. |
| O5 | **Accept the measured 30 Hz cost** | relax L-1's 0.02 configuration margin | RTF about 0.974 Gazebo-only; the full stack adds PX4 and the P9 nodes on top. | It relaxes an accepted limit, which only the operator can do. **Not proposed here.** |

O1–O3 can be combined later (for example 540 beams at ±134.5°), but measuring them separately first shows which
mechanism matters.

## 4. Proposed bounded follow-up: V0b (outline only)

The V0 harness, with per-configuration lidar parameters. Gazebo only, on the ground, the same world and the same
isolation as V0.

| Item | Proposal |
|---|---|
| Configurations | C0 depth only (the baseline the rule needs); **C3** = O3; **C4** = O2; **C5** = O1 |
| Runs | 12: 3 per configuration, in a balanced order (each configuration once in each block of four): C0 C3 C4 C5 · C3 C5 C0 C4 · C5 C4 C3 C0 |
| Duration | the V0 timing: 180 s sim window, 360 s deadline; about 45 min, at most 12 × 480 s = 96 min |
| Minimal alternative | 9 runs (C0, C4, C5) if O3 is not wanted |
| Limits | L-1..L-7 with **the V0 numbers unchanged**. L-4 is scaled to each configuration's nominal rate, as in V0. L-5 is unchanged; all seven boxes stay inside ±134.5° (the rear boxes reach ±128.2°). |
| Decision rule | 1. The C0 baseline, as in V0. 2. Among the configurations that meet L-1..L-7 in every run and at configuration level, adopt the first in a pre-registered preference order. 3. If none meets them, D3 returns to the operator again. |
| Proposed preference order | **C3 > C4 > C5**: 30 Hz before 15 Hz (freshness for dynamic obstacles), then full resolution before half. The operator sets the final order before authorization. |
| Descriptive | render instants per second; GPU utilization; Gazebo CPU; whether the ±135° scan draws the rear face (C4 against C3 at the same rate) |
| Stops | S-1..S-7 as in V0; nothing retried |

**Harness changes it needs** (not made):
* lidar samples and angles per configuration in the plan;
* the asset generator, V-7 and the geometry check reading them per configuration;
* L-4 nominal rates per configuration;
* new tests.

The probe, the ROS counter, the runner, the sequence and the evaluator otherwise stay as accepted in V0.

**What V0b does not do:** no PX4, no candidate, no navigation claim. Like V0, it measures only sensor rendering,
transport and recording overhead (V0 clarification 5).

## 5. Decisions requested

1. **Direction:** pursue O1–O3 through V0b; or choose O4; or decide O5 yourself.
2. **If V0b:** the candidate set (C3, C4 and C5, or the minimal C4 and C5) and the preference order.
3. Authorization to prepare the V0b plan and harness. It runs only after its own approval, as V0 did.
