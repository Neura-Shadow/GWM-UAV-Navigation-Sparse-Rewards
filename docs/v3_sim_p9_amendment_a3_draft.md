# v3-SIM P9 contract amendment A3

**Status: ADOPTED by the operator (2026-12-05, "Adopt both items"), as drafted.** The contract carries the text. The
regenerated specs are approved by hash (`83037c29…`). Sections 1 to 5 are the draft as decided.

## 1. The problem

A2-6 moved the second obstacle of D5-3 and D5-4 to x = 1.6 m. That was enough only with exact vehicle positions. With the
localisation error measured on the accepted P8 flights (median 0.03 m, maximum 0.10 m), a vehicle held at the start keeps
0.14–0.20 m beyond `r_o` + `r_infl`, and S2 needs 0.15 m. Both scenarios then raise `no_safe_action`, which stops their
block.

## 2. Proposal

| Item | Change |
|---|---|
| **A3-1** (E-9) | A scenario is admissible only if the oracle also reaches the goal with **every obstacle radius 0.30 m larger**. This is the smallest S2 term of a settled hold (0.15 m) plus the allowed hold error (0.15 m, A2-2). |
| **A3-2** (specs) | In D5-3 and D5-4, the second obstacle has a radius of **0.2 m instead of 0.4 m**. It still crosses at x = 1.6 m. |

* 24 of the 26 dynamic V4 scenarios already meet A3-1, and so does V3-1. Only D5-3 and D5-4 do not.
* The specs must be regenerated and approved by hash again.

## 3. Evidence

Kinematic closed loop with the measured localisation error; nothing ran in a simulator
(`docs/evidence/v3_sim_p9_m2_drift_study.json`).

| | Approved D5-3/4 | With A3-2 |
|---|---:|---:|
| decisions without a safe action, per flight, in 3 drift runs | 34–56 | **0** |
| all 32 V4 scenarios, 3 drift runs | — | 96 of 96 goals, 0 events |
| minimum clearance, moving / static | 0.76 m / — | 0.93 / 0.58 m |

In the sampled development and held-out sets, all 4 scenarios that fail A3-1 raised events.

## 4. Cost and limits

* **D5-3 and D5-4 become easier:** the oracle's time falls from 47.1 s to 41.5 s. D5-1 keeps a 0.4 m obstacle.
* **A3-1 does not remove every event.** In the last held-out set, 1 of the 25 dynamic scenarios that meet it still
  raised one, for 2 decisions. A V4 flight can still stop its block.

## 5. Decision

| Choice | Consequence |
|---|---|
| **Adopt both (recommended)** | I regenerate the specs for approval by hash. |
| Adopt A3-2 only | The scenarios change, but the reason is not written into the envelope. |
| Reject | Both V4 blocks are expected to stop, at D5-3 and at D5-4. |
