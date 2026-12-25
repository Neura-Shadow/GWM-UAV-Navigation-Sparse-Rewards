# v3-SIM: AI navigation and the P9 runtime (assessment)

**Status: read-only assessment, accepted 2026-12-19 (P10-D13).** No model was integrated, trained or changed. The accepted P9
deterministic navigation stays the baseline. It belongs to the [P10 scope amendment](v3_sim_p10_scope_amendment.md). Any AI
work is a separate later milestone and needs its own authorization.

**Answers:**

| Question | Answer |
|---|---|
| What does AI do in the runtime today? | **Nothing.** P9 and the onboard package contain no learned model. |
| Do P5's inputs fit P9? | **The shape fits, the content does not.** P5 sees the map, but not that anything moves. |
| Can the P5 model be reused? | **Only to choose among movements that P9 has already found safe.** There is no evidence that it would help. |
| Is a new model needed for moving obstacles? | **Not for what P9 has to do today.** P9 leaves little room for improvement within its permitted scenarios. |
| Does P8's recovery fit? | **Not as it is.** Its path search is reusable; its control logic is not. |
| A separate milestone? | **Yes, after P10-A,** starting with recovery from dead ends, without AI. |

## 1. AI in the current runtime

* P9's navigation is fixed rules: a tracking filter, a list of 26 possible movements, two safety checks and a supervisor.
* P5's model appears only in `onboard/tools/p5_onnx.py`, an offline conversion test that no process uses.
* P5's model scores the 26 movements of P4. P9 uses the same 26 from the same frozen code, so the two can be compared
  directly.

## 2. P5's inputs against P9

P5 reads 46 numbers per movement: the movement itself, the distance to the goal, the state, and the map around the vehicle.

| P9 uses | P5 sees |
|---|---|
| position, speed and direction of each moving obstacle | nothing |
| where an obstacle will be in the next seconds | nothing |
| the remaining safety margin of each movement | only the distance to occupied cells now |
| the options to wait, to sidestep | neither; it only picks a direction to move |
| a map from lidar (270°) and camera, in which old cells fade | it was trained on a camera-only map, in which obstacles never move |
| the states NORMAL, YIELD, SIDESTEP, HOLD, ABORT | five other states (P4's); only NORMAL has a counterpart of the same name |

## 3. Can the existing model be reused?

**Test for this assessment:** in all 11 V4 reference flights, P5 was asked at every decision what it would have done. Its
answer changed nothing. The state was always given as NORMAL.

| | Decisions | Share |
|---|---|---|
| Decisions with at least one possible movement | 11,169 | |
| **P5 alone would choose a movement that P9 blocks** because of a moving obstacle or its prediction | 3,057 | **27 %** |
| Inputs outside the range seen in training | 39 | 0.3 % |
| Decisions in which P9 moved | 9,237 | |
| P5, limited to P9's safe movements, chooses the same one | 4,897 | 53 % |
| … the same direction | 7,942 | 86 % |
| … a direction more than 15° away | 495 | 5 % |
| … more than 45° away | 118 | 1 % |

* **P5 alone is not usable among moving obstacles.** In the static flight S-2 the 27 % is 0 %, so the cause is motion.
* **Behind P9's safety checks it would be safe,** because the checks decide last. It would mostly do what P9 already does.
* **The test has a limit.** The recorded flight followed P9. If P5 had steered, the later situations would have differed.

**Would it help?** The flights so far show no advantage, and they were not designed to prove one:

| Static flights | P4's rule | P5's model |
|---|---|---|
| P7-E, goals reached | 20 of 30 | 22 of 30 |
| P8, goals reached (three groups of 10) | 4, 4, 10 | 4, 4, 10 |

Most failures in those flights were dead ends, which neither choice rule can leave.

## 4. Would a new model be necessary?

P9's accepted result shows how much is left to gain in permitted scenarios:

| | P9 result | Best possible |
|---|---|---|
| Goals reached, moving obstacles | 26 of 26 | 26 of 26 |
| Time efficiency, median | 0.900 | 1.0 |
| Path efficiency, median | 0.992 | 1.0 |
| Unnecessary waiting, median | 0 s | 0 s |

* **A model could save at most about 10 % of the time in the median flight.** That does not justify one now.
* **The known weaknesses have other causes:** dead ends (6 of 24 static trap layouts end without reaching the goal in P9's
  offline study), slow obstacles read as standing still, and phantom cells. These are questions of search and perception.
* **A model becomes interesting** for denser traffic, higher speed or poor sensors. All three lie outside P9's permitted
  range, and would need a new contract first.

**What a new model would need:** for each movement the motion of the obstacles and the safety margin over time, waiting as a
choice, new training data, a teacher that knows time, a new contract and new flights. Useful parts exist: P9's offline closed
loop, its scenario generator and its calculation of the best possible flight. P5's training took about two hours of
computing for static worlds; moving obstacles would take more.

## 5. P8's recovery

| P8 | In P9 | Fits? |
|---|---|---|
| wraps the P4 supervisor and reads its HOVER state and timer | P9 has its own supervisor, with HOLD and YIELD and other fields | no |
| starts when no movement leads forward | P9 has the same reason, `no_progress_candidate` | yes |
| one attempt within a 20 s hover | in P9 a passing obstacle interrupts the hover and restarts its timer | needs new rules |
| turns toward unseen areas | the lidar already sees 270°; turning also turns its blind rear sector | partly unnecessary |
| searches a path out of the dead end over free cells | the grid format is the same | **reusable** |
| checks each movement only against static obstacles | P9 requires the prediction check for every movement | must be added |
| assumes that the map only gains obstacles | in P9 cells fade, and phantom cells can look like a dead end | needs new rules |

So the search in P8's `search.py` can be imported unchanged. The logic around it has to be written for P9, with P9's two
safety checks on every step.

## 6. Recommendation: a separate milestone after P10-A

Changing how P9 decides needs its own contract, tests and flights. Mixed into P10 it would make a failed test ambiguous: is
it the new runtime or the new behaviour?

| Step | Content | Flights |
|---|---|---|
| 1 | Offline study: how often and why P9 fails or waits, in permitted scenarios and in trap layouts | 0 |
| 2 | Recovery from dead ends for P9, without AI, reusing P8's search | a few, after its own contract |
| 3 | Only if steps 1 and 2 leave a measured gap: a new model, used behind P9's safety checks | after its own contract |

Each step needs its own authorization. Nothing here is scheduled.
