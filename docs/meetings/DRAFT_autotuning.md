# Meeting Document — DRAFT (automatic gain tuning)

Deadline: 26 Feb 2027, 12 weeks left

## Overview
- **Why automatic:** one gain set per controller that holds over 5 scenarios, found the same way for every controller. 10 gains, tuned with real flights and a simulator in a loop (DiffCoTune).
- **Geometric, version 1:** S0 10.53 → **4.20 cm** (−60 %), S2 9.92 → **3.20 cm** (−68 %) in 4 rounds. Round 5 failed on the drone for both.
- **INDI:** no measurable gain in any version. Version 2.1: S1 −3 %, S3 −7 %, both inside the repeat scatter. S1 oscillated in round 2 of versions 1 and 2.1 (version 2: no complete uSD round).
- **Repeat scatter:** the same gains flown twice differ by 10 % and 21 % (n = 2 pairs). A change smaller than 21 % is reported as "no measurable change".
- **Old preview was blind:** all 5 gain sets that oscillated or flipped had passed it.
- **Frozen simulator (2 Dec):** position error within 0.89–1.20× of the real one (median per controller, 105 cells). It finds 5 of 8 oscillating cells and the ladder edge on the right rung. It misses the version 2.1 oscillation in 3 of 4 moving scenarios.
- **Prediction written down before the next flights:** S0 8.83, S1 2.79, S2 7.05, S3 3.62 cm for the four new gain sets (section 7).
- **Checks:** cost recomputed for 191 flight entries, equal to the stored value. All plots and numbers come from one script, two runs give identical files.

**Notation**
- **Cost:** real 3-D RMS position error of the bottom drone in cm, RMS over the 5 tuning flights A1 hold, A8 swap, A4 offset line, CIRCLE, FIG8. Versions 2 and 2.1 add the attitude error, shown in degrees.
- **Round 0:** default gains, the same flights for all versions. **Keep-best:** the best flown set, not the last.
- **Versions:** 1 = position cost, ±25 % step. 2 = position + attitude cost, ±25 %. 2.1 = same cost, ±10 %.
- **Brackets:** 95 % bootstrap interval over the 5 scenarios (one flight per scenario, so this is scenario spread). n = flights. uSD logs only.

---

## 1. The loop
| step | where | what | settings |
|---|---|---|---|
| 1 flights | real | 5 scenarios with the current gain set, uSD log at 500 Hz | 1 flight per scenario |
| 2 simulator fit | simulated | fit simulator parameters to these flights | Adam, 50 epochs; now only downwash and plume |
| 3 gain tuning | simulated | tune the 10 gains in the fitted simulator | Adam, 50 epochs; cost = position + attitude |
| 4 step limit + preview | simulated | each gain within ±10 %; new set flown in the precise simulator | crash, tilt > 25° for 0.5 s, floor |
| 5 flash + readback | real | gains written to the drone and read back | |
| keep-best | real | the real cost decides which set is kept | |

*One round = steps 1 to 5. Steps 2 to 4 take 23–82 min on the PC (median 34, 37 desk steps).*

![the tuning loop](assets/DRAFT_autotuning/loop.png)

## 2. Paper against ours
| # | difference | paper (page of the PDF) | ours | reason | evidence |
|---|---|---|---|---|---|
| 1 | restricted fit | all simulator parameters refitted every iteration (Alg. 3, p. 4) | only downwash and plume | full fit sets the thrust gain to 0.71 (S1) and 0.70 (S3); the simulator then gives 12.5 and 9.7 cm for sets that flew 3.0 and 3.9 cm (mean of the 5 scenarios) | `results/audit_lab*/S*/round_1/report.json` |
| 2 | step limit | none; only a projection for the MPC weights (p. 5) | each gain within [0.9, 1.1] × its value | two ±25 % steps reached the oscillation in version 1; the limit is DiffTune's (p. 11) | section 3, `state.json` |
| 3 | tuning cost | squared error of the full state, unweighted (p. 4) | position + attitude error | position-only cost did not see the attitude; form is DiffTune's hardware loss (p. 11) | `docs/diffcotune_decisions_2026-11-23.md` |
| 4 | stop rule | stop when the cost changes < 1e-3 or rises (p. 4) | all 50 epochs, best iterate used | decision 15 Nov, paper variant tested and not adopted | `lab/round.py`, `state.json` |
| 5 | sensor noise in tuning | none mentioned | on, 2 fixed seeds per round | not rechecked for this document | `state.json` |
| 6 | scenarios per round | one rollout of one task (p. 4) | 5 flights | one gain set must hold over all scenario types | `flights.json` |
| 7 | rounds | L = 5 (p. 4), "< 5" (p. 2), l = 0 … L (p. 3) | 6, up to 2 more if no set is eligible | decisions 15 and 16 Nov | `state.json`, `lab/round.py` |
| 8 | fit after the last round | every iteration (Alg. 1, p. 3) | skipped | its result would not be used | `state.json` |
| 9 | safety rules | none reported | preview; 3 failed attempts → restart from best; oscillating flight → set cannot become best | the drone must not be flown into a crash | `lab/preview.py`, `lab/round.py` |
| 10 | flight voltage | no counterpart | each scenario simulated at the mean logged battery voltage | S3 A1: simulator 12.4–12.8 cm at 3.6 V, 5.4–5.9 cm at the flown 3.16 V, real 2.9 cm | `results/audit_lab_rf*/S3/round_1/report.json` |
| 11 | two simulators | one differentiable simulator (p. 4) | precise simulator runs the flight firmware; a differentiable copy gives the gradients | compiled C code cannot be differentiated | `AUDIT/results/gates/gate_KD_S*.log` |

*Same as the paper: split-alternate (eq. 8–9, p. 3), fit cost (eq. 3, p. 2), Adam with 50 + 50 epochs (K = 100, p. 4), keep-best (Alg. 1, p. 3). The paper states no learning rate (ours 0.01) and has no aerial vehicle (Table I, p. 4).*

## 3. Real rounds
| | version 1: round 0 → keep-best | version 2.1: round 0 → keep-best | rounds that failed on the drone |
|---|---|---|---|
| S0 geometric | 10.53 [6.10, 15.34] → **4.20 [3.11, 5.13]**, round 4 | 10.53 / 13.6° → **7.74 [6.41, 8.51] / 10.6°**, round 3 | version 1 round 5 |
| S1 INDI | **3.29 [2.60, 4.15]**, round 0 stays best | 3.29 / 3.9° → **3.18 [2.25, 4.26] / 4.0°**, round 1 | round 2 of versions 1 and 2.1 |
| S2 geometric + NS2 | 9.92 [4.67, 15.36] → **3.20 [2.02, 4.05]**, round 4 | 9.92 / 15.2° → **7.35 [5.61, 8.75] / 10.2°**, round 3 | version 1 round 5 |
| S3 INDI + NS2 | **3.48 [2.71, 4.12]**, round 0 stays best | 3.48 / 5.2° → **3.24 [2.61, 3.82] / 3.6°**, round 2 | none |
| **S4 FBL** | | | |

*Cost in cm [95 % interval over the 5 scenarios] / attitude error. n = 5 flights per round. Version 2 has one round only (S1 2.82 cm, S3 3.65 cm, S0 9.23 cm, S2 8.22 cm).*

![real cost per round, three versions](assets/DRAFT_autotuning/cost_per_round.png)

- **Version 1, geometric:** better every round until round 4, then round 5 failed.
- **Version 2.1, geometric:** −26 % after 3 rounds, with steps of ±10 %.
- **INDI:** every round stays inside the band around round 0, except the oscillating rounds.

## 4. Repeat scatter and paired change
| same gains flown twice | flight 1 | flight 2 | difference |
|---|---|---|---|
| S0, default gains, A4 | 7.79 cm | 9.57 cm | 21 % |
| S0, version 2 round 1 gains, A4 | 7.66 cm | 8.49 cm | 10 % |
| S1, ladder rung t025, CIRCLE (oscillation measure) | 3.7° | 5.7° | 43 % |

| round 0 → keep-best, per scenario | A1 | A8 | A4 | CIRCLE | FIG8 | better / no change / worse |
|---|---|---|---|---|---|---|
| S0, version 1 | −89 % | −40 % | −61 % | −9 % | −19 % | 3 / 2 / 0 |
| S2, version 1 | −93 % | −33 % | −49 % | −35 % | −33 % | 5 / 0 / 0 |
| S0, version 2.1 | −53 % | −20 % | −14 % | **+36 %** | **+27 %** | 1 / 2 / 2 |
| S2, version 2.1 | −49 % | +7 % | **+28 %** | **+22 %** | **+21 %** | 1 / 1 / 3 |
| S1, version 2.1 | +6 % | +5 % | 0 % | −26 % | −21 % | 2 / 3 / 0 |
| S3, version 2.1 | −23 % | −7 % | +11 % | −6 % | +1 % | 1 / 4 / 0 |
| **S4 FBL** | | | | | | |

*Change of the 3-D RMS of the same scenario. "No change" = inside ±21 %, the largest repeat difference of the cost. One flight per cell.*

![paired per scenario](assets/DRAFT_autotuning/paired.png)

- **Version 1, geometric:** the gain is real in 8 of 10 scenarios. Largest in A1: 18.7 → 2.0 cm and 19.3 → 1.4 cm.
- **Version 2.1, geometric:** the −26 % comes from A1 alone. CIRCLE and FIG8 got worse by more than the repeat scatter.
- **INDI, version 2.1:** 7 of 10 scenarios show no measurable change, none is worse.

## 5. Failures
| failure | what the uSD shows | preview before the flight | what followed |
|---|---|---|---|
| S0 round 5, version 1 | bottom drone upside down on the floor in 4 files (tilt 155–176°, motors off); in one file the motors run for 1.5 s and the tilt reaches 177° | PASSED, 0.68 cm | attitude in the cost, body rate in the fit (23 Nov) |
| S2 round 5, version 1 | A8: 14.8 s above 25°, 3.5 Hz, flip at 26 s. A4, CIRCLE, FIG8: 7–9 s above 25°. Both A1 files are calm (tilt ≤ 9°) | PASSED, 0.52 cm | same |
| S1 round 2, version 1 | 4 of 5 flights oscillate at 4.1–4.2 Hz, tilt up to 47°, cost 7.27 cm | PASSED, 2.07 cm | same |
| S1 round 2, version 2 | no complete uSD round | PASSED, 2.98 cm | step ±10 % (23 Nov) |
| S1 round 2, version 2.1 | 4 of 5 flights oscillate at 3.1–3.4 Hz, tilt up to 55°, cost 17.05 cm | PASSED, 3.91 cm | S1 paused (24 Nov); common simulator; restricted fit and oscillation rule (adopted 2 Dec) |

*Preview = predicted 3-D RMS of the new set (mean of the 5 scenarios) in the simulator used at that time. KR/Kw (attitude P over rate P) of the round 5 sets: 15.7 and 14.6; default 6.1.*

![tilt of calm and failed flights](assets/DRAFT_autotuning/failures.png)

![old preview against the drone](assets/DRAFT_autotuning/preview_vs_real.png)

- **All 5 failed sets passed the preview.** The preview predicted an improvement for 26 of 27 flown sets; 17 of 27 improved on the drone.
- **This is why the simulator was rebuilt** before any further tuning.

## 6. Frozen simulator: right and not right
| | flown sets (cells) | position error simulator / real, median | oscillating cells found | calm cells flagged |
|---|---|---|---|---|
| S0 geometric | 4 (20) | 1.00 [0.90, 1.07] | | |
| S1 INDI | 6 (30) | 1.01 [0.83, 1.18] | 5 of 8 | 1 of 22 |
| S2 geometric + NS2 | 4 (20) | 0.89 [0.84, 1.04] | | |
| S3 INDI + NS2 | 7 (35) | 1.20 [1.08, 1.39] | none on the drone | 1 of 33 |
| **S4 FBL** | | | | |

*Cell = one flown gain set in one scenario; simulator = mean of 2 seeds, real = one flight; brackets = 95 % bootstrap interval of the median over the cells. Oscillating = 2–6 Hz attitude ≥ 13.5° and rate ≥ 262 °/s, the same detector on both. Simulator frozen 2 Dec, package sha256 `71d07048…`.*

![frozen simulator against the drone](assets/DRAFT_autotuning/sim_vs_real.png)

![same flights overlaid, and the gain ladder](assets/DRAFT_autotuning/sim_overlay_ladder.png)

- **Ladder (30 Nov, 5 flights):** the drone is calm at rung 0.375 (7.4°) and oscillates at 0.50 (20.9°). The simulator: 6.5° at 0.375, 14.5° at 0.50 with 2 of 3 seeds flagged.
- **Missed:** version 2.1 round 2 in A4, CIRCLE and FIG8 (real 17–26°, simulator 4–5°).
- **Limits:** calm INDI flights are 0.51× (S1) and 0.64× (S3) as lively in the simulator as on the drone. S3 in A1 is 2.3× too high in position error. No same-gain repeats exist for INDI. Rotor inertia (3.1e-8 kg m²), the delay split (2.4 + 2.4 ms) and the force knee (0.065 N, 0.38) are in the frozen file but were not measured directly (audit, not rechecked here). FBL has not been run with the adopted rules.

## 7. Rules now
| rule | what it does | since | first seen in |
|---|---|---|---|
| step limit | each gain within ±10 % per round | 23 Nov | S1 round 2, version 1; version 2 by the operator |
| position + attitude cost | attitude error enters the cost and keep-best | 23 Nov | round 5 flips, S1 round 2 |
| keep-best | best flown set by real cost | from the start (paper) | |
| safety preview | new set flown in the precise simulator | from the start | |
| restricted fit | per-round fit moves only downwash and plume | 2 Dec, S0–S3 | full fit: thrust gain 0.70 and 0.71 |
| oscillation rule | a flagged flight: set cannot become best, next step restarts from best | 2 Dec, S0–S3 | S1 round 2, version 2.1 |
| flight voltage | each scenario simulated at its logged voltage | 2 Dec, S0–S3 | S3 A1 |

| with the adopted rules, frozen simulator | simulator, flown round 1 set | real round 1 | ratio |
|---|---|---|---|
| S0 geometric | 8.61 cm | 7.89 cm | 1.09 |
| S1 INDI | 3.05 cm | 2.98 cm | 1.02 |
| S2 geometric + NS2 | 6.41 cm | 6.97 cm | 0.92 |
| S3 INDI + NS2 | 3.92 cm | 3.87 cm | 1.01 |
| **S4 FBL** | | | |

*Desk rounds on the version 2.1 round 1 flights, plain mean of the 5 scenarios. Not a prediction: these flights were known when the simulator was frozen. Per scenario the agreement is weaker, e.g. S1 A1 1.4 against 3.0 cm, S3 A8 2.5 against 5.0 cm.*

### Pre-registered prediction for the next flights
| frozen simulator, new gain set | A1 | A8 | A4 | CIRCLE | FIG8 | cost (RMS of the 5) | against the round 1 set |
|---|---|---|---|---|---|---|---|
| S0 geometric | 13.8 / 13.6 | 5.4 / 5.4 | 9.2 / 9.5, floor | 7.0 / 6.1 | 6.9 / 6.2 | 8.83 cm | −5 % |
| S1 INDI | 1.4 / 1.5 | 3.7 / 2.7 | 2.3 / 2.1 | 3.9 / 2.6 | 3.8 / 2.9 | 2.79 cm | −13 % |
| S2 geometric + NS2 | 12.1 / 12.0, tilt | 2.6 / 2.4 | 4.7 / 4.7 | 6.4 / 5.6 | 6.6 / 5.9 | 7.05 cm | −5 % |
| S3 INDI + NS2 | 5.1 / 4.7 | 2.2 / 2.2 | 2.7 / 2.9 | 4.1 / 3.4 | 4.3 / 3.4 | 3.62 cm | −11 % |
| **S4 FBL** | | | | | | | |

*Predicted 3-D RMS in cm, seed 2000 / seed 2001, for the gain sets of the sim agent's commit `069e6d44` (2 Dec 2026, 21:53). Written before these sets are flown: the newest uSD folder is 30 Nov. Simulated at the battery voltages of the round 1 flights (3.05–3.82 V). "Floor" and "tilt" = preview events that the round 1 set shows too.*

- **What the flights can check:** the level per controller and scenario. All four predicted changes (−5 % to −13 %) are smaller than the repeat scatter of 21 %, so one round cannot show an improvement.

---

## Questions:
- **Repeats:** only 2 same-gain cost pairs exist (10 %, 21 %), none for INDI. Fly round 0 three times per controller (60 flights) before the restart, so that every later change can be tested?
- **INDI:** tuning gave no measurable gain in three versions (−3 % and −7 % in version 2.1). Keep tuning S1 and S3, or keep the default gains and report this as the result?
- **Method name:** with the restricted fit only downwash and plume are co-tuned. Is "DiffCoTune with a restricted fit" enough, or must the full fit be shown next to it (desk only, never flown)?
- **Simulator miss:** the frozen simulator misses 3 of 8 oscillating cells. Is the oscillation rule on the drone enough, or must the simulator find them before the restart?

## Next steps:
- Fly the four new gain sets and compare them with the prediction in section 7.
- Restart the tuning for S0–S3 on the frozen simulator with the rules above.
- Run FBL under the same rules once they are ported.
