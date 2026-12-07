# Meeting Document — DRAFT (auto-tuning results)

Deadline: 26 Feb 2027, 12 weeks left

## Overview
- **S0–S3, 3-D RMS:** tuning lowered it for all four: S0 10.53 → **4.19 cm**, S1 3.29 → **2.27 cm**, S2 9.92 → **4.76 cm**, S3 3.48 → **2.20 cm**.
- **S0–S3, cost (position + attitude):** S0 39.1 → **3.4**, S1 3.4 → **1.9**, S2 44.9 → **8.4**, S3 5.4 → **1.9** (in 10⁻³).
- **Trend:** S0 and S2 still improve every round. S1 and S3 are flat since round 2 and round 5.
- **Predictions:** the predicted RMS is off by −23 to +21 % (median per controller), the predicted cost is always too low (−86 to −32 %). The predicted improvement was still flown in S0 6 of 7, S2 6 of 6, S3 6 of 7 rounds; for S1 only in 2 of 8.
- **FBL:** S4 9.25 → **7.25 cm**, cost 9.7 → **8.7**, after 3 rounds. S5 and S6 restart from round 0 with a new drag coefficient and a retrained network.
- **Data:** 180 real flights (S0–S4), one per scenario and round, uSD logs only.

**Notation**
- **Round:** 5 real flights with one gain set, then the next set is computed. Round 0 = default gains. 10 rounds (0–9) are planned.
- **Scenarios:** A1 stack (hold), A8 swap, A4 offset (line beside the stack), each with 2 drones; CIRCLE and FIG8 solo.
- **3-D RMS:** position error of the bottom drone against the setpoint, over the 5 flights of a round, in cm.
- **Cost:** what the tuning minimises = position part (mean squared 3-D error) + attitude part (mean of 1 − cos of the attitude error), in 10⁻³. **Keep-best** = the flown round with the lowest cost (bold in tables, star in plots).
- **Predicted** (stored before the flight): RMS = the new gain set flown in the simulator; cost = the new gain set in the tuning model that computed it.
- **FBL:** S4 Nominal-FBL = FBL without a downwash model. S5 ROM-FBL (physics downwash model) and S6 ROM + Learned-FBL (ROM plus the learned network) are not shown: they restart.

---

# S0–S3

## 1. Predicted vs flown per round
Does the real flight follow what was predicted for each new gain set, in RMS and in cost?

| | RMS, default → best | cost, default → best | RMS prediction error, median (range) | cost prediction error, median (range) | improvement confirmed | predicted for the next round |
|---|---|---|---|---|---|---|
| S0 geometric | 10.53 → **4.19 cm** (r7) | 39.1 → **3.4** | −22 % (−45 to +15) | −65 % (−89 to −14) | 6 of 7 rounds | r8: 3.27 cm, cost 1.1 |
| S1 INDI | 3.29 → **2.27 cm** (r2) | 3.4 → **1.9** | +9 % (−2 to +92) | −42 % (−49 to −21) | 2 of 8 rounds | r9: 2.35 cm, cost 1.0 |
| S2 geometric + NS2 | 9.92 → **4.76 cm** (r6) | 44.9 → **8.4** | −23 % (−43 to −5) | −86 % (−90 to −26) | 6 of 6 rounds | r7: 2.50 cm, cost 0.9 |
| S3 INDI + NS2 | 3.48 → **2.20 cm** (r5) | 5.4 → **1.9** | +21 % (+15 to +31) | −32 % (−52 to −19) | 6 of 7 rounds | r8: 2.31 cm, cost 1.0 |

*Prediction error = predicted / flown − 1. Improvement confirmed = the new set was predicted to be better than the best flown set, and the flight was (in RMS). The RMS plot and its error use the mean of the 5 scenario values, so the plotted level is slightly below the RMS in the table.*

![predicted against flown per round, RMS and cost, S0 to S3](assets/DRAFT_autotuning_results/predicted_vs_flown.png)

- **RMS:** S0 and S2 fly worse than predicted (median −22 % and −23 %), S3 better (+21 %); the predicted improvement still came in 6 of 7, 6 of 6 and 6 of 7 rounds.
- **Cost:** the predicted cost is below the flown cost in every round, for all four (median S0 −65 %, S1 −42 %, S2 −86 %, S3 −32 %).
- **S1:** 5 of 8 RMS predictions are within ±12 %. The 3 outliers (r4, r7, r8) come from the A1 stack alone (predicted 12.1 / 12.7 / 7.0 cm, flown 3.0 / 2.0 / 1.8 cm), in the rounds with the lowest A1 battery voltage; cause not found. Improvement confirmed only in rounds 1 and 2.

## 2. RMS and cost per round
How the real error develops from round to round, and which part of the cost falls.

| | r0 | r1 | r2 | r3 | r4 | r5 | r6 | r7 | r8 | r9 |
|---|---|---|---|---|---|---|---|---|---|---|
| S0 geometric | 10.53 (39.1) | 8.81 (29.1) | 9.03 (26.0) | 8.75 (23.9) | 7.55 (19.7) | 6.31 (11.6) | 5.21 (7.6) | **4.19 (3.4)** |  |  |
| S1 INDI | 3.29 (3.4) | 2.52 (2.6) | **2.27 (1.9)** | 2.86 (2.1) | 2.56 (2.3) | 2.59 (2.0) | 2.39 (2.0) | 2.36 (2.1) | 2.36 (2.2) |  |
| S2 geometric + NS2 | 9.92 (44.9) | 7.99 (32.1) | 7.57 (23.6) | 6.98 (22.2) | 6.38 (18.6) | 5.48 (13.2) | **4.76 (8.4)** |  |  |  |
| S3 INDI + NS2 | 3.48 (5.4) | 3.20 (3.4) | 3.32 (2.7) | 2.76 (2.4) | 2.52 (2.3) | **2.20 (1.9)** | 2.12 (2.1) | 2.13 (2.1) |  |  |

*Real 3-D RMS in cm (cost in 10⁻³); bold = keep-best; empty = not flown yet.*

![RMS and the two cost parts per round, S0 to S3](assets/DRAFT_autotuning_results/progress.png)

- **S0, S2:** the cost falls in every round and is still falling. Most of it is the attitude part (S0 28.1 → 1.6, S2 35.0 → 6.1); the position part falls too (S0 11.1 → 1.8, S2 9.8 → 2.3).
- **S1, S3:** no better round since round 2 (S1, 6 rounds flown after it) and round 5 (S3, 2 rounds). Position part 1.1 → 0.5 and 1.2 → 0.5, attitude part 2.3 → 1.4 and 4.2 → 1.4.

## 3. Per scenario
Which scenarios the improvement comes from.

| | A1 stack | A8 swap | A4 offset | CIRCLE | FIG8 |
|---|---|---|---|---|---|
| S0 geometric, r0 → r7 | 18.7 → 4.0 | 6.0 → 3.4 | 9.6 → 3.2 | 6.1 → 4.8 | 6.3 → 5.2 |
| S1 INDI, r0 → r2 | 2.8 → 2.3 | 4.8 → 2.3 | 2.5 → 1.9 | 3.1 → 2.6 | 2.6 → 2.1 |
| S2 geometric + NS2, r0 → r6 | 19.3 → 4.1 | 4.0 → 3.2 | 4.3 → 4.4 | 6.4 → 5.2 | 6.6 → 6.3 |
| S3 INDI + NS2, r0 → r5 | 4.2 → 2.1 | 2.6 → 1.8 | 2.2 → 1.6 | 3.6 → 2.4 | 4.2 → 2.8 |

*Real 3-D RMS in cm, default → keep-best round, one flight per cell.*

![per scenario, default against best, S0 to S3](assets/DRAFT_autotuning_results/per_scenario.png)

- **S0, S2:** mostly the A1 stack (S0 18.7 → 4.0 cm, S2 19.3 → 4.1 cm).
- **S1, S3:** small gains in every scenario.

---

# FBL (S4 Nominal-FBL)

## 4. Predicted vs flown per round
The same comparison as section 1 for S4 Nominal-FBL: every prediction against its flight, in RMS and in cost.

| S4 Nominal-FBL | r0 | r1 | r2 | r3 | r4 |
|---|---|---|---|---|---|
| RMS flown | 8.62 | 8.64 | 7.47 | **6.76** | not flown |
| RMS predicted |  | 4.80 † | 4.19 † | 3.96 | 4.03 |
| RMS error |  | −44 % † | −44 % † | −41 % |  |
| cost flown | 9.7 | 9.2 | 10.4 | **8.7** | not flown |
| cost predicted |  | 3.3 † | 2.5 † | 2.1 | 2.2 |
| cost error |  | −64 % † | −76 % † | −76 % |  |

*RMS in cm as the mean of the 5 scenario values (over the 5 flights: 9.25 / 9.08 / 7.96 / 7.25 cm); cost in 10⁻³; bold = keep-best; error = predicted / flown − 1. † = predicted with the wrong FBL variant in the simulator (fixed since), not valid.*

![S4 Nominal-FBL: predicted against flown per round, RMS and cost](assets/DRAFT_autotuning_results/fbl_progress.png)

- **Flown:** RMS 9.25 → 7.25 cm and cost 9.7 → 8.7 in 3 rounds; still above S0–S3 in RMS (2.2–4.8 cm).
- **Predicted:** 1 valid prediction so far (r3): RMS −41 %, cost −76 %, both too low, as for S0 and S2. Next round r4 is predicted at 4.03 cm, cost 2.2.
- **S5, S6:** not shown. They restart from round 0 with a new drag coefficient (C_D 0.50) and, for S6, the retrained network.

---

- **Limits:** one flight per scenario and round. Two repeated flight pairs (S0, A4 offset) differed by 10 % and 21 % in RMS, so smaller changes between rounds cannot be told from flight-to-flight scatter. All flown values were recomputed from the uSD logs (largest difference to the tuning pipeline: 1.1 % in RMS, 1.9 % in cost).

## Questions:
- Final result: keep-best over all rounds, or over the protocol rounds 0–5 only (S0: 4.19 against 6.31 cm)?
- How many repeats of the final gain sets before the comparative study?

## Next Steps:
- S0–S3 up to round 9 (next: S0 r8, S1 r9, S2 r7, S3 r8)
- FBL: round 0 of S5 and S6 (restart), round 4 of S4
- Freeze the final gain sets, then start the comparative study
