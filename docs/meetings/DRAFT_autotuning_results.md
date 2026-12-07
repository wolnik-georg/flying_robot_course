# Meeting Document — DRAFT (auto-tuning results)

Deadline: 26 Feb 2027, 12 weeks left

## Overview
- **S0–S3:** tuning lowered the real 3-D RMS of all four: S0 10.53 → **4.19 cm**, S1 3.29 → **2.27 cm**, S2 9.92 → **4.76 cm**, S3 3.48 → **2.20 cm**.
- **Trend:** S0 and S2 still improve every round. S1 and S3 are flat since round 2 and round 5.
- **Simulator:** its level is off (median error −23 to +21 %), but the predicted improvement was flown in S0 6 of 7, S2 6 of 6, S3 6 of 7 rounds. For S1 only in 2 of 8.
- **FBL:** S4 9.25 → **7.25 cm** after 3 rounds. S5 and S6 restart from round 0 with a new drag coefficient and a retrained network.
- **Data:** 210 real flights, one per scenario and round, uSD logs only.

**Notation**
- **Round:** 5 real flights with one gain set, then the simulator proposes the next set. Round 0 = default gains. 10 rounds (0–9) are planned.
- **Scenarios:** A1 hold, A8 swap, A4 offset line (2 drones); CIRCLE, FIG8 (solo).
- **3-D RMS:** position error of the bottom drone against the setpoint, over the 5 flights of a round.
- **Cost:** position error + attitude error. The tuning minimises it. **Keep-best** = the flown round with the lowest cost (bold in tables, star in plots).
- **Predicted:** 3-D RMS of a gain set in the simulator, stored before the flight.
- **FBL variants:** S4 Nominal-FBL = no downwash model. S5 ROM-FBL = physics downwash model (ROM). S6 ROM + Learned-FBL = ROM plus the learned network ("Learned-FBL" in the paper).

---

# S0–S3

## 1. Predicted vs flown per round
Does the real flight follow what the simulator predicted for each new gain set?

| | default (r0) | best round | change | prediction error, median (range) | improvement confirmed | predicted for the next round |
|---|---|---|---|---|---|---|
| S0 geometric | 10.53 cm | **4.19 cm** (r7) | −60 % | −22 % (−45 to +15) | 6 of 7 rounds | r8: 3.27 cm |
| S1 INDI | 3.29 cm | **2.27 cm** (r2) | −31 % | +9 % (−2 to +92) | 2 of 8 rounds | r9: 2.35 cm |
| S2 geometric + NS2 | 9.92 cm | **4.76 cm** (r6) | −52 % | −23 % (−43 to −5) | 6 of 6 rounds | r7: 2.50 cm |
| S3 INDI + NS2 | 3.48 cm | **2.20 cm** (r5) | −37 % | +21 % (+15 to +31) | 6 of 7 rounds | r8: 2.31 cm |

*Prediction error = predicted / flown − 1. Improvement confirmed = the simulator predicted the new set to be better than the best flown set, and the flight was. Plot and prediction error use the mean of the 5 scenario values, so the plotted level is slightly below the RMS in the table.*

![predicted against flown per round, S0 to S3](assets/DRAFT_autotuning_results/predicted_vs_flown.png)

- **S0, S2:** fly worse than predicted (median −22 % and −23 %), but the predicted improvement came in 6 of 7 and 6 of 6 rounds.
- **S3:** flies better than predicted (median +21 %); improvement confirmed in 6 of 7 rounds.
- **S1:** 5 of 8 predictions are within ±12 %. The 3 outliers (r4, r7, r8) come from the A1 hold alone (predicted 12.1 / 12.7 / 7.0 cm, flown 3.0 / 2.0 / 1.8 cm), in the rounds with the lowest A1 battery voltage; cause not found. Improvement confirmed only in rounds 1 and 2.

## 2. RMS and cost per round
How the real error develops from round to round.

| | r0 | r1 | r2 | r3 | r4 | r5 | r6 | r7 | r8 | r9 |
|---|---|---|---|---|---|---|---|---|---|---|
| S0 geometric | 10.53 | 8.81 | 9.03 | 8.75 | 7.55 | 6.31 | 5.21 | **4.19** |  |  |
| S1 INDI | 3.29 | 2.52 | **2.27** | 2.86 | 2.56 | 2.59 | 2.39 | 2.36 | 2.36 |  |
| S2 geometric + NS2 | 9.92 | 7.99 | 7.57 | 6.98 | 6.38 | 5.48 | **4.76** |  |  |  |
| S3 INDI + NS2 | 3.48 | 3.20 | 3.32 | 2.76 | 2.52 | **2.20** | 2.12 | 2.13 |  |  |

*Real 3-D RMS in cm; bold = keep-best; empty = not flown yet.*

![RMS and cost per round, S0 to S3](assets/DRAFT_autotuning_results/progress.png)

- **S0, S2:** the cost falls in every round (factor 12 and 5 so far) and is still falling.
- **S1, S3:** no better round since round 2 (S1, 6 rounds flown after it) and round 5 (S3, 2 rounds).

## 3. Per scenario
Which scenarios the improvement comes from.

| | A1 | A8 | A4 | CIRCLE | FIG8 |
|---|---|---|---|---|---|
| S0 geometric, r0 → r7 | 18.7 → 4.0 | 6.0 → 3.4 | 9.6 → 3.2 | 6.1 → 4.8 | 6.3 → 5.2 |
| S1 INDI, r0 → r2 | 2.8 → 2.3 | 4.8 → 2.3 | 2.5 → 1.9 | 3.1 → 2.6 | 2.6 → 2.1 |
| S2 geometric + NS2, r0 → r6 | 19.3 → 4.1 | 4.0 → 3.2 | 4.3 → 4.4 | 6.4 → 5.2 | 6.6 → 6.3 |
| S3 INDI + NS2, r0 → r5 | 4.2 → 2.1 | 2.6 → 1.8 | 2.2 → 1.6 | 3.6 → 2.4 | 4.2 → 2.8 |

*Real 3-D RMS in cm, default → keep-best round, one flight per cell.*

![per scenario, default against best, S0 to S3](assets/DRAFT_autotuning_results/per_scenario.png)

- **S0, S2:** mostly the A1 hold (S0 18.7 → 4.0 cm, S2 19.3 → 4.1 cm).
- **S1, S3:** small gains in every scenario.

---

# FBL (S4–S6)

## 4. Predicted vs flown per round
The same view as section 1 for the three FBL variants, with fewer rounds so far.

| | r0 | r1 | r2 | r3 | change | predicted vs flown |
|---|---|---|---|---|---|---|
| S4 Nominal-FBL | 9.25 | 9.08 | 7.96 | **7.25** | −22 % | r3: 3.96 cm predicted, 6.76 cm flown (−41 %) |
| S5 ROM-FBL, pre-refit | 8.79 | 8.80 | **7.81** |  | −11 % | none valid |
| S6 ROM + Learned-FBL, pre-refit | 9.24 | 9.11 | **7.96** |  | −14 % | none valid |

*Real 3-D RMS in cm; bold = keep-best. Pre-refit = flown before the restart. The predictions for rounds 1 and 2 are left out: the simulator ran the wrong FBL variant for them (fixed).*

![FBL: predicted against flown per round](assets/DRAFT_autotuning_results/fbl_progress.png)

- **S4:** 9.25 → 7.25 cm in 3 rounds, still the highest error of the seven strategies (S0–S3: 2.2–4.8 cm). Next round predicted: 4.03 cm.
- **Variants:** at round 0, on the two-drone scenarios, S5 (ROM) is −15 % against S4 and S6 (ROM + learned) +9 % against S5. The paper reports −24 % and −29 % (p. 12). One flight per cell: not a measured difference yet.
- **Restart:** S5 and S6 start again at round 0 with C_D 0.50 and, for S6, the retrained network. S4 continues with round 4.

---

- **Limits:** one flight per scenario and round. Two repeated flight pairs (S0, A4) differed by 10 % and 21 %, so smaller changes between rounds cannot be told from flight-to-flight scatter. All values were recomputed from the uSD logs (largest difference to the tuning pipeline: 1.1 % in RMS, 1.9 % in cost).

## Questions:
- Final result: keep-best over all rounds, or over the protocol rounds 0–5 only (S0: 4.19 against 6.31 cm)?
- How many repeats of the final gain sets before the comparative study?
- FBL against the paper: are A1 / A8 / A4 enough, or should we fly the paper's cases (0.4 m and 0.3 m separation, 5 repeats)?

## Next Steps:
- S0–S3 up to round 9 (next: S0 r8, S1 r9, S2 r7, S3 r8)
- FBL: round 0 of S5 and S6 (restart), round 4 of S4
- Freeze the final gain sets, then start the comparative study
