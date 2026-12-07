# Meeting Document — DRAFT (auto-tuning results)

Deadline: 26 Feb 2027, 12 weeks left

## Overview
- **S0–S3, real 3-D RMS, default → best round:** S0 10.53 → **4.19 cm** (r7, −60 %), S1 3.29 → **2.27 cm** (r2, −31 %), S2 9.92 → **4.76 cm** (r6, −52 %), S3 3.48 → **2.20 cm** (r5, −37 %).
- **Who still improves:** S0 and S2 get better in cost every round and are still falling. S1 is flat since round 2 and S3 since round 5.
- **Predicted vs flown, S0–S3:** the simulator is off in level (median S0 −22 %, S1 +9 %, S2 −23 %, S3 +21 %). The predicted step was confirmed by the flight in S0 6 of 7, S1 2 of 8, S2 6 of 6, S3 6 of 7 rounds.
- **FBL:** S4 Nominal-FBL 9.25 → **7.25 cm** (r3, −22 %) after 3 rounds. S5 and S6 restart from round 0 with a refitted drag coefficient and a retrained network; their 3 rounds so far are pre-refit.
- **Data:** 210 real flights (S0–S3 160, FBL 50), uSD logs only, one flight per scenario and round, no crash.

**Notation**
- **Round:** 5 real flights with one gain set (A1 hold, A8 swap, A4 offset line with 2 drones; CIRCLE, FIG8 solo), then the simulator proposes the next gain set (each gain at most ±10 %). Round 0 = default gains. Plan: 10 rounds (0–9) per strategy.
- **3-D RMS:** position error of the bottom drone against the setpoint, from 2 s after the scenario start to its end, over the 5 flights of a round.
- **Cost:** position error + attitude error; the tuning minimises it. **Keep-best** = the flown round with the lowest cost (star in the plots).
- **Predicted:** 3-D RMS of a gain set in the simulator, stored before that set was flown.
- **S4 / S5 / S6** = Nominal-FBL / ROM-FBL / Learned-FBL.

---

# S0–S3

## 1. Progress per round: predicted vs flown
| | default (r0) | best round | change | rounds flown | prediction error, median (min to max) | step confirmed by the flight | predicted for the next round |
|---|---|---|---|---|---|---|---|
| S0 geometric | 10.53 cm | **4.19 cm** (r7) | −60 % | 0–7 | −22 % (−45 to +15 %) | 6 of 7 | r8: 3.27 cm |
| S1 INDI | 3.29 cm | **2.27 cm** (r2) | −31 % | 0–8 | +9 % (−2 to +92 %) | 2 of 8 | r9: 2.35 cm |
| S2 geometric + NS2 | 9.92 cm | **4.76 cm** (r6) | −52 % | 0–6 | −23 % (−43 to −5 %) | 6 of 6 | r7: 2.50 cm |
| S3 INDI + NS2 | 3.48 cm | **2.20 cm** (r5) | −37 % | 0–7 | +21 % (+15 to +31 %) | 6 of 7 | r8: 2.31 cm |

*Default and best = real 3-D RMS, RMS over the 5 flights. Prediction error = predicted / flown − 1; predicted and flown both as the mean of the 5 scenario values (as in the plot). Step confirmed = the simulator predicted the new set to be better than the best flown set (it did in every round) and the flight was better than the flight of that set.*

![predicted against flown per round, S0 to S3](assets/DRAFT_autotuning_results/predicted_vs_flown.png)

- **Level:** S0 and S2 fly worse than predicted, S3 better. S0 moves from −45 % (r3) to +15 % (r7), S2 from −5 % (r1) to −43 % (r6).
- **S1:** 5 of 8 rounds are within ±12 %. The 3 outliers (r4, r7, r8) come from the A1 hold alone (predicted 12.1 / 12.7 / 7.0 cm, flown 3.0 / 2.0 / 1.8 cm); their A1 flights had the lowest battery voltage. Why the simulator is off there: not found.
- **Step:** the predicted direction holds for the geometric controllers (S0 6 of 7, S2 6 of 6) and for S3 until it went flat (6 of 7). For S1 only in rounds 1 and 2.

## 2. RMS and cost per round
| | r0 | r1 | r2 | r3 | r4 | r5 | r6 | r7 | r8 | r9 |
|---|---|---|---|---|---|---|---|---|---|---|
| S0 geometric | 10.53 | 8.81 | 9.03 | 8.75 | 7.55 | 6.31 | 5.21 | **4.19** |  |  |
| S1 INDI | 3.29 | 2.52 | **2.27** | 2.86 | 2.56 | 2.59 | 2.39 | 2.36 | 2.36 |  |
| S2 geometric + NS2 | 9.92 | 7.99 | 7.57 | 6.98 | 6.38 | 5.48 | **4.76** |  |  |  |
| S3 INDI + NS2 | 3.48 | 3.20 | 3.32 | 2.76 | 2.52 | **2.20** | 2.12 | 2.13 |  |  |

*Real 3-D RMS in cm; bold = keep-best. Empty = not flown yet.*

![RMS and cost per round, S0 to S3](assets/DRAFT_autotuning_results/progress.png)

- **S0, S2:** the cost falls in every round, by a factor of 12 and 5 so far, mostly in the attitude part. In RMS S0 rose once (round 2).
- **S1, S3:** no round after round 2 (S1, 6 rounds) and round 5 (S3, 2 rounds) has a lower cost; their RMS stays within +4 to +26 % and −4 to −3 % of the best round.

## 3. Per scenario: where the gain comes from
| | A1 | A8 | A4 | CIRCLE | FIG8 |
|---|---|---|---|---|---|
| S0 geometric, r0 → r7 | 18.7 → 4.0 | 6.0 → 3.4 | 9.6 → 3.2 | 6.1 → 4.8 | 6.3 → 5.2 |
| S1 INDI, r0 → r2 | 2.8 → 2.3 | 4.8 → 2.3 | 2.5 → 1.9 | 3.1 → 2.6 | 2.6 → 2.1 |
| S2 geometric + NS2, r0 → r6 | 19.3 → 4.1 | 4.0 → 3.2 | 4.3 → 4.4 | 6.4 → 5.2 | 6.6 → 6.3 |
| S3 INDI + NS2, r0 → r5 | 4.2 → 2.1 | 2.6 → 1.8 | 2.2 → 1.6 | 3.6 → 2.4 | 4.2 → 2.8 |

*Real 3-D RMS in cm, default → keep-best round, one flight per cell.*

![per scenario, default against best, S0 to S3](assets/DRAFT_autotuning_results/per_scenario.png)

- **Geometric:** most of the gain is the A1 hold (S0 18.7 → 4.0 cm, S2 19.3 → 4.1 cm). CIRCLE and FIG8 change least.
- **INDI:** small gains in every scenario; largest for S1 in A8 (4.8 → 2.3 cm) and for S3 in A1 (4.2 → 2.1 cm).

---

# FBL (S4–S6)

## 4. Progress per round: predicted vs flown
| | r0 | r1 | r2 | r3 | change | predicted vs flown |
|---|---|---|---|---|---|---|
| S4 Nominal-FBL | 9.25 | 9.08 | 7.96 | **7.25** | −22 % | r3: 3.96 predicted, 6.76 flown (−41 %) |
| S5 ROM-FBL, pre-refit | 8.79 | 8.80 | **7.81** |  | −11 % | no valid prediction |
| S6 Learned-FBL, pre-refit | 9.24 | 9.11 | **7.96** |  | −14 % | no valid prediction |

*Real 3-D RMS in cm; bold = keep-best. Predicted vs flown as in section 1. The predictions of rounds 1 and 2 are not shown: the simulator ran the wrong FBL variant for them (fixed since).*

![FBL: predicted against flown per round](assets/DRAFT_autotuning_results/fbl_progress.png)

- **S4:** 9.25 → 7.25 cm in 3 rounds; the next round is predicted at 4.03 cm. FBL still has the highest position error of the seven (7.2–8.0 cm against 2.2–4.8 cm for S0–S3), mostly in CIRCLE and FIG8 (9.7 and 9.7 cm).
- **Prediction:** one valid point so far: the simulator predicted 3.96 cm, the flight gave 6.76 cm (−41 %).
- **Variants:** at round 0 (same gains) on the two-drone scenarios, ROM is −15 % against Nominal and Learned +9 % against ROM; the paper reports −24 % and a further −29 % (p. 12). With one flight per cell this is not a measured difference yet.
- **Restart:** S5 and S6 start again from round 0 with the refitted drag coefficient (C_D 0.50) and, for S6, the retrained network. S4 continues with round 4.

---

- **Limits:** n = 1 flight per scenario and round. Two pairs of repeated single flights (S0, A4) differed by 10 % and 21 %; no repeat exists for INDI or FBL. All values are the tuning pipeline's and were recomputed from the uSD files for all 210 flights (largest difference 1.1 % in RMS, 1.9 % in cost for one flight).

## Questions:
- Which result goes into the comparison: keep-best over all rounds, or over the protocol rounds 0–5 (S0: 4.19 against 6.31 cm)?
- One flight per scenario and round: how many repeats of the final gain sets are needed before the comparative study?
- FBL against the paper: is the comparison on A1 / A8 / A4 enough, or should we fly the paper's cases (0.4 m and 0.3 m separation, 5 repeats)?

## Next Steps:
- Continue S0–S3 up to round 9 (next: S0 r8, S1 r9, S2 r7, S3 r8)
- FBL: round 0 of S5 and S6 (restart), round 4 of S4
- Freeze the final gain sets, then start the comparative study
