# Meeting Document — DRAFT (auto-tuning results)

Deadline: 26 Feb 2027, 12 weeks left

## Overview
- **Result, real 3-D RMS, default → best round:** S0 10.53 → **4.19 cm** (r7, −60 %), S1 3.29 → **2.27 cm** (r2, −31 %), S2 9.92 → **4.76 cm** (r6, −52 %), S3 3.48 → **2.20 cm** (r5, −37 %), S4 9.25 → **7.25 cm** (r3, −22 %).
- **Who still improves:** S0 improves every round in cost but not in RMS (r1 8.81, r2 9.03 cm); S2 improves every round in both. S1 is flat since round 2 and S3 since round 5.
- **Predicted vs flown, S0–S3:** median level error S0 −22 %, S1 +9 %, S2 −23 %, S3 +21 %. The geometric controllers fly worse than predicted, S3 better than predicted.
- **Direction of the step:** every prediction said "better than the best flown set"; the flight confirmed it in S0 6 of 7, S1 2 of 8, S2 6 of 6, S3 6 of 7 rounds.
- **Position vs attitude:** at default gains FBL has the lowest attitude part of the cost; after tuning it still has the highest position error. In S4 the tuner trades attitude for position (attitude part 1.1 → 3.5), so keep-best uses the total cost.
- **FBL variants (pre-refit, round 0, A1 / A8 / A4):** ROM −15 % against Nominal, Learned +9 % against ROM; the paper reports −24 % and −29 %. S5 and S6 restart from round 0 with C_D 0.50 and the retrained network.
- **Data:** 210 scored real flights, uSD logs only, one flight per scenario and round; 0 crashes, 0 floor contacts in the used flights.

**Notation**
- **Round:** 5 real flights with one gain set (A1 hold, A8 swap, A4 offset line with 2 drones; CIRCLE, FIG8 solo), then one desk step that proposes the next gain set (each gain at most ±10 %). Round 0 = default gains.
- **3-D RMS:** position error of the bottom drone against the logged setpoint, from 2 s after the scenario start to its end. The round value is the RMS over the 5 flights.
- **Cost:** position part (mean squared 3-D error in m²) + attitude part (mean of 1 − cos of the attitude error), shown in 10⁻³. **Keep-best** = the flown round with the lowest cost.
- **S4 / S5 / S6** = Nominal-FBL (no downwash model) / ROM-FBL (physics downwash model) / Learned-FBL (physics model + network). **Pre-refit** = flown before the refit of C_D and the retraining of the network.
- `value (rN)` = value of round N; n = 1 flight per scenario and round.

---

## 1. Where each strategy stands
| | default (round 0) | best round | change | cost, default → best | rounds flown | best within rounds 0–5 |
|---|---|---|---|---|---|---|
| S0 geometric | 10.53 cm | **4.19 cm** (r7) | −60 % | 39.1 → 3.4 | 0–7 | 6.31 cm (r5) |
| S1 INDI | 3.29 cm | **2.27 cm** (r2) | −31 % | 3.4 → 1.9 | 0–8 | 2.27 cm (r2) |
| S2 geometric + NS2 | 9.92 cm | **4.76 cm** (r6) | −52 % | 44.9 → 8.4 | 0–6 | 5.48 cm (r5) |
| S3 INDI + NS2 | 3.48 cm | **2.20 cm** (r5) | −37 % | 5.4 → 1.9 | 0–7 | 2.20 cm (r5) |
| S4 Nominal-FBL | 9.25 cm | **7.25 cm** (r3) | −22 % | 9.7 → 8.7 | 0–3 | 7.25 cm (r3) |
| S5 ROM-FBL, pre-refit | 8.79 cm | **7.81 cm** (r2) | −11 % | 8.4 → 7.2 | 0–2 | 7.81 cm (r2) |
| S6 Learned-FBL, pre-refit | 9.24 cm | **7.96 cm** (r2) | −14 % | 9.5 → 8.2 | 0–2 | 7.96 cm (r2) |

*Real 3-D RMS over the 5 tuning flights of a round; cost in 10⁻³. Best round = lowest cost over all flown rounds; last column = the same rule over rounds 0–5 only. The plan is 10 rounds (0–9) per strategy.*

![default against best round, RMS and cost parts](assets/DRAFT_autotuning_results/standing.png)

- **Geometric:** S0 −60 % and S2 −52 % in RMS; their cost falls by a factor of 12 and 5, mostly in the attitude part.
- **Position vs attitude:** at round 0 the attitude part is 0.7–1.1 for the three FBL variants and 2.3–35.0 for S0–S3; after tuning FBL still has the highest position error (7.2–8.0 cm against 2.2–4.8 cm).
- **Why keep-best uses the cost:** S4 round 2 had the lower RMS (7.96 against 9.08 cm in round 1) but the higher cost (10.4 against 9.2), because its attitude part rose from 1.0 to 4.1. Keep-best stayed at round 1 until round 3 (7.25 cm, cost 8.7).

## 2. Progress per round
| | r0 | r1 | r2 | r3 | r4 | r5 | r6 | r7 | r8 | r9 |
|---|---|---|---|---|---|---|---|---|---|---|
| S0 geometric | 10.53 | 8.81 | 9.03 | 8.75 | 7.55 | 6.31 | 5.21 | **4.19** |  |  |
| S1 INDI | 3.29 | 2.52 | **2.27** | 2.86 | 2.56 | 2.59 | 2.39 | 2.36 | 2.36 |  |
| S2 geometric + NS2 | 9.92 | 7.99 | 7.57 | 6.98 | 6.38 | 5.48 | **4.76** |  |  |  |
| S3 INDI + NS2 | 3.48 | 3.20 | 3.32 | 2.76 | 2.52 | **2.20** | 2.12 | 2.13 |  |  |
| S4 Nominal-FBL | 9.25 | 9.08 | 7.96 | **7.25** |  |  |  |  |  |  |
| S5 ROM-FBL, pre-refit | 8.79 | 8.80 | **7.81** |  |  |  |  |  |  |  |
| S6 Learned-FBL, pre-refit | 9.24 | 9.11 | **7.96** |  |  |  |  |  |  |  |

*Real 3-D RMS in cm per round; bold = keep-best (lowest cost). Empty = not flown yet.*

![RMS and cost per round](assets/DRAFT_autotuning_results/progress.png)

- **S0, S2:** the cost falls in every round. S0 rose in RMS in round 2; S2 fell in RMS in every round. Both are still falling at the last flown round.
- **S1:** no round after round 2 has a lower cost (6 rounds, cost +4 % to +20 %, RMS +4 % to +26 % against round 2). 5 of 6 lie inside the 21 % repeat spread.
- **S3:** no round after round 5 has a lower cost (2 rounds, cost +12 % to +13 %, RMS −4 % to −3 % against round 5). 2 of 2 lie inside the 21 % repeat spread.

## 3. Per scenario: where the gain comes from
| | A1 | A8 | A4 | CIRCLE | FIG8 |
|---|---|---|---|---|---|
| S0 geometric, r0 → r7 | 18.7 → **4.0** | 6.0 → **3.4** | 9.6 → **3.2** | 6.1 → **4.8** | 6.3 → 5.2 |
| S1 INDI, r0 → r2 | 2.8 → 2.3 | 4.8 → **2.3** | 2.5 → **1.9** | 3.1 → 2.6 | 2.6 → 2.1 |
| S2 geometric + NS2, r0 → r6 | 19.3 → **4.1** | 4.0 → 3.2 | 4.3 → 4.4 | 6.4 → 5.2 | 6.6 → 6.3 |
| S3 INDI + NS2, r0 → r5 | 4.2 → **2.1** | 2.6 → **1.8** | 2.2 → **1.6** | 3.6 → **2.4** | 4.2 → **2.8** |
| S4 Nominal-FBL, r0 → r3 | 3.3 → 3.1 | 6.1 → 5.4 | 10.5 → **5.9** | 12.3 → **9.7** | 10.8 → 9.7 |
| S5 ROM-FBL, pre-refit, r0 → r2 | 3.4 → 3.2 | 4.9 → 5.0 | 8.9 → 7.3 | 12.3 → 10.4 | 11.0 → 10.4 |
| S6 Learned-FBL, pre-refit, r0 → r2 | 3.7 → 3.7 | 5.4 → 5.7 | 9.6 → **7.3** | 12.4 → 10.8 | 11.8 → 10.0 |

*Real 3-D RMS in cm, one flight per cell; bold = lower by more than the 21 % repeat spread of a single flight.*

![per scenario, default against best](assets/DRAFT_autotuning_results/per_scenario.png)

- **Geometric:** the largest part comes from the A1 hold (S0 18.7 → 4.0 cm, S2 19.3 → 4.1 cm); CIRCLE and FIG8 change least (S0 −21 % and −17 %).
- **INDI:** S1 gains most in A8 (4.8 → 2.3 cm), S3 in A1 (4.2 → 2.1 cm) and FIG8 (4.2 → 2.8 cm).
- **S4:** the gain so far is in A4 (10.5 → 5.9 cm); CIRCLE and FIG8 stay the largest errors (9.7 and 9.7 cm).

## 4. Predicted vs flown (S0–S3)
| | rounds with a prediction | level error, median (min to max) | mean | within ±8 % | direction confirmed, RMS | direction confirmed, cost |
|---|---|---|---|---|---|---|
| S0 geometric | 7 (r1–r7) | **−22 %** (−45 to +15 %) | −19 % | 1 of 7 | **6 of 7** | 7 of 7 |
| S1 INDI | 8 (r1–r8) | **+9 %** (−2 to +92 %) | +30 % | 4 of 8 | **2 of 8** | 2 of 8 |
| S2 geometric + NS2 | 6 (r1–r6) | **−23 %** (−43 to −5 %) | −24 % | 1 of 6 | **6 of 6** | 6 of 6 |
| S3 INDI + NS2 | 7 (r1–r7) | **+21 %** (+15 to +31 %) | +23 % | 0 of 7 | **6 of 7** | 5 of 7 |

*Predicted = 3-D RMS of the new gain set in the simulator, stored by the desk step before the flight (`preview.mean_rms_cm.new` in `report.json` of the round before, equal to the line in `PREVIEW.txt`; mean of the 5 scenarios, 2 noise seeds). Flown = mean of the 5 scenario RMS values of that round (same averaging). Level error = predicted / flown − 1. Direction confirmed = the prediction said the new set is better than the best flown set (true in every round) and the flown round was better than the flown round of that best set, in RMS or in cost. No prediction is missing.*

![predicted against flown per round](assets/DRAFT_autotuning_results/predicted_vs_flown.png)

- **Level:** S0 and S2 fly worse than predicted, S3 better. The error moves over the rounds: S0 from −45 % (r3) to +15 % (r7), S2 from −5 % (r1) to −43 % (r6). S3 stays between +15 and +31 %.
- **S1:** 5 of 8 rounds are within ±12 %. The 3 outliers (r4 +86 %, r7 +92 %, r8 +39 %) come from the A1 hold alone: predicted 12.1 / 12.7 / 7.0 cm, flown 3.0 / 2.0 / 1.8 cm; without A1 their error is +19 / −1 / −6 %. There the simulator also puts the best flown set too high (5.51 / 6.33 / 4.19 cm). Their desk steps are the 3 with the lowest A1 flight voltage (3.30 / 3.33 / 3.30 V; all others ≥ 3.36 V). The reason inside the simulator: not found in the stored files.
- **Direction:** the preview does not require an improvement (it only stops a set that crashes, tilts too far or hits the floor in the simulator), but the tuning step lowers the cost in the simulator, so every prediction was "better". The flights confirmed it for the geometric controllers (S0 6 of 7, S2 6 of 6) and for S3 until it went flat (6 of 7 in RMS, 5 of 7 in cost). For S1 only rounds 1 and 2 (2 of 8): the predicted gains (median −14 %) are smaller than the repeat spread.
- **FBL:** 1 valid prediction so far (S4 r3: 3.96 cm predicted, 6.76 cm flown as the mean of the 5 scenario values, −41 %); the earlier FBL previews are excluded (simulator ran the wrong variant, fixed).

## 5. FBL: three variants and the paper
| | A1 | A8 | A4 | A1, A8, A4 together | step to this variant | paper, same step | best round so far (5 scenarios) |
|---|---|---|---|---|---|---|---|
| S4 Nominal-FBL | 3.32 | 6.06 | 10.53 | **7.27 cm** |  |  | 7.25 cm (r3 of 0–3) |
| S5 ROM-FBL, pre-refit | 3.36 | 4.86 | 8.91 | **6.17 cm** | −15 % against S4 | −24 % RMSE (p. 12) | 7.81 cm (r2 of 0–2) |
| S6 Learned-FBL, pre-refit | 3.70 | 5.38 | 9.59 | **6.70 cm** | +9 % against S5 | −29 % RMSE (p. 12) | 7.96 cm (r2 of 0–2) |

*Round 0: the three variants with the same gains (preset 1) and C_D 0.55, real 3-D RMS in cm on the three two-drone scenarios, n = 1 flight per cell. Paper: Hsieh et al., Sec. 5.2, p. 12, 60 runs at 0.4 m and 0.3 m separation, each case flown 5 times.*

![FBL variants at round 0 and the step between them, ours against the paper](assets/DRAFT_autotuning_results/fbl_variants.png)

- **Ours so far:** ROM −15 % against Nominal, Learned +9 % against ROM (worse); the paper reports −24 % and a further −29 %. With n = 1 and a single-flight repeat spread of 21 %, neither of our two steps is a measured difference.
- **Restart:** S5 and S6 restart from round 0 with C_D 0.50 (refit on our flights) and, for S6, the retrained network. All S5 / S6 rounds above are pre-refit. S4 continues (round 4 next). No flight of the restart exists yet.

---

- **Limits:** n = 1 flight per scenario and round, so a difference between two rounds is not a measured difference unless it is large. The repeat spread (10 % and 21 %) comes from 2 pairs of single geometric flights (S0, A4); it is not measured for INDI or FBL. Round 0 of S0 used the second attempt in A1 and A4. All table values are the pipeline's; recomputed here from the uSD files for all 210 flights: largest difference 1.1 % in RMS and 1.9 % in cost for one flight (S2 r6 FIG8), 0.5 % in cost for a round.

## Questions:
- S1 and S3 are flat since round 2 and round 5: stop their tuning at the keep-best set, or fly all 10 rounds for every strategy?
- Which result goes into the comparison: keep-best over all rounds, or over the protocol rounds 0–5 (S0: 4.19 against 6.31 cm)?
- One flight per scenario and round: how many repeats of the final gain sets are needed before the comparative study?
- FBL against the paper: is the comparison on A1 / A8 / A4 enough, or should we fly the paper's cases (0.4 m and 0.3 m separation, 5 repeats)?

## Next Steps:
- Flash the image with the retrained network; fly round 0 of S5 and S6 (restart) and round 4 of S4
- Continue S0–S3 up to round 9 (next: S0 r8, S1 r9, S2 r7, S3 r8)
- Compare S4 → S5 → S6 with the paper again after the restart rounds
- Freeze the final gain sets, then start the comparative study
