# Meeting Document — DRAFT (auto-tuning results)

Deadline: 26 Feb 2027, 12 weeks left

## Overview
- **S0–S3, 3-D RMS:** tuning lowered it for all four: S0 10.53 → **4.19 cm**, S1 3.29 → **2.27 cm**, S2 9.92 → **4.76 cm**, S3 3.48 → **2.20 cm**.
- **S0–S3, cost (position + attitude):** S0 39.1 → **3.4**, S1 3.4 → **1.9**, S2 44.9 → **8.4**, S3 5.4 → **1.9** (in 10⁻³).
- **Trend:** S0 and S2 still improve every round. S1 and S3 are flat since round 2 and round 5.

**Notation**
- **Round:** 5 real flights with one gain set, then the next set is computed. Round 0 = default gains. 10 rounds (0–9) are planned.
- **Scenarios:** A1 stack (hold), A8 swap, A4 offset (line beside the stack), each with 2 drones; CIRCLE and FIG8 solo.
- **3-D RMS:** position error of the bottom drone against the setpoint, over the 5 flights of a round, in cm.
- **Cost:** what the tuning minimises = position part + attitude part, in 10⁻³. **Keep-best** = the flown round with the lowest cost (bold in tables, star in plots).
- **Position part:** mean squared 3-D position error, in m² (the 3-D RMS is its square root).
- **Attitude part:** mean of 1 − cos θ, θ = angle between flown and reference attitude. For small errors 1 − cos θ ≈ θ²/2, so it is the squared error for rotations; standard form, smooth, no jump at ±180°.
- **Prediction error:** (predicted − flown) / flown = predicted / flown − 1, in %. The flight is the reference; negative = the prediction was lower than the flight (too optimistic).

---

## 1. Predicted vs flown per round
Does the real flight follow what was predicted for each new gain set, in RMS and in cost?

| | RMS, default → best | cost, default → best | RMS prediction error, median (range) | cost prediction error, median (range) | improvement confirmed | predicted for the next round |
|---|---|---|---|---|---|---|
| S0 geometric | 10.53 → **4.19 cm** (r7) | 39.1 → **3.4** | −22 % (−45 to +15) | −65 % (−89 to −14) | 6 of 7 rounds | r8: 3.27 cm, cost 1.1 |
| S1 INDI | 3.29 → **2.27 cm** (r2) | 3.4 → **1.9** | +9 % (−2 to +92) | −42 % (−49 to −21) | 2 of 8 rounds | r9: 2.35 cm, cost 1.0 |
| S2 geometric + NS2 | 9.92 → **4.76 cm** (r6) | 44.9 → **8.4** | −23 % (−43 to −5) | −86 % (−90 to −26) | 6 of 6 rounds | r7: 2.50 cm, cost 0.9 |
| S3 INDI + NS2 | 3.48 → **2.20 cm** (r5) | 5.4 → **1.9** | +21 % (+15 to +31) | −32 % (−52 to −19) | 6 of 7 rounds | r8: 2.31 cm, cost 1.0 |

*Prediction error = predicted / flown − 1.*

![predicted against flown per round, RMS and cost, S0 to S3](assets/DRAFT_autotuning_results/predicted_vs_flown.png)

- **RMS:** S0 and S2 fly worse than predicted (median −22 % and −23 %), S3 better (+21 %).
- **Cost:** the predicted cost is below the flown cost in every round, for all four (median S0 −65 %, S1 −42 %, S2 −86 %, S3 −32 %).
- **S1:** 5 of 8 RMS predictions are within ±12 %. The 3 outliers (r4, r7, r8) come from the A1 stack alone (predicted 12.1 / 12.7 / 7.0 cm, flown 3.0 / 2.0 / 1.8 cm).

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

- **Limits:** one flight per scenario and round. Two repeated flight pairs (S0, A4 offset) differed by 10 % and 21 % in RMS, so smaller changes between rounds cannot be told from flight-to-flight scatter. All flown values were recomputed from the uSD logs (largest difference to the tuning pipeline: 1.1 % in RMS, 1.9 % in cost).

## Next Steps:
- S0–S3 up to round 9 (next: S0 r8, S1 r9, S2 r7, S3 r8)
- Freeze the final gain sets, then start the comparative study
