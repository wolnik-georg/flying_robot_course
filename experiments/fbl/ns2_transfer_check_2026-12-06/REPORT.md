# NS2 transfer to the INDI flights and double counting in S3 (2026-12-06; desk only, read-only on rounds_kd; nothing trained or changed)
Scripts `ns2_check.py` (one job `ns2chk1`, started at MemAvailable 23 GB, MemoryMax 5G, nice 19, CPU) -> `ns2_check.json` / `.log`; `tables.py` -> `tables.md` (full tables).

## 1. The flown NS2
| item | value |
|---|---|
| weights | `ns2_v2.npz` = `experiments/analysis/out/ns2_pilot2_2026-10-17/full_bank_c1_complete.npz` (byte-equal weights), sha256 `9450131abb06a7199c78107c08ae9d8e508ca9b297d15960dbcd009871fc2d97`; copies in `flying_drone_stack/tools/residual/weights/` and `simulator/frsim/data/` same sha |
| training (MODEL_CARD.json) | `run_c2_lab_retrain.py`, 73 usable flights: 26 relabelled v1 flights (21 Sep - 1 Oct) + 47 Omar-tree **S0** flights (NS2 collection 16/17 Oct), bottom cf5; label = measured residual (INDI estimate a_imu - a_rpm) |
| inputs / output | neighbour term phi_S(dp, dv) (top minus own position / velocity, gated |dx|, |dy| < 0.2 m, |dvx| < 1.5 m/s) + ground term phi_G(-z, -v), rho -> vertical force (g) / mass 0.0427 -> z acceleration, clamp 8 m/s^2; evaluated every 10 ticks, held; logged as `rnn_pred_z` under every strategy, subtracted from the commanded acceleration only with `rnn.en` 1 (S2, S3), `controller_omar_indi.c:471-480` |
| in image a152c922 | `stack/firmware_app/ns2_weights.c` (generated from ns2_v2.npz, sha string embedded); the 19 297 floats are contiguous in `fbl_v2b_dshot_usd128_candidate.bin` at byte 373 644 |

## 2. Construction (same for S0-S3)
Measured residual z = the firmware's own filtered estimate `omar_a_imu_fz - omar_a_rpm_fz` (2nd-order Butterworth, DShot rpm, mass 0.0427; logged for all four, and it is exactly what INDI applies with the opposite sign in S1 / S3). NS2 = logged `rnn_pred_z`; offline recompute from the logged own / top states (ns2_torch, same weights, gate, clamp, hold) agrees: corr 0.93-1.00 (median 0.96-1.00). All rounds, two-drone A1 / A8 / A4, window 2 s .. end; 'dyn' = each flight's mean removed (the constant thrust-model offset of ~0.5 m/s^2 between the two signals is in every flight). Downwash part = mean inside the mask (top above, |dx|, |dy| < 0.2 m) minus the round's solo CIRCLE / FIG8 mean.

## 3. Transfer (NS2 vs measured residual; median (min..max) over 6-8 flights per cell)
| scen | metric | S0 (NS2 off) | S2 (NS2 on) | S1 (INDI, NS2 off) | S3 (INDI + NS2) |
|---|---|---|---|---|---|
| A8 | R2 dyn | 0.83 (0.80..0.85) | 0.83 (0.78..0.90) | 0.79 (0.77..0.81) | 0.76 (0.69..0.80) |
| A8 | RMSE dyn m/s^2 | 0.18 (0.17..0.20) | 0.18 (0.15..0.19) | 0.21 (0.20..0.23) | 0.24 (0.21..0.25) |
| A8 | NS2 dw / measured dw | 0.79 | 0.75 | 0.79 | 0.67 |
| A1 | R2 dyn | 0.52 (-0.21..0.74) | 0.54 (-0.06..0.69) | 0.26 (-0.06..0.74) | 0.20 (-0.16..0.59) |
| A1 | RMSE dyn | 0.41 (0.29..0.43) | 0.40 (0.34..0.46) | 0.34 (0.30..0.38) | 0.35 (0.32..0.47) |
| A1 | NS2 dw / measured dw | 0.77 | 0.77 | 0.84 | 0.83 |
| A4 | — | passes under the top (closest 1.3 cm) | same | **keeps the cell's 0.125 m offset (closest 12-14 cm): almost no downwash (-0.12 m/s^2), NS2 ~0** | same |
**Transfer: NO clear degradation beyond the flight spread.** A8: S1 / S3 slightly worse (R2 0.76-0.79 vs 0.83, ranges touch), A1: R2 lower but RMSE lower too (the INDI flights hold the column steadier: less residual variation to explain), and NS2 recovers the same share of the downwash magnitude (0.77-0.84 of it in A1, 0.67-0.79 in A8) on INDI and geometric flights. A4 is not comparable (different geometry: the INDI controllers keep the commanded offset, S0 / S2 drift under the top drone).

## 4. Double counting in S3 (downwash part, m/s^2, median over flights; + z error = above the setpoint)
| scen | ctrl | measured dw residual | INDI applies | NS2 applies | total applied / needed | z error in the downwash (cm) |
|---|---|---|---|---|---|---|
| A1 | S0 | -2.33 | - | - | 0 | -8.2 |
| A1 | S2 | -2.27 | - | 1.75 | 0.78 | -4.1 |
| A1 | S1 | -2.90 | 2.90 | - | 1.00 | -0.85 |
| A1 | S3 | -2.90 | 2.90 | 2.40 | **1.83 (1.75..1.88)** | **+1.07 (-1.40..+1.58)** |
| A8 | S0 / S2 / S1 / S3 | -1.26 / -1.24 / -1.23 / -1.25 | - / - / 1.23 / 1.25 | - / 0.93 / - / 0.84 | 0 / 0.74 / 1.00 / **1.67** | -1.4 / -0.8 / -0.6 / -0.6 |
| A4 | S0 / S2 / S1 / S3 | -0.94 / -1.21 / -0.12 / -0.11 | - / - / 0.12 / 0.11 | - / 0.82 / - / 0.00 | 0 / 0.68 / 1.00 / 0.97 | -7.0 / -2.1 / +0.2 / +0.5 |
| FBL (z error in the downwash, cm) | base / rom / both | A1 0.03 / 0.02 / 0.01; A8 -2.7 / +0.5 / -3.1; A4 -4.0 / +0.6 / -0.3 | | | | |
**S3 double-counts:** INDI already applies the full measured residual (by construction, -(a_imu_f - a_rpm_f)), and NS2 adds 0.67-0.83 of it again: 1.7-1.8x the needed compensation in A1 and A8. The effect is visible where the drone sits in the downwash for long: A1, S3 is the only controller above the setpoint (+1.1 cm median; S1 -0.85, S2 -4.1, S0 -8.2 cm); in the short A8 passes the loops absorb it (S3 = S1, -0.6 cm). FBL: ROM (C_D 0.55) puts the bottom drone slightly high (+0.5 / +0.6 cm in A8 / A4) where base sags (-2.7 / -4.0 cm): a mild overcompensation, consistent with the retrain check (C_D 0.50 fits better); 'both' sags in A8 like base (-3.1 cm): the flown net reduces the ROM there.

## 5. Conclusion
NS2 **transfers** to the INDI flights (same share of the downwash recovered, accuracy within or near the geometric-flight spread), but in S3 it **double-counts** with INDI: INDI measures and cancels the same residual, so the sum is 1.7-1.8x the disturbance and the bottom drone flies about 1-2 cm higher than with INDI alone in A1. A retrain on S1 flights would not remove this: the label (a_imu - a_rpm) is the same quantity INDI already cancels; any net that predicts it well adds a second copy. (If a retrain were wanted anyway: data = the S1 tuning flights of rounds_kd (8 rounds x A1 / A8 / A4, ~10 min of two-drone flight), script = the existing `run_c2_lab_retrain.py` with a new manifest, about half a day of desk work plus the LOO check; not recommended for this reason.) The structural fix (e.g. NS2 only where INDI is off, or INDI on the residual left after NS2) is a protocol decision, not proposed here as a change.
STOP (main agent's check).
