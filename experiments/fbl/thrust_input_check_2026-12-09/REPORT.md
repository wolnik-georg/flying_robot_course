# Thrust input for the C_D fit and the FBL net: rotor-speed force (A), commanded thrust (B), bias-corrected (C) — desk test 2026-12-09
Desk only, read-only on lab logs; nothing applied, no image, no weights exported (the trained `.pth` files in `runA/B/C` are test outputs, untracked). Scripts: `step1.py`, `step1b.py`, `scales.py`, `step2.py`, `step3.py`, `tables.py`, `tcommon.py`; numbers: `step1.json`, `step1b.json`, `scales.json`, `run{A,B,C}/results.json`, `step3.json`, `step3_flown.json`.
Rules as ordered (refit_2026-12-06 pipeline, GRID/argmin of refit_pkg.py, hidden_f 4, 1500 it, lr 1e-2, seeds 0-4, pick = lowest validation loss; train base r0-1, validation base r2, test base r3-4 + rom_cd050 + both_cd050_nnr01, A1/A8/A4). Only the thrust input changes. Input C rule (fixed before training): the better of A/B = smaller mean |bias| (A: 0.273 vs B: 0.313 m/s^2) -> rotor-speed force x one scale per flight (1.024 ... 1.033, mean 1.029; A1: mean of the same variant/round's A8 and A4).
Check: input A rebuilt rows = refit rows (max diff 0.0); **A reproduces the refit: C_D 0.500, pick seed 3, validation loss 1.1404e-06 (identical).**

## Step 1. Bias per input, rows with no drone above (t > 2 s, z > 0.15 m); a_imu_z - T/m, world-z label as in the retrain, m/s^2; mean over base r0-4 + rom_cd050 + both_cd050_nnr01 (9 flights per scenario; per-flight table in `step1.json`)
| scenario | mean T rpm / cmd (N) | bias with rpm thrust | bias with command | flight voltage |
|---|---|---|---|---|
| A8 outside zone | 0.406 / 0.404 | +0.272 | +0.313 | 3.46-3.75 V |
| A4 outside zone | 0.407 / 0.405 | +0.275 | +0.313 | 3.46-3.75 V |
| solo CIRCLE | 0.402 / 0.400 | +0.338 | +0.375 | 3.5-3.9 V |
| solo FIG8 | 0.403 / 0.401 | +0.338 | +0.374 | 3.5-3.9 V |
| all 36 flights | | +0.306 (std 0.039, 0.230 .. 0.374) | +0.344 (std 0.041, 0.260 .. 0.433) | corr with voltage: rpm 0.27, cmd 0.38 |
Weight at 0.0427 kg = 0.419 N; hover thrust: rpm 0.407 N (2.8 % under), command 0.404 N (3.6 % under). The bias exists with both inputs and is larger with the command.
| check | result |
|---|---|
| (i) weighed mass of cf5 with decks + battery in the repo | **not found** (only `docs/fbl/ROBUSTNESS_2026-10-21.md`: command / weight 1.023 at hover, bottom drone, geometric controller, m 0.0427) |
| (ii) accelerometer z at rest | 1.0000 g (0.9997 .. 1.0004; std 0.0015 g), only 2 flights (base r2 CIRCLE, +1) have rows after landing with motors stopped; the logs start in the air, not on the ground. Bias 0.27 m/s^2 = 0.028 g would show as 1.028 g -> **not an accelerometer offset (at 1 g)** |
| (iii) scale or offset | thrust level varies only +-0.27 m/s^2 (std) around hover in these flights: within-flight slope of acc_z on T/m, median 0.92 (rpm), 0.83 (command), attenuated by noise in T -> cannot separate scale from constant; the bias does not change between A8, A4 and solo flights (0.27-0.34) |
**Verdict: a thrust-model/mass bias of the model T/m at hover level (about 2.8 %), not an accelerometer offset; scale error, mass error (41.5 g instead of 42.7 g gives the same number) and thrust-map error are NOT separable** with these logs.

## Step 2. Fit per input
| input | C_D (train r0-1) | C_D all 15 base flights | C_D leave-one-flight-out | picked seed | val loss ROM alone | val loss ROM + net (gain) |
|---|---|---|---|---|---|---|
| A rotor-speed (flown) | **0.500** | 0.500 | 0.475, 0.500 | 3 | 1.404e-06 | 1.140e-06 (-18.8 %) |
| B command (authors) | **0.425** | 0.425 | 0.425 | 3 | 1.766e-06 | 1.396e-06 (-21.0 %) |
| C bias-corrected | **0.550** | 0.550 | 0.550 | 2 | 1.382e-06 | 1.222e-06 (-11.6 %) |
(C_D grid minima are inside the grid for all three; validation losses are not comparable across inputs, the thrust input enters the model.)

## Step 3. Common score (label = bias-corrected z residual of input C; rows t > 2 s; m/s^2; RMSE / mean error (prediction - label); test sets pooled over base r3-4, rom_cd050, both_cd050_nnr01 flights separately below)
Pooled over the three test sets per scenario (RMS / mean weighted by rows, recomputed from `step3.json`; per set in `step3.json`):
| scenario (rows in zone) | ROM alone A / B / C | ROM + net A / B / C | net output in zone A / B / C | net output with no drone above A / B / C |
|---|---|---|---|---|
| A8 (zone 3540) | 0.273/+0.08, 0.336/+0.15, 0.263/+0.04 | 0.404/+0.32, 0.530/+0.47, 0.260/+0.04 | +0.23, +0.32, -0.00 | +0.12, +0.31, +0.10 |
| A4 (zone 3191) | 0.368/+0.14, 0.564/+0.31, 0.285/+0.02 | 0.401/+0.27, 0.625/+0.51, 0.284/-0.03 | +0.13, +0.19, -0.05 | +0.04, +0.27, +0.06 |
| A1 (zone 8584) | 0.513/+0.41, 0.871/+0.81, 0.333/+0.14 | 0.544/+0.45, 0.910/+0.86, 0.321/+0.12 | +0.04, +0.05, -0.03 | no rows |
Per test set (RMSE / mean error, ROM alone -> ROM + net):
| set, scenario | A | B | C |
|---|---|---|---|
| base r3-4 A8 | 0.278/+0.10 -> 0.416/+0.32 | 0.326/+0.16 -> 0.535/+0.47 | 0.278/+0.06 -> 0.272/+0.05 |
| base r3-4 A4 | 0.322/+0.13 -> 0.358/+0.25 | 0.499/+0.29 -> 0.564/+0.48 | 0.252/+0.02 -> 0.250/-0.04 |
| rom_cd050 A8 | 0.286/+0.05 -> 0.394/+0.29 | 0.348/+0.11 -> 0.515/+0.44 | 0.277/+0.00 -> 0.277/+0.01 |
| both_cd050_nnr01 A8 | 0.254/+0.11 -> 0.402/+0.34 | 0.334/+0.17 -> 0.539/+0.49 | 0.230/+0.07 -> 0.229/+0.06 |
Facts: (1) on the bias-corrected label the flown net (A) makes the z residual WORSE than its own ROM (A8 RMSE 0.273 -> 0.404 pooled, mean error +0.08 -> +0.32); the same for B. (2) The net of C, trained on the correct thrust input, gives no gain: RMSE change -4 % ... 0 % pooled (A8 0.263 -> 0.260, A4 0.285 -> 0.284, A1 0.333 -> 0.321) and its zone output is ~0 (-0.05 ... +0.01), i.e. there is no downwash left for it to learn beyond the ROM. Its output with no drone above is +0.06 ... +0.10 (not 0). (3) ROM alone on the common label: C_D 0.55 (C) has the smallest RMSE and mean error everywhere (A8 +0.04, A4 +0.02); 0.50 (A) +0.08 / +0.14; 0.425 (B) +0.15 / +0.31 (A1, C / A / B: +0.14 / +0.41 / +0.81). Note: the common label is the label of input C, so the score favours C by construction; the label-free one-step losses (table step 2) agree for the ROM alone on A vs C (1.40 vs 1.38e-06) and put B worst (1.77e-06). Seed spread of the score: not run (only the picked nets are scored; validation loss spread across seeds 0.1-2 %).

Expected mean height shift rom -> both in the zone through the round's z loop (`step3.py`; calibration: flown net with input A gives A8 -0.59 / -0.54 cm, the 2026-12-08 replay model gave -0.63 / -0.57), cm; "net + C_D" = net and the C_D change against the flown ROM 0.50:
| flights | measured | net A (C_D 0.50) | net B (C_D 0.425) | net C (C_D 0.55) |
|---|---|---|---|---|
| A8 r0 | -1.24 | -0.59 | -0.38 (net only 0.00, C_D only -0.39) | +0.85 (net only +0.59, C_D only +0.26) |
| A8 r1 | -0.52 | -0.54 | -0.36 | +0.75 (net only +0.51, C_D only +0.24) |
| A4 r0 | +0.53 | -0.03 | -0.11 | +0.27 |
| A4 r1 | +0.38 | +0.05 | -0.16 | +0.41 |
ROM alone, what each C_D predicts for the mean zone height error of the rom_cd050 flights (measured + response of the loop to ROM(0.50) - ROM(C_D'); assumes the measured error belongs to the flown ROM 0.50), cm:
| flights | measured (C_D 0.50) | C_D 0.425 (B) | C_D 0.55 (C) |
|---|---|---|---|
| A8 r0 / r1 | +0.13 / -0.08 | -0.27 / -0.47 | +0.40 / +0.17 |
| A4 r0 / r1 | -0.80 / -1.19 | -1.23 / -1.45 | -0.51 / -1.01 |
| A1 r0 / r1 | +0.08 / +0.01 | +0.08 / +0.01 | +0.07 / +0.00 |
Facts: the heights do NOT decide C_D: all predictions are within 0.4 cm of the measurement, flight-to-flight spread of the same variant is 0.22 (A8) / 0.39 cm (A4). The net C's predicted A8 shift (+0.5 ... +0.6 cm) comes from its +0.10 output outside the zone against ~0 inside (the integrator trims the outside offset); the measured shift (-0.5 ... -1.2) belongs to the flown net A.

## Step 4. Decision sheet (proposal, nothing applied)
| input | C_D | net better than ROM on the common score | net output with no drone above | what would have to restart |
|---|---|---|---|---|
| A (flown, 10-22 choice) | 0.50 | NO: worse (A8 RMSE +0.13, mean error +0.24 m/s^2) | +0.12 (A8), +0.04 (A4) | nothing (as flown) |
| B (command, authors) | 0.425 | NO: worse (A8 +0.19, A4 +0.06 RMSE); ROM alone worst of the three | +0.31 (A8), +0.27 (A4) | rom and both (C_D) + image for both |
| C (rpm x per-flight scale) | 0.55 | NO gain: -4 % ... 0 % RMSE (A1 -4 %, A8 / A4 -1 % ... 0; seed spread of this score not run); zone output ~0 | +0.10 (A8), +0.06 (A4) | rom and both (C_D) + image for both |
Costs:
| option | what it changes | restart |
|---|---|---|
| keep everything | rom ROM 0.50 + both net A as flown; both sags ~0.6 cm in the A8 zone (net = thrust bias offset) | nothing; rom_cd050 continues, both_cd050_nnr01 continues |
| new net only, C_D 0.50 | not tested here (a net with input C at C_D 0.50 was not run); the net of C (at 0.55) adds nothing | new image, both restarts from round 0, rom continues |
| new C_D 0.55 (input C) | ROM mean error vs the corrected label 0.04 / 0.02 instead of 0.08 / 0.14 (A8 / A4), heights change <= 0.4 cm (below flight spread) | rom and both restart from round 0 (the C_D enters the law through `cd` in the yaml: no image for rom; both needs the C net or net off = both equals rom) |
Recommendation: **keep everything as flown** (no restart), and report the net as what it is: with the correct thrust (C) a retrained net learns nothing beyond the ROM (zone output ~0, no RMSE gain), and the flown net's +0.23 m/s^2 is the ~2.8 % thrust-model bias; the measured cost is -0.5 ... -1.2 cm mean sag in A8 against heights of 1-2.5 cm RMS. The only change with a measured basis is C_D 0.55 (input C) for the ROM, worth 0.1 m/s^2 mean error (<= 0.4 cm predicted height), which does not justify restarting two variants with 2 and 1 finished rounds; if the thesis needs the corrected thrust input, choose the "new C_D 0.55" row and accept that `both` then has no net effect.
Unknown / not found: the true cause of the 2.8 % (mass, thrust scale or thrust map); a weighed mass of cf5; accelerometer at rest in more than 2 flights; a net with input C at C_D 0.50 or A at 0.55; seed spread of the common score; the sign and size of the flown net's effect in the real downwash (the label cannot separate it from the bias); the per-flight scale for A1 is borrowed from A8/A4 of the same round.
