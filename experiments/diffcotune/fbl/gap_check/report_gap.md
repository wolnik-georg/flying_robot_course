# FBL sim-vs-real gap check (2026-12-06, desk only, read-only on the lab tree / kd81 / rounds_kd)
Script `gap_replay.py` (one unit at a time, `fblgap1` test 338 MB peak, `fblgap2` all groups, MemoryMax 5G, nice 19, 1 process), tables `gap_tables.txt` (`gap_table.py`), raw `gap_<group>.json`.
Real = the round's own ingest (`lab_fbl/usd_ingest`, model frame): every real 3-D value equals the round report exactly. Sim = frozen KD plant (psi 0, the flight's logged voltage), flown gains, 3 seeds; "fit-beta" = the same plant with the round's fitted beta (the plant the preview uses).

## STOP: bug found (not fixed)
**FBL frsim flights run through `F4_SIM` always fly the variant `both`.** `fbl_round_env.sh` sets `F4_SIM=$HOME/Desktop/frc_desk_audit/simulator` (default) and puts it first on `PYTHONPATH`; `round.py` imports frsim from it. That package is the frozen freeze copy: its `frsim/controllers.py` (sha `10dbb6b2…`) has **no** `FRSIM_FBL_VARIANT` lines (they exist only in the FBL checkout's `simulator/frsim/controllers.py:132-137`, sha `5579814e…`) and always sets `nn_en = 1` / the firmware default `dw_en`. The comment in `fbl_round_env.sh:4` says the package "must contain … the FRSIM_FBL_VARIANT lines" — the default does not.
Evidence: in this replay `FBLbase`, `FBLrom` and `FBLboth` give **bit-identical** sim results for the same gains (e.g. A1 2.89 / 3.24 / 2.98 cm, CIRCLE 7.55 / 8.02 / 8.23 cm in all three), although the variant changes the FBL output in A1 / A4 / A8 (F5 eq_check with the FBL checkout's frsim: rom / base differ from both).
Affected: every frsim FBL flight of the running tuning for **base and rom**: the safety preview (its verdict and the predicted numbers, e.g. "best flown set 5.32 cm" of FBLbase round 1 is a `both` simulation of the base gains) and nothing else. **Not affected:** the tuning model itself (`fbl_model_r33`, beta fit and gain step read `DIFFCOTUNE_FBL_VARIANT`), the real flights, the `both` variant, S0-S3.
Also: for FBL the frsim `cmd_trace` columns thrustSi / torque are not filled (FBL uses the legacy output form), so the Q2b controller-output comparison is real-only for FBL (the sim columns in `gap_tables.txt` are n/a for FBL).

## Q1 gap per scenario (3-D RMS cm; sim = mean of 3 seeds; full table with z / attitude in gap_tables.txt)
| scenario | FBL base real / sim | FBL rom real / sim | FBL both real / sim | S1 r2 real / sim | S3 r6 real / sim |
|---|---|---|---|---|---|
| A1 | 3.32 / 3.03 (fit-beta 1.61) | 3.36 / 3.03 | 3.70 / 3.03 | 2.32 / 1.35 | 2.43 / 3.46 |
| A8 | 6.06 / 3.62 | 4.86 / 3.62 | 5.38 / 3.62 | 2.33 / 2.86 | 1.86 / 2.37 |
| A4 | 10.53 / 9.32 (fit-beta 6.35) | 8.91 / 9.32 | 9.59 / 9.32 | 1.91 / 1.91 | 1.76 / 2.37 |
| CIRCLE | 12.35 / 7.93 (-36 %) | 12.33 / 7.93 | 12.39 / 7.93 | 2.62 / 2.93 (+12 %) | 2.42 / 2.58 (+7 %) |
| FIG8 | 10.82 / 7.07 (-35 %) | 10.97 / 7.07 | 11.79 / 7.07 | 2.12 / 3.00 (+42 %) | 2.03 / 2.70 (+33 %) |
(FBL sim columns are all variant `both` because of the bug.)

## Q3 hover vs moving, Q2 controller / rates (from gap_tables.txt)
- **Solo moving scenarios (CIRCLE, FIG8, no downwash): FBL real is 35-40 % worse than sim for all three variants, constant over the flight** (1-s bins CIRCLE: real 10-15 cm every second, sim 5-9 cm), while S1 / S3 on the same scenarios, same drone, same frozen plant are within -10 … +42 % with the sim *worse* than real. A plant / physics cause shared with S0-S3 does not explain the FBL solo gap (the plant reproduces S1/S3 there).
- **A1 hover:** FBL attitude real 2.2-5.0 deg against 0.58 deg sim, gyro xy 28-36 against 3.1 deg/s (S1: 58 against 25 deg/s): the known missing A1 disturbance (freeze `known_limits`), larger for FBL. Position is close (3.3-3.7 against 3.0 cm) at psi 0; the round's fitted beta of base (downwash x0.78, plume x0.64) halves the predicted A1 / A4 error (1.6 / 6.4 cm) and is part of why the base preview was optimistic.
- **Controller outputs (real, CIRCLE/FIG8):** FBL thrust command 0.402 N, std 0.0025-0.0029 N; S1 / S3 real 0.345 N, std 0.007; torque std FBL 0.45-0.7 mN m vs S 0.7-0.96. FBL is smoother and stiffer in the real logs, not noisier; the sim FBL output could not be compared (cmd_trace not filled for FBL).

## Most likely cause (with the data available)
1. Preview numbers of base / rom: the variant bug above (frsim flies `both`) plus the fitted beta of the round (A1 / A4). 
2. The solo CIRCLE / FIG8 gap (-35 … -40 %, all variants, constant in time, S1/S3 not affected): FBL-specific, i.e. (b) the simulator's FBL path (controller model / FBL estimator path `FRSIM_FBL_EKF` / setpoint feed-forward) against the flown firmware, not the shared plant. Not separated further: the sim FBL controller outputs are not recorded, so a same-input comparison needs a cmd trace for the legacy FBL output (not done, STOP).
3. A1 / A8 (two-drone): the missing A1 disturbance (known limit, all controllers), larger for FBL in attitude.

---
# Addendum 2026-12-06 (after the fix b3b88c51)
`fbl_round_env.sh`: `F4_SIM` default = `~/Desktop/flying_robot_course_fbl/simulator` (the 28 freeze files byte-identical to 405091a6 except `controllers.py`: `import os` + 4 variant lines), `FBL_KD_FILE` default = `frc_desk_s1gap/.../KD_frsim_overrides.json` (sha 9b193a74…, same file content). Proof (`variant_proof.py`, A1, preset 1, seed 0, 3.43 V): with the new default base 0.537 / rom 3.158 / both 2.886 cm (three different traces); with the old default all three 2.886 cm, trace sha 89439958… = the new `both` (unchanged). `kdFBLbase2q` was stopped from outside at 14:37:58 while still waiting, i.e. no base round 2 ran with the old env.

## Q1 rows with the correct variant (3-D RMS cm, real / frozen KD sim mean of 3 seeds; fit-beta = plant of the round's fitted beta) — `gap_FBL*_fix.json`
| scenario | base real | base sim | base fit-beta | rom real | rom sim | rom fit-beta | both real | both sim |
|---|---|---|---|---|---|---|---|---|
| A1 | 3.32 | **0.59** | 0.62 | 3.36 | 3.25 | 3.39 | 3.70 | 3.03 |
| A8 | 6.06 | 4.35 | 3.71 | 4.86 | 3.39 | 3.33 | 5.38 | 3.62 |
| A4 | 10.53 | 10.91 | 6.64 | 8.91 | 8.87 | 7.17 | 9.59 | 9.32 |
| CIRCLE | 12.35 | 7.93 | 7.94 | 12.33 | 7.93 | 7.93 | 12.39 | 7.93 |
| FIG8 | 10.82 | 7.07 | 7.10 | 10.97 | 7.07 | 7.07 | 11.79 | 7.07 |
- CIRCLE / FIG8 are unchanged by the fix (solo: no peer, the variant switches only the downwash residual; the 35-40 % solo gap stays).
- Base A1: the sim is far too calm (0.59 against 3.32 cm); with ROM on (rom / both) the sim A1 is 3.0-3.3 cm, close to real. In the sim the ROM residual makes A1 worse than no residual; on the drone base and rom are equal (3.32 / 3.36).
- A4 base: frozen KD sim equals real (10.9 / 10.5); the round's fitted beta (downwash x0.78, plume x0.64) lowers it to 6.6: the base preview's A4 optimism comes from the fit, not from the frozen plant.

## Correct-variant preview of the flown sets (information only; same plant / seeds as the round's preview) — `previewfix_*.json`
| set | scen | preview printed (flew `both`) | preview, correct variant | real flown |
|---|---|---|---|---|
| base r1 | A1 / A8 / CIRCLE / FIG8 / A4 | 0.9-1.3 / 3.0-3.2 / 7.0-7.2 / 6.8-6.9 / 5.7-5.8 | 0.65-1.33 / 3.46-3.62 / 7.02-7.23 / 6.78-6.93 / 6.07-6.18 | 4.20 / 6.72 / 11.24 / 11.51 / 9.52 |
| base r2 | same | 0.8-1.4 / 2.7-3.0 / 6.5-6.7 / 6.3-6.5 / 3.8-4.1 | 0.73-1.54 / 3.12-3.31 / 6.51-6.70 / 6.34-6.50 / 3.63-4.11 | 3.09 / 5.71 / 10.43 / 9.94 / 8.17 |
| rom r1 | same | 1.6-2.0 / 3.2-3.4 / 7.0-7.2 / 6.7-6.9 / 6.9-7.4 | 1.83-2.04 / 3.00-3.15 / 7.01-7.23 / 6.74-6.90 / 6.51-6.99 | 3.48 / 5.62 / 11.72 / 11.02 / 9.22 |
The variant bug changed the preview numbers only by about ±0.5 cm per scenario (two-drone scenarios); the preview optimism (real / preview 1.6-3x) is the solo gap (CIRCLE / FIG8, ~ +60 %), the fitted beta (A4) and the too calm A1 hover, not the variant bug.

## Solo gap (CIRCLE / FIG8): plan only (no change to the frozen simulator), STOP after this
Goal: decide between (b1) the FBL law / parameters in frsim differ from the firmware, (b2) the law's INPUTS differ (estimator path, setpoint feed-forward, timing / delay), (b3) the plant response to the same commands differs for FBL.
1. **Offline FBL law from the logged inputs (host build, no frsim change).** The host `_cffirmware` bindings of the FBL checkout (`simulator/_build/crazyflie-firmware/build`, the same C files as `fbl_v2b`) expose `controllerOmarIndi`; configure them with `frsim.controllers.configure` (preset 1 + the variant switches, read only), then call the controller once per logged 2 ms row with the logged state estimate (x, y, z, vx, vy, vz, est_q, gyro), the logged setpoint (ctrltarget x/v/a) and a 2 ms step (the host `usecTimestamp` steps 2000 µs per call). Compare the recomputed thrust / torque / desired attitude with the logged `omar_thrust_si`, `omar_tau_x/y`, `omar_rpyd_*`. Match → law and parameters on the drone = host build (rules out b1); mismatch → which term (thrust vs torque, z vs xy) and when. Script in `gap_check/`, read-only on logs, CPU, < 1 GB.
2. **Same harness on the sim side**: run frsim with `record_state=True, record_every=1` (existing options; the episode's `est_trace` holds what the controller read under `ekf_on`) and push the sim's controller inputs through the same offline call → sim outputs on the same footing as the real ones (frsim's own `cmd_trace` is not filled for FBL). Then compare real vs sim *inputs* (estimate lag vs mocap, setpoint acc/jerk, yaw) and *outputs* per second.
3. **Data-only checks first (cheap, no harness):** decompose the CIRCLE / FIG8 error into along-track (lag) and cross-track / radial (gain) parts, real vs sim; time delay between position and setpoint by cross-correlation (real vs sim); thrust mean ratio (real FBL 0.402 N, S1 0.345 N, sim S 0.387 N) to check a thrust-scale mismatch that only FBL (model-based thrust) would feel.
4. Decision table: (1) mismatch → b1 (simulator FBL model, report as bug); (1) match + (2) inputs differ → b2 (which input); (1) and (2) match but positions differ → b3 (plant response to FBL commands, e.g. thrust / torque scaling).

---
# Solo gap, steps 1-2 (2026-12-06; desk only, no frsim change)
## Step 1: error split, tracking delay, thrust level (`solo_split.py`, `split_<group>.json`, `split_run.log`; sim = frozen KD, FBL checkout frsim, 3 seeds)
| group | scen | 3-D real / sim | along-track real / sim | cross-track real / sim | vertical real / sim | mean along-track real (cm, - = behind) | delay real / sim (ms) | horiz. RMS after delay real / sim |
|---|---|---|---|---|---|---|---|---|
| FBL base | CIRCLE | 12.35 / 7.93 | 11.30 / 7.37 | 4.76 / 2.64 | 1.27 / 1.24 | -11.1 | 178 / 116 | 6.29 / 3.66 |
| FBL base | FIG8 | 10.82 / 7.07 | 8.71 / 5.60 | 6.04 / 4.25 | 2.14 / 0.75 | -7.4 | 144 / 88 | 7.33 / 5.12 |
| FBL rom | CIRCLE | 12.33 / 7.93 | 10.91 / 7.37 | 5.39 / 2.64 | 1.88 / 1.24 | -10.6 | 170 / 116 | 6.90 / 3.66 |
| FBL rom | FIG8 | 10.97 / 7.07 | 8.75 / 5.60 | 6.30 / 4.25 | 2.02 / 0.75 | -7.2 | 142 / 88 | 7.63 / 5.12 |
| FBL both | CIRCLE | 12.39 / 7.93 | 11.33 / 7.37 | 4.73 / 2.64 | 1.55 / 1.24 | -11.1 | 180 / 116 | 6.11 / 3.66 |
| FBL both | FIG8 | 11.79 / 7.07 | 9.24 / 5.60 | 6.89 / 4.25 | 2.47 / 0.75 | -7.3 | 146 / 88 | 8.56 / 5.12 |
| S1 r2 | CIRCLE | 2.62 / 2.94 | 0.84 / 1.10 | 2.25 / 2.18 | 1.05 / 1.50 | +0.2 | 0 / 12 | 2.40 / 2.32 |
| S1 r2 | FIG8 | 2.12 / 3.01 | 1.13 / 2.04 | 1.49 / 1.66 | 0.98 / 1.37 | -0.1 | 6 / 29 | 1.85 / 2.08 |
| S3 r6 | CIRCLE | 2.42 / 2.58 | 0.72 / 1.07 | 1.98 / 1.81 | 1.19 / 1.43 | -0.2 | 4 / 13 | 2.10 / 1.93 |
| S3 r6 | FIG8 | 2.03 / 2.70 | 1.02 / 1.87 | 1.07 / 1.38 | 1.39 / 1.33 | -0.3 | 8 / 27 | 1.42 / 1.73 |
- **The FBL solo error is mainly a lag behind the setpoint (along-track), on the drone and in the sim, and the drone's lag is ~55-60 ms longer** (142-180 ms against 88-116 ms). S1 / S3 track without lag (0-8 ms real), the sim gives them 12-29 ms. After removing the best delay FBL is still ~1.7x worse real than sim (cross-track and the rest).
- **Thrust level:** rotor speed (DShot rpm, mean of 4 motors) is the same for all controllers in these scenarios, 15 260-15 320 rpm, so the real thrust produced is the same; no thrust-scale mismatch. (FBL's logged thrust command 0.402 N and the higher motor duty 0.56-0.62 against 0.48 for S1/S3 are command-side numbers of the two output paths; `omar_f_rpm` is 0 in these logs.)

## Step 2: FBL law recomputed offline from the logged inputs (`offline_fbl.py`, `offline_fbl.json`, `offline_run.log`)
Host bindings of the FBL checkout (same controller_omar_indi.c / fbl_law.c as the image; firmware runs the branch at 500 Hz = one call per logged 2 ms row), `controllers.configure` (preset 1 + variant + J, inner 1; controller mass 0.0427 = the image's `CONFIG_MODIFIED_CF_MASS=42700`), flown gains, solo; inputs = logged state estimate, attitude, gyro, setpoint position / velocity / acceleration; jerk A = 0, B = derivative of the logged setpoint acceleration. Window 2 s .. end. RMS after removing each signal's mean (the law's integrator state at the start of the log is unknown: the offline integrator starts at 0).
| variant | scen | desired roll / pitch: corr, RMS diff / real std (rad) | torque x / y (jerk B): corr | torque corr with jerk A | thrust: corr, RMS diff / real std (N) |
|---|---|---|---|---|---|
| base | CIRCLE | 0.999 / 1.000, 0.005 / 0.068, 0.003 / 0.105 | 0.94 / 0.91 | 0.93 / 0.88 | 0.71, 0.0029 / 0.0028 |
| base | FIG8 | 0.998 / 0.998, 0.012 / 0.092, 0.006 / 0.077 | 0.95 / 0.90 | 0.92 / 0.88 | 0.75, 0.0052 / 0.0025 |
| rom | CIRCLE | 0.986 / 0.999, 0.010 / 0.047, 0.004 / 0.108 | 0.96 / 0.97 | 0.95 / 0.95 | 0.49, 0.0045 / 0.0028 |
| rom | FIG8 | 0.997 / 1.000, 0.014 / 0.095, 0.002 / 0.076 | 0.96 / 0.94 | 0.93 / 0.91 | 0.70, 0.0043 / 0.0024 |
| both | CIRCLE | 0.997 / 1.000, 0.011 / 0.056, 0.003 / 0.105 | 0.94 / 0.91 | 0.92 / 0.89 | 0.38, 0.0050 / 0.0024 |
| both | FIG8 | 0.997 / 0.999, 0.014 / 0.090, 0.007 / 0.093 | 0.96 / 0.92 | 0.93 / 0.90 | 0.80, 0.0045 / 0.0029 |
- **The law on the drone = the host build (the simulator's FBL code) to the precision of this check:** the desired attitude from the law's acceleration command follows the logged one with correlation 0.986-1.000 and residuals 5-15 % of the signal; the torques of the inner loop 0.90-0.97 (better with the jerk feed-forward B than with jerk 0, so the drone receives a nonzero setpoint jerk, as the sim does). Thrust varies only ~0.0025 N in these flights (close to the noise of the inputs); its mean differs by 0.02 N, like the desired-attitude means (0.1-0.24 rad), i.e. by the integrator state at the start of the log.
- Observation (not followed up): the logged desired roll has a mean of 0.33-0.42 rad in CIRCLE (actual roll mean -0.2 deg): the law's xy acceleration command carries a large constant part (integral) that the rate-only inner path does not turn into tilt.

## Status after steps 1-2
(b1) "the simulator's FBL law differs from the firmware" is not supported: same code, same outputs from the same inputs. The gap is a ~55-60 ms longer tracking lag of the closed FBL loop on the drone, which S1 / S3 do not show: left are (b2) the inputs the law gets on the drone (estimator timing / delay of position and velocity, setpoint timing) and (b3) the plant response to FBL's commands (inner rate loop / motor response) — not separated here (step 3 of the plan, sim-side harness, not started). STOP.
Process note: `fblgap8` (the rerun of step 2, ~300 MB, 20 s) was started at MemAvailable 8 GB, below the 10 GB start rule; nothing else was affected.
