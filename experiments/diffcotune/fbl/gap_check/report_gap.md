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
