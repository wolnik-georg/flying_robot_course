# FBL open items in one go (2026-12-06; desk only, nothing flashed, frozen plant and tuning unchanged)

## PART A — the FBL tracking lag: verdict **INHERENT** (authors' controller structure + the stock rate loop + preset-1 gains); no setup issue found; base flights stay valid
Scripts and results: `experiments/diffcotune/fbl/gap_check/partA/` (`lag_budget.py` / `.json` / `.log`, `ideal_law.py`, `ideal_law.json` / `.log`, `ideal_law_soft.json` / `.log`), step 1-2 tables in `gap_check/report_gap.md`.
1. **Desired-roll offset.** Our position law is the authors' code term by term: `fbl_law.c:position_core` = `learned_fbl_core/simulator_multi_python/Controllers/fbl_control.py:_position_commands` (Eqs. 17-18: acc_cmd = a_ref - Ki int(e) - Kp e - Kv e_v, jerk_cmd = j_ref - Ki e - Kp e_v - Kv (a_est - a_ref)), and `fbl_law_command` = their `compute_fbl_command` (Eq. 15 thrust along the MEASURED body z, Eq. 10 body rate from the jerk only, Eq. 19 torque). The law has no attitude loop: tilt comes only from integrating the jerk-derived rate command; acc_cmd (which carries the xy integral) enters only through its projection on the current body z (thrust magnitude). The logged desired roll (`omar_rpyd`) is a diagnostic built from acc_cmd; its constant part is the position integral (and the integrator state before the log starts) that this structure never turns into tilt. That is the authors' design (thrust + angular-velocity output, paper Sec. 5.2), not our wiring.
2. **Lag budget** (CIRCLE / FIG8, base round 0; real vs frozen sim; tracking lag from step 1: real 178 / 144 ms, sim 116 / 88 ms; S1/S3 0-8 ms):
| item | real | sim | note |
|---|---|---|---|
| setpoint derivatives reaching the law | position, velocity, acceleration logged; jerk present (inner torques match better with jerk = d/dt of the logged acceleration, step 2) | reference p, v, a, j | the authors' law uses p, v, a, j (no snap); setpoint acceleration vs d/dt velocity 0 / -2 ms |
| estimator delay (estimate vs mocap packet) | -4 ms (CIRCLE and FIG8, same frame) | +4 … +6 ms | not the cause |
| rate loop: gyro vs the law's w_des (host build on the logged inputs) | delay 32-34 ms, gain 0.30-0.41 | delay 22-36 ms, gain 0.35-0.51 | the stock rate PID (inner 1) follows w_des weakly in both; a bit weaker on the drone (gain estimate biased low by noise in the recomputed w_des) |
| law alone on an ideal plant (body rate = w_des, no delay) | — | lag ~0 ms, 0.3-0.4 cm | the law itself has no lag; robust to an 80 ms rate delay or a rate gain 0.8 (< 1 cm) |
| law on an ideal plant with a weak rate loop | — | rate gain 0.5 / 0.4 / 0.3: 4.2 / 6.8 / 11.5 cm (CIRCLE), 5.2 / 8.5 / 14.9 cm (FIG8) | the same order as flown (real 11-12 cm, sim 7-8 cm); authors' gains (4x preset 1) go unstable with a 40 ms rate delay |
3. **(b2) inputs vs (b3) plant response:** inputs (estimate timing, setpoint feed-forward incl. jerk) are the same on drone and sim; the rate response to the same w_des is weaker on the drone (gain 0.30-0.41 vs 0.35-0.51) -> **b3**, the inner rate loop / vehicle response, in line with the sim-vs-real gap; the law and its inputs are not.
4. **Verdict: INHERENT.** The authors' law (no attitude feedback, tilt from integrated rate commands) on the stock rate PID with the soft preset-1 position gains cannot correct the tilt deficit of a weak rate loop; the error (mostly along-track) is the result. Not a setup bug: nothing in the wiring, the setpoint path or the estimator differs from the authors' structure or between drone and sim. Tuning (larger kp / kv / ki, as DiffCoTune does within +-10 % per round) can reduce it; a firmer rate loop would too (not part of FBL's tuned set). **No flight is invalidated; base continues.**

## PART B — refit package for rom and both (prepared, NOT applied)
Scripts / results: this folder (`refit_pkg.py`, `results.json`, `refit.log`, nets `knode_fblbase_r01_cd0.500_s*.pth`, `fbl_nn_weights_cand.c`, `build_candidate.sh`, `build_candidate.log`, `fbl_v2b_dshot_usd128_nnr01_candidate.sha256` (the .bin itself is not committed, like every image), `proposed_changes.diff` + `proposed/`). Rules fixed in `refit_pkg.py` before any test number.
### B1 C_D (one-step loss, nets zero; base flights rounds 0-3, A1 / A8 / A4, 12 flights, uSD)
C_D refit (train rounds 0-1) **0.500**; all 12 flights 0.500; leave-one-flight-out: 0.500 in 11 of 12, 0.475 once. z residual RMSE (m/s^2) of the ROM alone:
| C_D | base test r3 | rom flights | both flights |
|---|---|---|---|
| 0.43 | 0.368 | 0.463 | 0.460 |
| 0.50 (refit) | **0.334** | **0.323** | **0.313** |
| 0.55 (flown) | 0.439 | 0.384 | 0.370 |
| 0.65 | 0.777 | 0.735 | 0.719 |
### B2 net (authors' ODEFunc, 4 neurons, existing training, C_D 0.50; train base r0-1, validation base r2, 5 seeds; PICK = lowest validation loss = seed 3)
| set | ROM 0.50 | picked net (seed 3) | 5 seeds min..max | change vs ROM 0.50 | vs flown (ROM 0.55 + old net, from retrain_2026-12-06) |
|---|---|---|---|---|---|
| base test r3 | 0.334 | 0.272 | 0.272..0.281 | -19 % | — |
| rom flights | 0.323 | 0.290 | 0.290..0.296 | -10 % | 0.364 -> 0.290 (-20 %) |
| both flights | 0.313 | 0.291 | 0.291..0.295 | -7 % | 0.353 -> 0.291 (-18 %) |
Per scenario (picked net vs ROM 0.50): A8 -27 / -26 / -14 %, A4 -30 / -20 / -22 % (base r3 / rom / both); A1 -10 % (base r3) and +3 / +4 % (rom / both): the A1 static stack stays the weak point, as in the first retrain. Validation one-step loss -19 % vs ROM. Net file `knode_fblbase_r01_cd0.500_s3.pth` sha256 `bf8175573e0b280ce14c87efaf30ce6b6d488f57e709f033f9224b89f6cb24bd`.
### B3 image candidate (built, NOT flashed)
a152c922 source (`fbl_v2b_dshot_fw` + `usddeck_limit128_ring16k_AB.patch`, REPORT_59 namespace build) with only `fw/src/modules/src/fbl_nn_weights.c` replaced by `fbl_nn_weights_cand.c` (sha256 `259f2b5d…`, exporter `stage3_port/export_fbl_nn_weights.py`).
| check | result |
|---|---|
| unchanged source rebuilt | sha256 **a152c922…** byte for byte (pipeline exact) |
| candidate | `fbl_v2b_dshot_usd128_nnr01_candidate.bin`, 541 828 B, **sha256 `460752948c2518ba005e59e984395a77cbb13eccba4fb95a256c0b8cc64fe011`** |
| binary difference to a152c922 | 104 bytes, all inside the `fbl_nn_weights` struct (bytes 352 912-353 306): every controller, S0-S3 and FBL law code byte-identical, so S0-S3 outputs cannot change |
| weights in the binary | w1, b1, the three w2 rows, b2 found at the struct offsets |
| C weights = torch net | floats identical to the .pth (float32); forward pass of the C weights vs torch net_f max diff 2.4e-7 |
| source tree | only `usddeck.c` (the usd128 patch) and `fbl_nn_weights.c` differ from the a152c922 source |
### B4 simulator / tuning model (diff only, `proposed_changes.diff`; nothing applied; the frozen plant untouched)
- torch tuning model: `experiments/diffcotune/fbl_model.py` and `lab_fbl/fbl_model.py`: `C_D` 0.55 -> 0.50, `NN` dict -> the new weights (`fbl_model_r33` imports both).
- frsim FBL controller: `simulator/frsim/controllers.py:133` `omar.fbl.c_d` 0.55 -> 0.50 (**a frozen-package file**: a freeze decision), and the simulator's firmware build `simulator/_build/crazyflie-firmware/src/modules/src/fbl_nn_weights.c` -> the new file + rebuild of the bindings (`build_bindings.sh`), then eq_check (S0-S3 identical expected).
- lab files with cd / image sha: `lab_fbl/round.py` (`FBL_FIXED_PARAMS` cd), `lab_fbl/preflight.py` (3b fixed cd, 8c branch-yaml cd, 8d image name / sha), crazyswarm2 branch `study_FBL_stock` yaml (`ctrlFbl.cd`), `lab_fbl/FBL_TESTFLIGHT_CARD.md`, `FBL_FLASH_CARD.md`, `README_LAB_FBL.md` (image sha, manifest), docstrings mentioning cd 0.55 (`apply_gains_fbl.py`, `session.py`, `fbl_prime_v2b.py`), the round_0 `gains.yaml` / `state.json` of `FBLrom` / `FBLboth` (re-init with cd 0.50).

## B5 DECISION SHEET (for the user)
| decision | proposal |
|---|---|
| C_D for rom / both | **0.50** (refit on 12 base flights, LOFO 0.475-0.500; flown 0.55 overcompensates: rom/both fly +0.5 cm high in the downwash, residual RMSE -16 % with 0.50) |
| net for both | **knode_fblbase_r01_cd0.500_s3** (trained the paper's way on base flights; -7 … -19 % vs ROM 0.50, -18 … -20 % vs what flies now; A1 static stack no gain) |
| image | **460752948c25…** (a152c922 + new weights only; S0-S3 byte-identical code) |
| simulator / tuning model | weights + cd in `fbl_model.py` (both copies); frsim `controllers.py` cd + sim firmware build weights: **freeze / fairness decision** (frozen file) |
| what restarts | **rom and both from round 0** (rom: cd changes; both: cd + net). **base continues** (Part A: inherent, no invalid flights; base has no residual) |
| lab steps | flash both drones with 460752948c25 (`FBL_FLASH_CARD.md` sequence, `check_active_controller.py <uri> 9`), bench check `fbl_bench_check_v2.py` (t_us_max), prime cf5 after every power cycle, cd 0.50 in the fragment, uSD checks; S0-S3 need no other step (code identical) |
| flights needed | 1 solo hover shakedown on the new image, then rom round 0 and both round 0: 5 tuning flights each (A1, A8, A4 cell 1, CIRCLE, FIG8) = 10 + 1 |
STOP (user's decision).
