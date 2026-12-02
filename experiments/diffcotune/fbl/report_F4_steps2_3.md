# F4 steps 2-4: FBL tuning model on KD, round rules for FBL, peak force, ablation (prepared) — 2026-12-02

KD = candidate simulator of the audit (`KD_frsim_overrides.json`, read only, NOT frozen). Nothing written in the audit worktree. All new behaviour is opt-in (env `DIFFCOTUNE_PLANT=r33`, flags); defaults unchanged. Workers per the memory rule, `systemd-run MemoryMax=10G` while an `audit-*` job ran, CPU only. The frsim used is the audit's `simulator/frsim` plus `kd_fbl_ekf.patch` (the audit applied it in commit 146389ae) and `kd_fbl_variant.patch` (FRSIM_FBL_VARIANT lines), built by `make_patched_sim.sh` (export `F4_SIM`).

## Step 2: `fbl_model_r33.py` (new, selected by `DIFFCOTUNE_PLANT=r33`; `fbl_model.py` has two default-off hooks, backup `.before_F4`)
Values are read from the KD file at import (`FBL_KD_FILE`). Same structure as `s0_model_r27/r33.py` of the audit, with FBL's own controller.
| KD term | in the model |
|---|---|
| motor: asymmetric lag (34.4 up = beta start, 42.15 down), level exponent 0.468, per-motor ratios, linear law with thrust gain beta | yes (as `_block33`) |
| force knee 0.065 / 0.38 | yes, on the commanded force BEFORE the delay (as `vehicle.mixer_forces_battery`; the S0-S3 model applies it after) |
| command delay 2.4 ms (fractional tick average) | yes (commands every 2 ms: 0.4 x older + 0.6 x newer on the first tick) |
| mixer / battery | FBL's legacy mixer counts (`fbl_model.RAW_MIX`) -> battery compensation at the supply voltage (3.6 V KD, or per row) -> cap -> thrust curve -> knee: same path as S0-S3 (`s0_model_r33.mixer_batt`), only the output form differs |
| plant mass 41.1 g, inertia x1.8 (yaw x0.556), rotor drag 0.45, drag coefficients, CoG offset torque, rotor reaction and gyroscopic coupling | yes |
| accelerometer lever arm -3.5 mm | in the stored acceleration that feeds the estimator (FBL's law reads no accelerometer: no direct effect) |
| noises: gyro 1.87 deg/s through the 116 / 80 Hz chain, accelerometer 0.0387 g (30 Hz lpf), mocap 1.8e-4, peer 6e-5 | yes, frsim draw order for FBL on the estimator path |
| state source | the flown Kalman estimator (`ekf_torch.py`, copy of the audit's), controller reads the previous task output, attitude from the estimator |
| setpoint hold 10 ticks (KD `hl_hold_ticks`) | yes |
Not modelled (as in the S0-S3 model): int truncation of the battery compensation (opt-in `FBL_R33_TRUNC=1`, with `FBL_QUANT=1` for the legacy mixer / rate PID integers), the 145 Hz accelerometer filter, sag / coast options (off in KD).

## Gate table (KD on)
| gate | result |
|---|---|
| forward: model vs frsim (patched, KD, noise off), 3 variants x 7 cells x 2 rows (KD, KDfit) = 42 cells, tolerance 0.5 % relative 3-D RMS and same crash flag | **41 / 42 pass**. `both` 14/14 (worst 0.24 %), `rom` 14/14 (0.24 %), `base` 13/14: **base A1 KDfit 0.59 % FAIL** (frsim 2.083 cm, model 2.095 cm, max position difference 1.3 mm). Max position difference over all cells 2.1 mm, attitude 0.2 deg. `forward_check_fbl_r33.json` |
| same gate with the firmware integer truncations switched on (`FBL_QUANT=1 FBL_R33_TRUNC=1`, opt-in, as decision D5 left them off) | **42 / 42 pass**, worst 0.35 % (base A1 KDfit). So the one failure is the integer truncation in a sensitive hover cell, not a model term. `forward_check_fbl_r33_quant.json`. Tolerance not changed. |
| forward, noise ON (same seed): model with `frsim_noise_fbl33` vs frsim estimator path | A1 seeds 0, 1: relative RMS difference 0.33 % / 0.31 %, max position difference 0.3 / 0.5 mm (noise draw order identical); A8 not run. `forward_check_fbl_r33_noise.json` |
| gradient: reverse mode (compiled autograd, the production mode) vs central finite difference along the gradient, J_task (6 gains) and J_sysId (4 beta), 5 tuning scenarios, tolerance 1e-3 | **10 / 10 pass**, worst relative difference 2.3e-6. Horizon: 3 s of the scoring window (the whole-scenario gradient was not checked: memory of the check). `gradient_check_fbl_r33.json` |
| batch equality: 2 noise seeds in one rollout vs one by one, 5 scenarios (states 1e-9, task cost 1e-12, gradient 1e-9) | **5 / 5 pass**: states <= 8.1e-13, cost <= 3.9e-14, gradient <= 4.7e-12 (relative) |
Costs in these checks are this checkout's (`costs.py`, position form); the protocol v2.1 attitude cost belongs to the common base. `fsens_fbl.py` (compiled forward sensitivity) exists only for the old model: with r33 the gradient is reverse mode.

## Step 3: round rules for FBL (same names and behaviour as the audit's S0-S3 flags, opt-in, defaults unchanged)
Edited code of this branch (not the main worktree, no lab state): `experiments/diffcotune/lab/round.py` (backup `.before_F4`; hand port of the audit's diff, its context differs), `lab/preview.py` (audit diff applies), new `lab/lab_pool_r33_fbl.py` (other file name than the audit's `lab_pool_r33.py on purpose).
* `--fit-downwash-only` (RF): the beta fit moves only downwash and plume = beta factors 2 and 3 (`L.NG + [2, 3]`; FBL beta has the same four factors; S0-S3 NG = 10 gives the audit's 12, 13).
* `--osc-restart` (RO): the audit's detector (2-6 Hz, 13.5 deg and 262 deg/s, copied) on each ingested tuning flight; a flagged round is not eligible for keep-best and the tuning step restarts from theta_best (same RS path, report fields `osc_detector`, `osc_flagged`).
* `--flight-voltage`: model row and preview flight of each scenario at the mean logged `vbat` of that scenario's flight (`fbl_model_r33.rollout(volt=...)`, per-row supply voltage; preview via `fitted_plant33(psi, volt)`). It applies to FBL: the same battery-compensation path on the drone (`power_distribution_quadrotor.c:144-149, 208-217, 256-258` in `fbl_v2b_firmware`) and in frsim (`vehicle.py:35-47`, one call for all controllers, `episode.py:318,320`). My F3 sentence "FBL has no voltage input" held only for the old `fbl_model.py`; the new model has one.
**Smoke test of a whole round with the three flags** (`fbl_round_adopted.sh both 0 ...` on mock flights: frsim flights of the old plant P1 written as merged uSD files with a `vbat` column 3.45-3.70 V, scratch state folder, `DIFFCOTUNE_POOL=2`, `MemoryMax=10G`): **completed, 5207 s (87 min)**. Ingest and gate ok; oscillation detector ran on the 5 tuning flights (max 2.3 deg / 45 deg/s, none flagged); flight voltage per scenario read from the logs (3.45 / 3.55 / 3.70 / 3.65 / 3.50 V); fit beta with RF: epochs 51, J 0.01446 -> 0.00900, **psi [0.0, 0.0, -0.216, +0.315]** (thrust gain and lag untouched, downwash and plume moved: rule RF works); tune theta: J 0.00600 -> 0.00475, no gain-limit hits; preview in frsim (patched estimator path, KD overrides, per-scenario voltage) PASSED, predicted 5.98 cm new set against 6.90 cm best flown; next gains written. Fit 40 min, tune 46 min, preview 69 s. The RO restart branch was not triggered (nothing flagged); the detector itself was checked on synthetic traces (4 Hz, 20 deg roll: 14.1 deg / 352 deg/s, flagged; 0.5 deg: not flagged); no real FBL flight is flagged (0 of 23), so the branch will not trigger on the data so far. The test-only override `DIFFCOTUNE_EPOCHS_TEST` set 1 epoch in `SETTINGS`, but the rounds use the epochs of the state file (50 + 1), so this was a full-length round.

### FBL peak per-motor force against the motor cap (`f4_peak_force.py`, `kd_replay/f4_peak_force.csv`)
Cap = thrust curve at full duty: 0.2592 N at 3.6 V.
| cell | frsim KD peak [N] (3 seeds) | real 10-26 flights peak [N] |
|---|---|---|
| A1 | 0.163-0.165 | 0.187 / 0.195 / 0.207 / 0.238 (vbat 3.2-3.6; the last flight reaches duty 99.25 %) |
| A4 off 0.075 | 0.172-0.174 | 0.184 |
| A4 off 0.125 | 0.171-0.240 (one spike) | 0.175 |
| A8 | 0.186-0.218 | 0.181 |
Time at the cap (duty >= 99.5 %): 0 in every simulated seed and every real flight; the 99th percentile of the highest motor is 0.155-0.178 N. FBL is far from the cap in A1 / A4 / A8 except for rare peaks, which is why voltage had no effect in the replays; at low supply (3.2 V, cap 0.21 N) a peak of 0.24 N would be clipped, which the per-row voltage models.

## Performance and memory of an FBL round on KD (measured)
* One whole round (5 scenarios, 50 + 50 epochs, preview) took **87 min with 2 workers** (fit 40 min, tune 46 min); S0-S3 take about 55 min per controller. With 5 workers about 45 min is expected but not measured, and it needs more memory: the compiled reverse gradient needs 1.3 GB + 0.11 MB per block per worker (A1 about 1.9 GB, A8 about 2.7 GB for a whole scenario, 2.8 GB RSS per worker measured in the round, more with the two noise rows of the tuning step); five workers were OOM-killed at `MemoryMax=10G` (only my unit), two fit.
* Speed per block about 13 ms on one core under load; the earlier estimate of hours was wrong (per-epoch evaluations run in parallel over scenarios and the backward pass takes only 4-5 s). The old FBL path (`cfwd`, compiled forward sensitivity) needs about 25 min per round on the OLD model with 5 workers.
* A sizable speed-up is still available (all scenarios as rows of one rollout, several blocks per compiled call) but is not needed for feasibility.

## Step 4: full-fit ablation for FBL (prepared, NOT run): `fbl_round_ablation.sh`, `fbl_ablation_after.sh`, `fbl_ablation_compare.py`, environment `fbl_round_env.sh`; same logic as the audit's `audit_round_ablation.sh` / `audit_ablation_after.sh` / `audit_ablation_compare.py`
`fbl_ablation_after.sh <variant> <round> <logs> <production state> <ablation state>` waits until no `lab/round.py --controller` python process runs and 10 GB are free, copies the production round's state, runs the round with `--osc-restart --flight-voltage` but WITHOUT `--fit-downwash-only` (full four-factor fit) at the lowest priority, and writes the comparison table (restricted vs full fit: fitted factors, fit cost, gain steps, preview). `DO_NOT_FLY.txt` is written in the ablation folder. The production runner is `fbl_round_adopted.sh <variant> <round> <logs> <state dir>` (the audit's `audit_round_adopted.sh` flags).

## Known item (decision of the planning agent / user, 2 Dec evening)
The forward-gate miss **base A1 KDfit 0.59 %** (frsim 2.083 cm, model 2.095 cm, 1.3 mm) is ACCEPTED as it is. It is the integer truncation of the firmware (legacy mixer counts, rate PID, battery compensation) in one sensitive hover cell; the tuning models of S0-S3 do not model it either. `FBL_QUANT` and `FBL_R33_TRUNC` therefore stay OFF in production (they remain available as opt-in diagnostics; with both on the gate is 42/42, worst 0.35 %). Tolerance unchanged.

## Notes and open points
* Process incident: while stopping my own gradient-check test I used `pkill -f` with the script name, which killed my own shell and the test; no other process matches that name (the audit job and my services kept running). Rule is exact PIDs; not repeated.
* `ekf_torch.py` is a copy of the audit's file; `fbl_model_r33.py` reads the KD file from the audit worktree path (read only) unless `FBL_KD_FILE` is set. Both move with the port onto the frozen base.
* Not checked: whole-scenario (not truncated) gradient check (the round above differentiates whole scenarios and ran; the finite-difference gate used 3 s of the scoring window); noise-on check on A8 / A4; the three rules on real FBL flights (no FBL round has been flown with them); S0-S3 behaviour of the edited `lab/round.py` (the R33 branch asserts FBL).
