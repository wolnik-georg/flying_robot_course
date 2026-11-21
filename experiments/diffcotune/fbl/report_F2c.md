# Stage F2c (partial, stopped at the noisy forward check): gyro low-pass, noisy A1, re-checks, image facts (18 Nov 2026, desk only, nothing flown, flashed or built)

Branch `feature/diffcotune-fbl`, worktree `~/Desktop/flying_robot_course_fbl`. Lab checkout untouched (`git status --porcelain` compared at the end). No lab session at the checks; all runs were single processes on one core, `nice -n 19`, `OMP_NUM_THREADS=1`. **Stopped by the stop rule: the noisy forward check (F2c.3) is FAIL (the gate is unchanged).** F2c.3 `gateF_base` and the queue F2c.4 were **not run**.

## 1. F2c.1 Gyro low-pass (E1)
**Source facts** (`~/Desktop/fbl_v2_firmware/fw/src`, identical lines in `fbl_v2b_firmware`):
- Driver `hal/src/sensors_bmi088_bmp3xx.c`; the build config of both the host and the ARM build has `CONFIG_SENSORS_BMI088_BMP3XX=y` (`fw/build/.config:36`, `stack/firmware_app/build/.config:37`).
- Cutoff `#define GYRO_LPF_CUTOFF_FREQ 80` (`:140`); `lpf2pInit(&gyroLpf[i], 1000, GYRO_LPF_CUTOFF_FREQ)` (`:555`): sample rate 1000 Hz (`SENSORS_READ_RATE_HZ 1000`, `:61`).
- Applied in place to `sensorData.gyro`, per axis, at every sensor read (`applyAxis3fLpf(&gyroLpf, &sensorData.gyro)`, `:339`) before the sample goes to the estimator; the pre-filter value is kept in `sensorData.gyroNoLpf` (local modification, `:333-337`).
- Filter type: `utils/src/filter.c:74-101`, `lpf2pSetCutoffFreq` / `lpf2pApply`: second order (Butterworth-type coefficients, `ohm = tan(π f_c / f_s)`, `c = 1 + 2 cos(π/4) ohm + ohm²`), direct form II, zero initial state.
- The FBL controller reads `sensors->gyro` (`controller_omar_indi.c:198, :266`) = the filtered value. The stock rate PID has no D-term filter on this platform (`ATTITUDE_RATE_LPF_ENABLE` false, `platform_defaults.h:113`; `platform_defaults_cf21bl.h` does not override it).
- **Tree path:** the tree controller also reads `sensors->gyro` (`controller_omar_indi.c:551-553`, the same filtered signal on the drone), then filters the angular acceleration with its own second-order Butterworth filters (`filter_angular_acc`, `:105`). frsim's tree path has no driver low-pass; the 12.08 deg/s was fitted with the tree (calibration, 30 Oct). That is the documented S0–S3 / FBL difference: the tree has its own filters after the gyro, the FBL stock rate PID has none.
- **Correction to F2b:** the rate-PID gains of this platform are kp 200, ki 400, kd 2.5 (`platform_defaults_cf21bl.h:93-95`), not 250 / 500 (that was `platform_defaults_cf2.h`); the model already uses 200 / 400 / 2.5. `report_F2b.md` section 1.4 is corrected (P term 2 400, not 3 000; the D term is unchanged).

**Patch** `experiments/diffcotune/fbl/simulator_patches/0002-fbl-gyro-lpf.patch` (applied in the worktree `simulator/frsim/sensors.py`; backup `sensors.py.before_F2c`; `simulator/` is untracked in the branch, as for patch 0001): class `Lpf2p` (same discrete form as `filter.c`, float64, 80 Hz at 1 kHz), applied to the whole noisy gyro at every 1 ms tick **for the non-tree (FBL) controller only**; environment `FRSIM_FBL_GYRO_LPF=0` restores the old behaviour. The noise level is unchanged (12.08 deg/s).
**Model** (`fbl_model.py`, backup `.before_F2c`; `fbl/fsens_fbl.py`, backup `.before_F2c`): the same filter in `_block`: the filter state (two delay elements per axis) is appended to the FBL state vector (`NFS_ALL = NFS + 6`); the filter runs at tick 2k (sample used by the controller) and at tick 2k+1 (state only), as frsim; `frsim_noise` now returns `(n_blocks, 18)` (the gyro noise of the odd tick is needed); environment `FBL_GYRO_LPF=0` switches it off; differentiable (plain tensor operations).

**Checks**
- (a) S0 and S2 frsim episodes with noise (A1 and A8, seed 1000, calibration plant), full state traces, new `sensors.py` against `sensors.py.before_F2c`: **max abs diff 0.0** in all four (`fbl/s0_identity_check_F2c.py`, `.log`).
- (b) Noise-free FBL forward check with the filter (`fbl/forward_check_fbl_gyrolpf.json/.log`; the filter acts on the whole gyro, so it also changes the noise-free flight and the model carries it): same result as without the filter (`forward_check_fbl_noquant.json`):

  | variant | cells passing before → with filter | worst relative 3-D RMS among passing before → now | failing cells with filter |
  |---|---|---|---|
  | base | 14/14 → 14/14 | 0.177 % → 0.177 % | none |
  | rom | 12/14 → 12/14 | 0.175 % → 0.177 % | A4 and A4 cell 2, calibration (0.92 %, 8.94 %; crash in frsim and model; the D2 cells) |
  | both | 11/14 → 12/14 | 0.175 % → 0.177 % | A4 and A4 cell 2, calibration (4.33 %, 11.22 %; crash in both; the D2 cells) |

  The earlier non-crash failure (both, A4 cell 2, P1: 0.514 %) now passes (0.089 %). Gate unchanged; overall FAIL only through the 4 D2 cells (known exception D2).

## 2. F2c.2 Noisy A1 with the filter (frsim, noise 12.08 deg/s, preset 1, seeds 1000 and 1001; `fbl/a1_noise_diag_lpf.log/.json`)
**No cell crashes (12 of 12).**

| variant | plant | tilt max (deg) | tilt RMS (deg) | 3-D position RMS (cm) |
|---|---|---|---|---|
| base | calibration | 1.7–1.9 | 0.8–0.9 | 0.42–0.49 |
| base | P1 | 0.8–1.0 | 0.3–0.4 | 0.23–0.29 |
| rom | calibration | 1.7–2.0 | 0.9 | 0.52–0.58 |
| rom | P1 | 0.8–1.0 | 0.3–0.4 | 1.15–1.35 |
| both | calibration | 1.3–2.2 | 0.4–1.3 | 0.38–0.50 |
| both | P1 | 1.6–1.8 | 0.6–0.9 | 1.02–1.20 |

Side by side with the real FBL A1 flights of 26 Oct (stock inner loop, image `e3593a6f…`, complete uSD logs, F2b.2, 6 flights; **older image**, includes the real top drone's downwash and real noise): tilt RMS 2.1–4.7°, tilt max 5.8–9.3°, 3-D RMS 1.9–3.8 cm. frsim with the filter is calmer than the real flights (tilt RMS 0.3–1.3° against 2.1–4.7°). Without the filter the same cells gave tilt RMS 16–18° or a crash (F2b). No pass threshold applied; the planning agent judges.

## 3. F2c.3 Re-checks
### Noisy forward check with the filter (`fbl/noise_forward_check_fbl_gyrolpf.json/.log`; Stage 3d gate unchanged: 5 scenarios × 3 gain rows × 2 seeds at P1, per variant)
| variant | cells passing | before (F2.3, no filter) | max relative difference among stable cells |
|---|---|---|---|
| base | 30 / 30 | 28 / 30 | 0.055 % |
| rom | 30 / 30 | 28 / 30 | 0.057 % |
| both | **26 / 30** | 27 / 30 | 0.214 % |

**Result: FAIL (the gate is unchanged).** No cell has a crash flag, in frsim or in the model (0 of 90; before: 18 cells crashed in both). The 4 failing cells are all `both`, A1, at preset 1 and gains1, both seeds:

| cell | frsim RMS | model RMS | relative difference | frsim change under a 1e-6 thrust-gain change | max position difference |
|---|---|---|---|---|---|
| A1 preset1 seed 1000 | 1.020 cm | 1.128 cm | 10.5 % | 1.7 % | 7.8 mm |
| A1 preset1 seed 1001 | 1.199 cm | 1.147 cm | 4.3 % | 4.3 % | 7.6 mm |
| A1 gains1 seed 1000 | 0.301 cm | 0.307 cm | 1.9 % | 16.8 % | 4.5 mm |
| A1 gains1 seed 1001 | 0.419 cm | 0.379 cm | 9.5 % | 16.4 % | 5.8 mm |

Reading (facts, not a decision): by the Stage 3d rule a cell where frsim moves ≥ 0.5 % under the 1e-6 perturbation counts as "chaotic", and there the model must show a failure (crash flag or RMS > 3× the preset-1 RMS of the same seed). These four cells are not failures (RMS 0.3–1.2 cm, no crash); the model and frsim agree within 0.3–1.1 cm RMS and 8 mm in position, and frsim is sensitive to a 1e-6 change, so the gate asks for a failure that does not exist. The gate was not changed.
### `gateF_base` — **not run** (stop rule).

## 4. Queue F2c.4 — **not started** (needs F2c.2 and F2c.3 to pass).

## 5. F2c.5 Image preparation (read only)
- **Images:** `fbl_v2_authors_aligned_candidate.bin` (`2fbe6034bf1f6667…`, 541 524 B, 2026-11-04 18:51:47, source `~/Desktop/fbl_v2_firmware`) and `fbl_v2b_candidate.bin` (`87bd963e8299ff6a…`, 541 700 B, 2026-11-04 20:57:46, `fbl_v2` + the timing counter `t_us_max`; host outputs byte-identical to `fbl_v2`, `EQUIVALENCE_CHECK_2026-11-02.md:324`). Both exist in `flying_drone_stack/firmware_app/build_artifacts/`; hashes from `EQUIVALENCE_CHECK:307, :325`, first 16 hex re-checked with `sha256sum`. **`fbl_v2` has no `t_us_max`** (0 occurrences in its `controller_omar_indi.c`), so the bench check (`fbl_bench_check_v2.py` reads it) needs **`fbl_v2b`**. Which of the two to flash: the user's call; the model follows the `fbl_v2` source, `fbl_v2b` differs only by the counter.
- **Which image S0–S3 fly:** `study_tree_v2.bin`, sha256 `3ae7304a31d0f01e…` (`study_tree_v2.sha256`, written 2026-10-18 18:17:26), named in `docs/tree_comparison_2026-10-19.md:13`; whether it is on the drones now: not stated.
- **Same S0–S3 tree code as that image?** Compared by source, file by file: `~/Desktop/fbl_v2_firmware/fw/src` against `~/Desktop/crazyflie-firmware/src` (the repo the S0–S3 images were built from; it has no commits in 16–26 Oct, so the exact state of the 18 Oct build is **not stated**): 9 files differ, all FBL: `controller_omar_indi.{c,h}`, `fbl_law.{c,h}`, `fbl_residual.{c,h}`, `Kbuild`, and `fbl_rom_table.{c,h}` only in the repo. In `controller_omar_indi.c` the 12 differing hunks lie at lines 53–305 (FBL configuration and `controllerOmarFbl`), 418 (the FBL dispatch) and 814–846 (FBL parameters and logs); the tree code from line 310 on is identical. The sensor driver, `filter.c`, NS2 and the other controllers are identical. **The binaries were not compared** (the FBL code changes the layout; no S0–S3 flight test of `fbl_v2`). So the S0–S3 tree **source** is identical outside the FBL blocks; the claim "the image behaves like `study_tree_v2.bin` for S0–S3" is **not proven**. Per E3, flashing before the S0–S3 sessions end is therefore not allowed.
- **NS2 v2 weights:** the `fbl_v2` ARM build used `CF_RNN_WEIGHTS_NPZ=…/flying_drone_stack/tools/residual/weights/ns2_v2.npz` (`~/Desktop/fbl_v2_firmware/armbuild.log:657`); sha256 of that file (first 16 hex) `9450131abb06a719…`, the same as the simulator's `simulator/frsim/data/ns2_v2.npz`. That `study_tree_v2.bin` was built with the same npz: the registry (`docs/ns2_model_registry.md:25`) lists `ns2_v2` as the released model for the study; the build command of `study_tree_v2.bin`: not found.
- **uSD config of the image:** `flying_drone_stack/tools/usd_fbl_v2_config.txt` (96 variables; replaces `ctrlFbl.tripped` and `faults` by `t_us_max` and `res_aaz`). All 16 channels `usd_ingest.py` reads are in it (checked with the `preflight.py` 8e logic; `usd_fbl_config.txt` too). `preflight.py` 8e still checks `usd_fbl_config.txt`, 8d the old image: not changed.
- **Flash card:** `experiments/diffcotune/lab/FBL_FLASH_CARD.md` (image table, flash, `check_active_controller.py`, bench with `fbl_bench_check_v2.py`, priming, shakedown, switch back). Open fact in the card: `fbl_prime_controller.py` reads `ctrlFbl.z_on`, removed in `fbl_v2` (`:9, :22, :25`); what it does on this image is not checked.

## 6. Open items and who decides
| # | Item | Options | Who |
|---|---|---|---|
| 1 | Noisy forward check FAIL: 4 cells `both` A1, non-crashing, gate asks the model to show a failure | (a) accept as a gate artefact (frsim sensitive to a 1e-6 change, no crash, model within 0.3–1.1 cm RMS) and continue to `gateF_base` and the queue; (b) change the gate for non-crashing sensitive cells (needs a rule: not decided here); (c) stop | planning agent |
| 2 | frsim is calmer than the real A1 flights (tilt RMS 0.3–1.3° against 2.1–4.7°) | none needed for the gate; for information | planning agent |
| 3 | `gateF_base`, queue | wait for decision 1 | planning agent |
| 4 | Which image: `fbl_v2` (model source) or `fbl_v2b` (bench read-out); S0–S3 equivalence of the binary not proven; flash only after the S0–S3 sessions | user | user |
| 5 | `fbl_prime_controller.py`, `fbl_init_survival_check.py`, `preflight.py` 8d/8e and `FBL_LAB_CARD.md` image row refer to older images | update after the image decision (not changed) | planning agent |

---

# Update 2026-11-18 (F2d and F2e), written 19:0x after the laptop reboot. Supersedes sections 3 (last two lines), 4 and 6 above where they differ

Status of the queue: **not finished**. `gateF_base` PASSED; `dryF_base` was stopped by the memory watchdog; the leak was found and fixed; the queue was restarted 17:02:45 but is held by the lab guard (`~/Desktop/LAB_SESSION_ACTIVE`, created 16:09) and was stopped by exact PID at 18:50:43 before the reboot. No job runs. All numbers below are from files named in the text.

## A. F1 exception (decision F2d, gate rule unchanged)
The 4 failing noisy forward cells (section 3 above) are recorded as: **FAIL, known exception (sensitive, non-crashing cells, `both` A1, preset 1 and gains1, seeds 1000/1001)**. Numbers: frsim moves 1.7–16.8 % under a 1e-6 thrust-gain change; absolute difference at most 1.1 mm RMS on a 0.3–1.2 cm error; no crash in frsim or the model. The exception covers only these 4 cells; any other FAIL stops the queue.

## B. `gateF_base` with the filter: PASS
`dryrun/stage8/results/gateF_FBLbase.json` (15 rows, tol 1e-3, h 1e-8, `passed` true), log `dryrun/fbl/logs/gateF_base.log`, 11:51:11 to 12:01:05; all 10 checks relative difference at most 7e-6. Last line: "GRADIENT GATE (preset) FBLbase: PASS".

## C. Priming tool for `fbl_v2b` (F2d.2, desk only)
`experiments/diffcotune/lab/session_helpers/fbl_prime_v2b.py` (modes `prime` and `selftest`). `selftest` passes against the `fbl_v2b` source; it was never run against a drone. `FBL_FLASH_CARD.md` and `FBL_LAB_CARD.md` point to it (backups `.before_F2d`). The old `flying_drone_stack/tools/fbl_prime_controller.py` was not edited; it reads `ctrlFbl.z_on`, which does not exist in `fbl_v2b` (KeyError, read from the code, not run).

## D. F2e: memory leak in the dry run
- **Stopped run:** `dryF_base` (strict, pool 3, started 12:01:22) was stopped by the watchdog at 14:46:23 (MemAvailable 2.92 GB, below the 3 GB limit) in round 4's fit. Rounds 0–3 are complete; real 3-D RMS flown at round 0..4: 7.85, 5.93, 4.67, 3.71, 2.93 cm, 0 crashes. Kept as `dryrun/stage8/results/loop_FBL_FBLbase_ours_strict_stopped_mem.json`, `logs/job_dryF_base_stopped_mem.log`, `logs/memlog_stopped_mem.csv`, `logs/dryF_base_stopped_mem.rc` ("memory"). Summed RSS of 3 workers plus main: 3 GB (12:06) to 14.6 GB (14:45), about 0.6 GB per 10 min; round time 33–40 min.
- **Cause:** `experiments/diffcotune/reference.py`, `flat_ref` cached every `Reference` in a module-level dict `_FLAT` (strong reference, key `id(ref)`), about 3–4 MB per worker call. **Fix:** cache on the object (`ref.__dict__['_flat']`), 3 lines (backup `reference.py.before_F2e`). Probe logs in `dryrun/fbl/leak/`: before `probe_A1.log`, `probe2.log`; after `probe2b.log`, `probe_A1_fixed.log`, `probe_A8_fixed.log` (flat; A1/A8 task J values unchanged).
- **Check:** `dryrun/fbl/leak/leakcheck.sh` (2 rounds, tag `FBLbase_leakcheck`, 15:12:36 to 16:24:01, rc 0): workers flat at 1.29–1.30 GB from 15:42 to 16:24 (`leakcheck_mem.log`). Rounds 0 and 1 against the stopped run: 1426 numbers per round, max abs diff 0.0 (`seconds_*` excluded). The fix changes no number.
- **Disclosure:** the leak check overlapped `LAB_SESSION_ACTIVE` (created 16:09, my run started 15:12) by about 15 min; the guard in `f2.sh` is checked only before a job.
- **Consequence:** `regressF2_S0` and `regressF2_S2` must be re-run (shared code changed; expected max abs diff 0.0; the old results from 2026-11-18 about 03:37 are in `logs/F2d_regress_old/`), then `dryF_base` from scratch.

## E. Queue table
| job | start | end | rc | peak memory | key result |
|---|---|---|---|---|---|
| gateF_base | 11:51:11 | 12:01:05 | 0 | not stated | PASS |
| dryF_base (first run) | 12:01:22 | 14:46:23 (stopped) | memory | 14.6 GB summed RSS (3 workers + main) | rounds 0–3 complete, leak found |
| leakcheck (2 rounds) | 15:12:36 | 16:24:01 | 0 | workers 1.29–1.30 GB each | identical to stopped run, flat |
| regressF2_S0, regressF2_S2, dryF_base (new), rtestF_*, gate9F_*, gateF_rom/both, dryF_rom/both | not started | | | | held by lab guard; queue stopped 18:50:43 |

Per-variant lab-ready tables: not filled (no variant finished).

## F. Open items
1. Queue not run: starts when `LAB_SESSION_ACTIVE` is absent and no `round.py`/`session.py` runs (order: `cat dryrun/fbl/f2_jobs.txt`). Durations: gateF_base about 10 min, regressF2 about 160 min each, dryF_base about 3.5–4 h; rom and both not measured.
2. frsim with the filter is calmer than the 26 Oct real flights (tilt RMS 0.3–1.3° against 2.1–4.7°).
3. Tree binary equivalence not proven; flash `fbl_v2b` (`87bd963e…`) only after the S0–S3 sessions (user).
4. `preflight.py` 8d/8e and the `FBL_LAB_CARD.md` image row still name the older image `e3593a6f`.
5. `mem_gb` 13.0 in `jobs_dryF_*.json` and `jobs_rtestF_*.json` was an estimate; measured about 1.3 GB per worker (3 workers + main about 5 GB after the fix).
6. round.py peak memory not measured (estimate 7–8 GB for 5 workers + main); S0–S3 growth note only in `dryrun/stage8/LAB_TOMORROW.md:117`.
7. After the reboot the isolation baseline `/tmp/claude-1000/status_before_F2.txt` is gone; at 18:50 the lab checkout differed from it only by `?? experiments/diffcotune/lab/session_log_2026-11-18.md` (not mine).

# Update 2026-11-19 (F2f model crash guard)

## G. F2f model crash guard
- **Rule (decision of the planning agent, 18 Nov):** `DIFFCOTUNE_MODEL_CRASH_GUARD=1` (FBL, grad mode cfwd only; OFF by default, every earlier result bit-identical). In every `Pool.rollouts` step (tuning and beta fit) a cell whose **model** rollout reaches tilt >= 45 deg (`FM.TILT_CRASH_DEG`) inside 0 < t <= scenario_s (any noise row) is dropped from that step's mean of J and gradient (equal weights over the remaining cells). All cells crashed = `ModelCrashAll`, the job stops. The strict rule for crashed real flights (fit on usable flights only) is unchanged. `*_fwd` kinds (FD checks) bypass the guard. The gate (`gate9F.py`) reports such a row as `dropped (model crash)`; tolerance unchanged (1e-3) for every other row.
- **Why:** `gateF_rom` failed on A4 cell 1 (`J_sysId` and `J_task_noisefree`): the model crashes there at the calibration beta (max tilt 70 deg, onset 14.07 s; on P1 the frsim flight does not crash). The gradient through the crash is meaningless: forward vs finite difference rel 0.35 and 1.2 and a sign flip (`results/gateF_FBLrom_noguard_FAIL.json`). The gradient of a crashed cell would enter the equal-weight mean and, in `dryF_rom`, the fit.
- **Tests:** (a) regressF2 S0 / S2 with the guard code present and the flag off: max abs diff 0.0 (08:56 / 10:34 18 Nov; `logs/f2f/tests.log`, `logs/f2f/prev_regress/`). (b) `gateF_rom` with guard on: PASS, only A4 `J_sysId` and `J_task_noisefree` dropped (70.2 deg, 14.07 s) (`logs/f2f/runner_b.log`, `logs/gateF_rom.log`, `results/gateF_FBLrom.json`). (c) unit test `fbl/test_crash_guard_F2f.py`, 6 checks PASS (`logs/f2f/test_c_unit.log`, re-run 19 Nov). (d) base round 0 with guard on: `dropped []` in fit and tune, diff 0.0 against the guard-off round (`logs/f2f/d_base_guard_r0.log`, `results/loop_FBL_FBLbase_guard_r0.json`).
- **Per-round drops, `dryF_rom`** (`loop_FBL_FBLrom_ours_strict.json`, fields `guard_fit` / `guard_tune`): round 0 fit: A4 cell 1 dropped in 8 of 51 calls (max tilt 142.9 deg, first onset 14.07 s); round 0 tune: A4 dropped in 2 of 51 calls (96.8 deg, 14.17 s); rounds 1-4: nothing dropped (round 5 has no tuning step). `dryF_both`: see section I.

# Update 2026-11-19 (F2g stop diagnosis)

## H. F2g stop diagnosis (read-only; `dryrun/fbl/diag/diag_stop_r2_F2g.py`, `diag_stop_r2_A4noisy.py`; data `dryrun/fbl/logs/f2g/diag_stop_r2.json`, `diag_stop_r2_A4noisy.json`)

Stopped `dryF_both` (rule B), rounds 0-2 saved in `results/loop_FBL_FBLboth_ours_strict_stopped_r2.json`. Gain sets (log factors, order kp_xy kv_xy ki_xy kp_z kv_z ki_z): G0 round-0 start (0), G1 round-1 start, G2 round-2 start, G3 = best iterate of round 2's tuning step (epoch 50). Check: round-1 best tune iterate = round-2 start phi (diff 0.0).

| set | phi |
|---|---|
| G0 | [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] |
| G1 | [-0.092, 0.072, -0.091, 0.103, 0.143, -0.124] |
| G2 | [-0.08, 0.121, -0.14, 0.063, 0.192, -0.172] |
| G3 | [-0.055, 0.269, 0.044, -0.15, 0.322, -0.271] |

### 1. Noisy and noise-free A1 J, mean ± std [min, max] over 10 seed pairs (6000/6001 ... 6018/6019); model at the round's fitted beta / at the round-0 beta, and frsim (plant P1)

| set | model noisy, fitted beta | model noisy, round-0 beta | frsim noisy | noise-free: model fitted / model r0 / frsim |
|---|---|---|---|---|
| G0 | 7.82e-04 ± 1.7e-04 [5.50e-04, 1.03e-03] | 7.82e-04 ± 1.7e-04 [5.50e-04, 1.03e-03] | 1.05e-04 ± 2.6e-05 [7.58e-05, 1.61e-04] | 3.84e-05 / 3.84e-05 / 6.52e-05 |
| G1 | 7.68e-05 ± 3.4e-05 [3.78e-05, 1.60e-04] | 7.19e-05 ± 2.7e-05 [4.79e-05, 1.34e-04] | 2.94e-05 ± 5.9e-06 [2.27e-05, 3.77e-05] | 1.08e-05 / 1.08e-05 / 1.54e-05 |
| G2 | 1.01e-04 ± 2.7e-05 [5.95e-05, 1.50e-04] | 1.08e-04 ± 3.5e-05 [4.87e-05, 1.65e-04] | 5.22e-05 ± 8.1e-06 [3.94e-05, 6.43e-05] | 2.26e-05 / 2.25e-05 / 3.11e-05 |
| G3 | 8.73e-04 ± 1.0e-04 [7.28e-04, 1.03e-03] | 8.94e-04 ± 1.3e-04 [7.26e-04, 1.11e-03] | 7.01e-04 ± 3.4e-05 [6.56e-04, 7.77e-04] | 4.16e-04 / 4.13e-04 / 5.41e-04 |

### 2. kv_xy (index 1) swap on G1 (noisy A1 J, 10 pairs)

| gain set | phi | model, beta r2 | model, beta r0 | frsim | noise-free model / frsim |
|---|---|---|---|---|---|
| G1_kv_xy_at_G3 | [-0.092, 0.269, -0.091, 0.103, 0.143, -0.124] | 1.00e-04 ± 2.8e-05 [6.52e-05, 1.44e-04] | 1.13e-04 ± 3.3e-05 [7.55e-05, 1.67e-04] | 3.43e-05 ± 8.1e-06 [2.21e-05, 4.69e-05] | 1.08e-05 / 1.54e-05 |
| G1_all_but_kv_xy_at_G3 | [-0.055, 0.072, 0.044, -0.15, 0.322, -0.271] | 7.28e-04 ± 6.2e-05 [6.36e-04, 8.48e-04] | 7.67e-04 ± 9.2e-05 [6.84e-04, 9.71e-04] | 6.66e-04 ± 4.4e-05 [6.12e-04, 7.36e-04] | 4.16e-04 / 5.41e-04 |

### 3. A4 cell 1 and the beta fit

Beta after fit (log factors vs calibration): r0 [-0.196, -0.026, 0.214, -0.055], r1 [-0.206, -0.016, 0.204, -0.045], r2 [-0.206, -0.016, 0.204, -0.045]; true P1 [-0.223, 0.405, 0.262, -0.357]. Change r0 to r1: [-0.01, 0.01, -0.01, 0.01] (every component +-0.01); r1 to r2: all 0.0.

| set (beta of the round) | model A4 noise-free: max tilt, crash onset | frsim P1 A4 noise-free: max tilt |
|---|---|---|
| G0 | 75.3 deg, 13.98 s |  9.3 deg |
| G1 | 96.1 deg, 13.96 s |  8.7 deg |
| G2 | 81.4 deg, 14.04 s |  8.2 deg |
| G3 | 10.9 deg, no crash |  6.8 deg |

Model A4 with the tuning noise seeds of the round at [phi_round, beta_round], max tilt per seed: round 0 (6000/6001) [15.4, 71.7], round 1 (6002/6003) [93.0, 14.2], round 2 (6004/6005) [15.7, 14.1]. In round 2 the noise-free model crashes (81.4 deg) but neither noisy row does, so the tune guard dropped 0 calls.

Guard drops (calls of 51), `both` from the loop json fields `guard_fit` / `guard_tune`: round 0 fit 29 tune 11; round 1 fit 50 tune 6; round 2 fit 48 tune 0. `rom` (finished loop, `results/loop_FBL_FBLrom_ours_strict.json`, same fields; `logs/dryF_rom.log` guard fit lines 14, 21, 26, 31, 36): round 0 fit 8 tune 2; round 1 fit 0 tune 0; round 2 fit 0 tune 0; round 3 fit 0 tune 0; round 4 fit 0 tune 0.

### 4. Real flights (frsim, strict rule), 3-D RMS [cm]

| round | all | without A4 | A1 | A8 | CIRCLE | FIG8 | A4 cell 1 | crashes | A4 max tilt |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 7.15 | 1.86 | 0.92 | 3.00 | 1.47 | 1.35 | 15.56 | 0 | 9.6 |
| 1 | 7.74 | 1.56 | 0.55 | 2.68 | 1.18 | 0.92 | 17.02 | 0 | 8.9 |
| 2 | 7.69 | 1.67 | 0.55 | 2.88 | 1.28 | 0.98 | 16.86 | 0 | 8.3 |

### Three lines
1. **A1 rise:** real, not a model artifact. The frsim noisy A1 J rises from G2 5.2e-5 (std 8e-6) to G3 7.0e-4 (std 3.4e-5), 13 times and far beyond the seed spread; the noise-free frsim cost rises the same way (3.1e-5 to 5.4e-4), and so does the noise-free model cost (2.3e-5 to 4.2e-4). The model follows frsim at G1-G3 (round-0 and fitted beta nearly equal because beta moved 0.01 only); at G0 the model is 7 times above frsim (beta error of round 0). The cause is the other five gains, not kv_xy: G1 with only kv_xy at the G3 value gives no rise (model 1.0e-4, frsim 3.4e-5), G1 with all gains but kv_xy at the G3 value gives the full rise (7.3e-4, 6.7e-4). The rise is in the noise-free cost too, so it is a trade-off made by the tuning step (A1 cost went up while the mean over cells came down), not chaos of the noisy cost.
2. **Fit and A4:** the fit no longer learns. Beta moved +-0.01 in round 0 to 1, 0.0 in round 1 to 2 (best iterate epoch 0 in round 2); errors vs true stay [0.017, -0.422, -0.058, 0.312] (motor lag and plume scale not identified). The model crashes on A4 cell 1 at the fitted beta for G0, G1, G2 (75, 96, 81 deg, onset 13.96-14.04 s) while frsim on P1 does not (8-9 deg), so the guard drops A4 in 29, 50 and 48 of 51 fit calls and the fit runs on 4 cells; rom dropped 8, then 0 in rounds 1-4. At G3 the model no longer crashes (10.9 deg).
3. **Facts for the choice:** (a) the A1 rise is a gain trade-off visible in frsim, so rule B (noise-free A1) did not cause it by chaos; the monitor measures it correctly. (b) The model A4 crash is borderline: at G2 the noise-free model crashes (81 deg) while both noisy rows with the round-2 seeds do not (15.7, 14.1 deg), so drops change from call to call. (c) Real flights: A4 cell 1 RMS 15.6, 17.0, 16.9 cm (no crash, tilt 8-10 deg) dominates the all-cell RMS; the other four cells improved from round 0 to round 1 and slightly worsened in round 2 (without A4 1.86, 1.56, 1.67 cm). (d) Not tested here: whether `rom` shows the same gain-trade-off; whether a fit without the guard (or on noisy A4 rows) would change beta.

## I. F2h-pre fit experiment (read-only; `dryrun/fbl/diag/fit_experiment_F2h.py`, `fitexp_lib.py`; data `dryrun/fbl/logs/f2h/fit_experiment.json`)

Round-0 data of `dryF_both` (5 flights, seeds 100..104, plant P1, same start beta, 50 epochs Adam lr 0.01). True beta = [−0.223, 0.405, 0.262, −0.357]. F0 reproduces the loop r0 beta with diff 0.0.

| variant | final beta | err vs true | L2 err | A4 handling in fit |
|---|---|---|---|---|
| F0 guard drop | [−0.196, −0.026, 0.214, −0.055] | [0.027, −0.432, −0.048, 0.302] | 0.530 | cell dropped in 29/51 calls |
| F1 truncate | [0.083, 0.000, 0.093, −0.087] | [0.307, −0.405, −0.170, 0.269] | 0.599 | cell kept, cut at onset−0.5 s in 2/51 calls (onset 14.06–14.13 s, end 13.56–13.63 s), 0 drops |
| F2 no A4 | [−0.234, 0.103, 0.288, −0.152] | [−0.011, −0.302, 0.025, 0.205] | 0.366 | A4 removed, 0 drops |
| F3 F1 + pass 2 | [0.093, 0.012, 0.132, −0.100] | [0.316, −0.393, −0.130, 0.257] | 0.581 | pass 2: 0 truncations |

Model at G0 with the fitted beta, noise-free task J, ratio model/frsim (frsim P1 J: A1 6.52e-5, A8 6.97e-4, CIRCLE 1.60e-4, FIG8 1.21e-4, A4 2.44e-2):

| variant | A1 | A8 | CIRCLE | FIG8 | A4 | A4 max tilt | A4 crash |
|---|---|---|---|---|---|---|---|
| F0 | 0.59 | 1.33 | 0.85 | 0.83 | 3.12 | 75.3° | yes |
| F1 | 0.05 | 0.88 | 0.31 | 0.16 | 0.96 | 10.1° | no |
| F2 | 1.24 | 1.33 | 1.04 | 1.06 | 1.69 | 13.3° | no |
| F3 | 0.06 | 0.86 | 0.33 | 0.17 | 0.93 | 9.6° | no |

rom loop, beta error vs true P1 per round (L2): r0 0.592 [0.153, −0.455, −0.192, 0.288]; r1 0.440; r2 0.131; r3 0.053; r4 0.119; r5 0.119 (r4 [−0.019, 0.116, 0.019, 0.004]).

(1) Lowest beta error: F2 (L2 0.366; component 2 −0.302, component 4 +0.205); F0 0.530, F3 0.581, F1 0.599. No variant identifies component 2 or 4 (all |err| ≥ 0.20); F1/F3 move components 1 and 3 away from truth (0.31, −0.17) and underpredict J on A1/CIRCLE/FIG8 (ratio 0.05–0.33).
(2) The model does not crash on A4 at G0 with F1, F2, F3 (tilt 10.1°, 13.3°, 9.6°); it still crashes with F0 (75.3°).

## J. F2h fit rule (`both`, per-round A4 decision; code `dryrun/loop_lib.py` flag `DIFFCOTUNE_FIT_RULE_A4`, backup `.before_F2h`; commits `19a5f743`, `80c9c659`, `b1edb4e9`)

**Rule (planning decision 20 Nov, `both` only, OFF by default, ON in the four `*_both` job jsons):** at the start of each round's beta fit the model is run noise-free on every A4 cell of the fit set at the current beta and the round's gains. Crash (tilt ≥ 45°, 0 < t ≤ scenario_s) → this round's fit excludes all A4 cells; no crash → A4 stays in, with the F2f per-call guard. Log line per round `F2h fit: A4 excluded|included (model A4 max tilt X deg)`. Tuning step and its guard unchanged.

**Tests:** (a) `regressF2` S0 and S2, flag OFF: max abs diff 0.0 in phi, psi, psi_after_fit, real_cost, tune_J_best, structure all true. (b) base round 0 (1477 fields) and rom round 0 (1495 fields), flag OFF: max abs diff 0.0. (c) `fbl/test_fit_rule_F2h.py` 7/7 (`logs/f2h/test_c_fit_rule.log`): crash case → A4 excluded, fitted beta equals the F2 beta of `c9061854` (diff 0.0); no-crash case → identical to the current code (3 epochs, diff 0.0); no A4 in the fit set → no-op; flag OFF by default.

**`dryF_both` from scratch (rule B + F2h fit rule, 01:59–04:23 on 21 Nov, rc 0; frsim plant P1; old A8 cell 8 s × 2 passes).** Real 3-D RMS [cm]:

| round | all 5 | w/o A4 | A1 | A8 | CIRCLE | FIG8 | A4 | F2h decision (model A4 tilt) | beta L2 err | fit drops | tune drops | crashes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 7.15 | 1.86 | 0.92 | 3.00 | 1.47 | 1.35 | 15.56 | excluded (64.3°) | 0.366 | 0 | 0 | 0 |
| 1 | 6.96 | 1.55 | 0.64 | 2.63 | 1.17 | 0.94 | 15.25 | included (13.8°) | 0.516 | A8 21, A4 2 | A8 51, A4 28 | 0 |
| 2 | 6.84 | 1.62 | 0.32 | 2.84 | 1.16 | 1.00 | 14.94 | included (27.4°) | 0.514 | A8 51, A4 44 | A8 51, A4 29 | 0 |
| 3 | 6.69 | 1.54 | 0.27 | 2.68 | 0.97 | 1.13 | 14.64 | included (33.7°) | 0.475 | A8 43, A4 4 | A8 51, A4 21 | 0 |
| 4 | 6.61 | 1.52 | 0.27 | 2.69 | 0.99 | 0.98 | 14.46 | included (23.1°) | 0.529 | A8 51, A4 42 | A8 51, A4 50 | 0 |
| 5 | 5.32 | 1.51 | 0.22 | 2.68 | 1.15 | 0.75 | 11.52 | (no fit after the last round) | 0.529 (carried) | – | – | 0 |

Beta L2 error, rom for comparison: 0.592, 0.440, 0.131, 0.053, 0.119, 0.119. **Success criterion:** beta error falls over the rounds: not met; final all-cell RMS below 7.15 cm: met (5.32).

**Stop rules (`logs/f2h/rule_check.json`, frsim A1, plant P1, at each round's start gains):** noise-free J 6.5e-5, 2.3e-5, 4.5e-6, 1.1e-6, 9.6e-7, 4.0e-7; noisy J (seeds 6000/6001) 7.6e-5, 3.7e-5, 1.6e-5, 1.1e-5, 1.2e-5, 8.2e-6. Rule-B harm: not triggered (the noisy J rose r3→r4, the noise-free J fell). All-cell RMS rose 2 rounds in a row: never.

**`rtestF_both`:** PREVIEW PASSED (rc 0). **`gate9F_both`: FAIL (rc 1, 05:07)**: rounds 0–5, every row PASS or dropped/replaced except the round-5 A4 sysid row: fwd 3.74631 vs fd 3.75034, rel 1.1e-3 > TOL 1e-3 (not a rule-B row, not a guard-dropped cell). Tolerance unchanged, not rerun.

**A8 in the model at the loop's beta (read-only, `diag/a8_model_F2h.py`, `logs/f2h/a8_model.json`; noise-free model A8 at each round's start gains).** Old cell (8 s × 2 passes, 18 s) vs new lab cell (6 s × 4 passes, 26 s); tilt [°] / crash:

| round | beta before fit, old | after fit, old | after fit, new | true P1 beta, old | true P1 beta, new |
|---|---|---|---|---|---|
| 0 | 12.7 / no | 12.1 / no | 11.9 / no | 10.2 / no | 10.6 / no |
| 1 | 12.3 / no | 60.5 / yes (onset 6.06 s) | 159.3 / yes (5.06 s) | 10.4 / no | 10.7 / no |
| 2 | 49.6 / yes | 58.1 / yes | 132.0 / yes | 10.5 / no | 11.2 / no |
| 3 | 58.0 / yes | 47.6 / yes | 108.2 / yes | 10.4 / no | 11.5 / no |
| 4 | 47.3 / yes | 110.7 / yes | 131.6 / yes | 10.3 / no | 11.4 / no |
| 5 | 67.4 / yes | 67.4 / yes | 154.4 / yes | 9.9 / no | 13.0 / no |

## K. A8 lab standard in the worktree (21 Nov, user decision)
`simulator/frsim/scenarios/cells.py` `A8[0]`: `dict(dz=0.375, span=1.0, duration=8.0, settle=2.0, passes=2)` → `duration=6.0, passes=4` (copied from the main checkout, identical; backup `cells.py.before_F2i`; `simulator/` is untracked). What changes: A8 `scenario_s` 18.0 → 26.0 s (n_ticks 34500, +44 %); the other four tuning cells are unchanged (A1 15.0, CIRCLE 9.06, FIG8 11.06, A4 15.0 s). Every finished result in this report (all `dry5`/`dryF`/`regressF2`/gate numbers, the three per-variant gain sets below) was made with the OLD A8 cell and does not reproduce with the new one; `regressF2`, base/rom r0 diff-0.0 tests and the gates would have to be re-referenced for any rerun. A8 is the longest cell, so the per-epoch time of the tuning step and the fit grows.

## L. F2g rule B (decision 19 Nov)
**Rule:** for variant `both` only (`DIFFCOTUNE_NOISEFREE_TASK_CELLS=A1`) the A1 tuning entry uses the noise-free task cost (value and gradient); the beta fit, other cells, real flights, scoring and test evaluation are unchanged. Monitoring `noisy_cells_J` is value only (verified bit-identical tuning calls).
**Why:** the noisy A1 cost of `both` is chaotic in frsim and model (J jumps 5–10 % for perturbations down to 1e-12, FD scales 1/h, tangent 1e8–1e20, nearly all in kv_xy); gateF_both failed on that row. The later stop diagnosis (section H, `9c05826a`) showed the in-loop A1 rise is a noise-free gain trade-off (frsim A1 J 5.2e-5 → 7.0e-4 G2→G3), not chaos.
**Scope:** `both` only; code `loop_lib.py` (`RULE_B_CELLS`, `rule_b_seeds`, `Pool.noisy_cells_J`), `gate9F.py` (noise-free A1 row checked instead of the noisy one), `mk_f2.py` flags, backups `.before_F2g`.
**Tests:** a regress S0/S2 diff 0.0; b base r0 diff 0.0 (1477 fields); c `test_rule_b_F2g.py` 7/7; d `gateF_both` PASS with rule B.
**First `dryF_both` run (rule B only, stopped after round 2 at the noisy-A1 two-rise rule):** real 3-D RMS 7.15, 7.74, 7.69 cm (1.86, 1.56, 1.67 without A4), no crashes; fixed-seed noisy A1 J 8.66e-5, 1.29e-4, 7.60e-4; A4 fit drops 29, 50, 48 of 51; tune drops 11, 6, 0. The per-round tables of the completed run with the F2h fit rule are in section J.

## M. Final per-variant lab-ready tables (old A8 cell; frsim plant P1; best round = round 5 for all three)
Gains = default × exp(phi); defaults 14.0, 9.5, 12.0, 11.25, 5.4, 12.0.

| gain | default | base | rom | both |
|---|---|---|---|---|
| kp_xy | 14.0 | 42.72 | 34.52 | 19.01 |
| kv_xy | 9.5 | 9.51 | 10.32 | 11.92 |
| ki_xy | 12.0 | 36.62 | 29.59 | 14.55 |
| kp_z | 11.25 | 34.33 | 13.29 | 18.80 |
| kv_z | 5.4 | 16.48 | 10.45 | 8.82 |
| ki_z | 12.0 | 36.62 | 21.04 | 12.77 |

base phi = [1.116, 0.001, 1.116, 1.116, 1.116, 1.116] = 5 × log 1.25 on five gains (the ±25 % per-round limit at its maximum in each of the five rounds).

Real 3-D RMS [cm], round 0 → round 5 (flown with the final gains):

| variant | all 5 | w/o A4 | A1 | A8 | CIRCLE | FIG8 | A4 | beta L2 err r0 → r5 | crashes |
|---|---|---|---|---|---|---|---|---|---|
| base | 7.85 → 2.36 | 1.88 → 0.90 | 0.30 → 0.14 | 3.17 → 1.69 | 1.47 → 0.50 | 1.35 → 0.37 | 17.15 → 4.95 | 0.68 → 0.184 | 0 |
| rom | 7.01 → 2.76 | 1.66 → 0.99 | 1.28 → 0.66 | 2.32 → 1.54 | 1.47 → 0.84 | 1.35 → 0.61 | 15.32 → 5.86 | 0.592 → 0.119 | 0 |
| both | 7.15 → 5.32 | 1.86 → 1.51 | 0.92 → 0.22 | 3.00 → 2.68 | 1.47 → 1.15 | 1.35 → 0.75 | 15.56 → 11.52 | 0.366 → 0.529 | 0 |

Guard drops (fit / tune, summed calls over the rounds): base 0 / 0, rom 8 / 2 (round 0 only), both 258 / 332 (A8 and A4).
