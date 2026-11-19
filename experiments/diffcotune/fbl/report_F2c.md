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
