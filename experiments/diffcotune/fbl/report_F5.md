# F5: frozen simulator in the FBL checkout, confirmation gates, FBL test-flight plan, worker plan, housekeeping — 3 Dec 2026

Frozen: KD as packaged, `FREEZE_PACKAGE_KD.json` sha256 `71d07048b3163ee106d6fc850324a7882a0e591a22cbbff1c9900f3a40da9806`, pinned commit `405091a6` of `desk/s1-audit` (read only; merge list `AUDIT/11_merge_instructions.md`). Nothing was written in the audit worktree. Nothing flown, no hardware command.

## a. The frsim of this checkout is now the frozen one
| check | result |
|---|---|
| source | `git archive 405091a6 simulator/frsim` (28 files), installed by `install_frozen_frsim.sh`; the previous frsim is kept as `simulator/frsim.before_freeze_F5` (untracked; its `sensors.py`, `vehicle.py`, `config.py`, `episode.py` carried the old FBL / F2c changes, 70-267 changed lines each, superseded by the frozen files) |
| merge-list hashes | `episode.py` `7b2b7ec9…f762` OK, `config.py` `da51d3ea…2e69` OK (sha256 -c) |
| whole tree against the frozen export | **27 of 28 files byte-identical; only `controllers.py` differs**; manifest of all 28 hashes: `FROZEN_FRSIM_SHA256.txt` (`controllers.py` here `5579814e…`, frozen `10dbb6b2…`) |
| the FBL variant lines | the whole difference (`diff`): `import os` and 4 lines in `controllers.py:132-137` inside the FBL branch of `configure()`: `_fbl_variant = os.environ.get('FRSIM_FBL_VARIANT', 'both')`; `if _fbl_variant != 'both': omar.fbl.dw_en = 0 if 'base' else 1; omar.fbl.nn_en = 0`. With the env unset or `both` nothing changes; `rom` / `base` only set the two FBL residual switches. (`kd_fbl_variant.patch`) |
| eq_check, all options off, same firmware build, frozen export vs this frsim (`eq_check_fbl.py`, log `eq_check_fbl.log`; own path, the audit's `eq_check.py` is not used) | episodes A8 S1, A4 S3, A8 S0, A4 S2 (seed 3) and FBL A1 / A4 / A8: **IDENTICAL** (state-trace sums and RMS bit for bit) with the variant env unset and with `both`; with `rom` / `base` only the three FBL episodes differ (the variants), S0-S3 unchanged |
Nothing in the frozen package changed. The old S0 / S2 regress, F2 queue results etc. were produced on the old frsim and are not touched.

## b. Confirmation gates on the frozen frsim
| gate | result |
|---|---|
| forward gate, model vs frozen frsim (KD, FBL on the estimator path), 3 variants x 7 cells x 2 rows, tolerance 0.5 % | **41 / 42, the same numbers as before to the last digit** (difference of every relative error, model RMS and frsim RMS between the old and the frozen run: 0.0): `both` 14/14 (worst 0.239 %), `rom` 14/14 (0.239 %), `base` 13/14 (base A1 KDfit 0.59 %, the accepted known item, `report_F4_steps2_3.md`); max position difference 2.1 mm. `forward_check_fbl_r33_frozen.json` |
| gradient spot check over a WHOLE scenario (A1 whole, not truncated; reverse mode vs central finite difference along the gradient, h 1e-8, tolerance 1e-3) | task cost (6 gains): relative difference **6.0e-8 PASS**; sysid cost (4 beta): **2.8e-7 PASS**; RSS 2.1-2.3 GB. `gradient_check_fbl_r33_A1_whole.json` |

## c. FBL test-flight plan (draft card, nothing flown): `experiments/diffcotune/lab/FBL_TESTFLIGHT_CARD_DRAFT.md`
Replaces "list the real FBL flights": the 10-24 / 10-26 flights ran older code (before the 4 Nov change to the authors' code) and cannot validate the simulator or start the tuning. Summary of the card:
| item | content |
|---|---|
| image | `fbl_v2b_candidate.bin`, sha256 `87bd963e8299ff6a4bda7dd190355651df7da4e905d90c505bd4cd663b299be4` (4 Nov 20:57), from `~/Desktop/fbl_v2b_firmware` (= `fbl_v2` authors-aligned + timing counter + cached ROM grid). **No git commit exists for the firmware tree**; identity = sha256 + `fbl_v2_vs_flown.diff` (577 lines) + `fbl_v2b_vs_v2.diff`. Desk proof: `fbl_law.c/h` and `fbl_residual.h` byte-identical to the source of the simulator build behind the frozen frsim, `fbl_residual.c` / `controller_omar_indi.c` differ by the v2b additions only; lab proof: `fbl_bench_check_v2.py` reads `ctrlFbl.t_us_max`, which exists only in this image family |
| same image as S0-S3? | the lab addendum of 18 Nov names it the image of record on both drones; **not checkable offline [open]**. If the bench check passes on both: no flash, S0-S3 unaffected (FBL `en 0` for them). If not: flash after the last S0-S3 flight, run the card, switch back (`FBL_FLASH_CARD.md`), never between S0-S3 flights of a round |
| variant / gains | `both` (authors' structure: inner 1, cd 0.55, dw_en 1, nn_en 1), preset 1 (kp_xy 14, kv_xy 9.5, ki_xy 12, kp_z 11.25, kv_z 5.4, ki_z 12), `lab/FBLboth/round_0/gains.yaml` from `round.py --init`; preset 1 has never flown on this code |
| order | solo hover, CIRCLE, FIG8 (solo), then A4 cell 1, A8, A1 (two drones); one flight each; stop at the 25 deg / 0.5 s trip, floor contact or a clear growing oscillation, no next scenario, no repeat |
| known steps | uSD count < 85 and `check_usd_deck.py`, `usd_fbl_v2_config.txt`; priming after every cf5 power cycle with `fbl_prime_v2b.py` (not `fbl_prime_controller.py`: wrong for this image); `check_active_controller.py` after a flash; `fbl_bench_check_v2.py` < 1000 us; `preflight.py`; estimator toggle after a crash; explicit scenario-to-file assignment |
| use afterwards | (1) does FBL fly fine (criteria: planning agent / user), (2) replay in the frozen frsim (`kd_replay.py`), (3) the same five flights are the round-0 flights of the FBL tuning (`fbl_round_adopted.sh both 0 …`) if 1 and 2 are fine |
Only existing scripts are used. Open points listed in the card: image on the drones today, safety of preset 1 on the new code, pass criteria.

## d. Worker plan for a production FBL round next to the S0-S3 rounds
Measured (frozen-model code, one worker, whole scenarios, reverse mode, `f4_mem_probe.py`): peak RSS **2.7 GB (A8, 1 row) / 2.8 GB (A8, 2 noise rows)**, A1 about 2.1-2.3 GB; the round with 2 workers ran at about 2.8 GB RSS each. Budget per FBL worker: **3.0 GB**. S0-S3 rounds: 4.5-5.8 GB each (audit). Rule: keep MemAvailable >= 8 GB. `DIFFCOTUNE_POOL=<n>` sets the workers, `MemoryMax` = n x 3.2 GB.
| S0-S3 rounds running (30 GB machine, worst case 5.8 GB each) | free after the 8 GB floor | FBL workers | expected FBL round time (wave model: 5 scenarios over n workers, 29 min per wave, from the measured 87 min with 2 workers) |
|---|---|---|---|
| 0 | about 22 GB | 5 (one per scenario, 15 GB) | about 30 min |
| 1 | about 16 GB | 5 | about 30 min |
| 2 | about 10 GB | 3 | about 60 min |
| 3 | about 4.6 GB | 1 | about 2.4 h |
| 4 | none (-1 GB) | 0: FBL waits | - |
Measured is only the 87 min round with 2 workers (fit 40 min, tune 46 min, preview 69 s); the other times are the wave model and ignore CPU contention (22 cores). Recommended: FBL rounds run when at most two S0-S3 rounds are active (3 workers, about 1 h), or alone with 5 workers (about 0.5 h). The memory watchdog (kill only the newest job below 3 GB) and the `sim-*` / lab-lock pause logic of `regress_chain.sh` apply unchanged.

## e. Housekeeping
| item | action |
|---|---|
| 63 untracked `.before_*` backups (f2.sh, f2_jobs.txt, jobs_*.json, loop_lib.py, gate9F.py, resume scripts, ...) | 50 had content identical to a committed version (checked by git blob hash): **deleted** (49 files were still present); the 13 that exist in no commit (all small) **committed** |
| `experiments/diffcotune/cache/A8_duration6.0_dz0.375_passes4_settle2.0_span1.0.npz` | **committed** (the other cell caches are tracked; it is the cache of the new A8 cell) |
| `loop_S0_ours_strict.json`, `loop_S2_ours_strict.json` (the accepted 6-round references of 30 Nov, modified in the tree, never committed) | **committed** (`91c54ed7`) |
| other untracked run logs (about 110 entries: `logs/…`, `*.A8old`, pid files, `leak/leakcheck.pid`) | left as they are, not part of this request |
