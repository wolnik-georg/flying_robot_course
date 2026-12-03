# Session card: round 1 of S0-S3 (frozen-simulator gains) + FBL test flights. PREPARED, NOT FLOWN (the user gives the go and the date)

Written by the lab agent (laptop), 3 Dec 2026. Proven scripts only: `lab_run.sh prep / flights / solo`, `fly_file.py`, `check_usd_deck.py`, and the FBL scripts of `lab_fbl/FBL_TESTFLIGHT_CARD.md`. No new scripts.
Source of the gains: `~/Desktop/frc_desk_s1gap/experiments/desk_s1_gap/results/kd80/r0/<C>/` (sim commit `3f836f16`, REPORT_80). Round 1 restarts from the DEFAULT gains (round 0) with the frozen simulator.

## 0. Files (byte-verified copies, sha256 source = copy)
`experiments/diffcotune/lab/kd_round1/<C>/round_0|round_1/gains.yaml`
| C | round_0 (defaults) | round_1 |
|---|---|---|
| S0 | `ff01a61d6e3b80baed70cf908c89f31cd7c2e7440fb1ae2a4f560829f83026de` | `f2e955bba46af3bbc34c13ed9121506edec1335f0797923a2a9e9fc3d31d8599` |
| S1 | `2c3a4fc88e05772cf8768b71bb617f0de8d0b7087a30e540fe9aaefeb58b51ad` | `06fa86d8dea6dc6070da5fc6e1f0722652e3fcf6b5412bd6b7c87615eaa66fe4` |
| S2 | `644e0e7222b2afdbd3f3c5f52e5458ce5c10121a08e039639d80facababa263f` | `061808bcee2dc0705e7de8765ed4a206c3a5a075b70db952fd333c3ca1c11c99` |
| S3 | `b1961b1b9ea7e54308e232b37fdf23c6aac25e14e752c5874392dbd6992a0d37` | `4c51bc83524ae1a03363fe2f92fe5ade7d0b5fc0116f7a2ed026dc52684756d0` |

Round-1 values (default in brackets: Kpos_P 7.0, Kpos_D 4.0, Kpos_Iz 1.5, KR_xy 0.007, Kw_xy 0.00115, KI 0.03):
| C | Kpos_Px,y / Kpos_Pz | Kpos_Dxy / Dz | Kpos_Iz | KR_x | Kw_xy | KI |
|---|---|---|---|---|---|---|
| S1 | 7.70 / 6.48 | 3.6 / 4.4 | 1.65 | 0.00671 | 0.001265 | 0.027 |
| S3 | 7.70 / 7.70 | 3.6 / 4.4 | 1.65 | 0.00703 | 0.001265 | 0.027 |
| S0 | 6.30 / 7.70 | 3.6 / 4.4 | 1.487 | 0.0077 | 0.001265 | 0.027 |
| S2 | 6.30 / 7.70 | 3.6 / 4.4 | 1.65 | 0.0077 | 0.001191 | 0.027 |
Simulator preview: S0 A1 predicts a tilt event (new set 11.7 cm tilt; the best flown set shows it too). Extra care on S0 and S2 A1.

FBL bundle: the 19 files of `experiments/diffcotune/lab_fbl/` (commit `d696375e` of `feature/diffcotune-fbl`, table with sha256 in `lab_fbl/README_LAB_FBL.md`).

## 1. Before the session (once, lab PC)
| # | Do |
|---|---|
| 1 | `cd ~/flying_robot_course && git pull && git log --oneline -1` |
| 2 | `sha256sum experiments/diffcotune/lab/kd_round1/S*/round_*/gains.yaml` must print the 8 sums of section 0 (S0 r0, S0 r1, S1 r0, ...) |
| 3 | `export GAINS_ROOT=$PWD/experiments/diffcotune/lab/kd_round1` and `export YAML=$(readlink -f $(ros2 pkg prefix crazyflie)/share/crazyflie/config/crazyflies.yaml)` (same shell for every command below) |
| 4 | **uSD files on BOTH cards: < 85 each (never 100).** `python3 flying_drone_stack/tools/usd_card_count.py /media/<user>/<CARD>`; archive older files only after they are copied byte-verified (`copy_usd_log.py`). Budget per controller: about 6 files on cf5 and 4 on cf_second plus the gate-test files of each `prep` (runTag 888; archive them as `prep` reminds, `usd_card_count.py --expect 0`). 4 controllers x 2 preps = 8 gate files per card: archive between controllers |
| 5 | uSD config v3 stays (115 variables, image `a152c922...` on both drones; nothing to change). `python3 flying_drone_stack/tools/check_usd_deck.py <cf5 uri>` and `<cf_second uri>` (CS2 stopped; `canLog 1`; `usd.bcUSD` MISSING is the known harmless case) |
| 5b | Check both uSD cards: `config.txt` is config v3 (96 + 19 = 115 variables, buffer 16384), the same file on both drones; if the top drone has another config, copy the v3 `config.txt` from the `experiments/diffcotune/lab/chirp_session/` package (`PACKAGE_MANIFEST.md:8`) and note it in the session log |
| 6 | **FRESH batteries** (rest >= 4.1 V; swap if either drone < 4.0 V) and **swap after every 2 flights**; after every swap on cf5 the readback again (`python3 experiments/diffcotune/lab/apply_gains.py readback --uri <cf5 uri> --fragment $GAINS_ROOT/<C>/round_<n>/gains.yaml --strategy <C>`, CS2 stopped) |
| 7 | Pad check: `python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --check --pad <x> <y> --yaml $YAML`, same for `FIG8`; mocap calibrated; hand on the abort |
| 8 | **Output folder of this session: `experiments/logs/usd_merged/rounds_kd/<C>/round_N` (new root, N = 1 for the round-1 flights, round_0 for the defaults baseline). NEVER `experiments/logs/usd_merged/rounds/` or `rounds_v2` / `rounds_v21`: they hold old v1/v2 flights (11-21/24) and must not be written to or mixed with.** `lab_run.sh` writes nothing there; the folder is chosen only by the `-o/--out` argument of `flying_drone_stack/tools/merge_usd_logs.py` and by the `<logs folder>` argument of the desk step (`audit_round_adopted.sh <C> <round> <logs folder> <state dir>`). Raw copies of the cards go to `experiments/logs/usd_raw/<date>/` with a new tag (e.g. `kd1S1r1`), not the old tags |

## 2. Block 1: S0-S3 round 1. ORDER S1, S3, S0, S2
Per controller `<C>` (repeat the whole table for each, in this order):
| # | Do |
|---|---|
| 1 | `DRY=1 experiments/diffcotune/lab/lab_run.sh prep <C> 1` (no hardware; merges round 1 into the yaml) |
| 2 | `experiments/diffcotune/lab/lab_run.sh prep <C> 1` (follow its prompts: launch CS2, stop CS2; readback, controller 9 x2, uSD decks, DShot RPM for S1/S3, gate test) |
| 3 | archive the gate test files (runTag 888) on both cards, `usd_card_count.py --expect 0` |
| 4 | fly, one after the other, hand on abort: A1 `ros2 run crazyflie_examples run_formation --scenario A1 --dz 0.375 --hold 15.0 --height 0.5 --auto-center --yes`; A8 `... --scenario A8 --dz 0.375 --passes 4 --height 0.5 --auto-center --yes`; A4 `... --scenario A4 --dz 0.4 --speed 0.35 --offset 0.125 --motion line --rotate 90 --height 0.5 --auto-center --yes` |
| 5 | stop CS2, `experiments/diffcotune/lab/lab_run.sh solo <C> 1` (cf_second off; **the readback must pass**, otherwise stop) |
| 6 | relaunch CS2: `python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --yaml $YAML`, then `python3 experiments/diffcotune/lab/fly_file.py --cell FIG8 --yaml $YAML`; stop CS2 |
| 7 | baseline on the defaults: `experiments/diffcotune/lab/lab_run.sh prep <C> 0` (cf_second on again), then `experiments/diffcotune/lab/lab_run.sh solo <C> 0` (readback must pass), then ONE CIRCLE `python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --yaml $YAML`; archive the gate files |
| 8 | note every flight in section 4 |
**Stop rule for a controller:** 25 deg / 0.5 s trip (|roll| or |pitch|), floor contact (z < 0.25 m), or a growing oscillation: stop THAT controller, note it, go on with the next. After a crash: estimator toggle 1 -> 2 before the next take-off; `S0_LAB_CARD.md` rule "stop after 2 crashes" stays. INDI always has a small wobble: only a clear growing shake counts (about 22 deg / 530 deg/s within about 1 s). Flights of Block 1 per controller: 6 (A1, A8, A4, CIRCLE, FIG8, baseline CIRCLE), 24 in all.

## 3. Block 2: FBL test flights (follow `experiments/diffcotune/lab_fbl/FBL_TESTFLIGHT_CARD.md` as written; read its header first)
Only after the LAST S0-S3 flight. Stop at the first problem (trip, floor contact, growing oscillation): no repeat that day.
| # | Do (CS2 stopped unless noted) |
|---|---|
| 1 | **No flash needed: both drones hold `a152c922` (fbl_v2b + DShot + usd128).** Bench, props off: `python3 flying_drone_stack/tools/fbl_bench_check_v2.py <cf5 uri> --props-off` (60 s) confirms it: PASS (`ctrlFbl.t_us_max` < 1000 us) = fly. **Flash `fbl_v2b_candidate.bin` (sha256 `87bd963e8299ff6a4bda7dd190355651df7da4e905d90c505bd4cd663b299be4`) only if the bench check fails**, with `experiments/diffcotune/lab_fbl/FBL_FLASH_CARD.md` (FBL uSD config `flying_drone_stack/tools/usd_fbl_v2_config.txt` on the cf5 card, `check_active_controller.py <uri> 9`) |
| 2 | FBL preflight is desk-only and already passed: do not run it on the lab PC |
| 3 | `python3 experiments/diffcotune/lab_fbl/session.py switch --to FBL --variant both --solo --yaml $YAML --uri <cf5 uri> --fragment experiments/diffcotune/lab_fbl/FBLboth/round_0/gains.yaml` prints the steps; there is NO solo tool for FBL: set `enabled: false` of cf_second **by hand** in `$YAML`, then `python3 flying_drone_stack/tools/lab_check_strategy.py <crazyswarm2 dir>` |
| 4 | **Prime cf5 after EVERY cf5 power cycle** (CS2 stopped): `python3 experiments/diffcotune/lab_fbl/session_helpers/fbl_prime_v2b.py prime --uri <cf5 uri> --fragment experiments/diffcotune/lab_fbl/FBLboth/round_0/gains.yaml` (preset 1: kp_xy 14.0, kv_xy 9.5, ki_xy 12.0, kp_z 11.25, kv_z 5.4, ki_z 12.0; en 1, inner 1, cd 0.55, dw_en 1, nn_en 1). Not `fbl_prime_controller.py` |
| 5 | Order: solo hover `ros2 run crazyflie_examples simple_flight -- --trajectory hover --duration 15 --height 0.5`; CIRCLE and FIG8 (`fly_file.py --cell ...`); switch back (cf_second `enabled: true` by hand, `session.py switch --to FBL --variant both ...`, readback); A4, A8, A1 as in Block 1 step 4 |
| 6 | Hand on the abort for every take-off and landing: the image has no tilt latch, rate limit or NaN trip |
| 7 | Only if a flash was needed (bench check failed): flash back to `fbl_v2b_dshot_usd128_candidate.bin` (sha256 `a152c92219fc15f2d6bb12532714248eb27c293dcf07b4680b54c19eb4f86d06`) with `FBL_FLASH_CARD.md` and restore config v3 on both cards |
Known notes (dry test): `apply_gains_fbl.py merge` writes `en/inner/dw_en/nn_en` as floats (`1.0`); `merge` only touches the cf5 `ctrlFbl` block.

Note: test flights use the current `lab_fbl` bundle (fixed preset gains). Before the first FBL TUNING round, the bundle is replaced by the ported one from `feature/diffcotune-fbl` (ours21, 70 deg); not needed for this session.

## 4. Flight notes (one row per flight; uSD files assigned to flights explicitly, never by arrival order)
| # | block | C / scenario | battery pack | start V | time | seen (calm / wobble / growing / trip / floor) | ok / stop | cf5 file | files cf5 / cf_second |
|---|---|---|---|---|---|---|---|---|---|
| 1 | | | | | | | | | |
| 2 | | | | | | | | | |
(24 rows for Block 1, up to 6 for Block 2)

## 5. After the session
Per flight: number, controller, scenario, time, ok/stop (section 4). Check the uSD file sizes on both cards (a 0-byte file = not closed). The user brings the cards to the desk PC; copy byte-verified with `copy_usd_log.py` to `experiments/logs/usd_raw/<date>/` (uSD only, never radio CSVs). Commit only the session note, explicit paths, no trailer. The lab lock is removed only by the user.
Output folder, again: merge the files of each controller and round only into `experiments/logs/usd_merged/rounds_kd/<C>/round_N` (`merge_usd_logs.py ... -o experiments/logs/usd_merged/rounds_kd/<C>/round_N/<scenario>.csv`), check first that the target folder does not exist yet (`ls experiments/logs/usd_merged/rounds_kd/<C>`); the old `usd_merged/rounds/<C>/round_1` etc. stay untouched.
