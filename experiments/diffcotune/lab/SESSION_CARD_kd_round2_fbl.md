# Session card: S0-S3 round 2 (frozen simulator KD) + FBL test flights. PREPARED, NOT FLOWN (the user gives the go and the date)

Written by the lab agent (laptop), 2 Dec 2026. Only proven scripts: `lab_run.sh prep / flights / solo`, `fly_file.py`, `check_usd_deck.py`, the FBL scripts of `FBL_TESTFLIGHT_CARD_DRAFT.md`. No new scripts. Sources: `~/Desktop/frc_desk_s1gap/experiments/desk_s1_gap/REPORT_79.md` sections 4-5 (sim commit `069e6d44`), `experiments/diffcotune/lab/S0_LAB_CARD.md` (rules), `FBL_TESTFLIGHT_CARD_DRAFT.md` (FBL worktree `~/Desktop/flying_robot_course_fbl`, branch `feature/diffcotune-fbl`, commit `9ab4c355`).

## 0. Open points to settle BEFORE the session (not mine to decide)
1. **FBL files are not on `feature/auto-tuning`.** The lab PC pulls this branch. These files of the FBL block exist only in the FBL worktree: `experiments/diffcotune/lab/session_helpers/fbl_prime_v2b.py`, `experiments/diffcotune/fbl/apply_gains_fbl.py`, `experiments/diffcotune/lab/FBLboth/round_0/gains.yaml` (not even there: the draft says `round.py --init` writes it). `docs/fbl/FBL_FLASH_CARD.md` and `FBL_LAB_CARD.md` named by the draft were not found in either tree. Present on this branch: `fbl_bench_check_v2.py`, `usd_fbl_v2_config.txt`, `fbl_prime_controller.py` (which the draft says FAILS on image `fbl_v2b` at `ctrlFbl.z_on`), `session.py`, `preflight.py`, `fly_file.py`, `lab_check_strategy.py`, the image `fbl_v2b_candidate.bin` (sha256 `87bd963e...9be4`, checked on the laptop). Block 2 cannot run from a plain `git pull` of this branch; the planning agent decides how the missing files reach the lab PC.
2. **Which uSD config for Block 1.** Both cards carry config v3 (115 variables, needs the patched image `a152c922...` which is on BOTH drones since 28 Nov; G8 was never run). The earlier S0-S3 rounds logged the study config (96 variables). Backups: `~/chirp_backup/THESIS1/config.txt.study96` and `~/chirp_backup/THESIS2/config.txt.study96` (sha256 `d247134c...`). Whether the round analysis (`audit_round_adopted.sh`, `merge_usd_logs.py`) takes v3 files is not stated: planning agent decides keep v3 or restore study96 (restore with `restore_study_sd_config.py` or a `cp` + sha256).
3. **Image on the drones for Block 2.** Today both drones hold `fbl_v2b_dshot_usd128_candidate.bin` (sha256 `a152c922...`, 9e133f76 + uSD patch), not `fbl_v2b_candidate.bin` (`87bd963e...`). Block 2 step 1 (bench check `fbl_bench_check_v2.py`) decides: PASS = no flash; otherwise the draft says flash `fbl_v2b_candidate.bin` AFTER the last S0-S3 flight of the day, with the FBL uSD config (96 variables, `usd_fbl_v2_config.txt`) on the cf5 card (the patched image and v3 are not needed for it). Never flash between S0-S3 flights.
4. Flights per battery pack are not stated in the protocol (`S0_LAB_CARD.md` rules). Rule used on the 30 Nov ladder (planning agent): swap every 2 flights. Protocol rule always: fresh packs, rest >= 4.1 V, swap if either drone < 4.0 V.

## 1. Files for this session (byte-verified copies, sha256 before = after)
Source `~/Desktop/frc_desk_s1gap/experiments/desk_s1_gap/results/kd79/dry/<C>/round_2/gains.yaml` -> `experiments/diffcotune/lab/kd_round2/<C>/round_2/gains.yaml`:
| C | sha256 |
|---|---|
| S0 | `f944f3378b1d1686273568f47d40d4b064782ecbecadd6561fe43b7871209cc7` |
| S1 | `4c4856dfe480bcfa8d7078545b0fe66423270514c3a8d216e1f720707e420133` |
| S2 | `dc5e301e1d2c4d567293e63494e38c121d4da32f3fd8a3745f0ec0e77c0a07d3` |
| S3 | `1de0a701239f662b237dd4f4a529cd7b56f39d324576267667cdce93ff0d014d` |
Check on the lab PC after `git pull`: `cd ~/flying_robot_course && sha256sum experiments/diffcotune/lab/kd_round2/S*/round_2/gains.yaml` (must print the four sums above). Values (REPORT_79 section 4): steps 0.9-1.1 of the round-1 gains.

## 2. Before the session (once)
| # | Do |
|---|---|
| 1 | `cd ~/flying_robot_course && git pull && git log --oneline -1`; the sha256 check of section 1; `export GAINS_ROOT=$PWD/experiments/diffcotune/lab/kd_round2`; `export YAML=$(readlink -f $(ros2 pkg prefix crazyflie)/share/crazyflie/config/crazyflies.yaml)` |
| 2 | **uSD file count on BOTH cards (< 85 each, never 100):** put each card in the laptop or PC, `python3 flying_drone_stack/tools/usd_card_count.py /media/<user>/<CARD>`; archive older files on the card after checking they are copied (byte-verified, `copy_usd_log.py`). Expected use: each `prep` leaves one gate test file (runTag 888) per card (archive them before the flights, as `prep` reminds), each two-drone flight 1 file per card, each solo flight 1 file on cf5: about 6 files per controller on cf5 and 4 on cf_second. The 30 Nov ladder files (cards THESIS1: L5, L6; THESIS2: L1-L3) are copied in `experiments/logs/usd_raw/2026-11-30/` and may be archived. Config on the cards: see open point 2 |
| 3 | `python3 flying_drone_stack/tools/check_usd_deck.py <cf5 uri>` and `<cf_second uri>` (CS2 stopped; `canLog 1`; `usd.bcUSD` MISSING is the known harmless case) |
| 4 | Pad check: `python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --check --pad <x> <y> --yaml $YAML`, same for `FIG8` (default pad cf5 (0.0, 0.3); FIG8 accepted at 0.32 m from the parked cf_second) |
| 5 | Fresh batteries (rest >= 4.1 V; swap if either drone < 4.0 V), mocap calibrated, hand on the abort |

## 3. Block 1: S0-S3 round 2. ORDER S1, S3, S0, S2 (INDI first)
Per controller C (repeat the whole block for each, in this order; `<C>` and the gains of C only):
| # | Do |
|---|---|
| 1 | `DRY=1 experiments/diffcotune/lab/lab_run.sh prep <C> 2` (merges the gains into the yaml; no hardware) |
| 2 | `experiments/diffcotune/lab/lab_run.sh prep <C> 2` (follow its prompts: launch CS2, stop CS2; readback + controller 9 x2 + uSD decks + S1/S3 DShot RPM variables + gate test) |
| 3 | archive the gate test files (usd.runTag 888) on both cards if the prep reminder says so, `usd_card_count.py --expect 0` |
| 4 | `experiments/diffcotune/lab/lab_run.sh flights` (prints the three two-drone flights) and fly them, one after the other (hand on abort): A1 `ros2 run crazyflie_examples run_formation --scenario A1 --dz 0.375 --hold 15.0 --height 0.5 --auto-center --yes`, A8 `... --scenario A8 --dz 0.375 --passes 4 --height 0.5 --auto-center --yes`, A4 `... --scenario A4 --dz 0.4 --speed 0.35 --offset 0.125 --motion line --rotate 90 --height 0.5 --auto-center --yes` |
| 5 | `experiments/diffcotune/lab/lab_run.sh solo <C> 2` (cf_second off, launch/stop CS2; **the readback must pass**, otherwise stop) |
| 6 | relaunch CS2, then `python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --yaml $YAML` |
| 7 | `python3 experiments/diffcotune/lab/fly_file.py --cell FIG8 --yaml $YAML`, stop CS2 |
| 8 | note every flight in the table of section 5 |
**Stop rule for a controller:** 25 deg for 0.5 s trip (|roll| or |pitch|), floor contact (z < 0.25 m), or a growing oscillation: stop THAT controller, note it, go on with the next one (a crash needs the estimator toggle 1 -> 2 and counts toward "stop after 2 crashes", `S0_LAB_CARD.md` rules). Battery: after every swap the readback again (`lab_run.sh` readback line of `solo`, or `apply_gains.py readback --uri <cf5 uri> --fragment $GAINS_ROOT/<C>/round_2/gains.yaml`, CS2 stopped).

## 4. Block 2: FBL test flights (draft as written, `FBL_TESTFLIGHT_CARD_DRAFT.md`; after the last S0-S3 flight; stop rule: first trip, floor contact or growing oscillation ends FBL, no repeat in the session)
| # | Do (CS2 stopped unless noted) |
|---|---|
| 1 | Bench, motors and props off: `python3 flying_drone_stack/tools/fbl_bench_check_v2.py <cf5 uri> --props-off` (60 s), PASS = `ctrlFbl.t_us_max` < 1000 us (also proves the image). Not `fbl_bench_check.py`. On fail: open point 3 (flash only by decision) |
| 2 | FBL config on the cf5 card (`flying_drone_stack/tools/usd_fbl_v2_config.txt`, 96 variables) with sha256 check; `check_usd_deck.py <cf5 uri>` |
| 3 | `python3 experiments/diffcotune/lab/preflight.py --controller FBL --variant both --yaml $YAML` must print PREFLIGHT PASSED |
| 4 | **Prime cf5 first, after EVERY cf5 power cycle (battery swap), CS2 stopped:** draft: `python3 experiments/diffcotune/lab/session_helpers/fbl_prime_v2b.py prime --uri <cf5 uri> --fragment lab/FBLboth/round_0/gains.yaml` (preset 1: kp_xy 14.0, kv_xy 9.5, ki_xy 12.0, kp_z 11.25, kv_z 5.4, ki_z 12.0, `ctrlFbl en 1, inner 1, cd 0.55, dw_en 1, nn_en 1`). `fbl_prime_controller.py` (named in the task text) fails on this image per the draft: open point 1 |
| 5 | Order, one flight each: (1) solo hover `ros2 run crazyflie_examples simple_flight -- --trajectory hover --duration 15 --height 0.5`, (2) CIRCLE `fly_file.py --cell CIRCLE`, (3) FIG8 `fly_file.py --cell FIG8` (solo switch first: `session.py switch --to FBL --variant both --solo`, `lab_check_strategy.py`, relaunch CS2), (switch back: `session.py switch --to FBL --variant both`, readback), (4) A4 cell 1, (5) A8, (6) A1 (commands as in Block 1 step 4, with cf5 + cf_second) |
| 6 | Hand on the abort for every take-off and landing: the image has no firmware safety (no tilt latch, rate limit, NaN trip). After a stop: land / kill, save the uSD files, report what, when, tilt / position |

## 5. Flight notes (fill in during the session; one row per flight; uSD files are assigned to flights explicitly, never by arrival order)
| # | block | C / scenario | battery pack | start voltage | time | what was seen (calm / wobble / growing / trip / floor) | uSD file (cf5) | cards: files cf5 / cf_second |
|---|---|---|---|---|---|---|---|---|
| 1 | | | | | | | | |
| 2 | | | | | | | | |
| 3 | | | | | | | | |
| 4 | | | | | | | | |
| 5 | | | | | | | | |
(copy rows as needed: 20 flights in Block 1, up to 6 in Block 2)

## 6. After the session
Cards into the PC, `copy_usd_log.py` byte-verified to `experiments/logs/usd_raw/<date>/`, uSD only (no radio CSVs); the desk step runs from the sim worktree (REPORT_79 section 5: `audit_round_adopted.sh <C> 2 <merged uSD folder> <state dir>`), FBL: `kd_replay.py` as in the draft section 5. Commit only the session note with explicit paths, no trailer. The lab lock is removed only by the user.
