# FBL lab handover for 2026-12-07 (prepared at the desk on 2026-12-06; nothing flashed, nothing flown)
User decision 2026-12-06 evening: Kalman drag stays 0, no FBL velocity fix; FBL start gains = preset 1; same DiffCoTune rules as S0-S3 (ours21), up to 10 rounds.
**base continues from its current round in `FBLbase` (no restart). rom and both restart from round 0 with C_D 0.50; both also gets the retrained net.** One new image on both drones.

## 1. What changed (desk proofs: `experiments/diffcotune/fbl/cd050/REPORT_cd050.md`)
| item | before | now |
|---|---|---|
| image | `fbl_v2b_dshot_usd128_candidate.bin` a152c922… | **`fbl_v2b_dshot_usd128_nnr01_candidate.bin`, sha256 `460752948c2518ba005e59e984395a77cbb13eccba4fb95a256c0b8cc64fe011`**, 541 828 B = a152c922 with 104 bytes changed, all in the FBL net weights (S0-S3 and all controller code byte-identical) |
| ROM drag coefficient `ctrlFbl.cd` (rom, both) | 0.55 | **0.50** (comes from the gains fragment; base has `dw_en 0`, cd has no effect there) |
| net (both) | knode_s0977_h4 | knode_fblbase_r01_cd0.500_s3 (inside the image) |
| state dirs | `FBLbase`, `FBLrom`, `FBLboth` | `FBLbase` (unchanged, continues), **`FBLrom_cd050`**, **`FBLboth_cd050_nnr01`** (new, round 0); the old `FBLrom` / `FBLboth` stay as the pre-refit record, do not use them |

## 2. Files to take from branch `feature/diffcotune-fbl` (commit named in the report) into the lab checkout
`experiments/diffcotune/lab_fbl/`: `fbl_session.sh` (variant -> state dir map: rom -> `FBLrom_cd050`, both -> `FBLboth_cd050_nnr01`, base -> `FBLbase`; override with `FBL_DIR_ROM` / `FBL_DIR_BOTH` / `FBL_DIR_BASE`), `round.py`, `preflight.py`, `fbl_model.py`, `session.py`, `apply_gains_fbl.py` (the lab version of 5 Dec with the integer switches, docstring only changed), `session_helpers/fbl_prime_v2b.py` (docstring only), `FBLrom_cd050/round_0/{gains.yaml,state.json}`, `FBLboth_cd050_nnr01/round_0/{gains.yaml,state.json}`, this file. `experiments/diffcotune/fbl_model.py` (desk only).
Image (not in git, like every image): copy `~/Desktop/flying_robot_course_fbl/experiments/fbl/stage4_knode/refit_2026-12-06/fbl_v2b_dshot_usd128_nnr01_candidate.bin` and `.sha256` to `flying_drone_stack/firmware_app/build_artifacts/`, then `sha256sum` must print `460752948c25…fe011`.
sha256 of the two round-0 fragments: see `README_LAB_FBL.md` section 7.

## 3. crazyswarm2 yaml
No branch edit needed: `fbl_switch` merges the fragment into the cf5 `ctrlFbl` block of the `study_FBL_stock` yaml, and the fragment carries `cd: 0.5` (dry run on the branch yaml: `cd 0.55 -> 0.5`, `dw_en` / `nn_en` of the variant as integers, nothing else changed). `fbl_prime` writes the same 11 values to cf5 and the readback checks them. If the yaml is edited by hand anyway: cf5 `ctrlFbl.cd: 0.5`.

## 4. Lab steps (CS2 stopped for every step except flying)
1. Card check on both cards (`check_usd_deck.py`, < 85 files), fresh batteries.
2. Flash both drones: `BIN=flying_drone_stack/firmware_app/build_artifacts/fbl_v2b_dshot_usd128_nnr01_candidate.bin; sha256sum $BIN` (must be 460752948c25…), `cfloader flash $BIN stm32-fw -w radio://0/80/2M/E7E7E7BB02`, the same for cf_second (`radio://0/80/2M/E7E7E7E7E9`), power-cycle both.
3. `python3 flying_drone_stack/tools/check_active_controller.py <uri> 9` on both (console line, not a parameter read-back).
4. `source experiments/diffcotune/lab_fbl/fbl_session.sh`, then `fbl_bench` (props OFF; PASS = `t_us_max` < 1000 on both).
5. Shakedown on the new image: `fbl_switch base solo <current base round>`, launch CS2, `fbl_fly hover` (15 s). Stop rule as always (25 deg / 0.5 s, floor contact, growing oscillation).
6. rom round 0: `fbl_switch rom solo 0` -> CS2 -> `fbl_fly circle`, `fbl_fly fig8`; stop CS2, `fbl_switch rom duo 0` -> CS2 -> `fbl_fly a1`, `fbl_fly a8`, `fbl_fly a4`. After every cf5 battery swap: stop CS2, `fbl_prime`, CS2.
7. both round 0: the same with `both`.
8. base: its next round as before (`fbl_switch base … <round>`), unchanged.
9. Before any S0-S3 flight afterwards: `s_switch …` as before (it runs `fbl_off`). S0-S3 need no other step on the new image.
Flights needed: 1 hover + 5 (rom) + 5 (both) + base's normal round.

## 5. Flight folders and desk step
Merged uSD files: `experiments/logs/usd_merged/rounds_kd/FBL/rom_cd050/round_0/` and `experiments/logs/usd_merged/rounds_kd/FBL/both_cd050_nnr01/round_0/` (`A1.csv A8.csv A4.csv CIRCLE.csv FIG8.csv flights.json`, as the other rounds). base: `rounds_kd/FBL/base/round_<n>/` as before.
Desk step (laptop, FBL worktree; one job at a time, the main agent's unit names and memory rule):
```
cd ~/Desktop/flying_robot_course_fbl/experiments/diffcotune/fbl
./fbl_round_adopted.sh rom  0 ~/Desktop/flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL/rom_cd050/round_0        <state dir>/FBLrom_cd050
./fbl_round_adopted.sh both 0 ~/Desktop/flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL/both_cd050_nnr01/round_0 <state dir>/FBLboth_cd050_nnr01
./fbl_round_adopted.sh base <n> ~/Desktop/flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL/base/round_<n>         <state dir>/FBLbase        # unchanged
```
`<state dir>` = where the main agent keeps the FBL states (the round-0 state of the two new dirs is in `lab_fbl/FBLrom_cd050` and `lab_fbl/FBLboth_cd050_nnr01` of the FBL worktree: copy the folder, do not re-init). The script is the same as before (ours21, `--grad-mode reverse --osc-restart --fit-downwash-only --flight-voltage`); the state file fixes the variant, the method and 10 rounds.
The FBL desk step now reads C_D 0.50 and the new net weights for rom and both; **the base desk step is bit-identical to before** (proof in the report).

## 6. Optional: w_des log on one base CIRCLE (costs no flight, but two card handlings)
The image already has the log variables `ctrlFbl.w_des_x/y/z`, `thrust`, `acc_z`; the S0-S3 uSD config does not record them, `flying_drone_stack/tools/usd_fbl_v2_config.txt` does (96 variables). A base CIRCLE flown with that config **is valid for the tuning step**: it contains every channel the round reads (position, velocity, quaternion, gyro, setpoint position / velocity / acceleration, battery voltage, mocap). Procedure: before the base solo flights put `usd_fbl_v2_config.txt` on cf5's card as `config.txt` (keep the current file as `config_study.txt`), power-cycle, `check_usd_deck.py`, fly base CIRCLE (and FIG8), then put the study config back, power-cycle, `check_usd_deck.py`. This is a config swap on the card (the standing rule prefers adding variables to swapping): only if the lab day has the time; otherwise leave it out. Purpose: decides whether the drone's rate loop follows the law's commanded rates (the part of the FBL lag the simulator does not reproduce).
