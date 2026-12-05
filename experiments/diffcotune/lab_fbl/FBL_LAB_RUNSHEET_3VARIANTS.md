# FBL lab run sheet: variants base, rom, both (5 Dec 2026, lab agent)

Copy-paste sheet for the lab PC. It follows `FBL_TESTFLIGHT_CARD.md` and Block 2 of `SESSION_CARD_round1_fbl.md` and changes nothing in them; it only adds the two other variants.
Variants (switches `dw_en` / `nn_en`): **base** 0/0 (no residual, no net), **rom** 1/0 (ROM residual), **both** 1/1 (ROM + 4-neuron net, the authors' structure). Same start gains for all three (preset 1: kp_xy 14.0, kv_xy 9.5, ki_xy 12.0, kp_z 11.25, kv_z 5.4, ki_z 12.0; en 1, inner 1, cd 0.55). Order of the variants: base, rom, both (most conservative first).
Round-0 gains: `lab_fbl/FBLbase/round_0/gains.yaml`, `FBLrom/round_0/gains.yaml`, `FBLboth/round_0/gains.yaml` (desk preflight PASSED for all three, 5 Dec).

## 0. Once, before the first variant (CS2 stopped)
```
cd ~/flying_robot_course && git pull
export B=experiments/diffcotune/lab_fbl
export YAML=$(readlink -f $(ros2 pkg prefix crazyflie)/share/crazyflie/config/crazyflies.yaml)   # branch study_FBL_stock
export CF5=<cf5 uri>
```
1. Both uSD cards: archived by the lab agent on 5 Dec (check: `ls /media/$USER/THESIS*/ | grep -c thesis` is 0 or small; archive at >= 85 files). Config v3 stays on both cards (115 variables; all 16 channels the FBL ingest reads are in it; no FBL card config needed).
2. `python3 flying_drone_stack/tools/check_usd_deck.py $CF5` and for cf_second (canLog 1; `usd.bcUSD` MISSING is the known harmless case).
3. Bench check, props OFF, both drones, one after the other: `python3 flying_drone_stack/tools/fbl_bench_check_v2.py <uri> --props-off` (60 s). PASS = `t_us_max` < 1000 us. Fail on a drone: stop, do not flash on your own, tell the lab agent.
4. FRESH batteries (rest >= 4.1 V), hand on the abort for every take-off and landing (this image has no tilt latch, rate limit or NaN trip).

## 1. One block per variant (repeat for V=base, then V=rom, then V=both)
```
export V=base        # then rom, then both
export FR=$B/FBL$V/round_0/gains.yaml
```
A. **Solo part** (cf_second off):
1. CS2 stopped. In `$YAML` set `enabled: false` for cf_second BY HAND (there is no solo tool for FBL). `python3 flying_drone_stack/tools/lab_check_strategy.py <crazyswarm2 dir>`.
2. `python3 $B/apply_gains_fbl.py merge --fragment $FR --yaml $YAML` then `cp $YAML.new $YAML` (it checks that only the cf5 `ctrlFbl` block changed; `en/inner/dw_en/nn_en` are written as integers since 5 Dec; the earlier float output made the CS2 server crash on launch with `ParameterTypeException: expected [integer] got [double]`).
3. **Prime cf5** (CS2 stopped; after EVERY cf5 power cycle = every battery swap): `python3 $B/session_helpers/fbl_prime_v2b.py prime --uri $CF5 --fragment $FR`
4. Launch CS2, then stop CS2, then read back on a fresh connection: `python3 $B/apply_gains_fbl.py readback --uri $CF5 --fragment $FR` (must show en 1, inner 1, cd 0.55, dw_en / nn_en of the variant, the 6 gains, `stabilizer.controller` 9). Relaunch CS2.
5. Flights 1-3 (cf5 only):
   - hover: `ros2 run crazyflie_examples simple_flight -- --trajectory hover --duration 15 --height 0.5`
   - CIRCLE: `python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --check --pad <x> <y> --yaml $YAML` then `python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE`
   - FIG8: the same with `--cell FIG8`

B. **Two-drone part** (cf_second on):
6. CS2 stopped. `enabled: true` for cf_second in `$YAML` by hand. `python3 $B/session.py switch --to FBL --variant $V --yaml $YAML --uri $CF5 --fragment $FR` prints the steps (nothing executed); redo 2-4 above (merge, prime after a battery swap, CS2, readback).
7. Flights 4-6 (cf5 + cf_second):
```
ros2 run crazyflie_examples run_formation --scenario A4 --dz 0.4 --speed 0.35 --offset 0.125 --motion line --rotate 90 --height 0.5 --auto-center --yes
ros2 run crazyflie_examples run_formation --scenario A8 --dz 0.375 --passes 4 --height 0.5 --auto-center --yes
ros2 run crazyflie_examples run_formation --scenario A1 --dz 0.375 --hold 15.0 --height 0.5 --auto-center --yes
```
8. Push the radio logs (`git add experiments/logs ...; git commit; git push`), insert card 1 in the laptop and tell the lab agent: "FBL <V> flown, card 1". Then card 2. The lab agent copies, merges and checks; no desk step for FBL (the FBL agent runs replay and round 0 from its own worktree).

## 2. Rules
* **Stop rule** (any one ends that variant, the next scenario is NOT flown, no repeat): tilt trip (25 deg for 0.5 s), floor contact, clear growing oscillation (by eye, or roll / pitch amplitude growing over three cycles in the live log). After a stop: land / kill, save the uSD files, tell the lab agent and the planning agent what, when, and which variant. A flight that finishes without a stop event counts as flown. The pass criterion for a variant: all 6 flights finish without a stop event.
* **Do not continue to the next variant after a stop** until the lab agent / planning agent say so.
* Swap batteries after every 2 flights and prime cf5 after each swap (step A3). Lock stays: never remove the lab lock yourself.
* Flight notes: one row per flight in section 4 of the session card (variant, scenario, battery, start V, seen, ok / stop, uSD files cf5 / cf_second).
* The uSD files are assigned to flights explicitly (by scenario and time), never by arrival order; the lab agent does it.
