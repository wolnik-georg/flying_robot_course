# S1 gain ladder, lab 2026-11-30 (CIRCLE, cf5 solo)

Goal: find the real gain at which S1 starts to oscillate. The simulator predicts no edge (REPORT_73).
Gains: every one of the 15 gains is linear between v1 r1 (`lab/S1/round_1`, t=0) and v1 r2 (`lab/S1/round_2`, t=1).
t=1 is not flown, because it is already known to oscillate.

| Flight | Rung | KR_x | Kw_x | Kpos_Px |
|---|---|---|---|---|
| L1 | t000 | 0.00875 | 0.001319 | 8.75 |
| L2 | t025 | 0.00930 | 0.001335 | 9.30 |
| L3 | t050 | 0.00984 | 0.001351 | 9.84 |
| L4 | t075 | 0.01039 | 0.001367 | 10.39 |
| L5 | repeat of the highest calm rung | | | |

**Stop rule:** stop the ladder after the first rung that oscillates, i.e. visible shaking in the hover hold before the circle, or the usual 25 deg / 0.5 s trip. That rung is the edge, so don't fly a higher one. L5 then repeats the rung below it.

## Once
```
cd ~/flying_robot_course && git pull
export YAML=$(readlink -f $(ros2 pkg prefix crazyflie)/share/crazyflie/config/crazyflies.yaml)
export GAINS_ROOT=$PWD/experiments/diffcotune/lab/ladder_2026-11-30
python3 flying_drone_stack/tools/check_usd_deck.py radio://0/80/2M/E7E7E7BB02     # canLog 1
# card < 85 files (usd_card_count.py), fresh battery
```

## Per rung (replace t000 by t025, t050, t075)
```
DRY=1 experiments/diffcotune/lab/lab_run.sh prep S1 t000     # merges the gains into the yaml
experiments/diffcotune/lab/lab_run.sh solo S1 t000           # solo switch, launch/stop CS2, READBACK must pass
# relaunch CS2, then:
python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --yaml $YAML
# stop CS2. Note the flight number, the rung and the time.
```
Swap the battery every 2 flights. After the session, put the card in the PC so the logs can be checked (uSD only).
