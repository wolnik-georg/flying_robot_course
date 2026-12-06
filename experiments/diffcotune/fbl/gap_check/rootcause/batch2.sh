#!/bin/bash
# root-cause batch 2 (frozen KD sim, runtime options only): fix candidates A (law velocity from position) and B (Kalman drag parameter), all five scenarios, 3 seeds; gain margin of A
run() { tag=$1; sc=$2; seed=$3; shift 3; env "$@" python3 probe.py $sc $seed b2_${sc}_${tag}_s$seed.npz 2>&1 | grep -v -i "warn\|cuda" | tail -1; }
for sc in CIRCLE FIG8 A1 A8 A4; do for seed in 0 1 2; do
  run flown $sc $seed X=0
  run A_velpos $sc $seed PROBE_VEL=pos
  run B_ekfdrag045 $sc $seed PROBE_EKF_DRAG=0.45
done; done
for sc in A1 A8 A4; do for seed in 0 1; do run both_flown $sc $seed PROBE_VARIANT=both; run both_A $sc $seed PROBE_VARIANT=both PROBE_VEL=pos; done; done
for f in 1.5 2.0 3.0; do G="{\"kp_xy\":$(python3 -c "print(14*$f)"),\"kv_xy\":$(python3 -c "print(9.5*$f)"),\"ki_xy\":$(python3 -c "print(12*$f)"),\"kp_z\":11.25,\"kv_z\":5.4,\"ki_z\":12.0}"
  run A_gain$f CIRCLE 0 PROBE_VEL=pos PROBE_GAINS="$G"; run flown_gain$f CIRCLE 0 PROBE_GAINS="$G"; done
run A_B CIRCLE 0 PROBE_VEL=pos PROBE_EKF_DRAG=0.45
run B_ekfdrag025 CIRCLE 0 PROBE_EKF_DRAG=0.25
python3 probe_stats.py b2_*.npz
