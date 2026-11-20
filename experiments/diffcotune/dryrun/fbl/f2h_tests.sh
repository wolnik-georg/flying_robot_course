#!/bin/bash
# Stage F2h tests: a regressF2 S0, S2 (flag OFF); b base r0 + rom r0 (guard ON, F2h flag OFF); c unit test. Lab lock checked before start.
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
cd "$(dirname "$0")"
[ -e "$HOME/Desktop/LAB_SESSION_ACTIVE" ] && { echo "lab lock: not started"; exit 3; }
echo "$(date +%T) F2h tests start"
( for c in S0 S2; do nice -n 19 /usr/bin/python3 ../stage3c/job_runner.py jobs_regressF2_$c.json > logs/f2h/runner_a_$c.log 2>&1; echo "$(date +%T) a $c done rc $(cat logs/regressF2_$c.rc)"; done ) &
( cd ../stage8
  for v in base rom; do
    nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=$v DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBL${v}_F2h_r0 --no-eval --stop-after 1 > ../fbl/logs/f2h/b_${v}_r0.log 2>&1; echo "$(date +%T) b $v done rc $?"
  done ) &
( nice -n 19 /usr/bin/python3 ../../fbl/test_fit_rule_F2h.py > logs/f2h/test_c_fit_rule.log 2>&1; echo "$(date +%T) c done rc $?" ) &
wait
echo "$(date +%T) F2h tests ALL DONE"
