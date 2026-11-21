#!/bin/bash
# Stage F2h tests, resume after the lab pause (15:31): rerun from scratch a (regressF2 S0, S2; flag OFF) and b rom r0 (guard ON, F2h flag OFF). c and b base are finished (commit 19a5f743).
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
cd "$(dirname "$0")"
[ -e "$HOME/Desktop/LAB_SESSION_ACTIVE" ] && { echo "lab lock: not started"; exit 3; }
echo "$(date +%T) F2h tests resume (a, b rom) from scratch"
( for c in S0 S2; do nice -n 19 /usr/bin/python3 ../stage3c/job_runner.py jobs_regressF2_$c.json > logs/f2h/runner_a_$c.log 2>&1; echo "$(date +%T) a $c done rc $(cat logs/regressF2_$c.rc)"; done ) &
( cd ../stage8
  nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=rom DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBLrom_F2h_r0 --no-eval --stop-after 1 > ../fbl/logs/f2h/b_rom_r0.log 2>&1; echo "$(date +%T) b rom done rc $?" ) &
wait
echo "$(date +%T) F2h tests ALL DONE"
