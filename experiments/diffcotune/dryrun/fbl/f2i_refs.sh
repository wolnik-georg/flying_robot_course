#!/bin/bash
# Stage F2i phase A: new references with the new A8 cell (6 s x 4 passes), made with the OLD code in two temporary worktrees: S0/S2 strict loops with the pre-F2 code (commit db052851, simulator of the main checkout), base/rom round 0 with the pre-F2h code (commit c9061854). nice 19, pool 3.
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
H=$HOME/Desktop; L=$H/flying_robot_course_fbl/experiments/diffcotune/dryrun/fbl/logs/f2i
[ -e "$H/LAB_SESSION_ACTIVE" ] && { echo "lab lock: not started"; exit 3; }
echo "$(date +%T) F2i refs start"
for c in S0 S2; do
  ( cd $H/flying_robot_course_ref_F2i_A/experiments/diffcotune/dryrun/stage8 && nice -n 19 env DIFFCOTUNE_CONTROLLER=$c DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd DIFFCOTUNE_POOL=3 OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 /usr/bin/python3 run_8.py --tag ours_strict --no-eval > $L/ref_$c.log 2>&1; echo "$(date +%T) ref $c done rc $?" ) &
done
for v in base rom; do
  ( cd $H/flying_robot_course_ref_F2i_B/experiments/diffcotune/dryrun/stage8 && nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=$v DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBL${v}_ref_r0 --no-eval --stop-after 1 > $L/ref_$v.log 2>&1; echo "$(date +%T) ref $v done rc $?" ) &
done
wait
echo "$(date +%T) F2i refs ALL DONE"
