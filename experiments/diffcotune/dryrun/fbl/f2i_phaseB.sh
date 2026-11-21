#!/bin/bash
# Stage F2i phase B: wait for the new references, install them (old ones kept as *_A8old), run tests a (regressF2 S0, S2, flags OFF) and b (base r0, rom r0, guard ON, F2 flags OFF) in this worktree, compare (must be diff 0.0).
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
cd "$(dirname "$0")"; H=$HOME/Desktop; RA=$H/flying_robot_course_ref_F2i_A/experiments/diffcotune/dryrun/stage8/results; RB=$H/flying_robot_course_ref_F2i_B/experiments/diffcotune/dryrun/stage8/results; R=../stage8/results
until [ -e $RA/loop_S0_ours_strict.json ] && [ -e $RA/loop_S2_ours_strict.json ] && [ -e $RB/loop_FBL_FBLbase_ref_r0.json ] && [ -e $RB/loop_FBL_FBLrom_ref_r0.json ] && grep -q "ALL DONE" logs/f2i/refs.log && grep -q "rerun after cache race" logs/f2i/refs.log; do sleep 60; done
sleep 20
while [ -e "$H/LAB_SESSION_ACTIVE" ]; do echo "$(date +%T) lab lock: waiting"; sleep 300; done
echo "$(date +%T) refs finished: installing"
for c in S0 S2; do cp $R/loop_${c}_ours_strict.json $R/loop_${c}_ours_strict_A8old.json; cp $RA/loop_${c}_ours_strict.json $R/loop_${c}_ours_strict.json; done
cp $RB/loop_FBL_FBLbase_ref_r0.json $R/; cp $RB/loop_FBL_FBLrom_ref_r0.json $R/
echo "$(date +%T) phase B tests start"
( for c in S0 S2; do nice -n 19 /usr/bin/python3 ../stage3c/job_runner.py jobs_regressF2_$c.json > logs/f2i/runner_a_$c.log 2>&1; echo "$(date +%T) a $c done rc $(cat logs/regressF2_$c.rc)"; done ) &
( cd ../stage8
  for v in base rom; do
    nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=$v DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBL${v}_F2i_r0 --no-eval --stop-after 1 > ../fbl/logs/f2i/b_${v}_r0.log 2>&1; echo "$(date +%T) b $v done rc $?"
    /usr/bin/python3 ../fbl/f2h_cmp.py $R/loop_FBL_FBL${v}_ref_r0.json $R/loop_FBL_FBL${v}_F2i_r0.json
  done ) &
wait
echo "$(date +%T) F2i phase B ALL DONE"
