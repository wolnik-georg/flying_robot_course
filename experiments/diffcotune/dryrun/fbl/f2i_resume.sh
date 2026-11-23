#!/bin/bash
# Stage F2i resume (planning decision 22 Nov): (1) wait for the lab desk step (exact pid, kill -0); (2) refs S0, S2 then rom, at most 2 at a time (base ref of 21 Nov is kept); (3) accept a reference ONLY if newer than the start marker;
# (4) tests a/b in two chains, diff must be 0.0; (5) queue f2.sh (gateF -> dryF -> rtestF -> gate9F). Before each job: no lab lock and no round.py/session.py, else this script stops (exit 3) and starts nothing new.
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
cd "$(dirname "$0")"; H=$HOME/Desktop; W=$H/flying_robot_course_fbl/experiments/diffcotune; RA=$H/flying_robot_course_ref_F2i_A/experiments/diffcotune/dryrun/stage8/results; RB=$H/flying_robot_course_ref_F2i_B/experiments/diffcotune/dryrun/stage8/results; R=../stage8/results; L=logs/f2i
say() { echo "$(date +%T) $*"; }
gate() { if [ -e "$H/LAB_SESSION_ACTIVE" ] || pgrep -f "^[^ ]*python[0-9.]* .*[/ ](round|session)\.py" > /dev/null; then say "HOLD before $1: lab lock or round.py/session.py present: nothing new started"; exit 3; fi; }
say "resume start; waiting for pid $WAITPID (lab desk step)"
while [ -n "$WAITPID" ] && kill -0 $WAITPID 2>/dev/null; do sleep 30; done
gate start
touch $L/rerun_start; sleep 2; say "marker $L/rerun_start set"
run_ref_ctrl() { c=$1; ( cd $H/flying_robot_course_ref_F2i_A/experiments/diffcotune/dryrun/stage8 && nice -n 19 env DIFFCOTUNE_CONTROLLER=$c DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd DIFFCOTUNE_POOL=3 OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 /usr/bin/python3 run_8.py --tag ours_strict --no-eval > $OLDPWD/$L/ref2_$c.log 2>&1; echo "$(date +%T) ref $c done rc $?" ); }
run_ref_rom() { ( cd $H/flying_robot_course_ref_F2i_B/experiments/diffcotune/dryrun/stage8 && nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=rom DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBLrom_ref_r0 --no-eval --stop-after 1 > $OLDPWD/$L/ref2_rom.log 2>&1; echo "$(date +%T) ref rom done rc $?" ); }
# old results of the queue jobs kept (the reruns overwrite the same names)
for f in $R/gateF_FBL{base,rom,both}.json $R/gate9F_FBL{base,rom,both}.json $R/loop_FBL_FBL{base,rom,both}_ours_strict.json; do [ -e $f ] && [ ! -e ${f%.json}_A8old.json ] && cp $f ${f%.json}_A8old.json; done
for f in logs/{gateF,dryF,rtestF,gate9F}_{base,rom,both}.log; do [ -e $f ] && [ ! -e $f.A8old ] && cp $f $f.A8old; done
for d in ../../lab/dry5_FBL_F{base,rom,both}; do [ -d $d ] && [ ! -d ${d}_A8old ] && cp -r $d ${d}_A8old; done
say "old results copied as *_A8old"
gate refs1; ( run_ref_ctrl S0 ) & p1=$!; ( run_ref_ctrl S2 ) & p2=$!
nohup ./f2i_memwatch.sh $$ > /dev/null 2>&1 &
wait $p1 $p2
gate refs2; run_ref_rom
for f in $RA/loop_S0_ours_strict.json $RA/loop_S2_ours_strict.json $RB/loop_FBL_FBLrom_ref_r0.json; do [ $f -nt $L/rerun_start ] || { say "REF $f is not newer than the rerun start: stop"; exit 4; }; done
[ -e $RB/loop_FBL_FBLbase_ref_r0.json ] || { say "base ref missing: stop"; exit 4; }
say "refs ok (S0, S2, rom newer than the marker; base ref of 21 Nov kept)"
for c in S0 S2; do cp $R/loop_${c}_ours_strict.json $R/loop_${c}_ours_strict_A8old.json 2>/dev/null; cp $RA/loop_${c}_ours_strict.json $R/loop_${c}_ours_strict.json; done
cp $RB/loop_FBL_FBLbase_ref_r0.json $RB/loop_FBL_FBLrom_ref_r0.json $R/
test_chain_a() { for c in $1; do gate "regress $c"; nice -n 19 /usr/bin/python3 ../stage3c/job_runner.py jobs_regressF2_$c.json > $L/runner_a_$c.log 2>&1; say "a $c done rc $(cat logs/regressF2_$c.rc)"; done; }
test_b() { v=$1; gate "b $v"; ( cd ../stage8; nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=$v DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBL${v}_F2i_r0 --no-eval --stop-after 1 > ../fbl/$L/b_${v}_r0.log 2>&1 ); say "b $v done"; /usr/bin/python3 f2h_cmp.py $R/loop_FBL_FBL${v}_ref_r0.json $R/loop_FBL_FBL${v}_F2i_r0.json; }
( test_chain_a S0; test_b rom ) & q1=$!
( test_chain_a S2; test_b base ) & q2=$!
wait $q1 $q2
say "phase B finished; checking diffs"
ok=1
for c in S0 S2; do f=$R/regressF2_$c.json; if [ $f -nt $L/rerun_start ] && python3 -c "import json,sys;d=json.load(open('$f'));sys.exit(0 if d['passed'] and all(v==0.0 for v in d['max_abs_diff'].values()) else 1)"; then say "test a $c: max abs diff 0.0, passed"; else say "test a $c: NOT diff 0.0 (or stale)"; ok=0; fi; done
for v in base rom; do f=$L/b_cmp_$v.txt; /usr/bin/python3 f2h_cmp.py $R/loop_FBL_FBL${v}_ref_r0.json $R/loop_FBL_FBL${v}_F2i_r0.json > $f; cat $f; if grep -q "max abs diff 0.0 " $f && grep -q "\[\]" $f; then say "test b $v: diff 0.0"; else say "test b $v: NOT diff 0.0"; ok=0; fi; done
[ $ok = 1 ] || { say "TESTS NOT ALL DIFF 0.0: queue not started"; exit 5; }
say "tests a-b diff 0.0; unit tests c (F2h 7/7, F2i 8/8) done earlier; starting the queue (f2.sh)"
gate queue
./f2.sh >> logs/f2.log 2>&1; say "f2.sh finished rc $?"
