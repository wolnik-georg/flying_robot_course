#!/bin/bash
# Stage F2f tests (started by the fbl agent, not part of f2.sh). a: regressF2 S0 then S2 (guard OFF); b: gateF_rom with guard ON; d: base with guard ON, round 0 only.
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
cd "$(dirname "$0")/.."
echo "$(date +%T) F2f tests start"
( nice -n 19 /usr/bin/python3 ../stage3c/job_runner.py jobs_gateF_rom.json > logs/f2f/runner_b.log 2>&1; echo "$(date +%T) b done rc $(cat logs/gateF_rom.rc)" ) &
( cd ../stage8 && nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=base DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBLbase_guard_r0 --no-eval --stop-after 1 > ../fbl/logs/f2f/d_base_guard_r0.log 2>&1; echo "$(date +%T) d done rc $?" ) &
for c in S0 S2; do nice -n 19 /usr/bin/python3 ../stage3c/job_runner.py jobs_regressF2_$c.json > logs/f2f/runner_a_$c.log 2>&1; echo "$(date +%T) a $c done rc $(cat logs/regressF2_$c.rc)"; done
wait
echo "$(date +%T) F2f tests ALL DONE"
