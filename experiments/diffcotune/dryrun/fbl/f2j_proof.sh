#!/bin/bash
# F2j proof (FBL checkout): FBL base, --stop-after 1, env ON (POOL=3, MAXTASKS=20) vs OFF (neither set: 5 workers, no recycling); round 0 must have 0 differing fields (seconds* excluded).
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
cd "$(dirname "$0")"; L=logs/f2j; S8=../stage8
gate() { if [ -e $HOME/Desktop/LAB_SESSION_ACTIVE ] || pgrep -f "^[^ ]*python[0-9.]* .*[/ ](round|session)\.py" > /dev/null; then echo "$(date +%T) HOLD $1"; exit 3; fi; }
run() { tag=$1; shift; ( cd $S8 && nice -n 19 env DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=base DIFFCOTUNE_MODEL_CRASH_GUARD=1 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 "$@" /usr/bin/python3 run_8.py --tag $tag --no-eval --stop-after 1 > ../fbl/$L/proof_$tag.log 2>&1; echo "$(date +%T) $tag rc $?" ); }
nohup ./f2i_memwatch2.sh $$ > /dev/null 2>&1 &
gate on; run F2j_on DIFFCOTUNE_POOL=3 DIFFCOTUNE_MAXTASKS=20 & p1=$!
gate off; run F2j_off DIFFCOTUNE_UNUSED=1 & p2=$!
wait $p1 $p2; echo "$(date +%T) proof runs finished"
