#!/bin/bash
# Stage F2k: resumable regression chain for S0 or S2. Usage: regress_chain.sh <C>. One round per python run (run_8.py --stop-after k+1 with DIFFCOTUNE_RESUME_STATE: the complete loop state is saved after every round and verified at the next start),
# after every round: round_diff.py (diff vs the reference round, must be 0.0, else HOLD, exit 6). Before each round: lab lock / round.py -> exit 3 (nothing new); sim-* service running or MemAvailable < 8 GB -> PAUSE (state saved), resume when clear (never kills anything).
# Workers: floor((MemAvailable - 8 GB) / 1.45 GB peak worker RSS), 1..3. At the end: compare_rsF2.py (the official test). Env as regressF2.sh + queue ENV (OMP 2, POOL, MAXTASKS 20) + DIFFCOTUNE_NO_TIME_GUARDS=1.
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
cd "$(dirname "$0")"; C=$1; H=$HOME/Desktop; L=logs/f2k; R=../stage8/results; mkdir -p $L; S=$R/resume_${C}_ours_rs_regressF2.json
say() { echo "$(date +%T) [$C] $*"; }
NR=$(python3 -c "import json;print(len(json.load(open('$R/loop_${C}_ours_strict.json'))['rounds']))")
memgb() { awk '/MemAvailable/{printf "%.1f", $2/1048576}' /proc/meminfo; }
paused=0
while :; do
  K=$(python3 -c "import json,os;p='$S';print(json.load(open(p))['n_rounds_done'] if os.path.exists(p) else 0)")
  [ $K -ge $NR ] && break
  if [ -e $H/LAB_SESSION_ACTIVE ] || pgrep -f "^[^ ]*python[0-9.]* .*[/ ](round|session)\.py" > /dev/null; then say "HOLD before round $K: lab lock or round.py present: nothing new started (state saved, resumable)"; exit 3; fi
  while systemctl --user list-units --state=running 2>/dev/null | grep -q "sim-" || awk -v m=$(memgb) 'BEGIN{exit !(m < 8.0)}'; do
    [ $paused = 0 ] && say "PAUSE before round $K: sim-* service running or MemAvailable $(memgb) GB < 8 GB (state saved)"; paused=1; sleep 60
  done
  [ $paused = 1 ] && say "resume: clear (MemAvailable $(memgb) GB)"; paused=0
  W=$(awk -v m=$(memgb) 'BEGIN{w=int((m-8)/1.45); if(w>3)w=3; if(w<1)w=1; print w}')
  say "round $K start: $W workers, MemAvailable $(memgb) GB"
  env DIFFCOTUNE_CONTROLLER=$C DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_POOL=$W DIFFCOTUNE_MAXTASKS=20 \
      DIFFCOTUNE_NO_TIME_GUARDS=1 DIFFCOTUNE_RESUME_STATE=$S nice -n 19 /usr/bin/python3 ../stage8/run_8.py --tag ours_rs_regressF2 --no-eval --stop-after $((K+1)) >> $L/run_${C}.log 2>&1
  rc=$?; [ $rc = 0 ] || { say "run_8.py rc $rc in round $K: stop (state of the finished rounds is saved)"; exit 7; }
  K2=$(python3 -c "import json;print(json.load(open('$S'))['n_rounds_done'])")
  [ $K2 -gt $K ] || { say "no new round was saved (loop ended): going to the final test"; break; }
  out=$(python3 round_diff.py $C $K); rd=$?; say "$out"; [ $rd = 0 ] || { say "HOLD: round $K differs from the reference: stop, no workaround"; exit 6; }
done
python3 compare_rsF2.py $C > $L/final_${C}.txt; fr=$?; say "final test regressF2 $C: rc $fr (passed json: $(python3 -c "import json;print(json.load(open('$R/regressF2_$C.json'))['passed'])"))"; exit $fr
