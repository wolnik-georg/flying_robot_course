#!/bin/bash
# F2j diagnostic: S0, 2 rounds, pool 3 (pool line patched into ref_F2i_A), refs worktree code (pre-F2). Logs every 20 s: per process of the run tree: pid ppid rss_MB threads cmd-head. Not a reference run (tag diag_pool).
export LC_ALL=C CUDA_VISIBLE_DEVICES=-1
H=$HOME/Desktop; L=$H/flying_robot_course_fbl/experiments/diffcotune/dryrun/fbl/logs/f2j
cd $H/flying_robot_course_ref_F2i_A/experiments/diffcotune/dryrun/stage8
nice -n 19 env DIFFCOTUNE_CONTROLLER=S0 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd DIFFCOTUNE_POOL=3 DIFFCOTUNE_MAXTASKS=20 OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 /usr/bin/python3 run_8.py --tag diag_recycle --no-eval --stop-after 2 > $L/diag_recycle_run.log 2>&1 &
R=$!; echo "root $R" > $L/diag_recycle_samples.txt
tree() { echo $1; for c in $(pgrep -P $1); do tree $c; done; }
while kill -0 $R 2>/dev/null; do
  echo "== $(date +%T) MemAvail $(awk '/MemAvailable/{printf "%.1f",$2/1048576}' /proc/meminfo) GB" >> $L/diag_recycle_samples.txt
  for p in $(tree $R); do [ -r /proc/$p/status ] && echo "$p $(awk '/PPid/{pp=$2}/VmRSS/{r=$2/1024}/Threads/{t=$2}END{printf "ppid %s rss %d MB thr %s",pp,r,t}' /proc/$p/status) $(tr '\0' ' ' < /proc/$p/cmdline | cut -c1-70)" >> $L/diag_recycle_samples.txt; done
  sleep 20
done
echo "done rc $(wait $R)" >> $L/diag_recycle_samples.txt
