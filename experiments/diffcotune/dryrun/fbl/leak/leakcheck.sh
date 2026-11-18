#!/bin/bash
# F2e: 2-round FBL base strict dry run (same settings as dryF_base), tag FBLbase_leakcheck, memory per process every 30 s, stop below 3 GB MemAvailable (exact PIDs of this run only)
export DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_FBL_VARIANT=base LC_ALL=C
cd /home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune/dryrun/stage8
nice -n 19 env DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 /usr/bin/python3 run_8.py --tag FBLbase_leakcheck --no-eval --stop-after 2 > ../fbl/leak/leakcheck_run.log 2>&1 &
main=$!; echo $main > ../fbl/leak/leakcheck.pid
while kill -0 $main 2>/dev/null; do
  pids="$main $(pgrep -P $main | tr '\n' ' ')"; pids="$pids $(for p in $(pgrep -P $main); do pgrep -P $p; done | tr '\n' ' ')"
  per=$(ps -o rss= -p $(echo $pids | tr ' ' ',') 2>/dev/null | awk '{printf "%.2f ",$1/1048576}')
  ma=$(awk '/MemAvailable/{printf "%.2f",$2/1048576}' /proc/meminfo)
  echo "$(date +%T) $ma | $per" >> ../fbl/leak/leakcheck_mem.log
  if awk -v m=$ma 'BEGIN{exit !(m<3.0)}'; then echo "$(date +%T) MemAvailable $ma < 3 GB: stopping $pids" >> ../fbl/leak/leakcheck_mem.log; kill $pids; break; fi
  sleep 30
done
wait $main; echo "rc $?" >> ../fbl/leak/leakcheck_run.log
