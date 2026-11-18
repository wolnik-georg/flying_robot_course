#!/bin/bash
# F2d: logs time, MemAvailable (GB), load, and the summed RSS (GB) of the python processes of the queue every 30 s (read only; own PID only stops with its parent)
cd "$(dirname "$0")"; parent=$1
while kill -0 $parent 2>/dev/null; do
  rss=$(ps -eo rss,args | awk '/[s]tage8\/run_8.py|[r]un_8.py|multiprocessing.spawn|[g]ate9F.py|[d]ry_test5_fbl.py/ {s+=$1} END{printf "%.2f", s/1048576}')
  echo "$(date +%T) $(LC_ALL=C awk '/MemAvailable/{printf "%.2f",$2/1048576}' /proc/meminfo) $(cut -d' ' -f1 /proc/loadavg) $rss" >> logs/memlog.csv; sleep 30
done
