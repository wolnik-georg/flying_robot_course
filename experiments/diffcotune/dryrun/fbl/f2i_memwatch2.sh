#!/bin/bash
# usage: f2i_memwatch2.sh <root pid> : stays armed while <root pid> lives. Every 60 s MemAvailable; below 3 GB only the NEWEST run_8.py job (main process, exact PID, with its descendants) is killed and logged, then watching continues.
export LC_ALL=C
D="$(dirname "$0")/logs/f2i"
tree() { local p=$1; echo $p; for c in $(pgrep -P $p); do tree $c; done; }
while kill -0 $1 2>/dev/null; do
  m=$(awk '/MemAvailable/{printf "%.1f", $2/1048576}' /proc/meminfo)
  echo "$(date +%T) $m" >> $D/memlog2_$1.txt
  if awk -v m="$m" 'BEGIN{exit !(m < 3.0)}'; then
    j=$(pgrep -n -f "^/usr/bin/python3 run_8\.py --tag")
    if [ -n "$j" ]; then p=$(tree $j | tac | tr '\n' ' '); echo "$(date +%T) MemAvailable $m GB < 3 GB: killing newest ref job $j, PIDs $p" >> $D/memwatch.log; kill $p; sleep 30; else echo "$(date +%T) MemAvailable $m GB < 3 GB: no run_8 job found" >> $D/memwatch.log; fi
  fi
  sleep 60
done
