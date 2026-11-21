#!/bin/bash
# usage: f2i_memwatch.sh <root pid> : every 2 min MemAvailable; below 3 GB the whole tree of <root pid> is stopped by exact PIDs. Exits when the root is gone.
export LC_ALL=C
tree() { local p=$1; echo $p; for c in $(pgrep -P $p); do tree $c; done; }
while kill -0 $1 2>/dev/null; do
  m=$(awk '/MemAvailable/{printf "%.1f", $2/1048576}' /proc/meminfo)
  echo "$(date +%T) $m" >> "$(dirname "$0")/logs/f2i/memlog_$1.txt"
  if awk -v m="$m" 'BEGIN{exit !(m < 3.0)}'; then p=$(tree $1 | tac | tr '\n' ' '); echo "$(date +%T) MemAvailable $m GB < 3 GB: stopping PIDs $p" >> "$(dirname "$0")/logs/f2i/memwatch.log"; kill $p; exit 2; fi
  sleep 120
done
