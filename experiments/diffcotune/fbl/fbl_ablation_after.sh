#!/bin/bash
# F4 (PREPARED, NOT RUN): run one FBL ablation round WITHOUT slowing the production rounds: waits until no other round.py runs and 10 GB are free, then runs fbl_round_ablation.sh at the lowest priority and writes the comparison.
# Start it right after the production round of the same variant and round was started or has finished; it needs that round's report.json for the comparison.
# usage: fbl_ablation_after.sh <base|rom|both> <round> <logs folder> <production state dir> <ablation state dir>
set -e; [ $# -eq 5 ] || { echo "usage: $0 <base|rom|both> <round> <logs folder> <production state dir> <ablation state dir>"; exit 2; }
cd "$(dirname "$(readlink -f "$0")")"
busy() { [ -n "$(pgrep -f '^[^ ]*python[0-9.]* .*lab/round\.py --controller' || true)" ] || [ "$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo)" -lt 10 ]; }
while busy || [ ! -e "$4/round_$2/report.json" ]; do sleep 60; done
mkdir -p "$5"
ionice -c 3 ./fbl_round_ablation.sh "$1" "$2" "$3" "$4" "$5" > "$5/ablation_round_$2.log" 2>&1
python3 fbl_ablation_compare.py "$4" "$5" "$2" >> "$5/ablation_round_$2.log" 2>&1
