#!/bin/bash
# F4 (PREPARED, NOT RUN): desk-only ablation round with the full fit (all four beta factors) on the same flights and from the same state as the production round; same rules otherwise (oscillation restart, flight voltage). Its gains are NEVER flown.
# usage: fbl_round_ablation.sh <base|rom|both> <round> <logs folder> <production state dir> <ablation state dir>
set -e; [ $# -eq 5 ] || { echo "usage: $0 <base|rom|both> <round> <logs folder> <production state dir> <ablation state dir>"; exit 2; }
[ "$(readlink -f "$4")" != "$(readlink -f "$5")" ] || { echo "ablation state dir must differ from the production state dir"; exit 2; }
cd "$(dirname "$(readlink -f "$0")")"; . ./fbl_round_env.sh
mkdir -p "$5/round_$2"; [ -e "$5/round_$2/state.json" ] || cp "$4/round_$2/state.json" "$5/round_$2/state.json"   # start of the round = the production state, every round
echo "ABLATION, full fit, desk only: DO NOT FLY the gains in this folder" > "$5/DO_NOT_FLY.txt"
nice -n 19 python3 ../lab_fbl/round.py --method ours21 --controller FBL --variant $1 --round $2 --logs "$3" --state-dir "$5" --grad-mode reverse --osc-restart --flight-voltage
