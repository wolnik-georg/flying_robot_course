#!/bin/bash
# F4: one FBL round with the three rules the user adopted on 2026-12-02 for ALL controllers (restricted fit RF, oscillation restart RO, logged flight voltage), tuning model fbl_model_r33 (KD, a proposal, NOT frozen). Same flags as audit_round_adopted.sh.
# usage: fbl_round_adopted.sh <base|rom|both> <round> <folder with the merged uSD flights of this round> <state dir>
set -e; [ $# -eq 4 ] || { echo "usage: $0 <base|rom|both> <round> <logs folder> <state dir>"; exit 2; }
cd "$(dirname "$(readlink -f "$0")")"; . ./fbl_round_env.sh
nice -n 19 python3 ../lab_fbl/round.py --method ours21 --controller FBL --variant $1 --round $2 --logs "$3" --state-dir "$4" --grad-mode reverse --osc-restart --fit-downwash-only --flight-voltage
