#!/bin/bash
# rate-loop identification in the frozen sim: single-frequency jerk injection (w_des_y excited directly, recorded directly) on the solo FIG8, lock-in at the injected frequency
for fa in "0.2 0.12" "0.35 0.5" "0.5 1.0" "1.0 2.0" "2.0 3.0" "5.0 3.0" "10.0 3.0"; do set -- $fa; PROBE_JERK_CHIRP=$2,$1,$1,7.0 python3 probe.py FIG8 0 rate_sine_$1.npz 2>&1 | grep -v -i "warn\|cuda" | tail -1; done
PROBE_JERK_STEP=3,0.2 python3 probe.py FIG8 0 rate_step_FIG8.npz 2>&1 | grep -v -i "warn\|cuda" | tail -1
