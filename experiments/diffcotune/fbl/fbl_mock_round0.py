#!/usr/bin/env python3
"""F6 dry-round helper (desk only, no real FBL flight with the current controller exists): the 5 tuning 'flights' of FBL round 0 as fake merged uSD files = frsim flights of the frozen KD plant (default; --plant p1 = old plant P1, on which preset 1 crashes in A1) at the per-scenario voltage, with the gains of <state dir>/round_0/gains.yaml (variant both),
seeds seed-base + i (default 100), written like lab/fake_round_flights.py plus a `cf5_dry.vbat` column (3.45 3.55 3.70 3.65 3.50 V per scenario in tuning order A1 A8 CIRCLE FIG8 A4) and flights.json (lab order A1 A8 A4 CIRCLE FIG8 by modification time).
usage (after `. fbl_round_env.sh`): fbl_mock_round0.py --state-dir <dir with round_0> --out <folder>"""
import argparse, os, sys, time, json
from pathlib import Path
import numpy as np
os.environ['DIFFCOTUNE_CONTROLLER'] = 'FBL'; os.environ.setdefault('DIFFCOTUNE_FBL_VARIANT', 'both')
HERE = Path(__file__).resolve().parent; LAB = HERE.parent / 'lab'; LABF = HERE.parent / 'lab_fbl'
sys.argv_save = list(sys.argv); sys.argv += ['--controller', 'FBL', '--variant', 'both', '--method', 'ours21']
sys.path.insert(0, str(LAB)); sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE.parent / 'dryrun')); sys.path.insert(0, str(LABF))
import round as RD  # noqa  (lab_fbl/round.py)
import loop_lib as L  # noqa
import fake_usd as F  # noqa
import lab_pool_r33_fbl as LR  # noqa
sys.argv = sys.argv_save
if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--state-dir', required=True); ap.add_argument('--out', required=True); ap.add_argument('--plant', choices=['kd', 'p1'], default='kd'); ap.add_argument('--seed-base', type=int, default=100); a = ap.parse_args()
    phi = RD.yaml_to_phi(Path(a.state_dir) / 'round_0' / 'gains.yaml'); gains = L.gains_of(phi); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    VB = dict(A1=3.45, A8=3.55, CIRCLE=3.70, FIG8=3.65, A4=3.50); LAB_ORDER = ['A1', 'A8', 'A4', 'CIRCLE', 'FIG8']; man = []
    for i, (s, c) in enumerate(L.TUNING):
        tr, stable = F.fly_500hz(s, c, gains, (LR.fitted_plant(np.zeros(L.N_BETA), VB[s]) if a.plant == 'kd' else L.PLANTS['P1']), a.seed_base + i); p = out / ('%s_r0_merged_usd.csv' % s); F.write_merged(p, tr, s, c)
        lines = p.read_text().split('\n'); k = 2; lines[k] = lines[k] + ',cf5_dry.vbat'
        for j in range(k + 1, len(lines)):
            if lines[j]: lines[j] += ',%r' % VB[s]
        p.write_text('\n'.join(lines)); t0 = time.time() + LAB_ORDER.index(s); os.utime(p, (t0, t0))
        man.append(dict(file=p.name, scenario=s, cell=0, role='tuning', attempt=1, rotate_deg=0, lag_s=0)); print('wrote', p.name, 'stable', stable, flush=True)
    json.dump(man, open(out / 'flights.json', 'w'), indent=1)
