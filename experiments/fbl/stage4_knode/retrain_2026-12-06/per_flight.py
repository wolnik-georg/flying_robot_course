#!/usr/bin/env python3
"""Per-flight z-residual RMSE of the saved nets (run_retrain.py) against the ROM at the same C_D, on every test flight (base round 2, rom, both). Flight spread of the gain. usage: per_flight.py > per_flight.md"""
import sys, json
from pathlib import Path
import numpy as np, torch
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE.parents[1]))
import run_retrain as RR  # noqa
from common.vehicle import OUR  # noqa
from knode_train import setup_ode  # noqa
import real_experiments as RE  # noqa
torch.set_num_threads(2)
files = RR.flights('base', (2,)) + RR.flights('rom') + RR.flights('both')
nets = {}
for run in ('A_cd0.55', 'B_cd_refit'):
    for s in (0, 1, 2):
        ck = torch.load(HERE / ('knode_fblbase_%s_s%d.pth' % (run, s)), map_location='cpu', weights_only=False); b, ode = setup_ode(ck['c_d'], vehicle=OUR, train_torque_net=False, hidden_f=4); ode.load_state_dict(ck['state_dict']); nets[(run, s)] = (b, ode, ck['c_d'])
rows = []; out = {}
print('| flight | rows | ROM 0.55 | ROM 0.50 | net A mean (3 seeds) | A vs ROM 0.55 | net B mean | B vs ROM 0.50 |'); print('|---|---|---|---|---|---|---|---|')
for f in files:
    S = RR.pairs([f]); e = lambda p: float(np.sqrt(np.mean((p[:, 2] - S['label'][:, 2]) ** 2)))
    r55 = e(RR.rom(S, 0.55)); r50 = e(RR.rom(S, 0.50))
    A = [e(RE.residual_pred(*nets[('A_cd0.55', s)][:2], S['y0'], 0.55)) for s in range(3)]; B = [e(RE.residual_pred(*nets[('B_cd_refit', s)][:2], S['y0'], nets[('B_cd_refit', s)][2])) for s in range(3)]
    nm = f.split('rounds_kd/FBL/')[-1]; out[nm] = dict(rows=len(S['label']), rom055=r55, rom050=r50, A=A, B=B)
    print('| %s | %d | %.3f | %.3f | %.3f | %+.1f %% | %.3f | %+.1f %% |' % (nm, len(S['label']), r55, r50, np.mean(A), 100 * (np.mean(A) / r55 - 1), np.mean(B), 100 * (np.mean(B) / r50 - 1)), flush=True)
pb = [100 * (np.mean(v['B']) / v['rom050'] - 1) for v in out.values()]; pa = [100 * (np.mean(v['A']) / v['rom055'] - 1) for v in out.values()]
print('\nnet B vs ROM 0.50 over %d test flights: median %+.1f %%, min %+.1f, max %+.1f, flights better %d / %d' % (len(pb), np.median(pb), min(pb), max(pb), sum(x < 0 for x in pb), len(pb)))
print('net A vs ROM 0.55: median %+.1f %%, min %+.1f, max %+.1f, flights better %d / %d' % (np.median(pa), min(pa), max(pa), sum(x < 0 for x in pa), len(pa)))
json.dump(out, open(HERE / 'per_flight.json', 'w'), indent=1)
