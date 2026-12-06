#!/usr/bin/env python3
"""NS2 transfer / double-counting check (desk only, read-only on rounds_kd uSD merged files). For every round of S0-S3 (and FBL base / rom / both for the z-error row):
measured residual (z) = the firmware's own filtered estimate a_imu_f - a_rpm_f (omar_a_imu_fz - omar_a_rpm_fz: 2nd-order Butterworth, DShot rpm, controller mass 0.0427; logged for all four Omar-tree strategies; INDI (S1 / S3)
applies exactly -res); NS2 prediction = the logged rnn_pred_z (NS2 is evaluated and logged under every strategy, applied only with rnn.en 1 = S2 / S3), checked against an offline recompute (ns2_torch, ns2_v2.npz, logged
own and top states, gate and clamp as the firmware, held 10 ticks). Window 2 s < t <= scenario end. Scores raw and with each flight's mean removed ('dyn'). Downwash mask = top above (dz > 0.1 m) and |dx|, |dy| < 0.2 m.
Solo baseline per round = mean res and mean NS2 output of that round's CIRCLE + FIG8 flights (no neighbour: the constant thrust-model offset and NS2's ground term); 'dw' = value minus the baseline.
FBL: the INDI block runs after the FBL branch returns, so FBL logs have no a_imu_f / a_rpm_f: only the z error in the downwash mask is reported for FBL.
  usage: ns2_check.py <out json>"""
import sys, json, glob, os
from pathlib import Path
sys.dont_write_bytecode = True
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; LOGS = HOME / 'flying_robot_course/experiments/logs/usd_merged/rounds_kd'
sys.path.insert(0, str(FBLC / 'simulator')); sys.path.insert(0, str(FBLC / 'experiments/diffcotune'))
import numpy as np, pandas as pd, torch
from frsim.scenarios import Motion, study_cells, tuning_cells
from frsim.flightplan import FlightPlan
import ns2_torch as NT
NET = NT.load(str(FBLC / 'simulator/frsim/data/ns2_v2.npz'), dev='cpu'); MASS = 0.0427


def scen_s(s, cell): return float(FlightPlan(Motion(s, study_cells('A4')[cell] if s == 'A4' else tuning_cells(s)[cell])).scenario_s)


def load(path, s, cell):
    d = pd.read_csv(path, comment='#'); pb = [k.split('.')[0] for k in d.columns if k.endswith('.est_qx') and k.startswith('cf5')][0] + '.'
    pt = ([k.split('.')[0] for k in d.columns if k.endswith('.est_qx') and k.startswith('cf_second')] or [None])[0]
    t = d['t'].values; m = (t > 2.0) & (t <= scen_s(s, cell)); g = lambda n, p=pb: d[p + n].values.astype(float)
    o = dict(t=t[m], z_err=(g('z') - g('ctrltarget_z'))[m], res=(g('omar_a_imu_fz') - g('omar_a_rpm_fz'))[m], pred=g('rnn_pred_z')[m], has_indi_log=bool(np.abs(g('omar_a_imu_fz')).max() > 0))
    if pt:
        pt += '.'; own = np.c_[g('x'), g('y'), g('z')]; top = np.c_[g('x', pt), g('y', pt), g('z', pt)]; ov = np.c_[g('vx'), g('vy'), g('vz')]; tv = np.c_[g('vx', pt), g('vy', pt), g('vz', pt)]
        dp = top - own; dv = tv - ov; o['mask'] = ((dp[:, 2] > 0.1) & (np.abs(dp[:, 0]) < 0.2) & (np.abs(dp[:, 1]) < 0.2))[m]; o['dz'] = dp[m, 2]
        with torch.no_grad():
            T = lambda a: torch.tensor(a, dtype=torch.float32)
            f = NT.faz(NET, T(dp), T(dv), T(own[:, 2]), T(ov), MASS, T(dp[:, 2]) > 0).numpy().astype(float)
        idx = (np.arange(len(f)) // 5) * 5          # held 10 ticks = 5 rows at 500 Hz
        o['pred_off'] = f[idx][m]
    else: o['mask'] = np.zeros(m.sum(), bool)
    return o


def sc(p, y):
    e = p - y; ed = (p - p.mean()) - (y - y.mean())
    return dict(rmse=float(np.sqrt(np.mean(e ** 2))), r2=float(1 - np.mean(e ** 2) / y.var()), rmse_dyn=float(np.sqrt(np.mean(ed ** 2))), r2_dyn=float(1 - np.mean(ed ** 2) / y.var()), corr=float(np.corrcoef(p, y)[0, 1]), n=int(len(y)))


out = {}
for C in ('S0', 'S1', 'S2', 'S3', 'FBL/base', 'FBL/rom', 'FBL/both'):
    for rd in sorted(glob.glob(str(LOGS / C / 'round_*'))):
        if 'not_used' in rd: continue
        man = {f['scenario']: f for f in json.load(open(Path(rd) / 'flights.json')) if f['role'] == 'tuning'}
        solo = [load(Path(rd) / man[s]['file'], s, man[s]['cell']) for s in ('CIRCLE', 'FIG8') if s in man]
        base_res = float(np.mean([x['res'].mean() for x in solo])) if solo else float('nan'); base_pred = float(np.mean([x['pred'].mean() for x in solo])) if solo else float('nan')
        for s in ('A1', 'A8', 'A4'):
            if s not in man: continue
            o = load(Path(rd) / man[s]['file'], s, man[s]['cell']); k = '%s %s %s' % (C, Path(rd).name, s); mk = o['mask']
            r = dict(ctrl=C, round=Path(rd).name, scen=s, mask_frac=float(mk.mean()), z_err_mask_cm=100 * float(o['z_err'][mk].mean()) if mk.any() else float('nan'), z_err_all_cm=100 * float(o['z_err'].mean()), has_indi_log=o['has_indi_log'])
            if o['has_indi_log']:
                r.update(score=sc(o['pred'], o['res']), score_mask=sc(o['pred'][mk], o['res'][mk]) if mk.sum() > 50 else None, recompute_vs_logged=sc(o['pred_off'], o['pred']) if 'pred_off' in o else None,
                         base_res=base_res, base_pred=base_pred, res_mask=float(o['res'][mk].mean()) if mk.any() else float('nan'), pred_mask=float(o['pred'][mk].mean()) if mk.any() else float('nan'))
                r['dw_res'] = r['res_mask'] - base_res; r['dw_pred'] = r['pred_mask'] - base_pred
            out[k] = r; print(k, json.dumps({a: (round(b, 3) if isinstance(b, float) else b) for a, b in r.items() if not isinstance(b, dict)}), ('score dyn R2 %.3f rmse %.3f | recompute corr %.3f' % (r['score']['r2_dyn'], r['score']['rmse_dyn'], r['recompute_vs_logged']['corr'] if r.get('recompute_vs_logged') else float('nan'))) if 'score' in r else '', flush=True)
json.dump(out, open(sys.argv[1], 'w'), indent=1, default=float)
