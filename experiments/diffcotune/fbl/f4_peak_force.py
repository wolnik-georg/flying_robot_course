#!/usr/bin/env python3
"""F4 step 3: FBL's peak per-motor force against the motor cap (thrust curve at full duty and the supply voltage; 0.259 N at 3.6 V) in A1 / A4 / A8: frsim FBL on KD (estimator path, 3 seeds, commanded force after the mixer / battery path,
record_cmd) and the real 10-26 flights (logged motor command m1..m4 = 16-bit duty, supply = logged vbat).
  F4_SIM=<patched frsim parent> python3 f4_peak_force.py"""
import os, sys, json
sys.dont_write_bytecode = True
os.environ['FRSIM_FIRMWARE_BUILD'] = '/home/georg/Desktop/flying_robot_course_fbl/simulator/_build/crazyflie-firmware/build'; os.environ['FRSIM_FBL_EKF'] = '1'
SIM = os.environ.get('F4_SIM', '/home/georg/Desktop/frc_desk_audit/simulator'); sys.path.insert(0, SIM)
import numpy as np, pandas as pd
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import study_cells, tuning_cells
KD = json.load(open('/home/georg/Desktop/frc_desk_audit/experiments/desk_s1_gap/KD_frsim_overrides.json'))
C0, C1, C2, C3 = -0.014058926705279723, 0.04265273261724981, 0.0018327760144017432, 0.0020576974784587178
curve = lambda v: C0 + C1 * v + C2 * v ** 2 + C3 * v ** 3
CAP36 = curve(3.6)
cells = [('A1', tuning_cells('A1')[0]), ('A4 off0.075', study_cells('A4')[0]), ('A4 off0.125', study_cells('A4')[0]), ('A8', tuning_cells('A8')[0])]
cells[1] = ('A4 off0.075', dict(study_cells('A4')[0], offset=0.075)); cells[2] = ('A4 off0.125', dict(study_cells('A4')[0], offset=0.125))
rows = []
for name, cell in cells:
    scen = name.split()[0]
    for seed in (0, 1, 2):
        r = run_episode(EpisodeConfig('FBL', scen, cell, {}, 'nominal', seed, plant=config.plant_with(KD), noise=True, record_state=True, record_cmd=True))
        c = np.array(r.cmd_trace); f = c[:, 5:9]; m = c[:, 0] > 2.0
        rows.append(dict(src='sim KD', cell=name, seed=seed, peak_N=float(f[m].max()), p99_N=float(np.percentile(f[m].max(1), 99)), frac_at_cap=float((f[m].max(1) >= 0.995 * CAP36).mean()), cap_N=CAP36))
root = '/home/georg/Desktop/flying_robot_course'
for b in ('bank_fbl_b1_ours_2026-10-26', 'bank_fbl_bV_learned_2026-10-26'):
    for fl in json.load(open('%s/experiments/logs/%s/training_manifest.json' % (root, b)))['flights']:
        d = pd.read_csv(root + '/' + fl['path'], comment='#'); p = [k.split('.')[0] for k in d.columns if k.endswith('.est_qx') and k.startswith('cf5')][0] + '.'
        meta = json.load(open('%s/experiments/logs/%s_%s_%s.meta.json' % (root, fl['scenario'], fl['date'], fl['stamp']))); t = d['t'].values
        ratio = np.stack([d[p + 'motor_m%d' % k].values for k in (1, 2, 3, 4)], 1) / 65535.0; vb = d[p + 'vbat'].values; m = (t > 2.0) & (t <= 15.0) & (vb > 2.5)
        f = curve(ratio * vb[:, None]); capv = curve(vb)
        name = fl['scenario'] + (' off%.3g' % meta['params']['offset'] if fl['scenario'] == 'A4' else '')
        rows.append(dict(src='real', cell=name, seed=fl['stamp'], peak_N=float(f[m].max()), p99_N=float(np.percentile(f[m].max(1), 99)), frac_at_cap=float((ratio[m].max(1) >= 0.995).mean()), cap_N=float(capv[m].mean()), peak_ratio=float(ratio[m].max())))
df = pd.DataFrame(rows); df.to_csv(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'kd_replay', 'f4_peak_force.csv'), index=False)
pd.set_option('display.width', 200); print(df.round(4).to_string(index=False))
print(df.groupby(['src', 'cell'])[['peak_N', 'p99_N', 'frac_at_cap']].max().round(4).to_string())
