#!/usr/bin/env python3
"""Correct-variant preview (information only) of a flown FBL set: gains of kd81/<group>/round_<N>, plant of the desk step that wrote them (KD + the fitted beta psi_after_fit of round N-1, per-scenario logged
voltage flight_voltage_v of round N-1, ekf_phase_ms 0 = fbl_model_r33.fitted_plant33), preview seeds 2000 / 2001, frsim of the FBL checkout (variant lines). Compared with the preview the round printed (flown 'both' by the bug)
and the real flights of round N where they exist. usage: preview_fix.py <FBLbase|FBLrom> <N> <out json>"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
G, N, OUTF = sys.argv[1], int(sys.argv[2]), sys.argv[3]; VAR = G[3:]
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; S1G = HOME / 'frc_desk_s1gap'; KD81 = S1G / 'experiments/desk_s1_gap/results/kd81'; LOGS = HOME / 'flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL'
os.environ.update(FRSIM_FBL_VARIANT=VAR, FRSIM_FBL_EKF='1', FRSIM_FIRMWARE_BUILD=str(FBLC / 'simulator/_build/crazyflie-firmware/build'), DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_FBL_VARIANT=VAR, DIFFCOTUNE_METHOD='ours21', CUDA_VISIBLE_DEVICES='-1')
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
for p in (str(FBLC / 'experiments/diffcotune'), str(FBLC / 'experiments/diffcotune/lab_fbl')): sys.path.insert(1, p)
import numpy as np, yaml
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import study_cells, tuning_cells
import reference as R, usd_ingest as U
assert frsim.__file__.startswith(str(FBLC / 'simulator'))
kd = json.load(open(S1G / 'experiments/desk_s1_gap/KD_frsim_overrides.json'))
prev = json.load(open(KD81 / G / ('round_%d' % (N - 1)) / 'report.json')); psi = np.asarray(prev['psi_after_fit'], float); volts = prev['flight_voltage_v']
d = yaml.safe_load(open(KD81 / G / ('round_%d' % N) / 'gains.yaml'))['robots']['cf5']['firmware_params']['ctrlFbl']; gains = {k: float(d[k]) for k in ('kp_xy', 'kv_xy', 'ki_xy', 'kp_z', 'kv_z', 'ki_z')}
old = json.load(open(KD81 / G / ('round_%d' % N) / 'preview.json'))
real = {}
rp = KD81 / G / ('round_%d' % N) / 'report.json'
if rp.exists(): real = {f['scenario']: f['rms3d_cm'] for f in json.load(open(rp))['flights'] if f.get('used')}
elif (LOGS / VAR / ('round_%d' % N) / 'flights.json').exists():
    for f in json.load(open(LOGS / VAR / ('round_%d' % N) / 'flights.json')):
        if f['role'] != 'tuning': continue
        c = study_cells('A4')[f['cell']] if f['scenario'] == 'A4' else tuning_cells(f['scenario'])[f['cell']]
        g = U.ingest_flight(LOGS / VAR / ('round_%d' % N) / f['file'], f['scenario'], c, rotate_deg=f.get('rotate_deg'), lag_s=f.get('lag_s')); real[f['scenario']] = g.get('rms3d_cm')
import re
def _printed(s):          # the 'new' values of the preview text the round printed
    for l in old['text'].split('\n'):
        if l.strip().startswith(s + ' '): return [float(x) for x in re.findall(r'([0-9.]+) cm', l.split('best:')[0])]
out = dict(group=G, round=N, gains=gains, psi=psi.tolist(), volts=volts, scen={})
for s in ('A1', 'A8', 'CIRCLE', 'FIG8', 'A4'):
    cell = study_cells('A4')[0] if s == 'A4' else tuning_cells(s)[0]; sc = R.build(s, cell).scenario_s
    o = dict(kd); o['thrust_linear_gain'] = float(o['thrust_linear_gain'] * np.exp(psi[0])); o['motor_lag_ms'] = float(o['motor_lag_ms'] * np.exp(psi[1])); o['downwash_scale'] = float(o['downwash_scale'] * np.exp(psi[2])); o['plume_scale'] = float(o['plume_scale'] * np.exp(psi[3])); o['ekf_phase_ms'] = 0.0
    v = volts.get(s) if isinstance(volts, dict) else None
    if v is not None: o['battery_voltage_v'] = float(v)
    rms = []
    for seed in (2000, 2001):
        r = run_episode(EpisodeConfig('FBL', s, cell, gains, 'nominal', seed, plant=config.plant_with(o), noise=True, record_state=True)); t = r.state_trace[:, 0]; m = (t > config.SCORE_AFTER_S) & (t <= sc); e = r.state_trace[m, 1:4] - r.state_trace[m, 14:17]
        rms.append(100 * float(np.sqrt(np.mean(np.sum(e ** 2, 1)))))
    out['scen'][s] = dict(fixed=rms, printed=_printed(s), real=real.get(s))
    print(G, N, s, 'fixed %s printed %s real %s' % (np.round(rms, 2).tolist(), out['scen'][s]['printed'] and np.round(out['scen'][s]['printed'], 2).tolist(), real.get(s)), flush=True)
json.dump(out, open(OUTF, 'w'), indent=1, default=float)
