#!/usr/bin/env python3
"""F4 step 2: noise-on forward check of fbl_model_r33: the model with frsim_noise_fbl33(seed) against frsim FBL on the estimator path with noise on, same seed (draw order peer / state / gyro / accelerometer per tick, mocap stream seed + 104729).
  F4_SIM=<patched frsim parent> python3 forward_check_fbl_r33_noise.py [--scen A1 A8] [--seeds 0 1]"""
import argparse, json, os, sys
from pathlib import Path
sys.dont_write_bytecode = True
os.environ.setdefault('OMP_NUM_THREADS', '2'); os.environ['DIFFCOTUNE_PLANT'] = 'r33'; os.environ['FRSIM_FBL_EKF'] = '1'
os.environ['FRSIM_FIRMWARE_BUILD'] = '/home/georg/Desktop/flying_robot_course_fbl/simulator/_build/crazyflie-firmware/build'
HERE = Path(__file__).resolve().parent; SIM = os.environ.get('F4_SIM', '/home/georg/Desktop/frc_desk_audit/simulator')
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, SIM)
import numpy as np, torch
from frsim import config
import reference as R, fbl_model as F, fbl_model_r33 as M
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import study_cells, tuning_cells
ap = argparse.ArgumentParser(); ap.add_argument('--scen', nargs='+', default=['A1', 'A8']); ap.add_argument('--seeds', nargs='+', type=int, default=[0, 1]); a = ap.parse_args()
rows = []
for s in a.scen:
    cell = study_cells('A4')[0] if s == 'A4' else tuning_cells(s)[0]; ref = R.build(s, cell)
    for sd in a.seeds:
        tr = run_episode(EpisodeConfig('FBL', s, cell, {}, 'nominal', sd, plant=config.plant_with(M.fitted_plant33(np.zeros(4))), noise=True, record_state=True)).state_trace
        with torch.no_grad(): out = F.rollout(ref, torch.zeros(1, 6, dtype=torch.float64), torch.zeros(1, 4, dtype=torch.float64), noise=[M.frsim_noise_fbl33(sd, ref.n_ticks, bool(ref.has_top))])
        pt, tt = out['x'][:, 0].numpy(), out['t']; k = min(len(tr), len(tt)); m = (tr[:k, 0] > config.SCORE_AFTER_S) & (tr[:k, 0] <= ref.scenario_s)
        rms = lambda p: 100 * float(np.sqrt(np.mean(np.sum((p[m] - tr[:k, 14:17][m]) ** 2, -1))))
        r = dict(scenario=s, seed=sd, rms_frsim=rms(tr[:k, 1:4]), rms_model=rms(pt[:k]), max_pos_diff_mm=1000 * float(np.max(np.linalg.norm(tr[:k, 1:4] - pt[:k], axis=-1))))
        r['rel_pct'] = 100 * abs(r['rms_model'] - r['rms_frsim']) / r['rms_frsim']; rows.append(r); print('%-6s seed %d  rms frsim %.4f model %.4f  rel %.3f %%  max pos diff %.3f mm' % (s, sd, r['rms_frsim'], r['rms_model'], r['rel_pct'], r['max_pos_diff_mm']), flush=True)
json.dump(rows, open(HERE / 'forward_check_fbl_r33_noise.json', 'w'), indent=1)
