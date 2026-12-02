#!/usr/bin/env python3
"""F4 step 2 gates: forward check of fbl_model_r33 (KD tuning model) against frsim FBL on the estimator path (kd_fbl_ekf.patch, FRSIM_FBL_EKF=1) with the KD options, noise off in both, per variant and cell.
Pass = relative 3-D RMS difference over the scoring window <= 0.5 % (as forward_check_fbl.py) and the same crash flag.  Rows: KD (psi = 0) and KDfit (psi = log(0.9, 1.2, 1.2, 0.8)).
  F4_SIM=<patched frsim parent dir> DIFFCOTUNE_PLANT=r33 python3 forward_check_fbl_r33.py [--procs 3] [--variants both rom base] [--scen A1 ...] [--out FILE]"""
import argparse, json, os, sys, time
from multiprocessing import Pool
from pathlib import Path
sys.dont_write_bytecode = True
os.environ.setdefault('OMP_NUM_THREADS', '2'); os.environ['DIFFCOTUNE_PLANT'] = 'r33'; os.environ['FRSIM_FBL_EKF'] = '1'
os.environ['FRSIM_FIRMWARE_BUILD'] = '/home/georg/Desktop/flying_robot_course_fbl/simulator/_build/crazyflie-firmware/build'
HERE = Path(__file__).resolve().parent
SIM = os.environ.get('F4_SIM', '/home/georg/Desktop/frc_desk_audit/simulator')
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, SIM)
import numpy as np, torch
from frsim import config            # the patched / audit frsim first: reference.py of this checkout inserts the old simulator path
import reference as R
import fbl_model as F
import fbl_model_r33 as M
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import study_cells, tuning_cells

TOL_PCT = 0.5
CELLS = {'A1': ('tuning', tuning_cells('A1')[0]), 'A8': ('tuning', tuning_cells('A8')[0]), 'CIRCLE': ('tuning', tuning_cells('CIRCLE')[0]), 'FIG8': ('tuning', tuning_cells('FIG8')[0]),
         'A4': ('tuning', study_cells('A4')[0]), 'A4c2': ('test', study_cells('A4')[1]), 'OVAL': ('test', study_cells('OVAL')[0])}
SCEN_OF = {'A4c2': 'A4'}
ROWS = {'KD': np.zeros(4), 'KDfit': np.log([0.9, 1.2, 1.2, 0.8])}


def _frsim(args):
    variant, scen, cell, psi = args
    os.environ['FRSIM_FBL_VARIANT'] = variant; os.environ['FRSIM_FBL_EKF'] = '1'
    plant = config.plant_with(M.fitted_plant33(psi))
    r = run_episode(EpisodeConfig('FBL', scen, cell, {}, 'nominal', 0, plant=plant, noise=False, record_state=True))
    return r.state_trace


def win_rms(t, p, rp, scen_s):
    m = (t > config.SCORE_AFTER_S) & (t <= scen_s)
    return 100 * float(np.sqrt(np.mean(np.sum((p[m] - rp[m]) ** 2, -1))))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--procs', type=int, default=3); ap.add_argument('--out', default=str(HERE / 'forward_check_fbl_r33.json'))
    ap.add_argument('--variants', nargs='+', default=['both', 'rom', 'base']); ap.add_argument('--scen', nargs='+', default=list(CELLS)); a = ap.parse_args()
    names = list(ROWS); psi = torch.as_tensor(np.stack([ROWS[n] for n in names]), dtype=torch.float64); phi = torch.zeros(len(names), 6, dtype=torch.float64)
    table = []
    for var in a.variants:
        jobs = [(var, SCEN_OF.get(s, s), CELLS[s][1], ROWS[n]) for s in a.scen for n in names]; t0 = time.time()
        with Pool(a.procs, maxtasksperchild=20) as pool: res = pool.map(_frsim, jobs, chunksize=1)
        fr = {(s, n): res[i * len(names) + j] for i, s in enumerate(a.scen) for j, n in enumerate(names)}
        print('variant %s: frsim %d episodes %.0f s' % (var, len(jobs), time.time() - t0), flush=True)
        for s in a.scen:
            sc = SCEN_OF.get(s, s); ref = R.build(sc, CELLS[s][1]); t1 = time.time()
            with torch.no_grad(): out = F.rollout(ref, phi, psi, variant=var)
            print('  %s %s model %.0f s' % (var, s, time.time() - t1), flush=True)
            for j, n in enumerate(names):
                pt, vt, qt, tt = out['x'][:, j].numpy(), out['v'][:, j].numpy(), out['q'][:, j].numpy(), out['t']
                win = (tt > 0) & (tt <= ref.scenario_s); tilt_t = float(F.tilt_deg(out['q'][:, j])[win].max())
                tr = fr[(s, n)]; k = min(len(tr), len(tt)); pf, vf, qf = tr[:k, 1:4], tr[:k, 4:7], tr[:k, 7:11]; rp = tr[:k, 14:17]
                row = dict(variant=var, scenario=s, row=n, rms3d_frsim_cm=win_rms(tr[:k, 0], pf, rp, ref.scenario_s), rms3d_model_cm=win_rms(tr[:k, 0], pt[:k], rp, ref.scenario_s))
                row['rel_diff_pct'] = 100 * abs(row['rms3d_model_cm'] - row['rms3d_frsim_cm']) / max(row['rms3d_frsim_cm'], 1e-9)
                row['max_pos_diff_mm'] = 1000 * float(np.max(np.linalg.norm(pf - pt[:k], axis=-1))); row['max_vel_diff_mm_s'] = 1000 * float(np.max(np.linalg.norm(vf - vt[:k], axis=-1)))
                dq = np.degrees(2 * np.arccos(np.abs(np.sum(qf * qt[:k], -1)).clip(0, 1))); row['max_att_diff_deg'] = float(dq.max())
                tilt_f = float(np.degrees(2 * np.arcsin(np.sqrt(np.clip(qf[:, 0] ** 2 + qf[:, 1] ** 2, 0, 1)))).max())
                row['tilt_max_frsim'] = tilt_f; row['tilt_max_model'] = tilt_t; row['crash_frsim'] = bool(tilt_f >= config.CRASH_TILT_DEG['fbl']); row['crash_model'] = bool(tilt_t >= config.CRASH_TILT_DEG['fbl'])
                row['pass'] = bool(row['rel_diff_pct'] <= TOL_PCT and row['crash_frsim'] == row['crash_model'])
                table.append(row)
    json.dump(table, open(a.out, 'w'), indent=1)
    print('variant scen row rms_frsim rms_model rel% maxpos_mm maxvel_mm/s maxatt_deg pass')
    for r in table: print('%-5s %-7s %-6s %8.4f %8.4f %7.4f %9.3f %9.3f %8.4f %s' % (r['variant'], r['scenario'], r['row'], r['rms3d_frsim_cm'], r['rms3d_model_cm'], r['rel_diff_pct'], r['max_pos_diff_mm'], r['max_vel_diff_mm_s'], r['max_att_diff_deg'], r['pass']))
    print('FORWARD CHECK FBL r33: %s (%d cells, tolerance %.1f %% relative 3-D RMS)' % ('PASS' if all(r['pass'] for r in table) else 'FAIL', len(table), TOL_PCT))


if __name__ == '__main__':
    main()
