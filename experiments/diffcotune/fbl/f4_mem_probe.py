#!/usr/bin/env python3
"""F4: peak RSS and time of ONE reverse-mode task gradient of fbl_model_r33 (compiled, 1 row, noise-free) on one scenario at a given horizon (seconds of the scoring window), one fresh process per call (ru_maxrss).
  F4_SIM=... python3 f4_mem_probe.py <scen> <horizon_s | 0 = whole scenario> [--no-compile]"""
import os, sys, time, resource
sys.dont_write_bytecode = True
os.environ['DIFFCOTUNE_PLANT'] = 'r33'; os.environ['FRSIM_FBL_EKF'] = '1'; os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ['FRSIM_FIRMWARE_BUILD'] = '/home/georg/Desktop/flying_robot_course_fbl/simulator/_build/crazyflie-firmware/build'
sys.path.insert(0, '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'); sys.path.insert(0, os.environ.get('F4_SIM', '/home/georg/Desktop/frc_desk_audit/simulator'))
import numpy as np, torch
from frsim import config
import reference as R, costs as C, fbl_model as F
from frsim.scenarios import study_cells, tuning_cells
scen, hz = sys.argv[1], float(sys.argv[2]); comp = '--no-compile' not in sys.argv; rows = int(sys.argv[sys.argv.index('--rows') + 1]) if '--rows' in sys.argv else 1
cell = study_cells('A4')[0] if scen == 'A4' else tuning_cells(scen)[0]; ref = R.build(scen, cell)
nb = (int(np.searchsorted(ref.time_s, config.SCORE_AFTER_S + hz)) // 2 + 1) if hz > 0 else None
t0 = time.time(); z = torch.zeros(1, 10, dtype=torch.float64, requires_grad=True)
import fbl_model_r33 as M
nz = [M.frsim_noise_fbl33(6000 + k, ref.n_ticks, bool(ref.has_top)) for k in range(rows)] if rows > 1 else None
out = F.rollout(ref, z[:, :6].expand(rows, 6), z[:, 6:].expand(rows, 4), compile=comp, n_blocks=nb, noise=nz); J = C.j_task(out, ref.scenario_s).mean(); t1 = time.time(); J.backward()
print('%s rows %d horizon %.1f s blocks %s: forward %.0f s, backward %.0f s, peak RSS %.2f GB, J %.3e' % (scen, rows, hz, nb, t1 - t0, time.time() - t1, resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, float(J)), flush=True)
