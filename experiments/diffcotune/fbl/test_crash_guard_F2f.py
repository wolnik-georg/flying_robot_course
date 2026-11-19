#!/usr/bin/env python3
"""Stage F2f unit test (test c): the model crash guard on mocked cell results. Run: DIFFCOTUNE_CONTROLLER=FBL DIFFCOTUNE_GRAD_MODE=cfwd DIFFCOTUNE_MODEL_CRASH_GUARD=1 python3 fbl/test_crash_guard_F2f.py"""
import os, sys
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_MODEL_CRASH_GUARD='1', DIFFCOTUNE_FBL_VARIANT='rom', CUDA_VISIBLE_DEVICES='-1')
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE.parent / 'dryrun'))
import numpy as np
import loop_lib as L
ok = lambda c, m: (print(('PASS ' if c else 'FAIL ') + m), c)[1]
res_all = []
cells = [('A1', {'c': 1}), ('A8', {'c': 2}), ('CIRCLE', {'c': 3}), ('FIG8', {'c': 4}), ('A4', {'c': 5})]
def info(crash, tilt=10.0, onset=None): return dict(crash=crash, max_tilt=tilt, onset_s=onset)
g = lambda v: np.full(10, v, float)
class FakePool:          # stands in for multiprocessing.Pool: map(worker_rollout, jobs) -> the prepared results
    def __init__(self, results): self.results = results
    def map(self, fn, jobs, chunksize=1): assert len(jobs) == len(self.results); return self.results
def make(results):
    p = object.__new__(L.Pool); p.pool = FakePool(results); p.states = L.ALL_STATES; p.noise_seeds = None; p.drop_log = []; return p
# 1. one crashing cell (A4, huge J and gradient): dropped, mean = mean of the other four
r1 = [(1.0, g(1.0), info(False)), (2.0, g(2.0), info(False)), (3.0, g(3.0), info(False)), (4.0, g(4.0), info(False)), (1e9, g(1e9), info(True, 121.0, 14.07))]
J, gr = make(r1).rollouts('task', np.zeros(14), None, scen_list=cells)
good = ok(J == 2.5 and np.allclose(gr, 2.5), 'one crashing cell dropped: J %.3f = mean of the other four (2.5), gradient equal weights' % J)
p = make(r1); p.rollouts('sysid', np.zeros(14), {}, scen_list=cells)
good &= ok(len(p.drop_log) == 1 and p.drop_log[0]['dropped'][0]['scenario'] == 'A4' and p.drop_log[0]['dropped'][0]['max_tilt'] == 121.0 and p.drop_log[0]['dropped'][0]['onset_s'] == 14.07, 'drop recorded with scenario, cell, max tilt, onset (sysid step too)')
good &= ok(L.guard_summary(p.drop_log)['dropped'][0]['calls_dropped'] == 1, 'guard_summary counts the dropped call')
# 2. non-finite J of a crashed cell is dropped too (no NaN in the mean)
r2 = [(1.0, g(1.0), info(False))] * 4 + [(float('nan'), g(float('nan')), info(True, 90.0, 5.0))]
J, gr = make(r2).rollouts('task', np.zeros(14), None, scen_list=cells); good &= ok(J == 1.0 and np.isfinite(gr).all(), 'NaN of a crashed cell does not reach the mean')
# 3. nothing crashes: identical to the plain mean (what the guard-off path computes)
r3 = [(float(i + 1), g(i + 1.0), info(False)) for i in range(5)]
J, gr = make(r3).rollouts('task', np.zeros(14), None, scen_list=cells); good &= ok(J == 3.0 and np.allclose(gr, 3.0), 'no crash: plain mean over all five cells')
# 4. all cells crash: stop
r4 = [(1.0, g(1.0), info(True, 60.0, 3.0))] * 5
try: make(r4).rollouts('task', np.zeros(14), None, scen_list=cells); good &= ok(False, 'all cells crash: must raise')
except L.ModelCrashAll as e: good &= ok(True, 'all cells crash: ModelCrashAll raised (%s)' % str(e)[:60])
# 5. fd kinds and results without info are not touched
r5 = [(float(i + 1), None) for i in range(5)]
J, gr = make(r5).rollouts('task_fwd', np.zeros(14), None, scen_list=cells); good &= ok(J == 3.0 and gr is None, '*_fwd kinds (finite-difference checks) bypass the guard')
sys.exit(0 if good else 1)
