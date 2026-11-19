# F2g item 3: empirical check that the monitoring call (worker_rollout 'task_fwd', noisy, A1) leaves later tuning calls bit-identical in the SAME process (a persistent pool worker). Read-only.
import os, sys
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='both', DIFFCOTUNE_MODEL_CRASH_GUARD='1', DIFFCOTUNE_NOISEFREE_TASK_CELLS='A1', OMP_NUM_THREADS='2', CUDA_VISIBLE_DEVICES='-1')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
sys.path.insert(0, D + '/fbl'); sys.path.insert(0, D); sys.path.insert(0, D + '/dryrun')
import numpy as np, loop_lib as L
x = np.r_[np.full(6, 0.05), L.PSI_TRUE]; x0 = x.copy(); st = L.ALL_STATES
cells = dict(L.TUNING)
job = lambda kind, s, ns: (kind, s, cells[s], x, None, st, ns)
ref1 = L.worker_rollout(job('task', 'A1', None)); ref2 = L.worker_rollout(job('task', 'A8', (6000, 6001)))
mon = L.worker_rollout(job('task_fwd', 'A1', (6000, 6001))); mon_b = L.worker_rollout(job('task_fwd', 'A1', (6002, 6003)))
a1 = L.worker_rollout(job('task', 'A1', None)); a8 = L.worker_rollout(job('task', 'A8', (6000, 6001)))
eq = lambda p, q: p[0] == q[0] and np.array_equal(p[1], q[1])
print('monitor J (seeds 6000/6001) %.6e, (6002/6003) %.6e; x unchanged: %s' % (mon[0], mon_b[0], bool(np.array_equal(x, x0))))
print('A1 noise-free tuning call before/after monitoring: bit-identical', eq(ref1, a1)); print('A8 noisy tuning call before/after monitoring: bit-identical', eq(ref2, a8))
sys.exit(0 if eq(ref1, a1) and eq(ref2, a8) else 1)
