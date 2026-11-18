"""F2e: RSS per call of one worker process (no pool): worker_fly, worker_rollout sysid / task-noise, repeated. usage: probe_leak.py <scen> <n>"""
import os, sys, time, gc
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='base', OMP_NUM_THREADS='2', TORCHINDUCTOR_COMPILE_THREADS='1')
sys.path.insert(0, '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune/dryrun')
import numpy as np
import loop_lib as L
def rss():
    for l in open('/proc/self/status'):
        if l.startswith('VmRSS'): return int(l.split()[1]) / 1e6
scen = sys.argv[1]; n = int(sys.argv[2]); L._w_init()
i = [s for s, c in L.TUNING].index(scen); s, c = L.TUNING[i]
x = np.r_[np.zeros(L.NG), np.zeros(4)]
print('start rss %.2f GB' % rss(), flush=True)
trs = []
for k in range(n):
    t = time.time(); tr, st, tilt = L.worker_fly((s, c, L.gains_of(x[:L.NG]), L.P1, 100 + k)); trs = [tr]
    print('fly %d rss %.2f  %.0fs' % (k, rss(), time.time() - t), flush=True)
for k in range(n):
    t = time.time(); J, g = L.worker_rollout(('sysid', s, c, x, trs, L.ALL_STATES if False else ('p', 'v', 'q'), None))
    print('sysid %d rss %.2f  %.0fs J %.6g' % (k, rss(), time.time() - t, J), flush=True)
for k in range(n):
    t = time.time(); J, g = L.worker_rollout(('task', s, c, x, None, ('p', 'v', 'q'), (6000 + 2 * k, 6001 + 2 * k)))
    print('task %d rss %.2f  %.0fs J %.6g' % (k, rss(), time.time() - t, J), flush=True)
