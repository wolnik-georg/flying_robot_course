"""F2e: same as probe_leak but only the sysid call, with gc + malloc_trim and object counts after each call."""
import os, sys, time, gc, ctypes, collections
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='base', OMP_NUM_THREADS='2', TORCHINDUCTOR_COMPILE_THREADS='1')
sys.path.insert(0, '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune/dryrun')
import numpy as np, tracemalloc
import loop_lib as L
def rss():
    for l in open('/proc/self/status'):
        if l.startswith('VmRSS'): return int(l.split()[1]) / 1e6
L._w_init(); s, c = L.TUNING[0]; x = np.zeros(10)
tr, st, tilt = L.worker_fly((s, c, L.gains_of(x[:6]), L.P1, 100)); trs = [tr]
L.worker_rollout(('sysid', s, c, x, trs, ('p', 'v', 'q'), None))
libc = ctypes.CDLL('libc.so.6'); tracemalloc.start(8); gc.collect(); snap0 = tracemalloc.take_snapshot()
cnt0 = collections.Counter(type(o).__name__ for o in gc.get_objects())
for k in range(5):
    L.worker_rollout(('sysid', s, c, x, trs, ('p', 'v', 'q'), None)); r1 = rss(); gc.collect(); libc.malloc_trim(0); r2 = rss()
    print('call %d rss %.3f after gc+trim %.3f  objects %d' % (k, r1, r2, len(gc.get_objects())), flush=True)
snap1 = tracemalloc.take_snapshot()
for st_ in snap1.compare_to(snap0, 'lineno')[:8]: print(st_)
cnt1 = collections.Counter(type(o).__name__ for o in gc.get_objects())
print([(k, cnt1[k] - cnt0[k]) for k in cnt1 if cnt1[k] - cnt0[k] > 20][:15])
