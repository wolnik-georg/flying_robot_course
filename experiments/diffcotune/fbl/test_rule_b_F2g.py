#!/usr/bin/env python3
"""Stage F2g unit test (test c): rule B (DIFFCOTUNE_NOISEFREE_TASK_CELLS). Runs itself twice (flag OFF, flag ON) as subprocesses and compares the job lists Pool.rollouts sends to the workers, then (ON) calls the real worker on the A1 job.
Run: python3 fbl/test_rule_b_F2g.py"""
import os, sys, json, subprocess
from pathlib import Path
HERE = Path(__file__).resolve().parent
if len(sys.argv) > 1:          # child: dump the jobs of one tuning call and, with the flag ON, the real worker results for the A1 job
    mode = sys.argv[1]
    os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_MODEL_CRASH_GUARD='1', DIFFCOTUNE_FBL_VARIANT='both', CUDA_VISIBLE_DEVICES='-1', OMP_NUM_THREADS='2')
    if mode == 'on': os.environ['DIFFCOTUNE_NOISEFREE_TASK_CELLS'] = 'A1'
    sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE.parent / 'dryrun'))
    import numpy as np
    import loop_lib as L
    class Cap:
        jobs = None
        def map(self, fn, jobs, chunksize=1): Cap.jobs = jobs; return [(1.0, np.zeros(10), dict(crash=False, max_tilt=1.0, onset_s=None)) for _ in jobs]
    p = object.__new__(L.Pool); p.pool = Cap(); p.states = L.ALL_STATES; p.noise_seeds = (6000, 6001); p.drop_log = []
    x = np.r_[np.zeros(6), L.PSI_TRUE]
    out = {}
    for kind in ('task', 'task_fwd', 'sysid'):
        p.rollouts(kind, x, {} if kind == 'sysid' else None); out[kind] = [(j[0], j[1], j[6]) for j in Cap.jobs]
    if mode == 'on':
        a1 = [j for j in (Cap.jobs if False else [])]
        p.rollouts('task', x, None); job = Cap.jobs[0]; assert job[1] == 'A1'
        Ja, ga, _ = L.worker_rollout(job)[:3]
        Jb, gb, _ = L.worker_rollout(('task', job[1], job[2], x, None, L.ALL_STATES, None))[:3]
        out['worker'] = dict(J_rule_b=Ja, J_noisefree=Jb, grad_equal=bool(np.array_equal(ga, gb)), J_equal=bool(Ja == Jb), J_noisy_for_comparison=None)
        Jn = L.worker_rollout(('task', job[1], job[2], x, None, L.ALL_STATES, (6000, 6001)))[0]; out['worker']['J_noisy_for_comparison'] = Jn
    print(json.dumps(out, default=list)); sys.exit(0)
ok = lambda c, m: (print(('PASS ' if c else 'FAIL ') + m), c)[1]
def child(mode):
    r = subprocess.run([sys.executable, str(Path(__file__).resolve()), mode], capture_output=True, text=True); assert r.returncode == 0, r.stderr[-2000:]
    return json.loads([l for l in r.stdout.splitlines() if l.startswith('{')][-1])
off, on = child('off'), child('on')
good = True
for kind in ('task', 'task_fwd'):
    good &= ok(all(s == [6000, 6001] for _, _, s in off[kind]), 'flag OFF, %s: every cell has noise seeds [6000, 6001] (as the current code)' % kind)
    good &= ok([(k, c, (None if c == 'A1' else s)) for k, c, s in off[kind]] == [(k, c, s) for k, c, s in on[kind]] and on[kind][0][1] == 'A1' and on[kind][0][2] is None, 'flag ON, %s: A1 has seeds None (noise-free); A8, CIRCLE, FIG8, A4 identical to flag OFF' % kind)
good &= ok(off['sysid'] == on['sysid'], 'sysid step (beta fit): identical with flag ON and OFF')
w = on['worker']
good &= ok(w['J_equal'] and w['grad_equal'], 'flag ON: the real worker on the A1 tuning job equals the noise-free A1 cost: J %.6e, gradient identical; (noisy A1 J at 6000/6001 for comparison: %.6e)' % (w['J_rule_b'], w['J_noisy_for_comparison']))
good &= ok(w['J_rule_b'] != w['J_noisy_for_comparison'], 'noise-free and noisy A1 costs differ (the test can tell them apart)')
sys.exit(0 if good else 1)
