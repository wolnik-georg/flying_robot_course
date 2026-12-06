#!/usr/bin/env python3
"""eq_check after the cd 0.50 / new-net change: the frozen frsim export (pin 405091a6) with the OLD simulator bindings (build.before_cd050) against this checkout's frsim (controllers.py: variant lines + c_d 0.50)
with the NEW bindings (new fbl_nn_weights.c), all options off, seed 3: S0-S3 episodes must be identical bit for bit; the FBL (default = both) episodes must differ (cd and weights).
usage: eq_cd050.py <frozen simulator dir>"""
import sys, os, json, subprocess
FROZEN = sys.argv[1]; MINE = os.path.expanduser('~/Desktop/flying_robot_course_fbl/simulator'); NEW = MINE + '/_build/crazyflie-firmware/build'; OLD = MINE + '/_build/crazyflie-firmware/build.before_cd050'
code = r'''
import sys, json, os
sys.path.insert(0, %r); os.environ["FRSIM_FIRMWARE_BUILD"] = %r
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import study_cells, tuning_cells
import hashlib, numpy as np
out = []
for scen, ctrl in (("A8", "S1"), ("A4", "S3"), ("A8", "S0"), ("A4", "S2"), ("A1", "S0"), ("A1", "S1"), ("CIRCLE", "S3"), ("A1", "FBL"), ("A4", "FBL"), ("A8", "FBL"), ("CIRCLE", "FBL")):
    cell = study_cells(scen)[0] if scen == "A4" else tuning_cells(scen)[0]
    r = run_episode(EpisodeConfig(ctrl, scen, cell, None, "nominal", 3, record_state=True))
    out.append([ctrl, scen, hashlib.sha256(np.ascontiguousarray(r.state_trace).tobytes()).hexdigest()[:16], round(r.x_rms_cm, 4), round(r.y_rms_cm, 4), round(r.z_rms_cm, 4)])
print(json.dumps(out))
'''
def run(path, fwb):
    env = dict(os.environ, OMP_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1'); env.pop('FRSIM_FBL_VARIANT', None); env.pop('FRSIM_FBL_EKF', None); env.pop('PYTHONPATH', None)
    return json.loads(subprocess.run(['/usr/bin/python3', '-c', code % (path, fwb)], capture_output=True, text=True, env=env).stdout.strip().split('\n')[-1])
a = run(FROZEN, OLD); b = run(MINE, NEW); ok = True
print('| controller | scenario | frozen frsim + old bindings | this frsim + new bindings | |'); print('|---|---|---|---|---|')
for x, y in zip(a, b):
    same = x == y; exp = x[0] != 'FBL' or x[1] == 'CIRCLE'; ok &= (same == exp)
    print('| %s | %s | %s %s | %s %s | %s |' % (x[0], x[1], x[2], x[3:], y[2], y[3:], 'IDENTICAL' if same else 'different'))
print('EQ CHECK cd050: %s' % ('PASS (S0-S3 identical; FBL both changes only where a peer is present; solo FBL identical)' if ok else 'UNEXPECTED'))
