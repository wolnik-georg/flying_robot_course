"""F5 (a): the frozen frsim (exported from the pinned commit 405091a6 of desk/s1-audit) against this checkout's frsim (the frozen files + the FRSIM_FBL_VARIANT lines of controllers.py), all options off, same firmware build.
Episodes: the audit's four (A8 S1, A4 S3, A8 S0, A4 S2, seed 3) plus FBL A1 / A4 / A8; state-trace sums and RMS values must be equal bit for bit with the variant env unset and with FRSIM_FBL_VARIANT=both; rom / base are expected to differ (they select the FBL variant).
usage: eq_check_fbl.py <frozen simulator dir (contains frsim/)> """
import sys, os, json, subprocess
FROZEN = sys.argv[1]; MINE = os.path.expanduser('~/Desktop/flying_robot_course_fbl/simulator'); FW = MINE + '/_build/crazyflie-firmware/build'
code = r'''
import sys, json, os
sys.path.insert(0, %r)
os.environ["FRSIM_FIRMWARE_BUILD"] = %r
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import study_cells, tuning_cells
out = []
for scen, ctrl in (("A8", "S1"), ("A4", "S3"), ("A8", "S0"), ("A4", "S2"), ("A1", "FBL"), ("A4", "FBL"), ("A8", "FBL")):
    cell = study_cells(scen)[0] if scen == "A4" else tuning_cells(scen)[0]
    r = run_episode(EpisodeConfig(ctrl, scen, cell, None, "nominal", 3, record_state=True))
    out.append([ctrl, scen, r.x_rms_cm, r.y_rms_cm, r.z_rms_cm, r.tilt_max_deg, float(r.state_trace.sum())])
print(json.dumps(out))
'''
def run(path, variant=None):
    env = dict(os.environ, OMP_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1'); env.pop('FRSIM_FBL_VARIANT', None)
    if variant: env['FRSIM_FBL_VARIANT'] = variant
    return subprocess.run(['/usr/bin/python3', '-c', code % (path, FW)], capture_output=True, text=True, env=env).stdout.strip()
ref = run(FROZEN); print('frozen   :', ref[:160])
ok = True
for lab, v in (('mine (env unset)', None), ('mine (variant both)', 'both')):
    b = run(MINE, v); same = (b == ref and bool(ref)); ok &= same; print('%-20s %s' % (lab, 'IDENTICAL' if same else 'DIFFERENT')); 
    if not same: print(b[:300])
for v in ('rom', 'base'):
    b = run(MINE, v); a = json.loads(ref); c = json.loads(b); d = [(x[0], x[1]) for x, y in zip(a, c) if x != y]
    print('mine (variant %-4s): differs only in %s (selects the FBL variant, as intended)' % (v, d)); ok &= all(x[0] == 'FBL' for x in d) and bool(d)
print('EQ CHECK F5: %s' % ('IDENTICAL (S0-S3 and FBL default untouched; variants rom / base change FBL only)' if ok else 'DIFFERENT'))
