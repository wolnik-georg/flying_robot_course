# read-only diagnosis of the 2 failing gateF_rom rows (A4 cell 1): crash flags at theta0 and theta0 +- h, frsim and model
import os, sys, json
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='rom', FRSIM_FBL_VARIANT='rom', OMP_NUM_THREADS='1', TORCHINDUCTOR_COMPILE_THREADS='1', CUDA_VISIBLE_DEVICES='-1')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
sys.path.insert(0, D + '/fbl'); sys.path.insert(0, D); sys.path.insert(0, D + '/dryrun')
import numpy as np, torch
import loop_lib as L
import fbl_model as FM, fsens_fbl as FS, costs as C, ingest, reference as R
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
NG = L.NG; NZ = NG + L.N_BETA; H = 1e-8; M = L.METHOD_SETTINGS[L.METHOD]
scen, cell = [x for x in L.TUNING if x[0] == 'A4'][0]
ref = R.build(scen, cell); S = ref.scenario_s
print('A4 cell:', cell, 'scenario_s', S, 'TILT_CRASH_DEG', FM.TILT_CRASH_DEG, 'TUNING', [(s, c.name if hasattr(c, 'name') else str(c)) for s, c in L.TUNING][-1])
def crash_info(t, tilt):
    w = (t > 0) & (t <= S); tw = tilt[w]; tt = t[w]; i = np.where(tw >= FM.TILT_CRASH_DEG)[0]
    return dict(max_tilt=float(tw.max()), crash=bool(len(i)), onset_s=float(tt[i[0]]) if len(i) else None)
def model_info(phi, psi):
    with torch.no_grad(): o = FM.rollout(ref, np.asarray(phi)[None], np.asarray(psi)[None], compile=True)
    t = o['t'].numpy() if torch.is_tensor(o['t']) else np.asarray(o['t'])
    return crash_info(t, FM.tilt_deg(o['q'][:, 0]).numpy()), bool(np.isfinite(o['x'].numpy()).all())
def frsim_info(gains, plant):
    tr = run_episode(EpisodeConfig('FBL', scen, cell, gains, 'nominal', 0, plant=plant, noise=False, record_state=True)).state_trace
    return crash_info(tr[:, 0], FM.tilt_deg(torch.as_tensor(tr[:, 7:11])).numpy()), tr
P1 = L.PLANTS['P1']; p1 = config.plant_with(P1['overrides']); g0 = L.gains_of(np.zeros(NG))
info_p1, trace_p1 = frsim_info(g0, p1)
print('frsim P1 preset1 (sysid target trace):', info_p1)
info_cal, _ = frsim_info(g0, config.CALIBRATED_PLANT); print('frsim calibration preset1 theta0:', info_cal)
x0 = np.zeros(NZ)
print('model theta0 (calibration beta, preset1):', model_info(x0[:NG], x0[NG:]))
for name, kind, tr in (('J_sysId', 'sysid', [trace_p1]), ('J_task_noisefree', 'task', None)):
    idx = list(range(NG)) if kind == 'task' else list(range(NG, NZ))
    J, g = FS.gradient_loop(ref, S, kind, x0, idx, traces=tr, states=M['states'], noise_seeds=None)
    ga = g[idx]; d = np.zeros(NZ); d[idx] = ga / (np.linalg.norm(ga) + 1e-300)
    print('ROW', name, 'J', J, '|g|', np.linalg.norm(ga))
    for sgn in (+1, -1):
        z = x0 + sgn * H * d
        m_i, fin = model_info(z[:NG], z[NG:])
        print('  model theta0 %+d h:' % sgn, m_i, 'finite', fin)
        if kind == 'task':
            f_i, _ = frsim_info(L.gains_of(z[:NG]), config.CALIBRATED_PLANT); print('  frsim theta0 %+d h (calibration plant, gains+-h d):' % sgn, f_i)
        else:
            print('  frsim at theta0 %+d h: not evaluated (sysid target is the fixed frsim P1 trace; theta enters only the model)' % sgn)
