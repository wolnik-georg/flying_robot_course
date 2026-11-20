# F2h-pre fit experiment: worker of the truncated fit (read-only experiment, nothing in shared code). Imported by the spawned workers.
import os, sys
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='both', FRSIM_FBL_VARIANT='both', OMP_NUM_THREADS='2', TORCHINDUCTOR_COMPILE_THREADS='1', CUDA_VISIBLE_DEVICES='-1')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
for p in (D + '/fbl', D, D + '/dryrun'):
    if p not in sys.path: sys.path.insert(0, p)
import numpy as np, torch
import loop_lib as L, fbl_model as FM, fsens_fbl as FS, reference as R
NG = L.NG
def _w_init():
    torch.set_num_threads(2)
def trunc_worker(args):
    """(scen, cell, x, trace, states, margin) -> (J, g, info): crashed model cell (tilt >= 45 deg, 0 < t <= scenario_s) is kept and its J_sysId is evaluated on 0 < t <= onset - margin only."""
    scen, cell, x, trace, states, margin = args
    ref = R.build(scen, cell); S = ref.scenario_s; x = np.asarray(x, float)
    with torch.no_grad(): o = FM.rollout(ref, x[None, :NG], x[None, NG:], compile=True)
    t = np.asarray(o['t']); tilt = FM.tilt_deg(o['q'][:, 0]).numpy(); w = (t > 0) & (t <= S); hit = np.where(tilt[w] >= FM.TILT_CRASH_DEG)[0]
    info = dict(crash=bool(len(hit)), onset_s=float(t[w][hit[0]]) if len(hit) else None, max_tilt=float(tilt[w].max()))
    Sw = S if not info['crash'] else max(info['onset_s'] - margin, 0.5); info['window_end_s'] = float(Sw)
    J, g = FS.gradient_loop(ref, Sw, 'sysid', x, range(NG, len(x)), traces=[trace], states=states)[:2]
    return float(J), g, info
