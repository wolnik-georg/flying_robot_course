#!/usr/bin/env python3
"""cd 0.50 / new net change (2026-12-06): fingerprint of what the tuning step uses, per FBL variant, to compare before and after the change.
 (1) torch tuning model (lab_fbl/fbl_model.py with the DIFFCOTUNE_PLANT=r33 hook = fbl_model_r33, as round.py imports it): rollout on A1 / A8 / A4 at the gains and beta of kd81/FBLbase/round_4
     (state.json phi / psi), no noise and noise seed 6000, not compiled: sha256 of x, v, q, w and J_task;
 (2) frsim preview flight (F4_SIM frsim of fbl_round_env.sh, FRSIM_FBL_EKF=1, FRSIM_FBL_VARIANT): A1 / A8 / A4, seed 2000, plant = fitted_plant33(psi): sha256 of the state trace and the 3 RMS values.
usage (after `. ../fbl_round_env.sh`): invariance.py <base|rom|both> <out json>"""
import os, sys, json, hashlib
from pathlib import Path
sys.dont_write_bytecode = True
VAR, OUT = sys.argv[1], sys.argv[2]
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_FBL_VARIANT=VAR, FRSIM_FBL_VARIANT=VAR, DIFFCOTUNE_METHOD='ours21', DIFFCOTUNE_PLANT='r33')
HERE = Path(__file__).resolve().parent; DC = HERE.parents[1]
sys.path.insert(0, os.environ['F4_SIM']); import frsim  # noqa
for p in (str(DC / 'lab'), str(DC / 'dryrun'), str(DC), str(DC / 'lab_fbl')): sys.path.insert(1, p)
import numpy as np, torch
import loop_lib as L, reference as R, costs as C
import lab_pool_r33_fbl as LR
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
torch.set_num_threads(2)
st = json.load(open(Path.home() / 'Desktop/frc_desk_s1gap/experiments/desk_s1_gap/results/kd81/FBLbase/round_4/state.json')); phi = np.array(st['phi'], float); psi = np.array(st['psi'], float)
sha = lambda a: hashlib.sha256(np.ascontiguousarray(np.asarray(a, np.float64)).tobytes()).hexdigest()[:20]
S = L.model(); out = dict(variant=VAR, phi=phi.tolist(), psi=psi.tolist(), frsim=frsim.__file__, model=S.__name__ if hasattr(S, '__name__') else str(S), torch={}, frsim_preview={})
for s, c in [x for x in L.TUNING if x[0] in ('A1', 'A8', 'A4')]:
    ref = R.build(s, c)
    with torch.no_grad():
        o = S.rollout(ref, torch.tensor(phi[None]), torch.tensor(psi[None])); J0 = float(C.j_task(o, ref.scenario_s).sum())
        o2 = S.rollout(ref, torch.tensor(phi[None]), torch.tensor(psi[None]), noise=[S.frsim_noise(6000, ref.n_ticks, bool(ref.has_top))]); J1 = float(C.j_task(o2, ref.scenario_s).sum())
    out['torch'][s] = dict(sha_nonoise=sha(np.concatenate([o[k].numpy().ravel() for k in ('x', 'v', 'q', 'w')])), J_nonoise=J0, sha_noise6000=sha(np.concatenate([o2[k].numpy().ravel() for k in ('x', 'v', 'q', 'w')])), J_noise6000=J1)
    pl = LR.fitted_plant(psi); e = run_episode(EpisodeConfig('FBL', s, c, L.gains_of(phi), pl['variant'], 2000, plant=config.plant_with(pl['overrides']), noise=True, record_state=True))
    out['frsim_preview'][s] = dict(sha_trace=sha(e.state_trace), rms_cm=[e.x_rms_cm, e.y_rms_cm, e.z_rms_cm], stable=bool(e.stable))
    print(VAR, s, json.dumps(out['torch'][s]), json.dumps(out['frsim_preview'][s]), flush=True)
json.dump(out, open(OUT, 'w'), indent=1)
