# read-only diagnosis of gateF_both A1 J_task_noise (grad 3.9e8 vs FD -221). Usage: DIFFCOTUNE_FBL_VARIANT=both python3 diag_gateF_both_A1.py [seedA seedB ...pairs as a,b]
import os, sys, json, time
V = os.environ.get('DIFFCOTUNE_FBL_VARIANT', 'both')
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT=V, FRSIM_FBL_VARIANT=V, OMP_NUM_THREADS='2', TORCHINDUCTOR_COMPILE_THREADS='1', CUDA_VISIBLE_DEVICES='-1')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
sys.path.insert(0, D + '/fbl'); sys.path.insert(0, D); sys.path.insert(0, D + '/dryrun')
import numpy as np, torch
import loop_lib as L
import fbl_model as FM, fsens_fbl as FS, costs as C, ingest, reference as R
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
def say(*a): print(time.strftime('%H:%M:%S'), *a, flush=True)
NG = L.NG; NZ = NG + L.N_BETA
scen, cell = [x for x in L.TUNING if x[0] == 'A1'][0]
ref = R.build(scen, cell); S = ref.scenario_s
z = np.r_[np.zeros(NG), L.PSI_TRUE]; idx = list(range(NG))
P1 = L.PLANTS['P1']; p1 = config.plant_with(P1['overrides'])
pairs = [(6000, 6001), (1000, 1001), (7000, 7001)] if len(sys.argv) < 2 else [tuple(int(v) for v in a.split(',')) for a in sys.argv[1:]]
say('variant', V, 'A1 cell', cell, 'scenario_s', S, 'n_ticks', ref.n_ticks, 'TILT', FM.TILT_CRASH_DEG, 'psi', np.round(z[NG:], 3).tolist())
def mrollout(zz, seeds):
    nz = np.stack([FM.frsim_noise(sd, ref.n_ticks) for sd in seeds], 1); B = len(seeds)
    with torch.no_grad():
        o = FM.rollout(ref, np.tile(zz[None, :NG], (B, 1)), np.tile(zz[None, NG:], (B, 1)), noise=nz, compile=True)
    return o
def mJ(zz, seeds):
    o = mrollout(zz, seeds); return float(C.j_task(o, S).mean()), o
def fJ(gains, seeds, o_model):
    Js = []
    for sd in seeds:
        tr = run_episode(EpisodeConfig('FBL', scen, cell, gains, 'nominal', sd, plant=p1, noise=True, record_state=True)).state_trace
        tg = ingest.on_grid(ingest.from_trace(tr), o_model['t'].numpy() if torch.is_tensor(o_model['t']) else o_model['t'])
        f = lambda a: torch.as_tensor(a, dtype=o_model['x'].dtype)[:, None, :]
        out = dict(t=o_model['t'], x=f(tg.p), v=f(tg.v), q=f(tg.q), w=f(tg.w), ref_pos=o_model['ref_pos'], ref_vel=o_model['ref_vel'], ref_q=o_model['ref_q'])
        Js.append(float(C.j_task(out, S).sum()))
    return float(np.mean(Js)), Js
res = {}
for seeds in pairs:
    say('=== seeds', seeds)
    r = res[str(seeds)] = {}
    # 1. model at theta0
    J, o = mJ(z, seeds)
    tt = np.asarray(o['t']); win = (tt > 0) & (tt <= S)
    tilt = np.stack([FM.tilt_deg(o['q'][:, j]).numpy() for j in range(len(seeds))], 1)
    Jb = C.j_task(o, S).numpy().tolist()
    r['step1'] = dict(maxtilt_per_seed=tilt[win].max(0).tolist(), finite=bool(np.isfinite(o['x'].numpy()).all()), J_per_seed=Jb, J_mean=J)
    say('1 model: max tilt/seed', np.round(tilt[win].max(0), 2).tolist(), 'finite', r['step1']['finite'], 'J/seed', Jb)
    # gradient (full window) and direction
    t0 = time.time(); Jg, g, info = FS.gradient_loop(ref, S, 'task', z, idx, noise_seeds=seeds, crash_guard=True)
    ga = g[idx]; d = np.zeros(NZ); d[idx] = ga / np.linalg.norm(ga)
    say('gradient: J %.4e |g| %.3e crash %s (%.0f s)' % (Jg, np.linalg.norm(ga), info, time.time() - t0)); r['grad'] = dict(J=Jg, norm=float(np.linalg.norm(ga)), info=info, comps=ga.tolist())
    # 5. components
    say('5 per-component g (gains 0..5):', ['%.3e' % v for v in ga])
    # 2. FD vs h, model and frsim
    r['fd'] = []
    base_f = fJ(L.gains_of(z[:NG]), seeds, o)[0]
    for h in (1e-12, 1e-10, 1e-8, 1e-6, 1e-4, 1e-2):
        zp, zm = z + h * d, z - h * d
        Jp, _ = mJ(zp, seeds); Jm, _ = mJ(zm, seeds); fdm = (Jp - Jm) / (2 * h)
        fp = fJ(L.gains_of(zp[:NG]), seeds, o)[0]; fm = fJ(L.gains_of(zm[:NG]), seeds, o)[0]; fdf = (fp - fm) / (2 * h)
        r['fd'].append(dict(h=h, model=fdm, frsim=fdf, model_dJ=Jp - Jm, frsim_dJ=fp - fm)); say('2 h %.0e  FD model %+.4e  FD frsim %+.4e   (J+ %.6e J- %.6e; frsim J+ %.6e J- %.6e; frsim J0 %.6e)' % (h, fdm, fdf, Jp, Jm, fp, fm, base_f))
    # 3. growth: tangent norm in time + gradient on truncated windows
    o_t = FS.rollout_tangents(ref, z, idx, FM.VARIANT, noise=np.stack([FM.frsim_noise(sd, ref.n_ticks) for sd in seeds], 1), B=len(seeds))
    tn = torch.linalg.norm(o_t['tx'], dim=-1).amax(dim=(0, 2))   # (P,R,B,3) -> (R,)
    ttr = np.asarray(o_t['t']); say('tx shape', tuple(o_t['tx'].shape), 't shape', ttr.shape)
    if tn is not None:
        tn = tn.numpy(); sel = [np.argmin(abs(ttr - s_)) for s_ in (1, 2, 3, 5, 8, 11, 15, 20, 25) if s_ <= ttr.max()]
        say('3 max |d x/d theta| over gains vs t:', [(round(float(ttr[i]), 1), '%.2e' % tn[i]) for i in sel]); r['tangent_x'] = [(float(ttr[i]), float(tn[i])) for i in sel]
    r['trunc'] = []
    for Sw in (5, 8, 11, 15):
        if Sw >= S: continue
        Jw, gw = FS.gradient_loop(ref, Sw, 'task', z, idx, noise_seeds=seeds)[:2]
        r['trunc'].append((Sw, Jw, float(np.linalg.norm(gw[idx])))); say('3 window to %d s: J %.4e |g| %.3e' % (Sw, Jw, np.linalg.norm(gw[idx])))
    r['trunc'].append((S, Jg, float(np.linalg.norm(ga))))
json.dump(res, open(D + '/dryrun/fbl/logs/diag_gateF_both_A1_%s.json' % V, 'w'), indent=1, default=float)
say('done')
