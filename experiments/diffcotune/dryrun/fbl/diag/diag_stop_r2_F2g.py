# F2g stop diagnosis (read-only): noisy / noise-free A1 J of model and frsim over gain sets G0..G3 of the stopped dryF_both, kv_xy swap, A4 fit drops, real-cost trend.
import os, sys, json, time
if os.path.exists(os.path.expanduser('~/Desktop/LAB_SESSION_ACTIVE')): sys.exit('lab session active: stop')
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='both', FRSIM_FBL_VARIANT='both', OMP_NUM_THREADS='2', TORCHINDUCTOR_COMPILE_THREADS='1', CUDA_VISIBLE_DEVICES='-1')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
sys.path.insert(0, D + '/fbl'); sys.path.insert(0, D); sys.path.insert(0, D + '/dryrun')
import numpy as np, torch
import loop_lib as L
import fbl_model as FM, costs as C, ingest, reference as R
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
def say(*a): print(time.strftime('%H:%M:%S'), *a, flush=True)
NG = L.NG
rec = json.load(open(D + '/dryrun/stage8/results/loop_FBL_FBLboth_ours_strict_stopped_r2.json')); rd = rec['rounds']
tl = rd[2]['tune']['log']; assert tl[-1]['k'] == rd[2]['tune']['best_epoch']
G = {'G0': np.array(rd[0]['phi']), 'G1': np.array(rd[1]['phi']), 'G2': np.array(rd[2]['phi']), 'G3': np.array(tl[-1]['x'])}
chk = float(np.abs(np.array(rd[1]['tune']['log'][rd[1]['tune']['best_epoch']]['x']) - G['G2']).max()); say('check: round-1 best tune iterate vs round-2 start phi, max abs diff', chk)
PSI = {'r0': np.array(rd[0]['psi_after_fit']), 'r1': np.array(rd[1]['psi_after_fit']), 'r2': np.array(rd[2]['psi_after_fit'])}
BETA_OF = {'G0': 'r0', 'G1': 'r1', 'G2': 'r2', 'G3': 'r2'}
P1 = L.PLANTS['P1']; p1 = config.plant_with(P1['overrides'])
cells = dict(L.TUNING); a1c = cells['A1']; a4c = cells['A4']
ref = R.build('A1', a1c); S = ref.scenario_s
PAIRS = [(6000 + 2 * i, 6001 + 2 * i) for i in range(10)]
def zvec(phi, psi): return np.r_[phi, psi]
def mod_J(zz, seeds=None, rf=ref, sc=S):
    with torch.no_grad():
        if seeds:
            nz = np.stack([FM.frsim_noise(sd, rf.n_ticks) for sd in seeds], 1); B = len(seeds)
            o = FM.rollout(rf, np.tile(zz[None, :NG], (B, 1)), np.tile(zz[None, NG:], (B, 1)), noise=nz, compile=True)
            return float(C.j_task(o, sc).mean())
        o = FM.rollout(rf, zz[None, :NG], zz[None, NG:], compile=True); return float(C.j_task(o, sc).sum())
o_ref = None
with torch.no_grad(): o_ref = FM.rollout(ref, np.zeros((1, NG)), np.zeros((1, 4)), compile=True)
def sim_J(phi, seed=None):
    tr = run_episode(EpisodeConfig('FBL', 'A1', a1c, L.gains_of(phi), 'nominal', seed if seed is not None else 0, plant=p1, noise=seed is not None, record_state=True)).state_trace
    tg = ingest.on_grid(ingest.from_trace(tr), np.asarray(o_ref['t'])); f = lambda a: torch.as_tensor(a, dtype=o_ref['x'].dtype)[:, None, :]
    out = dict(t=o_ref['t'], x=f(tg.p), v=f(tg.v), q=f(tg.q), w=f(tg.w), ref_pos=o_ref['ref_pos'], ref_vel=o_ref['ref_vel'], ref_q=o_ref['ref_q'])
    return float(C.j_task(out, S).sum())
st = lambda v: dict(mean=float(np.mean(v)), std=float(np.std(v, ddof=1)) if len(v) > 1 else 0.0, min=float(np.min(v)), max=float(np.max(v)), n=len(v))
out = dict(gain_sets={k: v.tolist() for k, v in G.items()}, beta={k: v.tolist() for k, v in PSI.items()}, check_round1_best_vs_round2_phi=chk)
# frsim seed cache: per-seed noisy J per gain vector
fcache = {}
def sim_pairs(phi):
    key = tuple(np.round(phi, 12))
    if key not in fcache: fcache[key] = {sd: sim_J(phi, sd) for pr in PAIRS for sd in pr}
    return [np.mean([fcache[key][sd] for sd in pr]) for pr in PAIRS]
# 1
t1 = out['table1'] = {}
for g, phi in G.items():
    row = t1[g] = {}
    row['model_noisy_fitted_beta'] = st([mod_J(zvec(phi, PSI[BETA_OF[g]]), pr) for pr in PAIRS]); say(g, 'model noisy fitted beta', row['model_noisy_fitted_beta'])
    row['model_noisy_round0_beta'] = st([mod_J(zvec(phi, PSI['r0']), pr) for pr in PAIRS]); say(g, 'model noisy round-0 beta', row['model_noisy_round0_beta'])
    row['frsim_noisy'] = st(sim_pairs(phi)); say(g, 'frsim noisy', row['frsim_noisy'])
    row['model_noisefree_fitted_beta'] = mod_J(zvec(phi, PSI[BETA_OF[g]])); row['model_noisefree_round0_beta'] = mod_J(zvec(phi, PSI['r0'])); row['frsim_noisefree'] = sim_J(phi)
    say(g, 'noise-free: model fitted %.4e model r0 %.4e frsim %.4e' % (row['model_noisefree_fitted_beta'], row['model_noisefree_round0_beta'], row['frsim_noisefree']))
    row['rounds_noisy_J_logged_after_fixed'] = None
# 2
swap = {'G1_kv_xy_at_G3': G['G1'].copy(), 'G1_all_but_kv_xy_at_G3': G['G3'].copy()}
swap['G1_kv_xy_at_G3'][1] = G['G3'][1]; swap['G1_all_but_kv_xy_at_G3'][1] = G['G1'][1]
t2 = out['table2'] = {}
for name, phi in swap.items():
    row = t2[name] = dict(phi=phi.tolist())
    row['model_noisy_fitted_beta_r2'] = st([mod_J(zvec(phi, PSI['r2']), pr) for pr in PAIRS]); row['model_noisy_round0_beta'] = st([mod_J(zvec(phi, PSI['r0']), pr) for pr in PAIRS]); row['frsim_noisy'] = st(sim_pairs(phi))
    row['model_noisefree_fitted_beta_r2'] = mod_J(zvec(phi, PSI['r2'])); row['frsim_noisefree'] = sim_J(phi); say(name, {k: (v['mean'] if isinstance(v, dict) else v) for k, v in row.items() if k != 'phi'})
# 3
a4ref = R.build('A4', a4c); S4 = a4ref.scenario_s
def crash_info(t, tilt, sc):
    w = (t > 0) & (t <= sc); tw = tilt[w]; i = np.where(tw >= FM.TILT_CRASH_DEG)[0]
    return dict(max_tilt=float(tw.max()), crash=bool(len(i)), onset_s=float(t[w][i[0]]) if len(i) else None)
t3 = out['table3_A4'] = {}
for g, phi in G.items():
    zz = zvec(phi, PSI[BETA_OF[g]])
    with torch.no_grad(): o = FM.rollout(a4ref, zz[None, :NG], zz[None, NG:], compile=True)
    mi = crash_info(np.asarray(o['t']), FM.tilt_deg(o['q'][:, 0]).numpy(), S4)
    tr = run_episode(EpisodeConfig('FBL', 'A4', a4c, L.gains_of(phi), 'nominal', 0, plant=p1, noise=False, record_state=True)).state_trace
    fi = crash_info(tr[:, 0], FM.tilt_deg(torch.as_tensor(tr[:, 7:11])).numpy(), S4)
    t3[g] = dict(model_at_fitted_beta=mi, frsim_P1_noisefree=fi); say(g, 'A4 model', mi, 'frsim', fi)
out['beta_changes'] = dict(r0_to_r1=(PSI['r1'] - PSI['r0']).tolist(), r1_to_r2=(PSI['r2'] - PSI['r1']).tolist(), true_beta=L.PSI_TRUE.tolist())
out['guard_both'] = [dict(round=i, fit_dropped=(r['guard_fit']['dropped'][0]['calls_dropped'] if r['guard_fit']['dropped'] else 0), fit_max_tilt=(r['guard_fit']['dropped'][0]['max_tilt'] if r['guard_fit']['dropped'] else None), tune_dropped=(r['guard_tune']['dropped'][0]['calls_dropped'] if r['guard_tune']['dropped'] else 0)) for i, r in enumerate(rd)]
rom = json.load(open(D + '/dryrun/stage8/results/loop_FBL_FBLrom_ours_strict.json'))['rounds']
out['guard_rom'] = [dict(round=i, fit_dropped=(r['guard_fit']['dropped'][0]['calls_dropped'] if r['guard_fit']['dropped'] else 0), tune_dropped=(r['guard_tune']['dropped'][0]['calls_dropped'] if r['guard_tune']['dropped'] else 0)) for i, r in enumerate(rom) if 'guard_fit' in r]
# 4
t4 = out['table4_real'] = []
for i, r in enumerate(rd):
    fl = r['flights']; c = {f['scenario']: float(100 * np.sqrt(f['cost'])) for f in fl}; na = [f['cost'] for f in fl if f['scenario'] != 'A4']
    t4.append(dict(round=i, rms3d_all=float(100 * np.sqrt(np.mean([f['cost'] for f in fl]))), rms3d_noA4=float(100 * np.sqrt(np.mean(na))), per_cell_rms3d_cm=c, A4_rms3d_cm=c['A4'], crashed=[f['scenario'] for f in fl if f['crashed']], A4_tilt=fl[-1]['attempts'][-1]['tilt']))
json.dump(out, open(D + '/dryrun/fbl/logs/f2g/diag_stop_r2.json', 'w'), indent=1, default=float); say('done')
