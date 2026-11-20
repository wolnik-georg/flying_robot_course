# F2h-pre: beta fit of round 0 of dryF_both four ways (F0 current guard, F1 truncate at onset-0.5 s, F2 no A4, F3 = F1 + second pass), read-only. Lab lock checked every ~10 min.
import os, sys, json, time, multiprocessing as mp
LOCK = os.path.expanduser('~/Desktop/LAB_SESSION_ACTIVE')
if os.path.exists(LOCK): sys.exit('lab session active: not started')
here = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, here)
os.environ.update(DIFFCOTUNE_POOL='3', DIFFCOTUNE_MODEL_CRASH_GUARD='1')
import fitexp_lib as X
import numpy as np, torch
import loop_lib as L, fbl_model as FM, costs as C, ingest, reference as R
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
D = X.D; NG = L.NG; M = L.METHOD_SETTINGS['ours']; PSI_TRUE = L.PSI_TRUE
OUT = D + '/dryrun/fbl/logs/f2h/fit_experiment.json'
def say(*a): print(time.strftime('%H:%M:%S'), *a, flush=True)
class LabStop(Exception): pass
_last = [time.time()]
def lab_check():
    if time.time() - _last[0] >= 600:
        _last[0] = time.time()
        if os.path.exists(LOCK): raise LabStop()
def main():
    rd = json.load(open(D + '/dryrun/stage8/results/loop_FBL_FBLboth_ours_strict_stopped_r2.json'))['rounds']
    r0 = rd[0]; psi_ref = np.array(r0['psi_after_fit'])
    TUN = L.TUNING; P1 = L.PLANTS['P1']; p1 = config.plant_with(P1['overrides']); g0 = L.gains_of(np.zeros(NG))
    # the five round-0 flights (seed_base 100, round 0: seeds 100..104, plant P1, noise on, gains = defaults), identical to the loop's (checked against the recorded costs)
    traces = {}
    for i, (s, c) in enumerate(TUN):
        tr = run_episode(EpisodeConfig('FBL', s, c, g0, P1['variant'], 100 + i, plant=p1, noise=True, record_state=True)).state_trace; traces[i] = [tr]
        cost, _ = L.flight_cost(tr, R.build(s, c).scenario_s); assert cost == r0['flights'][i]['cost'], (s, cost, r0['flights'][i]['cost'])
    say('round-0 flights reproduced exactly (5 costs identical to the loop record)')
    res = dict(true_beta=PSI_TRUE.tolist(), r0_beta_loop=psi_ref.tolist(), variants={})
    def save(): json.dump(res, open(OUT, 'w'), indent=1, default=float)
    x0 = np.zeros(NG + L.N_BETA); psi_idx = L.PSI_FIT_IDX
    def run_fit(fit_fn, xs, label):
        t = time.time(); x, rf = L.adam_inner(fit_fn, xs.copy(), psi_idx, M['lr'], label=label, stop=False, best=M['best'], paper_stop=M['paper_stop']); return x, rf, time.time() - t
    # --- F0 and F2 with the loop's own Pool / guard
    pool = L.Pool(len(TUN), states=M['states'])
    try:
        say('F0 start'); n0 = len(pool.drop_log)
        x, rf, sec = run_fit(lambda xx: (lab_check(), pool.rollouts('sysid', xx, traces))[1], x0, 'F0')
        diff = float(np.abs(x[NG:] - psi_ref).max()); say('F0 beta', np.round(x[NG:], 6).tolist(), 'max abs diff to the loop r0 beta', diff)
        gs = L.guard_summary(pool.drop_log[n0:]); res['variants']['F0'] = dict(beta=x[NG:].tolist(), diff_to_loop_r0=diff, guard=gs, seconds=sec, best_epoch=rf.get('best_epoch'), Jn_last=rf['log'][-1]['Jn']); save()
        if diff != 0.0: say('F0 differs from the loop r0 beta: STOP'); pool.close(); sys.exit(2)
        say('F2 start'); sub = [0, 1, 2, 3]; tr_sub = {j: traces[i] for j, i in enumerate(sub)}
        x, rf, sec = run_fit(lambda xx: (lab_check(), pool.rollouts('sysid', xx, tr_sub, scen_list=[TUN[i] for i in sub]))[1], x0, 'F2')
        say('F2 beta', np.round(x[NG:], 6).tolist()); res['variants']['F2'] = dict(beta=x[NG:].tolist(), drops_per_call=0, seconds=sec, best_epoch=rf.get('best_epoch'), Jn_last=rf['log'][-1]['Jn']); save()
    except LabStop:
        say('LAB lock appeared: stopping, partial results saved'); res['stopped'] = 'lab lock'; save(); pool.pool.terminate(); sys.exit(3)
    pool.close()
    # --- F1 and F3 with the truncating worker
    tp = mp.get_context('spawn').Pool(3, initializer=X._w_init)
    def trunc_fit_fn(log):
        def f(xx):
            lab_check()
            rs = tp.map(X.trunc_worker, [(s, c, xx, traces[i][0], M['states'], 0.5) for i, (s, c) in enumerate(TUN)], chunksize=1)
            log.append({TUN[i][0]: r[2] for i, r in enumerate(rs) if r[2]['crash']})
            return float(np.mean([r[0] for r in rs])), np.mean([r[1] for r in rs], axis=0)
        return f
    def summ(log):
        n = [i for i, e in enumerate(log) if e]; on = [e['A4']['onset_s'] for e in log if 'A4' in e]; we = [e['A4']['window_end_s'] for e in log if 'A4' in e]
        return dict(calls=len(log), calls_with_truncated_cell=len(n), cells=sorted({k for e in log for k in e}), onset_min=min(on) if on else None, onset_max=max(on) if on else None, window_end_min=min(we) if we else None, window_end_max=max(we) if we else None)
    try:
        say('F1 start'); lg1 = []
        x1, rf, sec = run_fit(trunc_fit_fn(lg1), x0, 'F1'); say('F1 beta', np.round(x1[NG:], 6).tolist(), summ(lg1))
        res['variants']['F1'] = dict(beta=x1[NG:].tolist(), trunc=summ(lg1), seconds=sec, best_epoch=rf.get('best_epoch'), Jn_last=rf['log'][-1]['Jn']); save()
        say('F3 pass 2 start'); lg3 = []
        x3, rf, sec = run_fit(trunc_fit_fn(lg3), x1, 'F3'); say('F3 beta', np.round(x3[NG:], 6).tolist(), summ(lg3))
        res['variants']['F3'] = dict(beta=x3[NG:].tolist(), trunc_pass2=summ(lg3), seconds_pass2=sec, best_epoch_pass2=rf.get('best_epoch'), Jn_last=rf['log'][-1]['Jn'], pass1_beta=x1[NG:].tolist()); save()
    except LabStop:
        say('LAB lock appeared: stopping, partial results saved'); res['stopped'] = 'lab lock'; save(); tp.terminate(); sys.exit(3)
    tp.close(); tp.join()
    # --- at G0 (phi = 0) with each fitted beta: model A4 cell-1 tilt/crash and model-vs-frsim noise-free task J on the 5 cells
    fr = {}; refs = {}
    for s, c in TUN:
        refs[s] = R.build(s, c)
        with torch.no_grad(): o_ref = FM.rollout(refs[s], np.zeros((1, NG)), np.zeros((1, L.N_BETA)), compile=True)
        tr = run_episode(EpisodeConfig('FBL', s, c, g0, 'nominal', 0, plant=p1, noise=False, record_state=True)).state_trace
        tg = ingest.on_grid(ingest.from_trace(tr), np.asarray(o_ref['t'])); f = lambda a: torch.as_tensor(a, dtype=o_ref['x'].dtype)[:, None, :]
        fr[s] = float(C.j_task(dict(t=o_ref['t'], x=f(tg.p), v=f(tg.v), q=f(tg.q), w=f(tg.w), ref_pos=o_ref['ref_pos'], ref_vel=o_ref['ref_vel'], ref_q=o_ref['ref_q']), refs[s].scenario_s).sum())
    res['frsim_noisefree_J_G0_P1'] = fr
    for name, v in res['variants'].items():
        psi = np.array(v['beta']); v['beta_err_vs_true'] = (psi - PSI_TRUE).tolist(); row = {}
        for s, c in TUN:
            with torch.no_grad(): o = FM.rollout(refs[s], np.zeros((1, NG)), psi[None], compile=True)
            t = np.asarray(o['t']); tilt = FM.tilt_deg(o['q'][:, 0]).numpy(); w = (t > 0) & (t <= refs[s].scenario_s); Jm = float(C.j_task(o, refs[s].scenario_s).sum())
            row[s] = dict(model_J=Jm, frsim_J=fr[s], ratio=Jm / fr[s], max_tilt=float(tilt[w].max()), crash=bool((tilt[w] >= FM.TILT_CRASH_DEG).any()))
        v['G0_cells'] = row; say(name, 'beta err', np.round(v['beta_err_vs_true'], 3).tolist(), 'A4', row['A4']['max_tilt'], row['A4']['crash'], {s: round(r['ratio'], 2) for s, r in row.items()})
    rom = json.load(open(D + '/dryrun/stage8/results/loop_FBL_FBLrom_ours_strict.json'))['rounds']
    res['rom_beta_err_per_round'] = [dict(round=i, beta_after_fit=r['psi_after_fit'], err=(np.array(r['psi_after_fit']) - PSI_TRUE).tolist()) for i, r in enumerate(rom)]
    save(); say('done')



if __name__ == "__main__":
    main()
