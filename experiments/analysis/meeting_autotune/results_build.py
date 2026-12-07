"""One script for the auto-tuning RESULTS meeting doc: every number, every plot and the doc itself.

    cd experiments/analysis/meeting_autotune && nice -n 19 ~/.pyenv/versions/flying_robots/bin/python results_build.py

Writes docs/meetings/DRAFT_autotuning_results.md, docs/meetings/assets/DRAFT_autotuning_results/*.png and results_numbers.json (next to this file).
Reads only (see results_data.py): merged uSD flights and FBL gain files of the main folder, round reports and previews in results/kd81 of the simulator worktree.
No simulation is run. Table values are the pipeline's stored values; every one of them is recomputed here from the uSD file and the largest difference is printed and written into the doc.
"""
import json
import sys

import numpy as np

sys.dont_write_bytecode = True
import results_data as D

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker

plt.rcParams.update({'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': .3,
                     'savefig.dpi': 140, 'figure.dpi': 100})
ASSETS = D.WT / 'docs/meetings/assets/DRAFT_autotuning_results'
DOC = D.WT / 'docs/meetings/DRAFT_autotuning_results.md'
KEYS = [c['key'] for c in D.CTRL]
TREE = ['S0', 'S1', 'S2', 'S3']
FBL = ['S4', 'S5', 'S6']
SHORT = {'S0': 'S0 geometric', 'S1': 'S1 INDI', 'S2': 'S2 geometric + NS2', 'S3': 'S3 INDI + NS2', 'S4': 'S4 Nominal-FBL', 'S5': 'S5 ROM-FBL', 'S6': 'S6 ROM + Learned-FBL'}
COL = {c['key']: c['color'] for c in D.CTRL}
# paper: Hsieh et al., docs/papers/hsieh2026flatness.pdf, Sec. 5.2 "Results", p. 12 (read 2026-12-07)
PAPER = dict(rom_vs_nominal_rmse=-24.0, rom_vs_nominal_zmax=-30.0, learned_vs_rom_rmse=-29.0, learned_vs_rom_zmax=-43.0, learned_rmse_cm=5.0, learned_zmax_cm=10.0, page=12)
# same gains flown twice, single flights (earlier draft DRAFT_autotuning.md section 4, commit 7fad4299): S0 A4 default 7.79 / 9.57 cm, S0 A4 version-2 round-1 gains 7.66 / 8.49 cm
REPEAT = [dict(what='S0 default gains, A4', a=7.79, b=9.57), dict(what='S0 round-1 gains of an earlier tuning run, A4', a=7.66, b=8.49)]
REPEAT_PCT = [100 * abs(r['b'] - r['a']) / (0.5 * (r['a'] + r['b'])) for r in REPEAT]          # difference / mean of the pair, as in the earlier draft (21 % and 10 %)
SPREAD = max(REPEAT_PCT)


# freeze of the doc (user, 2026-12-07): the last round per strategy that is read; later rounds are added only when the user says so
FREEZE = {'S0': 7, 'S1': 8, 'S2': 6, 'S3': 7, 'S4': 3, 'S5': 2, 'S6': 2}


def save(fig, name):
    ASSETS.mkdir(parents=True, exist_ok=True)
    fig.savefig(ASSETS / name, bbox_inches='tight', metadata={'Software': None}); plt.close(fig)


def pct(a, b):
    return 100.0 * (a / b - 1.0)


def sgn(x, d=0):
    return ('%+.*f' % (d, x)).replace('-', '−')


def main():
    R = {c['key']: D.load_controller(c, log=lambda s: print('  ' + s), last=FREEZE[c['key']]) for c in D.CTRL}
    N = {}                                                              # everything the doc uses, also written to results_numbers.json

    # ---------------------------------------------------------------- check: own recomputation against the pipeline
    chk = []
    for k in KEYS:
        for n, r in R[k].items():
            for f in r['flights']:
                chk.append(dict(key=k, round=n, scenario=f['scenario'], rms=abs(pct(f['own']['rms3d_cm'], f['pipe']['rms3d_cm'])), cost=abs(pct(f['own']['cost'], f['pipe']['cost'])),
                                mocap=pct(f['own'].get('rms3d_mocap_cm', np.nan), f['own']['rms3d_cm'])))
    rchk = [dict(key=k, round=n, rms=abs(pct(r['own']['rms3d_cm'], r['pipe']['rms3d_cm'])), cost=abs(pct(r['own']['cost'], r['pipe']['cost']))) for k in KEYS for n, r in R[k].items()]
    wf_r = max(chk, key=lambda x: x['rms']); wf_c = max(chk, key=lambda x: x['cost']); wr_r = max(rchk, key=lambda x: x['rms']); wr_c = max(rchk, key=lambda x: x['cost'])
    N['check'] = dict(flights=len(chk), rounds=len(rchk), worst_flight_rms=wf_r, worst_flight_cost=wf_c, worst_round_rms=wr_r, worst_round_cost=wr_c,
                      flights_cost_over_1pct=sum(x['cost'] > 1.0 for x in chk), mocap_vs_estimator_rms_pct=[float(np.nanmin([x['mocap'] for x in chk])), float(np.nanmax([x['mocap'] for x in chk]))])
    assert wf_r['rms'] < 10.0 and wr_c['cost'] < 1.0, 'own recomputation differs from the pipeline by more than the allowed limit: explain first'

    # ---------------------------------------------------------------- per controller: default, best, per round
    S = {}
    for k in KEYS:
        rs = R[k]; ns = sorted(rs); assert ns == list(range(len(ns))), (k, ns)
        best = min(ns, key=lambda n: rs[n]['pipe']['cost']); best05 = min([n for n in ns if n <= 5], key=lambda n: rs[n]['pipe']['cost'])
        assert rs[ns[-1]]['keep_best_round'] == best, (k, 'keep-best of the last report', rs[ns[-1]]['keep_best_round'], 'lowest cost', best)
        S[k] = dict(rounds=ns, best=best, best05=best05, rms=[rs[n]['pipe']['rms3d_cm'] for n in ns], cost=[rs[n]['pipe']['cost'] for n in ns], pos=[rs[n]['pipe']['pos'] for n in ns], att=[rs[n]['pipe']['att'] for n in ns],
                    per={s: [next(f['pipe']['rms3d_cm'] for f in rs[n]['flights'] if f['scenario'] == s) for n in ns] for s in D.SCEN},
                    mean_of_rms=[rs[n]['mean_of_rms_cm'] for n in ns], crashed=sum(rs[n]['crashed'] for n in ns), floor=sum(rs[n]['floor'] for n in ns),
                    repeats=sum(f['attempt'] > 1 for n in ns for f in rs[n]['flights']))
    N['standing'] = S

    # ---------------------------------------------------------------- predicted vs flown (S0-S3; FBL: valid previews only)
    P = {}
    for k in KEYS:
        rows = []
        for n in S[k]['rounds'][1:]:
            pv = R[k][n - 1].get('preview')                             # the desk step of round n-1 produced the gain set of round n and its preview
            if pv is None:
                rows.append(dict(round=n, missing=True)); continue
            if k in FBL and (n - 1) < D.FBL_FIRST_VALID_PREVIEW_STEP:
                continue
            kb = R[k][n - 1]['keep_best_round']                         # the "best flown set" of that preview
            flown = R[k][n]['mean_of_rms_cm']; flown_best = R[k][kb]['mean_of_rms_cm']        # same aggregation as the preview: mean of the 5 scenario RMS values
            a1 = next(f for f in R[k][n]['flights'] if f['scenario'] == 'A1'); a1_step = next(f for f in R[k][n - 1]['flights'] if f['scenario'] == 'A1')
            no_a1 = lambda src: float(np.mean([v for s, v in src.items() if s != 'A1']))
            rows.append(dict(round=n, pred=pv['new'], pred_best=pv['best'], flown=flown, flown_best=flown_best, best_round=kb, err=pct(pv['new'], flown), txt_matches=pv['txt_matches'],
                             pred_better=pv['new'] < pv['best'], flown_better=flown < flown_best, cost_better=R[k][n]['pipe']['cost'] < R[k][kb]['pipe']['cost'],
                             pred_a1=pv['per']['A1'][0], pred_best_a1=pv['per']['A1'][1], flown_a1=a1['pipe']['rms3d_cm'], a1_voltage_step=a1_step['voltage'],
                             err_no_a1=pct(no_a1({s: v[0] for s, v in pv['per'].items()}), no_a1({f['scenario']: f['pipe']['rms3d_cm'] for f in R[k][n]['flights']})),
                             pred_gain=pct(pv['new'], pv['best']), err_vs_rss=pct(pv['new'], R[k][n]['pipe']['rms3d_cm']),
                             pred_cost=R[k][n - 1]['tune']['J_best'], flown_cost=R[k][n]['pipe']['cost'], cost_err=pct(R[k][n - 1]['tune']['J_best'], R[k][n]['pipe']['cost'])))
        ok = [r for r in rows if not r.get('missing')]
        e = np.array([r['err'] for r in ok]); ec = np.array([r['cost_err'] for r in ok])
        P[k] = dict(cost_median=float(np.median(ec)) if len(ec) else None, cost_lo=float(ec.min()) if len(ec) else None, cost_hi=float(ec.max()) if len(ec) else None, rows=rows, n=len(ok), missing=[r['round'] for r in rows if r.get('missing')], mean=float(e.mean()) if len(e) else None, median=float(np.median(e)) if len(e) else None,
                    lo=float(e.min()) if len(e) else None, hi=float(e.max()) if len(e) else None, within8=int((np.abs(e) <= 8).sum()),
                    all_pred_better=all(r['pred_better'] for r in ok), dir_rms=sum(r['pred_better'] == r['flown_better'] for r in ok), dir_cost=sum(r['pred_better'] == r['cost_better'] for r in ok),
                    mean_vs_rss=float(np.mean([r['err_vs_rss'] for r in ok])) if ok else None, pred_gain_median=float(np.median([r['pred_gain'] for r in ok])) if ok else None)
    N['predicted'] = P
    for k in TREE:
        assert P[k]['all_pred_better'] and all(r['txt_matches'] for r in P[k]['rows']), k
    s1_out = [r for r in P['S1']['rows'] if abs(r['err']) > 30]; s1_in = [r for r in P['S1']['rows'] if abs(r['err']) <= 30]
    assert max(r['a1_voltage_step'] for r in s1_out) < min(r['a1_voltage_step'] for r in s1_in)

    # ---------------------------------------------------------------- FBL variants on the downwash scenarios
    g0 = D.fbl_round0_gains(); assert all({a: b for a, b in g0[k].items() if a != 'cd'} == {a: b for a, b in g0['S4'].items() if a != 'cd'} for k in FBL), g0
    Fv = {}
    for k in FBL:
        r0 = R[k][0]; per = {f['scenario']: f for f in r0['flights']}
        dw = 100 * float(np.mean([per[s]['pipe']['pos'] for s in D.DOWNWASH])) ** 0.5
        Fv[k] = dict(per={s: per[s]['pipe']['rms3d_cm'] for s in D.DOWNWASH}, downwash_rms=dw, zmax={s: per[s]['own']['z_max_cm'] for s in D.DOWNWASH}, zmax_mean=float(np.mean([per[s]['own']['z_max_cm'] for s in D.DOWNWASH])),
                     attempts={s: per[s]['attempt'] for s in D.DOWNWASH}, cd=g0[k].get('cd'))
    Fv['S5']['vs_prev'] = pct(Fv['S5']['downwash_rms'], Fv['S4']['downwash_rms']); Fv['S6']['vs_prev'] = pct(Fv['S6']['downwash_rms'], Fv['S5']['downwash_rms'])
    Fv['S5']['zmax_vs_prev'] = pct(Fv['S5']['zmax_mean'], Fv['S4']['zmax_mean']); Fv['S6']['zmax_vs_prev'] = pct(Fv['S6']['zmax_mean'], Fv['S5']['zmax_mean'])
    N['fbl'] = dict(variants=Fv, round0_gains=g0, restart=D.restart_state(), paper=PAPER)
    N['repeat'] = dict(pairs=REPEAT, pct=REPEAT_PCT)
    restart_flown = any(v['rounds_with_report'] for v in N['fbl']['restart'].values())

    # next-round prediction (stored by the last desk step, not flown yet); FBL: only S4 continues (S5 / S6 restart)
    for k in TREE + ['S4']:
        last = S[k]['rounds'][-1]; pv = R[k][last].get('preview')
        P[k]['next'] = dict(round=last + 1, pred=pv['new'], pred_best=pv['best'], pred_cost=R[k][last]['tune']['J_best']) if pv else None

    # ================================================================ plots
    b = lambda k: S[k]['best']
    SCN = {'A1': 'A1 stack', 'A8': 'A8 swap', 'A4': 'A4 offset', 'CIRCLE': 'CIRCLE', 'FIG8': 'FIG8'}

    def pvf_panel(a, k, what, legend=False):
        """flown against predicted per round; what = 'rms' (mean of the 5 scenario values, simulator preview) or 'cost' (10^-3, tuning model)."""
        rows = [r for r in P[k]['rows'] if not r.get('missing')]; sc = 1 if what == 'rms' else 1e3
        fl = np.array(S[k]['mean_of_rms'] if what == 'rms' else S[k]['cost']) * sc
        a.plot(S[k]['rounds'], fl, '-o', color=COL[k], ms=5, label='flown')
        a.plot([b(k)], [fl[b(k)]], marker='*', ms=17, color=COL[k], markeredgecolor='k', linestyle='none', label='keep-best')
        pr = [(r['round'], sc * (r['pred'] if what == 'rms' else r['pred_cost'])) for r in rows]
        a.plot([x for x, _ in pr], [y for _, y in pr], '--s', color=COL[k], mfc='white', ms=6, label='predicted before the flight')
        for (x, y) in pr:
            a.plot([x, x], [y, fl[x]], color='k', lw=.6, alpha=.5)
        nx = P[k].get('next')
        if nx:
            y = sc * (nx['pred'] if what == 'rms' else nx['pred_cost'])
            a.plot([nx['round']], [y], 's', color=COL[k], mfc='white', ms=6); a.annotate('next', (nx['round'], y), textcoords='offset points', xytext=(0, 8), ha='center', fontsize=8)
        if what == 'cost':
            a.set_yscale('log'); fmt = matplotlib.ticker.FuncFormatter(lambda v, _: '%g' % v); a.yaxis.set_major_formatter(fmt); a.yaxis.set_minor_formatter(fmt)
            a.tick_params(axis='y', which='minor', labelsize=9)
        else:
            a.set_ylim(0, None)
        if legend:
            a.legend(fontsize=8, loc='lower left')

    def pvf_figure(keys, name, nround, pre=()):
        fig, ax = plt.subplots(2, len(keys), figsize=(3.75 * len(keys), 6.6), sharex=True)
        for i, k in enumerate(keys):
            pvf_panel(ax[0, i], k, 'rms', legend=(i == 0)); pvf_panel(ax[1, i], k, 'cost')
            ax[0, i].set_title(SHORT[k] + (' (pre-refit)' if k in pre else ''), fontsize=11); ax[1, i].set_xlabel('round'); ax[1, i].set_xticks(range(nround)); ax[1, i].set_xlim(-.4, nround - .6)
        ax[0, 0].set_ylabel('3-D RMS [cm]'); ax[1, 0].set_ylabel('cost [10$^{-3}$]')
        fig.tight_layout(); save(fig, name)

    pvf_figure(TREE, 'predicted_vs_flown.png', 10)
    # S4 Nominal-FBL: every stored prediction against the flight; the predictions made with the wrong FBL variant (before fix b3b88c51) are shown but marked
    F4 = []
    for n in S['S4']['rounds'][1:] + [S['S4']['rounds'][-1] + 1]:
        pv = R['S4'][n - 1]['preview']; flown = n in R['S4']
        F4.append(dict(round=n, valid=(n - 1) >= D.FBL_FIRST_VALID_PREVIEW_STEP, pred=pv['new'], pred_cost=R['S4'][n - 1]['tune']['J_best'],
                       flown=R['S4'][n]['mean_of_rms_cm'] if flown else None, flown_cost=R['S4'][n]['pipe']['cost'] if flown else None))
        if flown:
            F4[-1].update(err=pct(F4[-1]['pred'], F4[-1]['flown']), cost_err=pct(F4[-1]['pred_cost'], F4[-1]['flown_cost']))
    N['fbl_s4_predictions'] = F4
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4))
    for a, what, sc in ((ax[0], 'rms', 1), (ax[1], 'cost', 1e3)):
        fl = np.array(S['S4']['mean_of_rms'] if what == 'rms' else S['S4']['cost']) * sc
        a.plot(S['S4']['rounds'], fl, '-o', color=COL['S4'], ms=5, label='flown')
        a.plot([b('S4')], [fl[b('S4')]], marker='*', ms=17, color=COL['S4'], markeredgecolor='k', linestyle='none', label='keep-best')
        key = 'pred' if what == 'rms' else 'pred_cost'
        ok = [r for r in F4 if r['valid']]; bad = [r for r in F4 if not r['valid']]
        a.plot([r['round'] for r in ok], [sc * r[key] for r in ok], 's', color=COL['S4'], mfc='white', ms=7, label='predicted before the flight')
        a.plot([r['round'] for r in bad], [sc * r[key] for r in bad], 'x', color='#868e96', ms=8, mew=2, label='predicted with the wrong variant (not valid)')
        for r in F4:
            if r['flown'] is not None:
                a.plot([r['round']] * 2, [sc * r[key], fl[r['round']]], color='k', lw=.6, alpha=.5)
            else:
                a.annotate('next', (r['round'], sc * r[key]), textcoords='offset points', xytext=(0, 8), ha='center', fontsize=8)
        a.set_xlabel('round (0 = default gains)'); a.set_xticks(range(6)); a.set_xlim(-.4, 5.4); a.set_ylim(0, None)
    ax[0].set_ylabel('3-D RMS [cm]'); ax[0].set_title('S4 Nominal-FBL: 3-D RMS', fontsize=11); ax[1].set_ylabel('cost [10$^{-3}$]'); ax[1].set_title('S4 Nominal-FBL: cost', fontsize=11); ax[0].legend(fontsize=8, loc='lower left')
    fig.tight_layout(); save(fig, 'fbl_progress.png')

    # S0-S3: RMS, cost and its two parts per round
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    for k in TREE:
        s = S[k]
        for a, key, sc in ((ax[0], 'rms', 1), (ax[1], 'pos', 1e3), (ax[2], 'att', 1e3)):
            y = sc * np.array(s[key]); a.plot(s['rounds'], y, '-o', ms=4, color=COL[k], label=SHORT[k])
            a.plot([s['best']], [y[s['best']]], marker='*', ms=16, color=COL[k], markeredgecolor='k', linestyle='none')
    ax[0].set_ylabel('real 3-D RMS [cm]'); ax[0].set_ylim(0, 11.5)
    for a, t in ((ax[1], 'cost, position part'), (ax[2], 'cost, attitude part')):
        a.set_yscale('log'); a.set_ylim(.3, 50); a.set_ylabel('[10$^{-3}$]'); a.set_title(t + ' (star = keep-best)', fontsize=11)
    for a in ax:
        a.set_xlabel('round (0 = default gains)'); a.set_xticks(range(10)); a.set_xlim(-.3, 9.3)
    ax[0].set_title('3-D RMS', fontsize=11); ax[0].legend(fontsize=9, loc='upper right')
    save(fig, 'progress.png')

    # S0-S3: per scenario
    fig, ax = plt.subplots(1, 5, figsize=(14, 3.6), sharey=True)
    xs = np.arange(len(TREE))
    for a, sc in zip(ax, D.SCEN):
        for i, k in enumerate(TREE):
            s = S[k]; a.bar(i - .2, s['per'][sc][0], .38, color=COL[k], alpha=.35); a.bar(i + .2, s['per'][sc][s['best']], .38, color=COL[k])
        a.set_xticks(xs); a.set_xticklabels(TREE); a.set_title(SCN[sc] + (' (2 drones)' if sc in D.DOWNWASH else ' (solo)'), fontsize=11)
    ax[0].set_ylabel('real 3-D RMS [cm]'); fig.text(.5, -.03, 'Light = default gains (round 0), full = keep-best round. One flight per bar.', ha='center', fontsize=9)
    save(fig, 'per_scenario.png')
    for old in ('standing.png', 'fbl_variants.png'):
        if (ASSETS / old).exists():
            (ASSETS / old).unlink()

    # ================================================================ doc
    L = []; w = L.append
    rms0 = lambda k: S[k]['rms'][0]; rmsb = lambda k: S[k]['rms'][b(k)]
    c0 = lambda k: 1e3 * S[k]['cost'][0]; cb = lambda k: 1e3 * S[k]['cost'][b(k)]
    flat = {}
    for k in ('S1', 'S3'):
        later = [n for n in S[k]['rounds'] if n > b(k)]
        flat[k] = dict(n=len(later), rms=[pct(S[k]['rms'][n], rmsb(k)) for n in later], cost=[pct(S[k]['cost'][n], S[k]['cost'][b(k)]) for n in later])
    N['flat'] = flat
    assert all(np.diff(S['S0']['cost']) < 0) and all(np.diff(S['S2']['cost']) < 0)
    for k in ('S0', 'S2'):
        assert S[k]['att'][0] - S[k]['att'][b(k)] > S[k]['pos'][0] - S[k]['pos'][b(k)]
    assert rmsb('S4') > max(rmsb(k) for k in TREE)
    assert all(P[k]['cost_hi'] < 0 for k in TREE)                      # the tuning model predicts a lower cost than flown in every round
    n_flights = len(chk)
    p4 = P['S4']['rows'][-1] if P['S4']['n'] else None
    med = [P[k]['median'] for k in TREE]; medc = [P[k]['cost_median'] for k in TREE]

    w('# Meeting Document — DRAFT (auto-tuning results)')
    w(''); w('Deadline: 26 Feb 2027, 12 weeks left'); w('')
    w('## Overview')
    w('- **S0–S3, 3-D RMS:** tuning lowered it for all four: ' + ', '.join('%s %.2f → **%.2f cm**' % (k, rms0(k), rmsb(k)) for k in TREE) + '.')
    w('- **S0–S3, cost (position + attitude):** ' + ', '.join('%s %.1f → **%.1f**' % (k, c0(k), cb(k)) for k in TREE) + ' (in 10⁻³).')
    w('- **Trend:** S0 and S2 still improve every round. S1 and S3 are flat since round %d and round %d.' % (b('S1'), b('S3')))
    w('- **Predictions:** the predicted RMS is off by %s to %s %% (median per controller), the predicted cost is always too low (%s to %s %%). The predicted improvement was still flown in ' % (sgn(min(med)), sgn(max(med)), sgn(min(medc)), sgn(max(medc)))
      + ', '.join('%s %d of %d' % (k, P[k]['dir_rms'], P[k]['n']) for k in ('S0', 'S2', 'S3')) + ' rounds; for S1 only in %d of %d.' % (P['S1']['dir_rms'], P['S1']['n']))
    w('- **FBL:** S4 %.2f → **%.2f cm**, cost %.1f → **%.1f**, after %d rounds. S5 and S6 restart from round 0 with a new drag coefficient and a retrained network.' % (rms0('S4'), rmsb('S4'), c0('S4'), cb('S4'), S['S4']['rounds'][-1]))
    w('- **Data:** %d real flights (S0–S4), one per scenario and round, uSD logs only.' % sum(len(R[k][n]['flights']) for k in TREE + ['S4'] for n in R[k]))
    w('')
    w('**Notation**')
    w('- **Round:** 5 real flights with one gain set, then the next set is computed. Round 0 = default gains. 10 rounds (0–9) are planned.')
    w('- **Scenarios:** A1 stack (hold), A8 swap, A4 offset (line beside the stack), each with 2 drones; CIRCLE and FIG8 solo.')
    w('- **3-D RMS:** position error of the bottom drone against the setpoint, over the 5 flights of a round, in cm.')
    w('- **Cost:** what the tuning minimises = position part (mean squared 3-D error) + attitude part (mean of 1 − cos of the attitude error), in 10⁻³. **Keep-best** = the flown round with the lowest cost (bold in tables, star in plots).')
    w('- **Predicted** (stored before the flight): RMS = the new gain set flown in the simulator; cost = the new gain set in the tuning model that computed it.')
    w('- **FBL:** S4 Nominal-FBL = FBL without a downwash model. S5 ROM-FBL (physics downwash model) and S6 ROM + Learned-FBL (ROM plus the learned network) are not shown: they restart.')
    w(''); w('---'); w('')
    w('# S0–S3'); w('')

    # ---- 1
    w('## 1. Predicted vs flown per round')
    w('Does the real flight follow what was predicted for each new gain set, in RMS and in cost?'); w('')
    w('| | RMS, default → best | cost, default → best | RMS prediction error, median (range) | cost prediction error, median (range) | improvement confirmed | predicted for the next round |'); w('|---|---|---|---|---|---|---|')
    for k in TREE:
        p = P[k]; nx = p['next']
        w('| %s | %.2f → **%.2f cm** (r%d) | %.1f → **%.1f** | %s %% (%s to %s) | %s %% (%s to %s) | %d of %d rounds | r%d: %.2f cm, cost %.1f |' % (SHORT[k], rms0(k), rmsb(k), b(k), c0(k), cb(k),
          sgn(p['median']), sgn(p['lo']), sgn(p['hi']), sgn(p['cost_median']), sgn(p['cost_lo']), sgn(p['cost_hi']), p['dir_rms'], p['n'], nx['round'], nx['pred'], 1e3 * nx['pred_cost']))
    w(''); w('*Prediction error = predicted / flown − 1. Improvement confirmed = the new set was predicted to be better than the best flown set, and the flight was (in RMS). '
             'The RMS plot and its error use the mean of the 5 scenario values, so the plotted level is slightly below the RMS in the table.*')
    w(''); w('![predicted against flown per round, RMS and cost, S0 to S3](assets/DRAFT_autotuning_results/predicted_vs_flown.png)'); w('')
    w('- **RMS:** S0 and S2 fly worse than predicted (median %s %% and %s %%), S3 better (%s %%); the predicted improvement still came in %d of %d, %d of %d and %d of %d rounds.' % (
        sgn(P['S0']['median']), sgn(P['S2']['median']), sgn(P['S3']['median']), P['S0']['dir_rms'], P['S0']['n'], P['S2']['dir_rms'], P['S2']['n'], P['S3']['dir_rms'], P['S3']['n']))
    w('- **Cost:** the predicted cost is below the flown cost in every round, for all four (median %s).' % ', '.join('%s %s %%' % (k, sgn(P[k]['cost_median'])) for k in TREE))
    w('- **S1:** %d of %d RMS predictions are within ±12 %%. The %d outliers (%s) come from the A1 stack alone (predicted %s cm, flown %s cm), in the rounds with the lowest A1 battery voltage; cause not found. Improvement confirmed only in rounds 1 and 2.' % (
        sum(abs(r['err']) <= 12 for r in P['S1']['rows']), P['S1']['n'], len(s1_out), ', '.join('r%d' % r['round'] for r in s1_out), ' / '.join('%.1f' % r['pred_a1'] for r in s1_out), ' / '.join('%.1f' % r['flown_a1'] for r in s1_out)))
    w('')

    # ---- 2
    w('## 2. RMS and cost per round')
    w('How the real error develops from round to round, and which part of the cost falls.'); w('')
    w('| | ' + ' | '.join('r%d' % n for n in range(10)) + ' |'); w('|---|' + '---|' * 10)
    for k in TREE:
        s = S[k]
        w('| %s | ' % SHORT[k] + ' | '.join((('**%.2f (%.1f)**' if n == b(k) else '%.2f (%.1f)') % (s['rms'][n], 1e3 * s['cost'][n])) if n in s['rounds'] else '' for n in range(10)) + ' |')
    w(''); w('*Real 3-D RMS in cm (cost in 10⁻³); bold = keep-best; empty = not flown yet.*')
    w(''); w('![RMS and the two cost parts per round, S0 to S3](assets/DRAFT_autotuning_results/progress.png)'); w('')
    pa = lambda k, key: (1e3 * S[k][key][0], 1e3 * S[k][key][b(k)])
    w('- **S0, S2:** the cost falls in every round and is still falling. Most of it is the attitude part (S0 %.1f → %.1f, S2 %.1f → %.1f); the position part falls too (S0 %.1f → %.1f, S2 %.1f → %.1f).' % (
        pa('S0', 'att') + pa('S2', 'att') + pa('S0', 'pos') + pa('S2', 'pos')))
    w('- **S1, S3:** no better round since round %d (S1, %d rounds flown after it) and round %d (S3, %d rounds). Position part %.1f → %.1f and %.1f → %.1f, attitude part %.1f → %.1f and %.1f → %.1f.' % (
        (b('S1'), flat['S1']['n'], b('S3'), flat['S3']['n']) + pa('S1', 'pos') + pa('S3', 'pos') + pa('S1', 'att') + pa('S3', 'att')))
    w('')

    # ---- 3
    w('## 3. Per scenario')
    w('Which scenarios the improvement comes from.'); w('')
    w('| | ' + ' | '.join(SCN[sc] for sc in D.SCEN) + ' |'); w('|---|' + '---|' * 5)
    for k in TREE:
        s = S[k]
        w('| %s, r0 → r%d | ' % (SHORT[k], b(k)) + ' | '.join('%.1f → %.1f' % (s['per'][sc][0], s['per'][sc][b(k)]) for sc in D.SCEN) + ' |')
    w(''); w('*Real 3-D RMS in cm, default → keep-best round, one flight per cell.*')
    w(''); w('![per scenario, default against best, S0 to S3](assets/DRAFT_autotuning_results/per_scenario.png)'); w('')
    g = lambda k, sc: (S[k]['per'][sc][0], S[k]['per'][sc][b(k)])
    w('- **S0, S2:** mostly the A1 stack (S0 %.1f → %.1f cm, S2 %.1f → %.1f cm).' % (g('S0', 'A1') + g('S2', 'A1')))
    w('- **S1, S3:** small gains in every scenario.')
    assert all(g(k, sc)[1] < g(k, sc)[0] for k in ('S1', 'S3') for sc in D.SCEN)
    w(''); w('---'); w('')
    w('# FBL (S4 Nominal-FBL)'); w('')

    # ---- 4
    w('## 4. Predicted vs flown per round')
    w('The same comparison as section 1 for S4 Nominal-FBL: every prediction against its flight, in RMS and in cost.'); w('')
    s = S['S4']; cols = s['rounds'] + [s['rounds'][-1] + 1]; f4 = {r['round']: r for r in F4}
    mark = lambda n: '' if f4[n]['valid'] else ' †'
    cell = lambda n, fn: fn(n) if n in f4 else ''
    w('| S4 Nominal-FBL | ' + ' | '.join('r%d' % n for n in cols) + ' |'); w('|---|' + '---|' * len(cols))
    w('| RMS flown | ' + ' | '.join((('**%.2f**' if n == b('S4') else '%.2f') % s['mean_of_rms'][n]) if n in s['rounds'] else 'not flown' for n in cols) + ' |')
    w('| RMS predicted | ' + ' | '.join(cell(n, lambda n: '%.2f%s' % (f4[n]['pred'], mark(n))) for n in cols) + ' |')
    w('| RMS error | ' + ' | '.join(cell(n, lambda n: ('%s %%%s' % (sgn(f4[n]['err']), mark(n))) if f4[n]['flown'] is not None else '') for n in cols) + ' |')
    w('| cost flown | ' + ' | '.join((('**%.1f**' if n == b('S4') else '%.1f') % (1e3 * s['cost'][n])) if n in s['rounds'] else 'not flown' for n in cols) + ' |')
    w('| cost predicted | ' + ' | '.join(cell(n, lambda n: '%.1f%s' % (1e3 * f4[n]['pred_cost'], mark(n))) for n in cols) + ' |')
    w('| cost error | ' + ' | '.join(cell(n, lambda n: ('%s %%%s' % (sgn(f4[n]['cost_err']), mark(n))) if f4[n]['flown'] is not None else '') for n in cols) + ' |')
    w(''); w('*RMS in cm as the mean of the 5 scenario values (over the 5 flights: %s cm); cost in 10⁻³; bold = keep-best; error = predicted / flown − 1. † = predicted with the wrong FBL variant in the simulator (fixed since), not valid.*' % ' / '.join('%.2f' % v for v in s['rms']))
    w(''); w('![S4 Nominal-FBL: predicted against flown per round, RMS and cost](assets/DRAFT_autotuning_results/fbl_progress.png)'); w('')
    v4 = [r for r in F4 if r['valid'] and r['flown'] is not None]; nx4 = F4[-1]
    w('- **Flown:** RMS %.2f → %.2f cm and cost %.1f → %.1f in %d rounds; still above S0–S3 in RMS (%.1f–%.1f cm).' % (rms0('S4'), rmsb('S4'), c0('S4'), cb('S4'), s['rounds'][-1], min(rmsb(k) for k in TREE), max(rmsb(k) for k in TREE)))
    w('- **Predicted:** %d valid prediction so far (%s): RMS %s %%, cost %s %%, both too low, as for S0 and S2. Next round r%d is predicted at %.2f cm, cost %.1f.' % (
        len(v4), ', '.join('r%d' % r['round'] for r in v4), ' / '.join(sgn(r['err']) for r in v4), ' / '.join(sgn(r['cost_err']) for r in v4), nx4['round'], nx4['pred'], 1e3 * nx4['pred_cost']))
    w('- **S5, S6:** not shown. They restart from round 0 with a new drag coefficient (C_D 0.50) and, for S6, the retrained network.')
    assert all(r['err'] < 0 and r['cost_err'] < 0 for r in v4) and P['S0']['median'] < 0 and P['S2']['median'] < 0
    w('')
    w('---'); w('')
    w('- **Limits:** one flight per scenario and round. Two repeated flight pairs (S0, A4 offset) differed by %.0f %% and %.0f %% in RMS, so smaller changes between rounds cannot be told from flight-to-flight scatter. All flown values were recomputed from the uSD logs (largest difference to the tuning pipeline: %.1f %% in RMS, %.1f %% in cost).' % (
        REPEAT_PCT[1], REPEAT_PCT[0], wf_r['rms'], wf_c['cost']))
    w('')
    w('## Questions:')
    w('- Final result: keep-best over all rounds, or over the protocol rounds 0–5 only (S0: %.2f against %.2f cm)?' % (rmsb('S0'), S['S0']['rms'][S['S0']['best05']]))
    w('- How many repeats of the final gain sets before the comparative study?')
    w('')
    w('## Next Steps:')
    w('- S0–S3 up to round 9 (next: ' + ', '.join('%s r%d' % (k, S[k]['rounds'][-1] + 1) for k in TREE) + ')')
    w('- FBL: round 0 of S5 and S6 (restart), round %d of S4' % (S['S4']['rounds'][-1] + 1))
    w('- Freeze the final gain sets, then start the comparative study')
    DOC.write_text('\n'.join(L) + '\n')

    json.dump(N, open(D.HERE / 'results_numbers.json', 'w'), indent=1, sort_keys=True, default=float)
    print('\ncheck against the pipeline (%d flights, %d rounds):' % (len(chk), len(rchk)))
    print('  largest flight difference: RMS %.2f %% (%s r%d %s), cost %.2f %% (%s r%d %s); flights over 1 %% in cost: %d' % (wf_r['rms'], wf_r['key'], wf_r['round'], wf_r['scenario'], wf_c['cost'], wf_c['key'], wf_c['round'], wf_c['scenario'], N['check']['flights_cost_over_1pct']))
    print('  largest round difference: RMS %.2f %% (%s r%d), cost %.2f %% (%s r%d)' % (wr_r['rms'], wr_r['key'], wr_r['round'], wr_c['cost'], wr_c['key'], wr_c['round']))
    print('  mocap position instead of the estimator position: RMS %+.1f %% to %+.1f %%' % tuple(N['check']['mocap_vs_estimator_rms_pct']))
    for k in TREE:
        p = P[k]
        print('  %s predicted vs flown: median %+.1f %%, mean %+.1f %% (%+.1f to %+.1f), mean against the RMS-over-flights value %+.1f %%, direction RMS %d/%d, cost %d/%d' % (k, p['median'], p['mean'], p['lo'], p['hi'], p['mean_vs_rss'], p['dir_rms'], p['n'], p['dir_cost'], p['n']))
        print('     ' + ' '.join('r%d %+.0f%%' % (r['round'], r['err']) for r in p['rows']))
    print('wrote', DOC)


if __name__ == '__main__':
    main()
