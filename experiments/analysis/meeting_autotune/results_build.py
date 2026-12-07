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

plt.rcParams.update({'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': .3,
                     'savefig.dpi': 140, 'figure.dpi': 100})
ASSETS = D.WT / 'docs/meetings/assets/DRAFT_autotuning_results'
DOC = D.WT / 'docs/meetings/DRAFT_autotuning_results.md'
KEYS = [c['key'] for c in D.CTRL]
TREE = ['S0', 'S1', 'S2', 'S3']
FBL = ['S4', 'S5', 'S6']
SHORT = {'S0': 'S0 geometric', 'S1': 'S1 INDI', 'S2': 'S2 geometric + NS2', 'S3': 'S3 INDI + NS2', 'S4': 'S4 Nominal-FBL', 'S5': 'S5 ROM-FBL', 'S6': 'S6 Learned-FBL'}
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
                             pred_gain=pct(pv['new'], pv['best']), err_vs_rss=pct(pv['new'], R[k][n]['pipe']['rms3d_cm'])))
        ok = [r for r in rows if not r.get('missing')]
        e = np.array([r['err'] for r in ok])
        P[k] = dict(rows=rows, n=len(ok), missing=[r['round'] for r in rows if r.get('missing')], mean=float(e.mean()) if len(e) else None, median=float(np.median(e)) if len(e) else None,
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
        P[k]['next'] = dict(round=last + 1, pred=pv['new'], pred_best=pv['best']) if pv else None

    # ================================================================ plots
    def pvf_panel(a, k, title):
        rows = [r for r in P[k]['rows'] if not r.get('missing')]
        a.plot(S[k]['rounds'], S[k]['mean_of_rms'], '-o', color=COL[k], ms=5, label='flown')
        a.plot([b(k)], [S[k]['mean_of_rms'][b(k)]], marker='*', ms=17, color=COL[k], markeredgecolor='k', linestyle='none', label='keep-best')
        a.plot([r['round'] for r in rows], [r['pred'] for r in rows], '--s', color=COL[k], mfc='white', ms=6, label='predicted before the flight')
        for r in rows:
            a.plot([r['round']] * 2, [r['pred'], r['flown']], color='k', lw=.6, alpha=.5)
        nx = P[k].get('next')
        if nx:
            a.plot([nx['round']], [nx['pred']], 's', color=COL[k], mfc='white', ms=6); a.annotate('next', (nx['round'], nx['pred']), textcoords='offset points', xytext=(0, 8), ha='center', fontsize=8)
        a.set_title(title, fontsize=11); a.set_xlabel('round'); a.set_xticks(range(10)); a.set_xlim(-.4, 9.4); a.set_ylim(0, None)

    b = lambda k: S[k]['best']
    # S0-S3: predicted vs flown per round
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.9))
    for a, k in zip(ax, TREE):
        pvf_panel(a, k, SHORT[k])
    ax[0].set_ylabel('3-D RMS [cm]'); ax[0].legend(fontsize=8, loc='lower left')
    fig.tight_layout(); save(fig, 'predicted_vs_flown.png')

    # S0-S3: RMS and cost per round
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.2))
    for k in TREE:
        s = S[k]
        for a, key, sc in ((ax[0], 'rms', 1), (ax[1], 'cost', 1e3)):
            y = sc * np.array(s[key]); a.plot(s['rounds'], y, '-o', ms=4, color=COL[k], label=SHORT[k])
            a.plot([s['best']], [y[s['best']]], marker='*', ms=16, color=COL[k], markeredgecolor='k', linestyle='none')
    ax[0].set_ylabel('real 3-D RMS [cm]'); ax[0].set_ylim(0, 11.5); ax[1].set_ylabel('real cost [10$^{-3}$]'); ax[1].set_yscale('log')
    for a in ax:
        a.set_xlabel('round (0 = default gains)'); a.set_xticks(range(10)); a.set_xlim(-.3, 9.3)
    ax[0].set_title('3-D RMS per round', fontsize=11); ax[1].set_title('cost per round (star = keep-best)', fontsize=11); ax[0].legend(fontsize=9, loc='upper right')
    save(fig, 'progress.png')

    # S0-S3: per scenario
    fig, ax = plt.subplots(1, 5, figsize=(14, 3.6), sharey=True)
    xs = np.arange(len(TREE))
    for a, sc in zip(ax, D.SCEN):
        for i, k in enumerate(TREE):
            s = S[k]; a.bar(i - .2, s['per'][sc][0], .38, color=COL[k], alpha=.35); a.bar(i + .2, s['per'][sc][s['best']], .38, color=COL[k])
        a.set_xticks(xs); a.set_xticklabels(TREE); a.set_title(sc + (' (2 drones)' if sc in D.DOWNWASH else ' (solo)'), fontsize=11)
    ax[0].set_ylabel('real 3-D RMS [cm]'); fig.text(.5, -.03, 'Light = default gains (round 0), full = keep-best round. One flight per bar.', ha='center', fontsize=9)
    save(fig, 'per_scenario.png')

    # FBL: predicted vs flown per round
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.9), sharey=True)
    for a, k in zip(ax, FBL):
        pvf_panel(a, k, SHORT[k] + (' (pre-refit)' if k != 'S4' else '')); a.set_xticks(range(6)); a.set_xlim(-.4, 5.4)
    ax[0].set_ylabel('3-D RMS [cm]'); ax[0].legend(fontsize=8, loc='lower left')
    fig.tight_layout(); save(fig, 'fbl_progress.png')
    for old in ('standing.png', 'fbl_variants.png'):
        if (ASSETS / old).exists():
            (ASSETS / old).unlink()

    # ================================================================ doc
    L = []; w = L.append
    rms0 = lambda k: S[k]['rms'][0]; rmsb = lambda k: S[k]['rms'][b(k)]
    flat = {}
    for k in ('S1', 'S3'):
        later = [n for n in S[k]['rounds'] if n > b(k)]
        flat[k] = dict(n=len(later), rms=[pct(S[k]['rms'][n], rmsb(k)) for n in later], cost=[pct(S[k]['cost'][n], S[k]['cost'][b(k)]) for n in later])
    N['flat'] = flat
    s0_rms_up = [n for n in S['S0']['rounds'][1:] if S['S0']['rms'][n] > S['S0']['rms'][n - 1]]
    assert all(np.diff(S['S0']['cost']) < 0) and s0_rms_up and all(np.diff(S['S2']['cost']) < 0) and all(np.diff(S['S2']['rms']) < 0)
    for k in ('S0', 'S2'):
        assert S[k]['att'][0] - S[k]['att'][b(k)] > S[k]['pos'][0] - S[k]['pos'][b(k)]
    b4 = R['S4']; assert b4[2]['pipe']['rms3d_cm'] < b4[1]['pipe']['rms3d_cm'] and b4[2]['pipe']['cost'] > b4[1]['pipe']['cost'] and b4[2]['keep_best_round'] == 1
    assert min(rmsb(k) for k in FBL) > max(rmsb(k) for k in TREE)
    n_s = sum(len(R[k][n]['flights']) for k in TREE for n in R[k]); n_f = sum(len(R[k][n]['flights']) for k in FBL for n in R[k]); n_flights = len(chk)
    p4 = P['S4']['rows'][-1] if P['S4']['n'] else None

    w('# Meeting Document — DRAFT (auto-tuning results)')
    w(''); w('Deadline: 26 Feb 2027, 12 weeks left'); w('')
    w('## Overview')
    w('- **S0–S3, real 3-D RMS, default → best round:** ' + ', '.join('%s %.2f → **%.2f cm** (r%d, %s %%)' % (k, rms0(k), rmsb(k), b(k), sgn(pct(rmsb(k), rms0(k)))) for k in TREE) + '.')
    w('- **Who still improves:** S0 and S2 get better in cost every round and are still falling. S1 is flat since round %d and S3 since round %d.' % (b('S1'), b('S3')))
    w('- **Predicted vs flown, S0–S3:** the simulator is off in level (median S0 %s %%, S1 %s %%, S2 %s %%, S3 %s %%). The predicted step was confirmed by the flight in ' % tuple(sgn(P[k]['median']) for k in TREE)
      + ', '.join('%s %d of %d' % (k, P[k]['dir_rms'], P[k]['n']) for k in TREE) + ' rounds.')
    w('- **FBL:** S4 Nominal-FBL %.2f → **%.2f cm** (r%d, %s %%) after %d rounds. S5 and S6 restart from round 0 with a refitted drag coefficient and a retrained network; their %d rounds so far are pre-refit.' % (
        rms0('S4'), rmsb('S4'), b('S4'), sgn(pct(rmsb('S4'), rms0('S4'))), S['S4']['rounds'][-1], S['S5']['rounds'][-1] + 1))
    w('- **Data:** %d real flights (S0–S3 %d, FBL %d), uSD logs only, one flight per scenario and round, no crash.' % (n_flights, n_s, n_f))
    w('')
    w('**Notation**')
    w('- **Round:** 5 real flights with one gain set (A1 hold, A8 swap, A4 offset line with 2 drones; CIRCLE, FIG8 solo), then the simulator proposes the next gain set (each gain at most ±10 %). Round 0 = default gains. Plan: 10 rounds (0–9) per strategy.')
    w('- **3-D RMS:** position error of the bottom drone against the setpoint, from 2 s after the scenario start to its end, over the 5 flights of a round.')
    w('- **Cost:** position error + attitude error; the tuning minimises it. **Keep-best** = the flown round with the lowest cost (star in the plots).')
    w('- **Predicted:** 3-D RMS of a gain set in the simulator, stored before that set was flown.')
    w('- **S4 / S5 / S6** = Nominal-FBL / ROM-FBL / Learned-FBL.')
    w(''); w('---'); w('')
    w('# S0–S3'); w('')

    # ---- 1
    w('## 1. Progress per round: predicted vs flown')
    w('| | default (r0) | best round | change | rounds flown | prediction error, median (min to max) | step confirmed by the flight | predicted for the next round |'); w('|---|---|---|---|---|---|---|---|')
    for k in TREE:
        p = P[k]; nx = p['next']
        w('| %s | %.2f cm | **%.2f cm** (r%d) | %s %% | 0–%d | %s %% (%s to %s %%) | %d of %d | r%d: %.2f cm |' % (SHORT[k], rms0(k), rmsb(k), b(k), sgn(pct(rmsb(k), rms0(k))), S[k]['rounds'][-1],
          sgn(p['median']), sgn(p['lo']), sgn(p['hi']), p['dir_rms'], p['n'], nx['round'], nx['pred']))
    w(''); w('*Default and best = real 3-D RMS, RMS over the 5 flights. Prediction error = predicted / flown − 1; predicted and flown both as the mean of the 5 scenario values (as in the plot). '
             'Step confirmed = the simulator predicted the new set to be better than the best flown set (it did in every round) and the flight was better than the flight of that set.*')
    w(''); w('![predicted against flown per round, S0 to S3](assets/DRAFT_autotuning_results/predicted_vs_flown.png)'); w('')
    s0lo = min(P['S0']['rows'], key=lambda r: r['err']); s2hi = max(P['S2']['rows'], key=lambda r: r['err']); s2lo = min(P['S2']['rows'], key=lambda r: r['err'])
    w('- **Level:** S0 and S2 fly worse than predicted, S3 better. S0 moves from %s %% (r%d) to %s %% (r%d), S2 from %s %% (r%d) to %s %% (r%d).' % (
        sgn(s0lo['err']), s0lo['round'], sgn(P['S0']['rows'][-1]['err']), P['S0']['rows'][-1]['round'], sgn(s2hi['err']), s2hi['round'], sgn(s2lo['err']), s2lo['round']))
    w('- **S1:** %d of %d rounds are within ±12 %%. The %d outliers (%s) come from the A1 hold alone (predicted %s cm, flown %s cm); their A1 flights had the lowest battery voltage. Why the simulator is off there: not found.' % (
        sum(abs(r['err']) <= 12 for r in P['S1']['rows']), P['S1']['n'], len(s1_out), ', '.join('r%d' % r['round'] for r in s1_out), ' / '.join('%.1f' % r['pred_a1'] for r in s1_out), ' / '.join('%.1f' % r['flown_a1'] for r in s1_out)))
    w('- **Step:** the predicted direction holds for the geometric controllers (S0 %d of %d, S2 %d of %d) and for S3 until it went flat (%d of %d). For S1 only in rounds 1 and 2.' % (
        P['S0']['dir_rms'], P['S0']['n'], P['S2']['dir_rms'], P['S2']['n'], P['S3']['dir_rms'], P['S3']['n']))
    w('')

    # ---- 2
    w('## 2. RMS and cost per round')
    w('| | ' + ' | '.join('r%d' % n for n in range(10)) + ' |'); w('|---|' + '---|' * 10)
    for k in TREE:
        s = S[k]
        w('| %s | ' % SHORT[k] + ' | '.join((('**%.2f**' if n == b(k) else '%.2f') % s['rms'][n]) if n in s['rounds'] else '' for n in range(10)) + ' |')
    w(''); w('*Real 3-D RMS in cm; bold = keep-best. Empty = not flown yet.*')
    w(''); w('![RMS and cost per round, S0 to S3](assets/DRAFT_autotuning_results/progress.png)'); w('')
    w('- **S0, S2:** the cost falls in every round, by a factor of %.0f and %.0f so far, mostly in the attitude part. In RMS S0 rose once (round %s).' % (S['S0']['cost'][0] / S['S0']['cost'][b('S0')], S['S2']['cost'][0] / S['S2']['cost'][b('S2')], ', '.join(str(n) for n in s0_rms_up)))
    w('- **S1, S3:** no round after round %d (S1, %d rounds) and round %d (S3, %d rounds) has a lower cost; their RMS stays within %s to %s %% and %s to %s %% of the best round.' % (
        b('S1'), flat['S1']['n'], b('S3'), flat['S3']['n'], sgn(min(flat['S1']['rms'])), sgn(max(flat['S1']['rms'])), sgn(min(flat['S3']['rms'])), sgn(max(flat['S3']['rms']))))
    w('')

    # ---- 3
    w('## 3. Per scenario: where the gain comes from')
    w('| | ' + ' | '.join(D.SCEN) + ' |'); w('|---|' + '---|' * 5)
    for k in TREE:
        s = S[k]
        w('| %s, r0 → r%d | ' % (SHORT[k], b(k)) + ' | '.join('%.1f → %.1f' % (s['per'][sc][0], s['per'][sc][b(k)]) for sc in D.SCEN) + ' |')
    w(''); w('*Real 3-D RMS in cm, default → keep-best round, one flight per cell.*')
    w(''); w('![per scenario, default against best, S0 to S3](assets/DRAFT_autotuning_results/per_scenario.png)'); w('')
    g = lambda k, sc: (S[k]['per'][sc][0], S[k]['per'][sc][b(k)])
    w('- **Geometric:** most of the gain is the A1 hold (S0 %.1f → %.1f cm, S2 %.1f → %.1f cm). CIRCLE and FIG8 change least.' % (g('S0', 'A1') + g('S2', 'A1')))
    w('- **INDI:** small gains in every scenario; largest for S1 in A8 (%.1f → %.1f cm) and for S3 in A1 (%.1f → %.1f cm).' % (g('S1', 'A8') + g('S3', 'A1')))
    w(''); w('---'); w('')
    w('# FBL (S4–S6)'); w('')

    # ---- 4
    w('## 4. Progress per round: predicted vs flown')
    nr = max(S[k]['rounds'][-1] for k in FBL) + 1
    w('| | ' + ' | '.join('r%d' % n for n in range(nr)) + ' | change | predicted vs flown |'); w('|---|' + '---|' * (nr + 2))
    for k in FBL:
        s = S[k]
        pv = ('r%d: %.2f predicted, %.2f flown (%s %%)' % (p4['round'], p4['pred'], p4['flown'], sgn(p4['err'])) if (k == 'S4' and p4) else 'no valid prediction')
        w('| %s | ' % (SHORT[k] + (', pre-refit' if k != 'S4' else '')) + ' | '.join((('**%.2f**' if n == b(k) else '%.2f') % s['rms'][n]) if n in s['rounds'] else '' for n in range(nr)) + ' | %s %% | %s |' % (sgn(pct(rmsb(k), rms0(k))), pv))
    w(''); w('*Real 3-D RMS in cm; bold = keep-best. Predicted vs flown as in section 1. The predictions of rounds 1 and 2 are not shown: the simulator ran the wrong FBL variant for them (fixed since).*')
    w(''); w('![FBL: predicted against flown per round](assets/DRAFT_autotuning_results/fbl_progress.png)'); w('')
    w('- **S4:** %.2f → %.2f cm in %d rounds; the next round is predicted at %.2f cm. FBL still has the highest position error of the seven (%.1f–%.1f cm against %.1f–%.1f cm for S0–S3), mostly in CIRCLE and FIG8 (%.1f and %.1f cm).' % (
        rms0('S4'), rmsb('S4'), S['S4']['rounds'][-1], P['S4']['next']['pred'], min(rmsb(k) for k in FBL), max(rmsb(k) for k in FBL), min(rmsb(k) for k in TREE), max(rmsb(k) for k in TREE), S['S4']['per']['CIRCLE'][b('S4')], S['S4']['per']['FIG8'][b('S4')]))
    if p4:
        w('- **Prediction:** one valid point so far: the simulator predicted %.2f cm, the flight gave %.2f cm (%s %%).' % (p4['pred'], p4['flown'], sgn(p4['err'])))
    w('- **Variants:** at round 0 (same gains) on the two-drone scenarios, ROM is %s %% against Nominal and Learned %s %% against ROM; the paper reports %s %% and a further %s %% (p. %d). With one flight per cell this is not a measured difference yet.' % (
        sgn(Fv['S5']['vs_prev']), sgn(Fv['S6']['vs_prev']), sgn(PAPER['rom_vs_nominal_rmse']), sgn(PAPER['learned_vs_rom_rmse']), PAPER['page']))
    w('- **Restart:** S5 and S6 start again from round 0 with the refitted drag coefficient (C_D 0.50) and, for S6, the retrained network. S4 continues with round %d.' % (S['S4']['rounds'][-1] + 1)
      + ('' if not restart_flown else ' Restart rounds exist but are not in this doc.'))
    w('')
    w('---'); w('')
    w('- **Limits:** n = 1 flight per scenario and round. Two pairs of repeated single flights (S0, A4) differed by %.0f %% and %.0f %%; no repeat exists for INDI or FBL. All values are the tuning pipeline\'s and were recomputed from the uSD files for all %d flights (largest difference %.1f %% in RMS, %.1f %% in cost for one flight).' % (
        REPEAT_PCT[1], REPEAT_PCT[0], n_flights, wf_r['rms'], wf_c['cost']))
    w('')
    w('## Questions:')
    w('- Which result goes into the comparison: keep-best over all rounds, or over the protocol rounds 0–5 (S0: %.2f against %.2f cm)?' % (rmsb('S0'), S['S0']['rms'][S['S0']['best05']]))
    w('- One flight per scenario and round: how many repeats of the final gain sets are needed before the comparative study?')
    w('- FBL against the paper: is the comparison on A1 / A8 / A4 enough, or should we fly the paper\'s cases (0.4 m and 0.3 m separation, 5 repeats)?')
    w('')
    w('## Next Steps:')
    w('- Continue S0–S3 up to round 9 (next: ' + ', '.join('%s r%d' % (k, S[k]['rounds'][-1] + 1) for k in TREE) + ')')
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
