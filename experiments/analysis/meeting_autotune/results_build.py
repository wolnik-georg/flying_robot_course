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


def save(fig, name):
    ASSETS.mkdir(parents=True, exist_ok=True)
    fig.savefig(ASSETS / name, bbox_inches='tight', metadata={'Software': None}); plt.close(fig)


def pct(a, b):
    return 100.0 * (a / b - 1.0)


def sgn(x, d=0):
    return ('%+.*f' % (d, x)).replace('-', '−')


def main():
    R = {c['key']: D.load_controller(c, log=lambda s: print('  ' + s)) for c in D.CTRL}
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

    # ================================================================ plots
    # 1 standing: default vs best (RMS), and the cost split into position and attitude part
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.2), gridspec_kw={'width_ratios': [1, 1.25]})
    x = np.arange(len(KEYS))
    for i, k in enumerate(KEYS):
        s = S[k]
        ax[0].bar(i - .2, s['rms'][0], .38, color=COL[k], alpha=.35); ax[0].bar(i + .2, s['rms'][s['best']], .38, color=COL[k])
        ax[0].text(i - .2, s['rms'][0] + .15, '%.1f' % s['rms'][0], ha='center', fontsize=9); ax[0].text(i + .2, s['rms'][s['best']] + .15, '%.1f\nr%d' % (s['rms'][s['best']], s['best']), ha='center', fontsize=9)
        for j, n in ((-.2, 0), (.2, s['best'])):
            ax[1].bar(i + j, 1e3 * s['pos'][n], .38, color=COL[k], alpha=.35 if n == 0 and j < 0 else 1)
            ax[1].bar(i + j, 1e3 * s['att'][n], .38, bottom=1e3 * s['pos'][n], color='white', edgecolor=COL[k], hatch='////', linewidth=1)
            ax[1].text(i + j, 1e3 * s['cost'][n] * 1.08, '%.1f' % (1e3 * s['cost'][n]), ha='center', fontsize=9)
    ax[0].set_xticks(x); ax[0].set_xticklabels(KEYS); ax[0].set_ylabel('real 3-D RMS [cm]'); ax[0].set_title('3-D RMS: default (light), best round (full)', fontsize=11); ax[0].set_ylim(0, 12.5)
    ax[1].set_xticks(x); ax[1].set_xticklabels(KEYS); ax[1].set_yscale('log'); ax[1].set_ylim(.3, 90); ax[1].set_ylabel('real cost [10$^{-3}$]')
    ax[1].set_title('cost = position part (filled) + attitude part (hatched)', fontsize=11)
    fig.text(.5, -.03, 'Left bar of each pair = default gains (round 0), right bar = best round. S5 and S6: pre-refit rounds. One flight per scenario and round.', ha='center', fontsize=9)
    save(fig, 'standing.png')

    # 2 progress per round
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.4))
    for k in KEYS:
        s = S[k]; ls = '--' if k in ('S5', 'S6') else '-'
        for a, key, sc in ((ax[0], 'rms', 1), (ax[1], 'cost', 1e3)):
            y = sc * np.array(s[key]); a.plot(s['rounds'], y, ls, marker='o', ms=4, color=COL[k], label=SHORT[k] + (' (pre-refit)' if k in ('S5', 'S6') else ''))
            a.plot([s['best']], [y[s['best']]], marker='*', ms=16, color=COL[k], markeredgecolor='k', linestyle='none')
    ax[0].set_ylabel('real 3-D RMS [cm]'); ax[0].set_ylim(0, 11.5); ax[1].set_ylabel('real cost [10$^{-3}$]'); ax[1].set_yscale('log')
    for a in ax:
        a.set_xlabel('round (0 = default gains)'); a.set_xticks(range(10)); a.set_xlim(-.3, 9.3); a.axvspan(5.5, 9.3, color='k', alpha=.04)
    ax[0].set_title('3-D RMS per round'); ax[1].set_title('cost per round', fontsize=11); fig.text(.5, -.03, 'Star = keep-best (lowest cost). Shaded = rounds beyond the protocol rounds 0-5.', ha='center', fontsize=9); ax[0].legend(fontsize=8, ncol=2, loc='upper right')
    save(fig, 'progress.png')

    # 3 per scenario
    fig, ax = plt.subplots(1, 5, figsize=(15, 3.8), sharey=True)
    for a, sc in zip(ax, D.SCEN):
        for i, k in enumerate(KEYS):
            s = S[k]; a.bar(i - .2, s['per'][sc][0], .38, color=COL[k], alpha=.35); a.bar(i + .2, s['per'][sc][s['best']], .38, color=COL[k])
        a.set_xticks(x); a.set_xticklabels(KEYS, fontsize=9); a.set_title(sc + (' (2 drones)' if sc in D.DOWNWASH else ' (solo)'))
    ax[0].set_ylabel('real 3-D RMS [cm]'); fig.suptitle('per scenario: default (light) and best round (full)', y=1.03)
    save(fig, 'per_scenario.png')

    # 4 predicted vs flown
    fig = plt.figure(figsize=(14, 7.2)); gs = fig.add_gridspec(2, 4, height_ratios=[1.15, 1])
    for i, k in enumerate(TREE):
        a = fig.add_subplot(gs[0, i]); rows = [r for r in P[k]['rows'] if not r.get('missing')]; rn = [r['round'] for r in rows]
        a.plot(S[k]['rounds'], S[k]['mean_of_rms'], '-o', color=COL[k], ms=5, label='flown')
        a.plot(rn, [r['pred'] for r in rows], '--s', color=COL[k], mfc='white', ms=6, label='predicted before the flight')
        for r in rows:
            a.plot([r['round']] * 2, [r['pred'], r['flown']], color='k', lw=.6, alpha=.5)
        a.set_title('%s: median %s %%' % (SHORT[k], sgn(P[k]['median']))); a.set_xlabel('round'); a.set_xticks(range(9)); a.set_ylim(0, None)
        if i == 0:
            a.set_ylabel('3-D RMS, mean of the 5 scenarios [cm]'); a.legend(fontsize=8, loc='lower left')
    a = fig.add_subplot(gs[1, :2])
    for k in TREE:
        rows = [r for r in P[k]['rows'] if not r.get('missing')]; a.plot([r['round'] for r in rows], [r['err'] for r in rows], '-o', color=COL[k], ms=5, label=SHORT[k])
    a.axhline(0, color='k', lw=1); a.set_xlabel('round'); a.set_ylabel('predicted / flown − 1 [%]'); a.set_title('level error per round'); a.set_xticks(range(1, 9)); a.legend(fontsize=8, ncol=2)
    a = fig.add_subplot(gs[1, 2:])
    for k in TREE:
        rows = [r for r in P[k]['rows'] if not r.get('missing')]
        a.scatter([r['flown'] for r in rows], [r['pred'] for r in rows], color=COL[k], s=36, label=SHORT[k], zorder=3)
    a.plot([0, 9], [0, 9], color='k', lw=1); a.set_xlim(0, 9); a.set_ylim(0, 9); a.set_xlabel('flown [cm]'); a.set_ylabel('predicted [cm]'); a.set_title('all rounds against the 1:1 line')
    fig.tight_layout(); save(fig, 'predicted_vs_flown.png')

    # 5 FBL variants, round 0, downwash scenarios; ours against the paper
    fig, ax = plt.subplots(1, 2, figsize=(12, 4), gridspec_kw={'width_ratios': [1.5, 1]})
    cats = D.DOWNWASH + ['A1, A8, A4']
    for i, k in enumerate(FBL):
        vals = [Fv[k]['per'][s] for s in D.DOWNWASH] + [Fv[k]['downwash_rms']]
        ax[0].bar(np.arange(4) + (i - 1) * .27, vals, .25, color=COL[k], label=SHORT[k])
        for j, v in enumerate(vals):
            ax[0].text(j + (i - 1) * .27, v + .12, '%.1f' % v, ha='center', fontsize=9)
    ax[0].set_xticks(range(4)); ax[0].set_xticklabels(cats); ax[0].set_ylabel('real 3-D RMS [cm]'); ax[0].set_title('round 0 (same gains for the three variants, pre-refit)'); ax[0].legend(fontsize=9)
    lab = ['ROM against Nominal', 'Learned against ROM']; ours = [Fv['S5']['vs_prev'], Fv['S6']['vs_prev']]; pap = [PAPER['rom_vs_nominal_rmse'], PAPER['learned_vs_rom_rmse']]
    ax[1].bar(np.arange(2) - .2, pap, .38, color='#adb5bd', label='paper (p. %d)' % PAPER['page']); ax[1].bar(np.arange(2) + .2, ours, .38, color=[COL['S5'], COL['S6']], label='ours, round 0, pre-refit (n = 1)')
    for j in range(2):
        ax[1].text(j - .2, pap[j] - 2.2, sgn(pap[j]) + ' %', ha='center', fontsize=10); ax[1].text(j + .2, ours[j] + (1 if ours[j] > 0 else -2.2), sgn(ours[j]) + ' %', ha='center', fontsize=10)
    ax[1].axhline(0, color='k', lw=1); ax[1].set_xticks(range(2)); ax[1].set_xticklabels(lab); ax[1].set_ylabel('change of the RMSE [%]'); ax[1].set_ylim(-36, 16); ax[1].set_title('step between the variants'); ax[1].legend(fontsize=9, loc='upper left')
    save(fig, 'fbl_variants.png')

    # ================================================================ doc
    L = []; w = L.append
    b = lambda k: S[k]['best']
    rms0 = lambda k: S[k]['rms'][0]; rmsb = lambda k: S[k]['rms'][b(k)]
    flat = {}
    for k in ('S1', 'S3'):
        later = [n for n in S[k]['rounds'] if n > b(k)]
        flat[k] = dict(n=len(later), rms=[pct(S[k]['rms'][n], rmsb(k)) for n in later], cost=[pct(S[k]['cost'][n], S[k]['cost'][b(k)]) for n in later])
        flat[k]['inside'] = sum(abs(v) <= SPREAD for v in flat[k]['rms'])
    N['flat'] = flat
    s0_cost_down = all(np.diff(S['S0']['cost']) < 0); s0_rms_up = [n for n in S['S0']['rounds'][1:] if S['S0']['rms'][n] > S['S0']['rms'][n - 1]]
    s2_both_down = all(np.diff(S['S2']['cost']) < 0) and all(np.diff(S['S2']['rms']) < 0)
    assert s0_cost_down and s0_rms_up and s2_both_down
    att0 = {k: 1e3 * S[k]['att'][0] for k in KEYS}
    for k in ('S0', 'S2'):
        assert S[k]['att'][0] - S[k]['att'][b(k)] > S[k]['pos'][0] - S[k]['pos'][b(k)]
    assert S['S4']['att'][b('S4')] > S['S4']['att'][0]
    assert max(att0[k] for k in FBL) < min(att0[k] for k in TREE) and min(rmsb(k) for k in FBL) > max(rmsb(k) for k in TREE)
    b4 = R['S4']; assert b4[2]['pipe']['rms3d_cm'] < b4[1]['pipe']['rms3d_cm'] and b4[2]['pipe']['cost'] > b4[1]['pipe']['cost'] and b4[2]['keep_best_round'] == 1
    n_flights = len(chk)

    w('# Meeting Document — DRAFT (auto-tuning results)')
    w(''); w('Deadline: 26 Feb 2027, 12 weeks left'); w('')
    w('## Overview')
    w('- **Result, real 3-D RMS, default → best round:** ' + ', '.join('%s %.2f → **%.2f cm** (r%d, %s %%)' % (k, rms0(k), rmsb(k), b(k), sgn(pct(rmsb(k), rms0(k)))) for k in TREE + ['S4']) + '.')
    w('- **Who still improves:** S0 improves every round in cost but not in RMS (r1 %.2f, r2 %.2f cm); S2 improves every round in both. S1 is flat since round %d and S3 since round %d.' % (S['S0']['rms'][1], S['S0']['rms'][2], b('S1'), b('S3')))
    w('- **Predicted vs flown, S0–S3:** median level error S0 %s %%, S1 %s %%, S2 %s %%, S3 %s %%. The geometric controllers fly worse than predicted, S3 better than predicted.' % tuple(sgn(P[k]['median']) for k in TREE))
    w('- **Direction of the step:** every prediction said "better than the best flown set"; the flight confirmed it in ' + ', '.join('%s %d of %d' % (k, P[k]['dir_rms'], P[k]['n']) for k in TREE) + ' rounds.')
    w('- **Position vs attitude:** at default gains FBL has the lowest attitude part of the cost; after tuning it still has the highest position error. In S4 the tuner trades attitude for position (attitude part %.1f → %.1f), so keep-best uses the total cost.' % (att0['S4'], 1e3 * S['S4']['att'][b('S4')]))
    w('- **FBL variants (pre-refit, round 0, A1 / A8 / A4):** ROM %s %% against Nominal, Learned %s %% against ROM; the paper reports %s %% and %s %%. S5 and S6 restart from round 0 with C_D 0.50 and the retrained network.' % (
        sgn(Fv['S5']['vs_prev']), sgn(Fv['S6']['vs_prev']), sgn(PAPER['rom_vs_nominal_rmse']), sgn(PAPER['learned_vs_rom_rmse'])))
    w('- **Data:** %d scored real flights, uSD logs only, one flight per scenario and round; %d crashes, %d floor contacts in the used flights.' % (n_flights, sum(S[k]['crashed'] for k in KEYS), sum(S[k]['floor'] for k in KEYS)))
    w('')
    w('**Notation**')
    w('- **Round:** 5 real flights with one gain set (A1 hold, A8 swap, A4 offset line with 2 drones; CIRCLE, FIG8 solo), then one desk step that proposes the next gain set (each gain at most ±10 %). Round 0 = default gains.')
    w('- **3-D RMS:** position error of the bottom drone against the logged setpoint, from 2 s after the scenario start to its end. The round value is the RMS over the 5 flights.')
    w('- **Cost:** position part (mean squared 3-D error in m²) + attitude part (mean of 1 − cos of the attitude error), shown in 10⁻³. **Keep-best** = the flown round with the lowest cost.')
    w('- **S4 / S5 / S6** = Nominal-FBL (no downwash model) / ROM-FBL (physics downwash model) / Learned-FBL (physics model + network). **Pre-refit** = flown before the refit of C_D and the retraining of the network.')
    w('- `value (rN)` = value of round N; n = 1 flight per scenario and round.')
    w(''); w('---'); w('')

    # ---- 1
    w('## 1. Where each strategy stands')
    w('| | default (round 0) | best round | change | cost, default → best | rounds flown | best within rounds 0–5 |'); w('|---|---|---|---|---|---|---|')
    for k in KEYS:
        s = S[k]
        w('| %s | %.2f cm | **%.2f cm** (r%d) | %s %% | %.1f → %.1f | 0–%d | %.2f cm (r%d) |' % (SHORT[k] + (', pre-refit' if k in ('S5', 'S6') else ''), rms0(k), rmsb(k), b(k), sgn(pct(rmsb(k), rms0(k))),
          1e3 * s['cost'][0], 1e3 * s['cost'][b(k)], s['rounds'][-1], s['rms'][s['best05']], s['best05']))
    w(''); w('*Real 3-D RMS over the 5 tuning flights of a round; cost in 10⁻³. Best round = lowest cost over all flown rounds; last column = the same rule over rounds 0–5 only. The plan is 10 rounds (0–9) per strategy.*')
    w(''); w('![default against best round, RMS and cost parts](assets/DRAFT_autotuning_results/standing.png)'); w('')
    w('- **Geometric:** S0 %s %% and S2 %s %% in RMS; their cost falls by a factor of %.0f and %.0f, mostly in the attitude part.' % (sgn(pct(rmsb('S0'), rms0('S0'))), sgn(pct(rmsb('S2'), rms0('S2'))), S['S0']['cost'][0] / S['S0']['cost'][b('S0')], S['S2']['cost'][0] / S['S2']['cost'][b('S2')]))
    w('- **Position vs attitude:** at round 0 the attitude part is %.1f–%.1f for the three FBL variants and %.1f–%.1f for S0–S3; after tuning FBL still has the highest position error (%.1f–%.1f cm against %.1f–%.1f cm).' % (
        min(att0[k] for k in FBL), max(att0[k] for k in FBL), min(att0[k] for k in TREE), max(att0[k] for k in TREE), min(rmsb(k) for k in FBL), max(rmsb(k) for k in FBL), min(rmsb(k) for k in TREE), max(rmsb(k) for k in TREE)))
    w('- **Why keep-best uses the cost:** S4 round 2 had the lower RMS (%.2f against %.2f cm in round 1) but the higher cost (%.1f against %.1f), because its attitude part rose from %.1f to %.1f. Keep-best stayed at round 1 until round 3 (%.2f cm, cost %.1f).' % (
        b4[2]['pipe']['rms3d_cm'], b4[1]['pipe']['rms3d_cm'], 1e3 * b4[2]['pipe']['cost'], 1e3 * b4[1]['pipe']['cost'], 1e3 * b4[1]['pipe']['att'], 1e3 * b4[2]['pipe']['att'], b4[3]['pipe']['rms3d_cm'], 1e3 * b4[3]['pipe']['cost']))
    w('')

    # ---- 2
    w('## 2. Progress per round')
    w('| | ' + ' | '.join('r%d' % n for n in range(10)) + ' |'); w('|---|' + '---|' * 10)
    for k in KEYS:
        s = S[k]
        w('| %s | ' % (SHORT[k] + (', pre-refit' if k in ('S5', 'S6') else '')) + ' | '.join((('**%.2f**' if n == b(k) else '%.2f') % s['rms'][n]) if n in s['rounds'] else '' for n in range(10)) + ' |')
    w(''); w('*Real 3-D RMS in cm per round; bold = keep-best (lowest cost). Empty = not flown yet.*')
    w(''); w('![RMS and cost per round](assets/DRAFT_autotuning_results/progress.png)'); w('')
    w('- **S0, S2:** the cost falls in every round. S0 rose in RMS in round%s %s; S2 fell in RMS in every round. Both are still falling at the last flown round.' % ('s' if len(s0_rms_up) > 1 else '', ', '.join(str(n) for n in s0_rms_up)))
    for k in ('S1', 'S3'):
        f = flat[k]
        w('- **%s:** no round after round %d has a lower cost (%d rounds, cost %s %% to %s %%, RMS %s %% to %s %% against round %d). %d of %d lie inside the %.0f %% repeat spread.' % (
            k, b(k), f['n'], sgn(min(f['cost'])), sgn(max(f['cost'])), sgn(min(f['rms'])), sgn(max(f['rms'])), b(k), f['inside'], f['n'], SPREAD))
    w('')

    # ---- 3
    w('## 3. Per scenario: where the gain comes from')
    w('| | ' + ' | '.join(D.SCEN) + ' |'); w('|---|' + '---|' * 5)
    for k in KEYS:
        s = S[k]
        w('| %s, r0 → r%d | ' % (SHORT[k] + (', pre-refit' if k in ('S5', 'S6') else ''), b(k)) + ' | '.join('%.1f → %s' % (s['per'][sc][0], ('**%.1f**' if s['per'][sc][b(k)] < s['per'][sc][0] * (1 - SPREAD / 100) else '%.1f') % s['per'][sc][b(k)]) for sc in D.SCEN) + ' |')
    w(''); w('*Real 3-D RMS in cm, one flight per cell; bold = lower by more than the %.0f %% repeat spread of a single flight.*' % SPREAD)
    w(''); w('![per scenario, default against best](assets/DRAFT_autotuning_results/per_scenario.png)'); w('')
    g = lambda k, sc: (S[k]['per'][sc][0], S[k]['per'][sc][b(k)])
    w('- **Geometric:** the largest part comes from the A1 hold (S0 %.1f → %.1f cm, S2 %.1f → %.1f cm); CIRCLE and FIG8 change least (S0 %s %% and %s %%).' % (g('S0', 'A1') + g('S2', 'A1') + (sgn(pct(g('S0', 'CIRCLE')[1], g('S0', 'CIRCLE')[0])), sgn(pct(g('S0', 'FIG8')[1], g('S0', 'FIG8')[0])))))
    w('- **INDI:** S1 gains most in A8 (%.1f → %.1f cm), S3 in A1 (%.1f → %.1f cm) and FIG8 (%.1f → %.1f cm).' % (g('S1', 'A8') + g('S3', 'A1') + g('S3', 'FIG8')))
    w('- **S4:** the gain so far is in A4 (%.1f → %.1f cm); CIRCLE and FIG8 stay the largest errors (%.1f and %.1f cm).' % (g('S4', 'A4') + (g('S4', 'CIRCLE')[1], g('S4', 'FIG8')[1])))
    w('')

    # ---- 4
    w('## 4. Predicted vs flown (S0–S3)')
    w('| | rounds with a prediction | level error, median (min to max) | mean | within ±8 % | direction confirmed, RMS | direction confirmed, cost |'); w('|---|---|---|---|---|---|---|')
    for k in TREE:
        p = P[k]
        w('| %s | %d (r1–r%d) | **%s %%** (%s to %s %%) | %s %% | %d of %d | **%d of %d** | %d of %d |' % (SHORT[k], p['n'], p['rows'][-1]['round'], sgn(p['median']), sgn(p['lo']), sgn(p['hi']), sgn(p['mean']), p['within8'], p['n'], p['dir_rms'], p['n'], p['dir_cost'], p['n']))
    w(''); w('*Predicted = 3-D RMS of the new gain set in the simulator, stored by the desk step before the flight (`preview.mean_rms_cm.new` in `report.json` of the round before, equal to the line in `PREVIEW.txt`; mean of the 5 scenarios, 2 noise seeds). '
             'Flown = mean of the 5 scenario RMS values of that round (same averaging). Level error = predicted / flown − 1. '
             'Direction confirmed = the prediction said the new set is better than the best flown set (true in every round) and the flown round was better than the flown round of that best set, in RMS or in cost. No prediction is missing.*')
    w(''); w('![predicted against flown per round](assets/DRAFT_autotuning_results/predicted_vs_flown.png)'); w('')
    e = lambda k, n: next(r['err'] for r in P[k]['rows'] if r['round'] == n)
    s0lo = min(P['S0']['rows'], key=lambda r: r['err']); s2hi = max(P['S2']['rows'], key=lambda r: r['err']); s2lo = min(P['S2']['rows'], key=lambda r: r['err'])
    w('- **Level:** S0 and S2 fly worse than predicted, S3 better. The error moves over the rounds: S0 from %s %% (r%d) to %s %% (r%d), S2 from %s %% (r%d) to %s %% (r%d). S3 stays between %s and %s %%.' % (
        sgn(s0lo['err']), s0lo['round'], sgn(P['S0']['rows'][-1]['err']), P['S0']['rows'][-1]['round'], sgn(s2hi['err']), s2hi['round'], sgn(s2lo['err']), s2lo['round'], sgn(P['S3']['lo']), sgn(P['S3']['hi'])))
    w('- **S1:** %d of %d rounds are within ±12 %%. The %d outliers (%s) come from the A1 hold alone: predicted %s cm, flown %s cm; without A1 their error is %s %%. There the simulator also puts the best flown set too high (%s cm). '
      'Their desk steps are the %d with the lowest A1 flight voltage (%s V; all others ≥ %.2f V). The reason inside the simulator: not found in the stored files.' % (
          sum(abs(r['err']) <= 12 for r in P['S1']['rows']), P['S1']['n'], len(s1_out), ', '.join('r%d %s %%' % (r['round'], sgn(r['err'])) for r in s1_out), ' / '.join('%.1f' % r['pred_a1'] for r in s1_out), ' / '.join('%.1f' % r['flown_a1'] for r in s1_out),
          ' / '.join(sgn(r['err_no_a1']) for r in s1_out), ' / '.join('%.2f' % r['pred_best'] for r in s1_out), len(s1_out), ' / '.join('%.2f' % r['a1_voltage_step'] for r in s1_out), min(r['a1_voltage_step'] for r in s1_in)))
    w('- **Direction:** the preview does not require an improvement (it only stops a set that crashes, tilts too far or hits the floor in the simulator), but the tuning step lowers the cost in the simulator, so every prediction was "better". '
      'The flights confirmed it for the geometric controllers (S0 %d of %d, S2 %d of %d) and for S3 until it went flat (%d of %d in RMS, %d of %d in cost). For S1 only rounds 1 and 2 (%d of %d): the predicted gains (median %s %%) are smaller than the repeat spread.' % (
          P['S0']['dir_rms'], P['S0']['n'], P['S2']['dir_rms'], P['S2']['n'], P['S3']['dir_rms'], P['S3']['n'], P['S3']['dir_cost'], P['S3']['n'], P['S1']['dir_rms'], P['S1']['n'], sgn(P['S1']['pred_gain_median'])))
    if P['S4']['n']:
        r = P['S4']['rows'][-1]
        w('- **FBL:** %d valid prediction so far (S4 r%d: %.2f cm predicted, %.2f cm flown as the mean of the 5 scenario values, %s %%); the earlier FBL previews are excluded (simulator ran the wrong variant, fixed).' % (P['S4']['n'], r['round'], r['pred'], r['flown'], sgn(r['err'])))
    w('')

    # ---- 5
    w('## 5. FBL: three variants and the paper')
    w('| | A1 | A8 | A4 | A1, A8, A4 together | step to this variant | paper, same step | best round so far (5 scenarios) |'); w('|---|---|---|---|---|---|---|---|')
    for k in FBL:
        v = Fv[k]
        step = '' if k == 'S4' else '%s %% against %s' % (sgn(v['vs_prev']), 'S4' if k == 'S5' else 'S5')
        pap = '' if k == 'S4' else '%s %% RMSE (p. %d)' % (sgn(PAPER['rom_vs_nominal_rmse'] if k == 'S5' else PAPER['learned_vs_rom_rmse']), PAPER['page'])
        w('| %s | %.2f | %.2f | %.2f | **%.2f cm** | %s | %s | %.2f cm (r%d of 0–%d) |' % (SHORT[k] + (', pre-refit' if k != 'S4' else ''), v['per']['A1'], v['per']['A8'], v['per']['A4'], v['downwash_rms'], step, pap, rmsb(k), b(k), S[k]['rounds'][-1]))
    w(''); w('*Round 0: the three variants with the same gains (preset 1) and C_D %.2f, real 3-D RMS in cm on the three two-drone scenarios, n = 1 flight per cell. Paper: Hsieh et al., Sec. 5.2, p. %d, 60 runs at 0.4 m and 0.3 m separation, each case flown 5 times.*' % (Fv['S5']['cd'], PAPER['page']))
    w(''); w('![FBL variants at round 0 and the step between them, ours against the paper](assets/DRAFT_autotuning_results/fbl_variants.png)'); w('')
    w('- **Ours so far:** ROM %s %% against Nominal, Learned %s %% against ROM (worse); the paper reports %s %% and a further %s %%. With n = 1 and a single-flight repeat spread of %.0f %%, neither of our two steps is a measured difference.' % (
        sgn(Fv['S5']['vs_prev']), sgn(Fv['S6']['vs_prev']), sgn(PAPER['rom_vs_nominal_rmse']), sgn(PAPER['learned_vs_rom_rmse']), SPREAD))
    w('- **Restart:** S5 and S6 restart from round 0 with C_D 0.50 (refit on our flights) and, for S6, the retrained network. All S5 / S6 rounds above are pre-refit. S4 continues (round %d next).' % (S['S4']['rounds'][-1] + 1)
      + (' New rounds flown: see the state files.' if restart_flown else ' No flight of the restart exists yet.'))
    w('')
    w('---'); w('')
    w('- **Limits:** n = 1 flight per scenario and round, so a difference between two rounds is not a measured difference unless it is large. The repeat spread (%.0f %% and %.0f %%) comes from 2 pairs of single geometric flights (S0, A4); it is not measured for INDI or FBL. '
      'Round 0 of S0 used the second attempt in A1 and A4. All table values are the pipeline\'s; recomputed here from the uSD files for all %d flights: largest difference %.1f %% in RMS and %.1f %% in cost for one flight (%s r%d %s), %.1f %% in cost for a round.' % (
          REPEAT_PCT[1], REPEAT_PCT[0], n_flights, wf_r['rms'], wf_c['cost'], wf_c['key'], wf_c['round'], wf_c['scenario'], wr_c['cost']))
    w('')
    w('## Questions:')
    w('- S1 and S3 are flat since round %d and round %d: stop their tuning at the keep-best set, or fly all 10 rounds for every strategy?' % (b('S1'), b('S3')))
    w('- Which result goes into the comparison: keep-best over all rounds, or over the protocol rounds 0–5 (S0: %.2f against %.2f cm)?' % (rmsb('S0'), S['S0']['rms'][S['S0']['best05']]))
    w('- One flight per scenario and round: how many repeats of the final gain sets are needed before the comparative study?')
    w('- FBL against the paper: is the comparison on A1 / A8 / A4 enough, or should we fly the paper\'s cases (0.4 m and 0.3 m separation, 5 repeats)?')
    w('')
    w('## Next Steps:')
    w('- Flash the image with the retrained network; fly round 0 of S5 and S6 (restart) and round %d of S4' % (S['S4']['rounds'][-1] + 1))
    w('- Continue S0–S3 up to round 9 (next: ' + ', '.join('%s r%d' % (k, S[k]['rounds'][-1] + 1) for k in TREE) + ')')
    w('- Compare S4 → S5 → S6 with the paper again after the restart rounds')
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
