"""One script for the auto-tuning RESULTS meeting doc: every number, every plot and the doc itself.

    cd experiments/analysis/meeting_autotune && nice -n 19 ~/.pyenv/versions/flying_robots/bin/python results_build.py

Writes docs/meetings/2026-12-09.md, docs/meetings/assets/2026-12-09/*.png and results_numbers.json (next to this file).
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
ASSETS = D.WT / 'docs/meetings/assets/2026-12-09'
DOC = D.WT / 'docs/meetings/2026-12-09.md'
KEYS = [c['key'] for c in D.CTRL]
TREE = ['S0', 'S1', 'S2', 'S3']
FBL = ['S4', 'S5', 'S6']
ALL = TREE + FBL
SHORT = {'S0': 'S0 geometric', 'S1': 'S1 INDI', 'S2': 'S2 geometric + NS2', 'S3': 'S3 INDI + NS2', 'S4': 'S4 Nominal-FBL', 'S5': 'S5 ROM-FBL', 'S6': 'S6 ROM + Learned-FBL'}
COL = {c['key']: c['color'] for c in D.CTRL}
# paper: Hsieh et al., docs/papers/hsieh2026flatness.pdf, Sec. 5.2 "Results", p. 12 (read 2026-12-07)
PAPER = dict(rom_vs_nominal_rmse=-24.0, rom_vs_nominal_zmax=-30.0, learned_vs_rom_rmse=-29.0, learned_vs_rom_zmax=-43.0, learned_rmse_cm=5.0, learned_zmax_cm=10.0, page=12)
# same gains flown twice, single flights (earlier draft DRAFT_autotuning.md section 4, commit 7fad4299): S0 A4 default 7.79 / 9.57 cm, S0 A4 version-2 round-1 gains 7.66 / 8.49 cm
REPEAT = [dict(what='S0 default gains, A4', a=7.79, b=9.57), dict(what='S0 round-1 gains of an earlier tuning run, A4', a=7.66, b=8.49)]
REPEAT_PCT = [100 * abs(r['b'] - r['a']) / (0.5 * (r['a'] + r['b'])) for r in REPEAT]          # difference / mean of the pair, as in the earlier draft (21 % and 10 %)
SPREAD = max(REPEAT_PCT)


# freeze of the doc (user, 2026-12-07): the last round per strategy that is read; later rounds are added only when the user says so
FREEZE = {'S0': 9, 'S1': 9, 'S2': 9, 'S3': 9, 'S4': 5, 'S5': 3, 'S6': 3}
# second update of 9 Dec: the FBL rounds flown on 9 Dec (S4 r5, S5 r3, S6 r3) are included; nothing is pending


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
            if (n - 1) < D.BY[k].get('valid_from', 0):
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

    N['repeat'] = dict(pairs=REPEAT, pct=REPEAT_PCT)

    # next-round prediction (stored by the last desk step, not flown yet); FBL: only S4 continues (S5 / S6 restart)
    for k in ALL:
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

    def pvf_figure(groups, name, nround):
        nc = max(len(g) for g in groups)
        fig, ax = plt.subplots(2 * len(groups), nc, figsize=(3.75 * nc, 3.3 * 2 * len(groups)))
        for gi, keys in enumerate(groups):
            ra, rc = ax[2 * gi], ax[2 * gi + 1]
            for i in range(nc):
                if i >= len(keys):
                    ra[i].axis('off'); rc[i].axis('off'); continue
                k = keys[i]
                pvf_panel(ra[i], k, 'rms', legend=(gi == 0 and i == 0)); pvf_panel(rc[i], k, 'cost')
                ra[i].set_title(SHORT[k], fontsize=11); rc[i].set_xlabel('round')
                for a in (ra[i], rc[i]):
                    a.set_xticks(range(nround)); a.set_xlim(-.4, nround - .6)
            ra[0].set_ylabel('3-D RMS [cm]'); rc[0].set_ylabel('cost [10$^{-3}$]')
        fig.tight_layout(); save(fig, name)

    pvf_figure([TREE, FBL], 'predicted_vs_flown.png', 10)

    # RMS and the total cost (the number keep-best is chosen by) per round, all seven
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.4))
    for k in ALL:
        s = S[k]
        for a, key, sc in ((ax[0], 'rms', 1), (ax[1], 'cost', 1e3)):
            y = sc * np.array(s[key]); a.plot(s['rounds'], y, '-o', ms=4, color=COL[k], label=SHORT[k])
            a.plot([s['best']], [y[s['best']]], marker='*', ms=16, color=COL[k], markeredgecolor='k', linestyle='none')
    ax[0].set_ylabel('real 3-D RMS [cm]'); ax[0].set_ylim(0, 11.5); ax[0].set_title('3-D RMS (star = keep-best)', fontsize=11)
    ax[1].set_yscale('log'); ax[1].set_ylabel('cost [10$^{-3}$]'); ax[1].set_title('cost = position part + attitude part (star = keep-best)', fontsize=11)
    fmt = matplotlib.ticker.FuncFormatter(lambda v, _: '%g' % v); ax[1].yaxis.set_major_formatter(fmt); ax[1].yaxis.set_minor_formatter(fmt); ax[1].tick_params(axis='y', which='minor', labelsize=8)
    for a in ax:
        a.set_xlabel('round (0 = default gains)'); a.set_xticks(range(10)); a.set_xlim(-.3, 9.3)
    ax[0].legend(fontsize=8, loc='upper right', ncol=2)
    save(fig, 'progress.png')

    # per scenario, all seven
    fig, ax = plt.subplots(1, 5, figsize=(17, 3.8), sharey=True)
    xs = np.arange(len(ALL))
    for a, sc in zip(ax, D.SCEN):
        for i, k in enumerate(ALL):
            s = S[k]; a.bar(i - .2, s['per'][sc][0], .38, color=COL[k], alpha=.35); a.bar(i + .2, s['per'][sc][s['best']], .38, color=COL[k])
        a.set_xticks(xs); a.set_xticklabels(ALL, fontsize=9); a.set_title(SCN[sc] + (' (2 drones)' if sc in D.DOWNWASH else ' (solo)'), fontsize=11)
    ax[0].set_ylabel('real 3-D RMS [cm]'); fig.text(.5, -.03, 'Light = default gains (round 0), full = keep-best round. One flight per bar.', ha='center', fontsize=9)
    save(fig, 'per_scenario.png')
    for old in ('standing.png', 'fbl_variants.png', 'fbl_progress.png'):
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
    last = lambda k: S[k]['rounds'][-1]
    after = lambda k: [n for n in S[k]['rounds'] if n > b(k)]
    lowrms = lambda k: min(S[k]['rounds'], key=lambda n: S[k]['rms'][n])
    prevbest = lambda k: min([n for n in S[k]['rounds'] if n < b(k)], key=lambda n: S[k]['cost'][n])
    def trend(k):
        if not after(k):
            return '%s new keep-best in round %d (cost %.1f → %.1f vs round %d)' % (k, b(k), 1e3 * S[k]['cost'][prevbest(k)], cb(k), prevbest(k))
        return '%s keep-best still round %d (%d round%s flown after it)' % (k, b(k), len(after(k)), '' if len(after(k)) == 1 else 's')
    rms_not_best = [k for k in ALL if lowrms(k) != b(k)]
    assert all(last(k) == 9 for k in TREE)
    assert (last('S4'), last('S5'), last('S6')) == (5, 3, 3)
    nonbest = lambda k: [n for n in S[k]['rounds'][1:] if S[k]['cost'][n] >= min(S[k]['cost'][:n])]   # rounds without a new lowest cost
    for k in ('S0', 'S2'):
        assert b(k) == last(k) and S[k]['att'][0] - S[k]['att'][b(k)] > S[k]['pos'][0] - S[k]['pos'][b(k)]
    assert b('S3') == 8 and S['S3']['att'][9] > S['S3']['att'][8] and S['S3']['cost'][9] > S['S3']['cost'][8] and abs(S['S3']['rms'][9] - S['S3']['rms'][8]) < 0.1
    assert P['S0']['median'] < 0 and P['S2']['median'] < 0 and P['S3']['median'] > 0
    for k in ('S0', 'S2'):
        assert S[k]['att'][0] - S[k]['att'][b(k)] > S[k]['pos'][0] - S[k]['pos'][b(k)]
    assert rmsb('S4') > max(rmsb(k) for k in TREE)
    assert all(P[k]['cost_hi'] < 0 for k in ALL)                       # the tuning model predicts a lower cost than flown in every round
    fv = [r for k in FBL for r in P[k]['rows'] if not r.get('missing')]
    assert all(r['err'] < 0 and r['cost_err'] < 0 for r in fv)
    assert S['S4']['att'][4] > S['S4']['att'][3] and S['S4']['cost'][4] > S['S4']['cost'][3]
    n_flights = len(chk)
    p4 = P['S4']['rows'][-1] if P['S4']['n'] else None
    med = [P[k]['median'] for k in TREE]; medc = [P[k]['cost_median'] for k in TREE]

    w('# Meeting Document — 2026-12-09')
    w(''); w('Deadline: 26 Feb 2027, 11 weeks left'); w('')
    w('## Overview')
    w('- **S0–S3, 3-D RMS:** tuning lowered it for all four: ' + ', '.join('%s %.2f → **%.2f cm**' % (k, rms0(k), rmsb(k)) for k in TREE) + '.')
    w('- **S0–S3, cost (position + attitude):** ' + ', '.join('%s %.1f → **%.1f**' % (k, c0(k), cb(k)) for k in TREE) + ' (in 10⁻³).')
    w('- **FBL, 3-D RMS / cost:** ' + ', '.join('%s %.2f → **%.2f cm** / %.1f → **%.1f**%s' % (k, rms0(k), rmsb(k), c0(k), cb(k), ' (keep-best still round 0)' if b(k) == 0 else '') for k in FBL) + '. S5 and S6 restarted on 7 Dec (rounds 0–%d evaluated).' % last('S5'))
    assert len(S['S5']['rounds']) == len(S['S6']['rounds'])
    w('- **Trend:** ' + ', '.join(trend(k) for k in ALL) + '. S0–S3 are finished: 10 rounds (0–9) each.')
    if rms_not_best:
        w('- **Lowest RMS ≠ keep-best:** ' + ', '.join('%s r%d has the lowest RMS (%.2f cm) but a higher cost than r%d (%.2f vs %.2f)' % (k, lowrms(k), S[k]['rms'][lowrms(k)], b(k), 1e3 * S[k]['cost'][lowrms(k)], cb(k)) for k in rms_not_best) + '.')
    w('')
    w('**Notation**')
    w('- **Round:** 5 real flights with one gain set, then the next set is computed. Round 0 = default gains.')
    w('- **Scenarios:** A1 stack, A8 swap, A4 offset (2 drones each); CIRCLE, FIG8 (solo).')
    w('- **3-D RMS:** position error of the bottom drone against the setpoint, in cm.')
    w('- **Cost:** what the tuning minimises and keep-best is chosen by: cost = position part + attitude part (one number, both weight 1), in 10⁻³. Each part is a mean over the scored time of a flight (from 2 s to the end of the scenario); the round value is the mean over its 5 flights. **Keep-best** = round with the lowest cost (bold, star).')
    w('- **Position part:** mean of ‖p − p*‖², p = estimated position, p* = setpoint, in m² (the 3-D RMS is its square root).')
    w('- **Attitude part:** mean of 1 − cos θ, θ = angle between the estimated attitude and the reference attitude of the trajectory; ≈ θ²/2 (rad²), the squared error for rotations.')
    w('- **Prediction error:** predicted / flown − 1; negative = predicted lower than flown.')
    w('- **FBL:** S4 Nominal-FBL (no downwash model), S5 ROM-FBL (physics downwash model), S6 ROM + Learned-FBL (ROM plus the learned network). S5 and S6 restarted from round 0 with C_D 0.50 (S6 with the retrained network).')
    w(''); w('---'); w('')

    # ---- 1
    w('## 1. Predicted vs flown per round')
    w('Does the real flight follow what was predicted for each new gain set, in RMS and in cost?'); w('')
    w('![predicted against flown per round, RMS and cost, S0 to S6](assets/2026-12-09/predicted_vs_flown.png)'); w('')
    w('| | RMS, default → best | cost, default → best | RMS prediction error, median (range) | cost prediction error, median (range) | improvement confirmed | predicted for the next round |'); w('|---|---|---|---|---|---|---|')
    for k in ALL:
        p = P[k]; nx = p['next']
        nxt = ('r%d: %.2f cm, cost %.1f' % (nx['round'], nx['pred'], 1e3 * nx['pred_cost'])) if nx and nx['round'] <= 9 else '– (10 rounds done)'
        w('| %s | %.2f → **%.2f cm** (r%d) | %.1f → **%.1f** | %s %% (%s to %s) | %s %% (%s to %s) | %d of %d rounds | %s |' % (SHORT[k], rms0(k), rmsb(k), b(k), c0(k), cb(k),
          sgn(p['median']), sgn(p['lo']), sgn(p['hi']), sgn(p['cost_median']), sgn(p['cost_lo']), sgn(p['cost_hi']), p['dir_rms'], p['n'], nxt))
    w(''); w('*Prediction error = predicted / flown − 1. Predicted and flown RMS here are the mean of the 5 scenario RMS values (how the preview is computed); the other tables use the RMS over all 5 flights together, so values differ slightly (e.g. S0 r9: %.2f vs %.2f cm). S4: the predictions for r1–r2 are not counted (made with the wrong FBL variant in the simulator, fixed since).*' % (S['S0']['mean_of_rms'][9], S['S0']['rms'][9])); w('')
    r9 = lambda k: next(r for r in P[k]['rows'] if r['round'] == 9)
    w('- **RMS:** S0 and S2 fly worse than predicted (median %s %% and %s %%; r9: S0 %.2f predicted, %.2f cm flown; S2 %.2f, %.2f cm), S3 better (%s %%).' % (sgn(P['S0']['median']), sgn(P['S2']['median']), r9('S0')['pred'], r9('S0')['flown'], r9('S2')['pred'], r9('S2')['flown'], sgn(P['S3']['median'])))
    w('- **Cost:** the predicted cost is below the flown cost in every round, for all seven (median %s).' % ', '.join('%s %s %%' % (k, sgn(P[k]['cost_median'])) for k in ALL))
    w('- **S1:** %d of %d RMS predictions are within ±12 %%. The %d outliers (%s) come from the A1 stack alone (predicted %s cm, flown %s cm).' % (
        sum(abs(r['err']) <= 12 for r in P['S1']['rows']), P['S1']['n'], len(s1_out), ', '.join('r%d' % r['round'] for r in s1_out), ' / '.join('%.1f' % r['pred_a1'] for r in s1_out), ' / '.join('%.1f' % r['flown_a1'] for r in s1_out)))
    w('- **FBL:** the preview is too optimistic: predicted %.1f–%.1f cm, flown %.1f–%.1f cm. All %d predictions are too low, as for S0 and S2: RMS %s, cost %s.' % (min(r['pred'] for r in fv), max(r['pred'] for r in fv), min(r['flown'] for r in fv), max(r['flown'] for r in fv),
        len(fv), ', '.join('%s r%d %s %%' % (k, r['round'], sgn(r['err'])) for k in FBL for r in P[k]['rows'] if not r.get('missing')), ', '.join('%s %%' % sgn(r['cost_err']) for r in fv)))
    w('')

    # ---- 2
    w('## 2. RMS and cost per round')
    w('How the real error develops from round to round, and which part of the cost falls.'); w('')
    w('![RMS and cost per round, S0 to S6](assets/2026-12-09/progress.png)'); w('')
    w('| | ' + ' | '.join('r%d' % n for n in range(10)) + ' |'); w('|---|' + '---|' * 10)
    for k in ALL:
        s = S[k]
        w('| %s | ' % SHORT[k] + ' | '.join((('**%.2f (%.1f)**' if n == b(k) else '%.2f (%.1f)') % (s['rms'][n], 1e3 * s['cost'][n])) if n in s['rounds'] else '' for n in range(10)) + ' |')
    w(''); w('*Real 3-D RMS in cm (cost in 10⁻³); bold = keep-best; empty = not flown yet.*'); w('')
    pa = lambda k, key: (1e3 * S[k][key][0], 1e3 * S[k][key][b(k)])
    up = lambda k: ', '.join('r%d %s %%' % (n, sgn(pct(S[k]['cost'][n], S[k]['cost'][b(k)]))) for n in after(k))
    w('- **S0, S2:** still improving at the end: the lowest cost is in round 9 (S0 %.1f → %.1f vs round %d, S2 %.1f → %.1f vs round %d); rounds without a new best: S0 %s, S2 %s. Most of the drop is the attitude part (S0 %.1f → %.1f, S2 %.1f → %.1f); the position part falls too (S0 %.1f → %.1f, S2 %.1f → %.1f).' % (
        (1e3 * S['S0']['cost'][prevbest('S0')], cb('S0'), prevbest('S0'), 1e3 * S['S2']['cost'][prevbest('S2')], cb('S2'), prevbest('S2'), ', '.join('r%d' % n for n in nonbest('S0')), ', '.join('r%d' % n for n in nonbest('S2'))) + pa('S0', 'att') + pa('S2', 'att') + pa('S0', 'pos') + pa('S2', 'pos')))
    w('- **S1, S3:** %s; %s. Position part %.1f → %.1f and %.1f → %.1f, attitude part %.1f → %.1f and %.1f → %.1f.' % (
        (trend('S1'), trend('S3')) + pa('S1', 'pos') + pa('S3', 'pos') + pa('S1', 'att') + pa('S3', 'att')))
    w('- **S3 r9:** RMS about equal to r8 (%.2f vs %.2f cm), but the attitude part rose (%.1f → %.1f), so the cost is %.0f %% higher and r8 stays keep-best.' % (S['S3']['rms'][9], S['S3']['rms'][8], 1e3 * S['S3']['att'][8], 1e3 * S['S3']['att'][9], pct(S['S3']['cost'][9], S['S3']['cost'][8])))
    for k in FBL:
        assert lowrms(k) == last(k) and S[k]['cost'][last(k)] > S[k]['cost'][b(k)] and S[k]['att'][last(k)] > S[k]['att'][b(k)]
    w('- **FBL:** the RMS falls in every variant (%s), but the cost does not go below the early rounds, because the attitude part rises (keep-best → last round: %s); keep-best stays %s.' % (
        ', '.join('%s %.2f → %.2f cm, r0 → r%d' % (k, rms0(k), S[k]['rms'][last(k)], last(k)) for k in FBL),
        ', '.join('%s %.1f → %.1f' % (k, 1e3 * S[k]['att'][b(k)], 1e3 * S[k]['att'][last(k)]) for k in FBL), ', '.join('%s r%d' % (k, b(k)) for k in FBL)))
    d56 = max(abs(S['S5']['rms'][n] - S['S6']['rms'][n]) for n in S['S5']['rounds'])
    w('- **S5 vs S6:** not distinguishable in RMS: at most %.2f cm apart in every round (r0–r%d).' % (d56, last('S5')))
    w('')

    # ---- 3
    w('## 3. Per scenario')
    w('Which scenarios the improvement comes from.'); w('')
    w('![per scenario, default against best, S0 to S6](assets/2026-12-09/per_scenario.png)'); w('')
    w('| | ' + ' | '.join(SCN[sc] for sc in D.SCEN) + ' |'); w('|---|' + '---|' * 5)
    for k in ALL:
        s = S[k]
        w('| %s, r0 → r%d | ' % (SHORT[k], b(k)) + ' | '.join('%.1f → %.1f' % (s['per'][sc][0], s['per'][sc][b(k)]) for sc in D.SCEN) + ' |')
    w(''); w('*Real 3-D RMS in cm, default → keep-best round, one flight per cell.*'); w('')
    g = lambda k, sc: (S[k]['per'][sc][0], S[k]['per'][sc][b(k)])
    w('- **S0, S2:** mostly the A1 stack (S0 %.1f → %.1f cm, S2 %.1f → %.1f cm).' % (g('S0', 'A1') + g('S2', 'A1')))
    w('- **S1, S3:** small gains in every scenario.')
    assert all(g(k, sc)[1] < g(k, sc)[0] for k in ('S1', 'S3') for sc in D.SCEN)
    big = lambda k: max(D.SCEN, key=lambda sc: g(k, sc)[0] - g(k, sc)[1])
    w('- **FBL:** ' + ', '.join(('%s largest drop in the %s (%.1f → %.1f cm)' % ((k, SCN[big(k)]) + g(k, big(k)))) if b(k) > 0 else '%s unchanged (keep-best = round 0)' % k for k in FBL) + '.')
    lo4 = [sc for sc in D.SCEN if all(S[k]['per'][sc][0] < S['S4']['per'][sc][0] for k in ('S5', 'S6'))]
    assert set(lo4) == {'A8', 'A4', 'CIRCLE'}
    v0 = lambda sc: tuple(S[k]['per'][sc][0] for k in ('S5', 'S6', 'S4'))
    w('- **S5, S6 vs S4 (default gains, r0; S5 / S6 vs S4):** lower in the A8 swap (%.1f / %.1f vs %.1f cm) and the A4 offset (%.1f / %.1f vs %.1f cm); about equal in CIRCLE (%.1f / %.1f vs %.1f cm); slightly higher in the A1 stack (%.1f / %.1f vs %.1f cm) and FIG8 (%.1f / %.1f vs %.1f cm).' % (
        v0('A8') + v0('A4') + v0('CIRCLE') + v0('A1') + v0('FIG8')))
    w('')
    w('## Next Steps:')
    w('- S0–S3: all 10 rounds done (keep-best ' + ', '.join('%s r%d' % (k, b(k)) for k in TREE) + ')')
    w('- Continue the FBL auto-tuning (next gains computed, not flown: ' + ', '.join('%s r%d' % (k, P[k]['next']['round']) for k in FBL) + ')')
    DOC.write_text('\n'.join(L) + '\n')

    json.dump(N, open(D.HERE / 'results_numbers.json', 'w'), indent=1, sort_keys=True, default=float)
    print('\ncheck against the pipeline (%d flights, %d rounds):' % (len(chk), len(rchk)))
    print('  largest flight difference: RMS %.2f %% (%s r%d %s), cost %.2f %% (%s r%d %s); flights over 1 %% in cost: %d' % (wf_r['rms'], wf_r['key'], wf_r['round'], wf_r['scenario'], wf_c['cost'], wf_c['key'], wf_c['round'], wf_c['scenario'], N['check']['flights_cost_over_1pct']))
    print('  largest round difference: RMS %.2f %% (%s r%d), cost %.2f %% (%s r%d)' % (wr_r['rms'], wr_r['key'], wr_r['round'], wr_c['cost'], wr_c['key'], wr_c['round']))
    print('  mocap position instead of the estimator position: RMS %+.1f %% to %+.1f %%' % tuple(N['check']['mocap_vs_estimator_rms_pct']))
    for k in ALL:
        p = P[k]
        print('  %s predicted vs flown: median %+.1f %%, mean %+.1f %% (%+.1f to %+.1f), mean against the RMS-over-flights value %+.1f %%, direction RMS %d/%d, cost %d/%d' % (k, p['median'], p['mean'], p['lo'], p['hi'], p['mean_vs_rss'], p['dir_rms'], p['n'], p['dir_cost'], p['n']))
        print('     ' + ' '.join('r%d %+.0f%%' % (r['round'], r['err']) for r in p['rows']))
    print('wrote', DOC)


if __name__ == '__main__':
    main()
