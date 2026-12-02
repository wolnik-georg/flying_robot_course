#!/usr/bin/env python3
"""Step 3: every number, table and plot of docs/meetings/2026-12-03.md and its backup file.
Inputs: out/flights.json (s1), out/raw_checks.json + out/round5_traces.npz (s2), out/replay_kd.npz (s0, one small frozen-simulator replay),
the round states (lab/S*_v1, lab/v2, lab/v21), the freeze-check outputs of the frozen simulator KD (audit worktree, read only).
Outputs: out/numbers.json, out/tables.md, out/plots_first_version/*.png. Deterministic (fixed bootstrap seed)."""
import json
import re
from collections import defaultdict

import numpy as np

import common as K

K.ASSETS = K.OUT / 'plots_first_version'          # the plots of the first, long version of the doc are no longer part of the meeting doc
plt = K.style()
F = json.load(open(K.OUT / 'flights.json'))
RAWC = json.load(open(K.OUT / 'raw_checks.json'))
N = {}            # numbers.json
T = []            # tables.md
INPUTS = set()    # extra input files (sha256 in the backup)


def tab(title, header, rows):
    T.append('\n### ' + title + '\n'); T.append('| ' + ' | '.join(header) + ' |'); T.append('|' + '---|' * len(header))
    for r in rows:
        T.append('| ' + ' | '.join(str(x) for x in r) + ' |')


def good(r):
    return r.get('usable') and not r['crashed'] and not r['floor']


def pick(version, s, l):
    """round.py's rule: per scenario the first usable attempt (not crashed, no floor). {scenario: flight row} or None if a scenario is missing."""
    out = {}
    for sc in K.SCEN:
        c = sorted([r for r in F if r['version'] == version and r['ctrl'] == s and r['round'] == l and r['scenario'] == sc and good(r)], key=lambda r: r['attempt'])
        if not c:
            return None
        out[sc] = c[0]
    return out


def rstat(p):
    x = np.array([p[sc]['rms3d_cm'] for sc in K.SCEN]); a = np.array([p[sc]['att'] for sc in K.SCEN])
    lo, hi = K.boot_ci(x, K.rms)
    return dict(rms=K.rms(x), ci=(lo, hi), att_deg=float(np.degrees(np.arccos(1 - a.mean()))), pos_cost=float(np.mean((x / 100) ** 2)), att_cost=float(a.mean()),
                cost=float(np.mean((x / 100) ** 2) + a.mean()), per={sc: p[sc]['rms3d_cm'] for sc in K.SCEN}, per_att={sc: p[sc]['att'] for sc in K.SCEN},
                tilt_max=max(p[sc]['tilt_max_deg'] for sc in K.SCEN), over25=sum(p[sc]['tilt_over25_s'] for sc in K.SCEN),
                vbat={sc: p[sc].get('vbat_mean') for sc in K.SCEN}, zmean_A1=p['A1']['z_mean_cm'])


# ----------------------------------------------------------------------------------------------------------- A. rounds
R = {}
for v in K.VERSIONS:
    for s in K.CTRLS:
        for l in range(8):
            p = pick(v, s, l)
            if p:
                R[(v, s, l)] = rstat(p)


def keepbest(v, s):
    key = 'pos_cost' if v == 'v1' else 'cost'
    c = [(R[k][key], k[2]) for k in R if k[0] == v and k[1] == s]
    return min(c)[1]


BEST = {(v, s): keepbest(v, s) for v in K.VERSIONS for s in K.CTRLS}
# stored keep-best of the pipeline (last state) as a cross-check
for v in K.VERSIONS:
    for s in K.CTRLS:
        reps = sorted(K.VERSIONS[v]['state'](s).glob('round_*/report.json'), key=lambda p: int(p.parent.name.split('_')[1]))
        if reps:
            d = json.load(open(reps[-1])); N['keepbest_stored_%s_%s' % (v, s)] = d['keep_best']['round']; N['keepbest_own_%s_%s' % (v, s)] = BEST[(v, s)]
N['rounds'] = {'%s_%s_r%d' % k: dict(rms=r['rms'], ci=r['ci'], att_deg=r['att_deg'], cost=r['cost'], per=r['per'], tilt_max=r['tilt_max'], over25=r['over25'], zmean_A1=r['zmean_A1']) for k, r in R.items()}
N['best'] = {'%s_%s' % k: b for k, b in BEST.items()}
N['max_rel_diff_own_vs_stored_rms'] = max(abs(r['rms3d_cm'] / r['stored_rms3d_cm'] - 1) for r in F if r.get('stored_rms3d_cm'))
N['max_rel_diff_own_vs_stored_att'] = max(abs(r['att'] / r['stored_att'] - 1) for r in F if r.get('stored_att'))
N['n_compared_rms'] = sum(1 for r in F if r.get('stored_rms3d_cm')); N['n_compared_att'] = sum(1 for r in F if r.get('stored_att'))
N['max_rel_diff_cmd_ref'] = max(abs(r['rms3d_cmd_cm'] / r['rms3d_cm'] - 1) for r in F if r.get('rms3d_cm'))
N['n_flights_unique'] = len({r['file'] for r in F}); N['n_flights_used'] = len({p['file'] for k in R for p in pick(*k).values()})
# stored round cost against own
dd = []
for (v, s, l), r in R.items():
    f = K.VERSIONS[v]['state'](s) / ('round_%d' % l) / 'report.json'
    if f.exists():
        d = json.load(open(f)); dd.append(abs(r['rms'] / d['real']['rms3d_cm'] - 1))
        if v != 'v1':
            dd.append(abs(r['cost'] / d['real']['cost'] - 1))
N['max_rel_diff_round_level'] = max(dd)

for v, label in (('v1', 'Version 1 (position cost, ±25 %)'), ('v2', 'Version 2 (position + attitude cost, ±25 %)'), ('v21', 'Version 2.1 (position + attitude cost, ±10 %)')):
    rows = []
    for s in K.CTRLS:
        ls = sorted(k[2] for k in R if k[0] == v and k[1] == s)
        cells = []
        for l in range(0, 5):
            if (v, s, l) in R:
                r = R[(v, s, l)]; c = '%.2f [%.2f, %.2f]' % (r['rms'], r['ci'][0], r['ci'][1]) + ('' if v == 'v1' else ' / %.1f°' % r['att_deg'])
                cells.append('**' + c + '**' if l == BEST[(v, s)] else c)
            else:
                cells.append('')
        rows.append([K.NAME[s]] + cells + ['round %d' % BEST[(v, s)]])
    rows.append(['**S4 FBL**', '', '', '', '', '', 'not tuned with this loop yet'])
    tab(label + ': real cost per round', ['', 'round 0', 'round 1', 'round 2', 'round 3', 'round 4', 'keep-best'], rows)

# ----------------------------------------------------------------------------------------------------------- B. noise floor
pairs = []
def one(path, scen, rot):
    g = K.ingest(path, scen, rot); o = K.own_cost(g['trace'], g['ref']); INPUTS.add(str(path)); return o
a = [r for r in F if r['version'] == 'v1' and r['ctrl'] == 'S0' and r['round'] == 0 and r['scenario'] == 'A4']
a = {r['attempt']: r for r in a}
pairs.append(dict(what='S0, default gains, A4 (21 Nov 12:39 and 13:11)', a=a[1]['rms3d_cm'], b=a[2]['rms3d_cm'], unit='cm', kind='cost', note='attempt 1 has no top-drone file; bottom-drone log complete'))
b1 = one(K.MERGED / 'rounds_v2/S0/round_1/A4_att1.csv', 'A4', -90.0); b2 = one(K.MERGED / 'rounds_v2/S0/round_1/A4_att2.csv', 'A4', -90.0)
pairs.append(dict(what='S0, version 2 round 1 gains, A4 (23 Nov, two attempts)', a=b1['rms3d_cm'], b=b2['rms3d_cm'], unit='cm', kind='cost', note=''))
lad = [r for r in RAWC['ladder'] if r.get('flight')]
t25 = sorted([r for r in lad if abs(r['t_rung'] - 0.25) < 0.02], key=lambda r: r['file'])
pairs.append(dict(what='S1, ladder rung t025, CIRCLE (30 Nov, two flights)', a=t25[1]['det_att'], b=t25[0]['det_att'], unit='deg (2-6 Hz attitude)', kind='attitude', note='oscillation measure, not the cost'))
for p in pairs:
    p['rel'] = abs(p['a'] - p['b']) / (0.5 * (p['a'] + p['b']))
FLOOR = max(p['rel'] for p in pairs if p['kind'] == 'cost')
N['pairs'] = pairs; N['floor_rel'] = FLOOR
tab('Same gains flown twice (all pairs that exist as complete uSD logs)', ['pair', 'flight 1', 'flight 2', 'difference', 'relative'],
    [[p['what'], '%.2f' % p['a'], '%.2f' % p['b'], '%.2f %s' % (abs(p['a'] - p['b']), p['unit']), '%.0f %%' % (100 * p['rel'])] for p in pairs])

# ----------------------------------------------------------------------------------------------------------- C. paired change round 0 -> keep-best
def verdict(rel):
    return 'better' if rel < -FLOOR else ('worse' if rel > FLOOR else 'no measurable change')
paired = {}
for v in ('v1', 'v21'):
    rows = []
    for s in K.CTRLS:
        r0, rb = R[(v, s, 0)], R[(v, s, BEST[(v, s)])]
        cells = []; nb = nw = nn = 0
        for sc in K.SCEN:
            rel = rb['per'][sc] / r0['per'][sc] - 1; vd = verdict(rel); nb += vd == 'better'; nw += vd == 'worse'; nn += vd == 'no measurable change'
            cells.append('%.2f → %.2f (%+.0f %%)' % (r0['per'][sc], rb['per'][sc], 100 * rel) if BEST[(v, s)] else '%.2f' % r0['per'][sc])
            paired[(v, s, sc)] = rel
        rel_all = rb['rms'] / r0['rms'] - 1
        d = np.array([rb['per'][sc] - r0['per'][sc] for sc in K.SCEN]); lo, hi = K.boot_ci(d, np.mean)
        rows.append([K.NAME[s], 'round %d' % BEST[(v, s)]] + cells + ['%+.0f %%' % (100 * rel_all) if BEST[(v, s)] else 'round 0 is best',
                    '%+.2f [%+.2f, %+.2f]' % (d.mean(), lo, hi) if BEST[(v, s)] else '', '%d / %d / %d' % (nb, nn, nw) if BEST[(v, s)] else ''])
        N['paired_%s_%s' % (v, s)] = dict(best=BEST[(v, s)], rel_round=rel_all, mean_diff_cm=float(d.mean()), ci=(lo, hi), better=nb, same=nn, worse=nw, per={sc: paired[(v, s, sc)] for sc in K.SCEN})
    rows.append(['**S4 FBL**'] + [''] * 9)
    tab('Paired per scenario, round 0 → keep-best, %s' % ('version 1' if v == 'v1' else 'version 2.1'),
        ['', 'keep-best', 'A1', 'A8', 'A4', 'CIRCLE', 'FIG8', 'round cost', 'mean change per scenario, cm [95 % CI]', 'better / no change / worse'], rows)

# ----------------------------------------------------------------------------------------------------------- D. preview of the tuning-time simulator against the next real round
prev = []
for v in K.VERSIONS:
    for s in K.CTRLS:
        for f in sorted(K.VERSIONS[v]['state'](s).glob('round_*/report.json'), key=lambda p: int(p.parent.name.split('_')[1])):
            d = json.load(open(f)); l = d['round']; pv = d.get('preview') or {}
            if not pv.get('mean_rms_cm'):
                continue
            INPUTS.add(str(f))
            nxt = R.get((v, s, l + 1)); osc = None
            row = dict(version=v, ctrl=s, set_round=l + 1, predicted=pv['mean_rms_cm']['new'], predicted_best=pv['mean_rms_cm']['best'], passed=bool(pv.get('passed')),
                       real=float(np.mean(list(nxt['per'].values()))) if nxt else None, real_best=float(np.mean(list(R[(v, s, d['keep_best']['round'])]['per'].values()))), best_round=d['keep_best']['round'])
            prev.append(row)
OUTCOME = {('v1', 'S0', 5): 'flipped', ('v1', 'S2', 5): 'flipped / oscillated', ('v1', 'S1', 2): 'oscillated', ('v21', 'S1', 2): 'oscillated', ('v2', 'S1', 2): 'oscillated (operator, no complete uSD round)'}
for p in prev:
    p['outcome'] = OUTCOME.get((p['version'], p['ctrl'], p['set_round']), 'flown' if p['real'] is not None else 'not flown')
N['preview'] = prev
tab('Preview of the tuning-time simulator for each new gain set against what the set then did on the drone',
    ['version', 'controller', 'gain set', 'preview', 'predicted new / best flown, cm (mean of the 5 scenarios)', 'real new / best flown, cm (same mean)', 'outcome'],
    [[p['version'], p['ctrl'], 'round %d' % p['set_round'], 'PASSED' if p['passed'] else 'FAILED', '%.2f / %.2f' % (p['predicted'], p['predicted_best']),
      ('%.2f' % p['real'] if p['real'] is not None else '–') + ' / %.2f' % p['real_best'], p['outcome']] for p in prev])
fl = [p for p in prev if p['real'] is not None]
N['preview_n_flown'] = len(fl)
N['preview_ratio_median'] = float(np.median([p['predicted'] / p['real'] for p in fl]))
N['preview_predicted_better_n'] = sum(p['predicted'] < p['predicted_best'] for p in fl); N['preview_real_better_n'] = sum(p['real'] < p['real_best'] for p in fl)
N['preview_failed_sets_passed'] = sum(p['passed'] for p in prev if p['outcome'] not in ('flown', 'not flown')); N['preview_failed_sets'] = sum(1 for p in prev if p['outcome'] not in ('flown', 'not flown'))

# ----------------------------------------------------------------------------------------------------------- E. frozen simulator KD against the same flown sets
D = K.AUDIT / 'experiments/desk_s1_gap'
U1 = json.load(open(D / 'results/u_fzaFKD.json'))['runs']; U2 = json.load(open(D / 'results/u_fzaFKD_s02.json'))['runs']
LADS = json.load(open(D / 'results/freeze/aFKD/ladder_sim.json'))
for f in ('results/u_fzaFKD.json', 'results/u_fzaFKD_s02.json', 'results/freeze/aFKD/ladder_sim.json', 'results/freeze/aFKD/summary.txt', 'results/freeze/aFKD/pass.log',
          'FREEZE_PACKAGE_KD.json', 'FREEZE_SIGNOFF_KD.json', 'KD_frsim_overrides.json', 'audit_gate_KD.json'):
    INPUTS.add(str(D / f))


def setkey(name):
    m = re.match(r'(S\d) (v1|v2|v21) r(\d)', name); return (m.group(2), m.group(1), int(m.group(3)))


sim = defaultdict(list)
for r in U1 + U2:
    sim[(setkey(r['set']), r['scen'])].append(r)
realdet = {(setkey(r['set']), r['scen']): r for r in RAWC['real_detector'] if 'error' not in r}
kd = []
for (k, sc), rr in sorted(sim.items()):
    if k not in R:
        continue
    kd.append(dict(set='%s %s r%d' % (k[1], k[0], k[2]), ctrl=k[1], version=k[0], round=k[2], scen=sc, sim_rms=float(np.mean([x['rms3d_cm'] for x in rr])), real_rms=R[k]['per'][sc],
                   sim_att=float(np.mean([x['det_att_deg'] for x in rr])), sim_rate=float(np.mean([x['det_rate_dps'] for x in rr])), sim_flag=sum(x['det_att_deg'] >= 13.5 and x['det_rate_dps'] >= 262 for x in rr), n_seed=len(rr),
                   sim_crash=sum(not x['stable'] for x in rr), real_att=realdet.get((k, sc), {}).get('det_att_deg'), real_rate=realdet.get((k, sc), {}).get('det_rate_dps')))
for r in kd:
    r['real_flag'] = bool(r['real_att'] is not None and r['real_att'] >= 13.5 and r['real_rate'] >= 262)
N['kd_cells'] = kd


def spearman(a, b):
    ra = np.argsort(np.argsort(a)); rb = np.argsort(np.argsort(b)); return float(np.corrcoef(ra, rb)[0, 1])


rows = []
for s in K.CTRLS:
    sets = sorted({(r['version'], r['round']) for r in kd if r['ctrl'] == s})
    sr = [K.rms([r['sim_rms'] for r in kd if r['ctrl'] == s and (r['version'], r['round']) == k]) for k in sets]
    rr_ = [K.rms([r['real_rms'] for r in kd if r['ctrl'] == s and (r['version'], r['round']) == k]) for k in sets]
    cells = [r for r in kd if r['ctrl'] == s]
    ratio = np.array([r['sim_rms'] / r['real_rms'] for r in cells]); calm = [r for r in cells if not r['real_flag']]
    lo, hi = K.boot_ci(np.log(ratio), np.median)
    N['kd_%s' % s] = dict(n_sets=len(sets), n_cells=len(cells), spearman_sets=spearman(sr, rr_), level_ratio_sets=float(np.mean(np.array(sr) / np.array(rr_))), median_cell_ratio=float(np.median(ratio)),
                          ci_cell_ratio=(float(np.exp(lo)), float(np.exp(hi))), sim_round=sr, real_round=rr_, sets=['%s r%d' % k for k in sets], crashes=sum(r['sim_crash'] for r in cells))
    rows.append([K.NAME[s], '%d (%d)' % (len(sets), len(cells)), '%.2f' % N['kd_%s' % s]['spearman_sets'], '%.2f' % N['kd_%s' % s]['level_ratio_sets'],
                 '%.2f [%.2f, %.2f]' % (np.median(ratio), np.exp(lo), np.exp(hi)), '%d' % N['kd_%s' % s]['crashes']])
rows.append(['**S4 FBL**', '', '', '', '', ''])
tab('Frozen simulator KD against the flown gain sets (freeze check outputs, 2 seeds per cell)', ['', 'flown sets (cells)', 'rank correlation of the round cost', 'round cost simulator / real, mean', 'cell cost simulator / real, median [95 % CI]', 'simulated crashes'], rows)
# oscillation confusion table S1 / S3
osc = [r for r in kd if r['ctrl'] in ('S1', 'S3') and r['real_att'] is not None]
conf = dict(real_osc_sim_flag=sum(r['real_flag'] and r['sim_flag'] >= 1 for r in osc), real_osc_sim_calm=sum(r['real_flag'] and r['sim_flag'] == 0 for r in osc),
            real_calm_sim_flag=sum((not r['real_flag']) and r['sim_flag'] >= 1 for r in osc), real_calm_sim_calm=sum((not r['real_flag']) and r['sim_flag'] == 0 for r in osc), n=len(osc))
N['kd_osc'] = conf
N['kd_osc_cells'] = [dict(set=r['set'], scen=r['scen'], real_att=r['real_att'], real_rate=r['real_rate'], sim_att=r['sim_att'], sim_rate=r['sim_rate'], sim_flag=r['sim_flag']) for r in osc if r['real_flag'] or r['sim_flag']]
calm = [r for r in osc if not r['real_flag']]
N['kd_calm_att_ratio_median'] = float(np.median([r['sim_att'] / r['real_att'] for r in calm])); N['kd_calm_n'] = len(calm)
a1 = [r for r in calm if r['scen'] == 'A1']
N['kd_calm_A1_att'] = {s: dict(sim=float(np.mean([r['sim_att'] for r in a1 if r['ctrl'] == s])), real=float(np.mean([r['real_att'] for r in a1 if r['ctrl'] == s])), n=sum(r['ctrl'] == s for r in a1)) for s in ('S1', 'S3')}
tab('S1 / S3 cells where the drone or the simulator shows the 2–6 Hz oscillation (flag: attitude ≥ 13.5° and rate ≥ 262 °/s)',
    ['gain set', 'scenario', 'real attitude / rate', 'simulator attitude / rate (mean of 2 seeds)', 'simulator seeds flagged'],
    [[r['set'], r['scen'], '%.1f° / %.0f °/s' % (r['real_att'], r['real_rate']), '%.1f° / %.0f °/s' % (r['sim_att'], r['sim_rate']), '%d of 2' % r['sim_flag']] for r in N['kd_osc_cells']])


rows = []
for s in K.CTRLS:
    rows.append([K.NAME[s]] + ['%.2f (n=%d)' % (np.median([r['sim_rms'] / r['real_rms'] for r in kd if r['ctrl'] == s and r['scen'] == sc and not r['real_flag']]), sum(1 for r in kd if r['ctrl'] == s and r['scen'] == sc and not r['real_flag'])) for sc in K.SCEN])
    N['kd_ratio_scen_%s' % s] = {sc: float(np.median([r['sim_rms'] / r['real_rms'] for r in kd if r['ctrl'] == s and r['scen'] == sc and not r['real_flag']])) for sc in K.SCEN}
rows.append(['**S4 FBL**'] + [''] * 5)
tab('Frozen simulator / real position error per scenario, median over the flown sets (cells where the drone oscillated left out)', [''] + K.SCEN, rows)
rows = []
for s in ('S1', 'S3'):
    cc = [r for r in osc if r['ctrl'] == s and not r['real_flag'] and r['sim_flag'] == 0]
    N['kd_calm_att_ratio_%s' % s] = dict(median=float(np.median([r['sim_att'] / r['real_att'] for r in cc])), n=len(cc), A1=float(np.median([r['sim_att'] / r['real_att'] for r in cc if r['scen'] == 'A1'])), nA1=sum(r['scen'] == 'A1' for r in cc))

# restricted fit (rule RF) and flight voltage: the audit's desk rounds on the flown version 2.1 round 1 flights with the frozen simulator
rf = []
for tag, label in (('audit_lab', 'full fit'), ('audit_lab_v21fit', 'full fit'), ('audit_lab_rf', 'downwash + plume only'), ('audit_lab_rfv', 'downwash + plume only + flight voltage')):
    for s in K.CTRLS:
        f = D / 'results' / tag / s / 'round_1/report.json'
        if not f.exists():
            continue
        INPUTS.add(str(f)); d = json.load(open(f)); pv = d['preview']['mean_rms_cm']; tf = d['theta_factors_next']
        rf.append(dict(fit=label, ctrl=s, thrust=float(np.exp(d['psi_after_fit'][0])), KRxy=tf['KRxy'], pred_flown=pv['best'], real=float(np.mean(list(d['per_scenario_cm'].values()))), best_round=d['keep_best']['round'], fit_J0=d['fit']['J0'], fit_J=d['fit']['J_best']))
N['rf'] = rf
tab('Desk rounds of the audit on the version 2.1 round 1 flights, frozen simulator: what the per-round fit does (no flights)',
    ['fit', 'controller', 'fitted thrust gain', 'next step of attitude P', 'simulator for the flown round 1 set, cm (mean of the 5 scenarios)', 'real round 1, cm (same mean)', 'simulator / real'],
    [[r['fit'], r['ctrl'], '%.2f' % r['thrust'], '× %.2f' % r['KRxy'], '%.2f' % r['pred_flown'], '%.2f' % r['real'], '%.2f' % (r['pred_flown'] / r['real'])] for r in sorted(rf, key=lambda r: (r['ctrl'], r['fit']))])

# ladder
lreal = sorted(lad, key=lambda r: (r['t_rung'], r['file']))
lsim = defaultdict(list)
for r in LADS:
    lsim[r['t']].append(r)
N['ladder_real'] = [dict(t=r['t_rung'], KR_x=r['KR_x_logged'], att=r['det_att'], rate=r['det_rate'], flag=r['flag'], vbat=r['vbat'], file=r['file']) for r in lreal]
N['ladder_sim'] = {('%.3f' % t): dict(att=float(np.mean([x['det_att_deg'] for x in v])), rate=float(np.mean([x['det_rate_dps'] for x in v])), flagged=sum(x['det_att_deg'] >= 13.5 and x['det_rate_dps'] >= 262 for x in v), n=len(v)) for t, v in sorted(lsim.items())}
tab('Gain ladder 30 Nov (S1, CIRCLE, gains interpolated from version 1 round 1 to round 2): real against the frozen simulator',
    ['rung t', 'attitude P logged', 'real attitude / rate', 'real flag', 'simulator attitude / rate (3 seeds)', 'simulator seeds flagged'],
    [['%.3f' % t, ', '.join('%.5f' % r['KR_x_logged'] for r in lreal if abs(r['t_rung'] - t) < 0.02) or 'not flown',
      '; '.join('%.1f° / %.0f °/s' % (r['det_att'], r['det_rate']) for r in lreal if abs(r['t_rung'] - t) < 0.02) or '–',
      '; '.join('FLAG' if r['flag'] else 'no' for r in lreal if abs(r['t_rung'] - t) < 0.02) or '–',
      '%.1f° / %.0f °/s' % (N['ladder_sim']['%.3f' % t]['att'], N['ladder_sim']['%.3f' % t]['rate']), '%d of %d' % (N['ladder_sim']['%.3f' % t]['flagged'], N['ladder_sim']['%.3f' % t]['n'])] for t in sorted(lsim)])

# ----------------------------------------------------------------------------------------------------------- F. failures from the raw logs
N['round5'] = RAWC['round5']
tab('Round 5 of version 1, raw uSD files of the bottom drone (22 Nov)', ['folder / file', 'duration s', 'motors on s', 'tilt max / median °', 'height max m', 's above 25° with motors on', 'gyro peak Hz'],
    [[r['folder'] + '/' + r['file'], '%.1f' % r['duration_s'], '%.1f' % r['motors_on_s'], '%.0f / %.0f' % (r['tilt_max'], r['tilt_median']), '%.2f' % r['z_max'], '%.1f' % r['tilt_over25_s'],
      ('%.1f' % r['gyro_x_peak_hz']) if r.get('gyro_x_peak_hz') else '–'] for r in RAWC['round5'] if not r.get('empty')])
# oscillation frequency of the S1 round-2 flights (merged logs): peak of the roll-rate spectrum 1.5-12 Hz over the scored window
import usd_ingest as U  # noqa: E402
def peak_hz(path, scen, rot):
    g = K.ingest(path, scen, rot); tr = g['trace']; t = tr[:, 0]; m = (t > 2) & (t <= g['ref'].scenario_s)
    tu = np.arange(t[m][0], t[m][-1], 0.002); out = []
    for j in (11, 12):
        v = np.interp(tu, t[m], tr[m, j]); v = v - v.mean(); S = np.abs(np.fft.rfft(v * np.hanning(len(v)))); fr = np.fft.rfftfreq(len(v), 0.002); k = (fr >= 1.5) & (fr <= 12)
        out.append((S[k].max(), fr[k][np.argmax(S[k])]))
    return float(max(out)[1])
oscf = {}
for v, s, l in (('v1', 'S1', 2), ('v21', 'S1', 2)):
    p = pick(v, s, l)
    oscf['%s_%s_r%d' % (v, s, l)] = {sc: dict(hz=peak_hz(K.MAIN / p[sc]['file'], sc, None if sc in ('A1', 'A8') else -90.0), tilt_max=p[sc]['tilt_max_deg'], over25=p[sc]['tilt_over25_s'], rms=p[sc]['rms3d_cm']) for sc in K.SCEN}
N['osc_freq'] = oscf
tab('S1 round 2, both versions with complete uSD rounds: per flight', ['version', 'scenario', '3-D RMS cm', 'tilt max °', 's above 25°', 'rate peak Hz'],
    [[k.split('_')[0], sc, '%.2f' % d['rms'], '%.0f' % d['tilt_max'], '%.1f' % d['over25'], '%.1f' % d['hz']] for k, dct in oscf.items() for sc, d in dct.items()])

# ----------------------------------------------------------------------------------------------------------- G. optimizer outputs and gains per round
import yaml  # noqa: E402
GP = [('Pxy', 'Kpos_Px'), ('Pz', 'Kpos_Pz'), ('Dxy', 'Kpos_Dx'), ('Dz', 'Kpos_Dz'), ('Iz', 'Kpos_Iz'), ('KRxy', 'KR_x'), ('KRz', 'KR_z'), ('Kwxy', 'Kw_x'), ('Kwz', 'Kw_z'), ('KIxy', 'KI_x')]
gains = {}; orows = []; grows = []
for v in K.VERSIONS:
    for s in K.CTRLS:
        for rd in sorted(K.VERSIONS[v]['state'](s).glob('round_*'), key=lambda p: int(p.name.split('_')[1])):
            l = int(rd.name.split('_')[1])
            if (rd / 'gains.yaml').exists():
                INPUTS.add(str(rd / 'gains.yaml'))
                y = yaml.safe_load(open(rd / 'gains.yaml'))['robots']['cf5']['firmware_params']['ctrlOmarIndi']; g = {a: float(y[b]) for a, b in GP}; gains[(v, s, l)] = g
                flown = (v, s, l) in R or (v, s, l) in OUTCOME
                grows.append([v, s, l, 'flown' if (v, s, l) in R else OUTCOME.get((v, s, l), 'not flown')] + ['%.4g' % g[a] for a, _ in GP] + ['%.1f' % (g['KRxy'] / g['Kwxy'])])
            if (rd / 'report.json').exists():
                d = json.load(open(rd / 'report.json')); INPUTS.add(str(rd / 'report.json'))
                if d.get('fit') and d.get('tune'):
                    tf = d.get('theta_factors_next') or {}
                    lim = 0.25 if v != 'v21' else 0.10
                    atl = sum(1 for x in tf.values() if (abs(x - (1 + lim)) < 2e-3 or abs(x - (1 - lim)) < 2e-3 or abs(x - 1 / (1 + lim)) < 2e-3)) if tf else None
                    orows.append([v, s, l, '%.3g → %.3g' % (d['fit']['J0'], d['fit']['J_best']), '%+.0f %%' % (100 * (d['fit']['J_best'] / d['fit']['J0'] - 1)), d['fit'].get('best_epoch'),
                                  '%.3g → %.3g' % (d['tune']['J0'], d['tune']['J_best']), '%+.0f %%' % (100 * (d['tune']['J_best'] / d['tune']['J0'] - 1)), d['tune'].get('best_epoch'),
                                  '%s of 10' % atl if atl is not None else 'n/a', '%.0f' % (d.get('seconds_total', 0) / 60)])
N['gains'] = {'%s_%s_r%d' % k: g for k, g in gains.items()}
tab('Optimizer outputs per desk step (from report.json): simulator fit and gain tuning, 50 epochs each',
    ['version', 'controller', 'after round', 'fit loss start → best', 'change', 'best epoch', 'tuning cost start → best', 'change', 'best epoch', 'gains at the step limit', 'minutes'], orows)
tab('Gain sets (gains.yaml written by round.py; x = y)', ['version', 'controller', 'round', 'state'] + [a for a, _ in GP] + ['KR/Kw xy'], grows)
N['krkw'] = {'%s_%s_r%d' % k: g['KRxy'] / g['Kwxy'] for k, g in gains.items()}
# gain readback evidence: chirp flights of 28 Nov carry the gains in the uSD
cg = []
for c in RAWC['chirp_gains']:
    m = [s for s, g in RAWC['v21_r1_gains'].items() if abs(c['KR_x_logged'] / g['KR_x'] - 1) < 1e-5 and abs(c['Kw_x_logged'] / g['Kw_x'] - 1) < 1e-5]
    cg.append(dict(file=c['file'], KR_x=c['KR_x_logged'], Kw_x=c['Kw_x_logged'], matches=m))
N['chirp_gain_match'] = cg
tab('Gains logged in the uSD (28 Nov, the first flights whose log carries them) against the version 2.1 round 1 gain files', ['file', 'attitude P logged', 'rate P logged', 'equals gains.yaml of'],
    [[c['file'], '%.7f' % c['KR_x'], '%.7f' % c['Kw_x'], ', '.join(c['matches']) or 'none (attitude P × 0.9 test flight)' if abs(c['KR_x'] - 0.00693) < 1e-5 else ', '.join(c['matches']) or 'none'] for c in cg])


# ----------------------------------------------------------------------------------------------------------- H. pre-registered prediction (REPORT_79 of the sim agent)
import subprocess  # noqa: E402
KD79 = K.S1GAP / 'experiments/desk_s1_gap/results/kd79/dry'
pre = dict(commit=subprocess.run(['git', '-C', str(K.S1GAP), 'log', '-1', '--format=%H %ad', '--date=iso', '--', 'experiments/desk_s1_gap/results/kd79/dry'], capture_output=True, text=True).stdout.strip(),
           dirty=subprocess.run(['git', '-C', str(K.S1GAP), 'status', '--short', '--', 'experiments/desk_s1_gap/results/kd79/dry'], capture_output=True, text=True).stdout.strip(),
           latest_raw_usd_folder=sorted(p.name for p in K.RAW.iterdir() if re.match(r'\d{4}-\d{2}-\d{2}$', p.name))[-1], sets={})
rows = []; rows2 = []
for s in K.CTRLS:
    pj = KD79 / s / 'round_2/preview.json'; gy = KD79 / s / 'round_2/gains.yaml'; rp = KD79 / s / 'round_1/report.json'
    for f in (pj, gy, rp):
        INPUTS.add(str(f))
    d = json.load(open(pj)); rep_ = json.load(open(rp)); per = {}; ev = {}
    for ln in d['text'].splitlines():
        m = re.match(r'\s+(A1|A8|A4|CIRCLE|FIG8)\s+new:\s*([\d.]+) cm([a-z+ ]*)\|\s*([\d.]+) cm([a-z+ ]*)best:\s*([\d.]+) cm([a-z+ ]*)\|\s*([\d.]+) cm', ln)
        if m:
            per[m.group(1)] = dict(new=(float(m.group(2)), float(m.group(4))), best=(float(m.group(6)), float(m.group(8)))); ev[m.group(1)] = (m.group(3).strip() + ' ' + m.group(5).strip()).strip()
    assert set(per) == set(K.SCEN), per
    newm = {sc: float(np.mean(per[sc]['new'])) for sc in K.SCEN}; bestm = {sc: float(np.mean(per[sc]['best'])) for sc in K.SCEN}
    real1 = R[('v21', s, 1)]
    pre['sets'][s] = dict(gains_sha256=K.sha256(gy), preview_sha256=K.sha256(pj), passed=d['passed'], mean_new=d['mean_rms_cm']['new'], mean_best=d['mean_rms_cm']['best'], per_new=newm, per_best=bestm,
                          rms_new=K.rms(list(newm.values())), rms_best=K.rms(list(bestm.values())), events=ev, voltage=rep_.get('flight_voltage_v'), real_round1=real1['rms'], real_round1_per=real1['per'], factors=rep_['theta_factors_next'])
    rows.append([K.NAME[s]] + ['%.1f / %.1f' % per[sc]['new'] + (' (%s)' % ev[sc] if ev[sc] else '') for sc in K.SCEN] + ['%.2f' % d['mean_rms_cm']['new'], '%.2f' % K.rms(list(newm.values())), '%.2f' % d['mean_rms_cm']['best'], '%+.0f %%' % (100 * (d['mean_rms_cm']['new'] / d['mean_rms_cm']['best'] - 1)), '`%s`' % K.sha256(gy)[:12]])
    rows2.append([K.NAME[s]] + ['%.1f / %.1f' % (bestm[sc], real1['per'][sc]) for sc in K.SCEN] + ['%.2f / %.2f' % (K.rms(list(bestm.values())), real1['rms'])])
rows.append(['**S4 FBL**'] + [''] * 10)
N['prereg'] = pre
tab('Pre-registered: frozen simulator for the next gain sets (to fly as round 2), written before the flights. Source commit %s' % pre['commit'],
    ['', 'A1', 'A8', 'A4', 'CIRCLE', 'FIG8', 'mean of the 5, cm', 'RMS of the 5, cm', 'round 1 set in the same simulator, mean', 'predicted change', 'gains.yaml sha256'], rows)
tab('Same desk rounds: simulator / real for the already flown round 1 set, per scenario (cm; not a prediction)', ['', 'A1', 'A8', 'A4', 'CIRCLE', 'FIG8', 'RMS of the 5'], rows2)

# =========================================================================================================== PLOTS
# 1. loop diagram
fig, ax = plt.subplots(figsize=(11.5, 4.3)); ax.axis('off'); ax.set_xlim(0, 11.5); ax.set_ylim(0, 4.3)
REAL, SIMC = '#fde9d9', '#dbe9fb'
def box(x, y, w, h, text, col, bold=None):
    ax.add_patch(plt.Rectangle((x, y), w, h, fc=col, ec='#333', lw=1.2, zorder=2))
    if bold:
        ax.text(x + w / 2, y + h - 0.22, bold, ha='center', va='top', fontsize=10, fontweight='bold', zorder=3)
    ax.text(x + w / 2, y + (h - 0.5) / 2 if bold else y + h / 2, text, ha='center', va='center', fontsize=8.4, zorder=3)
def arrow(x0, y0, x1, y1, txt=None, dy=0.12):
    ax.annotate('', xy=(x1, y1), xytext=(x0, y0), arrowprops=dict(arrowstyle='-|>', lw=1.5, color='#333'), zorder=1)
    if txt:
        ax.text((x0 + x1) / 2, (y0 + y1) / 2 + dy, txt, ha='center', va='bottom', fontsize=8.3, color='#333')
box(0.15, 2.3, 2.3, 1.7, '5 scenarios with gain set θ\nA1, A8, A4, CIRCLE, FIG8\nuSD log, 500 Hz', REAL, '1  Real flights')
box(3.0, 2.3, 2.5, 1.7, 'fit simulator to the flights\np, v, q, ω; Adam, 50 epochs\nnow: downwash + plume only', SIMC, '2  Simulator fit')
box(6.05, 2.3, 2.5, 1.7, 'tune the 10 gains in the simulator\ncost = position + attitude error\nAdam, 50 epochs, noise on', SIMC, '3  Gain tuning')
box(9.0, 2.3, 2.4, 1.7, 'each gain within ±10 %\npreview of the new set:\ncrash, tilt, floor', SIMC, '4  Step limit + preview')
box(9.1, 0.25, 2.25, 1.35, 'write gains to the drone\nread them back', REAL, '5  Flash + readback')
box(3.0, 0.25, 5.55, 1.35, 'the real cost decides: the best flown set is kept\nan oscillating set cannot become best; the next step restarts from the best set', REAL, 'Keep-best across rounds')
arrow(2.45, 3.15, 3.0, 3.15); arrow(5.5, 3.15, 6.05, 3.15); arrow(8.55, 3.15, 9.1, 3.15); arrow(10.22, 2.3, 10.22, 1.6)
arrow(9.1, 0.92, 8.55, 0.92); arrow(3.0, 0.92, 1.3, 0.92); arrow(1.3, 0.92, 1.3, 2.3, None)
ax.text(2.1, 1.02, 'next round', ha='center', va='bottom', fontsize=8.3)
arrow(1.9, 2.3, 3.6, 1.6, None)
ax.add_patch(plt.Rectangle((0.15, 0.25), 0.3, 0.22, fc=REAL, ec='#333')); ax.text(0.55, 0.36, 'real drone', va='center', fontsize=8.5)
ax.add_patch(plt.Rectangle((0.15, 0.6), 0.3, 0.22, fc=SIMC, ec='#333')); ax.text(0.55, 0.71, 'simulated', va='center', fontsize=8.5)
K.save(fig, 'loop.png')

# 2. cost per round, three versions, with CI and the noise floor band
fig, axs = plt.subplots(1, 3, figsize=(13.5, 4.2), sharey=True)
for ax, v, ttl in zip(axs, ('v1', 'v2', 'v21'), ('version 1: position cost, ±25 %', 'version 2: + attitude cost, ±25 %', 'version 2.1: ±10 %')):
    for i, s in enumerate(K.CTRLS):
        ls = sorted(k[2] for k in R if k[0] == v and k[1] == s); y = np.array([R[(v, s, l)]['rms'] for l in ls]); ci = np.array([R[(v, s, l)]['ci'] for l in ls]); xo = np.array(ls) + (i - 1.5) * 0.05
        ax.errorbar(xo, y, yerr=[y - ci[:, 0], ci[:, 1] - y], color=K.C[s], marker='o', lw=1.8, capsize=2.5, label=K.NAME[s], zorder=3)
        ax.fill_between([-0.3, 5.3], y[0] * (1 - FLOOR), y[0] * (1 + FLOOR), color=K.C[s], alpha=0.10, lw=0, zorder=1)
        b = BEST[(v, s)]; ax.plot(b + (i - 1.5) * 0.05, R[(v, s, b)]['rms'], marker='o', ms=13, mfc='none', mec=K.C[s], mew=1.6, zorder=4)
    for (vv, s, l), what in OUTCOME.items():
        if vv == v and (vv, s, l) not in R:
            ax.plot(l, 30 if s in ('S0', 'S1') else 24, marker='x', ms=11, mew=3, color=K.C[s], zorder=5)
            ax.text(l, (30 if s in ('S0', 'S1') else 24) * 1.12, what.split(' (')[0].split(' / ')[0], ha='center', fontsize=8, color=K.C[s])
    ax.set_yscale('log'); ax.set_yticks([2, 3, 5, 10, 20, 30]); ax.set_yticklabels(['2', '3', '5', '10', '20', '30']); ax.set_ylim(1.8, 42); ax.set_xlim(-0.3, 5.3)
    ax.set_xticks(range(6)); ax.set_xlabel('round'); ax.set_title(ttl, fontsize=11)
axs[0].set_ylabel('real 3-D position RMS, cm (5 flights)'); axs[2].legend(fontsize=8.5, loc='upper right')
fig.suptitle('Real cost per round. Bars = 95 %% bootstrap interval over the 5 scenarios, ring = keep-best, band = ±%.0f %% around round 0 (largest same-gain repeat difference), × = no complete round' % (100 * FLOOR), fontsize=9.5, y=1.0)
K.save(fig, 'cost_per_round.png')

# 3. paired per scenario
fig, axs = plt.subplots(2, 4, figsize=(13.5, 6.2), sharex=True)
for j, v in enumerate(('v1', 'v21')):
    for i, s in enumerate(K.CTRLS):
        ax = axs[j, i]; b = BEST[(v, s)]; last = max(k[2] for k in R if k[0] == v and k[1] == s); cmp_l = b if b else last
        r0, rb = R[(v, s, 0)], R[(v, s, cmp_l)]
        for x, sc in enumerate(K.SCEN):
            a, c = r0['per'][sc], rb['per'][sc]
            ax.fill_between([x - 0.33, x + 0.33], a * (1 - FLOOR), a * (1 + FLOOR), color='0.85', lw=0, zorder=1)
            ax.plot([x - 0.15, x + 0.15], [a, c], color=K.C[s], lw=1.8, zorder=2); ax.plot(x - 0.15, a, 'o', mfc='white', mec=K.C[s], mew=1.6, zorder=3); ax.plot(x + 0.15, c, 'o', color=K.C[s], zorder=3)
            ax.text(x, max(a, c) * 1.13, '%+.0f %%' % (100 * (c / a - 1)), ha='center', fontsize=8.5)
        ax.set_yscale('log'); ax.set_yticks([1, 2, 5, 10, 20]); ax.set_yticklabels(['1', '2', '5', '10', '20']); ax.set_ylim(1, 34); ax.set_xticks(range(5)); ax.set_xticklabels(K.SCEN, fontsize=9)
        ax.set_title('%s, %s\nround 0 → round %d%s' % (K.NAME[s], 'version 1' if v == 'v1' else 'version 2.1', cmp_l, '' if b else ' (round 0 stays best)'), fontsize=9.3)
        if i == 0:
            ax.set_ylabel('real 3-D RMS, cm')
fig.suptitle('Same scenario, round 0 (open) against keep-best (filled). Grey = ±%.0f %% around round 0: a change inside it is not measurable. One flight per point.' % (100 * FLOOR), fontsize=10, y=0.995)
fig.tight_layout(); K.save(fig, 'paired.png')

# 4. failures: tilt over time
T5 = np.load(K.OUT / 'round5_traces.npz')
fig, axs = plt.subplots(1, 3, figsize=(13.5, 3.7))
ax = axs[0]
p4 = pick('v1', 'S2', 4)['A8']; g = K.ingest(K.MAIN / p4['file'], 'A8', None); tr = g['trace']; tilt = np.degrees(np.arccos(np.clip(K._rot(tr[:, 7:11])[:, 2, 2], -1, 1)))
ax.plot(tr[:, 0], tilt, color='0.45', lw=1, label='round 4 (keep-best)')
t = T5['S2r5_A8_t']; on = T5['S2r5_A8_motor'] > 1000; t0 = t[on][0]
ax.plot(t - t0 - 3.0, T5['S2r5_A8_tilt'], color=K.C['S2'], lw=1, label='round 5 (raw file, time from motor start − 3 s)')
ax.axhline(25, color='k', ls=':', lw=1); ax.set_ylim(0, 180); ax.set_xlim(-3, 26); ax.set_title('S2, A8 swap, version 1: round 4 and round 5', fontsize=10); ax.set_xlabel('time, s'); ax.set_ylabel('tilt, °'); ax.legend(fontsize=8)
for ax, v in ((axs[1], 'v1'), (axs[2], 'v21')):
    for l, col, lab in ((1, '0.45', 'round 1'), (2, K.C['S1'], 'round 2')):
        p = pick(v, 'S1', l)['CIRCLE']; g = K.ingest(K.MAIN / p['file'], 'CIRCLE', -90.0); tr = g['trace']; tilt = np.degrees(np.arccos(np.clip(K._rot(tr[:, 7:11])[:, 2, 2], -1, 1)))
        m = (tr[:, 0] > 0) & (tr[:, 0] <= g['ref'].scenario_s); ax.plot(tr[m, 0], tilt[m], color=col, lw=1, label=lab)
    ax.axhline(25, color='k', ls=':', lw=1); ax.set_ylim(0, 70); ax.set_title('S1, CIRCLE, %s: round 1 and round 2' % ('version 1' if v == 'v1' else 'version 2.1'), fontsize=10); ax.set_xlabel('scenario time, s'); ax.legend(fontsize=8)
fig.suptitle('Tilt of the bottom drone from the uSD logs. Dotted = 25° limit of the safety preview.', fontsize=10, y=1.0)
fig.tight_layout(); K.save(fig, 'failures.png')

# 5. preview of the tuning-time simulator against the drone
fig, ax = plt.subplots(figsize=(6.3, 5.0))
for p in prev:
    if p['real'] is not None:
        bad = p['outcome'] != 'flown'
        ax.plot(p['predicted'], p['real'], marker='X' if bad else 'o', ms=11 if bad else 7, color=K.C[p['ctrl']], mec='k' if bad else K.C[p['ctrl']], zorder=3)
    elif p['outcome'] not in ('not flown',):
        ax.plot(p['predicted'], 33, marker='X', ms=11, color=K.C[p['ctrl']], mec='k', zorder=3, clip_on=False)
ax.plot([0.4, 40], [0.4, 40], 'k--', lw=1); ax.set_xscale('log'); ax.set_yscale('log'); ax.set_xlim(0.4, 40); ax.set_ylim(0.4, 40)
ax.set_xticks([0.5, 1, 2, 5, 10, 20]); ax.set_xticklabels(['0.5', '1', '2', '5', '10', '20']); ax.set_yticks([0.5, 1, 2, 5, 10, 20]); ax.set_yticklabels(['0.5', '1', '2', '5', '10', '20'])
ax.set_xlabel('preview before the flight, cm (tuning-time simulator)'); ax.set_ylabel('real 3-D RMS of that gain set, cm (mean of the 5 scenarios)')
import matplotlib.lines as ml  # noqa: E402
ax.legend(handles=[ml.Line2D([], [], marker='o', ls='', color=K.C[s], label=K.NAME[s]) for s in K.CTRLS] + [ml.Line2D([], [], marker='X', ls='', color='0.6', mec='k', ms=10, label='oscillated or flipped (top edge: no complete round)')], fontsize=8, loc='lower right')
ax.set_title('Old preview against the drone, all %d previewed sets of versions 1 to 2.1' % len([p for p in prev if p['outcome'] != 'not flown']), fontsize=10)
K.save(fig, 'preview_vs_real.png')

# 6. frozen simulator against the drone: cost per cell, oscillation measure per cell
fig, axs = plt.subplots(1, 2, figsize=(12.5, 5.0))
ax = axs[0]
for r in kd:
    ax.plot(r['real_rms'], r['sim_rms'], marker='X' if r['real_flag'] else 'o', ms=9 if r['real_flag'] else 5, color=K.C[r['ctrl']], mec='k' if r['real_flag'] else K.C[r['ctrl']], alpha=0.85)
ax.plot([1, 30], [1, 30], 'k--', lw=1); ax.plot([1, 30], [0.8, 24], 'k:', lw=0.8); ax.plot([1, 30], [1.2, 36], 'k:', lw=0.8)
ax.set_xscale('log'); ax.set_yscale('log'); ax.set_xlim(1, 30); ax.set_ylim(1, 30); ax.set_xticks([1, 2, 5, 10, 20]); ax.set_xticklabels(['1', '2', '5', '10', '20']); ax.set_yticks([1, 2, 5, 10, 20]); ax.set_yticklabels(['1', '2', '5', '10', '20'])
ax.set_xlabel('real 3-D RMS, cm (one flight)'); ax.set_ylabel('frozen simulator 3-D RMS, cm (mean of 2 seeds)'); ax.set_title('Position error per flown set and scenario (%d cells)' % len(kd), fontsize=10)
ax.legend(handles=[ml.Line2D([], [], marker='o', ls='', color=K.C[s], label=K.NAME[s]) for s in K.CTRLS] + [ml.Line2D([], [], marker='X', ls='', color='0.6', mec='k', ms=9, label='drone oscillated')], fontsize=8, loc='upper left')
ax = axs[1]
for r in osc:
    ax.plot(r['real_att'], r['sim_att'], marker='X' if r['real_flag'] else 'o', ms=9 if r['real_flag'] else 5, color=K.C[r['ctrl']], mec='k' if r['real_flag'] else K.C[r['ctrl']], alpha=0.85)
ax.plot([0.5, 40], [0.5, 40], 'k--', lw=1); ax.axvline(13.5, color='k', ls=':', lw=1); ax.axhline(13.5, color='k', ls=':', lw=1)
ax.set_xscale('log'); ax.set_yscale('log'); ax.set_xlim(0.5, 40); ax.set_ylim(0.5, 40); ax.set_xticks([1, 2, 5, 10, 20]); ax.set_xticklabels(['1', '2', '5', '10', '20']); ax.set_yticks([1, 2, 5, 10, 20]); ax.set_yticklabels(['1', '2', '5', '10', '20'])
ax.set_xlabel('real 2–6 Hz attitude, ° (one flight)'); ax.set_ylabel('frozen simulator 2–6 Hz attitude, ° (mean of 2 seeds)'); ax.set_title('Oscillation measure, S1 and S3 (%d cells). Dotted = flag level 13.5°' % len(osc), fontsize=10)
fig.tight_layout(); K.save(fig, 'sim_vs_real.png')

# 7. overlay (one small replay) + ladder
Z = np.load(K.OUT / 'replay_kd.npz'); ZM = json.load(open(K.OUT / 'replay_kd.json')); INPUTS.add(str(K.OUT / 'replay_kd.npz'))
fig, axs = plt.subplots(1, 4, figsize=(15.5, 3.9), gridspec_kw=dict(width_ratios=[1, 1, 1, 1.15]))
for ax, name, ttl in zip(axs[:3], ZM['sets'], ('calm on the drone (version 2.1 round 1)', 'oscillated (version 1 round 2)', 'oscillated (version 2.1 round 2)')):
    v, s, l = setkey(name); p = pick(v, s, l)['CIRCLE']; g = K.ingest(K.MAIN / p['file'], 'CIRCLE', -90.0); tr = g['trace']
    Rm = K._rot(tr[:, 7:11]); roll = np.degrees(np.arctan2(Rm[:, 2, 1], Rm[:, 2, 2])); m = (tr[:, 0] > 0) & (tr[:, 0] <= g['ref'].scenario_s)
    key = name.replace(' ', '_'); ts = Z[key + '_t']; ms_ = (ts > 0) & (ts <= g['ref'].scenario_s)
    ax.plot(tr[m, 0], roll[m] - roll[m].mean(), color='k', lw=0.9, label='real (uSD)'); ax.plot(ts[ms_], Z[key + '_roll'][ms_] - Z[key + '_roll'][ms_].mean(), color=K.C['S1'], lw=0.9, alpha=0.85, label='frozen simulator')
    rd_ = realdet[((v, s, l), 'CIRCLE')]
    ax.set_title('S1 CIRCLE, %s\n2–6 Hz attitude: real %.1f°, simulator %.1f°' % (ttl, rd_['det_att_deg'], ZM[name]['det_att_deg']), fontsize=9); ax.set_xlabel('scenario time, s'); ax.set_ylim(-45, 45)
    N['overlay_%s' % key] = dict(real_att=rd_['det_att_deg'], sim_att=ZM[name]['det_att_deg'], real_rate=rd_['det_rate_dps'], sim_rate=ZM[name]['det_rate_dps'])
axs[0].set_ylabel('roll (mean removed), °'); axs[0].legend(fontsize=8, loc='upper left')
ax = axs[3]
for t, vv in sorted(lsim.items()):
    ax.plot([t] * len(vv), [x['det_att_deg'] for x in vv], 'o', color=K.C['S1'], ms=5, alpha=0.8, label='frozen simulator, 3 seeds' if t == 0 else None)
ax.plot(sorted(lsim), [N['ladder_sim']['%.3f' % t]['att'] for t in sorted(lsim)], color=K.C['S1'], lw=1.3)
ax.plot([r['t_rung'] for r in lreal], [r['det_att'] for r in lreal], 'ks', ms=7, label='real flights (uSD)')
ax.axhline(13.5, color='k', ls=':', lw=1); ax.text(1.0, 14.2, 'flag level', ha='right', fontsize=8); ax.set_xlabel('ladder rung (0 = round 1, 1 = round 2 gains)'); ax.set_ylabel('2–6 Hz attitude, °'); ax.set_title('Gain ladder 30 Nov, S1 CIRCLE', fontsize=9); ax.legend(fontsize=8, loc='lower right')
fig.tight_layout(); K.save(fig, 'sim_overlay_ladder.png')

# ----------------------------------------------------------------------------------------------------------- write
N['inputs_extra'] = {str(p).replace(str(K.MAIN), 'MAIN').replace(str(K.AUDIT), 'AUDIT').replace(str(K.WT), 'WT'): K.sha256(p) for p in sorted(INPUTS)}
N['inputs_flights'] = {r['file']: r['sha256'] for r in F if r.get('sha256')}
N['inputs_raw'] = {**{'usd_raw/2026-11-30/' + r['file']: r['sha256'] for r in RAWC['ladder']}, **{'usd_raw/2026-11-21/%s/%s' % (r['folder'], r['file']): r['sha256'] for r in RAWC['round5'] if r.get('sha256')},
                   **{'usd_raw/2026-11-28/' + r['file']: r['sha256'] for r in RAWC['chirp_gains']}}
K.dump(N, 'numbers.json')
open(K.OUT / 'tables.md', 'w').write('\n'.join(T) + '\n')
print('\n'.join(T))
print('\nfloor %.1f %%; own vs stored: rms %.2e (n=%d), att %.2e (n=%d), round level %.2e; cmd-ref %.2f %%' % (100 * FLOOR, N['max_rel_diff_own_vs_stored_rms'], N['n_compared_rms'], N['max_rel_diff_own_vs_stored_att'], N['n_compared_att'], N['max_rel_diff_round_level'], 100 * N['max_rel_diff_cmd_ref']))
for k in ('kd_S0', 'kd_S1', 'kd_S2', 'kd_S3', 'kd_osc', 'kd_calm_att_ratio_median', 'kd_calm_att_ratio_S1', 'kd_calm_att_ratio_S3', 'preview_ratio_median', 'preview_n_flown', 'preview_predicted_better_n', 'preview_real_better_n', 'preview_failed_sets_passed', 'preview_failed_sets', 'n_flights_unique', 'n_flights_used', 'prereg'):
    print(k, N[k])
print({k: v for k, v in N.items() if k.startswith('keepbest')})
