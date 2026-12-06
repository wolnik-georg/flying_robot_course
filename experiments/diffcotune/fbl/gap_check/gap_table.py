#!/usr/bin/env python3
"""Tables of gap_<group>.json (gap_replay.py): real vs sim (mean of 3 seeds) per group and scenario. usage: gap_table.py > gap_tables.txt"""
import json, numpy as np
G = ['FBLbase', 'FBLrom', 'FBLboth', 'S1', 'S3']; S = ['A1', 'A8', 'A4', 'CIRCLE', 'FIG8']
m = lambda L, k: float(np.nanmean([x[k] for x in L]))
D = {g: json.load(open('gap_%s.json' % g)) for g in G}
def tab(title, cols):
    print('\n## ' + title); print('| group | scen | ' + ' | '.join(c[0] for c in cols) + ' |'); print('|' + '---|' * (2 + len(cols)))
    for g in G:
        for s in S:
            f = D[g]['flights'][s]; print('| %s | %s | ' % (g, s) + ' | '.join(c[1](f) for c in cols) + ' |')
r = lambda k: (lambda f: '%.2f' % f['real'][k]); sm = lambda k: (lambda f: '%.2f' % m(f['sim'], k)); sf = lambda k: (lambda f: '%.2f' % m(f['sim_fit'], k))
ratio = lambda k: (lambda f: '%+.0f %%' % (100 * (m(f['sim'], k) / f['real'][k] - 1)))
tab('Q1 position / attitude / z: real vs frozen KD sim (psi 0, flown voltage) vs sim at the round\'s fitted beta (preview plant)',
    [('3-D real cm', r('pos')), ('3-D sim', sm('pos')), ('sim/real', ratio('pos')), ('3-D sim fit-beta', sf('pos')), ('z real', r('z')), ('z sim', sm('z')), ('att real deg', r('att')), ('att sim', sm('att'))])
tab('Q3 hover part vs moving part (|ref v| < 0.02 m/s = hover)',
    [('hover frac', lambda f: '%.2f' % f['real']['frac_hover']), ('hover real', r('pos_hover')), ('hover sim', sm('pos_hover')), ('move real', r('pos_move')), ('move sim', sm('pos_move')),
     ('att hover r/s', lambda f: '%.2f / %.2f' % (f['real']['att_hover'], m(f['sim'], 'att_hover'))), ('att move r/s', lambda f: '%.2f / %.2f' % (f['real']['att_move'], m(f['sim'], 'att_move')))])
tab('Q2b controller outputs (window 2 s .. end; real = logged omar_thrust_si / omar_tau_x,y, sim = frsim control output) and body rates',
    [('thrust mean r/s N', lambda f: '%.3f / %.3f' % (f['real']['thrust_mean'], m(f['sim'], 'thrust_mean'))), ('thrust std r/s', lambda f: '%.4f / %.4f' % (f['real']['thrust_std'], m(f['sim'], 'thrust_std'))),
     ('tau_x std r/s mNm', lambda f: '%.2f / %.2f' % (f['real']['tau_x_std'], m(f['sim'], 'tau_x_std'))), ('tau_y std r/s', lambda f: '%.2f / %.2f' % (f['real']['tau_y_std'], m(f['sim'], 'tau_y_std'))),
     ('gyro xy rms r/s deg/s', lambda f: '%.1f / %.1f' % (f['real']['gyro_xy'], m(f['sim'], 'gyro_xy'))), ('vbat', lambda f: '%.2f' % f['real']['vbat'])])
print('\n## 1-s binned 3-D error, CIRCLE (cm): real / sim seed 0')
for g in G:
    f = D[g]['flights']['CIRCLE']; b = f['real']['bins']; c = f['sim'][0]['bins']
    print('%-8s' % g, ' '.join('%s:%.1f/%.1f' % (k, b[k], c.get(k, float('nan'))) for k in sorted(b, key=int)))
