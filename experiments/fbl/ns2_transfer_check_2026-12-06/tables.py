#!/usr/bin/env python3
"""Tables from ns2_check.json. usage: tables.py > tables.md"""
import json, numpy as np
D = json.load(open('ns2_check.json')); C4 = ['S0', 'S1', 'S2', 'S3']
md = lambda v: '%.2f (%.2f..%.2f)' % (np.median(v), min(v), max(v)) if len(v) else 'n/a'
rows = lambda c, s: [r for r in D.values() if r['ctrl'] == c and r['scen'] == s]
print('## Q2/Q3 NS2 prediction (logged rnn_pred_z) vs measured residual (a_imu_f - a_rpm_f, z): per controller and scenario, median (min..max) over flights (rounds)')
print('| ctrl | scen | flights | R2 raw | RMSE raw m/s2 | R2 dyn (means removed) | RMSE dyn | corr | recompute vs logged corr |'); print('|---|---|---|---|---|---|---|---|---|')
for s in ('A1', 'A8', 'A4'):
    for c in C4:
        R = [r for r in rows(c, s) if 'score' in r]
        print('| %s | %s | %d | %s | %s | %s | %s | %s | %s |' % (c, s, len(R), md([r['score']['r2'] for r in R]), md([r['score']['rmse'] for r in R]), md([r['score']['r2_dyn'] for r in R]), md([r['score']['rmse_dyn'] for r in R]), md([r['score']['corr'] for r in R]), md([r['recompute_vs_logged']['corr'] for r in R if r.get('recompute_vs_logged')])))
print('\n## Q4 downwash part (mask: top above, |dx|,|dy| < 0.2 m; minus the round\'s solo CIRCLE/FIG8 baseline), m/s2, median (min..max) over flights')
print('| ctrl | scen | measured dw residual | NS2 dw output | INDI compensation (= -res, S1/S3 only) | NS2 compensation applied (S2/S3) | total applied / needed | z error in mask cm | z error all cm |'); print('|---|---|---|---|---|---|---|---|---|')
for s in ('A1', 'A8', 'A4'):
    for c in C4:
        R = [r for r in rows(c, s) if 'dw_res' in r and np.isfinite(r['dw_res'])]
        ind = c in ('S1', 'S3'); ns = c in ('S2', 'S3')
        tot = [((r['dw_res'] if ind else 0) + (r['dw_pred'] if ns else 0)) / r['dw_res'] for r in R if abs(r['dw_res']) > 0.05]
        print('| %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (c, s, md([r['dw_res'] for r in R]), md([r['dw_pred'] for r in R]), md([-r['dw_res'] for r in R]) if ind else '-', md([-r['dw_pred'] for r in R]) if ns else '-', md(tot) if (ind or ns) else '0', md([r['z_err_mask_cm'] for r in R]), md([r['z_err_all_cm'] for r in R])))
print('\n## Q4 FBL row: z error in the downwash mask (cm, + = above the setpoint), median (min..max) over rounds')
print('| scen | FBL base | FBL rom | FBL both |'); print('|---|---|---|---|')
for s in ('A1', 'A8', 'A4'):
    print('| %s | %s |' % (s, ' | '.join(md([r['z_err_mask_cm'] for r in rows('FBL/' + v, s) if np.isfinite(r['z_err_mask_cm'])]) for v in ('base', 'rom', 'both'))))
