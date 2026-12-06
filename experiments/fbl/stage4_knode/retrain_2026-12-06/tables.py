#!/usr/bin/env python3
"""Tables from results.json (run_retrain.py): z residual RMSE / R2 per test set and scenario; nets as mean +- spread (min..max) over the 3 seeds; percent change against the ROM at the same C_D. usage: tables.py > tables.md"""
import json, numpy as np
R = json.load(open('results.json')); B = R['baselines']; C = R['ceiling_r_dz']; RU = R['runs']
SETS = ['base_heldout_r2', 'rom_all', 'both_all', 'base_train_r0r1']; SC = ['all', 'A1', 'A8', 'A4']
print('## Data'); print('| set | flights | seconds (pairs x 10 ms) | median r m | median dz m | label z std m/s2 |'); print('|---|---|---|---|---|---|')
for k, d in R['data'].items(): print('| %s | %d | %.1f | %.3f | %.3f | %.3f |' % (k, len(d['flights']), d['seconds'], d['r_median'], d['dz_median'], d['label_z_std']))
print('\nflown net: trained on %d S0 flights (bank_ns2train 10-16/17)' % R['flown_training_flights'])
for metric in ('rmse', 'r2'):
    print('\n## %s of the z residual (m/s2 for RMSE)' % metric.upper())
    print('| set | scen | ROM 0.55 | ROM 0.236 | ROM 0.55 + flown net | ROM C_D refit | new net A (C_D 0.55) | new net B (refit C_D) | ceiling (r, dz) |'); print('|---|---|---|---|---|---|---|---|---|')
    for s in SETS:
        for sc in SC:
            g = lambda run, key='net': [RU['%s s%d' % (run, i)][key][s][sc][metric] for i in range(3)]
            fm = lambda v: '%.3f (%.3f..%.3f)' % (np.mean(v), min(v), max(v))
            print('| %s | %s | %.3f | %.3f | %.3f | %.3f | %s | %s | %.3f |' % (s, sc, B['rom_0.55'][s][sc][metric], B['rom_0.236'][s][sc][metric], B['rom_0.55+flown_net'][s][sc][metric], RU['B_cd_refit s0']['rom_same_cd'][s][sc][metric],
                  fm(g('A_cd0.55')), fm(g('B_cd_refit')), C[s][sc][metric]))
print('\n## Percent change of the z RMSE, net vs ROM at the same C_D (mean, min..max over seeds), all scenarios')
print('| set | flown net vs ROM 0.55 | new net A vs ROM 0.55 | new net B vs ROM refit | ROM refit vs ROM 0.55 | ceiling vs ROM refit |'); print('|---|---|---|---|---|---|')
for s in SETS:
    r55 = B['rom_0.55'][s]['all']['rmse']; rf = RU['B_cd_refit s0']['rom_same_cd'][s]['all']['rmse']
    pa = [100 * (RU['A_cd0.55 s%d' % i]['net'][s]['all']['rmse'] / r55 - 1) for i in range(3)]; pb = [100 * (RU['B_cd_refit s%d' % i]['net'][s]['all']['rmse'] / rf - 1) for i in range(3)]
    print('| %s | %+.1f %% | %+.1f %% (%+.1f..%+.1f) | %+.1f %% (%+.1f..%+.1f) | %+.1f %% | %+.1f %% |' % (s, 100 * (B['rom_0.55+flown_net'][s]['all']['rmse'] / r55 - 1), np.mean(pa), min(pa), max(pa), np.mean(pb), min(pb), max(pb), 100 * (rf / r55 - 1), 100 * (C[s]['all']['rmse'] / rf - 1)))
print('\n## Runs'); print('| run | C_D | validation flight | one-step val loss change vs ROM |'); print('|---|---|---|---|')
for k, r in RU.items(): print('| %s | %.3f | %s | %+.1f %% |' % (k, r['c_d'], r['val_flight'].split('rounds_kd/FBL/')[-1], r['val_change_pct']))
