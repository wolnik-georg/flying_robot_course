import json, numpy as np
r = json.load(open('step3.json')); he = json.load(open('../net_onboard_check_2026-12-08/height_effect.json'))
print('FIT'); 
for k in 'ABC':
    f = r[k]['fit']; print(k, 'cd_train', f['cd_refit'], 'all15', f['cd_all15'], 'lofo', sorted(set(f['cd_lofo'].values())), 'pick', f['pick_seed'], 'val net', min(v['val_loss'] for v in f['runs'].values()), 'val rom', f['val_loss_rom'])
    L = f['cd_train_losses']; print('   losses train: ', {c: '%.3e' % L[c] for c in ('0.4', '0.425', '0.45', '0.475', '0.5', '0.525', '0.55', '0.575', '0.6') if c in L})
print('\nSCORE (common label; mean err = pred - label, m/s2)')
for sname in ('base_test_r34', 'rom_all', 'both_all'):
    for scn in ('A1', 'A8', 'A4'):
        row = []
        for k in 'ABC':
            d = r[k]['score'][sname][scn]; row.append('%s: ROM %.3f/%+.3f  ROM+net %.3f/%+.3f  net zone %+.3f out %s' % (k, d['rmse_rom'], d['mean_err_rom'], d['rmse_romnet'], d['mean_err_romnet'], d['net_zone'], ('%+.3f' % d['net_out']) if d['net_out'] is not None else '-'))
        print(sname, scn, 'n', r['A']['score'][sname][scn]['n_zone'], '| label zone %+.3f out %s' % (r['A']['score'][sname][scn]['label_zone'], r['A']['score'][sname][scn]['label_out']), '\n   ', '\n    '.join(row))
print('\nHEIGHT (cm)')
for key in r['A']['height']:
    if key.startswith('both'):
        var, rd, scn = key.split('/'); rk = 'rom_cd050/%s/%s' % (rd, scn); m = he['both r%s %s' % (rd[-1], scn)]['meas_zone_mean_cm'] - he['rom r%s %s' % (rd[-1], scn)]['meas_zone_mean_cm']
        print(key, 'measured shift %+.2f' % m, ' | '.join('%s net+cd %+.2f (net only %+.2f, cd only %+.2f)' % (k, r[k]['height'][key]['pred_net_and_cd_cm'], r[k]['height'][key]['pred_net_only_cm'], r[k]['height'][key]['pred_cd_only_cm']) for k in 'ABC'))
print('\nROM-alone predicted mean zone height error of rom_cd050 flights per C_D (measured + cd-only response)')
for key in r['A']['height']:
    if key.startswith('rom'):
        print(key, 'measured %+.2f' % r['A']['height'][key]['meas_mean_cm'], ' | '.join('%s cd %.3f: %+.2f' % (k, r[k]['cd'], r[k]['height'][key]['meas_mean_cm'] + r[k]['height'][key]['pred_cd_only_cm']) for k in 'ABC'))
