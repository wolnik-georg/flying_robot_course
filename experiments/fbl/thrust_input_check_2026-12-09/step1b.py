#!/usr/bin/env python3
"""STEP 1 (ii)/(iii): (ii) accelerometer z at rest before take-off (solo CIRCLE/FIG8 logs END on the ground after landing: z < 0.03, rpm < 1000; they start in the air): mean acc_z in g, tilt-corrected (acc magnitude and acc_z / R22).
(iii) scale vs offset: within each flight (outside-zone rows, t>2 s) fit acc_body_z = s * T/m + b (lowpassed 30 Hz as the label) for T = rpm force / command; s != 1 -> scale, b != 0 -> offset; errors-in-variables noted. Pooled over flights: per-flight (mean T, mean bias) regression across flights.
usage: step1b.py <out json>"""
import sys, json
from tcommon import *
out = {'rest': {}, 'fit': {}}
for var in ('base', 'rom_cd050', 'both_cd050_nnr01'):
    for csv in flist(var):
        fl = load(csv); df = pd.read_csv(csv, comment='#'); pb = 'cf5_%s.' % Path(csv).stem
        rp = np.c_[[df[pb + 'rpm_m%d' % i].values for i in range(1, 5)]].T
        if not fl['two']:
            m = (fl['X'][:, 2] < 0.03) & (fl['t'] > fl['t'][np.argmax(fl['X'][:, 2] > 0.5)]) & (rp.max(1) < 1000)   # after landing (the logs start in the air), motors stopped
            if m.sum() > 50:
                a = fl['acc'][m]; out['rest'][fl['name']] = dict(n=int(m.sum()), acc_z_g=float(a[:, 2].mean() / G), norm_g=float(np.linalg.norm(a, axis=1).mean() / G), acc_z_over_R22_g=float((a[:, 2] / fl['R'][m, 2, 2]).mean() / G), std_g=float(a[:, 2].std() / G))
        mk, zone, outz = masks(fl)
        if outz.sum() < 500: continue
        y = RR.lpf2p(fl['acc'][:, 2:3])[:, 0]
        for nm, T in (('rpm', fl['thrust_rpm']), ('cmd', fl['thrust_cmd'])):
            x = RR.lpf2p((T / M)[:, None])[:, 0]; A = np.c_[x[outz], np.ones(outz.sum())]; s, b = np.linalg.lstsq(A, y[outz], rcond=None)[0]
            out['fit'].setdefault(fl['name'], {})[nm] = dict(slope=float(s), offset=float(b), x_std=float(x[outz].std()), x_mean=float(x[outz].mean()), corr=float(np.corrcoef(x[outz], y[outz])[0, 1]))
json.dump(out, open(sys.argv[1], 'w'), indent=1)
print(json.dumps(out['rest'], indent=0)[:2500])
import statistics as S
for nm in ('rpm', 'cmd'):
    sl = [v[nm]['slope'] for v in out['fit'].values()]; xs = [v[nm]['x_std'] for v in out['fit'].values()]
    print(nm, 'slope median %.3f (q25 %.3f q75 %.3f) x_std median %.3f m/s2' % (np.median(sl), np.percentile(sl, 25), np.percentile(sl, 75), np.median(xs)))
