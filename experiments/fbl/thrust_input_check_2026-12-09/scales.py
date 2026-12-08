#!/usr/bin/env python3
"""Input C definition (fixed rule, before any training / test number is looked at): better of A/B = the one with the smaller mean |per-flight bias| (mean of a_imu_z - T/m with no drone above, t>2 s) over the A8 and A4 flights of base r0-4, rom_cd050, both_cd050_nnr01 (step1.json).
Scale s per flight (A8, A4) so that the mean of a_imu_z - s T/m is zero in the no-drone-above rows: s = 1 + mean(label_z) / mean(R22 T/m) (label linear in s). A1: mean s of the same variant/round's A8 and A4. usage: scales.py <out json>"""
import sys, json
from tcommon import *
s1 = json.load(open(Path(__file__).parent / 'step1.json')); use = [k for k in s1 if k.split('/')[0] in ('base', 'rom_cd050', 'both_cd050_nnr01') and k.split('/')[-1] in ('A8', 'A4')]
mA = float(np.mean([abs(s1[k]['lab_rpm']) for k in use])); mB = float(np.mean([abs(s1[k]['lab_cmd']) for k in use])); better = 'A' if mA <= mB else 'B'
out = dict(better=better, mean_abs_bias_A=mA, mean_abs_bias_B=mB, n_flights=len(use), scale={}, check={})
for var in ('base', 'rom_cd050', 'both_cd050_nnr01'):
    for csv in flist(var, scen=('A8', 'A4')):
        fl = load(csv); m, zone, outz = masks(fl); T = fl['thrust_rpm'] if better == 'A' else fl['thrust_cmd']
        l1 = label(fl, T)[:, 2]; s = 1 + l1[outz].mean() / (fl['R'][outz, 2, 2] * T[outz] / M).mean(); out['scale'][fl['name']] = float(s)
        out['check'][fl['name']] = float(label(fl, T, s)[:, 2][outz].mean())
for var in ('base', 'rom_cd050', 'both_cd050_nnr01'):
    for csv in flist(var, scen=('A1',)):
        n = Path(csv).parent; a = [out['scale']['%s/%s/%s' % (var, n.name, s)] for s in ('A8', 'A4')]; out['scale']['%s/%s/A1' % (var, n.name)] = float(np.mean(a))
json.dump(out, open(sys.argv[1], 'w'), indent=1); print(better, mA, mB); print({k: round(v, 4) for k, v in out['scale'].items()}); print('max |residual bias| after scaling', max(abs(v) for v in out['check'].values()))
