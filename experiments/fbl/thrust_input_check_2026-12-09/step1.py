#!/usr/bin/env python3
"""STEP 1 (no training): per flight, windows with no drone above (t > 2 s, z > 0.15): mean of (a_imu_z - T/m) for T = rotor-speed force (rpm) and T = commanded thrust (omar_thrust_si). world-z label and body-z version; flight voltage.
Also: ground rows before take-off (acc_z at rest) where the log has them; thrust-level dependence (regression of acc_z g on T/m over all outside rows of a flight and across flights).
usage: step1.py <out json>"""
import sys, json
from tcommon import *
out = {}; rows = []
for var in ('base', 'rom_cd050', 'both_cd050_nnr01', 'rom', 'both'):
    for csv in flist(var):
        fl = load(csv); m, zone, outz = masks(fl)
        if outz.sum() < 200: continue
        lr, lc = label(fl, fl['thrust_rpm'])[:, 2], label(fl, fl['thrust_cmd'])[:, 2]
        g = fl['acc'][:, 2]
        r = dict(name=fl['name'], n_out=int(outz.sum()), vbat=float(fl['vbat'][outz].mean()), T_rpm=float(fl['thrust_rpm'][outz].mean()), T_cmd=float(fl['thrust_cmd'][outz].mean()),
                 lab_rpm=float(lr[outz].mean()), lab_cmd=float(lc[outz].mean()), body_rpm=float(body_z(fl, fl['thrust_rpm'])[outz].mean()), body_cmd=float(body_z(fl, fl['thrust_cmd'])[outz].mean()),
                 acc_z_g=float(g[outz].mean() / G), tilt_cos=float(fl['R'][outz, 2, 2].mean()), min_z=float(fl['X'][:, 2].min()), t0=float(fl['t'][0]))
        out[fl['name']] = r; print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}), flush=True)
json.dump(out, open(sys.argv[1], 'w'), indent=1)
