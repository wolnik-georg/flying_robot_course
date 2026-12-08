#!/usr/bin/env python3
"""Point 3: expected height effect of the net's z force put through the z loop of the round, against the measured mean height shift rom_cd050 -> both_cd050_nnr01.
Model: e = z - z_des;  e'' + kv e' + kp e + ki * int(e) = d(t),  d(t) = (replay thrust nn_en 1 - nn_en 0) / 0.0427 (m/s^2, the net's change of the commanded vertical acceleration, from replay_nn.py;
tilt factor ignored), law gains of the round (kp_z, kv_z, ki_z, lib: lab_fbl/<dir>/round_<r>/gains.yaml); variants: no actuator lag / first-order lag tau 0.04 s on the commanded acceleration (motor lag 34-42 ms, REPORT_ROOTCAUSE).
Measured: mean of (z - ctrltarget_z) of the bottom drone, zone = r < 0.5 m and other drone above, t > 2 s, and outside the zone, per flight.
usage: height_effect.py <replay prefix> <out json>"""
import sys, json, numpy as np, pandas as pd, yaml
from pathlib import Path
pre = sys.argv[1]; MAIN = Path.home() / 'Desktop/flying_robot_course'; LOGS = MAIN / 'experiments/logs/usd_merged/rounds_kd/FBL'; ST = MAIN / 'experiments/diffcotune/lab_fbl'
def sim(d, dt, kp, kv, ki, tau):
    e = ev = ei = a = 0.0; out = np.zeros(len(d))
    for i in range(len(d)):
        ac = -kp * e - kv * ev - ki * ei                                   # commanded acceleration from the loop (disturbance enters the plant, not the command)
        a = ac if tau == 0 else a + dt / tau * (ac - a)
        ea = a + d[i]; ev += ea * dt; e += ev * dt; ei += e * dt; out[i] = e
    return out
res = {}
for var, ldir, sdir in (('rom', 'rom_cd050', 'FBLrom_cd050'), ('both', 'both_cd050_nnr01', 'FBLboth_cd050_nnr01')):
    for r in (0, 1):
        g = yaml.safe_load(open(ST / sdir / ('round_%d' % r) / 'gains.yaml'))['robots']['cf5']['firmware_params']['ctrlFbl']
        for s in ('A1', 'A8', 'A4'):
            z = np.load('%s_%s_r%d_%s.npz' % (pre, var, r, s)); t = z['t']; dt = 0.002; d = (z['on'] - z['off']) / 0.0427; zone = z['zone']; m = t > 2
            df = pd.read_csv(LOGS / ldir / ('round_%d' % r) / ('%s.csv' % s), comment='#'); ez = (df['cf5_%s.z' % s] - df['cf5_%s.ctrltarget_z' % s]).values
            row = dict(meas_zone_mean_cm=100 * float(ez[zone].mean()) if zone.sum() > 10 else None, meas_out_mean_cm=100 * float(ez[m & ~zone].mean()), meas_zone_rms_cm=100 * float(np.sqrt((ez[zone] ** 2).mean())) if zone.sum() > 10 else None,
                       d_zone_mean=float(d[zone].mean()) if zone.sum() > 10 else None, d_out_mean=float(d[m & ~zone].mean()), n_zone=int(zone.sum()))
            for tau in (0.0, 0.04):
                e = sim(d, dt, g['kp_z'], g['kv_z'], g['ki_z'], tau); row['pred_zone_mean_cm_tau%.2f' % tau] = 100 * float(e[zone].mean()) if zone.sum() > 10 else None; row['pred_out_mean_cm_tau%.2f' % tau] = 100 * float(e[m & ~zone].mean())
                row['pred_zone_min_cm_tau%.2f' % tau] = 100 * float(e[zone].min()) if zone.sum() > 10 else None
            res['%s r%d %s' % (var, r, s)] = row; print(var, r, s, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()}), flush=True)
json.dump(res, open(sys.argv[2], 'w'), indent=1)
