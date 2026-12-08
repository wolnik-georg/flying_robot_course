#!/usr/bin/env python3
"""Desk check 2026-12-08, points 2 and 3 (read-only on lab logs). Per flight, t > 2 s, z > 0.15 m, stride 5 (10 ms) pairs as the retrain (run_retrain.py / real_data.make_pairs rules):
 label z = firmware definition a_imu - a_rpm (world z; acc g - deck-rpm force / 0.0427, rotated, 2-pole 30 Hz lowpass), as retrain_2026-12-06/run_retrain.py::load (not logged under FBL).
 ROM z = residual_pred of the authors' ODE with zeroed nets at C_D 0.50; NET z = (ROM + flown net refit s3) - ROM.  Two-drone flights: zone = r < 0.5 m and other drone above; outside = the rest. Solo flights: no neighbour (firmware: no residual), label only.
usage: net_offset.py <out json>"""
import sys, json, glob
from pathlib import Path
import numpy as np, pandas as pd, torch
sys.dont_write_bytecode = True
K = Path.home() / 'Desktop/flying_robot_course_fbl/experiments/fbl/stage4_knode'; sys.path.insert(0, str(K)); sys.path.insert(0, str(K.parent)); sys.path.insert(0, str(K / 'retrain_2026-12-06'))
from common.vehicle import OUR  # noqa
from knode_train import setup_ode  # noqa
import real_data as RDA, real_experiments as RE  # noqa
import run_retrain as RR  # noqa
from scipy.spatial.transform import Rotation
torch.set_num_threads(2)
LOGS = RR.LOGS; NET = K / 'refit_2026-12-06/knode_fblbase_r01_cd0.500_s3.pth'; G = 9.81; CD = 0.50
b0, ode0 = setup_ode(CD, vehicle=OUR); RR.zero_nets(ode0)
b1, ode1 = setup_ode(CD, vehicle=OUR, train_torque_net=False, hidden_f=4); ode1.load_state_dict(torch.load(NET, map_location='cpu', weights_only=False)['state_dict'])


def solo_label(csv):
    df = pd.read_csv(csv, comment='#'); pb = sorted({c.split('.')[0] for c in df.columns if c.startswith('cf5_')})[0]; b = df[[c for c in df.columns if c.startswith(pb + '.')]].rename(columns=lambda c: c.split('.', 1)[1])
    rp = np.c_[[b['rpm_m%d' % i].values for i in range(1, 5)]].T.astype(float); bad = rp > 30000
    for k in range(4):
        if bad[:, k].any(): rp[bad[:, k], k] = np.interp(np.flatnonzero(bad[:, k]), np.flatnonzero(~bad[:, k]), rp[~bad[:, k], k])
    f = (RDA.K_RPM2FORCE * (rp * 2 * np.pi / 60) ** 2).sum(1); q = np.c_[b.est_qx, b.est_qy, b.est_qz, b.est_qw]
    Rm = Rotation.from_quat(q / np.linalg.norm(q, axis=1, keepdims=True)).as_matrix(); sf = b[['acc_x', 'acc_y', 'acc_z']].values * G; sf[:, 2] -= f / 0.0427
    return df.t.values, RR.lpf2p(np.einsum('nij,nj->ni', Rm, sf))[:, 2], b.z.values


def stats(x): return dict(n=int(len(x)), mean=float(np.mean(x)), std=float(np.std(x))) if len(x) else None


out = {}
for var in ('base', 'rom', 'both', 'rom_cd050', 'both_cd050_nnr01'):
    for rd in sorted(glob.glob(str(LOGS / var / 'round_*'))):
        for f in json.load(open(Path(rd) / 'flights.json')):
            if f['role'] != 'tuning': continue
            s = f['scenario']; csv = str(Path(rd) / f['file']); key = '%s/%s/%s' % (var, Path(rd).name, s)
            try:
                if s in ('A1', 'A8', 'A4'):
                    fl = RR.load(csv); P = RDA.make_pairs(fl, stride=5, thrust='rpm', max_r=1e9, require_above=False, z_min=0.15)
                    if not len(P['y0']): continue
                    i = np.arange(0, len(fl['t']) - 5, 5); X, XT = fl['X'], fl['XT']; r_all = np.hypot(X[i, 0] - XT[i, 0], X[i, 1] - XT[i, 1]); keep = (X[i, 2] > 0.15) & (r_all >= 2e-3)
                    tt = fl['t'][i][keep]; y0 = torch.tensor(P['y0']).unsqueeze(1); rom = RE.residual_pred(b0, ode0, y0, CD)[:, 2]; full = RE.residual_pred(b1, ode1, y0, CD)[:, 2]; net = full - rom
                    r, dz, lab = P['r'], P['dz'], P['label'][:, 2]; m = tt > 2.0; zone = m & (r < 0.5) & (dz > 0); outz = m & ~zone
                    out[key] = dict(zone=dict(label=stats(lab[zone]), rom=stats(rom[zone]), net=stats(net[zone]), rom_minus_label=stats(rom[zone] - lab[zone]), romnet_minus_label=stats(rom[zone] + net[zone] - lab[zone])),
                                    outside=dict(label=stats(lab[outz]), rom=stats(rom[outz]), net=stats(net[outz]), rom_minus_label=stats(rom[outz] - lab[outz]), romnet_minus_label=stats(rom[outz] + net[outz] - lab[outz])))
                else:
                    t, lab, z = solo_label(csv); m = (t > 2.0) & (z > 0.15); out[key] = dict(solo=dict(label=stats(lab[m])))
                print(key, json.dumps(out[key])[:400], flush=True)
            except Exception as e: print(key, 'ERR', repr(e), flush=True)
json.dump(out, open(sys.argv[1], 'w'), indent=1)
