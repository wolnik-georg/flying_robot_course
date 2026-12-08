"""Shared loader of the thrust-input check (2026-12-09): per flight arrays of the bottom drone (cf5) incl. both thrust inputs; label for any thrust series.
Label = world z of R (acc g - T/m e3), m 0.0427, 2-pole 30 Hz lowpass at 500 Hz (retrain_2026-12-06/run_retrain.py::load, same code path), body-z version = acc_z g - T/m (no rotation)."""
import sys, json, glob
from pathlib import Path
import numpy as np, pandas as pd
sys.dont_write_bytecode = True
K = Path.home() / 'Desktop/flying_robot_course_fbl/experiments/fbl/stage4_knode'
sys.path.insert(0, str(K)); sys.path.insert(0, str(K.parent)); sys.path.insert(0, str(K / 'retrain_2026-12-06'))
import real_data as RDA  # noqa
import run_retrain as RR  # noqa
from scipy.spatial.transform import Rotation
G = 9.81; M = 0.0427; LOGS = RR.LOGS


def load(csv):
    csv = str(csv); df = pd.read_csv(csv, comment='#'); pb = sorted({c.split('.')[0] for c in df.columns if c.startswith('cf5_')})[0]
    two = any(c.startswith('cf_second_') for c in df.columns)
    if two: fl = RDA.load_flight(csv)
    else:
        b = df[[c for c in df.columns if c.startswith(pb + '.')]].rename(columns=lambda c: c.split('.', 1)[1])
        rp = np.c_[[b['rpm_m%d' % i].values for i in range(1, 5)]].T.astype(float); bad = rp > 30000
        for k in range(4):
            if bad[:, k].any(): rp[bad[:, k], k] = np.interp(np.flatnonzero(bad[:, k]), np.flatnonzero(~bad[:, k]), rp[~bad[:, k], k])
        f = (RDA.K_RPM2FORCE * (rp * 2 * np.pi / 60) ** 2).sum(1)
        X = np.c_[b.x, b.y, b.z, b.vx, b.vy, b.vz, b.est_qx, b.est_qy, b.est_qz, b.est_qw, np.deg2rad(b[['gyro_x', 'gyro_y', 'gyro_z']].values)]
        fl = dict(t=df.t.values, X=X, XT=None, thrust_cmd=b.omar_thrust_si.values, thrust_rpm=f, vbat=b.vbat.values)
    b = df[[c for c in df.columns if c.startswith(pb + '.')]].rename(columns=lambda c: c.split('.', 1)[1])
    fl['acc'] = b[['acc_x', 'acc_y', 'acc_z']].values * G; fl['name'] = '%s/%s/%s' % (Path(csv).parent.parent.name, Path(csv).parent.name, Path(csv).stem); fl['two'] = two
    fl['tgt_z'] = b['ctrltarget_z'].values
    q = fl['X'][:, 6:10]; fl['R'] = Rotation.from_quat(q / np.linalg.norm(q, axis=1, keepdims=True)).as_matrix()
    return fl


def label(fl, T, scale=1.0):
    sf = fl['acc'].copy(); sf[:, 2] -= scale * T / M
    return RR.lpf2p(np.einsum('nij,nj->ni', fl['R'], sf))


def body_z(fl, T, scale=1.0): return fl['acc'][:, 2] - scale * T / M


def masks(fl):
    """t > 2 s, z > 0.15; zone = r < 0.5 and other drone above; outside = rest (solo: all outside)."""
    t, X = fl['t'], fl['X']; m = (t > 2.0) & (X[:, 2] > 0.15)
    if not fl['two']: return m, np.zeros_like(m), m
    XT = fl['XT']; r = np.hypot(X[:, 0] - XT[:, 0], X[:, 1] - XT[:, 1]); zone = m & (r < 0.5) & (XT[:, 2] > X[:, 2]); return m, zone, m & ~zone


def flist(var, rounds=None, scen=('A1', 'A8', 'A4', 'CIRCLE', 'FIG8')):
    out = []
    for rd in sorted(glob.glob(str(LOGS / var / 'round_*'))):
        if rounds is not None and int(rd.split('_')[-1]) not in rounds: continue
        for f in json.load(open(Path(rd) / 'flights.json')):
            if f['role'] == 'tuning' and f['scenario'] in scen: out.append(str(Path(rd) / f['file']))
    return out


def thrust_series(fl, inp, sc):
    """inp: A = rotor-speed force, B = commanded thrust (raw), C = better-of-A/B (sc['better']) x per-flight scale sc['scale'][name]."""
    if inp == 'A': return fl['thrust_rpm']
    if inp == 'B': return fl['thrust_cmd']
    return (fl['thrust_rpm'] if sc['better'] == 'A' else fl['thrust_cmd']) * sc['scale'][fl['name']]


def common_label(fl, sc):
    """bias-corrected label = label of input C (world z)."""
    return label(fl, thrust_series(fl, 'C', sc))[:, 2]


def prep(csv, inp, sc, stride=5):
    """stride-5 pairs of one two-drone flight, ALL rows with z > 0.15 (zone flag separate): y0 (thrust input = inp), target, label (common), t, r, dz, zone (= r < 0.5 & other above: the training/make_pairs rule)."""
    fl = load(csv); lab = common_label(fl, sc); f2 = dict(fl); f2['thrust_rpm'] = thrust_series(fl, inp, sc); f2['label'] = np.c_[lab, lab, lab]; f2['nn'] = np.zeros((len(lab), 3))
    P = RDA.make_pairs(f2, stride=stride, thrust='rpm', max_r=1e9, require_above=False, z_min=0.15)
    n = len(fl['t']); i = np.arange(0, n - stride, stride); X, XT = fl['X'], fl['XT']; r_all = np.hypot(X[i, 0] - XT[i, 0], X[i, 1] - XT[i, 1]); keep = (X[i, 2] > 0.15) & (r_all >= 2e-3)
    return dict(y0=P['y0'], target=P['target'], dt=P['dt'], lab=P['label'][:, 2], t=fl['t'][i][keep], r=P['r'], dz=P['dz'], zone=(P['r'] < 0.5) & (P['dz'] > 0), name=fl['name'], scen=Path(csv).stem, fl=fl)
