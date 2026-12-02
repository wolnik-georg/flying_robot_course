#!/usr/bin/env python3
"""Check of the air (rotor) drag value of the frozen simulator, lin_drag_s = 0.45 1/s, from the real flights (method of REPORT_31 CA(b), recomputed here):
in flight the thrust has no body x / y component, so the accelerometer x / y reading is the horizontal drag per mass: a_body = -k v_body + b.
Regression of the logged accelerometer x / y (g -> m/s2, 30 Hz low-pass as in the firmware) on the body-frame velocity (estimator velocity rotated with est_q).
Flights: S0 / S2 rounds 1-3 of the first tuning series, A4 / A8 / CIRCLE / FIG8 (the flights REPORT_31 used), then all controllers / rounds as a second set. Prints k per axis with a bootstrap interval over flights."""
import json, sys
import numpy as np
import pandas as pd
from scipy.signal import butter, sosfiltfilt
import common as K

SOS = butter(2, 30, 'low', fs=500, output='sos')
def one(path, sc):
    df = pd.read_csv(path, comment='#'); p = 'cf5_%s.' % sc; t = df['t'].values
    need = [p + c for c in ('acc_x', 'acc_y', 'vx', 'vy', 'vz', 'est_qx', 'est_qy', 'est_qz', 'est_qw')]
    if any(c not in df.columns for c in need): return None
    m = (t > 2) & (t <= t[-1] - 0.5) & np.all(np.isfinite(df[need].values), 1)
    q = df[[p + 'est_q' + k for k in 'xyzw']].values[m]; R = K._rot(q); v = df[[p + 'vx', p + 'vy', p + 'vz']].values[m]; vb = np.einsum('nji,nj->ni', R, v)
    a = 9.81 * np.stack([sosfiltfilt(SOS, df[p + 'acc_x'].values[m]), sosfiltfilt(SOS, df[p + 'acc_y'].values[m])], 1)
    return vb[:, :2], a
def fit(F):
    out = []
    for ax in (0, 1):
        v = np.concatenate([f[0][:, ax] - f[0][:, ax].mean() for f in F]); a = np.concatenate([f[1][:, ax] - f[1][:, ax].mean() for f in F])
        k = -float((v * a).sum() / (v * v).sum()); r2 = float(np.corrcoef(v, a)[0, 1] ** 2); out.append((k, r2))
    return out
def boot(F, n=2000):
    rng = np.random.default_rng(K.SEED); ks = []
    for _ in range(n):
        idx = rng.integers(0, len(F), len(F)); r = fit([F[i] for i in idx]); ks.append([r[0][0], r[1][0]])
    return np.percentile(np.array(ks), [2.5, 97.5], axis=0)
res = {}
for name, sel in (('S0 / S2 rounds 1-3 (as REPORT_31)', lambda r: r['version'] == 'v1' and r['ctrl'] in ('S0', 'S2') and r['round'] in (1, 2, 3)), ('all four controllers, all calm flights', lambda r: True)):
    Fl = json.load(open(K.OUT / 'flights.json')); seen = set(); F = []
    for r in Fl:
        if r.get('scenario') in ('A4', 'A8', 'CIRCLE', 'FIG8') and r.get('usable') and not r['crashed'] and r['file'] not in seen and r['tilt_max_deg'] < 35 and sel(r):
            seen.add(r['file']); d = one(K.MAIN / r['file'], r['scenario'])
            if d is not None: F.append(d)
    f = fit(F); ci = boot(F)
    res[name] = dict(n_flights=len(F), kx=f[0][0], ky=f[1][0], r2x=f[0][1], r2y=f[1][1], ci_x=ci[:, 0].tolist(), ci_y=ci[:, 1].tolist())
    print('%s: n = %d flights; k_x = %.3f [%.3f, %.3f] 1/s (R2 %.2f), k_y = %.3f [%.3f, %.3f] 1/s (R2 %.2f)' % (name, len(F), f[0][0], ci[0, 0], ci[1, 0], f[0][1], f[1][0], ci[0, 1], ci[1, 1], f[1][1]))
K.dump(res, 'drag_check.json')
