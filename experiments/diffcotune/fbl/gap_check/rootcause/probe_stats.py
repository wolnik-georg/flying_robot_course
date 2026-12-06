#!/usr/bin/env python3
"""Stats of probe npz files: stable, tracking lag (setpoint shift, no rotation), 3-D RMS, velocity-read gain vs true velocity, rate-loop low-frequency gain (w_des recorded directly vs gyro, < 2 Hz). usage: probe_stats.py <npz>..."""
import sys, numpy as np
from scipy import signal
for f in sys.argv[1:]:
    d = np.load(f, allow_pickle=True); L = d['law']; C = {k: i for i, k in enumerate(d['cols'])}; S = d['state']; t = L[:, 0]; k = min(len(L), len(S)); sc = t[-1] - 1.0
    if not bool(d['stable']) or len(L) < 1500 or not np.isfinite(S[:k]).all(): print('%-46s UNSTABLE / crashed (rows %d)' % (f, len(L))); continue
    m = np.flatnonzero((t[:k] > 2.0) & (t[:k] < t[k - 1] - 2.2)); P = S[:k, 1:3]; R = L[:k, [C['sp_x'], C['sp_y']]]
    best = min(range(0, 250), key=lambda j: np.mean(np.sum((P[m] - R[m - j]) ** 2, 1))); e = S[:k, 1:4][m] - L[:k, [C['sp_x'], C['sp_y'], C['sp_z']]][m]
    V = L[:k, [C['vx'], C['vy']]][m]; Vt = S[:k, 4:6][m]; vg = float(V.ravel() @ Vt.ravel() / (Vt.ravel() @ Vt.ravel()))
    b, a = signal.butter(2, 2 / 250); u = signal.filtfilt(b, a, L[:k, C['wdy']])[m]; y = signal.filtfilt(b, a, np.radians(L[:k, C['gy']]))[m]
    print('%-46s lag %3d ms | 3-D RMS %5.2f cm | v_read gain %.3f | rate loop < 2 Hz gain %.2f corr %.2f' % (f, 2 * best, 100 * np.sqrt(np.mean(np.sum(e ** 2, 1))), vg, u @ y / (u @ u), np.corrcoef(u, y)[0, 1]))
