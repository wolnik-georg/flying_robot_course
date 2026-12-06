#!/usr/bin/env python3
"""Lock-in at the injected frequency: w_des_y (recorded directly) -> gyro y; and the step response. usage: rate_sines_stats.py"""
import numpy as np, glob
from scipy import signal
print('| f Hz | w_des_y amplitude rad/s | gain | phase deg | delay ms |'); print('|---|---|---|---|---|')
for f in (0.2, 0.35, 0.5, 1.0, 2.0, 5.0, 10.0):
    d = np.load('rate_sine_%s.npz' % f, allow_pickle=True); L = d['law']; C = {k: i for i, k in enumerate(d['cols'])}; t = L[:, 0]; m = (t > 2.0) & (t < 9.0)
    ncyc = np.floor(7.0 * f); m = (t > 2.0) & (t <= 2.0 + ncyc / f) if ncyc >= 1 else m
    B = np.c_[np.cos(2 * np.pi * f * t[m]), np.sin(2 * np.pi * f * t[m]), np.ones(m.sum()), t[m] - t[m].mean()]
    cu = np.linalg.lstsq(B, L[m, C['wdy']], rcond=None)[0]; cy = np.linalg.lstsq(B, np.radians(L[m, C['gy']]), rcond=None)[0]; U = cu[0] - 1j * cu[1]; Y = cy[0] - 1j * cy[1]; H = Y / U
    print('| %.2f | %.3f | %.2f | %.0f | %.0f |' % (f, abs(U), abs(H), np.degrees(np.angle(H)), -np.angle(H) / (2 * np.pi * f) * 1000))
d = np.load('rate_step_FIG8.npz', allow_pickle=True); L = d['law']; t = L[:, 0]; wd = L[:, C['wdy']]; gy = np.radians(L[:, C['gy']]); b, a = signal.butter(2, 40 / 250); gyf = signal.filtfilt(b, a, gy)
d0 = np.load('b2_FIG8_flown_s0.npz', allow_pickle=True)['law']; n = min(len(L), len(d0)); dw = wd[:n] - d0[:n, C['wdy']]; dg = gyf[:n] - signal.filtfilt(b, a, np.radians(d0[:n, C['gy']]))
for t0 in (2.0, 4.0):
    k0 = np.searchsorted(t, t0); a_ = dw[k0 + 5:k0 + 100].mean(); g_ = dg[k0 + 40:k0 + 100].mean(); half = np.flatnonzero((dg[k0:k0 + 100] - 0.5 * a_) * np.sign(a_) > 0)
    print('step at %.0f s (difference to the same seed without the step): w_des_y step %+.3f rad/s over 0.2 s, gyro reaches %+.3f (ratio %.2f), 50 %% after %s ms' % (t0, a_, g_, g_ / a_, 2 * half[0] if len(half) else 'n/a'))
