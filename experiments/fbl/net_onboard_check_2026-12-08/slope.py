#!/usr/bin/env python3
"""Point 1 discriminator: regress y = logged - replay(nn_en 0) on x = replay(nn_en 1) - replay(nn_en 0) over t>2 s of one flight (with intercept). slope 1 = the net acted on board, slope 0 = it did not.
SE from 2 s block bootstrap (200 draws). usage: slope.py <replay prefix> <out json>"""
import sys, json, numpy as np
pre = sys.argv[1]; out = {}
rng = np.random.default_rng(0)
for var in ('both', 'rom'):
    for r in (0, 1):
        for s in ('A1', 'A8', 'A4'):
            z = np.load('%s_%s_r%d_%s.npz' % (pre, var, r, s)); m = z['t'] > 2
            t = z['t'][m]; x = (z['on'] - z['off'])[m]; y = (z['real'] - z['off'])[m]
            def fit(ix):
                X = np.c_[np.ones(len(ix)), x[ix]]; return np.linalg.lstsq(X, y[ix], rcond=None)[0][1]
            b = fit(np.arange(len(t))); blk = ((t - t[0]) // 2).astype(int); nb = blk.max() + 1; idx = [np.where(blk == k)[0] for k in range(nb)]
            bs = [fit(np.concatenate([idx[k] for k in rng.integers(0, nb, nb)])) for _ in range(200)]
            out['%s r%d %s' % (var, r, s)] = dict(slope=float(b), se=float(np.std(bs)), x_std=float(x.std()), x_mean=float(x.mean()))
            print('%s r%d %s slope %.2f +- %.2f  (x mean %.4f N, std %.4f N)' % (var, r, s, b, np.std(bs), x.mean(), x.std()))
json.dump(out, open(sys.argv[2], 'w'), indent=1)
