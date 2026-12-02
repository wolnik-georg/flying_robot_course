#!/usr/bin/env python3
"""AUDIT 2026-12-02: restricted fit (production) against the full fit (ablation, desk only, never flown) of the same round on the same flights.
usage: audit_ablation_compare.py <production state dir> <ablation state dir> <round>   -> prints the table and writes <ablation state dir>/round_<k>/ABLATION_COMPARE.md"""
import json, sys
from pathlib import Path
import numpy as np
prod, abl, k = Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3])
P = json.load(open(prod / ('round_%d' % k) / 'report.json')); A = json.load(open(abl / ('round_%d' % k) / 'report.json'))
assert P['controller'] == A['controller'] and P['round'] == A['round'], 'different controller or round'
assert np.allclose(P['phi'], A['phi']) and [f['file'] for f in P['flights']] == [f['file'] for f in A['flights']], 'not the same gains or flights'
assert P.get('fit_downwash_only') and not A.get('fit_downwash_only'), 'production must be the restricted fit, the ablation the full fit'
names = ['thrust gain', 'motor lag', 'downwash', 'plume', 'rpm delay'][:len(P['psi_after_fit'])]
L = ['# Ablation: restricted fit against full fit, %s round %d (same flights, same start state; the full-fit gains are NEVER flown)' % (P['controller'], k), '',
     'Real cost of the flown set: %.2f cm.' % P['real']['rms3d_cm'], '', '| fitted factor | restricted | full fit |', '|---|---|---|']
L += ['| %s | %.3f | %.3f |' % (n, np.exp(p), np.exp(a)) for n, p, a in zip(names, P['psi_after_fit'], A['psi_after_fit'])]
L += ['| fit cost start -> end | %.3f -> %.3f | %.3f -> %.3f |' % (P['fit']['J0'], P['fit']['J_best'], A['fit']['J0'], A['fit']['J_best']), '', '| gain | step restricted | step full fit | difference |', '|---|---|---|---|']
L += ['| %s | x%.4f | x%.4f | %+.4f |' % (g, P['theta_factors_next'][g], A['theta_factors_next'][g], A['theta_factors_next'][g] - P['theta_factors_next'][g]) for g in P['theta_factors_next']]
L += ['', '| check in frsim (preview, 2 seeds, each with its own fitted values) | restricted | full fit |', '|---|---|---|',
      '| verdict | %s | %s |' % (P['preview']['verdict'], A['preview']['verdict']),
      '| predicted mean 3-D RMS, new set [cm] | %.2f | %.2f |' % (P['preview']['mean_rms_cm']['new'], A['preview']['mean_rms_cm']['new']),
      '| predicted mean 3-D RMS, best flown set [cm] | %.2f | %.2f |' % (P['preview']['mean_rms_cm']['best'], A['preview']['mean_rms_cm']['best'])]
txt = '\n'.join(L) + '\n'; print(txt); (abl / ('round_%d' % k) / 'ABLATION_COMPARE.md').write_text(txt)
