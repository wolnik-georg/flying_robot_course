#!/usr/bin/env python3
"""Stage F2k: per-round check of the regression run. Usage: round_diff.py <C> <k>. Compares round k of results/loop_<C>_ours_rs_regressF2.json (the run being tested) with round k of the reference results/loop_<C>_ours_strict.json,
with the same fields as compare_rsF2.py: phi, psi, psi_after_fit, real cost, real used cost, per attempt cost, tune J_best, eligibility, R3 scenarios, attempts per flight, restart flags. Prints 'round k diff 0.0' (exit 0) or 'HOLD round k: ...' (exit 1)."""
import json, sys
from pathlib import Path
import numpy as np
R = Path(__file__).resolve().parents[1] / 'stage8' / 'results'; C = sys.argv[1]; k = int(sys.argv[2])
old = json.load(open(R / ('loop_%s_ours_strict.json' % C)))['rounds']; new = json.load(open(R / ('loop_%s_ours_rs_regressF2.json' % C)))['rounds']
if len(new) <= k or len(old) <= k: print('HOLD round %d: round missing (ref %d rounds, new %d rounds)' % (k, len(old), len(new))); sys.exit(1)
a, b = old[k], new[k]; d = {}
def mx(x, y): return float(np.abs(np.asarray(x, float) - np.asarray(y, float)).max()) if len(np.atleast_1d(x)) else 0.0
for key in ('phi', 'psi', 'psi_after_fit'): d[key] = mx(a[key], b[key])
d['real_cost'] = abs(a['real']['cost'] - b['real']['cost'])
d['real_used_cost'] = abs((a['real_used'] or {'cost': 0})['cost'] - (b['real_used'] or {'cost': 0})['cost'])
d['attempt_costs'] = max([abs(x['cost'] - y['cost']) for fa, fb in zip(a['flights'], b['flights']) for x, y in zip(fa['attempts'], fb['attempts'])] or [0.0])
d['tune_J_best'] = abs(a['tune']['J_best'] - b['tune']['J_best']) if 'tune' in a and 'tune' in b else 0.0
st = dict(eligible=a['eligible'] == b['eligible'], r3=a['r3_scenarios'] == b['r3_scenarios'], attempts=[len(f['attempts']) for f in a['flights']] == [len(f['attempts']) for f in b['flights']], no_rs_action=not b.get('restart_from_best'), tune_present=('tune' in a) == ('tune' in b))
ok = all(v == 0.0 for v in d.values()) and all(st.values())
print(('round %d diff 0.0 (max abs over %s)' % (k, ', '.join(d))) if ok else 'HOLD round %d: diff %s structure %s' % (k, d, st)); sys.exit(0 if ok else 1)
