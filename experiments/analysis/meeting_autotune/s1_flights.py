#!/usr/bin/env python3
"""Step 1: the flight table. Every merged uSD flight of every tuning round (v1, v2, v2.1), cost recomputed (common.own_cost) and compared with the
value round.py stored in report.json. Also the unused same-gain attempts in the round folders (noise floor). Writes out/flights.json."""
import json

import numpy as np

import common as K


def stored(version, s, l):
    f = K.VERSIONS[version]['state'](s) / ('round_%d' % l) / 'report.json'
    if not f.exists():
        return None
    d = json.load(open(f))
    return d


def main():
    rows = []; seen = set()
    for version in K.VERSIONS:
        for s in K.CTRLS:
            for l in range(0, 8):
                fo = K.log_folder(version, s, l)
                if not (fo / 'flights.json').exists():
                    continue
                man = json.load(open(fo / 'flights.json'))
                rep = stored(version, s, l)
                st = {f['file']: f for f in (rep or {}).get('flights', [])}
                for m in man:
                    p = fo / m['file']
                    g = K.ingest(p, m['scenario'], m.get('rotate_deg'), m.get('lag_s'))
                    if 'trace' not in g:
                        rows.append(dict(version=version, ctrl=s, round=l, scenario=m['scenario'], file=str(p.relative_to(K.MAIN)), usable=False)); continue
                    o = K.own_cost(g['trace'], g['ref'])
                    sf = st.get(m['file'], {})
                    r = dict(version=version, ctrl=s, round=l, scenario=m['scenario'], attempt=m['attempt'], file=str(p.relative_to(K.MAIN)),
                             sha256=K.sha256(p), gate_ok=bool(g['gate']['ok']), crashed=bool(g['flags']['crashed']), floor=bool(g['flags']['floor']),
                             usable=bool(g.get('usable')), ref_mismatch_mm=1000 * g['reference_check']['max_abs_scored_after_offset_and_lag_m'],
                             lag_s=g['frame']['lag_s'], quat_source=g['trace_source'], pipe_rms3d_cm=g['rms3d_cm'], pipe_att=g.get('att_cost'),
                             stored_rms3d_cm=sf.get('rms3d_cm'), stored_att=sf.get('att_cost'), stored_used=sf.get('used'), **o)
                    c = g['flight'].cols[g['flight'].bottom]
                    tt = g['flight'].t; mm = (tt > 2.0) & (tt <= g['ref'].scenario_s)
                    for k in ('vbat', 'pm_vbat', 'battery_v'):
                        if k in c:
                            r['vbat_mean'] = float(np.nanmean(c[k][mm])); r['vbat_min'] = float(np.nanmin(c[k][mm])); break
                    if (version, l) != ('v1', 0) and l == 0:
                        r['dup_of_v1_round0'] = True
                    rows.append(r)
                    print('%-4s %s r%d %-6s att%d  own %.3f cm  stored %s  pipe %.3f  cmd-ref %.3f  att %.4f (stored %s) tilt %.0f %s' % (
                        version, s, l, m['scenario'], m['attempt'], o['rms3d_cm'], ('%.3f' % sf['rms3d_cm']) if sf.get('rms3d_cm') else 'n/a', g['rms3d_cm'],
                        o['rms3d_cmd_cm'], o['att'], ('%.4f' % sf['att_cost']) if sf.get('att_cost') is not None else 'n/a', o['tilt_max_deg'],
                        '' if r['usable'] and not r['crashed'] and not r['floor'] else 'NOT USABLE'), flush=True)
    K.dump(rows, 'flights.json')
    # largest differences
    d1 = [(abs(r['rms3d_cm'] / r['stored_rms3d_cm'] - 1), r) for r in rows if r.get('stored_rms3d_cm')]
    d2 = [(abs(r['att'] / r['stored_att'] - 1), r) for r in rows if r.get('stored_att')]
    d3 = [(abs(r['rms3d_cmd_cm'] / r['rms3d_cm'] - 1), r) for r in rows if r.get('rms3d_cm')]
    for nm, d in (('own vs stored 3-D RMS', d1), ('own vs stored attitude cost', d2), ('logged-command reference vs model reference', d3)):
        if d:
            w = max(d, key=lambda x: x[0])
            print('%s: n = %d, largest relative difference %.3f %% (%s %s r%d %s)' % (nm, len(d), 100 * w[0], w[1]['version'], w[1]['ctrl'], w[1]['round'], w[1]['scenario']))


if __name__ == '__main__':
    main()
