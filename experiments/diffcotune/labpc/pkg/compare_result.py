#!/usr/bin/env python3
"""compare_result.py <reference dir> <run state dir>: side-by-side gains, fit and predicted costs of the lab-PC run against the laptop reference. Standard library only. Never judges a difference."""
import json, re, sys
ref, st = sys.argv[1], sys.argv[2]
def gains(p):
    d = {}
    for l in open(p):
        m = re.match(r'\s+([a-z_]+):\s+([-0-9.eE+]+)\s*$', l)
        if m: d[m.group(1)] = float(m.group(2))
    return d
a, b = gains(ref + '/gains.yaml'), gains(st + '/round_5/gains.yaml')
print('%-8s %-24s %-24s %s' % ('gain', 'laptop', 'lab PC', 'relative difference'))
for k in a:
    x, y = a[k], b.get(k)
    print('%-8s %-24r %-24r %s' % (k, x, y, 'missing' if y is None else ('%.3e' % (abs(y - x) / abs(x)) if x else '%.3e abs' % abs(y - x))))
def flat(o, p=''):
    if isinstance(o, dict):
        for k, v in o.items(): yield from flat(v, p + '/' + str(k))
    elif isinstance(o, list):
        for i, v in enumerate(o): yield from flat(v, p + '[%d]' % i)
    else: yield p, o
ra = dict(flat(json.load(open(ref + '/round_4_report.json')))); rb = dict(flat(json.load(open(st + '/round_4/report.json'))))
print('\nreport.json (round 4): fit result / real cost / tune values that differ (timings excluded)')
n = 0
for k in sorted(set(ra) | set(rb)):
    if 'seconds' in k: continue
    x, y = ra.get(k), rb.get(k)
    if x == y: continue
    n += 1
    rel = ''
    if isinstance(x, (int, float)) and isinstance(y, (int, float)) and x: rel = '  rel %.3e' % (abs(y - x) / abs(x))
    if n <= 60: print('  %s: laptop %r | lab PC %r%s' % (k, x, y, rel))
print('  %d differing entries in total' % n if n else '  none (all entries identical)')
def pred(p):
    try: return re.findall(r'predicted[^\n]*', open(p).read())[0]
    except Exception: return 'n/a'
print('\npredicted costs (preview of the round-5 gains)\n  laptop : %s\n  lab PC : %s' % (pred(ref + '/round_5_PREVIEW.txt'), pred(st + '/round_5/PREVIEW.txt')))
