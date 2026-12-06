#!/usr/bin/env python3
"""Priming and value check for the authors-aligned FBL image (fbl_v2b / fbl_v2), a copy of the idea of flying_drone_stack/tools/fbl_prime_controller.py without its `ctrlFbl.z_on` (hand-over, removed in the image) and
without the old defaults (cd 0.43, preset 1 check). Stage F2d.2; flying_drone_stack/ is not changed.
  prime   python3 fbl_prime_v2b.py prime --uri radio://0/80/2M/E7E7E7BB02 --fragment lab/FBL<v>/round_<l>/gains.yaml [--no-set]
          CS2 stopped, motors not armed. 1) stabilizer.controller 9 (the controller init runs now, so the CS2 launch does not run it again); 2) unless --no-set: set exactly the values of the round.py FBL fragment
          (ctrlFbl en 1, inner 1, cd = fbl_model.C_D (0.50), dw_en, nn_en, kp_xy kv_xy ki_xy kp_z kv_z ki_z; `preset` is never written: its write reloads the preset gains); 3) a FRESH connection reads the same names back and
          compares with the fragment. Exit 0 only if all of them match and stabilizer.controller is 9.
  selftest  python3 fbl_prime_v2b.py selftest [--source ~/Desktop/fbl_v2b_firmware/fw/src/modules/src/controller/controller_omar_indi.c]
          no drone: parses the ctrlFbl parameter group of the firmware source and checks that every name this tool sets / reads exists there (and reports z_on / preset).
Not run against a drone in Stage F2d (no hardware)."""
import argparse, re, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'lab'))          # lab_fbl bundle: the unchanged shared apply_gains.py
import apply_gains as AG  # noqa: E402

AG.GROUP = 'ctrlFbl'
ORDER = ['kp_xy', 'kv_xy', 'ki_xy', 'kp_z', 'kv_z', 'ki_z', 'cd', 'inner', 'dw_en', 'nn_en', 'en']      # `en` last
INT_PARAMS = ('en', 'inner', 'dw_en', 'nn_en')
SRC = Path.home() / 'Desktop/fbl_v2b_firmware/fw/src/modules/src/controller/controller_omar_indi.c'


def firmware_names(src):
    t = open(src).read().split('\n'); a = next(i for i, l in enumerate(t) if 'PARAM_GROUP_START(ctrlFbl)' in l); b = next(i for i, l in enumerate(t) if 'PARAM_GROUP_STOP(ctrlFbl)' in l)
    return [m.group(1) for l in t[a:b] for m in [re.match(r'\s*PARAM_ADD\w*\(\s*\w+\s*,\s*(\w+)\s*,', l)] if m]


def names_of(fragment):
    g = AG.load_fragment(fragment); unknown = [k for k in g if k not in ORDER]
    if unknown: raise SystemExit('fragment has names this tool does not know: %s' % unknown)
    return g


def cmd_prime(a):
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    g = names_of(a.fragment); cflib.crtp.init_drivers()
    with SyncCrazyflie(a.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        scf.cf.param.set_value('stabilizer.controller', '9'); time.sleep(2.0)
        if not a.no_set:
            for k in [k for k in ORDER if k in g]:
                scf.cf.param.set_value('ctrlFbl.%s' % k, str(int(round(g[k]))) if k in INT_PARAMS else repr(float(g[k]))); time.sleep(0.2)
    time.sleep(1.0)
    vals = AG.read_fresh(a.uri, ['ctrlFbl.%s' % k for k in g] + ['stabilizer.controller']); rows = AG.compare(g, vals)
    for k, v, x, ok in rows: print('  %-8s fragment %-14.8g firmware %-14s %s' % (k, v, x, 'ok' if ok else 'MISMATCH'))
    print('  stabilizer.controller      %s (wanted 9)' % vals['stabilizer.controller'])
    ok = all(r[3] for r in rows) and int(round(vals['stabilizer.controller'])) == 9
    print('PASS: cf5 is on controller 9 and the fragment values read back; start CS2 now' if ok else 'FAIL: do not launch CS2; tell Claude')
    return 0 if ok else 1


def cmd_selftest(a):
    fw = firmware_names(a.source); used = list(ORDER); miss = [k for k in used if k not in fw]
    print('ctrlFbl parameters in %s: %d: %s' % (a.source, len(fw), ' '.join(fw)))
    print('names used by this tool: %s' % ' '.join(used)); print('missing in the firmware group: %s' % (miss or 'none'))
    print('z_on in the firmware group (what fbl_prime_controller.py reads): %s; preset (never written here): %s' % ('z_on' in fw, 'preset' in fw))
    return 0 if not miss else 1


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('prime'); p.add_argument('--uri', required=True); p.add_argument('--fragment', required=True); p.add_argument('--no-set', action='store_true')
    s = sub.add_parser('selftest'); s.add_argument('--source', default=str(SRC))
    a = ap.parse_args(); sys.exit({'prime': cmd_prime, 'selftest': cmd_selftest}[a.cmd](a))
