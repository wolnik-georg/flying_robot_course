#!/usr/bin/env python3
"""s_prime: write the round's S0-S3 values to cf5 BEFORE CS2 starts and read them back (the same idea as fbl_prime_v2b.py for FBL).
  python3 s_prime.py prime --uri radio://0/80/2M/E7E7E7BB02 --fragment experiments/diffcotune/lab/kd_round1/<S>/round_<N>/gains.yaml --strategy <S0|S1|S2|S3>
CS2 stopped, motors not armed. 1) stabilizer.controller 9 (the controller init is a no-op on this image: `*self = g_self` with self == &g_self); 2) the 15 ctrlOmarIndi gains of the
fragment, written exactly as apply_gains.py `set` does (repr(float)); 3) the two switches of the strategy: ctrlOmarIndi.indi (UINT8) and rnn.en (UINT8) = the values
set_tree_strategy.py put in the yaml; 4) a FRESH connection reads everything back (apply_gains.py readback with --strategy: 15 gains + controller 9 + indi + rnn.en). Exit 0 only if all match.
Nothing else is written. The CS2 launch afterwards applies the yaml firmware_params again with the SAME values (the merge put the fragment into the yaml), so the flight is the same as without this step.
  check   python3 s_prime.py check --yaml <crazyflies.yaml> --fragment <gains.yaml> --strategy <S>   no drone: prints every value this tool would write and checks it is identical to the cf5 yaml value
          (gains, indi, rnn.en) and that every name exists in the firmware parameter list.
The shared lab/apply_gains.py is imported unchanged."""
import argparse, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'lab'))
import apply_gains as AG  # noqa: E402
import yaml  # noqa: E402

SWITCH_NAMES = (('ctrlOmarIndi.indi', 0), ('rnn.en', 1))          # (parameter, index into AG.SWITCHES[strategy])
FW_NAMES_INDI = ['KR_x', 'KR_y', 'KR_z', 'KI_x', 'KI_y', 'KI_z', 'Kw_x', 'Kw_y', 'Kw_z', 'J_x', 'J_y', 'J_z', 'Kpos_Px', 'Kpos_Py', 'Kpos_Pz', 'Kpos_P_limit', 'Kpos_Dx', 'Kpos_Dy', 'Kpos_Dz',
                 'Kpos_D_limit', 'Kpos_Ix', 'Kpos_Iy', 'Kpos_Iz', 'Kpos_I_limit', 'mass', 'indi']      # ctrlOmarIndi group of the image sources (PARAM_ADD list)


def plan(fragment, strategy):
    """The exact list of (name, string written) of cmd_prime, in order."""
    g = AG.load_fragment(fragment); sw = AG.SWITCHES[strategy]
    out = [('stabilizer.controller', '9')] + [('ctrlOmarIndi.%s' % k, repr(float(v))) for k, v in g.items()]
    out += [(n, str(int(sw[i]))) for n, i in SWITCH_NAMES]
    return g, out


def cmd_prime(a):
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    g, steps = plan(a.fragment, a.strategy); cflib.crtp.init_drivers()
    with SyncCrazyflie(a.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        for n, v in steps:
            scf.cf.param.set_value(n, v); time.sleep(2.0 if n == 'stabilizer.controller' else 0.1)
        time.sleep(1.0)
    time.sleep(1.0)
    class NS: pass
    ns = NS(); ns.uri = a.uri; ns.fragment = a.fragment; ns.strategy = a.strategy
    rc = AG.cmd_readback(ns)
    print('PASS: cf5 primed for %s; start CS2 now' % a.strategy if rc == 0 else 'FAIL: do not launch CS2; tell Claude')
    return rc


def cmd_check(a):
    g, steps = plan(a.fragment, a.strategy); doc = yaml.safe_load(open(a.yaml)); fp = doc['robots']['cf5']['firmware_params']; bad = []
    for n, v in steps:
        if n == 'stabilizer.controller': yv = fp.get('stabilizer', {}).get('controller'); ok = yv is not None and int(yv) == int(v)
        else:
            grp, k = n.split('.'); yv = fp.get(grp, {}).get(k); ok = yv is not None and float(yv) == float(v)
        print('  %-26s writes %-24s yaml %-24s %s' % (n, v, yv, 'identical' if ok else 'DIFFERENT')); bad += [] if ok else [n]
    names = [n.split('.')[1] for n, _ in steps if n.startswith('ctrlOmarIndi.')]; miss = [k for k in names if k not in FW_NAMES_INDI]
    print('names not in the firmware ctrlOmarIndi group: %s' % (miss or 'none')); print('PASS' if not bad and not miss else 'FAIL: %s %s' % (bad, miss))
    return 0 if not bad and not miss else 1


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('prime'); p.add_argument('--uri', required=True); p.add_argument('--fragment', required=True); p.add_argument('--strategy', required=True, choices=sorted(AG.SWITCHES))
    c = sub.add_parser('check'); c.add_argument('--yaml', required=True); c.add_argument('--fragment', required=True); c.add_argument('--strategy', required=True, choices=sorted(AG.SWITCHES))
    a = ap.parse_args(); sys.exit({'prime': cmd_prime, 'check': cmd_check}[a.cmd](a))
