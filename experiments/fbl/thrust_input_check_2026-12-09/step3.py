#!/usr/bin/env python3
"""STEP 3: common score of the picked nets of A / B / C (label = bias-corrected z residual = label of input C), per test set and scenario, rows t > 2 s: z residual RMSE and mean error (pred - label) of ROM alone (run's C_D) and ROM + net;
net mean output in the zone and with no drone above; expected mean height shift through the round's z loop (e'' + kv e' + kp e + ki int e = d; d on the 10 ms row grid; z gains of the round of the flight) next to the measured one;
ROM-alone C_D: predicted mean zone height error of the rom_cd050 flights for each C_D = measured mean + response to d = ROM(0.50) - ROM(C_D) (assumes the flown ROM(0.50) is the reference the measured error belongs to).
usage: step3.py <out json> [--flown]   (--flown: only the flown refit net s3 with input A and C_D 0.50 = calibration against the replay-based -0.63/-0.57 cm)"""
import sys, json
sys.path.insert(0, str(__import__('pathlib').Path(__file__).parent))
from tcommon import *
import torch, yaml
from common.vehicle import OUR  # noqa
from knode_train import setup_ode  # noqa
import real_experiments as RE  # noqa
torch.set_num_threads(2)
HERE = Path(__file__).parent; sc = json.load(open(HERE / 'scales.json')); ST = Path.home() / 'Desktop/flying_robot_course/experiments/diffcotune/lab_fbl'
he = json.load(open(HERE.parent / 'net_onboard_check_2026-12-08/height_effect.json'))
SETS = {'base_test_r34': ('base', (3, 4)), 'rom_all': ('rom_cd050', None), 'both_all': ('both_cd050_nnr01', None)}


def sim(d, dt, kp, kv, ki):
    e = ev = ei = 0.0; out = np.zeros(len(d))
    for i in range(len(d)):
        a = -kp * e - kv * ev - ki * ei + d[i]; ev += a * dt; e += ev * dt; ei += e * dt; out[i] = e
    return out


def rom_z(y0, cd):
    b, o = setup_ode(cd, vehicle=OUR); RR.zero_nets(o); return RE.residual_pred(b, o, torch.tensor(y0).unsqueeze(1), cd)[:, 2]


def net_z(y0, cd, path):
    b, o = setup_ode(cd, vehicle=OUR, train_torque_net=False, hidden_f=4); o.load_state_dict(torch.load(path, map_location='cpu', weights_only=False)['state_dict']); return RE.residual_pred(b, o, torch.tensor(y0).unsqueeze(1), cd)[:, 2]


def grid(p):
    fl = p['fl']; n = len(fl['t']); i = np.arange(0, n - 5, 5); X, XT = fl['X'], fl['XT']; r = np.hypot(X[i, 0] - XT[i, 0], X[i, 1] - XT[i, 1]); keep = (X[i, 2] > 0.15) & (r >= 2e-3); return len(i), np.flatnonzero(keep)


def gains(var, r):
    sd = {'rom_cd050': 'FBLrom_cd050', 'both_cd050_nnr01': 'FBLboth_cd050_nnr01'}[var]
    return yaml.safe_load(open(ST / sd / ('round_%d' % r) / 'gains.yaml'))['robots']['cf5']['firmware_params']['ctrlFbl']


def st(x): return None if len(x) == 0 else float(np.mean(x))


def evaluate(inp, cd, net_path):
    res = dict(inp=inp, cd=cd, net=str(net_path), score={}, height={}, rom_cd={})
    Pd = {}
    for sname, (var, rds) in SETS.items():
        for f in flist(var, rds, ('A1', 'A8', 'A4')): Pd[f] = prep(f, inp, sc)
    cds = [0.5, cd]
    for sname, (var, rds) in SETS.items():
        rows = {}
        for f in flist(var, rds, ('A1', 'A8', 'A4')):
            p = Pd[f]; zr = rom_z(p['y0'], cd); nz = net_z(p['y0'], cd, net_path) - zr; r0 = rom_z(p['y0'], 0.5); m = p['t'] > 2; z = m & p['zone']; o = m & ~p['zone']; rows.setdefault(p['scen'], []).append((p, zr, nz, r0, z, o))
        res['score'][sname] = {}
        for scn, L in rows.items():
            cat = lambda k, idx: np.concatenate([(x[0]['lab'] if k == 'lab' else x[{'zr': 1, 'nz': 2, 'r0': 3}[k]])[x[idx]] for x in L]); Z, O = 4, 5
            lab, zr, nz = cat('lab', Z), cat('zr', Z), cat('nz', Z); e1, e2 = zr - lab, zr + nz - lab
            res['score'][sname][scn] = dict(n_zone=int(len(lab)), label_zone=st(lab), label_out=st(cat('lab', O)), net_zone=st(nz), net_out=st(cat('nz', O)), rom_zone=st(zr), rmse_rom=float(np.sqrt(np.mean(e1 ** 2))), mean_err_rom=st(e1), rmse_romnet=float(np.sqrt(np.mean(e2 ** 2))), mean_err_romnet=st(e2), n_out=int(len(cat('lab', O))))
        if sname in ('rom_all', 'both_all'):
            for f in flist(var, rds, ('A1', 'A8', 'A4')):
                p = Pd[f]; zr = rom_z(p['y0'], cd); nz = net_z(p['y0'], cd, net_path) - zr; r0 = rom_z(p['y0'], 0.5); n, kp_idx = grid(p); rd = int(Path(f).parent.name.split('_')[-1]); g = gains(var, rd); scn = p['scen']
                full = lambda a: (lambda z: (z.__setitem__(kp_idx, a), z)[1])(np.zeros(n))
                zone = full((p['zone'] & (p['t'] > 2)).astype(float)) > 0.5
                d_net = full(-nz) ; d_cd = full(r0 - zr); key = '%s/round_%d/%s' % (var, rd, scn)
                e_cd = sim(d_cd, 0.01, g['kp_z'], g['kv_z'], g['ki_z']); e_both = sim(d_cd + d_net, 0.01, g['kp_z'], g['kv_z'], g['ki_z']); e_net = sim(d_net, 0.01, g['kp_z'], g['kv_z'], g['ki_z'])
                res['height'][key] = dict(pred_net_only_cm=100 * float(e_net[zone].mean()) if zone.sum() else None, pred_cd_only_cm=100 * float(e_cd[zone].mean()) if zone.sum() else None, pred_net_and_cd_cm=100 * float(e_both[zone].mean()) if zone.sum() else None,
                                          meas_mean_cm=he[('rom r%d %s' if var == 'rom_cd050' else 'both r%d %s') % (rd, scn)]['meas_zone_mean_cm'])
    return res


if __name__ == '__main__':
    out = {}
    if '--flown' in sys.argv: out['flown'] = evaluate('A', 0.5, K / 'refit_2026-12-06/knode_fblbase_r01_cd0.500_s3.pth')
    else:
        for i in 'ABC':
            r = json.load(open(HERE / ('run%s/results.json' % i))); out[i] = evaluate(i, r['cd_refit'], HERE / ('run%s' % i) / r['pick_file']); out[i]['fit'] = {k: r[k] for k in ('cd_refit', 'cd_all15', 'cd_lofo', 'pick_seed', 'val_loss_rom', 'runs', 'cd_train_losses')}
    json.dump(out, open(sys.argv[1], 'w'), indent=1, default=float)
    for k, v in out.items():
        print(k, 'cd', v['cd']); [print(' ', s, scn, json.dumps({a: (round(b, 3) if isinstance(b, float) else b) for a, b in d.items()})) for s, dd in v['score'].items() for scn, d in dd.items()]; [print(' ', h, json.dumps({a: (round(b, 3) if isinstance(b, float) else b) for a, b in d.items()})) for h, d in v['height'].items()]
