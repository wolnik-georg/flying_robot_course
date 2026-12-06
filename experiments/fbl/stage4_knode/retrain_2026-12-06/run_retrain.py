#!/usr/bin/env python3
"""FBL net test 2026-12-06 (desk only; read-only on the lab logs): does a net trained the paper's way (authors' ODEFunc, --hidden-f 4, the existing KNODE training: one-step RK4, Adam mini-batch, model selection
on validation flights; knode_train.setup_ode / train_sgd, real_experiments.residual_pred / score, real_data.make_pairs, all imported unchanged) on our Nominal-FBL (variant base) flights beat the ROM?
Data: rounds_kd/FBL/<variant>/round_N, two-drone scenarios A1 / A8 / A4 (uSD merged files). Thrust input = rotor-speed force from the deck rpm (real_data 'rpm', the 10-22 recommendation), stride 5 (10 ms).
Label (not logged under FBL: a_res = 0 there) = the firmware's definition a_res = a_imu - a_rpm = R (acc g - f_rpm / m e3), m = 0.0427 (controller mass, as the old labels), 2-pole 30 Hz low-pass at 500 Hz (the firmware filter of
a_imu / a_rpm); only the z part is scored (as before). Split: train = base round_0 + round_1 (one of the 6 flights = validation, rotating with the seed), held-out = base round_2; test also on all rom and both flights.
Runs: A = C_D fixed 0.55, B = C_D refitted on the base training flights (grid of real_experiments E1, nets zero, min one-step loss over the 6 base training flights); seeds 0, 1, 2. Baselines: ROM 0.55, ROM 0.236, ROM 0.55 + flown net
(knode_s0977_h4.pth), ROM at the refitted C_D; ceiling = ceiling.py's MLP on (r, dz) fitted to the label of the training flights.
  usage: run_retrain.py <out dir> [--iters 1500]"""
import argparse, json, sys, time, glob
from pathlib import Path
import numpy as np, pandas as pd, torch
HERE = Path(__file__).resolve().parent; K = HERE.parent; sys.path.insert(0, str(K)); sys.path.insert(0, str(K.parent))
from common.vehicle import OUR  # noqa
from knode_train import setup_ode, one_step_loss, train_sgd  # noqa
import real_data as RDA  # noqa
import real_experiments as RE  # noqa
torch.set_num_threads(2)
LOGS = Path.home() / 'Desktop/flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL'; FLOWN = K.parent / 'out/stage4/real_v0/knode_s0977_h4.pth'
G = 9.81; KW = dict(stride=5, thrust='rpm', thrust_scale=1.0); GRID = [0.0, 0.236, 0.3, 0.4, 0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.85, 1.0]


def lpf2p(x, fs=500.0, fc=30.0):
    ohm = np.tan(np.pi * fc / fs); c = 1 + 2 * np.cos(np.pi / 4) * ohm + ohm * ohm; b0 = ohm * ohm / c; b1 = 2 * b0; a1 = 2 * (ohm * ohm - 1) / c; a2 = (1 - 2 * np.cos(np.pi / 4) * ohm + ohm * ohm) / c
    y = np.zeros_like(x); d1 = d2 = np.zeros(x.shape[1]) if x.ndim > 1 else 0.0
    for i in range(len(x)):
        d0 = x[i] - d1 * a1 - d2 * a2; y[i] = d0 * b0 + d1 * b1 + d2 * b0; d2 = d1; d1 = d0
    return y


def load(csv):
    fl = RDA.load_flight(csv); df = pd.read_csv(csv, comment='#'); pb = sorted({c.split('.')[0] for c in df.columns if c.startswith('cf5_')})[0]
    acc = df[[pb + '.acc_x', pb + '.acc_y', pb + '.acc_z']].values * G; q = fl['X'][:, 6:10]
    from scipy.spatial.transform import Rotation
    Rm = Rotation.from_quat(q / np.linalg.norm(q, axis=1, keepdims=True)).as_matrix()
    sf = acc.copy(); sf[:, 2] -= fl['thrust_rpm'] / OUR['mass']
    fl['label'] = lpf2p(np.einsum('nij,nj->ni', Rm, sf)); fl['name'] = '%s/%s/%s' % (Path(csv).parent.parent.name, Path(csv).parent.name, Path(csv).stem)
    return fl


def flights(var, rounds=None):
    out = []
    for rd in sorted(glob.glob(str(LOGS / var / 'round_*'))):
        if rounds is not None and int(rd.split('_')[-1]) not in rounds: continue
        for f in json.load(open(Path(rd) / 'flights.json')):
            if f['role'] == 'tuning' and f['scenario'] in ('A1', 'A8', 'A4'): out.append(str(Path(rd) / f['file']))
    return out


def pairs(files):
    P = [RDA.make_pairs(load(f), **KW) for f in files]; P = [p for p in P if len(p['y0'])]
    cat = lambda k: np.concatenate([p[k] for p in P])
    return dict(y0=torch.tensor(cat('y0')).unsqueeze(1), target=torch.tensor(cat('target')), label=cat('label'), r=cat('r'), dz=cat('dz'), dt=P[0]['dt'], scen=np.concatenate([np.full(len(p['y0']), Path(p['name']).name) for p in P]),
                names=[p['name'] for p in P], rows=[len(p['y0']) for p in P])


def scores(pred, S):
    o = {'all': RE.score(pred, S['label'])}
    for s in ('A1', 'A8', 'A4'): o[s] = RE.score(pred, S['label'], S['scen'] == s)
    return o


def zero_nets(ode):
    for net in (ode.net_f, ode.net_t):
        for p in net.parameters(): torch.nn.init.zeros_(p)


def rom(S, cd):
    b, ode = setup_ode(cd, vehicle=OUR); zero_nets(ode); return RE.residual_pred(b, ode, S['y0'], cd)


def ceiling(TR, sets):
    f = lambda P: np.stack([P['r'], P['dz']], 1).astype(np.float32)
    Xtr = f(TR); mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-6; Xt = torch.tensor((Xtr - mu) / sd); yt = torch.tensor(TR['label'][:, 2], dtype=torch.float32)
    torch.manual_seed(0); net = torch.nn.Sequential(torch.nn.Linear(2, 64), torch.nn.Tanh(), torch.nn.Linear(64, 64), torch.nn.Tanh(), torch.nn.Linear(64, 1)); opt = torch.optim.Adam(net.parameters(), 3e-3)
    for ep in range(40):
        perm = torch.randperm(len(Xt))
        for i in range(0, len(Xt), 1024):
            idx = perm[i:i + 1024]; loss = torch.nn.functional.smooth_l1_loss(net(Xt[idx])[:, 0], yt[idx], beta=0.2); opt.zero_grad(); loss.backward(); opt.step()
    out = {}
    for k, S in sets.items():
        with torch.no_grad(): p = net(torch.tensor((f(S) - mu) / sd))[:, 0].numpy()
        out[k] = scores(np.c_[p, p, p], S)
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out', type=Path); ap.add_argument('--iters', type=int, default=1500); a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    trf = flights('base', (0, 1)); ho = flights('base', (2,)); romf = flights('rom'); bothf = flights('both')
    sets = {'base_heldout_r2': pairs(ho), 'rom_all': pairs(romf), 'both_all': pairs(bothf)}; sets['base_train_r0r1'] = pairs(trf)
    res = dict(data={k: dict(flights=S['names'], rows=S['rows'], seconds=float(sum(S['rows']) * S['dt']), r_median=float(np.median(S['r'])), dz_median=float(np.median(S['dz'])), label_z_std=float(S['label'][:, 2].std())) for k, S in sets.items()},
               flown_training_flights=len(RE.train_flights()), settings=dict(KW, iters=a.iters, hidden_f=4, label='a_imu - a_rpm (deck rpm), 30 Hz lpf, z', split='train base r0+r1 (1 val flight, rotating), held-out base r2, test rom / both'))
    print(json.dumps(res['data'], indent=0)[:1500], flush=True)
    base = {}
    for nm, cd in (('rom_0.55', 0.55), ('rom_0.236', 0.236)): base[nm] = {k: scores(rom(S, cd), S) for k, S in sets.items()}
    b, ode = setup_ode(0.55, vehicle=OUR, train_torque_net=False, hidden_f=4); ode.load_state_dict(torch.load(FLOWN, map_location='cpu', weights_only=False)['state_dict'])
    base['rom_0.55+flown_net'] = {k: scores(RE.residual_pred(b, ode, S['y0'], 0.55), S) for k, S in sets.items()}
    res['baselines'] = base; res['ceiling_r_dz'] = ceiling(sets['base_train_r0r1'], sets)
    runs = {}
    for run in ('A_cd0.55', 'B_cd_refit'):
        for seed in (0, 1, 2):
            vi = seed % len(trf); TR = pairs([f for i, f in enumerate(trf) if i != vi]); VA = pairs([trf[vi]])
            if run == 'A_cd0.55': cd = 0.55; grid = None
            else:
                bb, oo = setup_ode(0.3, vehicle=OUR); zero_nets(oo); grid = {}
                BT = sets['base_train_r0r1']
                for c in GRID: bb.nominal.C_d = c; grid[c] = one_step_loss(oo, BT['y0'], BT['target'], BT['dt'], wx=RE.WX_FORCE)          # one-step loss (force weights, nets zero) on all 6 base training flights
                cd = min((c for c in GRID if c > 0), key=lambda c: grid[c])
            torch.manual_seed(seed); b, ode = setup_ode(cd, vehicle=OUR, train_torque_net=False, hidden_f=4)
            b0, o0 = setup_ode(cd, vehicle=OUR); zero_nets(o0); val_rom = one_step_loss(o0, VA['y0'], VA['target'], VA['dt'], wx=RE.WX_FORCE)
            st, hist = train_sgd(ode, TR['y0'], TR['target'], TR['dt'], val=(VA['y0'], VA['target']), iters=a.iters, wx=RE.WX_FORCE, lr=1e-2, seed=seed, verbose=False)
            val_net = one_step_loss(ode, VA['y0'], VA['target'], VA['dt'], wx=RE.WX_FORCE)
            torch.save({'state_dict': ode.state_dict(), 'c_d': cd, 'seed': seed, 'val_flight': trf[vi], **KW, 'hidden_f': 4}, a.out / ('knode_fblbase_%s_s%d.pth' % (run, seed)))
            r = dict(c_d=cd, cd_grid=grid, val_flight=trf[vi], val_rom=val_rom, val_net=val_net, val_change_pct=100 * (val_net / val_rom - 1),
                     net={k: scores(RE.residual_pred(b, ode, S['y0'], cd), S) for k, S in sets.items()}, rom_same_cd={k: scores(rom(S, cd), S) for k, S in sets.items()})
            runs['%s s%d' % (run, seed)] = r
            print('%s seed %d C_D %.3f val %+.1f %% | ' % (run, seed, cd, r['val_change_pct']) + ' | '.join('%s RMSE net %.3f rom %.3f' % (k, r['net'][k]['all']['rmse'], r['rom_same_cd'][k]['all']['rmse']) for k in sets), flush=True)
            json.dump(dict(res, runs=runs), open(a.out / 'results.json', 'w'), indent=1, default=float)
    res['runs'] = runs; res['seconds'] = time.time() - t0; json.dump(res, open(a.out / 'results.json', 'w'), indent=1, default=float); print('done %.0f s' % res['seconds'])


if __name__ == '__main__':
    main()
