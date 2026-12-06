#!/usr/bin/env python3
"""Part B refit package (desk only; prepared, nothing applied). Same data construction as retrain_2026-12-06/run_retrain.py (imported: deck-rpm thrust input, label = a_imu - a_rpm with the firmware low-pass, stride 5).
RULES, fixed before any test-set number was looked at:
  B1 C_D: grid 0.40..0.70 step 0.025 (+ 0.236, 0.43, 0.55, 0.65 kept), nets zero, one-step loss (force weights) of real_experiments; C_D_refit = argmin on the TRAINING flights (base rounds 0-1);
     spread = leave-one-flight-out over all 12 base flights (rounds 0-3, A1 / A8 / A4): argmin on the other 11.
  B2 net: authors' ODEFunc, hidden_f 4, train_sgd 1500 iterations lr 1e-2 (existing method), C_D = C_D_refit; train = base rounds 0-1 (6 flights), validation = base round 2 (3 flights, fixed: model selection inside
     train_sgd and the seed pick), test = base round 3 (3) + all rom (9) + all both (9); seeds 0-4; PICK = the seed with the lowest validation one-step loss.
usage: refit_pkg.py <out dir>"""
import sys, json, time
from pathlib import Path
import numpy as np, torch
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / 'retrain_2026-12-06')); sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE.parents[1]))
import run_retrain as RR  # noqa
from common.vehicle import OUR  # noqa
from knode_train import setup_ode, one_step_loss, train_sgd  # noqa
import real_experiments as RE  # noqa
torch.set_num_threads(2)
GRID = sorted(set([0.236, 0.43, 0.55, 0.65] + [round(0.40 + 0.025 * k, 3) for k in range(13)]))


def cd_losses(S):
    b, o = setup_ode(0.3, vehicle=OUR); RR.zero_nets(o); out = {}
    for c in GRID: b.nominal.C_d = c; out[c] = one_step_loss(o, S['y0'], S['target'], S['dt'], wx=RE.WX_FORCE)
    return out


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    base_all = RR.flights('base'); tr = RR.flights('base', (0, 1)); va = RR.flights('base', (2,)); te = RR.flights('base', (3,))
    res = dict(rules=__doc__, grid=GRID, flights=dict(train=tr, val=va, test_base=te, rom=RR.flights('rom'), both=RR.flights('both')))
    P = {f: RR.pairs([f]) for f in base_all}
    def cat(fs):
        S = [P[f] for f in fs]; return dict(y0=torch.cat([s['y0'] for s in S]), target=torch.cat([s['target'] for s in S]), dt=S[0]['dt'])
    L_tr = cd_losses(cat(tr)); cd_ref = min(L_tr, key=L_tr.get); res['cd_train_losses'] = {str(k): v for k, v in L_tr.items()}; res['cd_refit'] = cd_ref
    lofo = {}
    for f in base_all:
        L = cd_losses(cat([g for g in base_all if g != f])); lofo[f.split('FBL/')[-1]] = min(L, key=L.get)
    res['cd_lofo'] = lofo; L_all = cd_losses(cat(base_all)); res['cd_all12'] = min(L_all, key=L_all.get); res['cd_all12_losses'] = {str(k): v for k, v in L_all.items()}
    print('C_D refit (train r0-1) %.3f | all 12 %.3f | LOFO %s' % (cd_ref, res['cd_all12'], sorted(set(lofo.values()))), flush=True)
    sets = {'base_test_r3': RR.pairs(te), 'rom_all': RR.pairs(res['flights']['rom']), 'both_all': RR.pairs(res['flights']['both']), 'base_val_r2': RR.pairs(va)}
    res['rom_scores'] = {('%.3f' % c): {k: RR.scores(RR.rom(S, c), S) for k, S in sets.items()} for c in (0.43, 0.55, 0.65, cd_ref, res['cd_all12'])}
    TR = RR.pairs(tr); VA = sets['base_val_r2']; runs = {}
    for seed in range(5):
        torch.manual_seed(seed); b, ode = setup_ode(cd_ref, vehicle=OUR, train_torque_net=False, hidden_f=4)
        train_sgd(ode, TR['y0'], TR['target'], TR['dt'], val=(VA['y0'], VA['target']), iters=1500, wx=RE.WX_FORCE, lr=1e-2, seed=seed, verbose=False)
        vl = one_step_loss(ode, VA['y0'], VA['target'], VA['dt'], wx=RE.WX_FORCE)
        torch.save({'state_dict': ode.state_dict(), 'c_d': cd_ref, 'seed': seed, **RR.KW, 'hidden_f': 4, 'train': tr, 'val': va}, out / ('knode_fblbase_r01_cd%.3f_s%d.pth' % (cd_ref, seed)))
        runs[seed] = dict(val_loss=vl, net={k: RR.scores(RE.residual_pred(b, ode, S['y0'], cd_ref), S) for k, S in sets.items()})
        print('seed %d val %.4e | ' % (seed, vl) + ' | '.join('%s %.3f' % (k, runs[seed]['net'][k]['all']['rmse']) for k in sets), flush=True)
    pick = min(runs, key=lambda s: runs[s]['val_loss']); res['runs'] = {str(k): v for k, v in runs.items()}; res['pick_seed'] = pick; res['pick_file'] = 'knode_fblbase_r01_cd%.3f_s%d.pth' % (cd_ref, pick)
    b0, o0 = setup_ode(cd_ref, vehicle=OUR); RR.zero_nets(o0); res['val_loss_rom'] = one_step_loss(o0, VA['y0'], VA['target'], VA['dt'], wx=RE.WX_FORCE)
    res['seconds'] = time.time() - t0; json.dump(res, open(out / 'results.json', 'w'), indent=1, default=float); print('pick seed', pick, 'done %.0f s' % res['seconds'])


if __name__ == '__main__':
    main()
