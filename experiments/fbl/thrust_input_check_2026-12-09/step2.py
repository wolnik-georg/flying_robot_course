#!/usr/bin/env python3
"""STEP 2: one thrust input (A rotor-speed force | B commanded thrust | C bias-corrected), the refit_2026-12-06 pipeline unchanged otherwise (refit_pkg.py GRID / cd_losses / argmin rule, authors' ODEFunc, hidden_f 4, train_sgd 1500 it, lr 1e-2, seeds 0-4,
pick = lowest validation one-step loss). Split: train base r0-1 (6 flights), validation base r2 (3), test base r3-4 + all rom_cd050 + all both_cd050_nnr01 (A1/A8/A4); training rows = zone rows (r < 0.5 m, other drone above) as RR.pairs.
C_D: argmin on the training flights; all flights (base r0-4, 15) argmin; leave-one-flight-out over the 15 base flights. usage: step2.py <A|B|C> <out dir> [--check]"""
import sys, json, time
sys.path.insert(0, str(__import__('pathlib').Path(__file__).parent))
from tcommon import *
import torch
sys.path.insert(0, str(K / 'refit_2026-12-06'))
import refit_pkg as RP  # noqa  (GRID, cd_losses)
from common.vehicle import OUR  # noqa
from knode_train import setup_ode, one_step_loss, train_sgd  # noqa
import real_experiments as RE  # noqa
torch.set_num_threads(2)
inp = sys.argv[1]; out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True); sc = json.load(open(Path(__file__).parent / 'scales.json')); t0 = time.time()
base_all = flist('base', None, ('A1', 'A8', 'A4')); tr = flist('base', (0, 1), ('A1', 'A8', 'A4')); va = flist('base', (2,), ('A1', 'A8', 'A4')); te = flist('base', (3, 4), ('A1', 'A8', 'A4'))
rom = flist('rom_cd050', None, ('A1', 'A8', 'A4')); both = flist('both_cd050_nnr01', None, ('A1', 'A8', 'A4'))
P = {f: prep(f, inp, sc) for f in set(base_all + rom + both)}


def zrows(fs):
    S = [P[f] for f in fs]; z = [s['zone'] for s in S]
    return dict(y0=torch.tensor(np.concatenate([s['y0'][m] for s, m in zip(S, z)])).unsqueeze(1), target=torch.tensor(np.concatenate([s['target'][m] for s, m in zip(S, z)])), dt=S[0]['dt'])


if '--check' in sys.argv:       # input A must reproduce RR.pairs rows of the refit
    d = 0.0
    for f in tr[:3]:
        a = RR.pairs([f]); b = zrows([f]); d = max(d, float(np.abs(a['y0'].numpy()[:, 0] - b['y0'].numpy()[:, 0]).max()), float(np.abs(a['target'].numpy() - b['target'].numpy()).max()))
    print('max |diff| vs RR.pairs (refit rows):', d); sys.exit()
res = dict(inp=inp, better=sc['better'], flights=dict(train=tr, val=va, test_base=te, rom=rom, both=both), grid=RP.GRID)
L_tr = RP.cd_losses(zrows(tr)); cd_ref = min(L_tr, key=L_tr.get); res['cd_train_losses'] = {str(k): v for k, v in L_tr.items()}; res['cd_refit'] = cd_ref
L_all = RP.cd_losses(zrows(base_all)); res['cd_all15'] = min(L_all, key=L_all.get); res['cd_all15_losses'] = {str(k): v for k, v in L_all.items()}
lofo = {}
for f in base_all: L = RP.cd_losses(zrows([g for g in base_all if g != f])); lofo[f.split('FBL/')[-1]] = min(L, key=L.get)
res['cd_lofo'] = lofo; print(inp, 'C_D refit (train r0-1) %.3f | all 15 %.3f | LOFO %s' % (cd_ref, res['cd_all15'], sorted(set(lofo.values()))), flush=True)
TR, VA = zrows(tr), zrows(va); runs = {}
for seed in range(5):
    torch.manual_seed(seed); b, ode = setup_ode(cd_ref, vehicle=OUR, train_torque_net=False, hidden_f=4)
    train_sgd(ode, TR['y0'], TR['target'], TR['dt'], val=(VA['y0'], VA['target']), iters=1500, wx=RE.WX_FORCE, lr=1e-2, seed=seed, verbose=False)
    vl = one_step_loss(ode, VA['y0'], VA['target'], VA['dt'], wx=RE.WX_FORCE); torch.save({'state_dict': ode.state_dict(), 'c_d': cd_ref, 'seed': seed, 'inp': inp, 'hidden_f': 4}, out / ('net_%s_cd%.3f_s%d.pth' % (inp, cd_ref, seed)))
    runs[seed] = dict(val_loss=vl); print('seed', seed, 'val %.4e' % vl, flush=True)
b0, o0 = setup_ode(cd_ref, vehicle=OUR); RR.zero_nets(o0); res['val_loss_rom'] = one_step_loss(o0, VA['y0'], VA['target'], VA['dt'], wx=RE.WX_FORCE)
pick = min(runs, key=lambda s: runs[s]['val_loss']); res['runs'] = {str(k): v for k, v in runs.items()}; res['pick_seed'] = pick; res['pick_file'] = 'net_%s_cd%.3f_s%d.pth' % (inp, cd_ref, pick); res['seconds'] = time.time() - t0
json.dump(res, open(out / 'results.json', 'w'), indent=1, default=float); print('pick seed', pick, 'val %.4e rom %.4e' % (runs[pick]['val_loss'], res['val_loss_rom']), 'done %.0f s' % res['seconds'])
