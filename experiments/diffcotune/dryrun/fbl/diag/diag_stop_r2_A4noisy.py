# F2g stop diagnosis addendum (read-only): model A4 cell 1 WITH the round-2 tuning noise seeds at [G2, beta r2], vs noise-free (tune guard dropped 0 calls in round 2, the noise-free model crashes there)
import os, sys, json
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='both', OMP_NUM_THREADS='2', CUDA_VISIBLE_DEVICES='-1')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
sys.path.insert(0, D + '/fbl'); sys.path.insert(0, D); sys.path.insert(0, D + '/dryrun')
import numpy as np, torch, loop_lib as L, fbl_model as FM, reference as R
rd = json.load(open(D + '/dryrun/stage8/results/loop_FBL_FBLboth_ours_strict_stopped_r2.json'))['rounds']
cell = dict(L.TUNING)['A4']; ref = R.build('A4', cell); S = ref.scenario_s
res = {}
for l in (0, 1, 2):
    z = np.r_[rd[l]['phi'], rd[l]['psi_after_fit']]; seeds = tuple(rd[l]['noise_seeds'])
    nz = np.stack([FM.frsim_noise(sd, ref.n_ticks) for sd in seeds], 1)
    with torch.no_grad(): o = FM.rollout(ref, np.tile(z[None, :6], (2, 1)), np.tile(z[None, 6:], (2, 1)), noise=nz, compile=True); o0 = FM.rollout(ref, z[None, :6], z[None, 6:], compile=True)
    t = np.asarray(o['t']); w = (t > 0) & (t <= S)
    tl = np.stack([FM.tilt_deg(o['q'][:, j]).numpy() for j in range(2)], 1)[w]; t0 = FM.tilt_deg(o0['q'][:, 0]).numpy()[w]
    res[l] = dict(seeds=seeds, noisy_max_tilt_per_seed=tl.max(0).tolist(), noisefree_max_tilt=float(t0.max())); print(l, res[l], flush=True)
json.dump(res, open(D + '/dryrun/fbl/logs/f2g/diag_stop_r2_A4noisy.json', 'w'), indent=1)
