#!/usr/bin/env python3
"""F4 step 2 gates: (1) gradient check of fbl_model_r33 (KD): reverse-mode gradient (autograd through the compiled rollout, the production mode of the KD rounds) against a central finite difference ALONG THE GRADIENT (h 1e-8 in the
log parameters, relative <= 1e-3, the gate of dryrun/stage8/gate9.py and fbl/gradient_check_fbl.py), at preset 1 (phi = 0) for J_task (6 gains) and at the KD start beta (psi = 0) for J_sysId against a target of a perturbed beta
(4 factors); no noise. (2) batch equality: B = 2 rows (two noise seeds) in one rollout against the same rows run one by one: states, task cost, gradient (tolerances 1e-9 / 1e-12 / 1e-9 as the audit's t68_equal).
Costs are the ones of this checkout (costs.py, position form; the protocol v2.1 attitude cost belongs to the common base).
  F4_SIM=<patched frsim parent> DIFFCOTUNE_PLANT=r33 python3 gradient_check_fbl_r33.py [--scen A1 ...] [--blocks N] [--no-compile]"""
import argparse, json, os, sys, time, resource, types
from pathlib import Path
sys.dont_write_bytecode = True
os.environ.setdefault('OMP_NUM_THREADS', '2'); os.environ['DIFFCOTUNE_PLANT'] = 'r33'; os.environ['FRSIM_FBL_EKF'] = '1'
os.environ['FRSIM_FIRMWARE_BUILD'] = '/home/georg/Desktop/flying_robot_course_fbl/simulator/_build/crazyflie-firmware/build'
HERE = Path(__file__).resolve().parent; SIM = os.environ.get('F4_SIM', '/home/georg/Desktop/frc_desk_audit/simulator')
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, SIM)
import numpy as np, torch
from frsim import config
import reference as R, costs as C
import fbl_model as F
import fbl_model_r33 as M
from frsim.scenarios import study_cells, tuning_cells
TUNING = [('A1', tuning_cells('A1')[0]), ('A8', tuning_cells('A8')[0]), ('CIRCLE', tuning_cells('CIRCLE')[0]), ('FIG8', tuning_cells('FIG8')[0]), ('A4', study_cells('A4')[0])]
H, TOL = 1e-8, 1e-3


def say(*a): print(time.strftime('%H:%M:%S'), *a, flush=True)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--scen', nargs='+', default=[s for s, _ in TUNING]); ap.add_argument('--blocks', type=int, default=0); ap.add_argument('--horizon', type=float, default=3.0, help='seconds of the scoring window to simulate (0 = the whole scenario); the reverse-mode memory of the eager / compiled rollout limits this'); ap.add_argument('--no-compile', action='store_true'); ap.add_argument('--out', default=str(HERE / 'gradient_check_fbl_r33.json'))
    ap.add_argument('--variant', default='both'); ap.add_argument('--skip-batch', action='store_true'); a = ap.parse_args()
    cells = dict(TUNING); comp = not a.no_compile; rows = []; ok_all = True; psi_t = torch.tensor([[0.05, -0.04, 0.08, -0.06]], dtype=torch.float64)
    for s in a.scen:
        ref = R.build(s, cells[s]); t0 = time.time()
        nb = (int(np.searchsorted(ref.time_s, config.SCORE_AFTER_S + a.horizon)) // 2 + 1) if a.horizon > 0 else (a.blocks or None)
        def roll(phi, psi, noise=None):
            return F.rollout(ref, phi, psi, compile=comp, n_blocks=nb, noise=noise, variant=a.variant)
        with torch.no_grad(): o_t = roll(torch.zeros(1, 6, dtype=torch.float64), psi_t)
        tg = types.SimpleNamespace(p=o_t['x'][:, 0].numpy(), v=o_t['v'][:, 0].numpy(), q=o_t['q'][:, 0].numpy(), w=o_t['w'][:, 0].numpy())
        def J(z, kind, grad=False):
            z = z.clone().requires_grad_(grad)
            with torch.set_grad_enabled(grad):
                phi = z[:6][None] if kind == 'task' else torch.zeros(1, 6, dtype=torch.float64); psi = z[6:][None] if kind == 'sysid' else torch.zeros(1, 4, dtype=torch.float64)
                out = roll(phi, psi)
                j = C.j_task(out, ref.scenario_s).sum() if kind == 'task' else C.j_sysid(out, tg, ref.scenario_s).sum()
            if not grad: return float(j)
            j.backward(); return float(j), z.grad.numpy()
        z0 = torch.zeros(10, dtype=torch.float64)
        for kind, idx in (('task', list(range(6))), ('sysid', list(range(6, 10)))):
            t1 = time.time(); Jv, g = J(z0, kind, True); gi = np.zeros(10); gi[idx] = g[idx]; d = gi / (np.linalg.norm(gi) + 1e-300); dt = torch.tensor(d)
            fd = (J(z0 + H * dt, kind) - J(z0 - H * dt, kind)) / (2 * H); an = float(gi @ d); rel = abs(an - fd) / (abs(fd) + 1e-300)
            row = dict(scenario=s, cost=kind, J=Jv, grad_norm=float(np.linalg.norm(gi)), directional_reverse=an, directional_fd=fd, rel=rel, passed=bool(rel <= TOL), seconds=time.time() - t1, rss_gb=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6)
            rows.append(row); ok_all &= row['passed']; say('%-6s %-5s J %.4e |g| %.3e reverse %.6e fd %.6e rel %.1e %s  (%.0f s, RSS %.1f GB)' % (s, kind, Jv, row['grad_norm'], an, fd, rel, 'PASS' if row['passed'] else 'FAIL', row['seconds'], row['rss_gb']))
        if not a.skip_batch:          # batch equality: 2 noise seeds, one rollout against two
            seeds = [6000, 6001]; nz = [M.frsim_noise_fbl33(sd, ref.n_ticks, bool(ref.has_top)) for sd in seeds]; zz = torch.zeros(2, 10, dtype=torch.float64) + 0.03 * torch.randn(2, 10, dtype=torch.float64, generator=torch.Generator().manual_seed(5))
            zz = zz.requires_grad_(True)
            outb = F.rollout(ref, zz[:, :6], zz[:, 6:], compile=comp, n_blocks=nb, noise=nz, variant=a.variant); Jb = C.j_task(outb, ref.scenario_s); Jb.sum().backward(); gb = zz.grad.clone()
            wst = wj = wg = 0.0
            for b in range(2):
                z1 = zz.detach()[b:b + 1].clone().requires_grad_(True); o1 = F.rollout(ref, z1[:, :6], z1[:, 6:], compile=comp, n_blocks=nb, noise=[nz[b]], variant=a.variant); j1 = C.j_task(o1, ref.scenario_s); j1.sum().backward()
                for k in ('x', 'v', 'q', 'w', 'est_pos'): wst = max(wst, float((o1[k][:, 0] - outb[k][:, b]).abs().max() / max(float(o1[k].abs().max()), 1e-12)))
                wj = max(wj, float(abs(j1[0] - Jb[b]) / abs(j1[0]))); wg = max(wg, float((z1.grad[0] - gb[b]).abs().max() / z1.grad[0].abs().max()))
            rb = dict(scenario=s, cost='batch2', states=wst, task_cost=wj, gradient=wg, passed=bool(wst <= 1e-9 and wj <= 1e-12 and wg <= 1e-9)); rows.append(rb); ok_all &= rb['passed']
            say('%-6s batch (2 seeds one rollout vs one by one): states %.1e  task cost %.1e  gradient %.1e relative  %s' % (s, wst, wj, wg, 'PASS' if rb['passed'] else 'FAIL'))
        say('  %s done in %.0f s' % (s, time.time() - t0))
    json.dump(dict(h=H, tol=TOL, horizon_s=a.horizon, compile=comp, rows=rows), open(a.out, 'w'), indent=1)
    say('GRADIENT / BATCH CHECK FBL r33: %s' % ('PASS' if ok_all else 'FAIL'))


if __name__ == '__main__':
    main()
