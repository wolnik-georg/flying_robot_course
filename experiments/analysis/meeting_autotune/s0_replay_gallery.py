#!/usr/bin/env python3
"""Small replay in the frozen simulator KD (read only) for the example-flight gallery of the meeting doc: S0 and S1 with the gains flown on
24 Nov (version 2.1 round 1), all 5 tuning scenarios, seed 2000, set up exactly as the freeze check (see s0_replay_kd.py). 10 episodes, 1 worker.
Run: systemd-run --user --wait -p MemoryMax=6G nice -n 19 python3 s0_replay_gallery.py   ->  out/replay_gallery.npz, out/replay_gallery.json"""
import hashlib, json, os, sys
from pathlib import Path
import numpy as np
sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
AUDIT = Path(os.environ.get('FRC_AUDIT', Path.home() / 'Desktop/frc_desk_audit')); D = AUDIT / 'experiments/desk_s1_gap'
SETS = [('S0 v21 r1', 'S0', 'v21/S0/round_1'), ('S1 v21 r1', 'S1', 'v21/S1/round_1')]; SCEN = ('A1', 'A8', 'A4', 'CIRCLE', 'FIG8'); SEED = 2000
full = json.load(open(D / 'results/freeze/aFKD/candidate_u_extra.json')); kd = json.load(open(D / 'KD_frsim_overrides.json'))
assert {k for k in set(full) | set(kd) if k not in full or k not in kd or float(full[k]) != float(kd[k])} == {'inertia_scale'}
os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', CUDA_VISIBLE_DEVICES='-1', PYTHONDONTWRITEBYTECODE='1', BASE_VERSION='r29k',
                  U_VOLT_LOG='1', U_EXTRA=json.dumps(full), FRSIM_FIRMWARE_BUILD=str(AUDIT / 'simulator/_build/dshot/crazyflie-firmware/build'))
os.chdir(D); sys.path.insert(0, str(D))
import common as C, hold_out as H, unified as U  # noqa: E402
from frsim import config  # noqa: E402
from frsim.episode import EpisodeConfig, run_episode  # noqa: E402
out = {}; meta = dict(seed=SEED, kd_overrides_sha256=hashlib.sha256(open(D / 'KD_frsim_overrides.json', 'rb').read()).hexdigest(), runs={})
for name, ctrl, gp in SETS:
    plant = config.plant_with(U.plant_overrides(ctrl, 1.8, 30.0, False))
    for sc in SCEN:
        res = run_episode(EpisodeConfig(ctrl, sc, C.cell_of(sc), dict(H.gains_of(gp)), 'nominal', SEED, plant=plant, noise=True, record_state=True, battery_trace=U.volt_trace(name, sc)))
        st = res.state_trace; key = '%s_%s' % (ctrl, sc); rx, ry = H.eul(st[:, 7], st[:, 8], st[:, 9], st[:, 10])
        out[key + '_t'] = st[:, 0]; out[key + '_pos'] = st[:, 1:4]; out[key + '_roll'] = rx; out[key + '_pitch'] = ry
        meta['runs'][key] = dict(stable=bool(res.stable), gains=gp, n=int(len(st))); print(key, meta['runs'][key], flush=True)
np.savez_compressed(HERE / 'out/replay_gallery.npz', **out); json.dump(meta, open(HERE / 'out/replay_gallery.json', 'w'), indent=1, sort_keys=True)
