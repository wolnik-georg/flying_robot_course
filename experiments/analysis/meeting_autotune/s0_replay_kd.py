#!/usr/bin/env python3
"""ONE small replay in the frozen simulator KD (read only), for the sim-vs-real overlay of the meeting doc: three flown S1 gain sets on the CIRCLE
tuning cell, one seed each (2000), exactly as the ladder job of the freeze check (t75_freeze_check.py step_ladder -> v73_ladder.job):
plant = U.plant_overrides(ctrl, J 1.8, lag 30, fit False) with U_EXTRA = results/freeze/aFKD/candidate_u_extra.json (= KD_frsim_overrides.json
without inertia_scale, which is the J argument), logged pack voltage of the flown set (U_VOLT_LOG=1), noise on, DShot firmware build.

Run (1 worker, low priority, memory capped; about 1 min):
  systemd-run --user --wait -p MemoryMax=6G nice -n 19 python3 s0_replay_kd.py
Output: out/replay_kd.npz (state traces) + out/replay_kd.json (inputs, hashes). Not part of the deterministic build; build.py only reads the result.
"""
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
AUDIT = Path(os.environ.get('FRC_AUDIT', Path.home() / 'Desktop/frc_desk_audit'))
D = AUDIT / 'experiments/desk_s1_gap'
SETS = ['S1 v21 r1', 'S1 v1 r2', 'S1 v21 r2']
SC = 'CIRCLE'; SEED = 2000

full = json.load(open(D / 'results/freeze/aFKD/candidate_u_extra.json'))
kd = json.load(open(D / 'KD_frsim_overrides.json'))
diff = {k for k in set(full) | set(kd) if k not in full or k not in kd or float(full[k]) != float(kd[k])}
assert diff == {'inertia_scale'}, diff
os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', CUDA_VISIBLE_DEVICES='-1', PYTHONDONTWRITEBYTECODE='1', BASE_VERSION='r29k',
                  U_VOLT_LOG='1', U_EXTRA=json.dumps(full), FRSIM_FIRMWARE_BUILD=str(AUDIT / 'simulator/_build/dshot/crazyflie-firmware/build'))
os.chdir(D); sys.path.insert(0, str(D))
import common as C, hold_out as H, unified as U  # noqa: E402
from frsim import config  # noqa: E402
from frsim.episode import EpisodeConfig, run_episode  # noqa: E402

out = {}; meta = dict(sets=SETS, scenario=SC, seed=SEED, kd_overrides_sha256=None, u_extra=full, J=1.8, lag_arg=30.0)
import hashlib  # noqa: E402
meta['kd_overrides_sha256'] = hashlib.sha256(open(D / 'KD_frsim_overrides.json', 'rb').read()).hexdigest()
for name in SETS:
    row = [r for r in H.ALL if r[0] == name][0]; ctrl = row[1]
    plant = config.plant_with(U.plant_overrides(ctrl, 1.8, 30.0, False))
    res = run_episode(EpisodeConfig(ctrl, SC, C.cell_of(SC), dict(H.gains_of(row[2])), 'nominal', SEED, plant=plant, noise=True, record_state=True, battery_trace=U.volt_trace(name, SC)))
    st = res.state_trace; t = st[:, 0]; rx, ry = H.eul(st[:, 7], st[:, 8], st[:, 9], st[:, 10])
    det = H.detector(t, rx, ry, np.degrees(st[:, 11]), np.degrees(st[:, 12]), C.scenario_s(SC))
    key = name.replace(' ', '_')
    out[key + '_t'] = t; out[key + '_roll'] = rx; out[key + '_pitch'] = ry; out[key + '_pos'] = st[:, 1:4]; out[key + '_gx'] = np.degrees(st[:, 11])
    meta[name] = dict(stable=bool(res.stable), gains_file=row[2], real_log=row[3], real_behaviour=row[4], **det)
    print(name, meta[name], flush=True)
(HERE / 'out').mkdir(exist_ok=True)
np.savez_compressed(HERE / 'out/replay_kd.npz', **out)
json.dump(meta, open(HERE / 'out/replay_kd.json', 'w'), indent=1, sort_keys=True)
