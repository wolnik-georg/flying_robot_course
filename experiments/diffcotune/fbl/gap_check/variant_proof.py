#!/usr/bin/env python3
"""Proof of the fbl_round_env.sh fix (2026-12-06): frsim FBL A1 (preset 1, seed 0, KD plant, 3.43 V, ekf_phase_ms 0) with the frsim package of F4_SIM (env of fbl_round_env.sh), variants base / rom / both + battery 3.60 V for both.
Prints frsim's package path, 3-D RMS and the sha256 of the state trace. usage (after `. ../fbl_round_env.sh`): variant_proof.py"""
import os, sys, json, hashlib
sys.dont_write_bytecode = True
sys.path.insert(0, os.environ['F4_SIM']); import frsim  # noqa
import numpy as np
from frsim import config, controllers
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import tuning_cells
kd = json.load(open(os.environ['FBL_KD_FILE'])); g = dict(controllers.FBL_DEFAULT_GAINS); print('frsim from', frsim.__file__)
for var, vb in (('base', 3.43), ('rom', 3.43), ('both', 3.43), ('both', 3.60)):
    os.environ['FRSIM_FBL_VARIANT'] = var
    r = run_episode(EpisodeConfig('FBL', 'A1', tuning_cells('A1')[0], g, 'nominal', 0, plant=config.plant_with(dict(kd, battery_voltage_v=vb, ekf_phase_ms=0.0)), noise=True, record_state=True))
    s = r.state_trace; t = s[:, 0]; m = (t > 2) & (t <= 15); e = s[m, 1:4] - s[m, 14:17]
    print('%-5s %.2f V  3-D %.4f cm  stable %s  trace sha %s' % (var, vb, 100 * np.sqrt(np.mean(np.sum(e ** 2, 1))), r.stable, hashlib.sha256(np.ascontiguousarray(s).tobytes()).hexdigest()[:16]), flush=True)
