#!/usr/bin/env python3
"""F4 step 1: A1 hover, FBL on KD with / without the estimator path (opt-in env FRSIM_FBL_EKF=1 in a scratch copy of the audit frsim, see kd_fbl_ekf.patch); S0 on KD as reference of a controller that has it.
  F4_SIM=<dir with the frsim package>  python3 f4_a1.py <cmd>   cmd: id | a1"""
import os, sys, json
sys.dont_write_bytecode = True
SIM = os.environ.get('F4_SIM', '/home/georg/Desktop/frc_desk_audit/simulator')
os.environ['FRSIM_FIRMWARE_BUILD'] = '/home/georg/Desktop/flying_robot_course_fbl/simulator/_build/crazyflie-firmware/build'
sys.path.insert(0, SIM); sys.path.insert(0, '/home/georg/Desktop/frc_desk_audit/experiments/desk_s1_gap')
import numpy as np
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
KD = json.load(open('/home/georg/Desktop/frc_desk_audit/experiments/desk_s1_gap/KD_frsim_overrides.json'))


def run(ctrl, cell, seed, plant, scen='A1'):
    return run_episode(EpisodeConfig(ctrl, scen, cell, {}, 'nominal', seed, plant=plant, noise=True, record_state=True))


def att(r):
    from scipy.spatial.transform import Rotation
    s = r.state_trace; t = s[:, 0]; m = (t > 2.0) & (t <= 15.0); e = Rotation.from_quat(s[:, 7:11]).as_euler('xyz', degrees=True)
    ref = s[:, 14:17]; pos = s[:, 1:4]
    return dict(pos_cm=100 * float(np.sqrt(np.mean(np.sum((pos[m] - ref[m]) ** 2, 1)))), xy_cm=100 * float(np.sqrt(np.mean(np.sum((pos[m, :2] - ref[m, :2]) ** 2, 1)))), z_cm=100 * float(np.sqrt(np.mean((pos[m, 2] - ref[m, 2]) ** 2))),
                att_deg=float(np.sqrt(np.mean(e[m, 0] ** 2 + e[m, 1] ** 2))), tilt_max=float(r.tilt_max_deg), crash=not r.stable)


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'id':     # default path identity: bitwise equal traces, env unset
        from frsim.scenarios import tuning_cells
        out = {}
        for ctrl, scen in (('S0', 'A1'), ('FBL', 'A1'), ('FBL', 'A4')):
            cell = tuning_cells(scen)[0] if scen != 'A4' else __import__('frsim.scenarios', fromlist=['x']).study_cells('A4')[0]
            for pl in ('CAL', 'KDnoekf'):
                plant = config.CALIBRATED_PLANT if pl == 'CAL' else config.plant_with({k: v for k, v in KD.items() if k != 'ekf_on'})
                r = run(ctrl, cell, 1, plant, scen); out['%s_%s_%s' % (ctrl, scen, pl)] = float(np.sum(r.state_trace))
        out['S0_A1_KD_ekf'] = float(np.sum(run('S0', tuning_cells('A1')[0], 1, config.plant_with(KD)).state_trace))
        print(json.dumps(out))


def hp_std(t, v, lo=8.0, hi=40.0, fs=100.0):
    tu = np.arange(t[0], t[-1], 1 / fs); u = np.interp(tu, t, v); u = u - u.mean(); F = np.fft.rfft(u); fr = np.fft.rfftfreq(len(u), 1 / fs); F[(fr < lo) | (fr > hi)] = 0
    return float(np.fft.irfft(F, len(u)).std())


if __name__ == '__main__' and sys.argv[1] == 'chain':
    os.environ['FRSIM_FBL_EKF'] = '1'
    from frsim.scenarios import tuning_cells
    cell = dict(dz=0.45, hold=15.0); res = []
    for ctrl, plantname, noise in (('FBL', 'KD', True), ('FBL', 'KDe', True), ('FBL', 'KDe', False), ('S0', 'KDe', True), ('S0', 'KDe', False), ('S1', 'KDe', True), ('S1', 'KDe', False), ('S2', 'KDe', True), ('S3', 'KDe', True), ('S3', 'KDe', False)):
        ovr = dict(KD) if plantname == 'KDe' else {k: v for k, v in KD.items() if k != 'ekf_on'}
        for seed in (0, 1, 2):
            r = run_episode(EpisodeConfig(ctrl, 'A1', cell, {}, 'nominal', seed, plant=config.plant_with(ovr), noise=noise, record_state=True))
            o = att(r); o.update(ctrl=ctrl, plant=plantname, noise=noise, seed=seed)
            if r.est_trace is not None:
                e = np.array(r.est_trace); t = e[:, 0]; m = t > 2
                o['vel_hp_mm_s'] = 1000 * float(np.mean([hp_std(t[m], e[m, 4]), hp_std(t[m], e[m, 5])]))
            res.append(o)
    import pandas as pd
    df = pd.DataFrame(res); df.to_csv(sys.argv[2], index=False)
    pd.set_option('display.width', 200); print(df.groupby(['ctrl', 'plant', 'noise'])[['pos_cm', 'xy_cm', 'z_cm', 'att_deg', 'tilt_max', 'crash'] + (['vel_hp_mm_s'] if 'vel_hp_mm_s' in df else [])].mean().round(2))


if __name__ == '__main__' and sys.argv[1] == 'probe':     # SENSITIVITY PROBE ONLY (not a proposal, no value is adopted): mocap noise of the estimator x k, FBL / S1 / S3 on the estimator path
    os.environ['FRSIM_FBL_EKF'] = '1'
    cell = dict(dz=0.45, hold=15.0); res = []
    for k in (1.0, 3.0, 5.0, 8.0):
        for ctrl in ('FBL', 'S1', 'S3'):
            for seed in (0, 1, 2):
                ovr = dict(KD); ovr['ekf_pos_noise_m'] = KD['ekf_pos_noise_m'] * k
                r = run_episode(EpisodeConfig(ctrl, 'A1', cell, {}, 'nominal', seed, plant=config.plant_with(ovr), noise=True, record_state=True))
                o = att(r); e = np.array(r.est_trace); t = e[:, 0]; m = t > 2
                o.update(k=k, ctrl=ctrl, seed=seed, vel_hp_mm_s=1000 * float(np.mean([hp_std(t[m], e[m, 4]), hp_std(t[m], e[m, 5])]))); res.append(o)
    import pandas as pd
    df = pd.DataFrame(res); df.to_csv(sys.argv[2], index=False)
    pd.set_option('display.width', 200); print(df.groupby(['ctrl', 'k'])[['pos_cm', 'xy_cm', 'z_cm', 'att_deg', 'tilt_max', 'vel_hp_mm_s']].mean().round(2).to_string())
