#!/usr/bin/env python3
"""Part A lag budget (desk only). For FBL CIRCLE / FIG8 (base, round 0), real (uSD) and frozen KD sim (3 seeds, FBL checkout frsim, FRSIM_FBL_EKF=1, variant base):
 (1) tracking lag: position vs setpoint (rotation-free fit of the horizontal path, -400..+400 ms);
 (2) estimator lag: estimate vs mocap (real: logged locsrv_x/y; sim: est_trace vs true position);
 (3) rate loop: the law's desired body rate w_des (host bindings, the same controller code, recomputed from the inputs the controller saw: real = logged state / gyro / setpoint incl. jerk = d/dt of the setpoint
     acceleration; sim = est_trace + the episode's setpoint) vs the measured body rate (real: gyro; sim: est_trace gyro): lag and gain (least squares on the lagged signal), x and y;
 (4) setpoint acceleration vs d/dt setpoint velocity lag (real).
usage: lag_budget.py <out json>"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; LOGS = HOME / 'flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL'; S1G = HOME / 'frc_desk_s1gap'
os.environ.update(FRSIM_FIRMWARE_BUILD=str(FBLC / 'simulator/_build/crazyflie-firmware/build'), FRSIM_FBL_EKF='1', FRSIM_FBL_VARIANT='base')
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
import numpy as np, pandas as pd
from scipy.signal import savgol_filter
from frsim import config, controllers, firmware
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import Motion, tuning_cells
from frsim.flightplan import FlightPlan
GAINS = dict(controllers.FBL_DEFAULT_GAINS); KD = json.load(open(S1G / 'experiments/desk_s1_gap/KD_frsim_overrides.json'))


def law(t, pos, vel, q, rpy, gyro_deg, sp_p, sp_v, sp_a, sp_j, yaw_deg=0.0):
    fw = firmware.load(); om = fw.controllerOmarIndi_t(); fw.controllerOmarIndiInit(om); controllers.configure(fw, om, controllers.get('FBL'), GAINS); fw.oot_set_peer_count(0)
    sp, se, st, ct = fw.setpoint_t(), fw.sensorData_t(), fw.state_t(), fw.control_t(); sp.mode.x = sp.mode.y = sp.mode.z = fw.modeAbs; sp.mode.yaw = fw.modeAbs; sp.attitude.yaw = yaw_deg
    s3 = lambda o, v: (setattr(o, 'x', float(v[0])), setattr(o, 'y', float(v[1])), setattr(o, 'z', float(v[2])))
    W = np.zeros((len(t), 3))
    for i in range(len(t)):
        s3(sp.position, sp_p[i]); s3(sp.velocity, sp_v[i]); s3(sp.acceleration, sp_a[i]); s3(sp.jerk, sp_j[i]); s3(st.position, pos[i]); s3(st.velocity, vel[i])
        st.attitudeQuaternion.x, st.attitudeQuaternion.y, st.attitudeQuaternion.z, st.attitudeQuaternion.w = map(float, q[i]); st.attitude.roll, st.attitude.pitch, st.attitude.yaw = map(float, rpy[i]); s3(se.gyro, gyro_deg[i])
        fw.controllerOmarIndi(om, ct, sp, se, st, 2 * i); W[i] = [om.fbl.w_des.x, om.fbl.w_des.y, om.fbl.w_des.z]
    return W


def lag1(a, b, m, maxk=100):          # b(t) ~ g a(t - k): best k (rows), gain
    best = None
    for k in range(-maxk, maxk + 1):
        aa = a[m - k]; bb = b[m]; gg = float(aa @ bb / (aa @ aa)); r = float(np.mean((bb - gg * aa) ** 2))
        if best is None or r < best[1]: best = (k, r, gg)
    return best[0], best[2], 1 - best[1] / float(np.var(b[m]))


def lag2(A, B, m, maxk=200):          # 2-D path, rotation fitted
    best = None
    for k in range(-maxk, maxk + 1):
        a = A[m - k]; b = B[m]; a0 = a - a.mean(0); b0 = b - b.mean(0); U, S, Vt = np.linalg.svd(a0.T @ b0); R = (U @ Vt).T; r = float(np.sqrt(np.mean(np.sum((b0 - a0 @ R.T) ** 2, 1))))
        if best is None or r < best[1]: best = (k, r)
    return best


def analyse(t, pos, vel, q, rpy, gyro_deg, spp, spv, spa, mocap, dt, sc):
    m = np.flatnonzero((t > 2.0) & (t <= sc)); m = m[(m > 210) & (m < len(t) - 210)]
    spj = savgol_filter(spa, 11, 2, deriv=1, delta=dt, axis=0)
    W = law(t, pos, vel, q, rpy, gyro_deg, spp, spv, spa, spj); g = np.radians(gyro_deg)
    o = dict(track_lag_ms=1000 * dt * lag2(spp[:, :2], pos[:, :2], m)[0], est_lag_ms=1000 * dt * lag2(mocap[:, :2], pos[:, :2], m)[0])
    for j, ax in enumerate('xy'):
        k, gg, r2 = lag1(W[:, j], g[:, j], m); o['rate_lag_ms_' + ax] = 1000 * dt * k; o['rate_gain_' + ax] = gg; o['rate_r2_' + ax] = r2
    k, gg, r2 = lag1(savgol_filter(spv[:, 0], 21, 3, deriv=1, delta=dt), spa[:, 0], m); o['sp_acc_vs_dvel_ms'] = 1000 * dt * k
    return o


out = {}
for scen in ('CIRCLE', 'FIG8'):
    d = pd.read_csv(LOGS / 'base/round_0' / ('%s.csv' % scen), comment='#'); p = [c.split('.')[0] for c in d.columns if c.endswith('.est_qx') and c.startswith('cf5')][0] + '.'; g = lambda n: d[p + n].values.astype(float)
    t = d['t'].values; sc = float(FlightPlan(Motion(scen, tuning_cells(scen)[0])).scenario_s); V = lambda *n: np.c_[tuple(g(x) for x in n)]
    out['real ' + scen] = r = analyse(t, V('x', 'y', 'z'), V('vx', 'vy', 'vz'), V('est_qx', 'est_qy', 'est_qz', 'est_qw'), V('roll_deg', 'pitch_deg', 'yaw_deg'), V('gyro_x', 'gyro_y', 'gyro_z'),
                                      V('ctrltarget_x', 'ctrltarget_y', 'ctrltarget_z'), V('ctrltarget_vx', 'ctrltarget_vy', 'ctrltarget_vz'), V('ctrltarget_ax', 'ctrltarget_ay', 'ctrltarget_az'), V('locsrv_x', 'locsrv_y', 'locsrv_z'), 0.002, sc)
    print('real', scen, json.dumps({k: round(v, 3) for k, v in r.items()}), flush=True)
    vb = float(d[p + 'vbat'][(t > 0) & (t < sc)].mean())
    for seed in (0, 1, 2):
        e = run_episode(EpisodeConfig('FBL', scen, tuning_cells(scen)[0], GAINS, 'nominal', seed, plant=config.plant_with(dict(KD, battery_voltage_v=vb, ekf_phase_ms=0.0)), noise=True, record_state=True, record_every=2))
        S = e.state_trace; E = e.est_trace; n = min(len(S), len(E)); S, E = S[:n], E[:n]
        from scipy.spatial.transform import Rotation
        qe = E[:, 7:11]; eul = Rotation.from_quat(qe).as_euler('xyz', degrees=True); rpy = np.c_[eul[:, 0], -eul[:, 1], eul[:, 2]]
        acc_ref = S[:, 20:23]
        out['sim %s s%d' % (scen, seed)] = r = analyse(S[:, 0], E[:, 1:4], E[:, 4:7], qe, rpy, E[:, 17:20], S[:, 14:17], S[:, 17:20], acc_ref, S[:, 1:4], 0.002, sc)
        print('sim', scen, seed, json.dumps({k: round(v, 3) for k, v in r.items()}), flush=True)
json.dump(out, open(sys.argv[1], 'w'), indent=1)
