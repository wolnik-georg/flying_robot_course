#!/usr/bin/env python3
"""Solo-gap step 1 (data only + the frozen-sim traces of the gap check): CIRCLE / FIG8, real (round ingest, model frame) vs frozen KD sim (3 seeds, flown voltage, FBL checkout frsim with the variant lines).
Per flight: horizontal error split along-track (along the reference velocity) / cross-track (horizontal normal) and vertical [cm RMS]; tracking delay tau = the shift of the reference that minimises the
horizontal RMS (0..400 ms, 2 ms grid) and the RMS left after that shift; thrust level (real only: logged FBL / Omar thrust command, rpm-measured rotor force omar_f_rpm, mean duty, vbat).
usage: solo_split.py <group> <out json>   group: FBLbase | FBLrom | FBLboth | S1 | S3"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
GROUP, OUTF = sys.argv[1], sys.argv[2]
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; REPO = HOME / 'flying_robot_course'; S1G = HOME / 'frc_desk_s1gap'
KD81 = S1G / 'experiments/desk_s1_gap/results/kd81'; LOGS = REPO / 'experiments/logs/usd_merged/rounds_kd'; KD_OVR = S1G / 'experiments/desk_s1_gap/KD_frsim_overrides.json'
SETS = {'FBLbase': ('FBL', 'base', 0), 'FBLrom': ('FBL', 'rom', 0), 'FBLboth': ('FBL', 'both', 0), 'S1': ('S1', None, 2), 'S3': ('S3', None, 6), 'S0': ('S0', None, 1), 'S2': ('S2', None, 2)}          # S0 / S2 added 2026-12-06 (root-cause check: lag of the controllers without INDI)
CTRL, VAR, RND = SETS[GROUP]
os.environ.update(DIFFCOTUNE_METHOD='ours21', CUDA_VISIBLE_DEVICES='-1', DIFFCOTUNE_CONTROLLER=CTRL)
if CTRL == 'FBL':
    os.environ.update(DIFFCOTUNE_FBL_VARIANT=VAR, FRSIM_FBL_VARIANT=VAR, FRSIM_FBL_EKF='1', FRSIM_FIRMWARE_BUILD=str(FBLC / 'simulator/_build/crazyflie-firmware/build')); SIM = FBLC / 'simulator'
else:
    os.environ['FRSIM_FIRMWARE_BUILD'] = str(S1G / 'simulator/_build/dshot/crazyflie-firmware/build'); SIM = S1G / 'simulator'
sys.path.insert(0, str(SIM)); import frsim  # noqa
for p in (str(FBLC / 'experiments/diffcotune'), str(FBLC / 'experiments/diffcotune/lab_fbl')): sys.path.insert(1, p)
import numpy as np, pandas as pd, yaml
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import tuning_cells
import reference as R, usd_ingest as U


def gains_of(path):          # same as gap_replay.gains_of
    d = yaml.safe_load(open(path))['robots']['cf5']['firmware_params']
    if CTRL == 'FBL': return {k: float(d['ctrlFbl'][k]) for k in ('kp_xy', 'kv_xy', 'ki_xy', 'kp_z', 'kv_z', 'ki_z')}
    o = d['ctrlOmarIndi']; m = dict(Pxy='Kpos_Px', Pz='Kpos_Pz', Dxy='Kpos_Dx', Dz='Kpos_Dz', Iz='Kpos_Iz', KRxy='KR_x', KRz='KR_z', Kwxy='Kw_x', Kwz='Kw_z', KIxy='KI_x')
    return {k: float(o[v]) for k, v in m.items()}


def split(tr, ref, sc):
    t = tr[:, 0]; m = (t > config.SCORE_AFTER_S) & (t <= sc)
    rp = lambda tt: np.stack([np.interp(tt, ref.time_s, ref.pos[:, j]) for j in range(3)], 1)
    rv = np.stack([np.interp(t, ref.time_s, ref.vel[:, j]) for j in range(3)], 1)
    e = tr[:, 1:4] - rp(t); vh = rv[:, :2]; sp = np.linalg.norm(vh, axis=1); u = vh / np.maximum(sp, 1e-6)[:, None]; n = np.c_[-u[:, 1], u[:, 0]]
    al = np.sum(e[:, :2] * u, 1); cr = np.sum(e[:, :2] * n, 1)
    r = lambda x: 100 * float(np.sqrt(np.mean(x[m] ** 2)))
    taus = np.arange(0, 0.401, 0.002); h = [100 * float(np.sqrt(np.mean(np.sum((tr[m, 1:3] - rp(t[m] - tau)[:, :2]) ** 2, 1)))) for tau in taus]; k = int(np.argmin(h))
    return dict(pos=100 * float(np.sqrt(np.mean(np.sum(e[m] ** 2, 1)))), along=r(al), cross=r(cr), vert=r(e[:, 2]), along_mean=100 * float(np.mean(al[m])), cross_mean=100 * float(np.mean(cr[m])),
                speed=float(np.mean(sp[m])), tau_ms=1000 * float(taus[k]), h_rms_at_tau=h[k], h_rms_0=h[0])


def real_thrust(path, sc):
    d = pd.read_csv(path, comment='#'); p = [c.split('.')[0] for c in d.columns if c.endswith('.est_qx') and c.startswith('cf5')][0] + '.'
    t = d['t'].values; m = (t > 2.0) & (t <= sc); g = lambda n: d[p + n].values[m]
    duty = np.mean([g('motor_m%d' % i) for i in (1, 2, 3, 4)], 0) / 65535.0
    return dict(thrust_cmd=float(g('omar_thrust_si').mean()), f_rpm=float(g('omar_f_rpm').mean()), duty=float(duty.mean()), vbat=float(g('vbat').mean()), rpm=float(np.mean([g('motor_m%d_rpm' % i).mean() for i in (1, 2, 3, 4)])))


folder = LOGS / ('FBL/%s' % VAR if CTRL == 'FBL' else CTRL) / ('round_%d' % RND); gains = gains_of(KD81 / GROUP / ('round_%d' % RND) / 'gains.yaml'); kd = json.load(open(KD_OVR))
man = {f['scenario']: f for f in json.load(open(folder / 'flights.json')) if f['role'] == 'tuning'}; out = dict(group=GROUP, flights={})
for s in ('CIRCLE', 'FIG8'):
    f = man[s]; cell = tuning_cells(s)[f['cell']]; ref = R.build(s, cell); sc = ref.scenario_s
    g = U.ingest_flight(folder / f['file'], s, cell, rotate_deg=f.get('rotate_deg'), lag_s=f.get('lag_s')); th = real_thrust(folder / f['file'], sc)
    ovr = dict(kd, battery_voltage_v=th['vbat'])
    if CTRL == 'FBL': ovr['ekf_phase_ms'] = 0.0
    sims = [split(run_episode(EpisodeConfig(CTRL, s, cell, gains, 'nominal', seed, plant=config.plant_with(ovr), noise=True, record_state=True, record_every=2)).state_trace, ref, sc) for seed in (0, 1, 2)]
    out['flights'][s] = dict(real=dict(split(g['trace'], g['ref'], sc), **th), sim=sims)
    rr = out['flights'][s]['real']; print('%s %s real pos %.2f along %.2f cross %.2f vert %.2f tau %.0f ms -> %.2f | sim pos %.2f along %.2f cross %.2f vert %.2f tau %.0f ms -> %.2f | thrust cmd %.3f f_rpm %.3f duty %.3f' % (
        GROUP, s, rr['pos'], rr['along'], rr['cross'], rr['vert'], rr['tau_ms'], rr['h_rms_at_tau'], *[np.mean([x[k] for x in sims]) for k in ('pos', 'along', 'cross', 'vert', 'tau_ms', 'h_rms_at_tau')], rr['thrust_cmd'], rr['f_rpm'], rr['duty']), flush=True)
json.dump(out, open(OUTF, 'w'), indent=1, default=float)
