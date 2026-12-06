#!/usr/bin/env python3
"""F7 sim-vs-real gap check (desk only, read-only on the lab tree / kd81 / rounds_kd). One controller group per process (the firmware build and the frsim switches are fixed at import).
Real: the round's own ingest (lab_fbl/usd_ingest.ingest_flight, model frame, as round.py) + the raw logged controller outputs (omar_thrust_si, omar_tau_x/y) and gyro.
Sim: (a) the frozen KD plant (KD_frsim_overrides.json, psi = 0, battery = the mean logged voltage of that flight), the flown gains, 3 noise seeds, run_episode(record_state, record_cmd); (b) 'sim_fit' = the same with the round's fitted beta (report.json psi_after_fit) applied as the round's preview plant does.
  FBL: env as fbl_round_env.sh (F4_SIM = the FBL checkout's simulator since the 2026-12-06 fix; first run: audit simulator, FRSIM_FBL_EKF=1, FBL firmware build, FRSIM_FBL_VARIANT); ekf_phase_ms 0 as the FBL preview (fbl_model_r33.fitted_plant33).
  S1 / S3: simulator and DShot build of frc_desk_s1gap (as audit_round_adopted.sh of the kd81 rounds); KD json as is (as lab_pool_r33.fitted_plant).
Metrics (window t > 2 s .. scenario end): 3-D / z / xy position RMS [cm], attitude error vs the flatness reference (angle, RMS deg), split hover (|ref v| < 0.02 m/s) / moving, 1-s binned 3-D error,
gyro x/y RMS [deg/s], controller output std (thrust N, torque x/y mN m) in the window.
  usage: gap_replay.py <group> <out json>   group: FBLbase | FBLrom | FBLboth | S1 | S3"""
import os, sys, json, time
from pathlib import Path
sys.dont_write_bytecode = True
GROUP, OUTF = sys.argv[1], sys.argv[2]
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; REPO = HOME / 'flying_robot_course'; S1G = HOME / 'frc_desk_s1gap'; AUD = HOME / 'frc_desk_audit'
KD_OVR = AUD / 'experiments/desk_s1_gap/KD_frsim_overrides.json'; KD81 = S1G / 'experiments/desk_s1_gap/results/kd81'; LOGS = REPO / 'experiments/logs/usd_merged/rounds_kd'
SETS = {'FBLbase': ('FBL', 'base', 0), 'FBLrom': ('FBL', 'rom', 0), 'FBLboth': ('FBL', 'both', 0), 'S1': ('S1', None, 2), 'S3': ('S3', None, 6)}
CTRL, VAR, RND = SETS[GROUP]; SEEDS = (0, 1, 2)
os.environ['DIFFCOTUNE_METHOD'] = 'ours21'; os.environ['CUDA_VISIBLE_DEVICES'] = '-1'
if CTRL == 'FBL':
    os.environ['DIFFCOTUNE_CONTROLLER'] = 'FBL'; os.environ['DIFFCOTUNE_FBL_VARIANT'] = VAR; os.environ['FRSIM_FBL_VARIANT'] = VAR; os.environ['FRSIM_FBL_EKF'] = '1'
    os.environ['FRSIM_FIRMWARE_BUILD'] = str(FBLC / 'simulator/_build/crazyflie-firmware/build'); SIM = Path(os.environ.get('GAP_FBL_SIM', str(FBLC / 'simulator')))          # 2026-12-06 fix: the FBL checkout's frsim (variant lines); the first run used AUD/simulator (no variant lines: every FBL flight = both), reproducible with GAP_FBL_SIM=$HOME/Desktop/frc_desk_audit/simulator
else:
    os.environ['DIFFCOTUNE_CONTROLLER'] = CTRL; os.environ['FRSIM_FIRMWARE_BUILD'] = str(S1G / 'simulator/_build/dshot/crazyflie-firmware/build'); SIM = S1G / 'simulator'
sys.path.insert(0, str(SIM)); import frsim  # noqa  (this package first)
LABF = FBLC / 'experiments/diffcotune/lab_fbl'
for p in (str(FBLC / 'experiments/diffcotune'), str(LABF)): sys.path.insert(1, p)
import numpy as np, pandas as pd, yaml
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import study_cells, tuning_cells
import reference as R, costs as C, usd_ingest as U
assert frsim.__file__.startswith(str(SIM)), frsim.__file__


def gains_of(ctrl, path):
    d = yaml.safe_load(open(path))['robots']['cf5']['firmware_params']
    if ctrl == 'FBL': return {k: float(d['ctrlFbl'][k]) for k in ('kp_xy', 'kv_xy', 'ki_xy', 'kp_z', 'kv_z', 'ki_z')}
    o = d['ctrlOmarIndi']; m = dict(Pxy='Kpos_Px', Pz='Kpos_Pz', Dxy='Kpos_Dx', Dz='Kpos_Dz', Iz='Kpos_Iz', KRxy='KR_x', KRz='KR_z', Kwxy='Kw_x', Kwz='Kw_z', KIxy='KI_x')
    return {k: float(o[v]) for k, v in m.items()}


def cell_of(scen, idx): return study_cells('A4')[idx] if scen == 'A4' else tuning_cells(scen)[idx]


def metrics(tr, ref, sc):
    """tr: (n, >=20) trace in the model frame (t, p, v, q xyzw, w, ref p, ref v); ref: reference object (flatness attitude)."""
    t = tr[:, 0]; m = (t > config.SCORE_AFTER_S) & (t <= sc)
    rp = np.stack([np.interp(t, ref.time_s, ref.pos[:, j]) for j in range(3)], 1); rv = np.stack([np.interp(t, ref.time_s, ref.vel[:, j]) for j in range(3)], 1)
    e = tr[:, 1:4] - rp
    qref, _ = R.flat_ref(ref); idx = np.clip(np.searchsorted(ref.time_s, t), 0, len(ref.time_s) - 1)
    ea = C.att_err(tr[:, 7:11], qref[idx]); ang = np.degrees(np.arccos(np.clip(1 - ea, -1, 1)))
    hov = m & (np.linalg.norm(rv, axis=1) < 0.02); mov = m & ~hov
    r3 = lambda k: 100 * float(np.sqrt(np.mean(np.sum(e[k] ** 2, 1)))) if k.any() else float('nan')
    o = dict(pos=r3(m), z=100 * float(np.sqrt(np.mean(e[m, 2] ** 2))), xy=100 * float(np.sqrt(np.mean(np.sum(e[m, :2] ** 2, 1)))), att=float(np.sqrt(np.mean(ang[m] ** 2))),
             pos_hover=r3(hov), pos_move=r3(mov), att_hover=float(np.sqrt(np.mean(ang[hov] ** 2))) if hov.any() else float('nan'), att_move=float(np.sqrt(np.mean(ang[mov] ** 2))) if mov.any() else float('nan'),
             frac_hover=float(hov.sum() / max(m.sum(), 1)), gyro_xy=float(np.degrees(np.sqrt(np.mean(tr[m, 11] ** 2 + tr[m, 12] ** 2)))))
    b = np.floor(t[m]).astype(int); o['bins'] = {int(k): 100 * float(np.sqrt(np.mean(np.sum(e[m][b == k] ** 2, 1)))) for k in np.unique(b)}
    return o


def real_outputs(path, sc):
    d = pd.read_csv(path, comment='#'); p = [c.split('.')[0] for c in d.columns if c.endswith('.est_qx') and c.startswith('cf5')][0] + '.'
    t = d['t'].values; m = (t > 2.0) & (t <= sc); g = lambda n: d[p + n].values[m]
    return dict(thrust_mean=float(g('omar_thrust_si').mean()), thrust_std=float(g('omar_thrust_si').std()), tau_x_std=1e3 * float(g('omar_tau_x').std()), tau_y_std=1e3 * float(g('omar_tau_y').std()),
                gyro_raw_xy=float(np.sqrt(np.mean(g('gyro_x') ** 2 + g('gyro_y') ** 2))), vbat=float(d[p + 'vbat'].values[(t > 0) & (t <= sc) & (d[p + 'vbat'].values > 2.5)].mean()))


def main():
    folder = LOGS / ('FBL/%s' % VAR if CTRL == 'FBL' else CTRL) / ('round_%d' % RND); gains = gains_of(CTRL, KD81 / GROUP / ('round_%d' % RND) / 'gains.yaml')
    man = [f for f in json.load(open(folder / 'flights.json')) if f['role'] == 'tuning']; kd = json.load(open(KD_OVR)); out = dict(group=GROUP, folder=str(folder), gains=gains, flights={})
    for f in man:
        s = f['scenario']; cell = cell_of(s, f['cell']); ref = R.build(s, cell); sc = ref.scenario_s; t0 = time.time()
        g = U.ingest_flight(folder / f['file'], s, cell, top_from_log=False, rotate_deg=f.get('rotate_deg'), lag_s=f.get('lag_s'))
        ro = real_outputs(folder / f['file'], sc); rm = metrics(g['trace'], g['ref'], sc); rm.update(ro, round_rms3d_cm=g.get('rms3d_cm'), att_cost=g.get('att_cost'), usable=g.get('usable'))
        ovr = dict(kd, battery_voltage_v=ro['vbat'])
        if CTRL == 'FBL': ovr['ekf_phase_ms'] = 0.0
        rep = json.load(open(KD81 / GROUP / ('round_%d' % RND) / 'report.json')); psi = np.asarray(rep.get('psi_after_fit') or [0.0] * 4, float)
        fo = dict(ovr); fo['thrust_linear_gain'] = float(fo.get('thrust_linear_gain', 1.0) * np.exp(psi[0])); fo['motor_lag_ms'] = float(fo['motor_lag_ms'] * np.exp(psi[1])); fo['downwash_scale'] = float(fo['downwash_scale'] * np.exp(psi[2])); fo['plume_scale'] = float(fo['plume_scale'] * np.exp(psi[3]))
        if len(psi) > 4: fo['rpm_delay_ms'] = float(fo['rpm_delay_ms'] * np.exp(psi[4])); fo['rpm_delay_fractional'] = 1
        sims_fit = []
        for seed in SEEDS:          # the plant of the round's fitted beta (as the safety preview of that round's desk step)
            r = run_episode(EpisodeConfig(CTRL, s, cell, gains, 'nominal', seed, plant=config.plant_with(fo), noise=True, record_state=True))
            sm = metrics(r.state_trace, ref, sc); sm.update(stable=bool(r.stable), seed=seed); sims_fit.append(sm)
        plant = config.plant_with(ovr); sims = []
        for seed in SEEDS:
            r = run_episode(EpisodeConfig(CTRL, s, cell, gains, 'nominal', seed, plant=plant, noise=True, record_state=True, record_cmd=True))
            sm = metrics(r.state_trace, ref, sc); ct = r.cmd_trace; k = (ct[:, 0] > 2.0) & (ct[:, 0] <= sc)
            sm.update(stable=bool(r.stable), thrust_mean=float(ct[k, 1].mean()), thrust_std=float(ct[k, 1].std()), tau_x_std=1e3 * float(ct[k, 2].std()), tau_y_std=1e3 * float(ct[k, 3].std()), seed=seed)
            sims.append(sm)
        out['flights'][s] = dict(file=f['file'], cell=cell, real=rm, sim=sims, sim_fit=sims_fit, psi_fit=psi.tolist()); print('%s %s real %.2f (round %.2f) sim %s  %.0f s' % (GROUP, s, rm['pos'], rm['round_rms3d_cm'] or float('nan'), ' '.join('%.2f' % x['pos'] for x in sims), time.time() - t0) + '  fit-plant %s psi %s' % (' '.join('%.2f' % x['pos'] for x in sims_fit), np.round(psi, 3).tolist()), flush=True)
        if os.environ.get('GAP_ONE'): break
    json.dump(out, open(OUTF, 'w'), indent=1, default=float)


if __name__ == '__main__':
    main()
