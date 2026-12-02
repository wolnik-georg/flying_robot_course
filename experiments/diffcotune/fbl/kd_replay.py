#!/usr/bin/env python3
"""FBL replay on the candidate simulator KD (not frozen) against the old base and the real flights (uSD logs only).
Nothing is written into the audit worktree: its frsim is imported read-only (no bytecode), the FBL firmware build of the FBL checkout is used (FRSIM_FIRMWARE_BUILD).
Configs (frsim Plant): OLD = CALIBRATED_PLANT (the old base, no overrides); KD = plant_with(KD_frsim_overrides.json); KDv = KD with battery_voltage_v = mean logged voltage of the flight; KDj = KDv with inertia_scale 1.445 (diagnostic).
KD for FBL has ekf_on removed (the frsim EKF model raises for FBL, episode.py:130).
Per flight (cell from the flight's meta.json params) x config x 3 noise seeds: position rms (3-D, cm, scenario time 2 s .. scenario end, against the logged setpoint / the sim reference),
attitude rms (sqrt(mean(roll^2 + pitch^2)), deg), oscillation detector (2-6 Hz band, max over 2 s windows; flagged = att >= 13.5 deg and rate >= 262 deg/s), tilt max, crash (tilt >= 45 deg in the
window or fbl_tripped), floor (z < 0.05 m inside the window).
  python3 kd_replay.py run [--procs 3] ; python3 kd_replay.py table"""
import os, sys, json, glob, time, argparse
from pathlib import Path
sys.dont_write_bytecode = True
os.environ.setdefault('OMP_NUM_THREADS', '1')
AUD = Path('/home/georg/Desktop/frc_desk_audit')
FBLC = Path('/home/georg/Desktop/flying_robot_course_fbl')
REPO = Path('/home/georg/Desktop/flying_robot_course')
os.environ['FRSIM_FIRMWARE_BUILD'] = str(FBLC / 'simulator/_build/crazyflie-firmware/build')
for p in (os.environ.get('F4_SIM', str(AUD / 'simulator')), str(AUD / 'experiments/desk_s1_gap')):   # F4_SIM = scratch copy of the audit frsim with the opt-in FBL estimator path (kd_fbl_ekf.patch)
    if p not in sys.path: sys.path.insert(0, p)
import numpy as np, pandas as pd
HERE = Path(__file__).resolve().parent
OUT = HERE / 'kd_replay'
KD_OVR = AUD / 'experiments/desk_s1_gap/KD_frsim_overrides.json'
BANKS = [('10-24 pre-rebuild', 'bank_fbl_2026-10-24'), ('10-24 pre-rebuild', 'bank_fbl2_2026-10-24'), ('10-24 pre-rebuild', 'bank_fbl3_2026-10-24'),
         ('10-26 final', 'bank_fbl_b1_ours_2026-10-26'), ('10-26 final', 'bank_fbl_bV_learned_2026-10-26')]
SEEDS = (0, 1, 2); CONFIGS = ('OLD', 'KD', 'KDv', 'KDj'); OSC_ATT, OSC_RATE = 13.5, 262.0
CELLKEYS = {'A1': ('dz', 'hold'), 'A8': ('dz', 'span', 'duration', 'settle', 'passes'), 'A4': ('dz', 'offset', 'speed', 'axis', 'motion')}


def flights():
    for fw, b in BANKS:
        for f in json.load(open(REPO / 'experiments/logs' / b / 'training_manifest.json'))['flights']:
            meta = json.load(open(REPO / 'experiments/logs' / ('%s_%s_%s.meta.json' % (f['scenario'], f['date'], f['stamp']))))
            yield dict(fw=fw, bank=b, stamp=f['stamp'], folder=f['folder'], scen=f['scenario'], path=str(REPO / f['path']), cell={k: meta['params'][k] for k in CELLKEYS[f['scenario']]})


def eul(q):
    from scipy.spatial.transform import Rotation
    e = Rotation.from_quat(q).as_euler('xyz', degrees=True); return e[:, 0], e[:, 1]


def metrics(t, pos, ref, q, wx_dps, wy_dps, scen_s, trip_t=None):
    """all arrays on a common scenario-time axis t; window 2 s < t <= scen_s (cut at a trip)."""
    import hold_out as H
    end = scen_s if trip_t is None else min(scen_s, trip_t)
    m = (t > 2.0) & (t <= end)
    rx, ry = eul(q)
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q[:, 0] ** 2 + q[:, 1] ** 2), -1, 1)))
    if m.sum() < 50 or ((t > 0) & (t <= end + 1e-9)).sum() < 50:     # crashed before the scoring window (takeoff / hold): no window metrics
        return dict(pos_rms_cm=float('nan'), z_rms_cm=float('nan'), xy_rms_cm=float('nan'), att_rms_deg=float('nan'), tilt_max_deg=float(tilt.max()), det_att_deg=float('nan'), det_rate_dps=float('nan'),
                    osc_flag=False, crash=True, floor=False, early_crash=True)
    o = dict(pos_rms_cm=100 * float(np.sqrt(np.mean(np.sum((pos[m] - ref[m]) ** 2, 1)))), z_rms_cm=100 * float(np.sqrt(np.mean((pos[m, 2] - ref[m, 2]) ** 2))),
             xy_rms_cm=100 * float(np.sqrt(np.mean(np.sum((pos[m, :2] - ref[m, :2]) ** 2, 1)))),
             att_rms_deg=float(np.sqrt(np.mean(rx[m] ** 2 + ry[m] ** 2))), tilt_max_deg=float(tilt[(t > 0) & (t <= end + 1e-9)].max()))
    d = H.detector(t, rx, ry, wx_dps, wy_dps, end)
    o.update(det_att_deg=d['det_att_deg'], det_rate_dps=d['det_rate_dps'], osc_flag=bool(d['det_att_deg'] >= OSC_ATT and d['det_rate_dps'] >= OSC_RATE),
             crash=bool(o['tilt_max_deg'] >= 45.0), floor=bool(pos[m, 2].min() < 0.05))
    return o


def scen_len(scen, cell):
    from frsim.scenarios import Motion
    from frsim.flightplan import FlightPlan
    return float(FlightPlan(Motion(scen, cell)).scenario_s)


def real(fl):
    d = pd.read_csv(fl['path'], comment='#'); p = [c.split('.')[0] for c in d.columns if c.endswith('.est_qx') and c.startswith('cf5')][0] + '.'
    t = d['t'].values; g = lambda n: d[p + n].values
    pos = np.c_[g('x'), g('y'), g('z')]; ref = np.c_[g('ctrltarget_x'), g('ctrltarget_y'), g('ctrltarget_z')]
    q = np.c_[g('est_qx'), g('est_qy'), g('est_qz'), g('est_qw')]
    trip = (g('fbl_tripped') > 0) if (p + 'fbl_tripped') in d else np.zeros(len(t), bool); tt = float(t[np.argmax(trip)]) if trip.any() else None
    sc = scen_len(fl['scen'], fl['cell'])
    o = metrics(t, pos, ref, q, g('gyro_x'), g('gyro_y'), sc, tt)
    vb = g('vbat'); mm = (t > 0) & (t <= sc) & (vb > 2.5)
    o.update(tripped=bool(trip.any()), trip_t=tt, vbat_mean=float(vb[mm].mean()), sc_s=sc, t_end=float(t[-1]))
    return o


def block_of(stamp):
    m = 60 * int(stamp[:2]) + int(stamp[3:5])
    return 'preset1' if m < 14 * 60 + 40 else 'kr05' if m < 14 * 60 + 52 else 'xy07'


def _prio():     # hold_out -> common.py inserts the unpatched audit simulator at sys.path[0]; with F4_SIM set the patched copy must stay first
    p = os.environ.get('F4_SIM')
    if p and 'frsim' not in sys.modules:
        while p in sys.path: sys.path.remove(p)
        sys.path.insert(0, p)


def sim_job(a):
    _prio()
    fl, cfg, seed, vb = a
    asflown = fl['fw'].startswith('10-24') and cfg.endswith('_af')
    cfg = cfg[:-3] if asflown else cfg
    if asflown:   # the 10-24 firmware as flown: Eq. 19 P-only body-rate loop (inner 0), ROM only (nn_en 0), controller inertia 2.395e-5, gain block by time (analysis/fbl_flight_overview.py)
        from frsim import controllers as _C
        _orig = _C.configure; _blk = block_of(fl['stamp'])
        def _conf(fw, omar, controller, gains):
            _orig(fw, omar, controller, gains)
            omar.fbl.inner = 0; omar.fbl.nn_en = 0; omar.fbl.J.x, omar.fbl.J.y, omar.fbl.J.z = 2.395e-5, 2.395e-5, 3.235e-5
            if _blk == 'kr05': omar.fbl.kr_xy *= 0.5; omar.fbl.kr_z *= 0.5
            if _blk == 'xy07':
                for n_ in ('kp_xy', 'kv_xy', 'ki_xy'): setattr(omar.fbl, n_, 0.7 * getattr(omar.fbl, n_))
        _C.configure = _conf
    from frsim import config
    from frsim.episode import EpisodeConfig, run_episode
    ovr = {} if cfg in ('OLD', 'OLDj') else json.load(open(KD_OVR))
    if cfg == 'KDe': os.environ['FRSIM_FBL_EKF'] = '1'   # F4: FBL on the S0-S3 estimator path (needs F4_SIM)
    else: ovr.pop('ekf_on', None)   # the frsim EKF model runs only for S0-S3 (episode.py:130 raises for FBL): KD for FBL = KD without the estimator model
    if cfg in ('KDv', 'KDj'): ovr = dict(ovr, battery_voltage_v=vb)
    if cfg == 'KDj': ovr['inertia_scale'] = 2.395e-5 / 1.6571710e-5   # diagnostic: plant inertia = Busetto 2.395e-5 instead of 1.8 x the controller's
    plant = config.CALIBRATED_PLANT if cfg == 'OLD' else config.plant_with(dict(ovr, inertia_scale=2.395e-5 / 1.6571710e-5)) if cfg == 'OLDj' else config.plant_with(ovr)
    r = run_episode(EpisodeConfig('FBL', fl['scen'], fl['cell'], {}, 'nominal', seed, plant=plant, noise=True, record_state=True))
    s = r.state_trace; sc = scen_len(fl['scen'], fl['cell']); t = s[:, 0]
    o = metrics(t, s[:, 1:4], s[:, 14:17], s[:, 7:11], np.degrees(s[:, 11]), np.degrees(s[:, 12]), sc)
    o.update(frsim_stable=bool(r.stable), crash_time_s=r.crash_time_s, frsim_xrms=r.x_rms_cm, frsim_yrms=r.y_rms_cm, frsim_zrms=r.z_rms_cm)
    return dict(folder=fl['folder'], cfg=cfg + ('_af' if asflown else ''), seed=seed, **o)


def run_f4(procs, cfgs, name):
    import multiprocessing as mp
    OUT.mkdir(exist_ok=True); fls = [f for f in flights() if f['fw'] == '10-26 final']; real_ = {f['folder']: real(f) for f in fls}
    jobs = [(fl, c, s, real_[fl['folder']]['vbat_mean']) for fl in fls for c in cfgs for s in SEEDS]; res = []
    with mp.get_context('spawn').Pool(procs, maxtasksperchild=20) as pool:
        for r in pool.imap_unordered(sim_job, jobs, chunksize=1): res.append(r)
    json.dump(dict(real=real_, sim=res), open(OUT / name, 'w'), indent=1); print('done', len(res))


def run(procs, af_only=False):
    import multiprocessing as mp
    OUT.mkdir(exist_ok=True); fls = list(flights()); res = {'real': {}, 'sim': []}
    for fl in fls: res['real'][fl['folder']] = dict(fw=fl['fw'], bank=fl['bank'], scen=fl['scen'], cell=fl['cell'], **real(fl))
    print('real flights: %d' % len(fls), flush=True)
    jobs = [] if af_only else [(fl, c, s, res['real'][fl['folder']]['vbat_mean']) for fl in fls for c in CONFIGS for s in SEEDS]
    if af_only: res['sim'] = [r for r in json.load(open(OUT / 'replay.json'))['sim'] if not r['cfg'].endswith('_af')]
    jobs += [(fl, c, s, res['real'][fl['folder']]['vbat_mean']) for fl in fls if fl['fw'].startswith('10-24') for c in ('OLDj_af', 'KD_af', 'KDj_af') for s in SEEDS]
    t0 = time.time()
    with mp.get_context('spawn').Pool(procs, maxtasksperchild=20) as pool:
        for i, r in enumerate(pool.imap_unordered(sim_job, jobs, chunksize=1)):
            res['sim'].append(r)
            if i % 10 == 0: print('%d/%d  %.0f s' % (i + 1, len(jobs), time.time() - t0), flush=True)
    json.dump(res, open(OUT / 'replay.json', 'w'), indent=1)
    print('done %.0f s' % (time.time() - t0))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('cmd'); ap.add_argument('--procs', type=int, default=3); ap.add_argument('--af-only', action='store_true'); a = ap.parse_args()
    if a.cmd == 'run': run(a.procs, a.af_only)
    if a.cmd == 'f4': run_f4(a.procs, ('KD', 'KDe'), 'replay_f4_estimator.json')


def table():
    res = json.load(open(OUT / 'replay.json')); sim = pd.DataFrame(res['sim']); rows = []
    sets = {'10-24 pre-rebuild': ('OLDj_af', 'KD_af', 'KDj_af'), '10-26 final': ('OLD', 'KD', 'KDj')}
    for f, r in res['real'].items():
        cell = r['scen'] + (' off%.3g' % r['cell']['offset'] if r['scen'] == 'A4' else '')
        row = dict(fw=r['fw'], flight=f[:2] + f[2:].replace('_2026-', ' ')[:16], cell=cell, real_pos=r['pos_rms_cm'], real_att=r['att_rms_deg'], real_det='%.1f/%.0f%s' % (r['det_att_deg'], r['det_rate_dps'], '*' if r['osc_flag'] else ''),
                   real_tilt=r['tilt_max_deg'], real_crash=int(r['crash'] or r['tripped']), real_flag=int(r['osc_flag']), real_floor=int(r['floor']))
        for c, lab in zip(sets[r['fw']], ('A', 'B', 'C')):          # A = old base, B = KD, C = KD with Busetto inertia (diagnostic)
            s = sim[(sim.folder == f) & (sim.cfg == c)]
            row.update({lab + '_pos': s.pos_rms_cm.mean(), lab + '_att': s.att_rms_deg.mean(), lab + '_tilt': s.tilt_max_deg.mean(), lab + '_det': '%.1f/%.0f' % (s.det_att_deg.mean(), s.det_rate_dps.mean()),
                        lab + '_flag': int(s.osc_flag.sum()), lab + '_crash': int(s.crash.sum()), lab + '_floor': int(s.floor.sum())})
        rows.append(row)
    T = pd.DataFrame(rows); T.to_csv(OUT / 'table_per_flight.csv', index=False)
    pd.set_option('display.width', 260); pd.set_option('display.max_columns', 60)
    for fw, g in T.groupby('fw'):
        print('\n== %s (n=%d real flights; A = old base, B = KD, C = KD + inertia 2.395e-5; sim = mean of 3 seeds, flag / crash / floor = seeds of 3)' % (fw, len(g)))
        print(g[['flight', 'cell', 'real_pos', 'real_att', 'real_det', 'real_tilt', 'real_crash', 'A_pos', 'A_att', 'A_det', 'A_flag', 'A_crash', 'B_pos', 'B_att', 'B_det', 'B_flag', 'B_crash', 'C_pos', 'C_att', 'C_flag', 'C_crash']].round(2).to_string(index=False))
        by = g.groupby('cell')[['real_pos', 'real_att', 'real_tilt', 'real_crash', 'real_flag', 'A_pos', 'A_att', 'A_tilt', 'A_crash', 'A_flag', 'B_pos', 'B_att', 'B_tilt', 'B_crash', 'B_flag', 'C_pos', 'C_att', 'C_crash', 'C_flag']].mean()
        print('-- per cell (mean over flights; crash / flag columns = mean count per flight)'); print(by.round(2).to_string())

if __name__ == '__main__' and a.cmd == 'table': table()
