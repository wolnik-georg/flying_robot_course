"""Data layer of the auto-tuning RESULTS meeting doc (DRAFT_autotuning_results): reads the stored round reports (pipeline values) and recomputes
every flight from the merged uSD file with separate arithmetic (no pipeline import).

Read only: the main folder (merged uSD flights, FBL gain files) and results/kd81 of the simulator worktree (round reports, previews).
Own recomputation per used flight (same definition as the pipeline, written out here):
  window  : scenario time t + lag_s in (2 s, scenario end]   (costs.py window(): 'task' window; lag_s = the stored frame lag of the flight, report.json flights[].frame.lag_s)
  position: logged estimator position x, y, z minus the logged setpoint ctrltarget_x, y, z  -> pos = mean ||e||^2 [m^2], 3-D RMS = 100 sqrt(pos) [cm]
  attitude: logged estimator quaternion est_q against the flatness attitude R* of the logged setpoint acceleration (F = a + g e_z, y_c = (0, 1, 0)),
            both turned into the model frame by the stored theta_deg  -> att = mean tr(I - R*^T R) / 2
  cost    : pos + att
The scenario ends are the durations of the flown tuning cells (reference.build(scenario, cell).scenario_s, read on 2026-12-07; CIRCLE / FIG8 = period + 2 s ramp).
"""
import json
import os
import re
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
WT = HERE.parents[2]
MAIN = Path(os.environ.get('FRC_MAIN', Path.home() / 'Desktop/flying_robot_course'))
S1GAP = Path(os.environ.get('FRC_S1GAP', Path.home() / 'Desktop/frc_desk_s1gap'))
KD = S1GAP / 'experiments/desk_s1_gap/results/kd81'
MERGED = MAIN / 'experiments/logs/usd_merged'
LAB_FBL = MAIN / 'experiments/diffcotune/lab_fbl'

SCEN = ['A1', 'A8', 'A4', 'CIRCLE', 'FIG8']
DOWNWASH = ['A1', 'A8', 'A4']                    # two-drone scenarios; CIRCLE and FIG8 are solo
SCENARIO_S = {'A1': 15.0, 'A8': 26.0, 'A4': 15.0, 'CIRCLE': 9.064926, 'FIG8': 11.064486}
SCORE_AFTER_S = 2.0

# key, label, state dir in results/kd81, merged-flight folder of round n, colour (S0-S3 as in docs/meetings/2026-11-26)
# S5 / S6 = the variants restarted from round 0 on 7 Dec (C_D 0.50, S6 with the retrained net, KD_ROUNDS.md); the pre-refit FBLrom / FBLboth rounds are not read.
# valid_from = first desk step whose preview is valid (S4: steps before the variant fix b3b88c51 flew the wrong variant; S5 / S6 restarted after the fix)
CTRL = [
    dict(key='S0', label='S0 geometric', state='S0', color='#2a6fdb'),
    dict(key='S1', label='S1 INDI', state='S1', color='#d9480f'),
    dict(key='S2', label='S2 geometric + NS2', state='S2', color='#0f9d76'),
    dict(key='S3', label='S3 INDI + NS2', state='S3', color='#8e44c9'),
    dict(key='S4', label='S4 Nominal-FBL', state='FBLbase', fbl='base', color='#8a6d1c', valid_from=2),
    dict(key='S5', label='S5 ROM-FBL', state='FBLrom_cd050', fbl='rom_cd050', color='#c2255c', valid_from=0),
    dict(key='S6', label='S6 ROM + Learned-FBL', state='FBLboth_cd050_nnr01', fbl='both_cd050_nnr01', color='#495057', valid_from=0),
]
RESTART = [dict(key='S5', state='FBLrom_cd050', fbl='rom_cd050'), dict(key='S6', state='FBLboth_cd050_nnr01', fbl='both_cd050_nnr01')]
BY = {c['key']: c for c in CTRL}
# FBL previews made before the variant fix b3b88c51 are not valid (KD_ROUNDS.md "Preview validity"): the first valid desk steps are the round-2 steps (gains of round 3)
FBL_FIRST_VALID_PREVIEW_STEP = 2


def flight_dir(c, n):
    if 'fbl' in c:
        return MERGED / 'rounds_kd/FBL' / c['fbl'] / ('round_%d' % n)
    # round 0 of S0-S3 = the default-gain flights of 21 Nov, stored only in the old folder (REPORT_80 section 1); nothing else is read from there
    return MERGED / ('rounds' if n == 0 else 'rounds_kd') / c['key'] / ('round_%d' % n)


def _rz(th):
    return np.array([[np.cos(th), -np.sin(th), 0], [np.sin(th), np.cos(th), 0], [0, 0, 1.0]])


def _rot(q):                                      # rows (x, y, z, w) -> (n, 3, 3)
    q = q / np.linalg.norm(q, axis=1, keepdims=True); x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], 1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], 1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1)], 1)


WANT = ('x', 'y', 'z', 'ctrltarget_x', 'ctrltarget_y', 'ctrltarget_z', 'ctrltarget_ax', 'ctrltarget_ay', 'ctrltarget_az',
        'est_qw', 'est_qx', 'est_qy', 'est_qz', 'locsrv_x', 'locsrv_y', 'locsrv_z')


def own_flight(path, scen, frame):
    """Own recomputation of one flight (see the module text). Bottom drone = cf5 (the drone that carries the tuned gains)."""
    head = None
    with open(path) as f:
        for line in f:
            if not line.startswith('#'):
                head = line.strip().split(','); break
    pres = sorted({h[:-1] for h in head if re.match(r'^cf5_[^.]*\.x$', h)})          # bottom drone = cf5; the tag after cf5_ is the scenario name (old round-0 files: e.g. A1b)
    assert len(pres) == 1, (path, pres)
    pre = pres[0]
    cols = ['t'] + [pre + k for k in WANT if pre + k in head]
    df = pd.read_csv(path, comment='#', usecols=cols)
    g = lambda k: df[pre + k].values
    t = df['t'].values + frame.get('lag_s', 0.0)
    m = (t > SCORE_AFTER_S) & (t <= SCENARIO_S[scen])
    e = np.stack([g('x') - g('ctrltarget_x'), g('y') - g('ctrltarget_y'), g('z') - g('ctrltarget_z')], 1)[m]
    pos = float((e ** 2).sum(1).mean())
    R3 = _rz(np.radians(frame.get('theta_deg', 0.0)))
    a = np.stack([g('ctrltarget_ax'), g('ctrltarget_ay'), g('ctrltarget_az')], 1)[m] @ R3.T
    F = a + np.array([0, 0, 9.81]); yc = np.array([0.0, 1.0, 0.0])
    nrm = lambda v: v / np.linalg.norm(v, axis=1, keepdims=True)
    xb = nrm(np.cross(np.broadcast_to(yc, F.shape), F)); yb = nrm(np.cross(F, xb)); zb = np.cross(xb, yb)
    Rs = np.stack([xb, yb, zb], 2)
    Rm = R3 @ _rot(np.stack([g('est_qx'), g('est_qy'), g('est_qz'), g('est_qw')], 1)[m]) @ R3.T
    att = float(((3.0 - np.einsum('nij,nij->n', Rs, Rm)) / 2.0).mean())
    out = dict(pos=pos, att=att, cost=pos + att, rms3d_cm=100 * pos ** 0.5, z_max_cm=100 * float(np.abs(e[:, 2]).max()), n=int(m.sum()))
    if pre + 'locsrv_x' in head:                 # the same error with the motion-capture position instead of the estimator position (information)
        em = np.stack([g('locsrv_x') - g('ctrltarget_x'), g('locsrv_y') - g('ctrltarget_y'), g('locsrv_z') - g('ctrltarget_z')], 1)[m]
        em = em[~np.isnan(em).any(1)]
        out['rms3d_mocap_cm'] = 100 * float((em ** 2).sum(1).mean()) ** 0.5
    return out


def preview_per_scenario(text):
    """PREVIEW text -> {scenario: (new mean over the seeds, best mean over the seeds)} in cm."""
    out = {}
    for line in text.splitlines():
        mm = re.match(r'\s+(\w+)\s+new:\s*(.*?)\s+best:\s*(.*)$', line)
        if mm:
            f = lambda s: float(np.mean([float(x) for x in re.findall(r'([0-9.]+) cm', s)]))
            out[mm.group(1)] = (f(mm.group(2)), f(mm.group(3)))
    return out


def load_controller(c, log=print, last=9):
    """Rounds 0 .. last of one controller (last = freeze of the doc: later rounds are not read)."""
    rounds = {}
    for n in range(last + 1):
        rp = KD / c['state'] / ('round_%d' % n) / 'report.json'
        if not rp.exists():
            continue
        rep = json.load(open(rp)); fd = flight_dir(c, n)
        listed = {f['file'] for f in json.load(open(fd / 'flights.json'))} if (fd / 'flights.json').exists() else None
        fl = []
        for f in rep['flights']:
            if not f['used']:
                continue
            assert (fd / f['file']).exists(), 'missing flight file %s' % (fd / f['file'])
            assert listed is None or f['file'] in listed, 'file %s not in flights.json of %s' % (f['file'], fd)
            own = own_flight(fd / f['file'], f['scenario'], f['frame'])
            fl.append(dict(scenario=f['scenario'], file=f['file'], attempt=f['attempt'], pipe=dict(rms3d_cm=f['rms3d_cm'], pos=f['pos_cost_m2'], att=f['att_cost'], cost=f['cost_m2']), own=own,
                           voltage=rep.get('flight_voltage_v', {}).get(f['scenario'])))
        assert sorted(x['scenario'] for x in fl) == sorted(SCEN), (c['key'], n, [x['scenario'] for x in fl])
        mean = lambda k, src: float(np.mean([x[src][k] for x in fl]))
        r = dict(round=n, flights=fl, folder=str(fd.relative_to(MAIN)),
                 pipe=dict(rms3d_cm=rep['real']['rms3d_cm'], cost=rep['real']['cost'], pos=rep['real']['pos_cost'], att=rep['real']['att_cost']),
                 # round value as the pipeline defines it: cost / parts = mean over the 5 flights, 3-D RMS = 100 sqrt(mean position part) (RMS over the 5 flights, not the mean of the 5 RMS values)
                 own=dict(rms3d_cm=100 * mean('pos', 'own') ** 0.5, cost=mean('cost', 'own'), pos=mean('pos', 'own'), att=mean('att', 'own'), mean_of_rms_cm=mean('rms3d_cm', 'own')),
                 mean_of_rms_cm=mean('rms3d_cm', 'pipe'),
                 keep_best_round=rep['keep_best']['round'], keep_best_rms=rep['keep_best']['rms3d_cm'], keep_best_cost=rep['keep_best']['cost'],
                 crashed=rep['real']['crashed'], floor=rep['real']['floor'])
        if rep.get('preview'):
            pv = rep['preview']
            ptxt = (KD / c['state'] / ('round_%d' % (n + 1)) / 'PREVIEW.txt')
            r['preview'] = dict(new=pv['mean_rms_cm']['new'], best=pv['mean_rms_cm']['best'], passed=pv['passed'], per=preview_per_scenario(pv['text']),
                                txt_matches=bool(ptxt.exists() and ('new set %.2f cm, best flown set %.2f cm' % (pv['mean_rms_cm']['new'], pv['mean_rms_cm']['best'])) in ptxt.read_text()))
        if rep.get('tune') and rep['tune'].get('J_best') is not None:          # cost of the flown set (J0) and of the new set (J_best) in the tuning model, stored by the desk step
            r['tune'] = dict(J0=rep['tune']['J0'], J_best=rep['tune']['J_best'])
        rounds[n] = r
        log('%s round %d: own %.2f cm / cost %.5f, pipeline %.2f cm / %.5f' % (c['key'], n, r['own']['rms3d_cm'], r['own']['cost'], r['pipe']['rms3d_cm'], r['pipe']['cost']))
    return rounds


def fbl_round0_gains():
    """kp / kv / ki of the round-0 gain files of the three flown FBL variants (text parse of gains.yaml)."""
    out = {}
    for c in CTRL:
        if 'fbl' in c:
            txt = (LAB_FBL / c['state'] / 'round_0' / 'gains.yaml').read_text()
            out[c['key']] = {k: float(v) for k, v in re.findall(r'^\s+(k[pvi]_(?:xy|z)|cd):\s*([0-9.eE+-]+)', txt, re.M)}
    return out


def restart_state():
    out = {}
    for r in RESTART:
        flown = sorted(int(p.name.split('_')[1]) for p in (MERGED / 'rounds_kd/FBL' / r['fbl']).glob('round_[0-9]*')) if (MERGED / 'rounds_kd/FBL' / r['fbl']).exists() else []
        rep = sorted(int(p.parent.name.split('_')[1]) for p in (KD / r['state']).glob('round_[0-9]*/report.json'))
        out[r['key']] = dict(state=r['state'], rounds_flown=flown, rounds_with_report=rep)
    return out
