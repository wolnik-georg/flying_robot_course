#!/usr/bin/env python3
"""Step 2: raw-uSD checks that need the repo's raw decoder (flying_drone_stack/tools/decode_usd_log.load), standalone so that the audit
worktree's own `common` module can be imported (name clash with this package's common.py):
  a) gain ladder of 2026-11-30 (S1, CIRCLE solo): detector per rung with the lab tool t74_ladder_analysis.analyse (frozen audit copy, read only),
     rung identified by the logged KR_x of the file itself;
  b) round 5 of S0 and S2 (2026-11-22): per raw cf5 file the duration, tilt, height, motor command and 2-6 Hz content;
  c) gains logged in the uSD of the chirp flights of 2026-11-28 (the only tuning-set flights whose gains are in the uSD).
Writes out/raw_checks.json."""
import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
MAIN = Path(os.environ.get('FRC_MAIN', Path.home() / 'Desktop/flying_robot_course'))
AUDIT = Path(os.environ.get('FRC_AUDIT', Path.home() / 'Desktop/frc_desk_audit'))
RAW = MAIN / 'experiments/logs/usd_raw'
D = AUDIT / 'experiments/desk_s1_gap'
os.chdir(D); sys.path.insert(0, str(D)); sys.path.insert(0, str(MAIN / 'flying_drone_stack/tools'))
import warnings  # noqa: E402
warnings.filterwarnings('ignore')
import decode_usd_log as DL  # noqa: E402
import t74_ladder_analysis as T  # noqa: E402
import hold_out as H  # noqa: E402
import yaml  # noqa: E402


def sha(p):
    return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def load(p):
    import contextlib, io
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return DL.load(str(p))


def tilt_of(Dd):
    q = np.stack([np.asarray(Dd['est_q' + k], float) for k in 'xyzw'], 1); q = q / np.linalg.norm(q, axis=1, keepdims=True)
    return np.degrees(np.arccos(np.clip(1 - 2 * (q[:, 0] ** 2 + q[:, 1] ** 2), -1, 1)))


out = {}
# ---- a) ladder
g1 = yaml.safe_load(open(MAIN / 'experiments/diffcotune/lab/S1_v1/round_1/gains.yaml'))['robots']['cf5']['firmware_params']['ctrlOmarIndi']
g2 = yaml.safe_load(open(MAIN / 'experiments/diffcotune/lab/S1_v1/round_2/gains.yaml'))['robots']['cf5']['firmware_params']['ctrlOmarIndi']
lad = []
for f in sorted((RAW / '2026-11-30').glob('ladder*.bin')):
    Dd = load(f); kr = float(np.median(np.asarray(Dd['ctrlOmarIndi.KR_x'], float))); kw = float(np.median(np.asarray(Dd['ctrlOmarIndi.Kw_x'], float)))
    z = np.asarray(Dd['z'], float); t = np.asarray(Dd['t'], float)
    tfrac = (kr - g1['KR_x']) / (g2['KR_x'] - g1['KR_x'])
    row = dict(file=f.name, sha256=sha(f), KR_x_logged=kr, Kw_x_logged=kw, t_rung=tfrac, duration_s=float(t[-1] - t[0]), z_max=float(np.nanmax(z)))
    if np.nanmax(z) > 0.5 and (t[-1] - t[0]) > 12:
        a = T.analyse(str(f)); row.update(det_att=a['det_att'], det_rate=a['det_rate'], flag=a['flag'], hold_gyro=a['hold_gyro'], tilt_max=a['tilt_max'], trip25=a['trip25'], vbat=a['vbat'], flight=True)
    else:
        row['flight'] = False
    lad.append(row); print('ladder', {k: (round(v, 5) if isinstance(v, float) else v) for k, v in row.items() if k != 'sha256'}, flush=True)
out['ladder'] = lad
out['ladder_gains'] = dict(r1_KR_x=g1['KR_x'], r2_KR_x=g2['KR_x'], r1_Kw_x=g1['Kw_x'], r2_Kw_x=g2['Kw_x'])

# ---- b) round 5
r5 = []
for folder in ('cf5_S0r5', 'cf5_S2r5'):
    for f in sorted((RAW / '2026-11-21' / folder).glob('thesis*')):
        if f.stat().st_size == 0:
            r5.append(dict(folder=folder, file=f.name, empty=True)); continue
        Dd = load(f); t = np.asarray(Dd['t'], float); t = t - t[0]; tilt = tilt_of(Dd); z = np.asarray(Dd['z'], float)
        mot = np.mean([np.asarray(Dd['motor_m%d' % i], float) for i in (1, 2, 3, 4)], 0); on = mot > 1000
        gx, gy = np.asarray(Dd['gyro_x'], float), np.asarray(Dd['gyro_y'], float)
        row = dict(folder=folder, file=f.name, sha256=sha(f), duration_s=float(t[-1]), motors_on_s=float(on.sum() * np.median(np.diff(t))), tilt_max=float(np.nanmax(tilt)),
                   tilt_median=float(np.nanmedian(tilt)), z_max=float(np.nanmax(z)), tilt_over25_s=float(((tilt > 25) & on).sum() * np.median(np.diff(t))),
                   gyro_xy_p99=float(np.percentile(np.hypot(gx, gy)[on], 99)) if on.sum() > 500 else 0.0)
        if on.sum() > 2500:
            tt = t[on]; tu = np.arange(tt[0], tt[-1], 0.002); v = np.interp(tu, tt, gx[on]); v = v - v.mean(); F = np.abs(np.fft.rfft(v * np.hanning(len(v)))); fr = np.fft.rfftfreq(len(v), 0.002)
            k = (fr >= 1.5) & (fr <= 12); row['gyro_x_peak_hz'] = float(fr[k][np.argmax(F[k])])
            first = np.flatnonzero(tilt > 120); row['t_tilt_over_120'] = float(t[first[0]]) if len(first) else None
        r5.append(row); print('round5', {k: (round(v, 2) if isinstance(v, float) else v) for k, v in row.items() if k != 'sha256'}, flush=True)
out['round5'] = r5

# ---- c) gains in the chirp logs against the v2.1 round-1 gain files
ch = []
for f in sorted((RAW / '2026-11-28').glob('cf5_chirp_F*.bin')):
    if f.stat().st_size == 0:
        continue
    Dd = load(f); row = dict(file=f.name, sha256=sha(f), KR_x_logged=float(np.median(np.asarray(Dd['ctrlOmarIndi.KR_x'], float))), Kw_x_logged=float(np.median(np.asarray(Dd['ctrlOmarIndi.Kw_x'], float))))
    ch.append(row); print('chirp', row['file'], row['KR_x_logged'], row['Kw_x_logged'], flush=True)
out['chirp_gains'] = ch
out['v21_r1_gains'] = {}
for s in ('S0', 'S1', 'S3'):
    g = yaml.safe_load(open(MAIN / ('experiments/diffcotune/lab/v21/%s/round_1/gains.yaml' % s)))['robots']['cf5']['firmware_params']['ctrlOmarIndi']
    out['v21_r1_gains'][s] = dict(KR_x=g['KR_x'], Kw_x=g['Kw_x'])
# ---- d) the 2-6 Hz detector (hold_out.detector, the function of the freeze check) on the real merged flights of the S1 / S3 hold-out sets and of S0 / S2 v2.1
det = []
sets = [(n, rd) for n, c, gp, rd, b in H.ALL if rd is not None] + [('%s v21 r%d' % (c, r), ('rounds/%s/round_0' % c) if r == 0 else 'rounds_v21/%s/round_%d' % (c, r)) for c in ('S0', 'S2') for r in (0, 1, 2, 3)]
for name, rd in sets:
    for sc in H.SCENS5:
        fn = sc + '.csv'
        if name in ('S0 v21 r0',) and sc in ('A1', 'A4'):
            fn = sc + '_att2.csv'          # round.py's pick for S0 round 0 (attempt 1 not usable)
        try:
            import pandas as pd
            df = pd.read_csv(H.LOG + rd + '/' + fn, comment='#'); p = 'cf5_%s.' % sc; q = [df[p + 'est_q' + k].values for k in 'xyzw']; rx, ry = H.eul(*q)
            o = H.detector(df['t'].values, rx, ry, df[p + 'gyro_x'].values, df[p + 'gyro_y'].values, T.C.scenario_s(sc))
            det.append(dict(set=name, scen=sc, file=rd + '/' + fn, **o))
        except Exception as e:
            det.append(dict(set=name, scen=sc, file=rd + '/' + fn, error=repr(e)[:200]))
out['real_detector'] = det
print('real detector rows', len(det), 'errors', sum('error' in d for d in det), flush=True)

# ---- e) traces for the failure plot: S2 round 5 A8 (thesis39) and S0 round 5 CIRCLE attempt (thesis34)
tr = {}
for key, p in (('S2r5_A8', RAW / '2026-11-21/cf5_S2r5/thesis39'), ('S0r5_th34', RAW / '2026-11-21/cf5_S0r5/thesis34'), ('S2r5_A1', RAW / '2026-11-21/cf5_S2r5/thesis37')):
    Dd = load(p); t = np.asarray(Dd['t'], float); tr[key + '_t'] = t - t[0]; tr[key + '_tilt'] = tilt_of(Dd); tr[key + '_z'] = np.asarray(Dd['z'], float)
    tr[key + '_motor'] = np.mean([np.asarray(Dd['motor_m%d' % i], float) for i in (1, 2, 3, 4)], 0)
(HERE / 'out').mkdir(exist_ok=True)
np.savez_compressed(HERE / 'out/round5_traces.npz', **tr)
json.dump(out, open(HERE / 'out/raw_checks.json', 'w'), indent=1, sort_keys=True, default=float)
