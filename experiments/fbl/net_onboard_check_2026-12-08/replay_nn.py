#!/usr/bin/env python3
"""Desk check 2026-12-08, point 1: replay of the flown FBL law (host build of the same controller_omar_indi.c / fbl_law.c / fbl_residual.c + the refit net weights, bindings of this worktree) on the LOGGED inputs
of rounds_kd/FBL/{both_cd050_nnr01, rom_cd050}/round_{0,1}, twice (nn_en 1 and nn_en 0), compared with the logged thrust command omar_thrust_si of the bottom drone (cf5).
Inputs per 2 ms row: logged x y z vx vy vz, est_q*, roll/pitch/yaw_deg, gyro_*, ctrltarget_* (position, velocity, acceleration), jerk = numerical derivative of the logged ctrltarget acceleration.
Peer (A1/A4/A8): the other drone's logged position (cf_second_<S>.x/y/z, its own estimate) is fed every 10 ms (5 rows) with timestamp in ms = 2*row, the sim's rule; peer count 1. Solo CIRCLE/FIG8: peer count 0.
Gains of the round from lab_fbl/<dir>/round_<r>/gains.yaml (kp/kv/ki, cd, dw_en); nn_en is set by this script (1 / 0).
usage: replay_nn.py <out.json> [peer_source: est|locsrv]"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
OUTF = sys.argv[1]; PEER_SRC = sys.argv[2] if len(sys.argv) > 2 else 'est'
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; MAIN = HOME / 'flying_robot_course'
LOGS = MAIN / 'experiments/logs/usd_merged/rounds_kd/FBL'; STATE = MAIN / 'experiments/diffcotune/lab_fbl'
os.environ['FRSIM_FIRMWARE_BUILD'] = str(FBLC / 'simulator/_build/crazyflie-firmware/build')
os.environ['FRSIM_FBL_VARIANT'] = 'both'
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
import numpy as np, pandas as pd, yaml
from frsim import controllers, firmware


def load_gains(sdir, r):
    y = yaml.safe_load(open(STATE / sdir / ('round_%d' % r) / 'gains.yaml'))['robots']['cf5']['firmware_params']['ctrlFbl']
    return y


def replay(path, gy, scen, nn_en, solo, keep=False):
    fw = firmware.load(); omar = fw.controllerOmarIndi_t(); fw.controllerOmarIndiInit(omar)
    controllers.configure(fw, omar, controllers.get('FBL'), {k: float(gy[k]) for k in controllers.FBL_GAIN_NAMES})
    omar.fbl.c_d = float(gy['cd']); omar.fbl.dw_en = int(gy['dw_en']); omar.fbl.nn_en = int(nn_en)
    fw.oot_set_peer_count(0 if solo else 1)
    sp, sens, st, ctl = fw.setpoint_t(), fw.sensorData_t(), fw.state_t(), fw.control_t()
    sp.mode.x = sp.mode.y = sp.mode.z = fw.modeAbs; sp.mode.yaw = fw.modeAbs
    d = pd.read_csv(path, comment='#'); p = 'cf5_%s.' % scen; q = 'cf_second_%s.' % scen
    g = lambda n: d[p + n].values.astype(float)
    t = d['t'].values; acc = np.c_[g('ctrltarget_ax'), g('ctrltarget_ay'), g('ctrltarget_az')]; jerk = np.gradient(acc, t, axis=0)
    sp.attitude.yaw = float(np.degrees(float(np.median(g('omar_rpyd_z')))))
    def s3(o, v): o.x, o.y, o.z = float(v[0]), float(v[1]), float(v[2])
    if not solo:
        pk = ('x', 'y', 'z') if PEER_SRC == 'est' else ('locsrv_x', 'locsrv_y', 'locsrv_z')
        peer = np.c_[[d[q + k].values.astype(float) for k in pk]].T
    cols = dict(x=g('x'), y=g('y'), z=g('z'), vx=g('vx'), vy=g('vy'), vz=g('vz'), qx=g('est_qx'), qy=g('est_qy'), qz=g('est_qz'), qw=g('est_qw'), r=g('roll_deg'), pt=g('pitch_deg'), yw=g('yaw_deg'),
                gx=g('gyro_x'), gy=g('gyro_y'), gz=g('gyro_z'), px=g('ctrltarget_x'), py=g('ctrltarget_y'), pz=g('ctrltarget_z'), sx=g('ctrltarget_vx'), sy=g('ctrltarget_vy'), sz=g('ctrltarget_vz'))
    out = np.zeros(len(t))
    for i in range(len(t)):
        if not solo and i % 5 == 0: fw.oot_set_peer(0, float(peer[i, 0]), float(peer[i, 1]), float(peer[i, 2]), int(2 * i))
        c = {k: v[i] for k, v in cols.items()}
        s3(sp.position, (c['px'], c['py'], c['pz'])); s3(sp.velocity, (c['sx'], c['sy'], c['sz'])); s3(sp.acceleration, acc[i]); s3(sp.jerk, jerk[i])
        s3(st.position, (c['x'], c['y'], c['z'])); s3(st.velocity, (c['vx'], c['vy'], c['vz']))
        st.attitudeQuaternion.x, st.attitudeQuaternion.y, st.attitudeQuaternion.z, st.attitudeQuaternion.w = c['qx'], c['qy'], c['qz'], c['qw']
        st.attitude.roll, st.attitude.pitch, st.attitude.yaw = c['r'], c['pt'], c['yw']; s3(sens.gyro, (c['gx'], c['gy'], c['gz']))
        fw.controllerOmarIndi(omar, ctl, sp, sens, st, 2 * i)
        out[i] = omar.thrustSi
    return t, out, g('omar_thrust_si'), g('x'), g('y'), g('z'), (None if solo else peer)


if __name__ == '__main__':
    cases = [('both_cd050_nnr01', 'FBLboth_cd050_nnr01', 'both'), ('rom_cd050', 'FBLrom_cd050', 'rom')]
    res = {}
    for ldir, sdir, var in cases:
        for r in (0, 1):
            gy = load_gains(sdir, r)
            for scen in ('A1', 'A8', 'A4', 'CIRCLE', 'FIG8'):
                solo = scen in ('CIRCLE', 'FIG8')
                path = LOGS / ldir / ('round_%d' % r) / ('%s.csv' % scen)
                if not path.exists(): continue
                t, on, real, x, y, z, peer = replay(path, gy, scen, 1, solo); _, off, _, _, _, _, _ = replay(path, gy, scen, 0, solo)
                m = t > 2.0
                if not solo: rr = np.hypot(peer[:, 0] - x, peer[:, 1] - y); zone = m & (rr < 0.5) & (peer[:, 2] > z)
                else: zone = np.zeros_like(m)
                row = {}
                for nm, mm in (('all_t>2', m), ('zone', zone), ('outside', m & ~zone)):
                    if mm.sum() < 10: continue
                    e1 = on[mm] - real[mm]; e0 = off[mm] - real[mm]
                    row[nm] = dict(n=int(mm.sum()), real_mean=float(real[mm].mean()), on_mean=float(on[mm].mean()), off_mean=float(off[mm].mean()),
                                   rms_nn1=float(np.sqrt(np.mean(e1 ** 2))), rms_nn0=float(np.sqrt(np.mean(e0 ** 2))), bias_nn1=float(e1.mean()), bias_nn0=float(e0.mean()),
                                   net_dthrust_mean=float((on[mm] - off[mm]).mean()), corr1=float(np.corrcoef(on[mm], real[mm])[0, 1]), corr0=float(np.corrcoef(off[mm], real[mm])[0, 1]))
                key = '%s r%d %s' % (var, r, scen); res[key] = row
                print(key, json.dumps({k: {a: round(b, 5) for a, b in v.items() if a in ('n', 'rms_nn1', 'rms_nn0', 'bias_nn1', 'bias_nn0', 'net_dthrust_mean')} for k, v in row.items()}), flush=True)
                np.savez_compressed(str(Path(OUTF).with_suffix('')) + '_%s_r%d_%s.npz' % (var, r, scen), t=t, on=on, off=off, real=real, zone=zone, x=x, y=y, z=z)
    json.dump(res, open(OUTF, 'w'), indent=1)
