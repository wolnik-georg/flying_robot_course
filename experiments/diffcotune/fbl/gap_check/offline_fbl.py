#!/usr/bin/env python3
"""Solo-gap step 2: the FBL law recomputed offline from the LOGGED inputs with the host firmware bindings (FBL checkout build, the same controller_omar_indi.c / fbl_law.c as the image), no frsim change:
controllerOmarIndiInit + frsim.controllers.configure (read only: preset, variant switches, J, inner 1) + the flown gains; solo (peer count 0); then one controllerOmarIndi call per logged 2 ms row (even tick; the firmware
runs the branch at ATTITUDE_RATE 500 Hz, the host usecTimestamp steps 2000 us per call) with: state position / velocity = logged x y z vx vy vz, quaternion = est_q*, attitude = roll / pitch / yaw_deg,
gyro = gyro_* (deg/s), setpoint position / velocity / acceleration = ctrltarget_*, jerk = 0 (A) or the numerical derivative of the logged ctrltarget acceleration (B), yaw abs = the logged desired yaw.
Compared with the logged outputs of the same rows: omar_thrust_si (FBL thrust), omar_rpyd_x / y (desired roll / pitch from the law's acc command), omar_tau_x / y (torque of the inner loop's legacy command).
Window t > 2 s .. scenario end. Raw lab-frame log (what the controller saw). usage: offline_fbl.py <out json>"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
OUTF = sys.argv[1]
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; LOGS = HOME / 'flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL'; KD81 = HOME / 'frc_desk_s1gap/experiments/desk_s1_gap/results/kd81'
os.environ['FRSIM_FIRMWARE_BUILD'] = str(FBLC / 'simulator/_build/crazyflie-firmware/build')
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
import numpy as np, pandas as pd, yaml
from frsim import controllers, firmware
from frsim.scenarios import Motion, tuning_cells
from frsim.flightplan import FlightPlan


def run(var, path, gains, scen, jerk_mode, mass):
    os.environ['FRSIM_FBL_VARIANT'] = var
    fw = firmware.load(); omar = fw.controllerOmarIndi_t(); fw.controllerOmarIndiInit(omar); controllers.configure(fw, omar, controllers.get('FBL'), gains); fw.oot_set_peer_count(0)
    if mass is not None: omar.mass = mass
    sp, sens, st, ctl = fw.setpoint_t(), fw.sensorData_t(), fw.state_t(), fw.control_t()
    sp.mode.x = sp.mode.y = sp.mode.z = fw.modeAbs; sp.mode.yaw = fw.modeAbs
    d = pd.read_csv(path, comment='#'); p = [c.split('.')[0] for c in d.columns if c.endswith('.est_qx') and c.startswith('cf5')][0] + '.'; g = lambda n: d[p + n].values.astype(float)
    t = d['t'].values; acc = np.c_[g('ctrltarget_ax'), g('ctrltarget_ay'), g('ctrltarget_az')]; jerk = np.gradient(acc, t, axis=0) if jerk_mode == 'B' else np.zeros_like(acc)
    yaw_des = float(np.median(g('omar_rpyd_z'))); sp.attitude.yaw = float(np.degrees(yaw_des))
    def s3(o, v): o.x, o.y, o.z = float(v[0]), float(v[1]), float(v[2])
    cols = dict(x=g('x'), y=g('y'), z=g('z'), vx=g('vx'), vy=g('vy'), vz=g('vz'), qx=g('est_qx'), qy=g('est_qy'), qz=g('est_qz'), qw=g('est_qw'), r=g('roll_deg'), pt=g('pitch_deg'), yw=g('yaw_deg'),
                gx=g('gyro_x'), gy=g('gyro_y'), gz=g('gyro_z'), px=g('ctrltarget_x'), py=g('ctrltarget_y'), pz=g('ctrltarget_z'), sx=g('ctrltarget_vx'), sy=g('ctrltarget_vy'), sz=g('ctrltarget_vz'))
    out = np.zeros((len(t), 5))
    for i in range(len(t)):
        c = {k: v[i] for k, v in cols.items()}
        s3(sp.position, (c['px'], c['py'], c['pz'])); s3(sp.velocity, (c['sx'], c['sy'], c['sz'])); s3(sp.acceleration, acc[i]); s3(sp.jerk, jerk[i])
        s3(st.position, (c['x'], c['y'], c['z'])); s3(st.velocity, (c['vx'], c['vy'], c['vz']))
        st.attitudeQuaternion.x, st.attitudeQuaternion.y, st.attitudeQuaternion.z, st.attitudeQuaternion.w = c['qx'], c['qy'], c['qz'], c['qw']
        st.attitude.roll, st.attitude.pitch, st.attitude.yaw = c['r'], c['pt'], c['yw']; s3(sens.gyro, (c['gx'], c['gy'], c['gz']))
        fw.controllerOmarIndi(omar, ctl, sp, sens, st, 2 * i)
        out[i] = [omar.thrustSi, omar.rpy_des.x, omar.rpy_des.y, omar.u.x, omar.u.y]
    sc = float(FlightPlan(Motion(scen, tuning_cells(scen)[0])).scenario_s); m = (t > 2.0) & (t <= sc)
    real = np.c_[g('omar_thrust_si'), g('omar_rpyd_x'), g('omar_rpyd_y'), g('omar_tau_x'), g('omar_tau_y')]
    res = {}
    for j, n in enumerate(('thrust_N', 'rpyd_x_rad', 'rpyd_y_rad', 'tau_x_Nm', 'tau_y_Nm')):
        a, b = out[m, j], real[m, j]; cc = float(np.corrcoef(a, b)[0, 1]) if a.std() > 0 and b.std() > 0 else float('nan')
        lag = max(range(-25, 26), key=lambda L: np.corrcoef(np.roll(a, L)[30:-30], b[30:-30])[0, 1] if a.std() > 0 else 0)
        res[n] = dict(real_mean=float(b.mean()), real_std=float(b.std()), off_mean=float(a.mean()), off_std=float(a.std()), rms_diff=float(np.sqrt(np.mean((a - b) ** 2))), rms_diff_offset_removed=float(np.sqrt(np.mean(((a - a.mean()) - (b - b.mean())) ** 2))), corr=cc, best_lag_rows=int(lag))
    return res


if __name__ == '__main__':
    out = {}
    for var in ('base', 'rom', 'both'):
        gains = {k: float(v) for k, v in yaml.safe_load(open(KD81 / ('FBL' + var) / 'round_0/gains.yaml'))['robots']['cf5']['firmware_params']['ctrlFbl'].items() if k in controllers.FBL_GAIN_NAMES}
        for scen in ('CIRCLE', 'FIG8'):
            for jm, mass in (('A', None), ('B', None)):          # mass: None = frsim's 0.0427 = the image's CONFIG_MODIFIED_CF_MASS 42700
                key = '%s %s jerk%s mass%s' % (var, scen, jm, 'frsim' if mass is None else mass)
                out[key] = r = run(var, LOGS / var / 'round_0' / ('%s.csv' % scen), gains, scen, jm, mass)
                print(key, ' | '.join('%s corr %.3f rms-offset-removed %.3g / real std %.3g (means real %.3g offline %.3g)' % (n, v['corr'], v['rms_diff_offset_removed'], v['real_std'], v['real_mean'], v['off_mean']) for n, v in r.items()), flush=True)
    json.dump(out, open(OUTF, 'w'), indent=1)
