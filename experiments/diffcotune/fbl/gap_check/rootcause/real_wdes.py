#!/usr/bin/env python3
"""Root cause step: w_des of the REAL flights recomputed with the host firmware build from the logged inputs (as gap_check/offline_fbl.py: state, attitude, gyro, setpoint p / v / a, jerk = d/dt of the setpoint
acceleration), saved with the logged gyro / attitude / mocap for a low-frequency (< 2 Hz) comparison.  usage: real_wdes.py <variant> <round> <scenario> <out npz>"""
import os, sys
from pathlib import Path
sys.dont_write_bytecode = True
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; LOGS = HOME / 'flying_robot_course/experiments/logs/usd_merged/rounds_kd/FBL'; KD81 = HOME / 'frc_desk_s1gap/experiments/desk_s1_gap/results/kd81'
VAR, RND, SCEN, OUT = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
os.environ.update(FRSIM_FIRMWARE_BUILD=str(FBLC / 'simulator/_build/crazyflie-firmware/build'), FRSIM_FBL_VARIANT=VAR)
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
import numpy as np, pandas as pd, yaml
from scipy.signal import savgol_filter
from frsim import controllers, firmware
gains = {k: float(v) for k, v in yaml.safe_load(open(KD81 / ('FBL' + VAR) / ('round_%d' % RND) / 'gains.yaml'))['robots']['cf5']['firmware_params']['ctrlFbl'].items() if k in controllers.FBL_GAIN_NAMES}
d = pd.read_csv(LOGS / VAR / ('round_%d' % RND) / ('%s.csv' % SCEN), comment='#'); p = [c.split('.')[0] for c in d.columns if c.endswith('.est_qx') and c.startswith('cf5')][0] + '.'; g = lambda *n: np.c_[tuple(d[p + x].values.astype(float) for x in n)]
t = d['t'].values; SA = g('ctrltarget_ax', 'ctrltarget_ay', 'ctrltarget_az'); SJ = savgol_filter(SA, 51, 3, deriv=1, delta=0.002, axis=0)
fw = firmware.load(); om = fw.controllerOmarIndi_t(); fw.controllerOmarIndiInit(om); controllers.configure(fw, om, controllers.get('FBL'), gains); fw.oot_set_peer_count(0)
sp, se, st, ct = fw.setpoint_t(), fw.sensorData_t(), fw.state_t(), fw.control_t(); sp.mode.x = sp.mode.y = sp.mode.z = fw.modeAbs; sp.mode.yaw = fw.modeAbs; sp.attitude.yaw = float(np.degrees(np.median(g('omar_rpyd_z'))))
s3 = lambda o, v: (setattr(o, 'x', float(v[0])), setattr(o, 'y', float(v[1])), setattr(o, 'z', float(v[2])))
P, V, Q, E, GY, SP, SV = g('x', 'y', 'z'), g('vx', 'vy', 'vz'), g('est_qx', 'est_qy', 'est_qz', 'est_qw'), g('roll_deg', 'pitch_deg', 'yaw_deg'), g('gyro_x', 'gyro_y', 'gyro_z'), g('ctrltarget_x', 'ctrltarget_y', 'ctrltarget_z'), g('ctrltarget_vx', 'ctrltarget_vy', 'ctrltarget_vz')
W = np.zeros((len(t), 3)); AC = np.zeros((len(t), 3)); TH = np.zeros(len(t)); CT = np.zeros((len(t), 4))
for i in range(len(t)):
    s3(sp.position, SP[i]); s3(sp.velocity, SV[i]); s3(sp.acceleration, SA[i]); s3(sp.jerk, SJ[i]); s3(st.position, P[i]); s3(st.velocity, V[i])
    st.attitudeQuaternion.x, st.attitudeQuaternion.y, st.attitudeQuaternion.z, st.attitudeQuaternion.w = map(float, Q[i]); st.attitude.roll, st.attitude.pitch, st.attitude.yaw = map(float, E[i]); s3(se.gyro, GY[i])
    fw.controllerOmarIndi(om, ct, sp, se, st, 2 * i); W[i] = [om.fbl.w_des.x, om.fbl.w_des.y, om.fbl.w_des.z]; AC[i] = [om.fbl.acc_cmd.x, om.fbl.acc_cmd.y, om.fbl.acc_cmd.z]; TH[i] = om.fbl.thrust; CT[i] = [ct.roll, ct.pitch, ct.yaw, ct.thrust]
np.savez_compressed(OUT, t=t, w_des=W, acc_cmd=AC, thrust=TH, ctrl=CT, gyro=GY, q=Q, pos=P, vel=V, sp=SP, sv=SV, sa=SA, sj=SJ, mocap=g('locsrv_x', 'locsrv_y', 'locsrv_z'), motors=g('motor_m1', 'motor_m2', 'motor_m3', 'motor_m4'), rpm=g('rpm_m1', 'rpm_m2', 'rpm_m3', 'rpm_m4'),
                    thrust_logged=g('omar_thrust_si')[:, 0], tau_logged=g('omar_tau_x', 'omar_tau_y', 'omar_tau_z'), vbat=g('vbat')[:, 0])
print('saved', OUT, len(t))
