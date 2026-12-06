#!/usr/bin/env python3
"""Root-cause probe (desk only, NO simulator file changed): one frozen-KD frsim FBL episode with the law's signals recorded DIRECTLY at every executed controller call by a runtime wrapper around
fw.controllerOmarIndi (the host firmware build; episode.py looks the function up on the module at call time). Recorded per executed call (500 Hz): scenario time, setpoint p / v / a / j, the state the law read
(p, v, q), gyro [deg/s], the law's w_des [rad/s], acc_cmd, thrust [N] (omar.fbl), control roll / pitch / yaw / thrust (legacy counts). Plus the true state (state_trace, record_every 2).
Options (env): PROBE_VARIANT=base|rom|both, PROBE_EKF_DRAG=<1/s>, PROBE_VEL (see below), PROBE_GAINS=preset1|authors|<json dict>, PROBE_JERK_CHIRP=<amp m/s^3>,<f0>,<f1>,<T> (adds a chirp to setpoint.jerk.x inside the wrapper: excites w_des_y directly; rate-loop identification),
PROBE_OVR=<json frsim plant overrides on top of KD>, PROBE_NOISE=0|1, PROBE_HOVER=1 (scenario A-free hover: CIRCLE reference frozen at its start).
usage: probe.py <scenario> <seed> <out npz>"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
HOME = Path.home() / 'Desktop'; FBLC = HOME / 'flying_robot_course_fbl'; S1G = HOME / 'frc_desk_s1gap'
os.environ.update(FRSIM_FIRMWARE_BUILD=str(FBLC / 'simulator/_build/crazyflie-firmware/build'), FRSIM_FBL_EKF='1', FRSIM_FBL_VARIANT=os.environ.get('PROBE_VARIANT', 'base'))
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
import numpy as np
from frsim import config, controllers, firmware
from frsim.episode import EpisodeConfig, run_episode
from frsim.scenarios import tuning_cells
SCEN, SEED, OUT = sys.argv[1], int(sys.argv[2]), sys.argv[3]
G = os.environ.get('PROBE_GAINS', 'preset1')
GAINS = dict(controllers.FBL_DEFAULT_GAINS) if G == 'preset1' else dict(kp_xy=56.0, kv_xy=38.0, ki_xy=48.0, kp_z=45.0, kv_z=21.6, ki_z=3.0) if G == 'authors' else json.loads(G)
CH = [float(x) for x in os.environ['PROBE_JERK_CHIRP'].split(',')] if os.environ.get('PROBE_JERK_CHIRP') else None
STP = [float(x) for x in os.environ['PROBE_JERK_STEP'].split(',')] if os.environ.get('PROBE_JERK_STEP') else None          # amp [m/s^3], duration [s]: +amp for dur at ts 2 s, then -amp for dur at ts 4 s (w_des_y step of amp / g)
fw = firmware.load(); orig = fw.controllerOmarIndi; rows = []; T0 = config.TAKEOFF_S + config.HOLD_S
VEL = os.environ.get('PROBE_VEL', '')          # '' = as the simulator gives it; 'scale:<k>' = horizontal velocity the law reads x k; 'pos' = velocity from an alpha-beta tracker on the position the law reads (lambda 0.9 at 500 Hz: alpha 0.19, beta 0.01)
AB = dict(p=None, v=np.zeros(3))


def wrapped(om, ct, sp, se, st, tick):
    if tick % 2: return orig(om, ct, sp, se, st, tick)
    ts = tick * 1e-3 - T0; jx = sp.jerk.x
    if CH is not None and 2.0 <= ts <= 2.0 + CH[3]:
        tau = ts - 2.0; ph = 2 * np.pi * (CH[1] * tau + 0.5 * (CH[2] - CH[1]) / CH[3] * tau * tau); sp.jerk.x = jx + CH[0] * np.sin(ph)
    if VEL.startswith('scale:'):
        k_ = float(VEL.split(':')[1]); st.velocity.x *= k_; st.velocity.y *= k_
    elif VEL == 'pos':
        pz = np.array([st.position.x, st.position.y, st.position.z])
        if AB['p'] is None: AB['p'] = pz.copy(); AB['v'] = np.array([st.velocity.x, st.velocity.y, st.velocity.z])
        else:
            pp = AB['p'] + 0.002 * AB['v']; rr = pz - pp; AB['p'] = pp + 0.19 * rr; AB['v'] = AB['v'] + (0.01 / 0.002) * rr
        st.velocity.x, st.velocity.y = float(AB['v'][0]), float(AB['v'][1])
    if STP is not None:
        if 2.0 <= ts < 2.0 + STP[1]: sp.jerk.x = jx + STP[0]
        elif 4.0 <= ts < 4.0 + STP[1]: sp.jerk.x = jx - STP[0]
    r = orig(om, ct, sp, se, st, tick); f = om.fbl
    rows.append([ts, sp.position.x, sp.position.y, sp.position.z, sp.velocity.x, sp.velocity.y, sp.velocity.z, sp.acceleration.x, sp.acceleration.y, sp.acceleration.z, sp.jerk.x, sp.jerk.y, sp.jerk.z,
                 st.position.x, st.position.y, st.position.z, st.velocity.x, st.velocity.y, st.velocity.z, st.attitudeQuaternion.x, st.attitudeQuaternion.y, st.attitudeQuaternion.z, st.attitudeQuaternion.w,
                 se.gyro.x, se.gyro.y, se.gyro.z, f.w_des.x, f.w_des.y, f.w_des.z, f.acc_cmd.x, f.acc_cmd.y, f.acc_cmd.z, f.thrust, ct.roll, ct.pitch, ct.yaw, ct.thrust])
    sp.jerk.x = jx
    return r


fw.controllerOmarIndi = wrapped
if os.environ.get('PROBE_EKF_DRAG'):          # candidate B: the firmware Kalman parameter kalman.dragB_x / y (default 0, platform_defaults.h:245-249) set at runtime in the sim's Kalman core (no file changed)
    _kd = float(os.environ['PROBE_EKF_DRAG']); _odef = fw.kalmanCoreDefaultParams
    def _defp(p_):
        _odef(p_); p_.dragB_x = _kd; p_.dragB_y = _kd
    fw.kalmanCoreDefaultParams = _defp
ovr = dict(json.load(open(S1G / 'experiments/desk_s1_gap/KD_frsim_overrides.json')), ekf_phase_ms=0.0); ovr.update(json.loads(os.environ.get('PROBE_OVR', '{}')))
e = run_episode(EpisodeConfig('FBL', SCEN, tuning_cells(SCEN)[0], GAINS, 'nominal', SEED, plant=config.plant_with(ovr), noise=os.environ.get('PROBE_NOISE', '1') == '1', record_state=True, record_every=2))
COLS = 'ts sp_x sp_y sp_z sp_vx sp_vy sp_vz sp_ax sp_ay sp_az sp_jx sp_jy sp_jz x y z vx vy vz qx qy qz qw gx gy gz wdx wdy wdz acx acy acz thrust c_roll c_pitch c_yaw c_thrust'.split()
np.savez_compressed(OUT, law=np.array(rows), cols=COLS, state=e.state_trace, stable=e.stable, rms=[e.x_rms_cm, e.y_rms_cm, e.z_rms_cm], gains=json.dumps(GAINS))
print(SCEN, SEED, G, 'stable', e.stable, 'rms cm', round(e.x_rms_cm, 2), round(e.y_rms_cm, 2), round(e.z_rms_cm, 2), 'rows', len(rows), flush=True)
