#!/usr/bin/env python3
"""Part A: the host-build FBL law (preset 1 and the authors' gains) closed around an IDEAL plant: rigid body, thrust exactly along body z, body rate = the law's w_des exactly (perfect inner loop),
no delay, no noise, perfect state; 500 Hz; setpoint = the frsim reference of CIRCLE / FIG8 (position, velocity, acceleration, jerk). Variants: (a) as above, (b) jerk set 0, (c) inner loop = stock rate PID path
cannot be idealised here (skipped). Tracking lag = rotation-free fit of the horizontal path. usage: ideal_law.py <out json>"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
FBLC = Path.home() / 'Desktop/flying_robot_course_fbl'
os.environ.update(FRSIM_FIRMWARE_BUILD=str(FBLC / 'simulator/_build/crazyflie-firmware/build'), FRSIM_FBL_VARIANT='base')
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
import numpy as np
from scipy.spatial.transform import Rotation
from frsim import controllers, firmware
from frsim.scenarios import Motion, tuning_cells
from frsim.flightplan import FlightPlan
sys.path.insert(0, str(Path(__file__).resolve().parent))


def lag2(A, B, m, maxk=200):
    best = None
    for k in range(-maxk, maxk + 1):
        a = A[m - k]; b = B[m]; r = float(np.sqrt(np.mean(np.sum((b - a) ** 2, 1))))          # translation-free shift only (a rotation would absorb a lag on the circle)
        if best is None or r < best[1]: best = (k, r)
    return best


def run(scen, gains, jerk=True, dt=0.002, rate_gain=1.0, rate_delay_steps=0, rate_tau=0.0):
    from frsim import config
    plan = FlightPlan(Motion(scen, tuning_cells(scen)[0])); sc = float(plan.scenario_s); T0 = config.TAKEOFF_S + config.HOLD_S
    fw = firmware.load(); om = fw.controllerOmarIndi_t(); fw.controllerOmarIndiInit(om); controllers.configure(fw, om, controllers.get('FBL'), gains); fw.oot_set_peer_count(0)
    om.fbl.inner = 0          # force-torque output: thrust and w_des of the law itself; the ideal plant below is the perfect inner loop (body rate = rate_gain x w_des, delayed rate_delay_steps)
    sp, se, st, ct = fw.setpoint_t(), fw.sensorData_t(), fw.state_t(), fw.control_t(); sp.mode.x = sp.mode.y = sp.mode.z = fw.modeAbs; sp.mode.yaw = fw.modeAbs; sp.attitude.yaw = 0.0
    s3 = lambda o, v: (setattr(o, 'x', float(v[0])), setattr(o, 'y', float(v[1])), setattr(o, 'z', float(v[2])))
    t = T0 - 1.0; p_, v_, a_, j_ = plan.setpoint(t); x = np.array(p_, float); v = np.zeros(3); R = np.eye(3); w = np.zeros(3); m = float(om.mass); g = 9.81; buf = [np.zeros(3)] * rate_delay_steps
    rows = []
    for i in range(int((sc + 1.0) / dt)):
        pr, vr, ar, jr = (np.asarray(z, float) for z in plan.setpoint(t))
        s3(sp.position, pr); s3(sp.velocity, vr); s3(sp.acceleration, ar); s3(sp.jerk, jr if jerk else np.zeros(3)); s3(st.position, x); s3(st.velocity, v)
        q = Rotation.from_matrix(R).as_quat(); st.attitudeQuaternion.x, st.attitudeQuaternion.y, st.attitudeQuaternion.z, st.attitudeQuaternion.w = map(float, q)
        e = Rotation.from_matrix(R).as_euler('xyz', degrees=True); st.attitude.roll, st.attitude.pitch, st.attitude.yaw = float(e[0]), float(-e[1]), float(e[2]); s3(se.gyro, np.degrees(w))
        fw.controllerOmarIndi(om, ct, sp, se, st, 2 * i)
        th = float(om.thrustSi); wd = np.array([om.fbl.w_des.x, om.fbl.w_des.y, om.fbl.w_des.z])
        buf.append(rate_gain * wd); wc = buf.pop(0); w = wc if rate_tau <= 0 else w + (dt / rate_tau) * (wc - w)          # optional first-order rate response
        acc = (th / m) * R[:, 2] - np.array([0, 0, g]); v = v + acc * dt; x = x + v * dt; R = R @ Rotation.from_rotvec(w * dt).as_matrix(); t += dt
        rows.append([plan.scenario_time(t), *x, *pr])
    A = np.array(rows); m_ = np.flatnonzero((A[:, 0] > 2.0) & (A[:, 0] <= sc)); m_ = m_[(m_ > 210) & (m_ < len(A) - 210)]
    k, r = lag2(A[:, 4:6], A[:, 1:3], m_); e3 = A[m_, 1:4] - A[m_, 4:7]
    return dict(lag_ms=1000 * dt * k, rms3d_cm=100 * float(np.sqrt(np.mean(np.sum(e3 ** 2, 1)))))


if __name__ == '__main__':
    P1 = dict(controllers.FBL_DEFAULT_GAINS); out = {}
    tag = sys.argv[2] if len(sys.argv) > 2 else 'base'
    cases = [('ideal', {}), ('jerk 0', dict(jerk=False)), ('rate gain 0.8', dict(rate_gain=0.8)), ('rate delay 40 ms', dict(rate_delay_steps=20)), ('rate delay 80 ms', dict(rate_delay_steps=40))] if tag == 'base' else \
            [('rate gain %.1f' % gg, dict(rate_gain=gg)) for gg in (0.6, 0.5, 0.4, 0.3)] + [('rate tau %d ms' % (1000 * tt), dict(rate_tau=tt)) for tt in (0.05, 0.1, 0.2, 0.3)] + [('rate gain 0.4 + delay 30 ms', dict(rate_gain=0.4, rate_delay_steps=15))]
    gsets = (('preset1', P1), ('authors', dict(kp_xy=56.0, kv_xy=38.0, ki_xy=48.0, kp_z=45.0, kv_z=21.6, ki_z=3.0))) if tag == 'base' else (('preset1', P1),)
    for scen in ('CIRCLE', 'FIG8'):
        for gn, G in gsets:
            for lab, kw in cases:
                out['%s %s %s' % (scen, gn, lab)] = r = run(scen, G, **kw); print(scen, gn, lab, r, flush=True)
    json.dump(out, open(sys.argv[1], 'w'), indent=1)
