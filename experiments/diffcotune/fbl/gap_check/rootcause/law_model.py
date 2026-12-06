#!/usr/bin/env python3
"""Root cause, time-domain model: the host-build FBL law (firmware code) closed around a simple rigid body (thrust along body z, body rate = w_des, 500 Hz) with elements switched on one at a time:
kd = linear drag [1/s] (a_xy -= kd v_xy; the frozen plant has lin_drag_s 0.45), vg = gain of the velocity the law reads (v_read = vg * v_true; measured: sim 1.07, drone 1.05), vlead = lead of the velocity reading [s]
(v_read = vg (v + vlead a)), pdelay = delay of the position / velocity the law reads [s]. Reference = the frsim CIRCLE / FIG8 setpoint incl. ramps (p, v, a, j).
Output: lag (shift of the setpoint that minimises the horizontal RMS, no rotation), 3-D RMS, along / cross RMS.   usage: law_model.py <out json> [cases json]"""
import os, sys, json
from pathlib import Path
sys.dont_write_bytecode = True
FBLC = Path.home() / 'Desktop/flying_robot_course_fbl'
os.environ.update(FRSIM_FIRMWARE_BUILD=str(FBLC / 'simulator/_build/crazyflie-firmware/build'), FRSIM_FBL_VARIANT='base')
sys.path.insert(0, str(FBLC / 'simulator')); import frsim  # noqa
import numpy as np
from scipy.spatial.transform import Rotation
from frsim import controllers, firmware, config
from frsim.scenarios import Motion, tuning_cells
from frsim.flightplan import FlightPlan
P1 = dict(controllers.FBL_DEFAULT_GAINS); AU = dict(kp_xy=56.0, kv_xy=38.0, ki_xy=48.0, kp_z=45.0, kv_z=21.6, ki_z=3.0)


def run(scen, gains=P1, kd=0.0, vg=1.0, vlead=0.0, pdelay=0.0, dt=0.002, mass_true=None, rate_delay=0.0):
    plan = FlightPlan(Motion(scen, tuning_cells(scen)[0])); sc = float(plan.scenario_s); T0 = config.TAKEOFF_S + config.HOLD_S
    fw = firmware.load(); om = fw.controllerOmarIndi_t(); fw.controllerOmarIndiInit(om); controllers.configure(fw, om, controllers.get('FBL'), gains); fw.oot_set_peer_count(0); om.fbl.inner = 0
    sp, se, st, ct = fw.setpoint_t(), fw.sensorData_t(), fw.state_t(), fw.control_t(); sp.mode.x = sp.mode.y = sp.mode.z = fw.modeAbs; sp.mode.yaw = fw.modeAbs; sp.attitude.yaw = 0.0
    s3 = lambda o, v: (setattr(o, 'x', float(v[0])), setattr(o, 'y', float(v[1])), setattr(o, 'z', float(v[2])))
    t = T0 - 2.0; x = np.array(plan.setpoint(t)[0], float); v = np.zeros(3); R = np.eye(3); w = np.zeros(3); m = float(om.mass); mt = mass_true or m; g = 9.81; acc = np.zeros(3)
    nd = int(round(pdelay / dt)); hist = [(x.copy(), v.copy())] * (nd + 1); nr = int(round(rate_delay / dt)); wbuf = [np.zeros(3)] * nr; rows = []
    for i in range(int((sc + 2.0) / dt)):
        pr, vr, ar, jr = (np.asarray(z, float) for z in plan.setpoint(t)); hist.append((x.copy(), v.copy())); xo, vo = hist.pop(0) if nd else hist.pop()
        if not nd: hist = [(x.copy(), v.copy())]
        vread = vo.copy(); vread[:2] = vg * (vo[:2] + vlead * acc[:2])
        s3(sp.position, pr); s3(sp.velocity, vr); s3(sp.acceleration, ar); s3(sp.jerk, jr); s3(st.position, xo); s3(st.velocity, vread)
        q = Rotation.from_matrix(R).as_quat(); st.attitudeQuaternion.x, st.attitudeQuaternion.y, st.attitudeQuaternion.z, st.attitudeQuaternion.w = map(float, q)
        e = Rotation.from_matrix(R).as_euler('xyz', degrees=True); st.attitude.roll, st.attitude.pitch, st.attitude.yaw = float(e[0]), float(-e[1]), float(e[2]); s3(se.gyro, np.degrees(w))
        fw.controllerOmarIndi(om, ct, sp, se, st, 2 * i)
        th = float(om.thrustSi); wbuf.append(np.array([om.fbl.w_des.x, om.fbl.w_des.y, om.fbl.w_des.z])); w = wbuf.pop(0)
        acc = (th / mt) * R[:, 2] - np.array([0, 0, g]); acc[:2] -= kd * v[:2]; v = v + acc * dt; x = x + v * dt; R = R @ Rotation.from_rotvec(w * dt).as_matrix(); t += dt
        rows.append([plan.scenario_time(t), *x, *pr, *vr])
    A = np.array(rows); mm = np.flatnonzero((A[:, 0] > 2.0) & (A[:, 0] <= sc))
    if not np.isfinite(A).all() or np.abs(A[:, 1:4]).max() > 20: return dict(unstable=True)
    best = min(range(0, 250), key=lambda k: np.mean(np.sum((A[mm, 1:3] - A[mm - k, 4:6]) ** 2, 1)))
    e3 = A[mm, 1:4] - A[mm, 4:7]; u = A[mm, 7:9] / np.maximum(np.linalg.norm(A[mm, 7:9], axis=1), 1e-6)[:, None]; al = np.sum(e3[:, :2] * u, 1); cr = e3[:, 0] * -u[:, 1] + e3[:, 1] * u[:, 0]
    return dict(lag_ms=1000 * dt * best, rms3d_cm=100 * float(np.sqrt(np.mean(np.sum(e3 ** 2, 1)))), along_cm=100 * float(np.sqrt(np.mean(al ** 2))), cross_cm=100 * float(np.sqrt(np.mean(cr ** 2))), along_mean_cm=100 * float(al.mean()))


if __name__ == '__main__':
    cases = json.load(open(sys.argv[2])) if len(sys.argv) > 2 else [
        ['ideal', {}], ['drag 0.45', dict(kd=0.45)], ['vel gain 1.07', dict(vg=1.07)], ['drag 0.45 + vel gain 1.07 (sim values)', dict(kd=0.45, vg=1.07)],
        ['drag 0.45 + vel gain 1.05 (drone vel gain)', dict(kd=0.45, vg=1.05)], ['drag 0.9 + vel gain 1.05', dict(kd=0.9, vg=1.05)], ['drag 1.35 + vel gain 1.05', dict(kd=1.35, vg=1.05)],
        ['drag 0.45 + vg 1.05 + pos/vel delay 20 ms', dict(kd=0.45, vg=1.05, pdelay=0.02)], ['drag 0.45 + vg 1.05 + rate delay 30 ms', dict(kd=0.45, vg=1.05, rate_delay=0.03)],
        ['drag 0.45 + vg 1.05 + true mass 0.0411', dict(kd=0.45, vg=1.05, mass_true=0.0411)]]
    out = {}
    for scen in ('CIRCLE', 'FIG8'):
        for lab, kw in cases:
            g = AU if kw.pop('authors', False) else P1
            out['%s | %s' % (scen, lab)] = r = run(scen, g, **kw); print(scen, '|', lab, '|', json.dumps({k: (round(v, 1) if isinstance(v, float) else v) for k, v in r.items()}), flush=True)
    json.dump(out, open(sys.argv[1], 'w'), indent=1)
