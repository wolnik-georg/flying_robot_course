"""Run one flight: the real firmware controller in the calibrated plant, from takeoff to landing, and return the result.

Per 1 ms tick: reference and top vehicle -> noisy sensors -> firmware controller (every 2 ms for S0 - S3, every 1 ms for
FBL) -> mixer and 4 ms command
delay -> motor lag and thrust law -> downwash force and plume torque (every 2 ms) -> rigid-body step. The order of the
random draws is fixed (sensors.py),
so a given (controller, scenario cell, gains, variant, seed) always gives the same numbers.
"""

from dataclasses import dataclass, field
from typing import Optional

import os
import numpy as np
from scipy.spatial.transform import Rotation

from . import config, controllers, downwash, firmware, sensors, variants, vehicle
from .flightplan import FlightPlan
from .scenarios import Motion, study_cells

_TRUTH = {}


def _ns2():
    """The downwash network, loaded once per process."""
    if 'net' not in _TRUTH:
        _TRUTH['net'] = downwash.Ns2Truth()
    return _TRUTH['net']


@dataclass
class EpisodeConfig:
    """What to simulate. `cell` = settings of the scenario (see frsim.scenarios.cells), None = the study cell of the
    scenario."""

    controller: str
    scenario: str
    cell: Optional[dict] = None
    gains: Optional[dict] = None  # names of the controller; missing ones take the default
    variant: object = 'nominal'  # name or frsim.variants.Variant
    seed: int = 0
    plant: config.Plant = config.CALIBRATED_PLANT
    stop_on_crash: bool = (
        False  # stop at the first tilt >= crash limit (faster; the RMS fields of a crashed episode are then not valid)
    )
    noise: bool = True  # False: all sensor noise exactly zero (the delays stay); default = calibrated noise
    record_state: bool = False  # True: EpisodeResult.state_trace holds the full state (columns STATE_TRACE_COLUMNS)
    record_every: int = 10  # ticks (ms) between state rows
    record_cmd: bool = False  # FINAL check 2026-12-01 (analysis only, default False = unchanged): EpisodeResult.cmd_trace = one row per control tick: ts, thrustSi, torqueX, torqueY, torqueZ (controller output), the four motor force commands after the mixer
    command_inject: Optional[tuple] = None  # REPORT_50 T1 (analysis only, default None = off, bit-identical): (t_scenario_s (n,), tau (n, 2) N m): an additive roll / pitch torque COMMAND added to the controller output before the mixer (the controller's own stored output is not changed) = injection at the controller-output break point
    torque_inject: Optional[tuple] = None  # REPORT_47 P2 (opt-in, default None = off, bit-identical): (t_scenario_s (n,), tau (n, 2) N m): an exogenous body torque about x / y added to the plant torque, interpolated in scenario time (zero outside the time range); used to inject a measured residual time series
    plant_replay: Optional[dict] = None  # REPORT_38 H1(b) (analysis only, default None = off, bit-identical): open-loop plant replay: {'t0', 'pwm' (n, 4 logged final PWM per 2 ms row), 'reset': {row: (w_rad_s (3), q_xyzw (4), forces_N (4), v_world (3))}}; the controller output is ignored, the mixer force comes from the logged PWM, the state is re-initialised at the reset rows
    setpoint_chirp: Optional[dict] = None  # REPORT_48 Q2 (analysis only, default None = off, bit-identical): replace the scenario setpoint by a solo hover at the scenario start point plus a lateral acceleration chirp (feed-forward acceleration / jerk and the integrated velocity / position): {'axis': 0|1, 'f0': Hz, 'f1': Hz, 'T': s, 't0': scenario time of the start, 'amp': m/s^2, 'taper': s, 'hold': s after the chirp}; the episode is extended to t0 + T + hold
    battery_trace: Optional[tuple] = None  # REPORT_36 (opt-in, default None = off, bit-identical): (t_scenario_s, pack_volt_V) arrays of a flown log; the supply voltage of the battery compensation and the thrust curve follows it over time instead of the constant plant.battery_voltage_v


@dataclass
class EpisodeResult:
    """Result of one episode: RMS errors (cm), tilt, crash flag and time, and the trace."""
    stable: bool  # False = crashed (tilt limit reached inside the scoring window), error counts as 100 cm
    completed: bool  # False = the run was stopped early (crash stop or numerical failure)
    x_rms_cm: float
    y_rms_cm: float
    z_rms_cm: float
    tilt_max_deg: float
    xy_steady_cm: float
    yaw_absmax_deg: float
    tilt_rms_deg: float
    fbl_active_pct: float
    crash_time_s: Optional[float]  # scenario time of the first sample at / above the crash tilt, None if none
    n_samples: int
    scenario_duration_s: float
    # trace columns: scenario time (s, negative = takeoff / hold), error x / y / z (m), yaw, tilt (deg), fbl active,
    # fbl tripped, position x / y / z (m); one row every 10 ms
    trace: np.ndarray = field(repr=False, default=None)
    # full state (only with EpisodeConfig.record_state): one row every `record_every` ms, columns STATE_TRACE_COLUMNS
    state_trace: np.ndarray = field(repr=False, default=None)
    cmd_trace: np.ndarray = field(repr=False, default=None)   # FINAL check: see EpisodeConfig.record_cmd
    est_trace: np.ndarray = field(repr=False, default=None)   # REPORT_30 (ekf_on and record_state): what the controller read


# Full-state trace: state at the START of the tick (before the step) and the reference of the same tick.
# time_s = scenario time (negative during takeoff and hold); q = attitude quaternion (x, y, z, w); w = body rates (rad/s)
STATE_TRACE_COLUMNS = (
    ['time_s', 'x_m', 'y_m', 'z_m', 'vx_m_s', 'vy_m_s', 'vz_m_s', 'qx', 'qy', 'qz', 'qw', 'wx_rad_s', 'wy_rad_s', 'wz_rad_s']
    + ['ref_x_m', 'ref_y_m', 'ref_z_m', 'ref_vx_m_s', 'ref_vy_m_s', 'ref_vz_m_s', 'ref_ax_m_s2', 'ref_ay_m_s2', 'ref_az_m_s2']
)


def _set_xyz(target, value):
    """Copy a 3-vector into a firmware struct with x, y, z fields."""
    target.x, target.y, target.z = map(float, value)


def run_episode(cfg):
    """Simulate one episode and return an EpisodeResult."""
    fw = firmware.load()
    controller = controllers.get(cfg.controller)
    gains = controllers.check_gains(controller, cfg.gains or {})
    variant = variants.get(cfg.variant)
    plant = cfg.plant
    cell = cfg.cell if cfg.cell is not None else study_cells(cfg.scenario)[0]
    motion = Motion(cfg.scenario, cell)
    plan = FlightPlan(motion)
    mass, g, dt = config.MASS_KG, config.GRAVITY, config.DT_S
    crash_tilt = config.CRASH_TILT_DEG['tree' if controller.tree else 'fbl']
    net = _ns2()

    omar = fw.controllerOmarIndi_t()
    fw.controllerOmarIndiInit(omar)
    controllers.configure(fw, omar, controller, gains)
    if not plan.has_top:  # solo scenario: no peer for the controller
        fw.oot_set_peer_count(0)
    setpoint, sens, state, control = fw.setpoint_t(), fw.sensorData_t(), fw.state_t(), fw.control_t()
    setpoint.mode.x = setpoint.mode.y = setpoint.mode.z = fw.modeAbs
    setpoint.mode.yaw = fw.modeAbs
    setpoint.attitude.yaw = 0.0

    sen = sensors.Sensors(cfg.seed, plant, variant, controller.tree, cfg.noise)
    body = vehicle.RigidBody(plan.start_position[:2])
    if plant.plant_mass_kg > 0: body.mass = float(plant.plant_mass_kg)   # REPORT_24 BK
    dist_bands = (plant.dist_tq_b1, plant.dist_tq_b2, plant.dist_tq_b3, plant.dist_tq_b4); dist_on = plan.has_top and max(dist_bands) > 0; dist_tq = None
    if dist_on:   # REPORT_32 CH: band-limited torque noise, own random stream (the draws of the sensors are untouched)
        _drng = np.random.default_rng(int(cfg.seed) + 55331); _N = int(plan.total_s / dt) + 2; _fr = np.fft.rfftfreq(_N, dt); _gain = np.zeros_like(_fr)
        for (lo, hi), rms in zip(((0.5, 2.0), (2.0, 8.0), (8.0, 20.0), (20.0, 50.0)), dist_bands): _gain[(_fr >= lo) & (_fr < hi)] = rms / np.sqrt((hi - lo) / (0.5 / dt))
        dist_tq = np.stack([np.fft.irfft(np.fft.rfft(_drng.standard_normal(_N)) * _gain, _N) for _ in range(2)], 1)
    imu_rz = float(getattr(plant, 'imu_offset_z_m', 0.0)); imu_w_prev = np.zeros(3)   # AUDIT 2026-11-30 opt-in
    ekf_on = float(getattr(plant, 'ekf_on', 0.0)) > 0   # REPORT_30: flown Kalman estimator (compiled firmware C + task glue)
    if ekf_on:
        from . import ekf as _ekf
        if not controller.tree and os.environ.get('FRSIM_FBL_EKF') != '1': raise ValueError('ekf_on needs the Omar tree controllers (S0-S3)')   # F4 (opt-in, default off): env FRSIM_FBL_EKF=1 lets FBL read the same estimator path as S0-S3
        if getattr(plant, 'att_est_model', 0.0) > 0 or getattr(plant, 'att_delay_ms', 0.0) > 0 or getattr(plant, 'state_delay_ms', 0.0) > 0 or getattr(plant, 'acc_world_est_att', 0.0) > 0 or variant.state_delay_ms > 0:
            raise ValueError('ekf_on replaces att_est_model, att_delay_ms, state_delay_ms and acc_world_est_att (set them to 0): no double delay')
        _erng = np.random.default_rng(int(cfg.seed) + 104729)
        est = _ekf.KalmanEstimator(fw, np.array(body.x, float), _erng, pos_std=plant.ekf_pos_std, quat_std=plant.ekf_quat_std, pos_noise=((plant.ekf_pos_noise_m if plant.ekf_pos_noise_m > 0 else config.STATE_NOISE_POSITION_M) if cfg.noise else 0.0), quat_noise=plant.ekf_quat_noise,
                                   latency_ms=int(round(plant.ekf_latency_ms)), mocap_period_ms=int(round(plant.ekf_period_ms)), mocap_phase_ms=(lambda _ph: int(plant.ekf_phase_ms) if plant.ekf_phase_ms >= 0 else _ph)(int(_erng.integers(0, int(round(plant.ekf_period_ms))))), start_q=np.array(body.q, float))
        flying_last = -10 ** 9; est_rows = []
    if plant.inertia_scale > 0:  # desk S1-gap: plant inertia differs from the controller's
        body.inertia = config.INERTIA_DIAG * plant.inertia_scale
    if plant.yaw_inertia_scale > 0:  # REPORT_19 diagnostic: yaw inertia only
        body.inertia = np.array(body.inertia, float).copy(); body.inertia[2] *= plant.yaw_inertia_scale
    yaw_delay_ticks = int(round(plant.yaw_delay_ms)); yaw_buf = [0.0] * yaw_delay_ticks; rotor_prev = None
    react_delay_ticks = int(round(plant.rotor_reaction_delay_ms)); react_buf = [0.0] * react_delay_ticks
    vehicle.BATTERY_V = float(plant.battery_voltage_v)   # REPORT_22 BD (0 = off: the old ideal-compensation path)
    bat_t = bat_v = None
    if cfg.battery_trace is not None: bat_t = np.asarray(cfg.battery_trace[0], float); bat_v = np.asarray(cfg.battery_trace[1], float); vehicle.BATTERY_V = float(bat_v[0])
    sag_on = plant.vbat_sag_v_per_duty > 0 and cfg.battery_trace is not None; sag_state = 0.0; sag_slow = 0.0; comp_lp = None; vehicle.COMP_V = 0.0
    if sag_on:   # slow part of the logged voltage: zero-phase first-order low-pass (forward + backward) at vbat_slow_hz on the log grid
        _a = 1.0 - np.exp(-2 * np.pi * plant.vbat_slow_hz * float(np.median(np.diff(bat_t)))); _y = bat_v.copy()
        for _i in range(1, len(_y)): _y[_i] = _y[_i - 1] + _a * (_y[_i] - _y[_i - 1])
        for _i in range(len(_y) - 2, -1, -1): _y[_i] = _y[_i + 1] + _a * (_y[_i] - _y[_i + 1])
        bat_slow = _y
    vehicle.BATTERY_FLOOR_N = float(plant.floor_force_n)   # REPORT_23
    vehicle.FORCE_MAP = (float(plant.force_map_a2), float(plant.force_map_a1), float(plant.force_map_a0), float(plant.force_knee_r0_n), float(plant.force_knee_slope))   # REPORT_26
    drag_c = np.array([plant.motor_drag_m1, plant.motor_drag_m2, plant.motor_drag_m3, plant.motor_drag_m4]) if max(plant.motor_drag_m1, plant.motor_drag_m2, plant.motor_drag_m3, plant.motor_drag_m4) > 0 else None
    if drag_c is not None: drag_c = np.where(drag_c > 0, drag_c, 1.0)
    motor_ratios = np.array([plant.motor_ratio_m1, plant.motor_ratio_m2, plant.motor_ratio_m3, plant.motor_ratio_m4]) if max(plant.motor_ratio_m1, plant.motor_ratio_m2, plant.motor_ratio_m3, plant.motor_ratio_m4) > 0 else None
    if motor_ratios is not None: motor_ratios = np.where(motor_ratios > 0, motor_ratios, 1.0)
    lag_ms = plant.motor_lag_ms if variant.motor_lag_ms is None else variant.motor_lag_ms
    motor_alpha = dt / (lag_ms * 1e-3 + dt)
    lag_down_ms = getattr(plant, 'motor_lag_down_ms', 0.0)
    motor_alpha_down = dt / (lag_down_ms * 1e-3 + dt) if lag_down_ms > 0 else motor_alpha
    lag2_ms = getattr(plant, 'motor_lag2_ms', 0.0)
    motor_alpha2 = dt / (lag2_ms * 1e-3 + dt) if lag2_ms > 0 else None
    stage2 = body.forces.copy()
    fast_state = None; slow_state = None   # REPORT_46 O2
    _ls = np.array([plant.motor_lag_scale_m1, plant.motor_lag_scale_m2, plant.motor_lag_scale_m3, plant.motor_lag_scale_m4]); lag_scale = np.where(_ls > 0, _ls, 1.0) if _ls.max() > 0 else None   # REPORT_40 J1 (opt-in)
    coast_c = float(getattr(plant, 'motor_coast_c', 0.0))   # REPORT_37 FC (opt-in)
    if coast_c > 0: rpm_prev = np.sqrt(np.maximum(body.forces, 0.0) / config.MOTOR_RPM_TO_FORCE) * 60.0 / (2 * np.pi)
    command_delay_s = config.COMMAND_DELAY_S if plant.command_delay_ms < 0 else plant.command_delay_ms * 1e-3
    command_queue = []; cmd_state = None; tf_state = None
    att_delay_ms = float(getattr(plant, 'att_delay_ms', 0.0)); att_queue = []
    att_est_delay = float(getattr(plant, 'att_est_model', 0.0)); att_est_on = att_est_delay > 0; att_est_queue = []
    if att_est_on:
        att_est_co = (sensors._lpf2p_coeffs(1000.0, 116.0), sensors._lpf2p_coeffs(1000.0, 80.0)); att_est_state = [(np.zeros(3), np.zeros(3)), (np.zeros(3), np.zeros(3))]
    commanded = body.forces.copy(); cmd_state = commanded.copy()
    external_force = np.zeros(3)
    plume = np.zeros(3)
    n_ticks = int(plan.total_s / dt)
    chirp_arr = None
    if cfg.setpoint_chirp is not None:   # REPORT_48 Q2
        _c = cfg.setpoint_chirp; n_ticks = int((config.TAKEOFF_S + config.HOLD_S + _c['t0'] + _c['T'] + _c['hold']) / dt)
        _tt = np.arange(n_ticks) * dt - (config.TAKEOFF_S + config.HOLD_S); _tau = np.clip(_tt - _c['t0'], 0.0, _c['T']); _r = _c['f1'] / _c['f0']
        _ph = 2 * np.pi * _c['f0'] * _c['T'] / np.log(_r) * (_r ** (_tau / _c['T']) - 1.0)   # logarithmic sweep f0 -> f1 over T
        _env = np.clip(np.minimum(_tau, _c['T'] - _tau) / max(_c['taper'], 1e-6), 0.0, 1.0); _env = 0.5 - 0.5 * np.cos(np.pi * _env); _env[(_tt < _c['t0']) | (_tt > _c['t0'] + _c['T'])] = 0.0
        _fi = _c['f0'] * _r ** (_tau / _c['T']); _amp_t = _c['amp'] if _c.get('ramp') is None else _c['amp0'] + (_c['amp'] - _c['amp0']) * np.clip(_tau / _c['ramp'], 0.0, 1.0); _p = -_env * _amp_t / (2 * np.pi * _fi) ** 2 * np.sin(_ph)   # REPORT_61: optional amplitude ramp amp0 -> amp over `ramp` s (keys amp0, ramp; absent = flat, bit-identical)   # REPORT_49: the CONSISTENT triple: position chirp (zero mean, smooth envelope), velocity / acceleration / jerk as its numerical derivatives (an earlier version integrated the acceleration and removed a linear fit, which left offsets: wrong low-frequency response)
        _v = np.gradient(_p, dt); _a = np.gradient(_v, dt); _j = np.gradient(_a, dt)
        chirp_arr = (_a, _v, _p, _j); chirp_pos0 = np.array(plan.setpoint(config.TAKEOFF_S + config.HOLD_S)[0], float)
        stream_pk = None
        if _c.get('stream') is not None:   # REPORT_49 R1: the chirp as a STREAMED full-state setpoint (cmdFullState): packets at hz, int16 mm / mm/s / mm/s^2 truncation (cflib int()), jerk = snap = 0 (the firmware fullStateDecoder), arrival latency + jitter, packet loss (iid or burst), zero-order hold between arrivals
            _S = _c['stream']; _rng = np.random.default_rng(int(_S.get('seed', 0))); _hz = float(_S.get('hz', 100.0)); _nk = int((n_ticks * dt - (config.TAKEOFF_S + config.HOLD_S)) * _hz); _tk = np.arange(_nk) / _hz
            _ik = np.clip(((_tk + config.TAKEOFF_S + config.HOLD_S) / dt).astype(int), 0, n_ticks - 1); _ax = _c['axis']
            _P = np.tile(chirp_pos0, (_nk, 1)); _V = np.zeros((_nk, 3)); _A = np.zeros((_nk, 3)); _P[:, _ax] += _p[_ik]; _V[:, _ax] = _v[_ik]; _A[:, _ax] = _a[_ik]
            _Jm = np.zeros((_nk, 3))
            if _S.get('jerk'): _Jm[:, _ax] = _j[_ik]   # REPORT_50 T1 (experiment only, NOT what the firmware receives): deliver the true jerk too
            _P, _V, _A = [np.trunc(x * 1000.0) / 1000.0 for x in (_P, _V, _A)]
            lost = np.zeros(_nk, bool)
            if _S.get('loss', 0.0) > 0 and not _S.get('burst'): lost = _rng.random(_nk) < _S['loss']
            if _S.get('burst'):   # Gilbert-Elliott: mean loss `loss`, mean burst length `burst` packets
                _pb = 1.0 / _S['burst']; _pg = _pb * _S['loss'] / max(1.0 - _S['loss'], 1e-9); _bad = False
                for _k in range(_nk): _bad = (_rng.random() > _pb) if _bad else (_rng.random() < _pg); lost[_k] = _bad
            _arr = _tk + _S.get('latency_ms', 0.0) * 1e-3 + np.abs(_rng.normal(0, _S.get('jitter_ms', 0.0) * 1e-3, _nk)); _arr = np.maximum.accumulate(_arr)
            _keep = ~lost; stream_pk = dict(t=_arr[_keep], P=_P[_keep], V=_V[_keep], A=_A[_keep], J=_Jm[_keep])
    scenario_s = plan.scenario_s
    rows = []
    state_rows = []
    cmd_rows = []

    rp = cfg.plant_replay; rp_out = []
    hold_n = int(getattr(plant, 'hl_hold_ticks', 0.0)); snap_on = getattr(plant, 'setpoint_snap', 0.0) > 0; sp_hold = None
    for i in range(n_ticks):
        t = i * dt
        ts = plan.scenario_time(t)
        top_position, top_velocity = plan.top_vehicle(t)
        if bat_t is not None: vehicle.BATTERY_V = float(np.interp(ts, bat_t, bat_v))   # REPORT_36 voltage_from_log
        if sag_on and bat_t is not None:   # REPORT_44 M2: slow logged voltage minus the sag of the simulated command
            _vs = float(np.interp(ts, bat_t, bat_slow)); vehicle.BATTERY_V = _vs - plant.vbat_sag_v_per_duty * sag_state
        if rp is not None and i % 2 == 0:   # REPORT_38 H1(b)
            rk = int(round((ts - rp['t0']) / 0.002))
            if rk in rp['reset']:
                w_, q_, f_, v_ = rp['reset'][rk]; body.w = np.array(w_, float); body.q = np.array(q_, float); body.forces = np.array(f_, float); body.v = np.array(v_, float)
                commanded = vehicle.forces_from_pwm(rp['pwm'][rk], vehicle.BATTERY_V); command_queue.clear(); stage2 = body.forces.copy(); rotor_prev = None; fast_state = None; slow_state = None
                if coast_c > 0: rpm_prev = np.sqrt(np.maximum(body.forces, 0.0) / config.MOTOR_RPM_TO_FORCE) * 60.0 / (2 * np.pi)
        if plan.has_top and i % config.PEER_EVERY_TICKS == 0:
            pp = top_position + (sen._normal(plant.peer_pos_noise_m, 3) if plant.peer_pos_noise_m > 0 else 0.0)
            fw.oot_set_peer(0, float(pp[0]), float(pp[1]), float(pp[2]), int(i))
        if hold_n > 1 and i % hold_n != 0 and sp_hold is not None:
            pr, vr, ar, jr, sn = sp_hold
        else:
            pr, vr, ar, jr = plan.setpoint(t)
            sn = (plan.setpoint(t + 2e-3)[3] - plan.setpoint(t - 2e-3)[3]) / 4e-3 if snap_on else None
            if chirp_arr is not None and ts >= 0.0:   # REPORT_48 Q2: solo hover + lateral chirp
                _k = min(i, n_ticks - 1); _ax = cfg.setpoint_chirp['axis']; pr = chirp_pos0.copy(); vr = np.zeros(3); ar = np.zeros(3); jr = np.zeros(3)
                pr[_ax] += chirp_arr[2][_k]; vr[_ax] = chirp_arr[1][_k]; ar[_ax] = chirp_arr[0][_k]; jr[_ax] = chirp_arr[3][_k]
                sn = np.zeros(3) if snap_on else None   # REPORT_49: the chirp setpoint has no snap (an earlier version kept the scenario's own snap during the first 9 s)
                if stream_pk is not None:   # REPORT_49 R1: what the firmware holds after the last arrived packet (zero-order hold), jerk 0
                    _q = int(np.searchsorted(stream_pk['t'], ts, 'right')) - 1
                    if _q >= 0: pr = stream_pk['P'][_q].copy(); vr = stream_pk['V'][_q].copy(); ar = stream_pk['A'][_q].copy(); jr = stream_pk['J'][_q].copy()
                    else: pr = chirp_pos0.copy(); vr = np.zeros(3); ar = np.zeros(3); jr = np.zeros(3)
            sp_hold = (pr, vr, ar, jr, sn)
        _set_xyz(setpoint.position, pr)
        _set_xyz(setpoint.velocity, vr)
        if variant.feedforward_scale is not None:
            ar = ar * variant.feedforward_scale
            jr = jr * variant.feedforward_scale
        _set_xyz(setpoint.acceleration, ar)
        _set_xyz(setpoint.jerk, jr)
        if sn is not None: _set_xyz(setpoint.snap, sn)

        if cfg.record_state and i % cfg.record_every == 0:
            state_rows.append([ts, *body.x, *body.v, *body.q, *body.w, *pr, *vr, *ar])
        measured_x, measured_v = sen.state(body.x, body.v)
        _set_xyz(state.position, measured_x)
        _set_xyz(state.velocity, measured_v)
        qx, qy, qz, qw = map(float, body.q)
        if att_est_on:  # desk S1-gap AJ: attitude estimator model (chain-filtered attitude, measured delay)
            v = np.array([qx, qy, qz])
            for k, co in enumerate(att_est_co):
                b0, b1, b2, a1, a2 = co; d1, d2 = att_est_state[k]; d0 = v - d1 * a1 - d2 * a2; v = d0 * b0 + d1 * b1 + d2 * b2; att_est_state[k] = (d0, d1)
            att_est_queue.append(v.copy()); n_e = int(att_est_delay); f_e = att_est_delay - n_e
            if len(att_est_queue) > n_e + 2: att_est_queue.pop(0)
            vd = att_est_queue[0] if len(att_est_queue) < n_e + 2 else (1.0 - f_e) * att_est_queue[-1 - n_e] + f_e * att_est_queue[-2 - n_e]
            wq = float(np.sqrt(max(1.0 - float(vd @ vd), 0.0))); qd = np.array([vd[0], vd[1], vd[2], wq]); qd = qd / np.linalg.norm(qd); qx, qy, qz, qw = map(float, qd)
        if att_delay_ms > 0:  # desk S1-gap: the controller sees an older attitude
            att_queue.append((qx, qy, qz, qw))
            if len(att_queue) > int(att_delay_ms) + 2: att_queue.pop(0)
            n_a = int(att_delay_ms); f_a = att_delay_ms - n_a
            if len(att_queue) < n_a + 2: q_d = np.array(att_queue[0])
            else: q_d = (1.0 - f_a) * np.array(att_queue[-1 - n_a]) + f_a * np.array(att_queue[-2 - n_a])
            q_d = q_d / np.linalg.norm(q_d); qx, qy, qz, qw = map(float, q_d)
        (
            state.attitudeQuaternion.x,
            state.attitudeQuaternion.y,
            state.attitudeQuaternion.z,
            state.attitudeQuaternion.w,
        ) = qx, qy, qz, qw
        attitude = Rotation.from_quat(body.q)
        rotation = attitude.as_matrix()
        euler = attitude.as_euler(
            'xyz', degrees=True
        )  # roll, pitch, yaw (deg); the firmware state uses the legacy pitch sign
        if att_delay_ms > 0 or att_est_on: euler_ctl = Rotation.from_quat([qx, qy, qz, qw]).as_euler('xyz', degrees=True)
        else: euler_ctl = euler
        state.attitude.roll, state.attitude.pitch, state.attitude.yaw = (
            float(euler_ctl[0]),
            float(-euler_ctl[1]),
            float(euler_ctl[2]),
        )
        gyro_deg = sen.gyro(body.w); _set_xyz(sens.gyro, gyro_deg)

        if controller.tree:
            _sf_true = rotation.T @ (body.previous_acceleration + np.array([0, 0, g])) / g
            if imu_rz != 0.0:   # AUDIT 2026-11-30 (opt-in): accelerometer at r = (0, 0, imu_rz) from the centre of gravity: + alpha x r + w x (w x r), body frame
                _al = (body.w - imu_w_prev) / dt; _r = np.array([0.0, 0.0, imu_rz]); _sf_true = _sf_true + (np.cross(_al, _r) + np.cross(body.w, np.cross(body.w, _r))) / g
            imu_w_prev = body.w.copy()
            specific_force = sen.accelerometer(_sf_true)
            _set_xyz(sens.acc, specific_force)
            rot_acc = Rotation.from_quat([qx, qy, qz, qw]).as_matrix() if (getattr(plant, 'acc_world_est_att', 0.0) > 0 and (att_delay_ms > 0 or att_est_on)) else rotation   # BW: firmware rotates with the estimator R
            _set_xyz(state.acc, rot_acc @ specific_force - np.array([0, 0, 1.0]))  # world frame, gravity excluded [g]
            _rpm_tel = sen.rpm(body.forces); fw.oot_set_rpm(*_rpm_tel)
            if rp is not None and i % 2 == 0 and 0 <= rk < len(rp['pwm']): rp_out.append([rk, *gyro_deg, *_rpm_tel, *body.forces, *body.w])
        if ekf_on and not controller.tree:   # F4 (opt-in, only with FRSIM_FBL_EKF=1; FBL otherwise never reaches this line with ekf_on): the accelerometer the estimator needs, same code as the tree branch
            _sf_true = rotation.T @ (body.previous_acceleration + np.array([0, 0, g])) / g
            if imu_rz != 0.0:
                _al = (body.w - imu_w_prev) / dt; _r = np.array([0.0, 0.0, imu_rz]); _sf_true = _sf_true + (np.cross(_al, _r) + np.cross(body.w, np.cross(body.w, _r))) / g
            imu_w_prev = body.w.copy()
            specific_force = sen.accelerometer(_sf_true)
        if ekf_on:   # REPORT_30: the controller reads what the flown estimator task published at the end of the previous step (estimator_kalman.c:285-296)
            if float(np.max(commanded)) > 0.03: flying_last = i   # supervisor isFlyingCheck: a motor above idle, held 2 s (supervisor.c:191-212)
            s_e = est.step(gyro_deg, specific_force, body.x, body.q, flying=(i - flying_last) < 2000)
            _set_xyz(state.position, s_e['pos']); _set_xyz(state.velocity, s_e['vel']); _set_xyz(state.acc, s_e['acc'])
            state.attitudeQuaternion.x, state.attitudeQuaternion.y, state.attitudeQuaternion.z, state.attitudeQuaternion.w = s_e['q']
            state.attitude.roll, state.attitude.pitch, state.attitude.yaw = s_e['rpy']
            if plant.ekf_acc_true_rot > 0: _set_xyz(state.acc, rotation @ specific_force - np.array([0, 0, 1.0]))   # CB diagnostic
            if cfg.record_state and i % cfg.record_every == 0: est_rows.append([ts, *s_e['pos'], *s_e['vel'], *s_e['q'], *s_e['acc'], *specific_force, *gyro_deg])
        if (not controller.tree) or i % 2 == 0:  # S0 - S3 at 500 Hz like the firmware, FBL at 1 kHz
            fw.controllerOmarIndi(omar, control, setpoint, sens, state, i)

        if i % 2 == 0:
            if plant.battery_comp_lp > 0 and vehicle.BATTERY_V > 0:   # REPORT_44 M2: firmware low-pass of the supply voltage used by the compensation
                comp_lp = vehicle.BATTERY_V if comp_lp is None else comp_lp + 0.01 * (vehicle.BATTERY_V - comp_lp); vehicle.COMP_V = float(comp_lp)
            if cfg.command_inject is not None:   # REPORT_50 T1
                _tx, _ty = control.torqueX, control.torqueY
                control.torqueX = _tx + float(np.interp(ts, cfg.command_inject[0], cfg.command_inject[1][:, 0], left=0.0, right=0.0)); control.torqueY = _ty + float(np.interp(ts, cfg.command_inject[0], cfg.command_inject[1][:, 1], left=0.0, right=0.0))
                forces = vehicle.mixer_forces(fw, control); control.torqueX, control.torqueY = _tx, _ty
            else:
                forces = vehicle.mixer_forces(fw, control)
            if sag_on:   # REPORT_44 M2: sag state = lagged (duty sum - its slow mean) of the command just computed
                _d = vehicle.LAST_DUTY; sag_slow += (1.0 - np.exp(-2 * np.pi * plant.vbat_slow_hz * 0.002)) * (_d - sag_slow); sag_state += (1.0 - np.exp(-0.002 / (plant.vbat_sag_tau_ms * 1e-3))) * ((_d - sag_slow) - sag_state)
            if rp is not None and 0 <= rk < len(rp['pwm']): forces = vehicle.forces_from_pwm(rp['pwm'][rk], vehicle.BATTERY_V)   # REPORT_38 H1(b)
            if cfg.record_cmd: cmd_rows.append([ts, control.thrustSi, control.torqueX, control.torqueY, control.torqueZ, *forces])
            if np.isfinite(forces).all():
                command_queue.append((t + command_delay_s, forces))
        if plant.command_delay_fractional:   # REPORT_54 X1 (opt-in): tick average of the delayed staircase over [t, t + dt)
            while command_queue and command_queue[0][0] <= t + 1e-9: _, cmd_state = command_queue.pop(0)
            _acc = cmd_state * 0.0; _tc = t; _vc = cmd_state
            for _rel, _f in command_queue:
                if _rel >= t + dt - 1e-9: break
                _acc = _acc + _vc * (_rel - _tc); _tc = _rel; _vc = _f
            commanded = (_acc + _vc * (t + dt - _tc)) / dt
        else:
            while command_queue and command_queue[0][0] <= t:
                _, commanded = command_queue.pop(0)
        if plant.thrust_linear_gain > 0:  # desk S1-gap U1: linear motor law
            target_force = np.minimum(np.maximum(plant.thrust_linear_gain * commanded, 0.0), plant.max_motor_force_n if plant.battery_voltage_v <= 0 else 1.0)   # BD: the thrust curve bounds the force
        else:
            target_force = vehicle.real_thrust(commanded, plant.max_motor_force_n, plant.thrust_law_gain_n)
        if motor_ratios is not None: target_force = target_force * motor_ratios   # REPORT_22 BC
        if plant.motor_lag_level_exp > 0:   # REPORT_23: level-dependent lag (alpha per motor from the current force)
            sc = (0.1 / np.maximum(body.forces, 0.01)) ** plant.motor_lag_level_exp
            if lag_scale is not None: sc = sc * lag_scale   # REPORT_40 J1
            alpha = np.where(target_force >= body.forces, 1.0 - np.exp(-dt / (lag_ms * 1e-3 * sc)), 1.0 - np.exp(-dt / ((lag_down_ms if lag_down_ms > 0 else lag_ms) * 1e-3 * sc)))
            if plant.motor_fast_w > 0 and plant.motor_fast_ms > 0:   # REPORT_46 O2: parallel fast component
                if fast_state is None: fast_state = body.forces.copy(); slow_state = body.forces.copy()
                alpha_f = 1.0 - np.exp(-dt / (plant.motor_fast_ms * 1e-3 * sc)); slow_state = slow_state + alpha * (target_force - slow_state); fast_state = fast_state + alpha_f * (target_force - fast_state)
                body.forces = (1.0 - plant.motor_fast_w) * slow_state + plant.motor_fast_w * fast_state
            else: body.forces = body.forces + alpha * (target_force - body.forces)
        elif motor_alpha2 is None and motor_alpha_down == motor_alpha:
            body.forces = body.forces + motor_alpha * (target_force - body.forces)
        else:  # desk S1-gap (c): asymmetric lag and / or a second lag in cascade
            alpha = np.where(target_force >= body.forces, motor_alpha, motor_alpha_down)
            if motor_alpha2 is None:
                body.forces = body.forces + alpha * (target_force - body.forces)
            else:
                stage2 = stage2 + alpha * (target_force - stage2)
                body.forces = body.forces + motor_alpha2 * (stage2 - body.forces)
        if coast_c > 0:   # REPORT_37 FC: the rpm cannot fall faster than the free coast d rpm / dt = -c rpm^2 (measured on the S1 / S3 flights)
            _lim = rpm_prev - coast_c * rpm_prev ** 2 * dt
            if plant.motor_coast_floor_only > 0: _lim = np.where(commanded <= vehicle.forces_from_pwm(np.full(4, 7000.0), vehicle.BATTERY_V) * (1.0 + 1e-9), _lim, 0.0)   # REPORT_41 K1: only motors commanded to the floor
            rpm_n = np.maximum(np.sqrt(np.maximum(body.forces, 0.0) / config.MOTOR_RPM_TO_FORCE) * 60.0 / (2 * np.pi), _lim)
            body.forces = config.MOTOR_RPM_TO_FORCE * (rpm_n * 2 * np.pi / 60.0) ** 2; rpm_prev = rpm_n
        thrust, torque = vehicle.wrench(body.forces)
        if drag_c is not None: torque = np.array([torque[0], torque[1], config.THRUST_TO_TORQUE_M * float(np.dot([-1.0, 1.0, -1.0, 1.0], drag_c * body.forces))])   # REPORT_25 BL: per-motor drag coefficients
        if plant.cog_offset_x_m != 0.0 or plant.cog_offset_y_m != 0.0: torque = torque + np.array([-plant.cog_offset_y_m * thrust, plant.cog_offset_x_m * thrust, 0.0])   # REPORT_25 BL: CoG offset
        if plant.torque_gain > 0:  # desk S1-gap: plant torque effectiveness (controller unaware)
            torque = torque * np.array([plant.torque_gain, plant.torque_gain, 1.0])  # roll / pitch only (yaw not identifiable in the logs)
        if plant.yaw_torque_gain > 0: torque = torque * np.array([1.0, 1.0, plant.yaw_torque_gain])   # REPORT_19
        if plant.yaw_drag_scale > 0: torque = torque * np.array([1.0, 1.0, plant.yaw_drag_scale])   # REPORT_20 (drag part only: applied before the rotor reaction below)
        if plant.rotor_inertia_kgm2 > 0:   # REPORT_19: rotor reaction torque from the rotor acceleration
            om = np.sqrt(np.maximum(body.forces, 0.0) / config.MOTOR_RPM_TO_FORCE)
            if rotor_prev is not None:
                react = plant.rotor_inertia_kgm2 * float(np.dot([-1.0, 1.0, -1.0, 1.0], om - rotor_prev)) / dt
                if react_delay_ticks > 0: react_buf.append(react); react = react_buf.pop(0)   # REPORT_21: delay of the reaction term only
                torque = torque + np.array([0.0, 0.0, react])
            rotor_prev = om
            if plant.rotor_gyro_off <= 0:   # REPORT_20 AV: gyroscopic coupling of the rotor angular momenta, tau = -J_r S (Omega x z) with S = sum s_i omega_i, s = -d = (+1, -1, +1, -1); body rates Omega = body.w
                S_rot = float(np.dot([1.0, -1.0, 1.0, -1.0], om)); torque = torque + plant.rotor_inertia_kgm2 * S_rot * np.array([-body.w[1], body.w[0], 0.0])
        if yaw_delay_ticks > 0: yaw_buf.append(float(torque[2])); torque = np.array([torque[0], torque[1], yaw_buf.pop(0)])   # REPORT_19: yaw-only delay
        if plant.torque_leadlag_g > 0 and plant.torque_leadlag_fz_hz > 0 and plant.torque_leadlag_fp_hz > 0:   # REPORT_59 L4b (opt-in): measured lead-lag torque response, Tustin at dt
            if tf_state is None:
                _kz = 2.0 / (dt * 2 * np.pi * plant.torque_leadlag_fz_hz); _kp = 2.0 / (dt * 2 * np.pi * plant.torque_leadlag_fp_hz); _g = plant.torque_leadlag_g
                tf_b0 = _g * (1 + _kz) / (1 + _kp); tf_b1 = _g * (1 - _kz) / (1 + _kp); tf_a1 = (1 - _kp) / (1 + _kp); tf_state = [np.array([torque[0], torque[1]]) * 0.0, np.array([torque[0], torque[1]]) * 0.0]   # [x_prev, y_prev]
            _x = np.array([torque[0], torque[1]]); _y = tf_b0 * _x + tf_b1 * tf_state[0] - tf_a1 * tf_state[1]; tf_state = [_x, _y]; torque = np.array([_y[0], _y[1], torque[2]])
        torque = torque + 1.0 * plume
        if cfg.torque_inject is not None: torque = torque + np.array([np.interp(ts, cfg.torque_inject[0], cfg.torque_inject[1][:, 0], left=0.0, right=0.0), np.interp(ts, cfg.torque_inject[0], cfg.torque_inject[1][:, 1], left=0.0, right=0.0), 0.0])   # REPORT_47 P2
        if plant.rate_damping_s != 0.0: torque = torque - plant.rate_damping_s * np.array([body.inertia[0] * body.w[0], body.inertia[1] * body.w[1], 0.0])   # REPORT_45 N1 (opt-in)

        if i % 2 == 0:  # downwash of the top vehicle (only when it is above)
            above = plan.has_top and top_position[2] > body.x[2]
            neighbours = [(top_position - body.x, top_velocity - body.v)] if above else []
            a_nn = net.acceleration(neighbours, float(body.x[2]), body.v, mass)
            external_force = np.asarray(a_nn, float) * mass * plant.downwash_scale
            plume = np.zeros(3)
            if above:
                plume += downwash.plume_torque(body.x, rotation, top_position, plant)

        if plant.lin_drag_s > 0:   # REPORT_31 CA(b): rotor drag, proportional to the body-frame horizontal velocity
            vb = rotation.T @ body.v; ext_total = external_force + rotation @ (-body.mass * plant.lin_drag_s * np.array([vb[0], vb[1], 0.0]))
        else: ext_total = external_force
        if dist_on:   # downwash buffeting torque, scaled by the plume factor at the body centre
            _dz = top_position[2] - body.x[2]
            if _dz > 0:
                _rho2 = (body.x[0] - top_position[0]) ** 2 + (body.x[1] - top_position[1]) ** 2
                _f = (0.4 / max(_dz, 0.05)) ** plant.plume_exponent * np.exp(-_rho2 / (2 * plant.plume_width_m ** 2))
                torque = torque + np.array([_f * dist_tq[i, 0], _f * dist_tq[i, 1], 0.0])
        body.step(rotation, attitude, thrust, torque, ext_total, variant.lateral_thrust_scale, dt)
        tilt = np.degrees(np.arccos(np.clip(rotation[2, 2], -1, 1)))
        if i % 10 == 0:
            rows.append([t, *(body.x - pr), euler[2], tilt, omar.fbl.active, omar.fbl.tripped, *body.x])
            if cfg.stop_on_crash and 0 < ts <= scenario_s and tilt >= crash_tilt:
                break
        if not np.isfinite(body.x).all() or (tilt > 120 and rp is None):   # REPORT_38: the open-loop plant replay re-initialises every window, a large tilt inside one window is a result, not an end
            break

    result = _summarize(np.array(rows), n_ticks, scenario_s, controller.tree, crash_tilt)
    if rp is not None: result.replay_out = np.array(rp_out)
    if cfg.record_cmd: result.cmd_trace = np.array(cmd_rows)
    if cfg.record_state:
        result.state_trace = np.array(state_rows)
        if ekf_on: result.est_trace = np.array(est_rows)   # ts, est pos (3), vel (3), q xyzw (4), acc world g (3), body specific force g (3), gyro deg/s (3)
    return result


def _summarize(r, n_ticks, scenario_s, tree, crash_tilt):
    """Turn the recorded rows into an EpisodeResult (RMS over the scoring window, crash rule)."""
    ts = r[:, 0] - config.TAKEOFF_S - config.HOLD_S
    window = (ts > config.SCORE_AFTER_S) & (ts <= scenario_s)
    late = (ts > (scenario_s / 2)) & (ts <= scenario_s)
    during = (ts > 0) & (ts <= scenario_s)

    def rms(a):
        """Root mean square in cm (NaN for an empty window)."""
        return 100 * float(np.sqrt(np.mean(a**2))) if a.size else float('nan')

    completed = len(r) * 10 >= n_ticks - 10
    tilt_max = float(r[during, 5].max()) if (ts > 0).any() else float('nan')
    active_pct = 100 * float(r[during, 6].mean()) if (ts > 0).any() else 0.0
    tripped = bool(r[:, 7].max())
    if tree:
        stable = bool(completed and tilt_max < crash_tilt)
    else:
        stable = bool(completed and not tripped and tilt_max < crash_tilt and active_pct > 99)
    crash_idx = np.nonzero(during & (r[:, 5] >= crash_tilt))[0]
    return EpisodeResult(
        stable=stable,
        completed=bool(completed),
        x_rms_cm=rms(r[window, 1]),
        y_rms_cm=rms(r[window, 2]),
        z_rms_cm=rms(r[window, 3]),
        tilt_max_deg=tilt_max,
        xy_steady_cm=100 * float(np.hypot(r[late, 1].mean(), r[late, 2].mean())) if late.any() else float('nan'),
        yaw_absmax_deg=float(np.abs(r[(ts > 0) & (ts <= scenario_s), 4]).max()) if (ts > 0).any() else float('nan'),
        tilt_rms_deg=float(np.sqrt(np.mean(r[window, 5] ** 2))) if window.any() else float('nan'),
        fbl_active_pct=active_pct,
        crash_time_s=(float(ts[crash_idx[0]]) if len(crash_idx) else None),
        n_samples=len(r),
        scenario_duration_s=float(scenario_s),
        trace=np.column_stack([ts, r[:, 1:]]),
    )
