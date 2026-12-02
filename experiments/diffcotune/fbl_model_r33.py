#!/usr/bin/env python3
"""F4 step 2: the FBL tuning model on the candidate simulator KD (opt-in file; fbl_model.py is untouched except two default-off switches; select with env DIFFCOTUNE_PLANT=r33).
Same structure as the S0-S3 tuning model of the audit (s0_model_r27.py / s0_model_r33.py, desk/s1-audit, read only; values of KD from KD_frsim_overrides.json, read at import, env FBL_KD_FILE):
  * motor: linear law F_t = thrust gain x F_cmd x per-motor ratio, level-dependent asymmetric lag (up beta, down 42.15 ms, exponent 0.468), force knee 0.065 / 0.38 on the commanded force (as vehicle.mixer_forces_battery:
    the knee acts BEFORE the delay), command delay 2.4 ms as the tick average of the delayed staircase (frsim command_delay_fractional), plant mass 41.1 g, inertia x1.8 (yaw x 0.556), rotor drag, per-motor drag
    coefficients, centre-of-gravity offset torque, rotor reaction and gyroscopic coupling, accelerometer lever arm in the stored acceleration;
  * mixer / battery: FBL's legacy mixer counts (fbl_model.RAW_MIX) -> battery compensation at the supply voltage (3.6 V, or per row) -> cap (shift down, floor 7000) -> thrust curve -> knee: the same path as
    S0-S3's force-torque mixer (s0_model_r33.mixer_batt), only the controller output form differs (legacy PID mix, the controller's own law);
  * state source: the flown Kalman estimator (ekf_torch.py, a copy of the audit's), the controller reads the previous task output; gyro through the BMI088 116 Hz + firmware 80 Hz chain; accelerometer 30 Hz lpf feeds the
    estimator (FBL's law does not read it: no direct lever-arm effect; the estimator does);
  * noise in frsim's draw order for FBL on the estimator path (patch kd_fbl_ekf.patch): peer 3 (10 ms), state 6, gyro 3, accelerometer 3 per 1 ms tick (no rpm), mocap from default_rng(seed + 104729);
  * setpoint evaluated every 10 ticks and held (KD hl_hold_ticks 10).
Not modelled (as in the S0-S3 model): int truncation of the battery compensation, the BMI088 145 Hz accelerometer filter, the motor coast / sag options (off in KD).
rollout() has the signature of fbl_model.rollout; noise = list of B dicts from frsim_noise_fbl33 (or None = no sensor noise, estimator still run)."""
import math, os, sys, json
from pathlib import Path
import numpy as np
import torch
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fbl_model as F
import s0_model as S0
import s0_torch as T
import ekf_torch as K
from frsim import config

KD_FILE = Path(os.environ.get('FBL_KD_FILE', '/home/georg/Desktop/frc_desk_audit/experiments/desk_s1_gap/KD_frsim_overrides.json'))
KD = json.load(open(KD_FILE))
M_CTRL, G = S0.M, S0.G
M_PLANT = float(KD['plant_mass_kg'])
J_PLANT = tuple(float(v) for v in np.array(S0.J_PLANT) * float(KD['inertia_scale']) * np.array([1.0, 1.0, float(KD['yaw_inertia_scale'])]))
DRAG_K = float(KD['lin_drag_s'])
MOTOR_RATIO = tuple(float(KD['motor_ratio_m%d' % k]) for k in (1, 2, 3, 4))
DRAGC = tuple(float(KD['motor_drag_m%d' % k]) for k in (1, 2, 3, 4)); COG_X, COG_Y = float(KD['cog_offset_x_m']), float(KD['cog_offset_y_m']); JR = float(KD['rotor_inertia_kgm2'])
LAG_UP_MS, LAG_DOWN_MS, LAG_EXP = float(KD['motor_lag_ms']), float(KD['motor_lag_down_ms']), float(KD['motor_lag_level_exp'])
KNEE_R0, KNEE_SL = float(KD['force_knee_r0_n']), float(KD['force_knee_slope'])
CMD_DELAY = float(KD['command_delay_ms']); assert 2.0 <= CMD_DELAY < 3.0
IMU_RZ = float(KD['imu_offset_z_m'])
GYRO_STD, ACC_STD, MOCAP_STD, PEER_STD = float(KD['gyro_noise_out_deg_s']), float(KD['accelerometer_noise_g']), float(KD['ekf_pos_noise_m']), float(KD['peer_pos_noise_m'])
GYRO_BW, GYRO_LP, ACC_LP = float(KD['gyro_imu_bw_hz']), float(KD['gyro_lpf_hz']), float(KD['acc_lpf_hz'])
EKF_STD_POS, EKF_STD_QUAT = config.CALIBRATED_PLANT.ekf_pos_std, config.CALIBRATED_PLANT.ekf_quat_std
V_BATT = float(os.environ.get('FBL_R33_VBATT', KD['battery_voltage_v']))
HOLD = int(KD['hl_hold_ticks'])
BETA_START33 = np.array([float(KD['thrust_linear_gain']), LAG_UP_MS, float(KD['downwash_scale']), float(KD['plume_scale'])])
_C0, _C1, _C2, _C3 = -0.014058926705279723, 0.04265273261724981, 0.0018327760144017432, 0.0020576974784587178
_TMIN, _TMAX = 0.02136263065537499, 0.2
CHAIN_NORM = None
TRUNC = os.environ.get('FBL_R33_TRUNC', '0') == '1'


def beta_from33(psi, dtype, device):
    b = T.K(BETA_START33, dtype, device) * torch.exp(psi)
    return dict(gain=b[..., 0], lag=b[..., 1], dws=b[..., 2], plume_amp=S0.PLUME_AMP_FIT * b[..., 3])


def fitted_plant33(psi, volt=None):
    """frsim overrides of the model's beta (for dry-run 'real' flights and the preview): KD options with the fitted factors; FBL needs FRSIM_FBL_EKF=1 (kd_fbl_ekf.patch) because KD has ekf_on."""
    o = dict(KD); psi = np.asarray(psi, float)
    o['thrust_linear_gain'] = float(o['thrust_linear_gain'] * np.exp(psi[0])); o['motor_lag_ms'] = float(o['motor_lag_ms'] * np.exp(psi[1])); o['downwash_scale'] = float(o['downwash_scale'] * np.exp(psi[2])); o['plume_scale'] = float(o['plume_scale'] * np.exp(psi[3]))
    o['ekf_phase_ms'] = 0.0
    if volt is not None: o['battery_voltage_v'] = float(volt)
    return o


def _lpf2p(fs=1000.0, fc=30.0):
    ohm = math.tan(math.pi / (fs / fc)); c = 1.0 + 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm
    b0 = ohm * ohm / c
    return b0, 2.0 * b0, b0, 2.0 * (ohm * ohm - 1.0) / c, (1.0 - 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm) / c


def chain_norm():
    h = np.zeros(4096); h[0] = 1.0
    for co in (_lpf2p(1000.0, GYRO_BW), _lpf2p(1000.0, GYRO_LP)):
        b0, b1, b2, a1, a2 = co; d1 = d2 = 0.0; y = np.empty_like(h)
        for k in range(len(h)):
            d0 = h[k] - d1 * a1 - d2 * a2; y[k] = d0 * b0 + d1 * b1 + d2 * b2; d2 = d1; d1 = d0
        h = y
    return float(np.sqrt((h ** 2).sum()))


def _gyro_tick(w, noise, gstate):
    """gyro (deg/s) of one tick: BMI088 116 Hz biquad then firmware lpf2p 80 Hz; white input noise scaled so that the chain output has std GYRO_STD (frsim.sensors gyro_noise_out_deg_s)."""
    g = torch.rad2deg(w) + noise / CHAIN_NORM; new = []
    for stage, fc in enumerate((GYRO_BW, GYRO_LP)):
        b0, b1, b2, a1, a2 = _lpf2p(1000.0, fc); d1, d2 = gstate[:, :, stage, 0], gstate[:, :, stage, 1]
        d0 = g - d1 * a1 - d2 * a2; g = d0 * b0 + d1 * b1 + d2 * b2; new.append(torch.stack([d0, d1], -1))
    return g, torch.stack(new, 2)


def _cbrt(x): return torch.sign(x) * torch.abs(x).clamp(min=1e-30) ** (1.0 / 3.0)


def mixer_legacy_batt(mo, volt):
    """frsim vehicle.mixer_forces_battery on the legacy mixer counts mo (B, 4): battery compensation of mo / 65535 x 0.2 N (0 below THRUST_MIN), cap (shift all down by the excess over 65535, floor 7000), thrust curve at
    the supply voltage, floor rows -> THRUST_MIN, then the force knee."""
    Fm = (mo / 65535.0 * _TMAX).clamp(min=0.0)
    pp = -_C2 / (3 * _C3); rr = _C1 / (3 * _C3)
    q = pp ** 3 + (_C2 * _C1 - 3 * _C3 * (_C0 - Fm)) / (6 * _C3 ** 2); qrp = torch.sqrt(q * q + (rr - pp ** 2) ** 3)
    c = 65535.0 * (_cbrt(q + qrp) + _cbrt(q - qrp) + pp) / volt
    c = torch.where(Fm < _TMIN, torch.zeros_like(c), c)
    if TRUNC: c = c + (torch.trunc(c) - c).detach()          # opt-in (env FBL_R33_TRUNC=1, default off): frsim's int() of the battery-compensated value, straight-through
    red = (c.max(-1).values - 65535.0).clamp(min=0.0)
    pwm = (c - red[..., None]).clamp(min=7000.0)
    v = pwm / 65535.0 * volt; force = _C0 + _C1 * v + _C2 * v ** 2 + _C3 * v ** 3
    f = torch.where(pwm <= 7000.0 + 1e-9, torch.full_like(force, _TMIN), force)
    return torch.where(f < KNEE_R0, KNEE_R0 * (1.0 - KNEE_SL) + KNEE_SL * f, f)


def frsim_noise_fbl33(seed, n_ticks, has_top):
    """The sensor noise of frsim for FBL on the estimator path, one seed: dict(gyro (n_ticks, 3) deg/s white input, acc (n_ticks, 3) g, peer (n_peer, 3) m, mocap (n_poses, 3) m, pre (50, 3), phase).  Draw order per tick:
    [peer 3 if two-drone and tick % 10 == 0], state 6, gyro 3, accelerometer 3 (no rpm for FBL); mocap from default_rng(seed + 104729): phase, 50 pre-roll packets, then one per packet."""
    rng = np.random.default_rng(seed); gyro = np.zeros((n_ticks, 3)); acc = np.zeros((n_ticks, 3)); peer = []
    per = [(3 if (has_top and i % 10 == 0) else 0) + 12 for i in range(n_ticks)]; z = rng.standard_normal(sum(per)); pos = 0
    for i in range(n_ticks):
        if has_top and i % 10 == 0: peer.append(z[pos:pos + 3] * PEER_STD); pos += 3
        pos += 6; gyro[i] = z[pos:pos + 3] * GYRO_STD; pos += 3; acc[i] = z[pos:pos + 3] * ACC_STD; pos += 3
    erng = np.random.default_rng(seed + 104729); phase = int(erng.integers(0, 10)); pre = erng.normal(0, MOCAP_STD, (50, 3)); n_poses = n_ticks // 10 + 2
    mocap = erng.normal(0, MOCAP_STD, (n_poses, 3))
    return dict(gyro=gyro, acc=acc, peer=np.array(peer) if peer else np.zeros((0, 3)), mocap=mocap, pre=pre, phase=phase)


def _prepare_noise(noise, nb, B, dtype, device, has_top):
    n_ticks = 2 * nb
    if noise is None:
        z = lambda *s: torch.zeros(*s, dtype=dtype, device=device)
        return dict(gyro=z(nb, B, 2, 3), acc=z(nb, B, 2, 3), mocap=z(nb, B, 2, 3), pre=None, phase=[0] * B, peer=None)
    gyro = np.stack([n['gyro'][:n_ticks].reshape(nb, 2, 3) for n in noise], 1); acc = np.stack([n['acc'][:n_ticks].reshape(nb, 2, 3) for n in noise], 1)
    moc = np.zeros((nb, B, 2, 3))
    for b, n in enumerate(noise):
        for p, tick in enumerate(range(0, n_ticks, 10)): moc[tick // 2, b, tick % 2] = n['mocap'][p]      # shared phase 0 (frsim plant option ekf_phase_ms = 0)
    t = lambda a: torch.as_tensor(a, dtype=dtype, device=device)
    peer = None if not has_top else t(np.stack([n['peer'][:n_ticks // 10 + 1] for n in noise], 1))
    return dict(gyro=t(gyro), acc=t(acc), mocap=t(moc), pre=[n['pre'] for n in noise], phase=[0] * B, peer=peer)


def _preroll(B, start_pos, nzp, dtype, device):
    """500 ms static pre-roll of frsim.ekf.KalmanEstimator (as s0_model_r27._preroll)."""
    E = K.init(B, np.asarray(start_pos), 0.0, dtype, device); acc_sum = torch.zeros(B, 3, dtype=dtype, device=device); gyro_sum = torch.zeros(B, 3, dtype=dtype, device=device); not_fly = torch.zeros(B, dtype=torch.bool, device=device)
    qid = torch.tensor([[0.0, 0.0, 0.0, 1.0]], dtype=dtype, device=device).expand(B, 4); one_g = torch.tensor([[0.0, 0.0, 1.0]], dtype=dtype, device=device).expand(B, 3); zero3 = torch.zeros(B, 3, dtype=dtype, device=device)
    sp_ = torch.as_tensor(np.asarray(start_pos), dtype=dtype, device=device).expand(B, 3)
    pre = [torch.as_tensor(p, dtype=dtype, device=device) for p in nzp['pre']] if nzp['pre'] is not None else None
    npk = [0] * B
    with torch.no_grad():
        for now in range(500):
            if now % 10 == 0:
                if now > 0: E = K.predict(E, acc_sum / 10.0 * 9.81, gyro_sum / 10.0 * (math.pi / 180.0), 0.010, not_fly); acc_sum = torch.zeros_like(acc_sum); gyro_sum = torch.zeros_like(gyro_sum)
                else: E = K.predict(E, torch.zeros(B, 3, dtype=dtype, device=device), torch.zeros(B, 3, dtype=dtype, device=device), 0.0, not_fly)
            E = K.add_process_noise(E, 0.001); acc_sum = acc_sum + one_g; gyro_sum = gyro_sum + zero3
            arr = torch.tensor([(now - nzp['phase'][b]) % 10 == 0 for b in range(B)], device=device); mp = torch.zeros(B, 3, dtype=dtype, device=device)
            if pre is not None:
                for b in range(B):
                    if bool(arr[b]): mp[b] = pre[b][npk[b]]; npk[b] += 1
            E = K.pose_update(E, sp_ + mp, qid, EKF_STD_POS, EKF_STD_QUAT, arr); E = K.finalize(E)
    return E, acc_sum, gyro_sum


def _block(st, spk, tpk, jit_unused, gains, pr, has_top, nets, feed, flg, nz, do_pred, volt, peer_noise):
    """One control period (2 ms = ticks 2k, 2k+1), order of frsim.episode with the FBL estimator path: estimator snapshot -> sensors of tick 2k -> FBL step (legacy counts) -> mixer / battery / knee -> per tick:
    accelerometer lpf, estimator sums, delayed command (tick average), motor lag, plant."""
    x, v, q, w, F_, fst, cm1, cm2, tau_pl, a_prev, E, acc_sum, gyro_sum, lpf, gstate, om_prev = st
    res_on, rom_on, net_on = flg
    dtype, dev = x.dtype, x.device
    pe, ve, qe = K.externalize(E)
    gy0, gstate = _gyro_tick(w, nz['gyro'][:, 0], gstate)
    tp_feed = tpk[0] + (peer_noise if peer_noise is not None else 0.0)
    F.RAW_MIX = True
    try: fst, mo = F.fbl_step(fst, gains, spk, pe, ve, qe, gy0, tp_feed, feed, has_top, res_on, rom_on, net_on)
    finally: F.RAW_MIX = False
    cmd = mixer_legacy_batt(mo, volt)
    tp, tv = tpk
    Jp = T.K(J_PLANT, dtype, dev); gvec = T.K([0, 0, -G], dtype, dev); ge = T.K([0, 0, G], dtype, dev)
    fext_held = torch.zeros_like(x)
    b0, b1, b2, a1, a2 = _lpf2p(1000.0, ACC_LP)
    if do_pred:
        E = K.window_step(E, acc_sum / 10.0 * 9.81, gyro_sum / 10.0 * (math.pi / 180.0), x + nz['mocap'][:, 0], q, EKF_STD_POS, EKF_STD_QUAT, torch.ones(x.shape[0], dtype=torch.bool, device=dev))
        acc_sum = torch.zeros_like(acc_sum); gyro_sum = torch.zeros_like(gyro_sum)
    for sub in range(2):
        Rm = T.quat2rot(q)
        if sub == 0: gy = gy0
        else: gy, gstate = _gyro_tick(w, nz['gyro'][:, 1], gstate)
        sf = (Rm.transpose(-1, -2) @ ((a_prev + ge) / G)[..., None])[..., 0] + nz['acc'][:, sub]
        d1, d2 = lpf[..., 0], lpf[..., 1]; d0 = sf - d1 * a1 - d2 * a2; acc_f = d0 * b0 + d1 * b1 + d2 * b2; lpf = torch.stack([d0, d1], -1)
        acc_sum = acc_sum + acc_f; gyro_sum = gyro_sum + gy
        F_c = (CMD_DELAY - 2.0) * cm2 + (3.0 - CMD_DELAY) * cm1 if sub == 0 else cm1                  # tick average of the 2.4 ms delayed staircase (commands every 2 ms)
        F_t = pr['gain'][..., None] * F_c * T.K(MOTOR_RATIO, dtype, dev)
        F_t = torch.minimum(torch.clamp(F_t, min=0.0), torch.ones_like(F_t))
        sc = (0.1 / torch.clamp(F_, min=0.01)) ** LAG_EXP
        up = pr['lag'][..., None] * 1e-3 * sc; dn = LAG_DOWN_MS * 1e-3 * sc
        alpha = torch.where(F_t >= F_, 1.0 - torch.exp(-1e-3 / up), 1.0 - torch.exp(-1e-3 / dn))
        F_ = F_ + alpha * (F_t - F_); thrust = F_.sum(-1)
        tau = torch.stack([T.ARM * (-F_[..., 0] - F_[..., 1] + F_[..., 2] + F_[..., 3]), T.ARM * (-F_[..., 0] + F_[..., 1] + F_[..., 2] - F_[..., 3]), T.T2T * (-DRAGC[0] * F_[..., 0] + DRAGC[1] * F_[..., 1] - DRAGC[2] * F_[..., 2] + DRAGC[3] * F_[..., 3])], -1)
        tau = tau + torch.stack([-COG_Y * thrust, COG_X * thrust, torch.zeros_like(thrust)], -1)
        om_r = torch.sqrt(torch.clamp(F_, min=0.0) / config.MOTOR_RPM_TO_FORCE)
        react = JR * ((-om_r[..., 0] + om_r[..., 1] - om_r[..., 2] + om_r[..., 3]) - (-om_prev[..., 0] + om_prev[..., 1] - om_prev[..., 2] + om_prev[..., 3])) / 1e-3
        S_rot = om_r[..., 0] - om_r[..., 1] + om_r[..., 2] - om_r[..., 3]
        tau = tau + torch.stack([-JR * S_rot * w[..., 1], JR * S_rot * w[..., 0], react], -1); om_prev = om_r
        tau = tau + tau_pl
        if sub == 0:
            act = (tp[..., 2] > x[..., 2]) if has_top else torch.zeros(x.shape[:-1], dtype=torch.bool, device=dev)
            a_z = S0.NS2.faz(nets, tp - x, tv - v, x[..., 2], v, M_CTRL, act)
            fz = a_z * M_CTRL * pr['dws']
            fext_held = torch.cat([torch.zeros_like(x[..., :2]), fz[..., None]], -1)
            tq = torch.zeros_like(x)
            for rk in S0.ARMS:
                pk = x + Rm[..., :, 0] * rk[0] + Rm[..., :, 1] * rk[1]
                rho2 = (pk[..., 0] - tp[..., 0]) ** 2 + (pk[..., 1] - tp[..., 1]) ** 2
                dFk = -pr['plume_amp'] * (0.4 / torch.clamp(tp[..., 2] - pk[..., 2], min=0.05)) ** S0.PLUME_EXP * torch.exp(-rho2 / (2 * S0.PLUME_WIDTH ** 2))
                tq = tq + torch.stack([rk[1] * dFk, -rk[0] * dFk, torch.zeros_like(dFk)], -1)
            tau_pl = tq * act[..., None].to(tq.dtype)
        vb = (Rm.transpose(-1, -2) @ v[..., None])[..., 0]
        fdrag = (Rm @ (-M_PLANT * DRAG_K * torch.stack([vb[..., 0], vb[..., 1], torch.zeros_like(vb[..., 2])], -1)[..., None]))[..., 0]
        v_old = v
        v = v + (gvec + Rm[..., :, 2] * (thrust / M_PLANT)[..., None] + (fext_held + fdrag) / M_PLANT) * 1e-3
        a_prev = (v - v_old) / 1e-3
        x = x + v * 1e-3
        under = x[..., 2] <= 0.0
        vz = torch.where(under, torch.clamp(v[..., 2], min=0.0), v[..., 2]); hold = (under & (thrust < M_PLANT * G))[..., None]
        v = torch.cat([torch.where(hold, torch.zeros_like(v[..., :2]), v[..., :2]), vz[..., None]], -1)
        x = torch.cat([x[..., :2], torch.where(under, torch.zeros_like(x[..., 2]), x[..., 2])[..., None]], -1)
        w_old = w
        w = w + (tau - T.vcross(w, w * Jp)) / Jp * 1e-3
        r_imu = T.K([0.0, 0.0, IMU_RZ], dtype, dev).expand_as(w); a_prev = a_prev + (Rm @ (T.vcross((w - w_old) / 1e-3, r_imu) + T.vcross(w, T.vcross(w, r_imu)))[..., None])[..., 0]
        q = S0.qmul(S0.qexp((Rm @ w[..., None])[..., 0] * 1e-3), q); q = q / torch.linalg.norm(q, dim=-1, keepdim=True)
    return (x, v, q, w, F_, fst, cmd, cm1, tau_pl, a_prev, E, acc_sum, gyro_sum, lpf, gstate, om_prev)


_COMPILED = {}


def rollout(ref, phi, psi, dtype=torch.float64, device='cpu', keep_blocks=5, compile=False, n_blocks=None, noise=None, variant=None, volt=None):
    """Closed-loop FBL flight of one reference for B rows on the KD model (signature of fbl_model.rollout).  volt: None = V_BATT, a float, or a (B,) tensor (supply voltage per row).
    noise: None or a list of B dicts of frsim_noise_fbl33 (one seed per row)."""
    global CHAIN_NORM
    if CHAIN_NORM is None: CHAIN_NORM = chain_norm()
    variant = variant or F.VARIANT; flg = F.flags(variant)
    phi = torch.as_tensor(phi, dtype=dtype, device=device); psi = torch.as_tensor(psi, dtype=dtype, device=device)
    B = phi.shape[0]; nb = (ref.n_ticks // 2) if n_blocks is None else n_blocks
    t = lambda a: torch.as_tensor(np.asarray(a), dtype=dtype, device=device)
    sp = {k: t(getattr(ref, k)) for k in ('pos', 'vel', 'acc', 'jerk', 'top_pos', 'top_vel')}
    gains = F.gains_from(phi, dtype, device); pr = beta_from33(psi, dtype, device); nets = S0.net(dtype, device)
    vv = torch.as_tensor(V_BATT if volt is None else volt, dtype=dtype, device=device)
    volt_t = (vv.expand(B) if vv.ndim == 0 else vv)[:, None]
    zeros3 = torch.zeros(B, 3, dtype=dtype, device=device)
    x0 = (sp['pos'][0] * T.K([1., 1., 0.], dtype, device)); x = x0.expand(B, 3).clone()
    q = T.K([0., 0., 0., 1.], dtype, device).expand(B, 4).clone()
    F0 = torch.full((B, 4), M_CTRL * G / 4, dtype=dtype, device=device)
    nzp = _prepare_noise(noise, nb, B, dtype, device, ref.has_top)
    E, acc_sum, gyro_sum = _preroll(B, x0.cpu().numpy(), nzp, dtype, device)
    sf0 = torch.tensor([0.0, 0.0, 1.0], dtype=dtype, device=device) + nzp['acc'][0, :, 0]
    b0, b1, b2, a1, a2 = _lpf2p(1000.0, ACC_LP); dv = sf0 / (b0 + b1 + b2); lpf = torch.stack([dv, dv], -1)
    gstate = torch.zeros(B, 3, 2, 2, dtype=dtype, device=device)
    om0 = torch.sqrt(F0 / config.MOTOR_RPM_TO_FORCE).clone()
    st = (x, zeros3.clone(), q, zeros3.clone(), F0, torch.zeros(B, F.NFS, dtype=dtype, device=device), F0.clone(), F0.clone(), zeros3.clone(), zeros3.clone(), E, acc_sum, gyro_sum, lpf, gstate, om0)
    def mk(fd):          # the 10 ms blocks (k % 5 == 0) carry both the peer feed and the estimator prediction window
        return lambda st_, spk, tpk, g_, pr_, ht, nets_, nz_, volt_, pn_: _block(st_, spk, tpk, None, g_, pr_, ht, nets_, fd, flg, nz_, fd, volt_, pn_)
    fns = {}
    for fd in (True, False):
        if compile:
            if B > 1: S0._patch_inductor_loop_split()
            key = (flg, ref.has_top, fd, 'r33')
            if key not in _COMPILED: _COMPILED[key] = torch.compile(mk(fd), dynamic=False)
            fns[fd] = _COMPILED[key]
        else: fns[fd] = mk(fd)
    rows = {'x': [], 'v': [], 'q': [], 'w': [], 'ep': [], 'ev': [], 'eq': []}; idx = []
    for k in range(nb):
        i = 2 * k; ih = (i // HOLD) * HOLD
        if k % keep_blocks == 0:
            pe, ve, qe = K.externalize(st[10])
            rows['x'].append(st[0]); rows['v'].append(st[1]); rows['q'].append(st[2]); rows['w'].append(st[3]); rows['ep'].append(pe); rows['ev'].append(ve); rows['eq'].append(qe); idx.append(i)
        feed = (k % 5 == 0)
        pn = nzp['peer'][k // 5] if (feed and nzp['peer'] is not None and ref.has_top) else None
        nzk = dict(gyro=nzp['gyro'][k], acc=nzp['acc'][k], mocap=nzp['mocap'][k])
        st = fns[feed](st, (sp['pos'][ih], sp['vel'][ih], sp['acc'][ih], sp['jerk'][ih]), (sp['top_pos'][i], sp['top_vel'][i]), gains, pr, ref.has_top, nets, nzk, volt_t, pn)
    idx = np.array(idx)
    F.check_finite(ref, rows, 'rollout r33')
    return dict(t=ref.time_s[idx], idx=idx, x=torch.stack(rows['x']), v=torch.stack(rows['v']), q=torch.stack(rows['q']), w=torch.stack(rows['w']), est_pos=torch.stack(rows['ep']), est_vel=torch.stack(rows['ev']), est_q=torch.stack(rows['eq']),
                ref_pos=sp['pos'][idx], ref_vel=sp['vel'][idx], ref_q=S0._flat_rows(ref, idx, dtype, device), final=st)
