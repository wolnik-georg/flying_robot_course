#!/usr/bin/env python3
"""Differentiable copy of the flown Kalman estimator core (kalman_core.c: predictDt, addProcessNoiseDt, kalmanCoreScalarUpdate, kalmanCoreUpdateWithPose / mm_pose.c, kalmanCoreFinalize, kalmanCoreExternalizeState) in PyTorch, batched over B rows (REPORT_33, milestone M1).
The firmware default parameters are the flown ones (the yaml does not set kalman.*; locSrv std 1e-3 / 0.05 is set by the caller).  float64 here, float32 in the C: the forward check against the firmware bindings is `checks/ekf_check.py`.
State: S (B, 9) = x y z (world), px py pz (body velocity), d0 d1 d2 (attitude error, zero after finalize); q (B, 4) = w x y z (as the C); R (B, 3, 3); P (B, 9, 9); `updated` (B,) bool (isUpdated).
Not ported: baro / flow / tdoa / tof / lighthouse branches (not on the flown path), the kalman supervisor reset (bounds 100 m, 10 m/s are never reached in a tracked flight), dragB / cop (defaults 0 in the compiled build: dragB_x/y/z = 0, cop = 0; the terms are kept)."""
import torch

G = 9.81                         # GRAVITY_MAGNITUDE of the C (9.81f)
EPS, MAX_COV, MIN_COV = 1e-6, 100.0, 1e-6
PAR = dict(attitudeReversion=0.001, dragB=(0.0, 0.0, 0.0), cop=(0.0, 0.0, 0.0), procNoiseAcc_xy=0.5, procNoiseAcc_z=1.0, procNoiseVel=0.0, procNoisePos=0.0, procNoiseAtt=0.0,
           measNoiseGyro_rollpitch=0.1, measNoiseGyro_yaw=0.1, stdDevInitialAttitude_rollpitch=0.01, stdDevInitialAttitude_yaw=0.01, stdDevInitialPosition_xy=100.0, stdDevInitialPosition_z=1.0, stdDevInitialVelocity=0.01)


def _sym_clamp(P):
    p = 0.5 * (P + P.transpose(-1, -2))
    p = torch.where(p > MAX_COV, torch.full_like(p, MAX_COV), p)
    d = torch.diagonal(p, dim1=-2, dim2=-1); d2 = torch.where(d < MIN_COV, torch.full_like(d, MIN_COV), d)
    return p - torch.diag_embed(d) + torch.diag_embed(d2)


def rot_from_q(q):
    w, x, y, z = q.unbind(-1)
    return torch.stack([w * w + x * x - y * y - z * z, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y,
                        2 * x * y + 2 * w * z, w * w - x * x + y * y - z * z, 2 * y * z - 2 * w * x,
                        2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, w * w - x * x - y * y + z * z], -1).reshape(*q.shape[:-1], 3, 3)


def qmul_wxyz(dq, q):
    """the C's rotation of the attitude by a delta quaternion (dq, q in [w, x, y, z])."""
    d0, d1, d2, d3 = dq.unbind(-1); q0, q1, q2, q3 = q.unbind(-1)
    return torch.stack([d0 * q0 - d1 * q1 - d2 * q2 - d3 * q3, d1 * q0 + d0 * q1 + d3 * q2 - d2 * q3, d2 * q0 - d3 * q1 + d0 * q2 + d1 * q3, d3 * q0 + d2 * q1 - d1 * q2 + d0 * q3], -1)


def init(B, start_pos, start_yaw=0.0, dtype=torch.float64, device='cpu'):
    """kalmanCoreInit with initialX/Y/Z = start_pos, initialYaw."""
    P = torch.zeros(B, 9, 9, dtype=dtype, device=device); sd = [PAR['stdDevInitialPosition_xy']] * 2 + [PAR['stdDevInitialPosition_z']] + [PAR['stdDevInitialVelocity']] * 3 + [PAR['stdDevInitialAttitude_rollpitch']] * 2 + [PAR['stdDevInitialAttitude_yaw']]
    P = P + torch.diag(torch.tensor([s * s for s in sd], dtype=dtype, device=device))
    S = torch.zeros(B, 9, dtype=dtype, device=device); S[:, 0:3] = torch.as_tensor(start_pos, dtype=dtype, device=device)
    yaw = torch.as_tensor(start_yaw, dtype=dtype, device=device)
    q0 = torch.stack([torch.cos(yaw / 2), torch.zeros_like(yaw), torch.zeros_like(yaw), torch.sin(yaw / 2)], -1).expand(B, 4).clone()
    return dict(S=S, q=q0, q_init=q0.clone(), R=torch.eye(3, dtype=dtype, device=device).expand(B, 3, 3).clone(), P=P, updated=torch.zeros(B, dtype=torch.bool, device=device))


def predict(st, acc, gyro, dt, flying):
    """kalmanCorePredict: acc (B, 3) m/s^2, gyro (B, 3) rad/s (the sub-sampler means), dt [s], flying (B,) bool.  Returns the new state dict."""
    S, q, R, P = st['S'], st['q'], st['R'], st['P']; B = S.shape[0]; dtype = S.dtype; dev = S.device
    fly = flying.to(torch.bool)
    ax, ay, az = acc.unbind(-1); gx, gy, gz = gyro.unbind(-1); dt2 = dt * dt
    px, py, pz = S[:, 3], S[:, 4], S[:, 5]
    A = torch.eye(9, dtype=dtype, device=dev).expand(B, 9, 9).clone()
    A[:, 0:3, 3:6] = R * dt
    A[:, 0, 6] = (py * R[:, 0, 2] - pz * R[:, 0, 1]) * dt; A[:, 1, 6] = (py * R[:, 1, 2] - pz * R[:, 1, 1]) * dt; A[:, 2, 6] = (py * R[:, 2, 2] - pz * R[:, 2, 1]) * dt
    A[:, 0, 7] = (-px * R[:, 0, 2] + pz * R[:, 0, 0]) * dt; A[:, 1, 7] = (-px * R[:, 1, 2] + pz * R[:, 1, 0]) * dt; A[:, 2, 7] = (-px * R[:, 2, 2] + pz * R[:, 2, 0]) * dt
    A[:, 0, 8] = (px * R[:, 0, 1] - py * R[:, 0, 0]) * dt; A[:, 1, 8] = (px * R[:, 1, 1] - py * R[:, 1, 0]) * dt; A[:, 2, 8] = (px * R[:, 2, 1] - py * R[:, 2, 0]) * dt
    dB = PAR['dragB']
    dragx = torch.where(fly, torch.full_like(gx, 1 - dt * dB[0]), torch.ones_like(gx)); dragy = torch.where(fly, torch.full_like(gx, 1 - dt * dB[1]), torch.ones_like(gx)); dragz = torch.where(fly, torch.full_like(gx, 1 - dt * dB[2]), torch.ones_like(gx))
    A[:, 3, 3] = dragx; A[:, 4, 3] = -gz * dt; A[:, 5, 3] = gy * dt
    A[:, 3, 4] = gz * dt; A[:, 4, 4] = dragy; A[:, 5, 4] = -gx * dt
    A[:, 3, 5] = -gy * dt; A[:, 4, 5] = gx * dt; A[:, 5, 5] = dragz
    A[:, 3, 6] = 0; A[:, 4, 6] = -G * R[:, 2, 2] * dt; A[:, 5, 6] = G * R[:, 2, 1] * dt
    A[:, 3, 7] = G * R[:, 2, 2] * dt; A[:, 4, 7] = 0; A[:, 5, 7] = -G * R[:, 2, 0] * dt
    A[:, 3, 8] = -G * R[:, 2, 1] * dt; A[:, 4, 8] = G * R[:, 2, 0] * dt; A[:, 5, 8] = 0
    d0, d1, d2 = gx * dt / 2, gy * dt / 2, gz * dt / 2
    A[:, 6, 6] = 1 - d1 * d1 / 2 - d2 * d2 / 2; A[:, 6, 7] = d2 + d0 * d1 / 2; A[:, 6, 8] = -d1 + d0 * d2 / 2
    A[:, 7, 6] = -d2 + d0 * d1 / 2; A[:, 7, 7] = 1 - d0 * d0 / 2 - d2 * d2 / 2; A[:, 7, 8] = d0 + d1 * d2 / 2
    A[:, 8, 6] = d1 + d0 * d2 / 2; A[:, 8, 7] = -d0 + d1 * d2 / 2; A[:, 8, 8] = 1 - d0 * d0 / 2 - d1 * d1 / 2
    Pn = A @ P @ A.transpose(-1, -2)
    # state prediction: flying branch (only the z acceleration) / ground branch (all three axes)
    zero = torch.zeros_like(ax)
    dxf, dyf, dzf = px * dt, py * dt, pz * dt + az * dt2 / 2
    dxg, dyg, dzg = px * dt + ax * dt2 / 2, py * dt + ay * dt2 / 2, pz * dt + az * dt2 / 2
    dx = torch.where(fly, dxf, dxg); dy = torch.where(fly, dyf, dyg); dz = torch.where(fly, dzf, dzg)
    X = S[:, 0] + R[:, 0, 0] * dx + R[:, 0, 1] * dy + R[:, 0, 2] * dz
    Y = S[:, 1] + R[:, 1, 0] * dx + R[:, 1, 1] * dy + R[:, 1, 2] * dz
    Z = S[:, 2] + R[:, 2, 0] * dx + R[:, 2, 1] * dy + R[:, 2, 2] * dz - G * dt2 / 2
    cx, cy, cz = PAR['cop']
    vcx = px + gy * cz - gz * cy; vcy = py + gz * cx - gx * cz; vcz = pz + gx * cy - gy * cx
    PXf = px + dt * (gz * py - gy * pz - G * R[:, 2, 0] - dB[0] * vcx)
    PYf = py + dt * (-gz * px + gx * pz - G * R[:, 2, 1] - dB[1] * vcy)
    PZf = pz + dt * (az + gy * px - gx * py - G * R[:, 2, 2] - dB[2] * vcz)
    PXg = px + dt * (ax + gz * py - gy * pz - G * R[:, 2, 0])
    PYg = py + dt * (ay - gz * px + gx * pz - G * R[:, 2, 1])
    PZg = pz + dt * (az + gy * px - gx * py - G * R[:, 2, 2])
    PX = torch.where(fly, PXf, PXg); PY = torch.where(fly, PYf, PYg); PZ = torch.where(fly, PZf, PZg)
    # attitude update by the gyro (quaternions [w, x, y, z])
    dtwx, dtwy, dtwz = dt * gx, dt * gy, dt * gz
    angle = torch.sqrt(dtwx * dtwx + dtwy * dtwy + dtwz * dtwz) + EPS
    ca, sa = torch.cos(angle / 2), torch.sin(angle / 2)
    dq = torch.stack([ca, sa * dtwx / angle, sa * dtwy / angle, sa * dtwz / angle], -1)
    tq = qmul_wxyz(dq, q)
    keep = 1.0 - PAR['attitudeReversion']
    tq = torch.where(fly[:, None], tq, keep * tq + PAR['attitudeReversion'] * st['q_init'])
    qn = tq / (torch.sqrt((tq * tq).sum(-1, keepdim=True)) + EPS)
    Sn = torch.cat([torch.stack([X, Y, Z, PX, PY, PZ], -1), S[:, 6:9]], -1)
    return dict(st, S=Sn, q=qn, P=Pn, updated=torch.ones_like(st['updated']))


def add_process_noise(st, dt, n=1):
    """kalmanCoreAddProcessNoise with dt = 1 ms (every stabilizer step); n = number of consecutive steps without another update in between (the diagonal increments simply add; symmetrise / clamp once)."""
    p = PAR; P = st['P']; dev = P.device; dtp = P.dtype
    a = torch.tensor([(p['procNoiseAcc_xy'] * dt * dt + p['procNoiseVel'] * dt + p['procNoisePos']) ** 2] * 2 + [(p['procNoiseAcc_z'] * dt * dt + p['procNoiseVel'] * dt + p['procNoisePos']) ** 2]
                     + [(p['procNoiseAcc_xy'] * dt + p['procNoiseVel']) ** 2] * 2 + [(p['procNoiseAcc_z'] * dt + p['procNoiseVel']) ** 2]
                     + [(p['measNoiseGyro_rollpitch'] * dt + p['procNoiseAtt']) ** 2] * 2 + [(p['measNoiseGyro_yaw'] * dt + p['procNoiseAtt']) ** 2], dtype=dtp, device=dev)
    return dict(st, P=_sym_clamp(P + n * torch.diag(a)))


def scalar_update(st, j, error, std, mask):
    """kalmanCoreScalarUpdate with H = e_j^T for the rows where `mask` is true (other rows unchanged)."""
    S, P = st['S'], st['P']; R_ = std * std
    PHT = P[:, :, j]; HPHR = P[:, j, j] + R_
    K = PHT / HPHR[:, None]
    Sn = S + K * error[:, None]
    P1 = P - K[:, :, None] * P[:, j, :][:, None, :]                  # (I - K H) P
    P2 = P1 - P1[:, :, j][:, :, None] * K[:, None, :]                # (I - K H) P (I - K H)^T
    p = 0.5 * (P2 + P2.transpose(-1, -2)) + R_ * K[:, :, None] * K[:, None, :]
    p = torch.where(p > MAX_COV, torch.full_like(p, MAX_COV), p)
    d = torch.diagonal(p, dim1=-2, dim2=-1); d2 = torch.where(d < MIN_COV, torch.full_like(d, MIN_COV), d); p = p - torch.diag_embed(d) + torch.diag_embed(d2)
    m = mask
    return dict(st, S=torch.where(m[:, None], Sn, S), P=torch.where(m[:, None, None], p, P), updated=st['updated'] | m)


def pose_update(st, pos_meas, quat_xyzw, std_pos, std_quat, mask):
    """kalmanCoreUpdateWithPose (mm_pose.c): 3 position scalar updates, then the orientation error of the measured quaternion against the filter's (small-angle, eq. 141 of Trawny)."""
    for i in range(3): st = scalar_update(st, i, pos_meas[:, i] - st['S'][:, i], std_pos, mask)
    qe = st['q']                                         # (w, x, y, z)
    qm = quat_xyzw[:, [3, 0, 1, 2]]                      # measured, (w, x, y, z)
    qinv = torch.cat([qe[:, :1], -qe[:, 1:]], -1)        # unit quaternion inverse (the C qinv of a normalised quaternion)
    mw, mx, my, mz = qm.unbind(-1); iw, ix, iy, iz = qinv.unbind(-1)
    rw = mw * iw - mx * ix - my * iy - mz * iz; rx = mw * ix + mx * iw + my * iz - mz * iy; ry = mw * iy - mx * iz + my * iw + mz * ix; rz = mw * iz + mx * iy - my * ix + mz * iw
    err = torch.stack([rx, ry, rz], -1) * (2.0 / rw)[:, None]
    for i in range(3): st = scalar_update(st, 6 + i, err[:, i], std_quat, mask)
    return st


def finalize(st):
    """kalmanCoreFinalize for the rows with isUpdated: move the attitude error into q (+ covariance rotation), rebuild R, reset d, symmetrise; clears isUpdated."""
    S, q, P, upd = st['S'], st['q'], st['P'], st['updated']
    v = S[:, 6:9]; v0, v1, v2 = v.unbind(-1)
    big = (v.abs().max(-1).values > 0.1e-3) & (v.abs().max(-1).values < 10)
    angle = torch.sqrt(v0 * v0 + v1 * v1 + v2 * v2) + EPS
    ca, sa = torch.cos(angle / 2), torch.sin(angle / 2)
    dq = torch.stack([ca, sa * v0 / angle, sa * v1 / angle, sa * v2 / angle], -1)
    tq = qmul_wxyz(dq, q); qn = tq / (torch.sqrt((tq * tq).sum(-1, keepdim=True)) + EPS)
    d0, d1, d2 = v0 / 2, v1 / 2, v2 / 2
    B = S.shape[0]; A = torch.eye(9, dtype=S.dtype, device=S.device).expand(B, 9, 9).clone()
    A[:, 6, 6] = 1 - d1 * d1 / 2 - d2 * d2 / 2; A[:, 6, 7] = d2 + d0 * d1 / 2; A[:, 6, 8] = -d1 + d0 * d2 / 2
    A[:, 7, 6] = -d2 + d0 * d1 / 2; A[:, 7, 7] = 1 - d0 * d0 / 2 - d2 * d2 / 2; A[:, 7, 8] = d0 + d1 * d2 / 2
    A[:, 8, 6] = d1 + d0 * d2 / 2; A[:, 8, 7] = -d0 + d1 * d2 / 2; A[:, 8, 8] = 1 - d0 * d0 / 2 - d1 * d1 / 2
    Pa = A @ P @ A.transpose(-1, -2)
    use = upd & big
    q2 = torch.where(use[:, None], qn, q); P2 = torch.where(use[:, None, None], Pa, P)
    R2 = rot_from_q(q2)
    S2 = torch.cat([S[:, :6], torch.zeros_like(S[:, 6:9])], -1)
    P3 = _sym_clamp(P2)
    return dict(st, S=torch.where(upd[:, None], S2, S), q=torch.where(upd[:, None], q2, q), R=torch.where(upd[:, None, None], R2, st['R']), P=torch.where(upd[:, None, None], P3, P), updated=torch.zeros_like(upd))


def externalize(st):
    """Controller view: position (B, 3), world velocity R p (B, 3), quaternion (x, y, z, w) (B, 4)."""
    S, R, q = st['S'], st['R'], st['q']
    vel = (R @ S[:, 3:6, None])[..., 0]
    return S[:, 0:3], vel, q[:, [1, 2, 3, 0]]


IDX = [0, 1, 2, 6, 7, 8]


def pose_update_joint(st, pos_meas, quat_xyzw, std_pos, std_quat, mask):
    """kalmanCoreUpdateWithPose as ONE joint update of the six independent scalar measurements (x, y, z, attitude error d0, d1, d2): identical posterior to the six sequential scalar updates of the C (independent measurements; the clamps of the C are not active in flight)."""
    S, P = st['S'], st['P']; B = S.shape[0]; dtype = S.dtype; dev = S.device
    qe = st['q']; qm = quat_xyzw[:, [3, 0, 1, 2]]; qinv = torch.cat([qe[:, :1], -qe[:, 1:]], -1)
    mw, mx, my, mz = qm.unbind(-1); iw, ix, iy, iz = qinv.unbind(-1)
    rw = mw * iw - mx * ix - my * iy - mz * iz; rx = mw * ix + mx * iw + my * iz - mz * iy; ry = mw * iy - mx * iz + my * iw + mz * ix; rz = mw * iz + mx * iy - my * ix + mz * iw
    eq = torch.stack([rx, ry, rz], -1) * (2.0 / rw)[:, None]
    err = torch.cat([pos_meas - S[:, 0:3], eq], -1)                                    # (B, 6)
    Rm = torch.diag(torch.tensor([std_pos ** 2] * 3 + [std_quat ** 2] * 3, dtype=dtype, device=dev))
    Hs = torch.zeros(6, 9, dtype=dtype, device=dev); Hs[torch.arange(6), torch.tensor(IDX)] = 1.0   # selection matrix of the measured states (matmul instead of advanced indexing: compile friendly)
    Pi = Hs @ P                                                                        # (B, 6, 9)
    Ss = Pi @ Hs.transpose(0, 1) + Rm
    Kt = torch.linalg.solve(Ss, Pi)                                                    # (B, 6, 9) = S^-1 H P  -> K = Kt^T
    K_ = Kt.transpose(-1, -2)                                                          # (B, 9, 6)
    Sn = S + (K_ @ err[..., None])[..., 0]
    P1 = P - K_ @ Pi
    P2 = P1 - (P1 @ Hs.transpose(0, 1)) @ K_.transpose(-1, -2)
    p = 0.5 * (P2 + P2.transpose(-1, -2)) + K_ @ Rm @ K_.transpose(-1, -2)
    p = torch.where(p > MAX_COV, torch.full_like(p, MAX_COV), p)
    d = torch.diagonal(p, dim1=-2, dim2=-1); d2 = torch.where(d < MIN_COV, torch.full_like(d, MIN_COV), d); p = p - torch.diag_embed(d) + torch.diag_embed(d2)
    m = mask
    return dict(st, S=torch.where(m[:, None], Sn, S), P=torch.where(m[:, None, None], p, P), updated=st['updated'] | m)


def window_step(st, acc_mean, gyro_mean, pos_meas, quat_xyzw, std_pos, std_quat, flying):
    """One 10 ms window of the estimator task when the mocap packet arrives at the same tick as the 100 Hz prediction (phase 0): predict (dt 10 ms), process noise (tick 0), pose update, finalize, process noise of ticks 1-9 (no update, no finalize)."""
    mask = torch.ones(st['S'].shape[0], dtype=torch.bool, device=st['S'].device)
    st = predict(st, acc_mean, gyro_mean, 0.010, flying)
    st = add_process_noise(st, 0.001, 1)
    st = pose_update_joint(st, pos_meas, quat_xyzw, std_pos, std_quat, mask)
    st = finalize(st)
    return add_process_noise(st, 0.001, 9)
