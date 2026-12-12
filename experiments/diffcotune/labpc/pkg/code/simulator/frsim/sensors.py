"""Sensor model: noise on position, velocity, gyro, accelerometer and rpm telemetry, and the state delay.

One random generator per episode (explicit seed). The DRAW ORDER per 1 ms tick is fixed (it defines the numbers):
position (3), velocity (3),
gyro (3), then for S0 - S3 accelerometer (3) and rpm (4, zero standard deviation but drawn).
"""

import numpy as np

from . import config


def _lpf2p_coeffs(sample_hz, cutoff_hz):
    """Coefficients of the firmware's lpf2p (2nd-order Butterworth biquad, src/utils/src/filter.c)."""
    ohm = np.tan(np.pi / (sample_hz / cutoff_hz))
    c = 1.0 + 2.0 * np.cos(np.pi / 4.0) * ohm + ohm * ohm
    b0 = ohm * ohm / c
    return b0, 2.0 * b0, b0, 2.0 * (ohm * ohm - 1.0) / c, (1.0 - 2.0 * np.cos(np.pi / 4.0) * ohm + ohm * ohm) / c


class Sensors:
    """Noise and delay of all sensors of one episode (see the module docstring for the draw order)."""
    def __init__(self, seed, plant, variant, tree, noise=True):
        self.noise = noise  # False: every noise term is exactly zero (delays stay)
        self.rng = np.random.default_rng(seed)
        self.plant = plant
        self.gyro_noise = (
            plant.gyro_noise_deg_s
            if variant.gyro_noise_scale is None
            else plant.gyro_noise_deg_s * variant.gyro_noise_scale
        )
        self.delay_ms = max(int(variant.state_delay_ms), int(getattr(plant, 'state_delay_ms', 0.0)))   # REPORT_29: plant option = variant md<N> (measured 10 ms, follow-up 18)
        self.tree = tree
        self._state_queue = []
        self._rpm_queue = []
        # desk S1-gap candidates (opt-in; all off = old behaviour and identical random draws)
        self._gyro_delay = int(getattr(plant, 'gyro_delay_ms', 0.0))
        self._gyro_queue = []
        lpf = float(getattr(plant, 'gyro_lpf_hz', 0.0))
        self._gyro_lpf = _lpf2p_coeffs(1000.0, lpf) if lpf > 0 else None
        self._gyro_lpf_state = np.zeros((2, 3))
        alpf = float(getattr(plant, 'acc_lpf_hz', 0.0))
        self._acc_lpf = _lpf2p_coeffs(1000.0, alpf) if alpf > 0 else None
        self._acc_lpf_state = None
        aibw = float(getattr(plant, 'acc_imu_bw_hz', 0.0))
        self._acc_imu = _lpf2p_coeffs(1000.0, aibw) if aibw > 0 else None
        self._acc_imu_state = None
        bw = float(getattr(plant, 'gyro_imu_bw_hz', 0.0))
        self._gyro_imu = _lpf2p_coeffs(1000.0, bw) if bw > 0 else None
        self._gyro_imu_state = np.zeros((2, 3))
        out_std = float(getattr(plant, 'gyro_noise_out_deg_s', 0.0))
        if out_std > 0:  # white noise at the sensor such that the cascade of the active filters gives out_std at the controller input
            h = np.zeros(4096); h[0] = 1.0
            for co in (self._gyro_imu, self._gyro_lpf):
                if co is not None:
                    b0, b1, b2, a1, a2 = co; d1 = d2 = 0.0; y = np.empty_like(h)
                    for k in range(len(h)):
                        d0 = h[k] - d1 * a1 - d2 * a2; y[k] = d0 * b0 + d1 * b1 + d2 * b2; d2 = d1; d1 = d0
                    h = y
            self.gyro_noise = out_std / float(np.sqrt((h ** 2).sum()))
        self._rpm_noise = float(getattr(plant, 'rpm_noise_shaped', 0.0)) > 0; self._rpm_spikes = float(getattr(plant, 'rpm_spikes', 0.0)) > 0
        if self._rpm_noise or self._rpm_spikes:  # desk S1-gap Y1 / Y2: own random stream, the draws of the default sensors stay untouched
            d = np.load(config.DATA_DIR / 'rpm_noise.npz'); self._rrng = np.random.default_rng(int(seed) + 7919)
            self._rfir = np.asarray(d['fir'], float) * np.array([float(getattr(plant, 'rpm_noise_scale_m%d' % k, 0.0)) or 1.0 for k in (1, 2, 3, 4)])[:, None]; self._rhist = np.zeros((4, self._rfir.shape[1] - 1))
            self._ramp = np.asarray(d['amp'], float); self._rdur = np.asarray(d['dur_rows'], int)
            self._rp_ev = float(d['rate_per_min_motor']) / 60000.0 * float(getattr(plant, 'rpm_spikes', 0.0)); self._rp_inv = float(d['invalid_per_min_motor']) / 60000.0 * float(getattr(plant, 'rpm_spikes', 0.0)); self._rleft = np.zeros(4, int); self._ramp_now = np.zeros(4); self._rinv = np.zeros(4, int)
        self._gbus = float(getattr(plant, 'gyro_bus_delay_ms', 0.0)); self._gbus_prev = None   # REPORT_65 opt-in fractional I2C read delay (ms, < 1)
        self._resc = int(getattr(plant, 'rpm_esc_lag', 0.0)); self._resc_y = None   # REPORT_66 opt-in: Bluejay commutation-period averaging (number of poles)
        self._rquant = int(getattr(plant, 'rpm_period_quant', 0.0))   # REPORT_65 opt-in: number of motor poles of the DShot period decode (0 = off)
        self._rwhite = float(getattr(plant, 'rpm_white_rpm', 0.0)); self._wrng = np.random.default_rng(int(seed) + 7927) if self._rwhite > 0 else None   # REPORT_64 opt-in white rpm noise (own stream)
        self._colored = None
        if float(getattr(plant, 'gyro_noise_colored', 0.0)) > 0:
            d = np.load(config.DATA_DIR / 'gyro_psd.npz')
            self._colored = (np.asarray(d['fir'], float), np.zeros((3, len(d['fir']) - 1)))

    def _normal(self, std, n):
        """Gaussian noise of standard deviation `std` (n values); zeros when the noise is switched off."""
        return self.rng.normal(0, std, n) if self.noise else np.zeros(n)

    def state(self, position, velocity):
        """Noisy position and velocity, delayed by the state delay (ms; 1 sample per ms)."""
        xm = position + self._normal(config.STATE_NOISE_POSITION_M, 3)
        vm = velocity + self._normal(config.STATE_NOISE_VELOCITY_M_S, 3)
        if self.delay_ms:
            self._state_queue.append((xm.copy(), vm.copy()))
            if len(self._state_queue) > self.delay_ms + 1:
                self._state_queue.pop(0)
            xm, vm = self._state_queue[0]
        return xm, vm

    def gyro(self, angular_velocity):
        """Gyro (deg/s) with vibration noise."""
        noise = self._normal(self.gyro_noise, 3)
        if self._colored is not None:  # (d) same draws, shaped to the real spectrum (unit variance in, same std out)
            fir, hist = self._colored
            w = noise / self.gyro_noise if self.gyro_noise else noise
            out = fir[0] * w + (hist * fir[1:]).sum(1)
            hist[:, 1:] = hist[:, :-1]; hist[:, 0] = w
            noise = out  # fir carries the absolute scale (deg/s) of the real controller-input gyro noise
        g = np.degrees(angular_velocity) + noise
        if self._gyro_delay:  # (a)
            self._gyro_queue.append(g.copy())
            if len(self._gyro_queue) > self._gyro_delay + 1:
                self._gyro_queue.pop(0)
            g = self._gyro_queue[0]
        if self._gyro_imu is not None:  # K: BMI088 internal filter (before the firmware low-pass), same biquad form
            b0, b1, b2, a1, a2 = self._gyro_imu
            d1, d2 = self._gyro_imu_state
            d0 = g - d1 * a1 - d2 * a2
            g = d0 * b0 + d1 * b1 + d2 * b2
            self._gyro_imu_state = np.array([d0, d1])
        if self._gbus > 0:  # REPORT_65: I2C read time of gyro + accelerometer before the firmware sees the sample
            prev = g if self._gbus_prev is None else self._gbus_prev; self._gbus_prev = g.copy(); g = (1.0 - self._gbus) * g + self._gbus * prev
        if self._gyro_lpf is not None:  # (b) firmware lpf2pApply, one call per 1 ms tick
            b0, b1, b2, a1, a2 = self._gyro_lpf
            d1, d2 = self._gyro_lpf_state
            d0 = g - d1 * a1 - d2 * a2
            g = d0 * b0 + d1 * b1 + d2 * b2
            self._gyro_lpf_state = np.array([d0, d1])
        return g

    def accelerometer(self, specific_force_g):
        """Accelerometer reading (g) = true specific force + noise."""
        a = specific_force_g + self._normal(self.plant.accelerometer_noise_g, 3)
        if self._acc_imu is not None:  # REPORT_31 CE(a): BMI088 accelerometer internal filter (before the firmware lpf)
            b0, b1, b2, a1, a2 = self._acc_imu
            if self._acc_imu_state is None:
                dv = a / (b0 + b1 + b2); self._acc_imu_state = np.array([dv, dv])
            d1, d2 = self._acc_imu_state
            d0 = a - d1 * a1 - d2 * a2
            a = d0 * b0 + d1 * b1 + d2 * b2
            self._acc_imu_state = np.array([d0, d1])
        if self._acc_lpf is not None:  # firmware applyAxis3fLpf: lpf2pApply per axis, one call per 1 ms tick, filter running since boot (state set to the first sample's steady value)
            b0, b1, b2, a1, a2 = self._acc_lpf
            if self._acc_lpf_state is None:
                dv = a / (b0 + b1 + b2); self._acc_lpf_state = np.array([dv, dv])
            d1, d2 = self._acc_lpf_state
            d0 = a - d1 * a1 - d2 * a2
            a = d0 * b0 + d1 * b1 + d2 * b2
            self._acc_lpf_state = np.array([d0, d1])
        return a

    def _quant_period(self, val):
        """REPORT_65 (opt-in): the telemetry value the flown firmware decodes (motors.c:586-592) from an ESC period word: period (us) = 1e7 * 12 / (poles * rpm) truncated to a 9-bit mantissa << exponent, rpm = (120e6 // period) // poles."""
        out = np.array(val, float); P = self._rquant
        for m in range(4):
            r = out[m]
            if r < 1.0: continue
            per = int(120000000.0 / (P * r)); e = 0
            while (per >> e) >= 512: e += 1
            per = (per >> e) << e
            if per > 0: out[m] = float((120000000 // per) // P)
        return out

    def _rpm_out(self, val):
        """Telemetry integers; with the desk S1-gap options Y1 / Y2 the measured shaped noise and the spikes / invalid codes are added AFTER the delay (telemetry level)."""
        if not (self._rpm_noise or self._rpm_spikes):
            if self._rquant > 0: val = self._quant_period(val)
            return [int(max(0, min(65535, value))) for value in val]
        val = np.array(val, float)
        if self._rpm_noise:
            w = self._rrng.normal(0.0, 1.0, 4); n = self._rfir[:, 0] * w + (self._rhist * self._rfir[:, 1:]).sum(1); self._rhist[:, 1:] = self._rhist[:, :-1]; self._rhist[:, 0] = w; val = val + n
            if self._rwhite > 0: val = val + self._wrng.normal(0.0, self._rwhite, 4)
        if self._rquant > 0: val = self._quant_period(val)
        out = []
        for m in range(4):
            v = val[m]
            if self._rpm_spikes:
                if self._rleft[m] > 0: self._rleft[m] -= 1; v += self._ramp_now[m]
                elif self._rrng.random() < self._rp_ev:
                    i = int(self._rrng.integers(len(self._ramp))); self._ramp_now[m] = self._ramp[i]; self._rleft[m] = max(2 * int(self._rdur[i]) - 1, 0); v += self._ramp_now[m]
                if self._rinv[m] > 0: self._rinv[m] -= 1; v = 65535.0
                elif self._rrng.random() < self._rp_inv: self._rinv[m] = 1; v = 65535.0
            out.append(int(max(0, min(65535, v))))
        return out

    def rpm(self, motor_forces):
        """Rpm telemetry from the true motor forces, delayed by the rpm delay (ms); integer values like the DShot
        telemetry."""
        ratio = float(getattr(self.plant, 'rpm_force_ratio', 0.0))
        if ratio > 0:  # desk S1-gap: the controller's force estimate from rpm = ratio x true force
            motor_forces = motor_forces * ratio
        dg = float(getattr(self.plant, 'rpm_diff_gain', 0.0))
        if dg > 0:  # desk S1-gap: differential telemetry gain about the collective
            mean = motor_forces.mean()
            motor_forces = mean + dg * (motor_forces - mean)
        exp_n = float(getattr(self.plant, 'rpm_force_exp', 0.0))
        if exp_n > 0:  # desk S1-gap: force ~ rpm^n; rpm of motor i = rpm of the mean force x (F_i / mean)^(1 / n)
            fm = max(float(motor_forces.mean()), 1e-9)
            rpm = (np.sqrt(fm / config.MOTOR_RPM_TO_FORCE) * 60.0 / (2 * np.pi)) * (np.maximum(motor_forces, 0.0) / fm) ** (1.0 / exp_n) + self._normal(0.0, 4)
        else:
            rpm = np.sqrt(np.maximum(motor_forces, 0.0) / config.MOTOR_RPM_TO_FORCE) * 60.0 / (2 * np.pi) + self._normal(0.0, 4)
        if self._resc > 0:  # REPORT_66: ESC commutation-period IIR (Bluejay Timing.asm), per 1 ms tick, in the period domain
            x = 1.0 / np.maximum(rpm, 1.0)
            if self._resc_y is None: self._resc_y = x.copy()
            erpm = rpm * self._resc / 2.0; Dv = np.where(erpm > 80000.0, 16.0, np.where(erpm > 40000.0, 8.0, 4.0)); n = rpm * self._resc / 20000.0
            al = 1.0 - (1.0 - 1.0 / Dv) ** n; self._resc_y = self._resc_y + al * (x - self._resc_y); rpm = np.where(rpm > 1.0, 1.0 / self._resc_y, rpm)
        self._rpm_queue.append(rpm.copy())
        if getattr(self.plant, 'rpm_delay_fractional', False):
            # Stage 5 (off by default): delay d = n + f ms with n = floor(d), f = d - n; the telemetry is the linear interpolation between the
            # samples n and n + 1 ms old (f = 0 gives exactly the whole-ms delay below). Before the queue is full the oldest sample is used, as below.
            d = float(self.plant.rpm_delay_ms); n = int(d); f = d - n
            if len(self._rpm_queue) > n + 2:
                self._rpm_queue.pop(0)
            q = self._rpm_queue
            val = q[0] if len(q) < n + 2 else (1.0 - f) * q[1] + f * q[0]
            return self._rpm_out(val)
        if len(self._rpm_queue) > int(self.plant.rpm_delay_ms) + 1:
            self._rpm_queue.pop(0)
        return self._rpm_out(self._rpm_queue[0])
