"""Constants of the simulated vehicle and the calibrated plant, and the location of the firmware bindings.

Vehicle: Crazyflie 2.1 Brushless with the thesis mass; inertia = the exact values of the Omar C controller tree (all
controllers use the
same inertia and mass). Plant values (motor lag, noise, downwash scale, plume) are the frozen calibration of 2026-10-30
(frsim/data/calibration.json). Nothing here depends on the working directory or on absolute paths.
"""

import json
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parent
SIMULATOR_DIR = PACKAGE_DIR.parent
DATA_DIR = PACKAGE_DIR / 'data'
RESULTS_DIR = SIMULATOR_DIR / 'results'
PATCH_DIR = SIMULATOR_DIR / 'firmware' / 'patches'

# ---- vehicle
# ---------------------------------------------------------------------------------------------------------------------
MASS_KG = 0.0427
GRAVITY = 9.81  # m/s^2
INERTIA_KG_M2 = np.diag([16.571710e-6, 16.655602e-6, 29.261652e-6])  # exact Omar C tree values
INERTIA_DIAG = np.diag(INERTIA_KG_M2).copy()
THRUST_MAX_N = 0.2  # per motor, battery compensation assumed ideal (platform CF21BL)
ARM_TORQUE_M = 0.707106781 * 0.050  # lever arm of the roll / pitch torque
THRUST_TO_TORQUE_M = 0.00569278844371417  # yaw torque per newton
ROTOR_POSITIONS_M = [
    (0.0354, -0.0354),
    (-0.0354, -0.0354),
    (-0.0354, 0.0354),
    (0.0354, 0.0354),
]  # x, y of the four rotors
MOTOR_RPM_TO_FORCE = 3.91194027330774e-08  # force = k * (rpm in rad/s)^2, used for the simulated rpm telemetry
THRUST_LAW_GAIN_N = 0.1098  # real thrust = 0.1098 N * (command / (0.2 N * 0.618))^2, calibrated at hover
THRUST_LAW_HOVER_COMMAND = 0.2 * 0.618

# ---- timing and flight plan
# --------------------------------------------------------------------------------------------------------
DT_S = 1e-3  # integration step
COMMAND_DELAY_S = 0.004  # motor command latency (commands are sent every 2 ms)
PEER_EVERY_TICKS = 10  # top-vehicle position is fed to the firmware every 10 ms
TAKEOFF_S, HOLD_S, LANDING_S, GROUND_S = 3.0, 1.5, 3.0, 1.0
SCORE_AFTER_S = 2.0  # errors are scored from 2 s after the scenario start
SCENARIO_ANCHOR_M = (0.0, 0.0, 0.5)
STATE_NOISE_POSITION_M = 0.0005
STATE_NOISE_VELOCITY_M_S = 0.005

# ---- crash rule: an episode is crashed (error 100 cm) when the tilt reaches the limit inside the scoring window
# --------------------------
CRASH_TILT_DEG = {'tree': 70.0, 'fbl': 45.0}

# ---- firmware bindings
# -----------------------------------------------------------------------------------------------------------
FIRMWARE_ENV = 'FRSIM_FIRMWARE_BUILD'
DEFAULT_FIRMWARE_BUILD = (
    SIMULATOR_DIR / '_build' / 'crazyflie-firmware' / 'build'
)  # where firmware/build_bindings.sh puts it


def firmware_build_dir():
    """Directory with `_cffirmware*.so` and `cffirmware.py`: env FRSIM_FIRMWARE_BUILD, else the default build
    location."""
    return Path(os.environ.get(FIRMWARE_ENV, str(DEFAULT_FIRMWARE_BUILD)))


# ---- calibrated plant
# ------------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Plant:
    """Plant parameters of one episode (before the robustness variant is applied)."""

    motor_lag_ms: float
    gyro_noise_deg_s: float
    accelerometer_noise_g: float
    rpm_delay_ms: float
    downwash_scale: float
    max_motor_force_n: float
    plume_amplitude_n: float
    plume_width_m: float
    plume_exponent: float
    thrust_law_gain_n: float = THRUST_LAW_GAIN_N  # gain of the quadratic thrust law (a plant value: DiffCoTune fits it)
    # ---- desk S1-gap candidates (2026-11-24), all opt-in, 0 = off = the old behaviour bit for bit
    gyro_delay_ms: float = 0.0  # (a) extra delay of the gyro reading (whole ms)
    gyro_lpf_hz: float = 0.0  # (b) firmware gyro low-pass: 2nd-order lpf2p at 1 kHz (BMI088 sensor driver uses 80 Hz); 0 = none
    acc_world_est_att: float = 0.0  # REPORT_28 BW: state->acc is rotated into the world frame with the ESTIMATOR attitude (kalman_core.c:793-796, R of the EKF), not the true one; 0 = off
    state_delay_ms: float = 0.0  # REPORT_29: delay of the position / velocity the controller sees (EKF effective delay, measured 10 ms in follow-up 18; = variant md10); 0 = none (old)
    hl_hold_ticks: float = 0.0  # REPORT_29 audit: high-level commander setpoint evaluated at RATE_HL_COMMANDER 100 Hz and held (crtp_commander_high_level.c:347, stabilizer_types.h:386); 0 = every tick (old)
    setpoint_snap: float = 0.0  # REPORT_29 audit: setpoint.snap = ev.snap (crtp_commander_high_level.c:398-400), the 4th derivative of the same reference; 0 = zero snap (old)
    peer_pos_noise_m: float = 0.0  # REPORT_29 audit: noise on the received peer position (mocap, same 0.5 mm as the own position), the firmware differentiates it (ns2_residual.c:186-211); 0 = exact (old)
    dist_tq_b1: float = 0.0  # REPORT_32 CH: downwash buffeting, input-equivalent body torque disturbance (x and y independent), rms in N m per axis AT PLUME FACTOR 1 in the bands 0.5-2 / 2-8 / 8-20 / 20-50 Hz (flat inside each band), scaled by the plume factor (0.4 / dz)^exp exp(-rho^2 / 2 w^2) at the body centre and applied only while the top vehicle is above; 0 = off (old)
    dist_tq_b2: float = 0.0
    dist_tq_b3: float = 0.0
    dist_tq_b4: float = 0.0
    acc_imu_bw_hz: float = 0.0  # REPORT_31 CE(a): BMI088 accelerometer internal filter (flown config BMI088_ACCEL_BW_OSR4 at ODR 1600 Hz, `sensors_bmi088_bmp3xx.c:459-461,981`, 145 Hz cut-off per the code comment), modelled as a 2nd-order Butterworth biquad at 1 kHz before the 30 Hz firmware lpf (the shape is not published, as for the gyro); 0 = none (old)
    ekf_pos_noise_m: float = 0.0  # REPORT_31 CD: mocap position noise (m) added to the packets that feed the EKF; 0 = the module value config.STATE_NOISE_POSITION_M (old)
    ekf_acc_true_rot: float = 0.0  # REPORT_31 CB DIAGNOSTIC ONLY (not firmware): with ekf_on, state.acc is rotated with the TRUE attitude instead of the EKF R, to isolate that element; 0 = firmware behaviour
    imu_offset_z_m: float = 0.0  # AUDIT 2026-11-30 (opt-in, 0 = old behaviour): height of the accelerometer above the centre of gravity (m, body z); the accelerometer then reads a_cg + alpha x r + w x (w x r). Measured on cf5: -0.0039 (AUDIT/01_rederive.md section 5)
    lin_drag_s: float = 0.0  # REPORT_31 CA(b): velocity-proportional horizontal rotor drag, F_body = -m k (v_bx, v_by, 0), k in 1/s (measured from the real body-frame acc x / y vs body velocity); 0 = off (old)
    ekf_on: float = 0.0  # REPORT_30: the flown Kalman estimator (estimator_kalman.c + kalman_core.c + mm_pose.c, the compiled firmware C, task glue in ekf.py) gives the controller position, velocity, attitude and acc; replaces att_est_model, att_delay_ms, state_delay_ms, acc_world_est_att (must be 0); 0 = off (old)
    ekf_latency_ms: float = 0.0  # REPORT_30: mocap capture -> arrival at the estimator (ms, whole); not in any log (no common time base), identified from the estimator signature
    ekf_pos_std: float = 1e-3  # flown yaml locSrv.extPosStdDev (crazyflies.yaml:843-844; firmware default 0.01)
    ekf_quat_std: float = 0.05  # flown yaml locSrv.extQuatStdDev (0.5e-1; firmware default 4.5e-3)
    ekf_quat_noise: float = 0.0  # mocap quaternion noise (not measured: 0)
    ekf_phase_ms: float = -1.0  # REPORT_33 M3: mocap packet phase within the 10 ms period (whole ms); -1 = random per episode (old, drawn from the estimator stream); >= 0 = fixed (the draw is still consumed, so every other random number is unchanged)
    ekf_period_ms: float = 10.0  # mocap packet interval (OptiTrack 100 Hz, motion_capture.yaml deadline 100; uSD locsrv_tick median 10 ms)
    acc_lpf_hz: float = 0.0  # REPORT_28: firmware accelerometer low-pass (sensors_bmi088_bmp3xx.c ACCEL_LPF_CUTOFF_FREQ 30 Hz, lpf2p at 1 kHz); 0 = none
    motor_lag_down_ms: float = 0.0  # (c) separate spin-down lag (ms); 0 = same lag as spin-up (motor_lag_ms)
    motor_fast_w: float = 0.0  # REPORT_46 O2 (opt-in, 0 = off, bit-identical; level-lag path motor_lag_level_exp > 0 only): two time constants in PARALLEL: force = (1 - w) slow + w fast, slow = the existing level lag law (30 ms up / lag_down_ms), fast = the same law with the time constant motor_fast_ms at 0.1 N (same level scaling); the DC gain is 1
    motor_fast_ms: float = 0.0
    rate_damping_s: float = 0.0  # REPORT_45 N1 (opt-in, 0 = off, bit-identical): rate-proportional torque on roll / pitch, tau = -J rate_damping_s w (b / J in 1/s; a NEGATIVE value is anti-damping); the sim plant has no such term by default (REPORT_45 N1a)
    battery_comp_lp: float = 0.0  # REPORT_44 M2 (opt-in, 0 = off, bit-identical; needs battery_trace or battery_voltage_v > 0): 1 = the battery compensation of the mixer uses the firmware's low-passed supply voltage (stabilizer.c batteryCompensation: supply += 0.01 (V - supply) per call, 500 Hz mixer calls -> tau 0.2 s) while the thrust curve sees the instantaneous voltage
    vbat_sag_v_per_duty: float = 0.0  # REPORT_44 M2 (opt-in, 0 = off): pack voltage = slow logged voltage (low-pass vbat_slow_hz) - this gain x (sum of the four commanded duty ratios - its slow mean), lagged by vbat_sag_tau_ms: the sag follows the SIMULATED command instead of replaying the real one; measured on the real logs (V per unit duty-sum, 2.5-5 Hz, coherence 0.7-0.95)
    vbat_sag_tau_ms: float = 0.0
    vbat_slow_hz: float = 1.0
    motor_coast_floor_only: float = 0.0  # REPORT_41 K1 (opt-in, 0 = off, bit-identical): 1 = the coast limit (motor_coast_c) acts only on motors whose command is at the idle floor (PWM <= 7000); elsewhere the rpm follows the lag law alone
    motor_lag_scale_m1: float = 0.0  # REPORT_40 J1 (opt-in, 0 = off, bit-identical): per-motor factor on the level-dependent motor lag (motor_lag_level_exp > 0 path only), 1 = unchanged; measured on the real PWM -> rpm response of the oscillating flights
    motor_lag_scale_m2: float = 0.0
    motor_lag_scale_m3: float = 0.0
    motor_lag_scale_m4: float = 0.0
    motor_coast_c: float = 0.0  # REPORT_37 FC (opt-in, 0 = off, bit-identical): measured spin-down limit of the real motors: d rpm / dt >= -c rpm^2 (1/(rpm s)); real S1 / S3 sets: c = 4.1-5.3e-4 over 9-21k rpm, 4.6e-4 at 12-18k rpm (free coast, no braking); the small-signal lag (motor_lag_ms) is unchanged
    motor_lag2_ms: float = 0.0  # (c) second first-order lag in cascade with the motor lag (second-order motor); 0 = none
    gyro_imu_bw_hz: float = 0.0  # desk S1-gap K: BMI088 internal gyro filter (116 Hz bandwidth at 1 kHz ODR, `sensors_bmi088_bmp3xx.c:420`), modelled as a 2nd-order Butterworth biquad at 1 kHz with this cutoff (the sensor's own response is not published); 0 = off
    gyro_noise_out_deg_s: float = 0.0  # desk S1-gap K: gyro noise standard deviation AFTER the gyro chain (real controller-input noise 2.8 deg/s); the white input noise is scaled so that the cascade (BMI088 + lpf2p, whichever are on) gives exactly this; 0 = off
    rpm_noise_shaped: float = 0.0  # desk S1-gap Y1: rpm telemetry measurement noise with the measured per-motor spectrum (data/rpm_noise.npz) instead of the 4 rpm Gaussian; added at the telemetry level; 0 = off
    gyro_bus_delay_ms: float = 0.0  # REPORT_65 (opt-in, 0 = off, bit-identical): the gyro sample reaches the stabilizer only after the sensor task has read gyro AND accelerometer over I2C (sensors_bmi088_bmp3xx.c:311-312, xSemaphoreGive(dataReady) at :383); bus clock 400 kHz (i2c_drv.c:60): gyro read 83 bits = 0.21 ms + accelerometer read 92 bits = 0.23 ms = 0.44 ms; modelled as a fractional delay (linear interpolation between this and the previous 1 ms sample) between the BMI088 filter and the firmware lpf2p; 0 = off
    rpm_esc_lag: float = 0.0  # REPORT_66 (opt-in, 0 = off, bit-identical): the Bluejay ESC firmware averages the commutation period before it builds the eRPM telemetry word (bitcraze/bluejay src/Modules/Timing.asm calc_next_comm_period: Comm_Period4x = Comm_Period4x - Comm_Period4x/D + Comm_Period/(D/4), D = 16 above ~80k eRPM, 8 above ~40k eRPM, else 4, once per commutation); modelled per 1 ms tick in the period domain with n = rpm * poles / 20000 commutations per ms and alpha = 1 - (1 - 1/D)^n (about a 1.67 ms first-order lag at the hover eRPM 96k); the value is the number of poles (12); the ESC firmware version on the drone is not recorded (the code is the main branch of the Bitcraze fork); 0 = off
    rpm_period_quant: float = 0.0  # REPORT_65 (opt-in, 0 = off, bit-identical): DShot telemetry period quantisation as the flown firmware decodes it (motors.c:586-592: period = 9-bit mantissa << exponent, rpm = (1e6 * 60 * 2 / period) / poles, integer arithmetic, poles = CONFIG_MOTORS_NBR_OF_POLES 12); the value is the number of poles (12); the ESC-side encoding (truncation) is an assumption, the ESC firmware is not in the repositories; 0 = off
    rpm_white_rpm: float = 0.0  # REPORT_64 (opt-in, 0 = off, bit-identical): extra WHITE rpm telemetry noise, std per motor and 1 ms sample (rpm), own random stream (seed + 7927), added after the shaped noise (needs rpm_noise_shaped); measured: the real chirp flights of 2026-11-28 have a flat rpm roll / pitch differential density of about 39 rpm/sqrt(Hz) (100-200 Hz floor 35-42, 15-60 Hz bands 45-50) against 8 (floor) and 29 -> 12 (15 -> 55 Hz) in the sim: 38 rpm/sqrt(Hz) extra = 303 rpm per motor and sample
    rpm_spikes: float = 0.0  # desk S1-gap Y2 / AL: rate multiplier of the rpm telemetry spikes (1 = the rate measured on the raw telemetry)  # (was: rpm telemetry spikes (rate, amplitude, duration and invalid codes as measured on the raw telemetry, data/rpm_noise.npz), added at the telemetry level so that the firmware spike filter sees them; 0 = off
    gyro_noise_colored: float = 0.0  # (d) 1 = gyro vibration noise with the spectrum of the real logs (data/gyro_psd.npz) instead of white
    # ---- desk S1-gap step 2 (all opt-in, 0 / 1 = off)
    rpm_force_ratio: float = 0.0  # rpm telemetry such that the controller's force estimate (firmware constant) = ratio x true force (real hover: about 1.29); 0 = off (= 1)
    yaw_torque_gain: float = 0.0  # desk S1-gap REPORT_19 diagnostic: multiplier on the plant yaw torque (the controller does not know it); 0 = off (= 1)
    yaw_delay_ms: float = 0.0  # REPORT_19: pure delay (whole ms) of the plant yaw torque only; 0 = off
    yaw_inertia_scale: float = 0.0  # REPORT_19: extra multiplier on the plant yaw inertia only (on top of inertia_scale); 0 = off (= 1)
    rotor_inertia_kgm2: float = 0.0  # REPORT_19: rotor + propeller inertia; adds the reaction torque -J_r sum(d_i d(omega_i)/dt) (d = -1, +1, -1, +1, the drag sign pattern) to the yaw torque; 0 = off
    rpm_noise_scale_m1: float = 0.0  # REPORT_21 BA: per-motor multiplier of the Y1 rpm telemetry noise (motor 1..4); 0 = off (= 1)
    rpm_noise_scale_m2: float = 0.0
    rpm_noise_scale_m3: float = 0.0
    rpm_noise_scale_m4: float = 0.0
    rotor_reaction_delay_ms: float = 0.0  # REPORT_21: pure delay (whole ms) of the yaw rotor reaction torque only (motor torque rise time); 0 = off
    motor_ratio_m1: float = 0.0  # REPORT_22 BC: per-motor thrust ratio (delivered force / commanded force of motor 1..4; the controller does not know it; rpm telemetry follows the true force); 0 = off (= 1)
    motor_ratio_m2: float = 0.0
    motor_ratio_m3: float = 0.0
    motor_ratio_m4: float = 0.0
    cog_offset_x_m: float = 0.0  # REPORT_25 BL: centre-of-gravity offset (m, body x / y) relative to the rotor centre; thrust acts at the rotor centre: torque (-dy T, +dx T, 0); 0 = off
    cog_offset_y_m: float = 0.0
    motor_drag_m1: float = 0.0  # REPORT_25 BL: per-motor yaw drag-torque coefficient multiplier c_i (motor 1..4): yaw torque = t2t sum d_i c_i F_i; 0 = off (= 1)
    motor_drag_m2: float = 0.0
    motor_drag_m3: float = 0.0
    motor_drag_m4: float = 0.0
    plant_mass_kg: float = 0.0  # REPORT_24 BK: plant mass (the controllers keep 0.0427); 0 = off (= config.MASS_KG). Measured: real hover force sum 0.4044 N (rpm) / request sum 0.4027 N -> 41.1 g
    motor_lag_level_exp: float = 0.0  # REPORT_23 sensitivity: motor lag tau = tau0 x (0.1 N / max(F, 0.01 N))^p per motor (open-loop rotor: p = 0.5), tau0 = motor_lag_ms (up) / motor_lag_down_ms (down) at 0.1 N; 0 = off
    force_map_a2: float = 0.0  # REPORT_26 BN form (ii): delivered force F = a2 f^2 + a1 f + a0 of the request-derived force f (battery-compensation path; floor rows use F(THRUST_MIN)); the S0/S2 static map of REPORT_11 is (2.4604, 0.3556, 0.0405); all three 0 = off
    force_map_a1: float = 0.0
    force_map_a0: float = 0.0
    force_knee_r0_n: float = 0.0  # REPORT_26 BN form (ii) knee: compression below R0 (N): F = R0 (1 - s) + s f for f < R0 (floor rows F(THRUST_MIN)); 0 = off
    force_knee_slope: float = 0.0
    floor_force_n: float = 0.0  # REPORT_23 BG/BF diagnostic: force (N) the motor delivers while its command is on the idle floor (7000), battery-compensation path only; 0 = off (the thrust curve value, 0.0027 N at 3.6 V)
    battery_voltage_v: float = 0.0  # REPORT_22 BD: flown battery compensation (motors.c motorsCompensateBatteryVoltage, CF21BL constants) between the mixer and the cap, constant supply voltage (V), and the motor force from the thrust curve T(ratio x V); 0 = off (ideal compensation, the old path)
    rotor_gyro_off: float = 0.0  # REPORT_20: 1 = switch off the gyroscopic roll / pitch coupling of the rotor reaction (sensitivity only; with rotor_inertia_kgm2 > 0 the coupling is on by default)
    yaw_drag_scale: float = 0.0  # REPORT_20 sensitivity: multiplier on the force-derived (drag) yaw torque only, not on the rotor reaction; 0 = off (= 1)
    torque_gain: float = 0.0  # plant torque effectiveness: multiplier on the roll / pitch body torque of the motors (the controller does not know it); 0 = off (= 1)
    inertia_scale: float = 0.0  # plant inertia = scale x the controller's inertia (controller keeps its own); 0 = off (= 1)
    rpm_diff_gain: float = 0.0  # telemetry only: the motor differences (F_i - mean F) the controller infers from rpm are x this (real: about 1 / 0.55); the mean (collective) is unchanged; 0 = off. Affects S1 / S3 only (rpm feeds only INDI)
    thrust_linear_gain: float = 0.0  # desk S1-gap U1: real motor law = LINEAR in the force request (the firmware battery compensation inverts the motor curve, motors.c:181 / stabilizer.c:217): force = gain x request (N), limited by max_motor_force_n; 0 = off = the calibrated quadratic law (vehicle.real_thrust)
    att_est_model: float = 0.0  # desk S1-gap AJ: the attitude the controller reads = what the Kalman estimator builds from the chain-filtered gyro, as MEASURED on the logs (est_q against the integrated gyro: gain 1.02, pure delay 5.2 ms, coherence 1.0 up to 10 Hz): the true attitude (vector part of the quaternion) through the same sensor-chain biquads (BMI088 116 Hz, lpf2p 80 Hz), then delayed by this value in ms (fractional); 0 = off (true quaternion)
    att_delay_ms: float = 0.0  # desk S1-gap: delay (ms, fractional, linear interpolation) of the attitude quaternion / euler angles given to the controller (the true attitude drives the plant); 0 = off
    rpm_force_exp: float = 0.0  # desk S1-gap: real motor force ~ rpm^n (n = this) while the controller assumes rpm^2; the mean force (collective) is unchanged, differences are seen x 2/n (n = 1.1 ~ ratio 0.55); 0 = off (= 2)
    command_delay_ms: float = -1.0  # motor command latency (ms); < 0 = off = COMMAND_DELAY_S (4 ms); commands are sent every 2 ms, so the delay acts in whole 1 ms ticks
    torque_leadlag_g: float = 0.0  # REPORT_59 L4b (opt-in, 0 = off, bit-identical): measured lead-lag of the roll / pitch torque response G(s) = g (1 + s/wz) / (1 + s/wp) applied to the physical plant torque (x, y); DC gain g, HF gain g wp/wz
    torque_leadlag_fz_hz: float = 0.0
    torque_leadlag_fp_hz: float = 0.0
    command_delay_fractional: bool = False  # REPORT_54 X1 (opt-in, default False = bit-identical): the command delay is applied as the exact tick average of the delayed 2 ms staircase (sub-ms delays), instead of being rounded up to whole 1 ms ticks
    rpm_delay_fractional: bool = False  # Stage 5: True = the rpm telemetry delay is linearly interpolated between whole-ms samples (default False: truncated to whole ms, as before)


def load_calibration():
    """Frozen calibration (data/calibration.json) as a Plant."""
    c = json.load(open(DATA_DIR / 'calibration.json'))
    p, f = c['plant'], c['plume_fit']
    return Plant(
        motor_lag_ms=p['motor_lag_ms'],
        gyro_noise_deg_s=p['gyro_noise_deg_s'],
        accelerometer_noise_g=p['accelerometer_noise_g'],
        rpm_delay_ms=p['rpm_delay_ms'],
        downwash_scale=p['downwash_scale'],
        max_motor_force_n=p['max_motor_force_N'],
        plume_amplitude_n=f['amplitude_N'] * p['plume_amplitude_scale'],
        plume_width_m=f['width_m'] * p['plume_width_scale'],
        plume_exponent=f['exponent'],
    )


CALIBRATED_PLANT = load_calibration()
PLUME_FIT_AMPLITUDE_N = json.load(open(DATA_DIR / 'calibration.json'))['plume_fit']['amplitude_N']

# ---- plant overrides (command line / Python): the four values the DiffCoTune loop fits
# ---------------------------------------------------------
# name -> (Plant field, how the value is given). `plume_scale` is the plume amplitude scale of the calibration file
# (plume_amplitude_n = fit amplitude x scale); all others are the Plant field itself.
PLANT_OVERRIDES = {
    'thrust_gain': 'thrust_law_gain_n',
    'motor_lag_ms': 'motor_lag_ms',
    'downwash_scale': 'downwash_scale',
    'plume_scale': 'plume_amplitude_n',
    'rpm_delay_ms': 'rpm_delay_ms',  # Stage 5 (S1 / S3 beta); not in the 4 values above, only used when given
    'rpm_force_ratio': 'rpm_force_ratio',
    'torque_gain': 'torque_gain',
    'rotor_gyro_off': 'rotor_gyro_off',
    'battery_voltage_v': 'battery_voltage_v',
    'floor_force_n': 'floor_force_n',
    'force_map_a2': 'force_map_a2',
    'force_map_a1': 'force_map_a1',
    'force_map_a0': 'force_map_a0',
    'force_knee_r0_n': 'force_knee_r0_n',
    'force_knee_slope': 'force_knee_slope',
    'motor_lag_level_exp': 'motor_lag_level_exp',
    'plant_mass_kg': 'plant_mass_kg',
    'ekf_on': 'ekf_on',
    'ekf_phase_ms': 'ekf_phase_ms',
    'dist_tq_b1': 'dist_tq_b1',
    'dist_tq_b2': 'dist_tq_b2',
    'dist_tq_b3': 'dist_tq_b3',
    'dist_tq_b4': 'dist_tq_b4',
    'acc_imu_bw_hz': 'acc_imu_bw_hz',
    'ekf_pos_noise_m': 'ekf_pos_noise_m',
    'ekf_acc_true_rot': 'ekf_acc_true_rot',
    'imu_offset_z_m': 'imu_offset_z_m',
    'lin_drag_s': 'lin_drag_s',
    'ekf_latency_ms': 'ekf_latency_ms',
    'ekf_pos_std': 'ekf_pos_std',
    'ekf_quat_std': 'ekf_quat_std',
    'ekf_quat_noise': 'ekf_quat_noise',
    'ekf_period_ms': 'ekf_period_ms',
    'cog_offset_x_m': 'cog_offset_x_m',
    'cog_offset_y_m': 'cog_offset_y_m',
    'motor_drag_m1': 'motor_drag_m1',
    'motor_drag_m2': 'motor_drag_m2',
    'motor_drag_m3': 'motor_drag_m3',
    'motor_drag_m4': 'motor_drag_m4',
    'motor_ratio_m1': 'motor_ratio_m1',
    'motor_ratio_m2': 'motor_ratio_m2',
    'motor_ratio_m3': 'motor_ratio_m3',
    'motor_ratio_m4': 'motor_ratio_m4',
    'rotor_reaction_delay_ms': 'rotor_reaction_delay_ms',
    'rpm_noise_scale_m1': 'rpm_noise_scale_m1',
    'rpm_noise_scale_m2': 'rpm_noise_scale_m2',
    'rpm_noise_scale_m3': 'rpm_noise_scale_m3',
    'rpm_noise_scale_m4': 'rpm_noise_scale_m4',
    'yaw_drag_scale': 'yaw_drag_scale',
    'yaw_torque_gain': 'yaw_torque_gain',
    'yaw_delay_ms': 'yaw_delay_ms',
    'yaw_inertia_scale': 'yaw_inertia_scale',
    'rotor_inertia_kgm2': 'rotor_inertia_kgm2',
    'command_delay_ms': 'command_delay_ms',
    'att_delay_ms': 'att_delay_ms',
    'att_est_model': 'att_est_model',
    'thrust_linear_gain': 'thrust_linear_gain',
    'rpm_force_exp': 'rpm_force_exp',
    'rpm_diff_gain': 'rpm_diff_gain',
    'inertia_scale': 'inertia_scale',
    'gyro_delay_ms': 'gyro_delay_ms',
    'gyro_lpf_hz': 'gyro_lpf_hz',
    'acc_lpf_hz': 'acc_lpf_hz',
    'peer_pos_noise_m': 'peer_pos_noise_m',
    'setpoint_snap': 'setpoint_snap',
    'hl_hold_ticks': 'hl_hold_ticks',
    'state_delay_ms': 'state_delay_ms',
    'acc_world_est_att': 'acc_world_est_att',
    'motor_lag_down_ms': 'motor_lag_down_ms',
    'motor_coast_c': 'motor_coast_c',
    'motor_fast_w': 'motor_fast_w',
    'motor_fast_ms': 'motor_fast_ms',
    'rate_damping_s': 'rate_damping_s',
    'battery_comp_lp': 'battery_comp_lp',
    'vbat_sag_v_per_duty': 'vbat_sag_v_per_duty',
    'vbat_sag_tau_ms': 'vbat_sag_tau_ms',
    'vbat_slow_hz': 'vbat_slow_hz',
    'motor_coast_floor_only': 'motor_coast_floor_only',
    'motor_lag_scale_m1': 'motor_lag_scale_m1',
    'motor_lag_scale_m2': 'motor_lag_scale_m2',
    'motor_lag_scale_m3': 'motor_lag_scale_m3',
    'motor_lag_scale_m4': 'motor_lag_scale_m4',
    'motor_lag2_ms': 'motor_lag2_ms',
    'gyro_noise_colored': 'gyro_noise_colored',
    'rpm_noise_shaped': 'rpm_noise_shaped',
    'rpm_spikes': 'rpm_spikes',
    'gyro_bus_delay_ms': 'gyro_bus_delay_ms',
    'rpm_esc_lag': 'rpm_esc_lag',
    'rpm_period_quant': 'rpm_period_quant',
    'rpm_white_rpm': 'rpm_white_rpm',
    'accelerometer_noise_g': 'accelerometer_noise_g',
    'gyro_imu_bw_hz': 'gyro_imu_bw_hz',
    'gyro_noise_out_deg_s': 'gyro_noise_out_deg_s',
    'torque_leadlag_g': 'torque_leadlag_g',  # REPORT_59 L4b
    'torque_leadlag_fz_hz': 'torque_leadlag_fz_hz',
    'torque_leadlag_fp_hz': 'torque_leadlag_fp_hz',
    'command_delay_fractional': 'command_delay_fractional',  # REPORT_54 X1
    'rpm_delay_fractional': 'rpm_delay_fractional',  # Stage 5: 1 = fractional rpm delay (off by default)
}


def plant_with(overrides, base=None):
    """Plant with the given overrides. `overrides` = dict name -> value or a string like 'thrust_gain=0.0878' /
    'thrust_gain=x0.8' (a leading 'x' multiplies the value of `base`, the calibrated plant by default). Names:
    thrust_gain (N), motor_lag_ms (ms), downwash_scale, plume_scale (scale of the plume amplitude). An empty
    dict returns `base` itself."""
    from dataclasses import replace

    base = CALIBRATED_PLANT if base is None else base
    if isinstance(overrides, str):
        overrides = parse_plant_overrides(overrides)
    changes = {}
    for name, value in (overrides or {}).items():
        if name not in PLANT_OVERRIDES:
            raise KeyError('unknown plant value %r, choose one of %s' % (name, ', '.join(PLANT_OVERRIDES)))
        field = PLANT_OVERRIDES[name]
        relative = isinstance(value, str)
        if relative:
            value = float(value.lstrip('x'))
        if name == 'plume_scale':
            current = getattr(base, field) / PLUME_FIT_AMPLITUDE_N
            changes[field] = PLUME_FIT_AMPLITUDE_N * (current * value if relative else value)
        else:
            changes[field] = getattr(base, field) * value if relative else float(value)
    return replace(base, **changes) if changes else base


def parse_plant_overrides(text):
    """'thrust_gain=0.0878,motor_lag_ms=45,downwash_scale=x1.3' -> {'thrust_gain': 0.0878, 'motor_lag_ms': 45.0,
    'downwash_scale': 'x1.3'} (a leading x stays a string = relative to the calibrated value)."""
    out = {}
    for item in filter(None, (t.strip() for t in text.split(','))):
        name, _, value = item.partition('=')
        if not value:
            raise ValueError('plant override %r must look like name=value' % item)
        out[name.strip()] = value.strip() if value.strip().startswith('x') else float(value)
    return out
