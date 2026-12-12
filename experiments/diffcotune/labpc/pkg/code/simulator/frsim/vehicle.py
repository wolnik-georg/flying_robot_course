"""Rigid-body vehicle: firmware mixer, command delay, motor lag, thrust law, wrench, and the equations of motion
(explicit Euler, 1 ms)."""

import numpy as np
from scipy.spatial.transform import Rotation

from . import config


BATTERY_V = 0.0   # REPORT_22 BD: set by run_episode (plant.battery_voltage_v); 0 = off
BATTERY_FLOOR_N = 0.0   # REPORT_23: force delivered at the idle floor command (0 = the thrust curve)
FORCE_MAP = (0.0, 0.0, 0.0, 0.0, 0.0)   # REPORT_26: (a2, a1, a0, knee R0, knee slope); all 0 = off
_C0, _C1, _C2, _C3 = -0.014058926705279723, 0.04265273261724981, 0.0018327760144017432, 0.0020576974784587178   # platform_defaults_cf21bl.h
_TMIN, _TMAX = 0.02136263065537499, 0.2


def thrust_curve(v_motor):
    """Motor force (N) at the motor voltage (V): the cubic of platform_defaults_cf21bl.h."""
    return _C0 + _C1 * v_motor + _C2 * v_motor ** 2 + _C3 * v_motor ** 3


def battery_comp(thrust_n, supply_v):
    """1:1 port of motorsCompensateBatteryVoltage (motors.c) for one motor: thrust (N) -> 16-bit ratio value (0 below THRUST_MIN)."""
    if supply_v < 2.0 or thrust_n < _TMIN:
        return 0.0
    p = -_C2 / (3 * _C3); r = _C1 / (3 * _C3)
    q = p ** 3 + (_C2 * _C1 - 3 * _C3 * (_C0 - thrust_n)) / (6 * _C3 ** 2); qrp = float(np.sqrt(q ** 2 + (r - p ** 2) ** 3))
    return 65535.0 * (float(np.cbrt(q + qrp)) + float(np.cbrt(q - qrp)) + p) / supply_v


COMP_V = 0.0   # REPORT_44 M2 (opt-in, set by episode.py)
LAST_DUTY = 0.0


def mixer_forces_battery(fw, control, supply_v):
    """Flown path: powerDistribution (uncapped) -> battery compensation -> powerDistributionCap (shift down / idle floor) -> motor force from the thrust curve at the commanded voltage fraction."""
    uncapped = fw.motors_thrust_uncapped_t()
    fw.powerDistribution(control, uncapped)
    comp = fw.motors_thrust_uncapped_t()
    for k, name in enumerate(('m1', 'm2', 'm3', 'm4')):
        setattr(comp.motors, name, int(battery_comp(getattr(uncapped.motors, name) / 65535.0 * _TMAX, COMP_V if COMP_V > 0 else supply_v)))   # REPORT_44 M2: COMP_V = the firmware's low-passed supply voltage (stabilizer.c batteryCompensation), 0 = the same voltage as the thrust curve
    pwm = fw.motors_thrust_pwm_t()
    fw.powerDistributionCap(comp, pwm)
    ratio = np.array([pwm.motors.m1, pwm.motors.m2, pwm.motors.m3, pwm.motors.m4], float) / 65535.0
    global LAST_DUTY
    LAST_DUTY = float(ratio.sum())   # REPORT_44 M2 (read by episode.py only when vbat_sag_v_per_duty > 0)
    force = thrust_curve(ratio * supply_v)
    a2, a1, a0, r0, sl = FORCE_MAP
    if a2 or a1 or a0 or r0:   # REPORT_26 BN form (ii): the delivered force is a map of the request-derived force; floor rows take the map value at THRUST_MIN
        floor = ratio <= 7000.0 / 65535.0 + 1e-9; f = np.where(floor, _TMIN, force)
        if a2 or a1 or a0: f = a2 * f ** 2 + a1 * f + a0
        else: f = np.where(f < r0, r0 * (1.0 - sl) + sl * f, f)
        return f
    if BATTERY_FLOOR_N > 0: force = np.where(ratio <= 7000.0 / 65535.0 + 1e-9, BATTERY_FLOOR_N, force)   # REPORT_23
    return force


def forces_from_pwm(pwm, supply_v):
    """REPORT_38 H1(b) (analysis only): motor force command (N) from LOGGED final PWM values (4,): the tail of mixer_forces_battery (thrust curve at the supply voltage, floor / knee map)."""
    ratio = np.asarray(pwm, float) / 65535.0
    force = thrust_curve(ratio * supply_v)
    a2, a1, a0, r0, sl = FORCE_MAP
    if a2 or a1 or a0 or r0:
        floor = ratio <= 7000.0 / 65535.0 + 1e-9; f = np.where(floor, _TMIN, force)
        if a2 or a1 or a0: f = a2 * f ** 2 + a1 * f + a0
        else: f = np.where(f < r0, r0 * (1.0 - sl) + sl * f, f)
        return f
    if BATTERY_FLOOR_N > 0: force = np.where(ratio <= 7000.0 / 65535.0 + 1e-9, BATTERY_FLOOR_N, force)
    return force


def mixer_forces(fw, control):
    """Per-motor force command (N) from the firmware power distribution (force / torque command -> capped 16-bit motor
    command)."""
    if BATTERY_V > 0:
        return mixer_forces_battery(fw, control, BATTERY_V)
    uncapped = fw.motors_thrust_uncapped_t()
    fw.powerDistribution(control, uncapped)
    pwm = fw.motors_thrust_pwm_t()
    fw.powerDistributionCap(uncapped, pwm)
    command = np.array([pwm.motors.m1, pwm.motors.m2, pwm.motors.m3, pwm.motors.m4], float)
    return command / 65535.0 * config.THRUST_MAX_N


def wrench(forces):
    """Total thrust (N) and body torque (N m) from the four motor forces."""
    arm, t2t = config.ARM_TORQUE_M, config.THRUST_TO_TORQUE_M
    return forces.sum(), np.array(
        [
            arm * (-forces[0] - forces[1] + forces[2] + forces[3]),
            arm * (-forces[0] + forces[1] + forces[2] - forces[3]),
            t2t * (-forces[0] + forces[1] - forces[2] + forces[3]),
        ]
    )


def real_thrust(command_forces, max_force, gain=None):
    """Real motor force from the battery-compensated command: quadratic law calibrated at hover (gain: the law's gain in
    N, default config.THRUST_LAW_GAIN_N), limited by the available force."""
    law = (config.THRUST_LAW_GAIN_N if gain is None else gain) * (command_forces / config.THRUST_LAW_HOVER_COMMAND) ** 2
    return np.minimum(law, max_force)


def cross(a, b):
    """Cross product of two 3-vectors."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


class RigidBody:
    """State: position x, velocity v (world), attitude quaternion q (x, y, z, w), body rates w (rad/s); motor forces
    F."""

    def __init__(self, start_xy):
        self.x = np.array([start_xy[0], start_xy[1], 0.0])
        self.v = np.zeros(3)
        self.q = np.array([0, 0, 0, 1.0])
        self.w = np.zeros(3)
        self.forces = np.full(4, config.MASS_KG * config.GRAVITY / 4)
        self.previous_acceleration = np.zeros(3)
        self.inertia = config.INERTIA_DIAG
        self.mass = config.MASS_KG   # REPORT_24: plant mass (episode.py may override with plant.plant_mass_kg)

    def step(self, rotation, rotation_obj, thrust, torque, external_force, lateral_thrust_scale, dt):
        """Advance one tick. `rotation` = body-to-world matrix at the start of the tick. Returns nothing; updates x, v,
        q, w."""
        mass, g = self.mass, config.GRAVITY
        v_old = self.v.copy()
        scale = np.array([lateral_thrust_scale, lateral_thrust_scale, 1.0])
        self.v = self.v + (np.array([0, 0, -g]) + rotation[:, 2] * scale * thrust / mass + external_force / mass) * dt
        self.x = self.x + self.v * dt
        self.previous_acceleration = (self.v - v_old) / dt
        if self.x[2] <= 0.0:  # ground contact
            self.x[2] = 0.0
            self.v[2] = max(self.v[2], 0.0)
            self.v[:2] *= 0.0 if thrust < mass * g else 1.0
        j = self.inertia
        self.w = self.w + ((torque - cross(self.w, j * self.w)) / j) * dt
        self.q = (Rotation.from_rotvec(rotation @ self.w * dt) * rotation_obj).as_quat()
