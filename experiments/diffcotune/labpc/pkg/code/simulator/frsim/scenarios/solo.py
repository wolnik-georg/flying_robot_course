"""Solo scenarios CIRCLE, FIG8 and OVAL: the bottom vehicle flies alone (no top vehicle, no downwash from a neighbour).

Parameters come from the exported flight trajectories of the lab (crazyswarm2 `crazyflie_examples/data/*_mode1_kt*.csv`,
generator `flying_drone_stack/src/bin/export_poly4d.rs`, flown by `simple_flight.py`); the choice of the file per
scenario and the numbers are listed in docs/SCENARIOS.md. The shapes use the vendored curve classes: `Circle` for the
circle, `Lemniscate` (Gerono figure-of-eight) for the figure 8 and `Ellipse` (new, below) for the oval.

Cell settings (all scenarios): `height` (m, flight height of the loop, the lab default of `simple_flight.py` is 1.0),
`period` (s, duration of one lap in the constant-rate part), `ramp` (s, duration of each speed-up / slow-down ramp: 2.0 s since 11 Nov evening; the
entry / exit piece of the flight files is 0.65 s), `laps`. Shape: CIRCLE `radius`; FIG8 `a` (half width; height of the eight
is a / 2 on each side); OVAL `a` (x semi axis), `b` (y semi axis). The loop is centred on the scenario anchor
(x = y = 0), so the vehicle starts on the loop at its entry point.
"""

import numpy as np

from . import curves as C
from .scenarios import RobotPlan, Scenario, _v

ANCHOR_HEIGHT_M = 0.5  # config.SCENARIO_ANCHOR_M[2]; the slot z-offset below lifts the loop to `height`


class Ellipse(C.Curve):
    """Ellipse with semi axes `a` (x) and `b` (y), eased rate like `Circle` (same angular-rate profile), entry point at
    angle 0, offset from the entry point."""

    def __init__(self, a: float, b: float, period: float, laps: float = 1.0, ease: float = 0.15):
        self.a, self.b = float(a), float(b)
        self._c = C.Circle(1.0, period, laps, +1, 0.0, ease)  # reuse the eased rate profile
        self.duration = self._c.duration

    def at(self, t):
        th = 2.0 * np.pi * self._c.laps * self._c._phase_fraction(t)
        return np.array([self.a * (np.cos(th) - 1.0), self.b * np.sin(th), 0.0, 0.0])


def _ease(ramp: float, period: float, laps: float) -> float:
    """`ease` fraction of the curve classes such that every ramp lasts `ramp` seconds: duration D = laps * period / (1 -
    ease) and ramp = ease * D give ease = ramp / (laps * period + ramp)."""
    return ramp / (laps * period + ramp)


def _solo(sid, title, slot_xy, curve, params):
    return Scenario(
        sid,
        title,
        [RobotPlan('solo', _v(slot_xy[0], slot_xy[1], params['height'] - ANCHOR_HEIGHT_M), curve)],
        tags=['solo'],
        params=dict(params),
    )


def CIRCLE(radius: float = 0.75, period: float = 7.064926, ramp: float = 2.0, laps: float = 1.0, height: float = 1.0, **_):
    """Circle of `radius` around the anchor, entry point at (+radius, 0)."""
    curve = C.Circle(radius, period, laps, ease=_ease(ramp, period, laps))
    return _solo('CIRCLE', 'Solo circle, r=%.2f m, T=%.2f s' % (radius, period), (radius, 0.0), curve,
                 dict(radius=radius, period=period, ramp=ramp, laps=laps, height=height))


def FIG8(a: float = 0.92, period: float = 9.064486, ramp: float = 2.0, laps: float = 1.0, height: float = 1.0, **_):
    """Figure-of-eight (Gerono lemniscate, width 2a, height a), starts at its centre crossing at the anchor."""
    curve = C.Lemniscate(a, period, laps, ease=_ease(ramp, period, laps))
    return _solo('FIG8', 'Solo figure 8, a=%.2f m, T=%.2f s' % (a, period), (0.0, 0.0), curve,
                 dict(a=a, period=period, ramp=ramp, laps=laps, height=height))


def OVAL(a: float = 0.654545, b: float = 1.8, period: float = 12.689722, ramp: float = 2.0, laps: float = 1.0, height: float = 1.0, **_):
    """Oval (ellipse, semi axes a in x and b in y) around the anchor, entry point at (+a, 0). Default: the flight file's oval (a 0.8, b 2.2, lap 15.50966 s) scaled by 1.8 / 2.2 (shape and path speed kept, long semi axis 1.8 m = 0.2 m inside the +-2.0 m flight volume)."""
    curve = Ellipse(a, b, period, laps, ease=_ease(ramp, period, laps))
    return _solo('OVAL', 'Solo oval, a=%.2f m, b=%.2f m, T=%.2f s' % (a, b, period), (a, 0.0), curve,
                 dict(a=a, b=b, period=period, ramp=ramp, laps=laps, height=height))


SOLO_SCENARIOS = ('CIRCLE', 'FIG8', 'OVAL')
