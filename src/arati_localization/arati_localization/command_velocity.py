"""Velocity from what we COMMANDED, learned while the floor was readable.

The hole this fills. Every velocity input the filter has comes from the
downward camera, and the floor instruments this round added (tile grating,
lane line) need texture too. On a bare, untextured or turbid floor flow
refuses, and the filter is left integrating an accelerometer -- quadratic
growth, metres in tens of seconds. The RPM thrust model (arati_manager
/estimator) was meant to cover this
and is blocked: every ESC RPM ever recorded on this wire is exactly 0.

Model-aided INS (Hegrenaes & Hallingstad, IEEE JOE 2011; flown on HUGIN)
needs no RPM. It uses the COMMANDED actuation through a vehicle model, and it
estimates the model's error rather than trusting a constant. DeepVL (ICRA
2025) takes the same input. This is the smallest honest form of that idea:

    v_ss = g * u + b        per body axis, u = demand in [-1, 1]
    v    = first-order lag of v_ss with time constant tau

Learned, never assumed. `g` and `b` are fitted by recursive least squares
against flow velocity WHILE FLOW IS HEALTHY -- the easy regime calibrates the
hard one. Until an axis has enough excited samples and a small enough
residual it predicts NOTHING. A plausible default gain would be the
`pool_depth_m = 4.0` hazard: a number nobody measured, scaling every
position downstream.

Why linear in u. On srot the demand maps linearly to DShot; thrust goes as
RPM^2 and quadratic drag as v^2, so steady speed goes roughly as RPM, i.e. as
u. The residual gate decides whether that holds on the day -- if it does
not, the axis never becomes ready.

What `b` absorbs, and what it cannot. A steady current biases water-relative
speed against the floor-relative speed flow measures; `b` soaks up its body-
frame component. The body frame rotates with the hull and the current does
not, so after a turn `b` is wrong until relearned. Forgetting (`lam`) bounds
how long, and the sigma handed on is the fitted residual, not a guess.

The demand comes from `SrotFC.demand()`. A board that echoes its mixer input
(DEM_FWD / DEM_LAT, srot-control-board#33) makes it known in every mode,
on-board SROT_MOVE primitives included. Older firmware echoes nothing, so there
only MANUAL_CONTROL demand is known and a board primitive reads as unknown --
and a model fed an unknown input must predict nothing, not zero.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

# An axis must be MOVED to learn: near-zero demand says nothing about the gain
# and everything about noise.
MIN_EXCITATION = 0.05
MIN_SAMPLES = 100          # excited samples per axis before it may predict
MAX_RESIDUAL_MPS = 0.10    # predictive RMS above this: the model does not fit
SIGMA_FLOOR_MPS = 0.05     # never claim better than the flow it learned from
UNREADY_VAR = 1.0e4        # variance handed on for an unready axis
# Innovation gate. Once an axis is ready, a sample more than this many sigmas
# off the prediction is REJECTED, not learned and not scored. Without it a hull
# held against a pipe raised the residual RMS inside one second, the axis
# declared itself unready, and the blocked check went UNKNOWN before it could
# fire -- while the samples dragged the gain toward zero (0.55 -> 0.33 in 6 s).
GATE_SIGMAS = 4.0
GATE_FLOOR_MPS = 0.02      # the gate's own floor: flow noise, not the aid's floor
# A real change of regime (a current appears, a battery sags, a thruster
# weakens) is also persistently rejected. After this many consecutive
# rejections the fit is stale: forget it and relearn, unready meanwhile.
RELEARN_AFTER = 200
# Forget only while the doubt in [g, b] stays under this (the trace of P, in units
# of the residual's variance). At one steady demand the samples measure one
# combination of the two, and dividing P by lam there grew the other without end:
# after an hour the prediction for reverse was 1.28 m/s off, and 0.003 with the
# pause. Of 0.03 to 1.0, 0.3 had the smallest error after a real gain change
# (4 seeds). The board's model has the same rule (velocity_model.h, forget()).
MAX_DOUBT = 0.3


class _Axis:
    """RLS with exponential forgetting on theta = [g, b]."""

    def __init__(self, lam: float):
        self.lam = float(lam)
        # The update divides by lam: 0 makes the covariance infinite on the first
        # sample, and above 1 it grows without bound. Forgetting is (0, 1].
        if not (math.isfinite(self.lam) and 0.0 < self.lam <= 1.0):
            raise ValueError(f'forgetting factor lam={lam!r} must be in (0, 1]')
        self.theta = np.zeros(2)
        # Before any sample: full demand could mean 1 m/s either way.
        self.P = np.eye(2) / SIGMA_FLOOR_MPS ** 2
        self.n = 0
        self.sq = 0.0          # EMA of squared a-priori residual
        self.rejected_run = 0  # consecutive innovation-gate rejections

    def learn(self, u: float, v: float) -> None:
        if not (math.isfinite(u) and math.isfinite(v)) or abs(u) < MIN_EXCITATION:
            return
        phi = np.array([u, 1.0])
        resid = v - float(phi @ self.theta)
        if self.ready and abs(resid) > GATE_SIGMAS * max(self.rms, GATE_FLOOR_MPS):
            self.rejected_run += 1
            if self.rejected_run >= RELEARN_AFTER:
                self.__init__(self.lam)
            return
        self.rejected_run = 0
        Pphi = self.P @ phi
        lam = self.lam if np.trace(self.P) <= MAX_DOUBT * self.lam else 1.0
        k = Pphi / (lam + float(phi @ Pphi))
        self.theta = self.theta + k * resid
        self.P = (self.P - np.outer(k, Pphi)) / lam
        self.n += 1
        # Residual BEFORE the update: predictive. The post-update residual
        # flatters a model that merely memorises the last sample.
        # SLOW (about 100 samples). A fast average chased a slowly growing
        # residual -- a hull decelerating into a wall -- and widened the gate
        # faster than the residual grew, so the wall leaked in under it.
        a = 0.01 if self.n > 100 else 1.0 / self.n
        self.sq += a * (resid * resid - self.sq)

    @property
    def rms(self) -> float:
        return math.sqrt(max(self.sq, 0.0))

    @property
    def ready(self) -> bool:
        return self.n >= MIN_SAMPLES and self.rms <= MAX_RESIDUAL_MPS

    def v_ss(self, u: float) -> float:
        return float(self.theta[0] * u + self.theta[1])

    def var(self, u: float) -> float:
        """PREDICTION variance at demand `u`: s^2 (1 + phi' P phi).

        ISSUE #58. This returned the fit's residual alone, as if `theta` were
        known exactly. Recursive least squares carries its own answer: P is the
        inverse information, so Cov(theta) ~ s^2 P, and the variance of a
        prediction at regressor phi = [u, 1] is s^2 (1 + phi' P phi) -- the
        textbook prediction interval. Trained only at one demand (every row
        [u0, 1], rank one), the slope/offset split is unidentified: P keeps a
        huge eigenvalue along it (measured 1.5e4 against 4e-3), the prediction
        AT u0 stays tight -- it IS right there -- and a prediction at any other
        demand inflates by exactly how unidentified it is. Before, that model
        predicted 0.20 m/s at zero demand for a hull truly at rest, sigma 0.05.
        """
        s = max(self.rms, SIGMA_FLOOR_MPS)
        phi = np.array([float(u), 1.0])
        return s * s * (1.0 + max(0.0, float(phi @ self.P @ phi)))


class CommandVelocityModel:
    """Body-frame (x forward, y starboard) velocity from commanded demand."""

    def __init__(self, *, tau_s: float = 1.0, lam: float = 0.995):
        if not tau_s > 0.0:
            raise ValueError(f'tau_s must be positive, got {tau_s!r}')
        self.tau_s = float(tau_s)
        self.x = _Axis(lam)
        self.y = _Axis(lam)
        self._w = [0.0, 0.0]   # lagged demand
        self._known = False
        self._settle = 0.0

    def step(self, u_fwd: Optional[float], u_lat: Optional[float],
             dt: float) -> None:
        """Advance the lag. None = demand UNKNOWN (a board primitive ran, or the
        stream went stale): what the hull did meanwhile is unknown, so forget."""
        if u_fwd is None or u_lat is None:
            self._known = False
            self._w = [0.0, 0.0]
            return
        dt = max(0.0, float(dt))
        if not self._known:
            # The hull is not at the lag's zero after an unknown stretch, so
            # neither learning nor prediction until one full tau has passed.
            self._known = True
            self._settle = self.tau_s
        a = min(1.0, dt / self.tau_s)
        self._w[0] += a * (float(u_fwd) - self._w[0])
        self._w[1] += a * (float(u_lat) - self._w[1])
        self._settle = max(0.0, self._settle - dt)

    def learn(self, vx: float, vy: float) -> None:
        """One healthy flow sample against the current lagged demand."""
        if not self._known or self._settle > 0.0:
            return
        self.x.learn(self._w[0], vx)
        self.y.learn(self._w[1], vy)

    def predict(self) -> Optional[Tuple[float, float, float, float]]:
        """(vx, vy, var_x, var_y), or None when nothing honest can be said."""
        if not self._known or self._settle > 0.0:
            return None
        if not (self.x.ready or self.y.ready):
            return None
        out = []
        for axis, w in ((self.x, self._w[0]), (self.y, self._w[1])):
            if axis.ready:
                out.append((axis.v_ss(w), axis.var(w)))
            else:
                out.append((0.0, UNREADY_VAR))
        return out[0][0], out[1][0], out[0][1], out[1][1]


# --------------------------------------------------------------------------- #
#  The same model, read backwards: commanded motion that did not happen
# --------------------------------------------------------------------------- #
# Why this lives here. Once the model knows what a demand SHOULD produce,
# a floor that does not move under a strong demand is a measurement: the hull
# is against a prop, snagged, or a thruster is dead. A timed `move_forward`
# into a gate leg reports success today; nothing in the stack can tell a hull
# that travelled from one that pushed on a pipe for four seconds. This needs
# no sensor we do not have -- demand in, flow out, the model between them.
#
# Thresholds are deliberately coarse: this is a "the mission is wrong about
# where it is" alarm, not a fine fault isolator. Their failure is written here:
MIN_DEMAND = 0.20          # below this the expected speed is inside flow noise
MIN_EXPECTED_MPS = 0.10    # and so is a prediction this small
BLOCKED_FRACTION = 0.30    # measured < 30 % of expected along the commanded axis
BLOCKED_HOLD_S = 1.0       # sustained; one frame of lag or a turn is not a wall

OK, BLOCKED, UNKNOWN = 'ok', 'blocked', 'unknown'


class MotionCheck:
    """Is the hull moving the way it is being told to? `ok`/`blocked`/`unknown`."""

    def __init__(self):
        self._held = [0.0, 0.0]
        self.state = UNKNOWN
        self.axis = None           # 'x' or 'y' when blocked

    def observe(self, model: CommandVelocityModel, vx: float, vy: float,
                dt: float) -> str:
        pred = model.predict()
        if pred is None or not (math.isfinite(vx) and math.isfinite(vy)):
            self._held = [0.0, 0.0]
            self.state, self.axis = UNKNOWN, None
            return self.state
        dt = max(0.0, float(dt))
        judged = False
        for i, (name, axis, meas, exp, var) in enumerate(
                (('x', model.x, vx, pred[0], pred[2]),
                 ('y', model.y, vy, pred[1], pred[3]))):
            # Judge only an expectation the model can stand behind: one that is
            # distinguishable from zero at 2 sigma. An unidentified model far
            # from its training demand (#58) would otherwise call a hull that
            # is moving exactly as it should BLOCKED.
            if (not axis.ready or abs(model._w[i]) < MIN_DEMAND
                    or abs(exp) - 2.0 * math.sqrt(max(var, 0.0)) < MIN_EXPECTED_MPS):
                self._held[i] = 0.0
                continue
            judged = True
            along = meas * math.copysign(1.0, exp)
            if along < BLOCKED_FRACTION * abs(exp):
                self._held[i] += dt
            else:
                self._held[i] = 0.0
        worst = max(range(2), key=lambda i: self._held[i])
        if self._held[worst] >= BLOCKED_HOLD_S:
            self.state, self.axis = BLOCKED, 'xy'[worst]
        elif judged:
            self.state, self.axis = OK, None
        else:
            self.state, self.axis = UNKNOWN, None
        return self.state

    @property
    def suspect(self) -> bool:
        """Accumulating toward BLOCKED. The model must not learn from these
        samples, or a hull held against a pipe teaches it that thrust makes
        no speed -- and then nothing is ever blocked again."""
        return any(h > 0.0 for h in self._held)
