"""vision_dsl -- arati.vision.* closed-loop sub-namespace (two verbs).

Exactly two mission-facing verbs, both pixel-native and recover-don't-fail:

    arati.vision.align(target, *, lat=None, yaw=None, fwd=None,
                        err=40, duration=20, gain=30,
                        lat_gain=None, yaw_gain=None,
                        brake=True, brake_gain=None, hold=None,
                        fire_pass=False, fallback=None, camera=None)

    arati.vision.move(target, *, fwd=95, mode='area', maintain=None,
                       hold=None, err=40, duration=20, gain=30,
                       lat_gain=None, brake=True, brake_gain=None,
                       fallback=None, camera=None)

Axis rule (align): each of ``lat`` / ``yaw`` is ``None`` = axis OFF; a
number = axis ON, where the number is the **signed pixel offset from
centre** (``0`` = centre, ``+`` = right/below, ``-`` = left/above).
``lat`` strafes, ``yaw`` rotates. On the downward camera ``fwd`` is a third
centring axis: image-Y drives SURGE. Depth is never a vision axis -- the
board holds depth itself; reach the depth with ``set_depth`` first.

Neither verb raises on an ordinary target miss. Completed vision-loop outcomes
ride in ``Move.Result.final_value`` as an integer code; cancellation and setup
failures can return ``success=False``. The DSL turns outcomes into a :class:`VisionResult` and,
on a real target loss, runs the mission-authored ``fallback`` search
function for one cycle before re-entering the vision loop -- all inside
the original ``duration`` budget.

The ``fallback`` is INTERRUPTED the instant the target reappears: the
in-flight control verb is cancelled and every remaining verb in the search
short-circuits, so the loop re-enters the vision verb while the target is
still in frame (a search that ran to completion would carry the just-seen
target back out of view -- the miss this prevents). Keep ``fallback`` bodies
to motion verbs only (no ``fire``/``disarm`` -- a post-trip safety verb would
be short-circuited; the mission's own emergency-disarm path runs OUTSIDE the
fallback and is unaffected).

Model / class switching (``ClassRef`` -> ``set_model`` + ``set_classes``)
is unchanged from the old DSL.
"""
from __future__ import annotations

import inspect
import math
import time as _time
from dataclasses import dataclass, replace
from functools import partial
from typing import TYPE_CHECKING, Callable, Optional


from .client import MoveFailed, MoveRejected
from .model_context import ClassRef
from .stand import TURN_DEG, by_board, in_line, still_ahead, where_it_stands
from .swim import SPEED_MPS, clock_mps, leg_budget_s, on_a_clock, swim

# Outcome codes are the single source of truth in the control engine.
from arati_control.motion_vision import (
    ALIGNED, LOST, TIMEOUT, NO_CAMERA, ABORTED, DRIFTED, _CODE_NAME,
    ESTIMATED_CROSSING, COMMIT_UNVERIFIED,
)

if TYPE_CHECKING:
    from .arati_dsl import AratiMission


def _shot_left(fired) -> bool:
    """Did any round leave? `fired` is the server's ` fired=` outcome string.

    FIRED accepted ON; NO_ACK may have actuated without its ON acknowledgement;
    OFF_UNCONFIRMED may have left its output on. RAISED is
    unknown, so all count as spent; `pending` is a shot
    still in its pulse. Every refusal (DENIED, REJECTED_ARM, NOT_READY,
    DISABLED, BUSY, THRUSTER_FAULT) left nothing, and `none` never tried.
    """
    if not fired:
        return False
    if fired == 'pending':
        return True
    return any(tok.endswith((':FIRED', ':NO_ACK', ':OFF_UNCONFIRMED', ':RAISED'))
               for tok in fired.split(','))


@dataclass
class VisionResult:
    """Outcome of a vision verb -- truthy only when the goal was achieved.

    Branch on more than success: a mission can read WHERE and HOW the verb
    finished and run tested open-loop recovery (the hybrid vision+control
    paradigm), e.g.::

        res = arati.vision.align('gate', yaw=0, lat=0)
        if res:                       # ALIGNED
            ...                        # proceed
        elif res.saw_target:          # tried, didn't fully centre
            # CHASE the target, do not flee it. +x = target ended RIGHT of
            # centre, so the recovery strafes RIGHT -- the same direction the
            # align was already driving. This example had the two swapped until
            # 2026-09-08 (B33): copied as written it doubled the error on every
            # recovery. The signs here must match `vision-results.md` section 3,
            # and `test_vision_result_sign_convention.py` now pins them together.
            if res.x_px > 30: arati.move_right(1)
            elif res.x_px < -30: arati.move_left(1)
        else:                         # never saw the gate
            search(arati)            # the mission's own fallback (DSL has none)

    Fields:
      ``ok``          -- True iff aligned (align) / reached fill (move) /
                          a pass-through ESTIMATED_CROSSING.
      ``reason``/``status`` -- outcome name ('ALIGNED','LOST','TIMEOUT',
                          'NO_CAMERA','ABORTED','DRIFTED','FAILED', and for a
                          pass-through 'ESTIMATED_CROSSING' or
                          'COMMIT_UNVERIFIED').
      ``committed``   -- a pass-through drove its commit leg, crossing
                          estimated or not. A mission must not add a blind
                          transit on top of one.
      ``code``        -- the raw integer code from the server.
      ``x_px``/``y_px`` -- SIGNED px of the target from frame CENTRE at the last
                          seen frame (+x = right, +y = below). ``nan`` when the
                          target was never seen -> use ``saw_target``.
      ``saw_target``  -- True iff the target was detected at least once.
      ``last_err_px`` -- worst residual px from the goal (align) / lateral (move).
      ``fill``        -- bbox fill fraction at exit [0..1] (move; 0 for align).
      ``elapsed_s``   -- verb duration.
    """
    ok:          bool
    reason:      str
    code:        int = TIMEOUT
    last_err_px: float = 0.0
    fill:        float = 0.0
    x_px:        float = math.nan
    y_px:        float = math.nan
    saw_target:  bool  = False
    elapsed_s:   float = 0.0
    # Payload outcome when the verb was asked to fire: 'ch1:FIRED', 'none' (never
    # locked long enough to fire), 'pending' (still firing when the verb ended),
    # or None when no fire was requested.
    fired:       Optional[str] = None

    @property
    def status(self) -> str:
        return self.reason

    @property
    def committed(self) -> bool:
        """The hull already drove a pass-through commit leg (#79)."""
        return self.code in (ESTIMATED_CROSSING, COMMIT_UNVERIFIED)

    def __bool__(self) -> bool:           # ``if arati.vision.align(...):``
        return self.ok

    def __repr__(self) -> str:
        pos = ('(never seen)' if not self.saw_target
               else f'ended ({self.x_px:+.0f},{self.y_px:+.0f})px')
        extra = f' fill={self.fill * 100:.0f}%' if self.fill else ''
        return (f'VisionResult({self.reason} {pos}{extra} '
                f'err={self.last_err_px:.0f}px {self.elapsed_s:.1f}s)')


class _BoxScale:
    """How much of the true range a box reads, from two looks and the way swum between them.

    A size is never quite the prop's: a box runs round the outside of the posts and is drawn
    loosely, and an organiser changes a size. Every range is off by the same share then: 0.90
    for the final gate's width in the simulator, so the leg through it ended in its plane.
    """
    ONE_SIGMA = 0.1         # before any way is swum: that far from 1 is ordinary
    # One look is off by its own share as well, not only by the size's (45 looks of six simulated runs):
    # a flare that read 1.08 of the range at 5.6 m read 0.94 of it at 3.0.
    LOOK_SHARE, POLE_SHARE = 0.025, 0.07
    WAY_SIGMA = 0.02        # of the downward camera's metres

    def __init__(self, pole: bool = False):
        self.k, self.first, self.told = 1.0, None, False
        self.share = self.POLE_SHARE if pole else self.LOOK_SHARE

    def true(self, read: float, sigma: float, here) -> tuple:
        """`(away, sigma)` of a range just read, from where the path says the hull is."""
        self.told = False
        leg = here.since(self.first[2]) if here and self.first else None
        if leg is None or leg.blind_s > 0.5:
            self.first = (read, sigma, here) if here else None
        elif leg.forward_m > 0.5:
            way = leg.forward_m
            err = math.hypot(self.first[1], sigma, self.WAY_SIGMA * way,
                             self.share * self.first[0], self.share * read) / way
            sure = self.ONE_SIGMA ** 2 / (self.ONE_SIGMA ** 2 + err ** 2)
            self.k, self.told = 1.0 + sure * ((self.first[0] - read) / way - 1.0), True
            self.k = min(1.4, max(0.7, self.k))
        return read / self.k, sigma / self.k


class _VisionDSL:
    """arati.vision.* -- the closed-loop sub-namespace (align + move, and through, made of them).

    Both verbs block until the goal achieves its outcome, times out, or
    (with a ``fallback``) exhausts its duration budget across search
    cycles. Gains and grace fall back to live ``vision.*`` ROS params
    when left unset, so deck-side tuning needs no mission edit.
    """

    def __init__(self, mission: 'AratiMission'):
        self._dsl = mission

    # ---- target / camera resolution (unchanged mechanism) ------------- #

    def _resolve_camera(self, camera) -> str:
        return camera if camera else self._dsl.camera

    def _resolve_target(self, target, camera: Optional[str] = None) -> str:
        """string -> use as-is; ClassRef -> switch detector model/class first.

        ``camera`` selects which detector node gets reprogrammed so the
        model/class switch lands on the same node the verb will read from.
        """
        if isinstance(target, ClassRef):
            self._dsl.set_model(target.model_name, camera=camera)
            self._dsl.set_classes(target.class_name, camera=camera)
            return target.class_name
        return target if target else self._dsl.target

    def _send(self, cmd: str, **fields):
        # Preserve omission through Move.Goal.set_fields. Explicit zero remains
        # an override; None lets the manager resolve its live/default value.
        return self._dsl._send(cmd, **{name: value for name, value in fields.items()
                                      if value is not None})

    # ================================================================== #
    #  align -- centre on lat / yaw (/ surge) at signed pixel offsets     #
    # ================================================================== #
    def align(self, target=None, *,
              lat: Optional[float] = None,
              yaw: Optional[float] = None,
              err: float = 40.0,
              duration: float = 20.0,
              gain: float = 30.0,
              lat_gain: Optional[float] = None,
              yaw_gain: Optional[float] = None,
              brake: bool = True,
              brake_gain: Optional[float] = None,
              hold: Optional[float] = None,
              keep_mode: bool = False,
              fire=None,
              fire_t: Optional[float] = None,
              lock_on: bool = False,
              fwd: Optional[float] = None,
              fwd_mode: str = 'area',
              settle: Optional[float] = None,
              verify: bool = True,
              fire_pass: bool = False,
              fire_max_tilt: Optional[float] = None,
              standoff_max_tilt: Optional[float] = None,
              tool: str = '',
              surge_sign: Optional[int] = None,
              fire_gap: Optional[float] = None,
              evidence: bool = False,
              steer: bool = False,
              fallback: Optional[Callable] = None,
              camera: Optional[str] = None) -> VisionResult:
        """Hold ``target`` at the requested pixel offset on each active axis.

        With zeros on the forward camera and a target of known size, this measures where it stands
        from a second of pictures and gets there in one move on the board: a turn when ``yaw`` is
        asked for, a measured step aside when only ``lat`` is. It is in line within ``err`` as an
        angle, or 8 cm. A ``hold`` or a ``fire`` then starts from there. ``steer=True``, an offset,
        ``fwd``, ``tool``, ``lock_on`` and ``settle`` chase the picture on thrust the whole way.

        Pass a number to ``lat`` / ``yaw`` to activate that axis (the number
        is the signed px offset from centre; ``0`` = centre). At least one
        axis is required. Returns a :class:`VisionResult`; never raises on a
        miss.

        The board holds depth and heading at 500 Hz the whole time; this
        streams lateral, yaw and (``fwd``) forward demand on top. So depth is
        not a vision axis: ``set_depth`` first, then align.

        FORWARD CAMERA: ``fwd`` (% frame fill, optional) adds a forward
        range-hold to that standoff, measured by ``fwd_mode``
        (area/width/height). It is ONE-SIDED -- drives forward while too far,
        neutral at or past the standoff, never reverses -- and a mid-hold
        ``fire`` is gated on reaching it::

            align('hole', lat=0, fwd=25, fwd_mode='height',
                  lock_on=True, hold=4, fire=9, fire_t=1.5, brake=False)

        DOWNWARD CAMERA (``camera='downward'``): the camera looks straight
        down, so ``fwd`` is the fore/aft SURGE pixel offset (image-Y, 0 =
        centre), two-sided and braked, with ``surge_sign`` flipping it for the
        mount. A bin drop reads::

            arati.set_depth(BIN_DEPTH_M)
            align('bin', camera='downward', lat=0, fwd=0)

        VERIFY the surge sign DISARMED first
        (``vision_thrust_check --camera downward``): a wrong sign is positive
        feedback.

        ``gain`` is the global max-speed cap (% thrust). ``lat_gain`` /
        ``yaw_gain`` override that cap on the lat/yaw axis; leave them
        unset to inherit ``gain``. This is for slow, stable per-axis
        micro-alignment -- e.g. ``align('hole', yaw=0, lat=0, gain=25,
        yaw_gain=10)`` creeps yaw in while lateral stays brisk. Note
        ``*_gain=0`` / unset means *inherit*, NOT *disable* -- to drop an
        axis, omit it.

        ``brake`` (on by default) reverse-kicks the lateral axis on arrival
        to bleed water inertia, so the hull stops square and the next
        mission step starts from the planned position. It is self-gating: a
        gently-converged lock (the hole-lock) exits with ~0 momentum and is
        NOT kicked, so a fire-on-align shot is never disturbed. Pass
        ``brake=False`` to coast; ``brake_gain`` scales the kick. Yaw never
        brakes.

        ``hold`` (seconds) turns align into an ACTIVE station-keep: once
        centred, the loop keeps running its corrections for ``hold`` s --
        fighting water inertia/current -- before returning, instead of exiting
        the instant it's centred. It holds lat/yaw (and forward range when
        ``fwd`` is set). ``hold`` counts against ``duration``: budget
        ``duration >= approach + hold`` or the verb TIMEOUTs mid-hold. For a
        fire-from-lock pass ``brake=False`` so there's no pre-shot lateral nudge.

        ``fire`` (BOARD channel int or list, e.g. ``fire=9`` or
        ``fire=[9, 10]``) fires the payload WHILE the hold loop is
        still correcting, ``fire_t`` seconds into the hold (0 = at hold start),
        on a background thread so the 20 Hz correction never stalls on the
        payload write. This is the accurate-shot pattern: instead of
        ``align(hold=3)`` THEN ``fire()`` (the gap drifts the hull off the hole
        and the shot misses), the torpedo leaves WHILE glued::

            align('hole', yaw=0, lat=0, hold=4, fire=9, fire_t=1,
                  brake=False)

        Requires ``hold > fire_t`` (else fire_t is clamped to 0 -- fire at hold
        start). Multiple channels fire one-by-one. The fire is GATED on
        alignment: it leaves on the first stably-aligned tick at or after
        ``fire_t``; if the hull never holds the lock during the hold window the
        shot is NOT fired (deliberate -- a torpedo never launches off-target).
        So budget enough ``hold`` to actually settle on the target before
        ``fire_t``.

        ``settle`` (px, default None=off) is a per-call SETTLE GATE: align only
        declares aligned once the worst error is in-band AND barely moving
        (``|Δerr| <= settle``) between ticks -- so it ends SETTLED on target (like
        ``move``'s continuously-held lateral) instead of exiting mid-pass through
        the band and coasting off on inertia. Use it on a COARSE align that must
        exit clean for the next step (e.g. the board centre before the
        standoff). **Do NOT use it on a terminal fire-lock**: the
        mid-hold ``fire`` is gated on the same stable-frame counter, so a settle
        threshold below the bbox jitter (~5px) can suppress the shot -- the fire
        lock wants ``lock_on`` + ``hold`` + ``ki_lat``, not ``settle``. Keyed on
        error velocity, so a steady current does not block it (that is
        ``vision.ki_lat``'s job).

        ``lock_on`` (default False) turns on the continuity lock: once the target
        is acquired, the loop steers to the detection NEAREST the last-accepted
        centre (within a gate) instead of the largest box -- so a second hole /
        spurious box can't steal the aim during a close-in fire. Use it on the
        terminal hole/bin lock (``align('hole', lat=0, lock_on=True,
        hold=..., fire=9)``); leave it off for far-field acquisition. The
        control-side conf floor (``vision.ctrl_conf``), the close-in gain
        softening (``vision.range_gain_floor``) and the hold integral
        (``vision.ki_lat``) are deck ROS params -- set them with
        ``ros2 param set /arati_manager vision.<name> <value>`` (they apply on
        the next goal); see ``.claude/context/missions/precision-alignment.md``.
        """
        cam = self._resolve_camera(camera)
        # On the wire the third axis is called `depth` -- it is image-Y. On the
        # downward camera image-Y is fore/aft, so the engine drives SURGE from it
        # and `fwd` is that axis. On the forward camera image-Y would be a depth
        # demand, which the board owns, so the forward call has no such axis.
        downward = (cam == 'downward')
        surge = fwd if downward else None
        if downward:
            fwd = None
        active = [(name, val) for name, val in
                  (('lat', lat), ('yaw', yaw), ('depth', surge))
                  if val is not None]
        if not active:
            raise ValueError(
                "vision.align needs at least one centring axis as a KEYWORD with "
                "a number: align('gate', yaw=0, lat=0) centres on yaw+lat "
                "(0 = centre, a number = signed px offset). On camera='downward' "
                "`fwd` is the surge centring axis. Axes are keyword-only.")

        axes_csv = ','.join(name for name, _ in active)
        offsets = {name: float(val) for name, val in active}
        # Order matters: program the detector (model/class for a ClassRef) + confirm
        # it's up BEFORE activating the camera, so _activate_camera's settle warms
        # the NEW config. If we resumed first (old order) the settle would warm the
        # OLD model -- wasting it and briefly emitting wrong-class boxes -- and the
        # warm-gate in _orchestrate would then have to wait all over again.
        #   1. loud preflight: abort if this camera's detector node isn't running.
        self._dsl._ensure_detector(self._dsl._detector_node(camera=cam))
        #   2. set model + classes for a ClassRef (applies even while paused).
        tgt = self._resolve_target(target, cam)
        #   3. pause the other detector, resume THIS one (now programmed), settle +
        #      point the HUD at it. Idempotent -- no-op when already live.
        self._dsl._activate_camera(cam)

        # fire: int | list | None -> CSV channels for the goal ('' = no fire).
        fire_csv = ''
        if fire is not None:
            seq = fire if isinstance(fire, (list, tuple)) else [fire]
            fire_csv = ','.join(str(int(c)) for c in seq)

        def _one_shot(remaining: float):
            return self._send(
                'vision_align',
                camera=cam, target_class=tgt, axes=axes_csv,
                offset_lat=offsets.get('lat', 0.0),
                offset_yaw=offsets.get('yaw', 0.0),
                offset_depth=offsets.get('depth', 0.0),
                err_px=float(err), duration=remaining, gain=float(gain),
                gain_lat=float(lat_gain) if lat_gain is not None else None,
                gain_yaw=float(yaw_gain) if yaw_gain is not None else None,
                brake_off=(not brake),
                brake_gain=float(brake_gain) if brake_gain is not None else None,
                hold_s=float(hold) if hold is not None else None,
                hold_through_loss=(fallback is None),
                keep_mode=bool(keep_mode),
                fire_channels=fire_csv,
                fire_t=float(fire_t) if fire_t is not None else None,
                lock_target=bool(lock_on),
                fwd_fill=float(fwd) if fwd is not None else None,
                mode=str(fwd_mode),
                settle_px=float(settle) if settle is not None else None,
                verify_off=(not verify),
                fire_pass_enabled=bool(fire_pass),
                fire_max_tilt_deg=float(fire_max_tilt) if fire_max_tilt is not None else None,
                standoff_max_tilt_deg=(float(standoff_max_tilt)
                                       if standoff_max_tilt is not None else None),
                tool=str(tool or ''),
                surge_sign=float(surge_sign) if surge_sign is not None else None,
                fire_gap=float(fire_gap) if fire_gap is not None else None)

        # Where it stands is measured and flown to in one move; pixels are chased only for what a place
        # cannot say (an offset, a standoff by size, a tool, a loop that stays on for a shot).
        res, left = None, duration
        if not downward and not any(offsets.values()) and fwd is None and not (steer or keep_mode or tool or lock_on or settle):
            t0 = _time.monotonic()
            res = self._stand_ahead(tgt, cam, yaw is not None, lat is not None, err, gain, fallback, duration)
            left = duration - (_time.monotonic() - t0)
            if res is not None and not (res.ok and (hold or fire_csv) and left > float(hold or 0.0)):
                self._dsl._record_vision('align', tgt, cam, res)
            else:
                res = None
        if res is None:
            res = self._orchestrate('align', tgt, cam, left, fallback, _one_shot)
        if evidence:                 # opt-in: one annotated frame of how it ended
            self._dsl.save_evidence(cam, f'align_{tgt}')
        return res

    # ================================================================== #
    #  move -- drive forward to a bbox fill ratio                         #
    # ================================================================== #
    def move(self, target=None, *,
             fwd: Optional[float] = None,
             mode: str = 'area',
             maintain: Optional[float] = None,
             hold: Optional[float] = None,
             err: float = 40.0,
             duration: float = 20.0,
             gain: float = 30.0,
             lat_gain: Optional[float] = None,
             brake: bool = True,
             brake_gain: Optional[float] = None,
             fallback: Optional[Callable] = None,
             camera: Optional[str] = None,
             keep_mode: bool = False) -> VisionResult:
        """Drive forward toward ``target``; stop at a fill ratio or pass through.

        ``fwd`` is the bbox fill % at which to stop. **Leave it unset
        (``fwd=None``, the default) to PASS THROUGH**: the AUV drives
        forward until the target is seen and then leaves the frame
        (passed / lost), plus a short commit overshoot to fully clear it
        -- this is what gets the vehicle *through* a gate. A number (e.g.
        ``fwd=80``) instead stops once the bbox fills that % (use it to
        stand off in front of a target).

        ``mode`` is the fill metric (``area`` default, ``width``,
        ``height`` for slalom). ``maintain`` (px) holds a lateral offset
        while driving (``None`` = pure forward, never touches lat/yaw/
        depth). ``hold`` (s) station-keeps once a fill target is reached
        (ignored in pass-through, where it sets the commit overshoot).
        Never re-centres yaw/depth. ``gain`` caps forward speed;
        ``lat_gain`` overrides the cap on the ``maintain`` strafe (unset
        = inherit ``gain``). ``brake`` (on by default) reverse-kicks the
        forward (and maintain) axis on a **fill-stop** arrival so the hull
        halts in front of the target instead of creeping in; PASS-THROUGH
        (``fwd=None``) never brakes -- it must coast through the gate. Pass
        ``brake=False`` to coast; ``brake_gain`` scales the kick. Returns a
        :class:`VisionResult`; never raises on a miss.
        """
        cam = self._resolve_camera(camera)
        # ORDER MATTERS (see align): program the detector BEFORE resuming it so the
        # settle warms the NEW config. move() is rejected on downward, but a forward
        # move after a downward align still needs to flip the live detector back.
        self._dsl._ensure_detector(self._dsl._detector_node(camera=cam))  # loud preflight
        tgt = self._resolve_target(target, cam)                           # set model/classes
        self._dsl._activate_camera(cam)                                   # resume + settle
        maintain_on = maintain is not None
        # fwd=None -> pass-through: explicitly send the established negative
        # sentinel. The control loop treats fwd_fill <= 0 as
        # "drive through until the target leaves the frame".
        fwd_fill = -1.0 if fwd is None else float(fwd)

        def _one_shot(remaining: float):
            return self._send(
                'vision_move',
                camera=cam, target_class=tgt,
                fwd_fill=fwd_fill, mode=str(mode),
                maintain_px=float(maintain) if maintain_on else 0.0,
                maintain_on=maintain_on,
                hold_s=float(hold) if hold is not None else None,
                err_px=float(err), duration=remaining, gain=float(gain),
                gain_lat=float(lat_gain) if lat_gain is not None else None,
                brake_off=(not brake),
                brake_gain=float(brake_gain) if brake_gain is not None else None,
                hold_through_loss=(fallback is None),
                keep_mode=bool(keep_mode))

        return self._orchestrate('move', tgt, cam, duration, fallback,
                                 _one_shot)

    def through(self, target=None, *, width: float,
                beyond: float = 1.5,
                fill: float = 55.0,
                err: float = 20.0,
                speed: float = SPEED_MPS,
                gain: float = 30.0,
                duration: float = 60.0,
                fallback: Optional[Callable] = None,
                camera: Optional[str] = None,
                clear=None) -> VisionResult:
        """Pass a gate `width` metres wide: close in and centre, then a measured leg.

        A gate leaves the picture before the hull reaches it (a 1.5 m one 1.8 m short),
        so the end of any pass is blind. ``move(fwd=None)`` flies that part on a clock;
        this flies it with ``move_distance``, which holds its line on the downward
        camera. It closes in by measured legs too (`_close_in`): on thrust alone the hull
        coasted 0.7 m past its stop, and the gate was out of the picture (simulated board,
        2026-12-24). It stops where the gate fills ``fill`` % of the frame, 2.4 m from a 1.5 m
        one, centred to ``err`` px on ``lat`` alone (it keeps the heading it has: point it along
        the lane first), then goes the distance ``width`` gives, plus ``beyond``, at ``speed``
        m/s. That is the lens's distance: the stern is 0.69 m behind it, and a near gate reads up to
        0.25 m short, so 1.5 beyond clears by half a metre. With 1.0 the hull stopped between the posts
        and turned there: seven touches (simulated board, 2026-12-25).

        ``clear``, a `keep_clear.KeepClear`, takes every leg round what must not be touched.

        A leg the board refuses (no fresh flow, an older build) is flown as
        ``move(fwd=None, maintain=0)`` instead. One that stops part way is asked for the
        rest, by what the camera says is left, until its time is up; only then is it
        finished on a clock and reported COMMIT_UNVERIFIED. ESTIMATED_CROSSING is the most this claims: the leg is measured,
        but the gate's place is read from its width in the picture.

        ``duration`` bounds finding it and closing in; the last leg has its own `leg_budget_s`.
        """
        t0 = _time.monotonic()
        cam = self._resolve_camera(camera)
        name = target.class_name if isinstance(target, ClassRef) else target or self._dsl.target
        go = clear.swim if clear else partial(swim, self._dsl)
        stand = float(width) * self._dsl.focal_px(1.0, camera=cam) * 100 / fill
        near, away = self._close_in('through', target, name, cam, width=width, err=err, gain=gain,
                                    speed=speed, duration=duration, fallback=fallback,
                                    stand=stand, clear=clear)
        if away is None:
            return near
        if not self._dsl._calibrated(cam):
            self.log.warning(f'[VIS  ] through {name!r}: {cam} has no calibration, so the '
                             f'{away:.2f} m to the gate is from a nominal lens')
        leg = away + float(beyond)
        self.log.info(f'[VIS  ] through {name!r}: gate {away:.2f} m away, leg {leg:.2f} m')
        left, refused = go(leg, speed)
        if not left:
            return self._crossed(ESTIMATED_CROSSING, name, cam, near, t0)
        if clear is not None and clear.blocked(left):
            return near
        if refused:
            return self.move(target, fwd=None, maintain=0, gain=gain, camera=cam,
                             duration=leg_budget_s(leg, speed))
        on_a_clock(self._dsl, left, gain, clear)
        return self._crossed(COMMIT_UNVERIFIED, name, cam, near, t0)

    MAPPED_DEG = 15.0       # what is dead ahead is this near the bow on the map
    # The last leg starts when the range is this good: half of `touch`'s push. A bump flare read
    # by its height gives that from 4 m, a drum by its width from 2.
    NEAR_SIGMA_M = 0.15
    # A target that goes out of sight nearer than this is still where it was read to stand.
    KNOWN_SIGMA_M = 0.45
    # Off a gate's middle by less than this it still goes through: half of 1.5 m, less half the hull
    # over its roll pods (0.16) and 0.3 for the box, the bow's swing and the leg's own error.
    ASIDE_M = 0.25
    # How long to look for it then: 14 looks that found it took 2.0 to 3.6 s (measured-bars 156).
    LOOK_S = 8.0

    def _close_in(self, verb, target, name, cam, *, width, err, gain, speed, duration, fallback,
                  stand: float = 0.0, clear=None, turn: bool = False):
        """Get it dead ahead and close in by halves until the range is good enough to finish on.

        With ``stand`` it stops that far short, to centre once more on a target too wide to see
        from nearer, and goes there in one leg once the range is known. ``clear`` takes them round things.

        Returns `(near, away)`: the last centring and the metres left to the target, None when
        it was not reached. Half the range is short of it even when the box is twice as wide
        or as narrow as it should be. A target lost close in is finished on its last range.
        """
        t0, rest = _time.monotonic(), None      # rest: what is left of a range good enough
        scale = _BoxScale(pole=turn)       # it turns its bow to a pole: that has no front
        go = clear.swim if clear else partial(swim, self._dsl)
        while True:
            look = duration - (_time.monotonic() - t0)
            # A leg that ended near it always gets its look: the range it left on was read from far
            # away, a box reads it a tenth short, and with the time used up on the way the hull
            # stopped in front of the gate (simulated board, 2026-12-24).
            near = self._bring_ahead(target, name, cam, width=width, err=err, gain=gain, fallback=fallback,
                                     duration=look if rest is None else self.LOOK_S, turn=turn, clear=clear)
            # Time up with a wide target ahead is good enough to go from where it is: a bow that
            # swings 5 degrees misses 20 px for ever, in front of a gate with half a metre to spare.
            late = bool(stand) and near.saw_target and near.reason in ('TIMEOUT', 'DRIFTED')
            got = self._steady_range(name, cam, width) if near or late else None
            if late and got and abs(near.x_px) > err:
                aside = got[0] * abs(near.x_px) / self._dsl.focal_px(self._dsl.image_width(cam), camera=cam)
                late = aside <= self.ASIDE_M
                got = got if late else None
            if got is None:
                if rest is not None and (near or near.reason in ('LOST', 'TIMEOUT')):
                    return near, rest
                return near if not near else VisionResult(False, 'LOST', LOST, saw_target=True), None
            mapped = self._on_the_map(name, cam)
            away, sigma = mapped or scale.true(*got, self._dsl.travel())
            if scale.told and not mapped:
                self.log.info(f'[VIS  ] {verb} {name!r}: the way swum says its box reads {scale.k:.2f} of the range')
            if late:
                return near, away
            if sigma <= self.NEAR_SIGMA_M and (not stand or away <= stand + self.STAND_SLACK_M):
                self.log.info(f'[VIS  ] {verb} {name!r}: {away:.2f} m away')
                return near, away
            fallback = None     # a search from here would swim past it, or into it
            known = sigma <= self.KNOWN_SIGMA_M
            # Not known well, it is gone to as far as is short of `stand` even when it stands 2 sigma nearer.
            leg = away / 2.0 if not stand else away - stand if known else min(
                away - stand, max(away / 2.0, away - 2.0 * sigma - stand))
            if stand and known and leg <= 0.1:
                # Where it was to stand, so no leg is left that could read the range better. One of
                # -1 cm was asked for here, and the board gave up on it after 11 s (simulated, 2026-12-25).
                self.log.info(f'[VIS  ] {verb} {name!r}: {away:.2f} +/- {sigma:.2f} m away')
                return near, away
            rest = away - leg if known else None
            self.log.info(f'[VIS  ] {verb} {name!r}: {away:.2f} +/- {sigma:.2f} m away, going {leg:.2f}')
            before = self._dsl.travel()
            left = 0.0
            if not (before and before.samples and self._toward(name, cam, leg, away - leg, turn, speed, clear)):
                swum = now.since(before) if before and (now := self._dsl.travel()) else None
                left = leg - swum.forward_m if swum else leg        # it may have gone part of it
                left = go(left, speed)[0] if left > 0.1 else 0.0
            now = self._dsl.travel() if before else None
            went = now.since(before) if now else None
            if rest is not None and went is not None:       # a leg round something is not the one asked for
                rest = away - went.forward_m
            if left:            # the rest on a clock, and then nothing is known without a look
                rest = None
                on_a_clock(self._dsl, left, gain, clear)

    def _toward(self, name, cam, leg, short, turn, speed, clear):
        """The board's own flight `leg` metres nearer to `name`, to `short` of it, kept in line on the way
        by every picture. False: it did not get there, and the hull may have gone part of the way."""
        stop = short + self._dsl._lens_on_hull(cam)[0]          # the board measures from the hull's middle

        def fly():
            return (0.0, False) if by_board(self._dsl, name, 'turn,ahead' if turn else 'aside,ahead',
                                            standoff_m=stop, way_m=leg, speed_mps=speed) else (leg, None)
        if clear is None:
            return fly()[1] is False
        clear.look()
        return not clear.blocked(leg) and clear.guard(leg, fly)[1] is False

    def _stand_ahead(self, name, cam, turn, slide, err, gain, fallback, duration) -> Optional[VisionResult]:
        """`align` with nothing but zeros asked for: the thing dead ahead by where it stands. None: no
        path to stand on, no known size, or a board that flies no measured move, and `align` steers."""
        from arati_vision.target_geometry import width_for
        here = self._dsl.travel()
        width = width_for(str(name))
        if here is None or not here.samples or not width > 0.0:
            return None
        t0, focal = _time.monotonic(), self._dsl.focal_px(self._dsl.image_width(cam), camera=cam)
        bar = float(err) / focal if focal else self.IN_LINE_BY_RANGE
        if not slide:                       # by turning alone, never finer than the board holds a heading
            bar = max(bar, math.tan(math.radians(TURN_DEG)))
        res = self._bring_ahead(name, name, cam, width=width, err=err, gain=gain, fallback=fallback, turn=turn,
                                duration=duration, clear=None, bar=bar, steer=False)
        return res and replace(res, elapsed_s=_time.monotonic() - t0)

    # In line by less than this is in line: half the hull's own half width (0.16 m to a roll pod).
    IN_LINE_M = 0.08
    IN_LINE_BY_RANGE = 0.02     # and from far away by this share of the way: a degree
    MOVES = 4                   # what is still aside then is the reading, not the hull

    def _bring_ahead(self, target, name, cam, *, width, err, gain, fallback, duration, turn, clear,
                     bar: float = IN_LINE_BY_RANGE, steer: bool = True) -> Optional[VisionResult]:
        """What is called `name` dead ahead, by where it stands on the downward camera's path (`stand.py`);
        by `_steer_ahead`, chasing the picture, where there is no path or the board flies no measured leg
        (None instead without `steer`). `bar` is what may be left aside, as a share of the way to it."""
        t0, here, saw = _time.monotonic(), self._dsl.travel(), False
        if here is None or not here.samples:
            return self._steer_ahead(target, cam, err, gain, fallback, duration) if steer else None
        rest, glimpses, moves, last, board = lambda: duration - (_time.monotonic() - t0), 0, 0, t0, True
        while True:
            it = where_it_stands(self._dsl, name, cam, width)
            now = _time.monotonic()
            if it is None:
                if fallback is None and now - last > self.LOOK_S or rest() <= 0.0:
                    why = LOST if fallback is None else TIMEOUT
                    return VisionResult(False, _CODE_NAME[why], why, saw_target=saw)
                if fallback is not None:
                    glimpses = glimpses + 1 if self._run_fallback(fallback, name, cam, self.HEADWAY_S * glimpses) else 0
                continue
            saw, glimpses, last = True, 0, now
            self.log.info(f'[VIS  ] {name!r} stands {it.ahead_m:.2f} m ahead, {it.right_m:+.2f} m to the right '
                          f'({it.pictures} pictures)')
            near_m = max(self.IN_LINE_M, bar * it.ahead_m)
            if abs(it.right_m) <= near_m or moves == self.MOVES or not steer and rest() <= 0.0:
                off = self._dsl.focal_px(self._dsl.image_width(cam), camera=cam) * it.right_m / max(it.ahead_m, 0.1)
                # What four moves left aside is the reading's own error: fine to close in from, not to call aligned.
                code = ALIGNED if steer or abs(it.right_m) <= near_m else DRIFTED
                return VisionResult(code == ALIGNED, _CODE_NAME[code], code, last_err_px=abs(off), x_px=off, saw_target=True)
            aside, board = in_line(self._dsl, name, it, turn=turn, near_m=near_m, clear=clear, board=board)
            moves += 1
            if abs(aside) > near_m:
                return self._steer_ahead(target, cam, err, gain, fallback, max(self.LOOK_S, rest())) if steer else None
            last = _time.monotonic()

    def _steer_ahead(self, target, cam, err, gain, fallback, duration) -> VisionResult:
        return self.align(target, lat=0, err=err, gain=gain, hold=0.5, steer=True, camera=cam, fallback=fallback,
                          duration=duration)

    STAND_SLACK_M = 0.4     # near enough to where the last look was wanted from
    RANGE_LOOKS = 7         # a pole in front of a gate cuts its box in two for a frame or so

    def _on_the_map(self, name, cam):
        """`(metres from the lens, sigma)` of the thing ahead by the map of the run, which holds every look at it
        from every place, or None: not on it, not in the last picture, or no map."""
        known = [t for t in getattr(self._dsl, 'around', lambda _n: [])(name)
                 if t.ago_s < 1.0 and abs(t.bearing_deg) < self.MAPPED_DEG]
        if not known:
            return None
        thing, (ahead, right) = max(known, key=lambda t: t.hits), self._dsl._lens_on_hull(cam)[:2]
        return math.hypot(thing.ahead_m - ahead, thing.right_m - right), thing.sd_m

    def _steady_range(self, name, cam, width):
        """`range_to`, the median of a few pictures; None when most of them have none."""
        got = [r for r in (self._dsl.range_to(name, camera=cam, width_m=width)
                           for _ in range(self.RANGE_LOOKS)) if r]
        return sorted(got)[len(got) // 2] if 2 * len(got) > self.RANGE_LOOKS else None

    MORE_M, MORE_PUSHES = 0.5, 3        # a range read from 3 m was 0.8 m short at the worst

    def touch(self, target=None, *, width: float,
              push: float = 0.3,
              back: float = 0.8,
              err: float = 20.0,
              speed: float = SPEED_MPS,
              gain: float = 30.0,
              duration: float = 60.0,
              fallback: Optional[Callable] = None,
              camera: Optional[str] = None) -> VisionResult:
        """Run the bow into a pole `width` metres thick, `push` past it, then `back` off.

        Turns the bow to it: a pole has no front. The range is read from the pole's width; it closes in by halves (`_close_in`), then swims one measured leg to
        contact. Be at a depth where the bow meets the pole; this holds the depth it is given.

        Then it looks: a pole that still fills the picture ahead was not reached, and it goes on.
        ESTIMATED_CROSSING says the bow went ``push`` past where the pole was read to stand, and that
        the pole is not in front of it now: nothing here feels the contact. A last leg that nobody measured is COMMIT_UNVERIFIED.
        A pole lost while still far is not pushed at; one lost close in is, by what is left of
        its last range. ``duration`` bounds the centring.
        """
        t0 = _time.monotonic()
        cam = self._resolve_camera(camera)
        name = target.class_name if isinstance(target, ClassRef) else target or self._dsl.target
        near, away = self._close_in('touch', target, name, cam, width=width, err=err, gain=gain, turn=True,
                                    speed=speed, duration=duration, fallback=fallback)
        if away is None:
            return near
        left, _ = swim(self._dsl, away + float(push), speed)
        if left:
            on_a_clock(self._dsl, left, gain)
        for more in range(self.MORE_PUSHES + 1):
            aside = still_ahead(self._dsl, name, cam)
            if aside is None:
                break
            if more == self.MORE_PUSHES:
                left = True             # it stands there still: nothing is claimed
                break
            self.log.info(f'[VIS  ] touch {name!r}: it still stands ahead, {aside:+.0f} degrees; going on {self.MORE_M} m')
            if abs(aside) > TURN_DEG:
                (self._dsl.yaw_right if aside > 0 else self._dsl.yaw_left)(abs(aside))
            if swim(self._dsl, self.MORE_M, speed)[0]:
                break
        if swim(self._dsl, -float(back), speed)[0]:
            self._dsl.move_back(float(back) / clock_mps(gain), gain=gain)
        return self._crossed(COMMIT_UNVERIFIED if left else ESTIMATED_CROSSING,
                             name, cam, near, t0, 'touch')

    def over(self, target=None, *, width: Optional[float] = None,
             err: float = 20.0,
             speed: float = SPEED_MPS,
             gain: float = 30.0,
             duration: float = 60.0,
             fallback: Optional[Callable] = None) -> VisionResult:
        """Bring the downward camera above something on the floor that the forward one sees.

        The forward camera finds a 0.6 m drum metres away and to the side, the downward one
        only within about 0.6 m of it. This centres on ``lat`` with the forward camera, closes
        in by halves (`_close_in`) and swims the measured rest, for the floor leaves the
        forward picture about 3 m short. ``width`` is `target_geometry`'s when not given.
        Finish with ``align(camera='downward', lat=0, fwd=0)``: the place is read, not seen.
        """
        t0, cam = _time.monotonic(), self._resolve_camera('forward')
        name = target.class_name if isinstance(target, ClassRef) else target or self._dsl.target
        near, away = self._close_in('over', target, name, cam, width=width, err=err, gain=gain,
                                    speed=speed, duration=duration, fallback=fallback)
        if away is None:
            return near
        between = self._dsl._lens_on_hull('forward')[0] - self._dsl._lens_on_hull('downward')[0]
        left, _ = swim(self._dsl, away + between, speed)
        if left:
            on_a_clock(self._dsl, left, gain)
        return self._crossed(COMMIT_UNVERIFIED if left else ESTIMATED_CROSSING,
                             name, cam, near, t0, 'over')

    def _crossed(self, code, name, cam, near: VisionResult, t0: float,
                 verb: str = 'through') -> VisionResult:
        res = VisionResult(code == ESTIMATED_CROSSING, _CODE_NAME[code], code, near.last_err_px,
                           near.fill, near.x_px, near.y_px, True, _time.monotonic() - t0)
        self._dsl._record_vision(verb, name, cam, res)
        return res

    # ================================================================== #
    #  Shared orchestration: bounded verb + client-side fallback          #
    # ================================================================== #
    def _orchestrate(self, verb: str, target: str, camera: str,
                     duration: float, fallback: Optional[Callable],
                     one_shot: Callable) -> VisionResult:
        """Run the bounded server verb; on LOST run fallback, then re-enter.

        The duration budget is owned here: each server call gets only the
        time left, and fallback cycles count against the same deadline so
        a mission step can never overrun its declared ``duration``.
        """
        # Cold-detector guard (only when a fallback is set -- without one the
        # server holds through loss and never searches, so there is nothing
        # dangerous to guard). Right after a camera / model / class switch the
        # detector is briefly cold; if we send the verb immediately its acquire
        # clock (lost_grace_s) can expire on a still-warming detector and drop
        # into an autonomous SEARCH during the switch -- off-track and silent
        # (LOST->fallback is a normal path). Block until the detector is producing
        # frames first. A warm detector (incl. a genuine "target absent" search)
        # returns instantly, so only a cold/just-switched detector pays the wait.
        if fallback is not None:
            if not self._dsl._wait_detector_warm(camera):
                self.log.warning(
                    f"[VIS  ] {verb} {target!r}: detector on {camera!r} still not "
                    f"producing frames after warm-up -- proceeding (may fall back)")

        deadline = _time.monotonic() + max(float(duration), 0.0)
        glimpses = 0            # searches in a row that ended on a sighting, lost again since

        while True:
            remaining = deadline - _time.monotonic()
            if remaining <= 0.05:
                self.log.warning(
                    f"[VIS  ] {verb} {target!r}: NOT reached (duration "
                    f"elapsed) -- mission continues")
                return VisionResult(False, 'TIMEOUT', TIMEOUT)

            try:
                result = one_shot(remaining)
            except (MoveFailed, MoveRejected) as exc:
                # A vision verb must never abort a mission. Setup errors --
                # bad camera name, STABILIZE refused, disarmed, server abort --
                # surface here as a non-fatal FAILED outcome so the mission
                # moves on to its next step instead of unwinding.
                self.log.error(
                    f"[VIS  ] {verb} {target!r}: server error ({exc}); "
                    f"mission continues")
                return VisionResult(False, 'FAILED', TIMEOUT)
            except Exception as exc:   # noqa: BLE001 -- never let vision kill a mission
                self.log.error(
                    f"[VIS  ] {verb} {target!r}: unexpected error {exc!r}; "
                    f"mission continues")
                return VisionResult(False, 'FAILED', TIMEOUT)
            code   = int(round(getattr(result, 'final_value', TIMEOUT)))
            err_px = float(getattr(result, 'error_value', 0.0))
            x_px   = float(getattr(result, 'end_x_px', math.nan))
            y_px   = float(getattr(result, 'end_y_px', math.nan))
            fill   = float(getattr(result, 'fill_frac', 0.0))
            elapsed = float(getattr(result, 'elapsed_s', 0.0))
            saw    = not math.isnan(x_px)
            msg    = str(getattr(result, 'message', '') or '')
            fired  = msg.split(' fired=', 1)[1].split()[0] if ' fired=' in msg else None

            def _mk(ok, reason):
                res = VisionResult(ok, reason, code, err_px, fill,
                                   x_px, y_px, saw, elapsed, fired)
                self._dsl._record_vision(verb, target, camera, res)
                return res

            # Where/how it ended -- logged on EVERY terminal outcome (success too)
            # so practice notes are automatic.
            pos = (f'ended ({x_px:+.0f},{y_px:+.0f})px' if saw else 'never seen')

            if code == ALIGNED:
                self.log.info(
                    f"[VIS  ] {verb} {target!r}: ALIGNED -- {pos} "
                    f"err={err_px:.0f}px{' fill=%.0f%%' % (fill * 100) if verb == 'move' else ''}")
                return _mk(True, 'ALIGNED')

            # Pass-through verdicts (#79). Losing the gate is not seeing the
            # hull cross it: the estimate is a success the mission may act on,
            # the unverified commit is not -- and neither is re-entered, since
            # the hull is already past where the gate was last seen.
            if code == ESTIMATED_CROSSING:
                self.log.info(f"[VIS  ] {verb} {target!r}: ESTIMATED_CROSSING -- "
                              f"{getattr(result, 'message', '')}")
                return _mk(True, 'ESTIMATED_CROSSING')
            if code == COMMIT_UNVERIFIED:
                self.log.warning(f"[VIS  ] {verb} {target!r}: COMMIT_UNVERIFIED -- "
                                 f"{getattr(result, 'message', '')}")
                return _mk(False, 'COMMIT_UNVERIFIED')

            if code == ABORTED:
                self.log.warning(f"[VIS  ] {verb} {target!r}: ABORTED -- {pos}")
                return _mk(False, 'ABORTED')

            if code == NO_CAMERA:
                self.log.error(
                    f"[VIS  ] {verb} {target!r}: NO_CAMERA -- pipeline not up "
                    f"(camera={camera!r}); mission continues")
                return _mk(False, 'NO_CAMERA')

            # DRIFTED: centred while driving, off once stopped and re-measured
            # (Block 1C). Not a success, and not a reason to give up: re-converge
            # with the budget that is left, and be re-checked again -- the
            # perceive -> move -> re-measure loop BumblebeeAS's `cluster_goto`
            # runs. Bounded by the same deadline as everything else here.
            # Never re-enter after a shot left. A re-entry re-sends the same
            # goal, `fire_channels` and all, and the server's `fired` flag is
            # local to one align -- so a torpedo align that drifted once stopped
            # (or lost the target after a mid-hold shot) would fire AGAIN, both
            # tubes with fire=[a, b]. The shot is spent; report and stop.
            if code in (DRIFTED, LOST) and _shot_left(fired):
                why = _CODE_NAME.get(code, str(code))
                self.log.warning(
                    f"[VIS  ] {verb} {target!r}: {why} after the payload went "
                    f"({fired}) -- NOT re-entering, a second send would fire "
                    f"again. {pos}")
                return _mk(False, why)

            if code == DRIFTED:
                if _time.monotonic() >= deadline:
                    return _mk(False, 'DRIFTED')
                self.log.info(f"[VIS  ] {verb} {target!r}: drifted once stopped "
                              f"-- re-aligning ({pos})")
                continue

            if code == LOST and fallback is not None:
                if _time.monotonic() >= deadline:
                    return _mk(False, 'TIMEOUT')
                self.log.info(
                    f"[VIS  ] {verb} {target!r}: target lost -- running "
                    f"fallback {getattr(fallback, '__name__', 'fn')}()")
                seen = self._run_fallback(fallback, target, camera, self.HEADWAY_S * glimpses)
                glimpses = glimpses + 1 if seen else 0
                continue   # re-enter the vision loop with remaining budget

            # LOST without fallback, or TIMEOUT: out of options for this step.
            reason = _CODE_NAME.get(code, str(code))
            self.log.warning(
                f"[VIS  ] {verb} {target!r}: NOT reached ({reason}) -- {pos} "
                f"err={err_px:.0f}px saw={saw} elapsed={elapsed:.1f}s -- "
                f"mission continues")
            return _mk(False, reason)

    # At the edge of a detector's range a target comes and goes from frame to frame. A search
    # that every glimpse cancels never gets nearer, so each glimpse that was lost again makes
    # the next search swim this much longer first: 0.2 to 0.3 m at a search's speed. The
    # search's own step still bounds it.
    HEADWAY_S = 1.5

    def _run_fallback(self, fallback: Callable, target: str,
                      camera: str, headway_s: float = 0.0) -> bool:
        """Run one fallback search cycle -- interrupted the instant the target is back.

        ``fallback(arati)`` runs one short manoeuvre and returns.
        ``fallback(arati, should_stop)`` may self-poll a longer sweep and
        is asked to bail the moment the target reappears.

        REGARDLESS of the signature, an interrupt is armed on the client for the
        whole cycle: the in-flight control verb is CANCELLED the instant the target
        is re-detected and every remaining verb short-circuits, so the search stops
        immediately and the vision loop re-enters while the target is still in frame
        (the failure this fixes: a long ``move_forward`` inside a 1-arg fallback ran
        to completion and carried the just-seen target back out of view). The 2-arg
        ``should_stop`` path is kept for back-compat and is now largely redundant.

        Sightings in the first ``headway_s`` do not count. True when a sighting ended it.
        """
        # Ensure the camera's /detections is connected BEFORE the search so the very
        # first control verb can already see a reacquisition (DDS discovery latency).
        self._dsl._subscribe_detections(camera)
        start = _time.monotonic() + headway_s
        should_stop = lambda: (_time.monotonic() >= start  # noqa: E731
                               and self._dsl.detected(target, camera=camera))
        glimpsed = False
        try:
            # Arm INSIDE the try so the finally-disarm is structurally paired with it
            # (no edit can slip an interrupt-arm past the guaranteed disarm). Trip only
            # on a sighting stamped AFTER the search began (a stale pre-loss sighting
            # can't trip it). Pure cache read; the client's sliced goal-wait spin is
            # what refreshes the cache during a verb.
            self._dsl.client.begin_search_interrupt(
                lambda: self._dsl._seen_since(camera, target, start))  # noqa: E731
            params = inspect.signature(fallback).parameters
            if len(params) >= 2:
                fallback(self._dsl, should_stop)
            else:
                fallback(self._dsl)
        except Exception as exc:   # noqa: BLE001 -- a bad search must not kill the mission
            self.log.error(
                f"[VIS  ] fallback {getattr(fallback, '__name__', 'fn')} "
                f"raised {exc!r}; continuing")
        finally:
            glimpsed = bool(self._dsl.client.end_search_interrupt())
            if glimpsed:
                self.log.info(
                    f"[VIS  ] fallback interrupted -- {target!r} reacquired; "
                    f"re-entering the vision verb")
                if hasattr(fallback, 'toward'):
                    fallback.toward(target)
        return glimpsed

    # ---- convenience -------------------------------------------------- #
    @property
    def log(self):
        return self._dsl.log
