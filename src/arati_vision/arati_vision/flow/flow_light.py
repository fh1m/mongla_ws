"""Flow under moving light: who the board hears, the tracker or the whole picture.

`FlowLightMixin` is the part of `FlowVelocityNode` that keeps a `WholePicture` beside
the tracker on the board's path. When the two agree the tracker's sample goes out, as
always. When the whole picture contradicts it, or the tracker has nothing, the whole
picture's goes out instead, and the tracker is not believed again until a reading agrees
with it or `DOUBT_S` has passed with none (whole_picture.py, measured-bars §154). A floor too
faint to read has nothing to contradict it with, so each sample of the tracker's must also be
borne out by the pictures themselves (light_witness.py, §158); one that is not is not sent.
Where the floor has tiles, their joints speak before the whole picture does (joints.py, §160):
close to big plain ones there is little else to read.
The `caustics` switch turns it off with the rest of the sun handling.
"""
import math
import time

import numpy as np

from .flow_math import integrate_rate, unbend
from .joints import Joints
from .light_witness import LightWitness
from .whole_picture import LightWatch, WholePicture

# The reading's own noise, one axis (px): 0.43 cm/s at worst one time in twenty, at 0.9 m.
READING_SIGMA_PX = 0.2
# A tracker sample this old still speaks for the frame a reading ends on.
TRACKER_FRESH_S = 0.05
# A reading over more than this many windows (frames were lost) is not compared.
STRETCHED = 1.5
# While the two agree, the whole picture is read this often (s): it costs 0.4 of the
# tracker when read all the time, and light does not start to move in between.
CALM_S = 0.5
# While it is doubted the tracker is tried this often (s), for this long, whether it
# answers or not: on moving light it seeds new points at every frame, for nothing, and
# the frames it costs are the whole picture's.
TRY_AGAIN_S = 3.0
TRY_FOR_S = 0.3
# A sample the pictures did not bear out speaks for the tracker this long (s).
UNBORNE_S = 0.1


class FlowLightMixin:
    """The whole-picture reading beside the tracker; mixed into `FlowVelocityNode`."""

    _whole = _joints = _creases = _light_watch = _light_tracked = None
    _light_told = False
    _light_rests_until = 0.0
    _n_light = _n_unborne = 0
    _witness = None
    _unborne_at = -math.inf

    def _light_moves(self, t) -> bool:
        """Whether the tracker was caught following the light lately."""
        return self._light_watch is not None and self._light_watch.doubts(t)

    def _tracker_rests(self, t) -> bool:
        return self._light_moves(t) and (self._light_watch.since(t) % TRY_AGAIN_S
                                         < TRY_AGAIN_S - TRY_FOR_S)

    def _borne_out(self, flow, dt) -> bool:
        """Whether the pictures bear out the tracker's `flow` (px, or None) over `dt` s."""
        if self._witness is None or flow is None:
            return True
        # The flow is in the pixels of a lens and port taken out; the pictures are not.
        at = np.float32([[self._middle(self._witness_shape)]])
        step = np.asarray(self._true_points(np.concatenate([at, at + (8, 0), at + (0, 8)]))).reshape(-1, 2)
        flow = np.linalg.solve(np.stack([step[1] - step[0], step[2] - step[0]], 1) / 8.0, flow)
        if self._witness.bears_out(flow, dt, self._picture_turn, self._middle(self._witness_shape)):
            return True
        self._n_unborne += 1
        self._unborne_at = self._witness_time
        return False

    def _unborne(self, t) -> bool:
        """Whether the last word on the tracker was that the pictures do not bear it out."""
        return 0.0 <= t - self._unborne_at <= UNBORNE_S

    def _watch_the_picture(self, gray, t) -> None:
        """Every frame of the board's path, for `_borne_out`."""
        if not bool(self.get_parameter('caustic_suppression').value):
            self._witness = None
            return
        if self._witness is None:
            self._witness = LightWitness()
        self._witness.see(gray, t)
        self._witness_time, self._witness_shape = t, gray.shape

    def _middle(self, shape):
        return ((shape[1] / 2.0, shape[0] / 2.0) if self._intr is None
                else (self._intr.cx, self._intr.cy))

    def _reading_flow(self, reading, shape):
        """The reading's shift with the lens and the port taken out, as the tracker's is."""
        h, w = shape[:2]
        at = np.float32([[[x * w, y * h]] for y in (.25, .75) for x in (.25, .75)])
        moved, at = self._true_points(at + np.float32([reading.dx, reading.dy])), self._true_points(at)
        rock = self._turn_px(reading.t, reading.t - reading.t0)
        if rock is not None:
            moved = unbend(at, moved, rock, self._focals(), self._middle(shape))
        shift = (np.asarray(moved) - np.asarray(at)).reshape(-1, 2)
        return tuple(float(v) for v in shift.mean(axis=0))

    def _picture_turn(self, t0, t):
        """How far the gyro says the picture turned over [t0, t], rad, x toward y, or None."""
        yaw = integrate_rate([(at, rate, 0.0) for at, rate in list(self._yaw_rate_buf)],
                             *self._window(t, t - t0))
        return None if yaw is None else self._yaw_sign * yaw[0] * (t - t0)

    def _instead_of_the_tracker(self, gray, t, tracked, window_s):
        """(flow px, rms px, start, end) to send in the tracker's place, or None.

        `tracked` is the tracker's (flow px or None, window s) at this frame, or None. The
        flow is the principal point's, the window's turn taken out by the gyro.
        """
        if not bool(self.get_parameter('caustic_suppression').value):
            self._whole = self._light_watch = self._joints = self._creases = None
            return None
        if self._whole is None:
            self._whole, self._light_watch = WholePicture(window_s), LightWatch()
            self._joints = Joints(window_s, self._true_points)
            self._creases = Joints(window_s, self._true_points, light=True)
        if tracked is not None:
            self._light_tracked = (t, *tracked)
        spoke = self._light_tracked is not None and 0.0 <= t - self._light_tracked[0] <= TRACKER_FRESH_S
        if spoke and not self._unborne(t) and 0.0 < self._light_rests_until - t <= CALM_S:
            return None
        middle = self._middle(gray.shape)
        turn_px = lambda t0, t1: self._turn_px(t1, t1 - t0)  # noqa: E731
        seen = (gray, t, self._focals(), middle, turn_px, self._picture_turn,
                self._tile_height or self._fresh_height(time.monotonic()), self._vz_down() or 0.0)
        joints = self._joints.step(*seen)
        if joints is None and not self._joints.follows(t):
            joints = self._creases.step(*seen)
        reading = self._whole.step(gray, t, turn_px, self._picture_turn, middle)
        if joints is not None and self._tile is not None and not self._tile.knows(joints.t):
            rock = turn_px(joints.t0, joints.t)       # it has seen that the floor does not repeat
            self._tile.sure(joints.t, (np.array(joints[:2]) - rock) / (joints.t - joints.t0))
        reading = joints or reading
        if reading is None or self._picture_turn(reading.t0, reading.t) is None:
            return None
        if spoke and reading.t - reading.t0 > STRETCHED * window_s:
            return None        # it still holds a motion that the tracker's window has seen end
        dx, dy = joints[:2] if joints else self._reading_flow(reading, gray.shape)
        flow, dt = None, 0.0
        if spoke:
            _, flow, dt = self._light_tracked
        use = self._light_watch.judge(reading._replace(dx=dx, dy=dy), flow, dt)
        if self._light_moves(t) != self._light_told:
            self._light_told = not self._light_told
            if self._light_told:
                k = (reading.t - reading.t0) / dt
                self.get_logger().warning(
                    f'[FLOW ] the light on the floor moves: the tracker says '
                    f'({flow[0] * k:+.1f}, {flow[1] * k:+.1f}) px a window, the whole picture '
                    f'({dx:+.1f}, {dy:+.1f}). Using the whole picture.')
            else:
                self.get_logger().info('[FLOW ] the tracker and the whole picture agree again.')
        if not use and self._unborne(t):
            use = True         # they agree, and the tracker's own sample was held back
        if not use:
            self._light_rests_until = t + CALM_S
            return None
        self._n_light += 1
        return (dx, dy), reading.spread, reading.t0, reading.t
