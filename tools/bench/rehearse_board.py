#!/usr/bin/env python3
"""A board to rehearse a whole mission on, kill switch included, with Batighor watching.

The test suite's fake board (`fake_srot_board.py`) acknowledges every move
but never moves: depth and heading stay where they started, so a rehearsal
on it shows Batighor a hull sitting still. This one moves, in kinematics
only (no drag, no inertia, no drift):

  * a dive ramps the depth at `--depth-rate` (the board's MOVE_DEPTH_RATE,
    0.1 m/s as flown on 2026-12-15) and completes when it arrives;
  * a turn sweeps the heading at `--yaw-rate` (MOVE_YAW_RATE, 45 deg/s as
    flown), relative or absolute, and completes when it arrives;
  * SIGUSR1 pulls the kill switch the way the board reports it: `KILL` 1,
    the line "Thruster power cut", and every SROT_MOVE after it refused.
    What happens next is the manager's own latch, which is what a rehearsal
    of the kill-switch shot has to show. SIGUSR2 resets the switch.

So a mission takes about as long as it did in water and every gauge moves,
but nothing here is evidence about the vehicle: the times are the
configured rates, not a plant. Run it, then bring the stack up on it:

    python3 tools/bench/rehearse_board.py &          # prints its pid
    ARATI_DECK_MISSIONS=<deck>/missions ros2 launch arati_manager \\
        bringup.launch.py batighor:=true mav_device:=udpin:127.0.0.1:14555
    ros2 run arati_planner mission <name> --countdown 0
    kill -USR1 <pid>                                 # the kill-switch shot

With `--floor` it also has a floor and a downward camera, so measured legs run:

    python3 tools/bench/rehearse_board.py --floor 1.5 &       # pool depth, metres
    ros2 launch arati_manager bringup.launch.py vision:=false \\
        mav_device:=udpin:127.0.0.1:14555
    ros2 run arati_vision flow_node --ros-args <the parameters it prints>
    ros2 run arati_planner arati move_distance --target 1.0 --target_name surge

The camera draws the floor from where the hull truly is. `move_distance`,
`pause` and POS_HOLD steer only on the camera speed that comes back over
MAVLink, so a wrong sign, scale or a lost sample anywhere between the picture
and the board ends in the wrong true place, which is printed after every move.
The hull is a first-order lag, not a plant: this checks the wiring and the
units, never the tuning.

`--truth FILE` writes the same true places the way a tape is written down, so a
rehearsal is graded by the pool day's own scorer. Record beside it with `ros2 bag
record -s mcap -a --include-hidden-topics`, then:

    python3 tools/pool/bottom_track_score.py BAG FILE

    python3 tools/bench/rehearse_board.py --self-test
"""
from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/arati_manager/test'))

import fake_srot_board as fake                                    # noqa: E402
from fake_srot_board import ML                                    # noqa: E402

DEPTH_RATE_MPS = 0.10
YAW_RATE_DPS = 45.0

MOVE_DISTANCE, MOVE_ARC, MOVE_HOLD, MODE_POS_HOLD = 10, 9, 7, 16
VELOCITY_LOST = 3              # MOVE_DETAIL_VELOCITY_LOST
FLOW_COMPID = 100              # only the camera component's samples are taken
FLOW_MAX_AGE_S = 0.4
FULL_SPEED_MPS = 0.5           # a timed move at gain 1
NUDGE_MPS = 0.05               # the held point's speed at the stick deadband (pos_hold.h)
HULL_LAG_S = 0.4
HOLD_GAIN, HOLD_TRIM = 1.0, 0.4    # m/s asked per metre left, and per metre-second
HOLD_TRIM_M = 0.1
CURVE_ACCEL = 0.10             # m/s^2, the point's own along a curve (fused_distance.h)
ARRIVED_M, ARRIVED_MPS, ARRIVED_S = 0.02, 0.02, 0.5
CAMERA_HZ = 30.0


class RehearsalBoard(fake.FakeSrotBoard):
    def __init__(self, port: int, *, depth_rate=DEPTH_RATE_MPS, yaw_rate=YAW_RATE_DPS, params=None):
        super().__init__(port, bench_motion=True, params=params)
        self.depth_rate = float(depth_rate)
        self.yaw_rate = float(yaw_rate)
        self.named.update({'KILL': 0.0, 'KILL_FAULT': 0.0})
        self.params['LEAK_EN'] = 1.0   # the vehicle's: watched and dry, not UNKNOWN
        self.killed = False
        self._ramp = None          # (what, start, target, t0, duration)
        self.depth_m = 0.0         # at the surface, as on the deck

    # The switch ---------------------------------------------------------- #

    def pull_kill(self):
        with self._lock:
            self.killed = True
            self.named['KILL'] = 1.0
            self._ramp = None
        self._link.mav.statustext_send(ML.MAV_SEVERITY_CRITICAL, b'Thruster power cut')

    def reset_kill(self):
        with self._lock:
            self.killed = False
            self.named['KILL'] = 0.0

    # Moves --------------------------------------------------------------- #

    def _on_command(self, m):
        if m.command == fake.CMD_SROT_MOVE and self.killed and int(m.param1) != fake.MOVE_STOP:
            self._link.mav.statustext_send(ML.MAV_SEVERITY_WARNING,
                                           b'SROT_MOVE refused: thrusters killed')
            self._ack(m.command, fake.ACK_DENIED,
                      to=(m.get_srcSystem(), m.get_srcComponent()))
            return
        super()._on_command(m)
        if m.command != fake.CMD_SROT_MOVE or self._move is None:
            return
        prim = int(m.param1)
        now = time.monotonic()
        if prim == fake.MOVE_DIVE:
            start, target = self.depth_m, -abs(float(m.param2))
            duration = max(0.5, abs(target - start) / self.depth_rate)
            self._ramp = ('depth', start, target, now, duration)
        elif prim == fake.MOVE_TURN:
            start = math.degrees(self.yaw)
            target = float(m.param2) if int(m.param4) == 1 else start + float(m.param2)
            delta = (target - start + 180.0) % 360.0 - 180.0
            if int(m.param4) != 1:
                delta = float(m.param2)                 # a relative 180 is 180, not -180
            rate = float(m.param3) or self.yaw_rate
            duration = max(0.5, abs(delta) / rate)
            self._ramp = ('yaw', start, start + delta, now, duration)
        else:
            return
        _, _, missed = self._move
        self._move = (now + duration, duration, missed)

    def _telemetry(self):
        ramp = self._ramp
        if ramp is not None:
            what, start, target, t0, duration = ramp
            f = min(1.0, (time.monotonic() - t0) / duration)
            value = start + (target - start) * f
            if what == 'depth':
                self.depth_m = value
            else:
                self.yaw = math.radians(value % 360.0)
            if f >= 1.0:
                self._ramp = None
        if not self.armed and self.depth_m < 0.0 and self.mode != fake.MODE_SURFACE:
            self.depth_m = min(0.0, self.depth_m + 0.02)   # disarmed hull floats up
        super()._telemetry()


class TruthFile:
    """Where the hull truly went, as `tools/pool/bottom_track_score.py` takes a tape.

    A closure is any run of straight legs whose plan returns to its start: the first
    from the first leg, the next from the leg after it."""

    def __init__(self, path=None):
        self.path, self.legs, self.holds, self._plan = path, [], {}, []

    def leg(self, went, planned, heading_deg, curve=None):
        self.legs.append({'forward_m': went[0], 'right_m': went[1],
                          'planned': {'forward_m': planned[0], 'right_m': planned[1]}})
        if curve is not None:
            self.legs[-1]['curve'] = {'metres': curve[0], 'turn_deg': math.degrees(curve[1])}
        h = math.radians(heading_deg)
        straight = curve is None and min(map(abs, planned)) < 1e-9
        self._plan.append((planned[0] * math.cos(h) - planned[1] * math.sin(h),
                           planned[0] * math.sin(h) + planned[1] * math.cos(h)) if straight else None)
        self.write()

    def hold(self, drift_m):
        if self.legs:                       # the worst pause after that leg
            k = len(self.legs)
            self.holds[k] = max(drift_m, self.holds.get(k, 0.0))
            self.write()

    def closures(self):
        out, first = [], 0
        while first < len(self._plan):
            n = e = 0.0
            for k in range(first, len(self._plan)):
                if self._plan[k] is None:
                    break
                n, e = n + self._plan[k][0], e + self._plan[k][1]
                if k > first and math.hypot(n, e) < 0.05:
                    out.append({'name': f'loop {len(out) + 1}', 'legs': [first + 1, k + 1]})
                    first = k
                    break
            first += 1
        return out

    def write(self):
        if self.path:
            Path(self.path).write_text(json.dumps({
                'closures': self.closures(), 'legs': self.legs,
                'holds': [{'after_leg': k, 'drift_m': d} for k, d in sorted(self.holds.items())],
            }, indent=1))


def stick_speed(v: float) -> float:
    """m/s a forward or side stick settles at. The board has no dead zone here: PILOT_EXPO
    0.30, then a motor asked for under 0.5 % stands still (task_control_loop.cpp, mixer.cpp)."""
    shaped = 0.7 * v + 0.3 * v ** 3
    return shaped * FULL_SPEED_MPS if abs(shaped) >= 0.005 else 0.0


class FloorBoard(RehearsalBoard):
    """The rehearsal board over a floor: it moves, and steers on the camera alone."""

    def __init__(self, port: int, *, drift=(0.0, 0.0), truth=None, **kw):
        super().__init__(port, **kw)
        self.truth = TruthFile(truth)
        self._prim, self._t_report = -1, 0.0
        self.behaviour_rev = 26            # POS_HOLD is 23, a measured leg that turns 26
        self.named.update({'DIST_CAP': 1.0, 'FLOW_CAP': 1.0})
        self.params.setdefault('MOVE_HOLD_XY', 1.0)       # Hengla's default (srot #254)
        self._current = tuple(drift)       # m/s, floor frame (right, ahead)
        self.drift = (0.0, 0.0)            # someone holds the hull until it first arms
        self.pos = [0.0, 0.0]              # true, floor frame: right, ahead at heading 0
        self.vel = [0.0, 0.0]              # true, body frame: forward, starboard
        self.counts = {'VEL_OK': 0, 'VEL_REJ': 0, 'VEL_DLV': 0, 'VEL_RPL': 0}
        self._flow = None                  # (capture us, vx, vy, heard monotonic)
        self._gone = [0.0, 0.0]            # measured since the leg or hold began
        self._trim_yaw = 0.0
        self._trim = [0.0, 0.0]            # m/s, what a steady current takes
        self._anchor = 0                   # which point a hold holds (PH_V)
        self._leg = None                   # (axis, metres, cap)
        self._curve = None                 # a leg that turns: [metres, turn rad, gone, m/s, rad/s]
        self._timed = None                 # (forward, starboard) m/s
        self._was_holding = self._home_mode = False
        self._settled = self._t_step = self._start = self._imu_last = None
        self._t_counts = self._t_hold = 0.0
        self._hold_kind = 0
        take = self._link.recv_match

        def watch(**kwargs):
            m = take(**kwargs)
            if m is not None and m.get_type() == 'VISION_SPEED_ESTIMATE':
                self._on_flow(m)
            return m
        self._link.recv_match = watch

    def _rock(self):
        return 0.0, 0.0, 0.0, 0.0          # level: the drawn floor does not tilt

    def _over_floor(self):
        """The hull's true velocity over the floor (right, ahead), current included."""
        s, c = math.sin(self.yaw), math.cos(self.yaw)
        return (self.vel[0] * s + self.vel[1] * c + self.drift[0],
                self.vel[0] * c - self.vel[1] * s + self.drift[1])

    def _imu(self, *_):
        """The mean acceleration since the last sample, in the hull's axes (rev 25): an IMU at
        rest on a hull that is starting a leg would argue against the camera."""
        now, v = time.monotonic(), self._over_floor()
        t0, v0 = self._imu_last or (now, v)
        self._imu_last = (now, v)
        right, ahead = ((v[i] - v0[i]) / (now - t0) / 9.80665 * 1000 if now > t0 else 0.0
                        for i in (0, 1))
        s, c = math.sin(self.yaw), math.cos(self.yaw)
        self._link.mav.scaled_imu2_send(self._boot_ms(), round(ahead * c + right * s),
                                        round(right * c - ahead * s), -1000, 0, 0,
                                        int(self.gyro_z * 1000), 0, 0, 0)

    # What the camera says ------------------------------------------------- #

    def _on_flow(self, m):
        age = (self._boot_ms() * 1000 - int(m.usec)) * 1e-6
        last = self._flow
        if (m.get_srcComponent() != FLOW_COMPID or not -0.05 <= age <= FLOW_MAX_AGE_S
                or (last and int(m.usec) <= last[0])):
            self.counts['VEL_REJ'] += 1
            return
        self.counts['VEL_OK'] += 1
        self.counts['VEL_DLV'] += 1
        if last and (int(m.usec) - last[0]) * 1e-6 <= FLOW_MAX_AGE_S:
            dt = (int(m.usec) - last[0]) * 1e-6
            self._gone[0] += 0.5 * (last[1] + m.x) * dt
            self._gone[1] += 0.5 * (last[2] + m.y) * dt
        self._flow = (int(m.usec), float(m.x), float(m.y), time.monotonic())

    def flow_fresh(self) -> bool:
        return (self._flow is not None
                and self._boot_ms() * 1e-3 - self._flow[0] * 1e-6 <= FLOW_MAX_AGE_S)

    # Moves ---------------------------------------------------------------- #

    def _on_command(self, m):
        to = (m.get_srcSystem(), m.get_srcComponent())
        if (m.command == ML.MAV_CMD_DO_SET_MODE and int(m.param2) == MODE_POS_HOLD
                and not self.flow_fresh()):
            self._ack(m.command, fake.ACK_DENIED, to=to)
            return
        move = m.command == fake.CMD_SROT_MOVE
        prim = int(m.param1) if move else -1
        if move:
            self._prim = prim
        if move and prim != fake.MOVE_STOP:
            self._home_mode = self.mode == MODE_POS_HOLD
        if prim == MOVE_DISTANCE and self.armed and not self.killed:
            if not self.flow_fresh():
                self._ack(m.command, fake.ACK_DENIED, to=to)
                return
            now, timeout = time.monotonic(), float(m.param5)
            self.mode, self._requester = fake.MODE_AUTO, to
            self._move = (now + timeout, timeout, True)       # until it arrives, a timeout
            self._leg = (int(m.param4), float(m.param2), float(m.param3))
            turn = math.radians(float(m.param7))
            self._curve = [float(m.param2), turn, 0.0, 0.0, 0.0] if turn else None
            self._timed = self._settled = None
            self._gone = [0.0, 0.0]
            self._start = (list(self.pos), self.yaw)
            self._ack(m.command, fake.ACK_IN_PROGRESS, 0, to=to)
            return
        super()._on_command(m)
        if not move or self._move is None or prim == fake.MOVE_STOP:
            return
        self._leg = self._timed = self._curve = None
        self._gone = [0.0, 0.0]
        self._start = (list(self.pos), self.yaw)
        v = float(m.param3) * FULL_SPEED_MPS
        self._timed_s = float(m.param2)
        ways = {0: (v, 0.0), 1: (-v, 0.0), 2: (0.0, -v), 3: (0.0, v), MOVE_ARC: (v, 0.0)}
        self._timed = ways.get(prim)
        if prim == MOVE_ARC:
            start, duration = math.degrees(self.yaw), float(m.param2)
            self._ramp = ('yaw', start, start + float(m.param4) * duration,
                          time.monotonic(), duration)
            self._arc = self._ramp
        elif self.flow_fresh() and (
                prim == MOVE_HOLD
                or prim == fake.MOVE_DIVE and self.params['MOVE_HOLD_XY'] > 0.5
                or prim == fake.MOVE_TURN and self.params['MOVE_HOLD_XY'] > 1.5):
            self._leg = (0, 0.0, 0.2)
            self._anchor += 1

    def _fly(self):
        super()._fly()
        now = time.monotonic()
        dt, self._t_step = (0.0 if self._t_step is None else now - self._t_step), now
        holding = self.mode == MODE_POS_HOLD
        if holding and not self._was_holding:
            self._gone = [0.0, 0.0]
            self._anchor += 1
        self._was_holding = holding
        want, self._yaw_stick = [0.0, 0.0], 0.0
        if self.armed:
            self.drift = self._current
        if self.armed and not self.killed:
            if self._move is not None and self._leg is not None:
                want = (self._along_curve(dt) if self._curve is not None
                        else self._steer(*self._leg, dt))
                self._judge_leg(now)
            elif self._move is not None and self._timed is not None:
                # On top of what a hold or a measured leg learnt against the current (rev 26).
                want = [v + (t if self.flow_fresh() else 0.0)
                        for v, t in zip(self._timed, self._trim)]
            elif self._move is None and self.mode in (
                    fake.MODE_STABILIZE, fake.MODE_DEPTH_HOLD, MODE_POS_HOLD):
                want = self._sticks(now, holding, dt)
        ramp = self._ramp
        self.gyro_z = (math.radians((ramp[2] - ramp[1]) / ramp[4])
                       if ramp is not None and ramp[0] == 'yaw'
                       else self._curve[4] if self._curve is not None else self._yaw_stick)
        for i in (0, 1):
            self.vel[i] += (want[i] - self.vel[i]) * min(1.0, dt / HULL_LAG_S)
        # What holds a current off is the current's, so it stays put as the hull turns
        # (pos_hold.h keeps its integrals in the earth's frame too).
        turned, self._trim_yaw = self.yaw - self._trim_yaw, self.yaw
        s, c = math.sin(turned), math.cos(turned)
        for v in (self._trim, self._gone):
            v[:] = [v[0] * c + v[1] * s, v[1] * c - v[0] * s]
        # The drift is the water's: it adds to the hull's own way through it.
        v = self._over_floor()
        self.pos = [self.pos[0] + v[0] * dt, self.pos[1] + v[1] * dt]
        if now - self._t_report >= 0.3 and self._move is not None:
            self._t_report = now               # the move tracker's report (mav_stream.cpp)
            state = {fake.MOVE_TURN: 3, fake.MOVE_DIVE: 4, MOVE_HOLD: 6}.get(self._prim, 1)
            for name, v in (('MV_STATE', state), ('MV_PROG', 0.5), ('MV_TYPE', self._prim + 1)):
                self._link.mav.named_value_float_send(self._boot_ms(), name.encode(), float(v))
        if self._flow is not None and now - self._t_counts >= 0.2:
            self._t_counts = now
            for name, n in self.counts.items():
                self._link.mav.named_value_int_send(self._boot_ms(), name.encode(), n)
        # 2 = a timed hold move, 1 = POS_HOLD (movement::HoldReport), reported as
        # task_mavlink does: the record, then the pair for older companions.
        # 3 = a dive or a turn staying over its point (movement.cpp holdPoint).
        kind = ((2 if self._prim == MOVE_HOLD else 3)
                if self._move is not None and self._leg is not None and self._leg[1] == 0.0
                else 1 if holding and self._move is None else 0)
        if self._flow is not None and (kind != self._hold_kind or now - self._t_hold >= 0.1):
            if kind or self._hold_kind:
                self._report_hold(kind)
            self._t_hold, self._hold_kind = now, kind

    def _sticks(self, now, holding, dt):
        """MANUAL_CONTROL, which `drive`, `go_to` and the vision verbs steer with. In POS_HOLD a
        demand under the deadband moves the held point and a larger one flies the hull,
        which holds where it is let go (pos_hold.h)."""
        x, y, _, r = (self._stick[0] if self._stick is not None
                      and now - self._stick[1] < fake.MANUAL_FRESH_S else (0.0, 0.0, 500.0, 0.0))
        self._yaw_stick = r / 1000.0 * fake.BENCH_YAW_RPS
        if holding:                     # the bench board turns only in the other two modes
            self.yaw = math.remainder(self.yaw + self._yaw_stick * dt, 2 * math.pi)
        want = [x / 1000.0, y / 1000.0]
        if max(map(abs, want)) > fake.STICK_DEADBAND or not (holding and self.flow_fresh()):
            self._gone = [0.0, 0.0]
            # On top of what holds the current off, once a hold has learnt it (srot #255).
            return [stick_speed(v) + (t if holding and self.flow_fresh() else 0.0)
                    for v, t in zip(want, self._trim)]
        for i in (0, 1):
            self._gone[i] -= want[i] / fake.STICK_DEADBAND * NUDGE_MPS * dt
        return self._steer(0, 0.0, 0.2, dt)

    def steered(self) -> bool:
        """Whether a stick demand is in force now."""
        return (self._stick is not None and any(self._stick[0][i] for i in (0, 1, 3))
                and time.monotonic() - self._stick[1] < fake.MANUAL_FRESH_S)

    def _report_hold(self, kind):
        capture, fresh = self._flow[0], self.flow_fresh()
        age, state = self._boot_ms() * 1e-3 - capture * 1e-6, 1 if fresh else 3
        data = [1.0, 1.0, self._anchor, self._anchor, 0.0, kind, state, 0.0, 0.01, age,
                1.0 if fresh else 0.0, capture >> 24, capture % (1 << 24)]
        self._link.mav.debug_float_array_send(self._boot_ms() * 1000, b'PH_REC', 0,
                                              data + [0.0] * (58 - len(data)))
        if kind:
            self._link.mav.debug_vect_send(b'PH_V', capture, self._anchor, 0.0, 0.01)
            self._link.mav.named_value_float_send(self._boot_ms(), b'PH_STAT', kind + 4.0 * state)

    def _steer(self, axis, metres, cap, dt):
        goal = [0.0, 0.0]
        goal[axis] = metres
        want = [0.0, 0.0]
        for i in (0, 1):
            left = goal[i] - self._gone[i]
            ask = HOLD_GAIN * left + self._trim[i]
            want[i] = max(-cap, min(cap, ask))
            # Only near the point: wound up on the way, it carries the hull past the end.
            if want[i] == ask and abs(left) < HOLD_TRIM_M:
                self._trim[i] += HOLD_TRIM * left * dt
        return want

    def _along_curve(self, dt):
        """A leg that turns: the held point runs along the arc from rest to rest, and the
        heading with it (fused_distance.h, runCurve)."""
        metres, turn, gone, v, _ = c = self._curve
        length = abs(metres)
        v = min(self._leg[2], v + CURVE_ACCEL * dt, math.sqrt(2 * CURVE_ACCEL * (length - gone)))
        step = min(v * dt, length - gone)
        ahead = turn * (gone + step / 2) / length - (self.yaw - self._start[1])
        self._gone[0] -= math.copysign(step, metres) * math.cos(ahead)
        self._gone[1] -= math.copysign(step, metres) * math.sin(ahead)
        c[2:] = gone + step, v, turn * v / length
        self.yaw = self._start[1] + turn * c[2] / length
        return self._steer(0, 0.0, self._leg[2], dt)

    def _judge_leg(self, now):
        axis, metres, _ = self._leg
        if metres == 0.0:
            return                                  # a timed hold ends on its clock
        if not self.flow_fresh():
            self._ended()
            self._move = self._leg = self._curve = None
            self._ack(fake.CMD_SROT_MOVE, fake.ACK_FAILED, 0, VELOCITY_LOST, to=self._requester)
            self.mode = fake.MODE_DEPTH_HOLD
            return
        if self._curve is not None:
            left = (math.hypot(*self._gone) if self._curve[2] >= abs(metres) - 1e-6 else math.inf)
        else:
            left = abs(metres - self._gone[axis])
        there = (left <= ARRIVED_M
                 and math.hypot(*self._flow[1:3]) <= ARRIVED_MPS)
        self._settled = (self._settled or now) if there else None
        if there and now - self._settled >= ARRIVED_S:
            self._move = (now, 1.0, False)

    def _advance_move(self):
        running = self._move
        super()._advance_move()
        if running is None or self._move is not None:
            return
        self._ended()
        self._leg = self._timed = self._curve = None
        if self._home_mode and self.mode == fake.MODE_DEPTH_HOLD and self.flow_fresh():
            self.mode = MODE_POS_HOLD

    def _ended(self):
        self._link.mav.named_value_float_send(self._boot_ms(), b'MV_STATE', 0.0)
        ahead, right = self.moved()
        print(f'TRUE {ahead:+.3f} m forward, {right:+.3f} m starboard, '
              f'heading {math.degrees(self.yaw) % 360.0:.1f}', flush=True)
        planned, curve = None, None
        if self._curve is not None:
            metres, turn = curve = self._curve[:2]
            planned = (metres * math.sin(turn) / turn, metres * (1 - math.cos(turn)) / turn)
        elif self._prim == MOVE_DISTANCE:
            planned = (self._leg[1], 0.0) if self._leg[0] == 0 else (0.0, self._leg[1])
        elif self._timed is not None:
            # The chord asked for, from rest, in still water: an arc, or a straight timed leg.
            way_x, way_y = self._timed
            v, side = way_x or way_y, not way_x
            _, h0, h1, _, secs = (self._arc if self._prim == MOVE_ARC
                                  else (None, 0.0, 0.0, None, self._timed_s))
            n, step = 1000, secs / 1000
            way = [(v * (1 - math.exp(-k * step / HULL_LAG_S)), math.radians((h1 - h0) * k / n))
                   for k in range(n)]
            planned = (sum(u * math.cos(h) for u, h in way) * step,
                       sum(u * math.sin(h) for u, h in way) * step)
            if side:
                planned = (-planned[1], planned[0])
        if planned is not None:
            self.truth.leg((ahead, right), planned, math.degrees(self._start[1]), curve)
        elif self._prim == MOVE_HOLD:
            self.truth.hold(math.hypot(ahead, right))

    def pose(self):
        """(right, ahead, heading) now. The loop moves the hull when it comes round, up to
        tens of ms ago: a frame drawn there and stamped now makes a turning lens shake."""
        now, ramp = time.monotonic(), self._ramp
        yaw, since = self.yaw, now - (self._t_step or now)
        if ramp is not None and ramp[0] == 'yaw':
            _, a, b, t0, secs = ramp
            yaw = math.radians(a + (b - a) * min(1.0, max(0.0, now - t0) / secs))
        elif self._curve is not None:
            yaw += self._curve[4] * since
        s, c = math.sin(yaw), math.cos(yaw)
        return (self.pos[0] + (self.vel[0] * s + self.vel[1] * c + self.drift[0]) * since,
                self.pos[1] + (self.vel[0] * c - self.vel[1] * s + self.drift[1]) * since, yaw)

    def moved(self):
        """Truly moved since the last move began, in the body frame it began in."""
        (x, y), h = self._start
        dx, dy = self.pos[0] - x, self.pos[1] - y
        return dx * math.sin(h) + dy * math.cos(h), dx * math.cos(h) - dy * math.sin(h)


CALIBRATION = (Path(__file__).resolve().parents[2]
               / 'src/arati_vision/config/calibration/pi_downward_1280x720.json')


def flow_parameters(pool_m: float) -> dict:
    """What flow_node is told on the vehicle: the calibration and the pool's depth."""
    return {'calibration': CALIBRATION, 'pool_depth_m': pool_m,
            'pool_depth_min_m': pool_m - 0.05, 'pool_depth_max_m': pool_m + 0.05}


class FloorCamera:
    """The downward camera's raw picture of a drawn floor, through its own lens and port.

    Each pixel's ray comes from the shipped calibration and the flat-port model
    the flow node undoes, so the node runs on its vehicle settings. Both ends
    share that model: an error in the lens calibration itself cannot show here.
    """

    def __init__(self, kind='tiles', width=640, height=360, sun=0.0):
        import numpy as np
        from rehearse_props import lens_rays
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'studies'))
        from synthetic_floor import RES_M, make_floor
        self.res = RES_M
        self.floor = make_floor(kind, np.random.default_rng(5)).astype(np.uint8)
        self.right, self.ahead = lens_rays(CALIBRATION, width, height)
        self.light = None
        if sun:
            from moving_light import Waves          # a breeze from port: the waves run to starboard
            self.light = Waves(sun, np.random.default_rng(8), 0.4).loop()

    def picture(self, x, y, height_m, heading):
        """From floor point (x right, y ahead), bow at the top, heading clockwise."""
        import cv2
        s, c = math.sin(heading), math.cos(heading)
        east = x + height_m * (self.ahead * s + self.right * c)
        north = y + height_m * (self.ahead * c - self.right * s)
        img = cv2.remap(self.floor, east / self.res, self.floor.shape[0] / 2 - north / self.res,
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        if self.light is None:
            return img
        now = self.light[int(time.monotonic() * CAMERA_HZ) % len(self.light)]
        on = cv2.remap(now, east * 100, north * 100, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
        # Three tenths of the light is the sky's and does not move.
        return cv2.multiply(img, cv2.addWeighted(on, 0.7, on, 0.0, 0.3 * 128), scale=0.8 / 128)


def lens_place(pos, heading, lens):
    """Where the lens is over the floor (right, ahead): `lens` is metres ahead of and to
    the right of the hull's middle, which `pos` is and which it turns about."""
    s, c = math.sin(heading), math.cos(heading)
    return pos[0] + lens[0] * s + lens[1] * c, pos[1] + lens[0] * c - lens[1] * s


def film(board, pool_m: float, camera, stop, lens=None, props=(), gates=(), see_m=math.inf) -> None:
    """Publish what the downward camera sees until `stop` is set. The lens is where
    `frames.yaml` says unless `lens` puts it elsewhere."""
    import rclpy
    from sensor_msgs.msg import Image
    if lens is None:
        from arati_localization import frames
        lens = (frames.load().downward_cam or (0.0, 0.0))[:2]
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node('rehearsal_floor_camera')
    pub = node.create_publisher(Image, '/arati/vision/downward/image_raw', 1)
    if props or gates:
        import rehearse_props
        threading.Thread(target=rehearse_props.show, daemon=True,
                         args=(board, pool_m, props, gates, lens, lens_place, stop, see_m)).start()
    try:
        due = time.monotonic()
        while not stop.is_set():
            stamp = time.time()
            right, ahead, yaw = board.pose()
            x, y = lens_place((right, ahead), yaw, lens)
            img = camera.picture(4.0 + x, -1.8 + y, max(0.1, pool_m + board.depth_m), yaw)
            msg = Image(height=img.shape[0], width=img.shape[1], encoding='mono8',
                        step=img.shape[1], data=img.tobytes())
            msg.header.stamp.sec = int(stamp)
            msg.header.stamp.nanosec = int(stamp % 1 * 1e9)
            if not rclpy.ok():
                return                              # Ctrl-C took the context first
            pub.publish(msg)
            due = max(due + 1.0 / CAMERA_HZ, time.monotonic())
            stop.wait(max(0.0, due - time.monotonic()))
    finally:
        node.destroy_node()


def self_test() -> int:
    board = RehearsalBoard(14599)
    board.depth_m = 0.0
    m = __import__("types").SimpleNamespace()
    m.command, m.param1, m.param2, m.param3, m.param4, m.param5 = (
        fake.CMD_SROT_MOVE, fake.MOVE_DIVE, 0.2, 0.0, 0.0, 0.0)
    m.get_srcSystem = lambda: 255
    m.get_srcComponent = lambda: 191
    board.armed = True
    board._on_command(m)
    assert board._ramp[0] == 'depth' and abs(board._ramp[4] - 2.0) < 1e-6, board._ramp
    board._ramp = ('depth', 0.0, -0.2, time.monotonic() - 3.0, 2.0)
    board._telemetry()
    assert abs(board.depth_m + 0.2) < 1e-9, board.depth_m
    m.param1, m.param2, m.param4 = fake.MOVE_TURN, 180.0, 0.0
    board._on_command(m)
    assert board._ramp[0] == 'yaw' and abs(board._ramp[2] - 180.0) < 1e-6 and abs(board._ramp[4] - 4.0) < 1e-6
    board.pull_kill()
    board._move = None
    acks = []
    board._ack = lambda c, r, *a, **k: acks.append(r)
    m.param1 = 0                           # MOVE_FORWARD
    board._on_command(m)
    assert acks == [fake.ACK_DENIED] and board.named['KILL'] == 1.0 and board._move is None
    print('ok: dive 0.2 m takes 2.0 s, a relative 180 sweeps 180 in 4.0 s, killed refuses moves')
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', type=int, default=14555)
    ap.add_argument('--depth-rate', type=float, default=DEPTH_RATE_MPS)
    ap.add_argument('--yaw-rate', type=float, default=YAW_RATE_DPS)
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--floor', type=float, metavar='POOL_DEPTH_M',
                    help='draw a floor this deep under a downward camera')
    ap.add_argument('--floor-kind', choices=('tiles', 'grain', 'lane'), default='tiles')
    ap.add_argument('--sun', type=float, default=0.0, metavar='SLOPE',
                    help='sun through waves this steep moving on the floor (0.05 is a breeze)')
    ap.add_argument('--drift', type=float, nargs=2, default=(0.0, 0.0), metavar=('RIGHT', 'AHEAD'),
                    help='a current over the floor, m/s (with --floor)')
    ap.add_argument('--param', action='append', default=[], metavar='NAME=VALUE',
                    help='a board parameter, as on the vehicle, e.g. MOVE_HOLD_XY=2')
    ap.add_argument('--lens', type=float, nargs=2, metavar=('AHEAD', 'RIGHT'),
                    help="the lens's true place from the hull's middle, m (with --floor); "
                         'default: what frames.yaml says')
    ap.add_argument('--prop', nargs=4, action='append', default=[],
                    metavar=('CLASS', 'AHEAD', 'RIGHT', 'SIZE'),
                    help='a square on the floor the downward detector finds, metres from the start')
    ap.add_argument('--gate', nargs=6, action='append', default=[],
                    metavar=('CLASS', 'AHEAD', 'RIGHT', 'WIDTH', 'HEIGHT', 'DEPTH'),
                    help='an upright thing the forward detector finds, its middle DEPTH m down')
    ap.add_argument('--see', type=float, default=math.inf, metavar='M',
                    help='how far the water lets the forward camera see')
    ap.add_argument('--truth', metavar='FILE',
                    help='write where the hull truly went, for tools/pool/bottom_track_score.py')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    rates = {'depth_rate': a.depth_rate, 'yaw_rate': a.yaw_rate,
             'params': {n: float(v) for n, v in (p.split('=', 1) for p in a.param)}}
    if a.floor:
        board = FloorBoard(a.port, drift=tuple(a.drift), truth=a.truth, **rates).start()
        threading.Thread(target=film, args=(board, a.floor, FloorCamera(a.floor_kind, sun=a.sun), threading.Event(), a.lens,
                               *([(n, *map(float, at)) for n, *at in some]
                                 for some in (a.prop, a.gate)), a.see),
                         daemon=True).start()
        print('flow_node: ' + ' '.join(f'-p {k}:={v}' for k, v in
                                       flow_parameters(a.floor).items()), flush=True)
    else:
        board = RehearsalBoard(a.port, **rates).start()
    signal.signal(signal.SIGUSR1, lambda *_: (board.pull_kill(), print('KILL pulled', flush=True)))
    signal.signal(signal.SIGUSR2, lambda *_: (board.reset_kill(), print('KILL reset', flush=True)))
    print(f'rehearsal board on udpin:127.0.0.1:{a.port}; kill switch: kill -USR1 '
          f'{__import__("os").getpid()}', flush=True)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        board.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
