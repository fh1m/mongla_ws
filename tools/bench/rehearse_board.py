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
    MONGLA_DECK_MISSIONS=<deck>/missions ros2 launch mongla_manager \\
        bringup.launch.py batighor:=true mav_device:=udpin:127.0.0.1:14555
    ros2 run mongla_planner mission <name> --countdown 0
    kill -USR1 <pid>                                 # the kill-switch shot

    python3 tools/bench/rehearse_board.py --self-test
"""
from __future__ import annotations

import argparse
import math
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/mongla_manager/test'))

import fake_srot_board as fake                                    # noqa: E402
from fake_srot_board import ML                                    # noqa: E402

DEPTH_RATE_MPS = 0.10
YAW_RATE_DPS = 45.0


class RehearsalBoard(fake.FakeSrotBoard):
    def __init__(self, port: int, *, depth_rate=DEPTH_RATE_MPS, yaw_rate=YAW_RATE_DPS):
        super().__init__(port, bench_motion=True)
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
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    board = RehearsalBoard(a.port, depth_rate=a.depth_rate, yaw_rate=a.yaw_rate).start()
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
