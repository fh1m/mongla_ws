#!/usr/bin/env python3
"""GATE 0 from the mission host: map outputs to ESCs, identify each thruster, learn its sign.

Both halves of this procedure have been implemented on the board the whole
time and reachable only from Bondor, which is not where the operator is
standing when the hull is in the water.

  briefing   read the three values that decide what a detect run does. They
             live in three places and NOTHING displays their product.
  test       spin ONE thruster so a human can say which one moved. This is
             how the physical numbering is established, and it is a
             prerequisite for believing anything `detect` reports.
  detect     pulse all eight and CORRECT each sign from the gyro response.
  axes       in MANUAL (no hold loops), drive one axis at a time, each sign,
             and read the signed RPM of every output: the mixer's columns for
             the outputs that have a thruster, measured through the board.
  map        spin every output in turn and read which ESC answered, from the
             RPM telemetry, and how long it took to stop. This is the output
             -> ESC half of the map firmware #82 asks for; which thruster
             turned, and which way, is still the human's half.

Order matters and the tool does not enforce it, because enforcing it would
mean tracking state we cannot verify. `detect` writes signs derived from an
assumed motor->position map; if `test` has not confirmed that map, `detect`
produces a self-consistent calibration for a vehicle wired differently from
the one the mixer believes in.

`detect` NEEDS WATER and a hull free to rotate. In air the gyro response is
below the 0.05 rad/s gate: the run reports FAIL and writes nothing on fw rev 6
and later -- before that it reset every thruster to +1 and reported SUCCESS,
which is why the firmware revision is checked here rather than assumed.
"""
from __future__ import annotations

import argparse
import json
import os
os.environ['MAVLINK20'] = '1'   # before pymavlink, or ESC/v2 frames decode as UNKNOWN (fc/_srot_base.py)
import sys
import threading
import time

WS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                  'src', 'mongla_control')
if WS not in sys.path:
    sys.path.insert(0, WS)

from pymavlink import mavutil                                   # noqa: E402

from mongla_control.fc import srot_protocol as sp               # noqa: E402
from mongla_control.fc.port_guard import PortGuard              # noqa: E402
from mongla_control.fc._srot_base import _rx_age                # noqa: E402
from mongla_control.fc.srot_fc import SrotFC                    # noqa: E402
from mongla_control.fc.srot_link import SrotStandaloneLink      # noqa: E402


# A stopped Bluejay reports 0; a spinning one at 15 % is in the thousands. A
# few hundred rpm separates them with room on both sides, and catches the wash
# from a neighbour, which is why a second channel above it is reported.
TURNING_RPM = 300
# DShot 0 after the last keep-alive window (600..3000 ms, we ask 1 s) plus the
# rotor's coast. Above this a thruster is reported as slow to stop.
SETTLE_LIMIT_S = 1.5


def answered(rows, floor=TURNING_RPM):
    """{channel (1-based): peak rpm} for every channel that turned in `rows`.

    `rows` is [(t, rpm tuple or None)]; a None row is a telemetry gap and
    proves nothing either way.
    """
    out = {}
    for _, rpm in rows:
        for i, r in enumerate(rpm or ()):
            if r is not None and r >= floor:
                out[i + 1] = max(out.get(i + 1, 0), int(r))
    return out


def settle_s(rows, t_end, channel, floor=TURNING_RPM):
    """Seconds from `t_end` (last keep-alive) until `channel` reads below
    `floor`, or None if it never did within `rows`."""
    for t, rpm in rows:
        if t < t_end or not rpm or len(rpm) < channel:
            continue
        r = rpm[channel - 1]
        if r is not None and r < floor:
            return t - t_end
    return None


def heard_after(rows, t_end, channel):
    """True when `channel` reported at all after `t_end`."""
    return any(t >= t_end and len(rpm or ()) >= channel and rpm[channel - 1] is not None
               for t, rpm in rows)


def verdict(output, turned, settle, heard_stop=True):
    """One line on one output: 'ok' or what is wrong with it."""
    if not turned:
        return f'no ESC answered output {output} (unpowered, unplugged or no telemetry)'
    if output not in turned:
        return f'output {output}: channel(s) {sorted(turned)} turned instead (crossed cable?)'
    others = sorted(c for c in turned if c != output)
    if others:
        return f'output {output}: channel(s) {others} also turned (wash, or a shared signal)'
    if settle is None and not heard_stop:
        return f'output {output} stop UNKNOWN: no telemetry after the last command'
    if settle is None:
        return f'output {output} did not stop within the record'
    if settle > SETTLE_LIMIT_S:
        return f'output {output} slow to stop: {settle:.2f} s'
    return 'ok'


class RpmSampler:
    """Each ESC telemetry block once, at the time it ARRIVED.

    pymavlink keeps the last block for ever, so reading it on a timer repeated
    one value as fresh evidence: a block that stopped arriving still read "turning"
    and was credited to the next output, and a held zero read as a stop nobody
    measured (GitHub #707). A block heard before this sampler was made, or already
    read, gives nothing; a channel not in the block is None.
    """
    BLOCKS = (('ESC_TELEMETRY_1_TO_4', 0), ('ESC_TELEMETRY_5_TO_8', 4))

    def __init__(self, fc):
        self.fc, self.t0 = fc, time.monotonic()
        self._seen = {}

    def new(self, name):
        """(seconds since the start, message) for a block not read before, or None."""
        block = self.fc._cache(name)
        if block is None or block is self._seen.get(name):
            return None
        self._seen[name] = block
        t = time.monotonic() - self.t0 - _rx_age(block)
        return None if t < 0.0 else (t, block)

    def rows(self):
        out = []
        for name, first in self.BLOCKS:
            got = self.new(name)
            rpm = list(getattr(got[1], 'rpm', None) or ()) if got else []
            if rpm:
                row = [None] * 8
                row[first:first + len(rpm)] = rpm
                out.append((got[0], tuple(row[:8])))
        return out

    def signed_rows(self):
        """ESC_STATUS (sign from the commanded direction) when the board sends it,
        else the ESC_TELEMETRY magnitude."""
        blocks = self.fc.esc_status_blocks()
        if not blocks:
            return self.rows()
        out = []
        for first, (rpm, heard) in sorted(blocks.items()):
            if heard == self._seen.get(first):
                continue
            self._seen[first] = heard
            if heard >= self.t0:
                row = [None] * 8
                row[first:first + 4] = rpm
                out.append((heard - self.t0, tuple(row)))
        return out


def _await_kill_state(fc, timeout_s=3.0):
    """The kill state is a telemetry value: asked before the first one arrives
    it reads UNKNOWN and arming is refused for the wrong reason."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and fc.telemetry().kill_switch is None:
        time.sleep(0.1)


def map_outputs(fc, outputs, throttle, seconds, aborted, after_s=2.0):
    """Spin each output, sampling RPM at 20 Hz throughout. One record each."""
    _await_kill_state(fc)
    records = []
    for n in outputs:
        ok, why = fc.set_mode('MANUAL')
        if ok:
            ok, why = fc.arm()
        if not ok:
            records.append({'output': n, 'ran': False, 'why': why})
            print(f'output {n}: not run -- {why}')
            break
        rows, stop, sampler = [], threading.Event(), RpmSampler(fc)
        t0 = sampler.t0

        def sample():
            while not stop.is_set():
                rows.extend(sampler.rows())
                stop.wait(0.05)
        th = threading.Thread(target=sample, daemon=True)
        th.start()
        print(f'output {n} at {throttle:.0f}% for {seconds:.1f}s -- WATCH WHICH ONE TURNS')
        ok, why = fc.motor_test(n, throttle, seconds=seconds, abort_fn=aborted)
        t_end = time.monotonic() - t0
        time.sleep(after_s)
        stop.set()
        th.join(1.0)
        turned = answered(rows)
        settle = settle_s(rows, t_end, n) if n in turned else None
        line = verdict(n, turned, settle, heard_stop=heard_after(rows, t_end, n))
        records.append({'output': n, 'ran': True, 'test_ok': ok, 'why': why,
                        'turned': turned, 'settle_s': settle, 'verdict': line})
        print(f'  {line}; peak {turned}; test: {why}')
        if not ok or aborted():
            break
        time.sleep(1.0)
    return records


def axis_legs(level):
    """(axis, signed demand) for both signs of the four MANUAL_CONTROL axes."""
    return [(a, s * level) for a in ('fwd', 'lat', 'up', 'yaw') for s in (1, -1)]


def held_level(rows, hold_s):
    """Per channel, the median rpm over the second half of a `hold_s` leg.

    The first half is the spin-up; the median ignores one bad frame. A channel
    never heard in that half is None, not 0.
    """
    half = [rpm for t, rpm in rows if t >= hold_s / 2 and rpm]
    out = []
    for i in range(8):
        vals = sorted(r[i] for r in half if len(r) > i and r[i] is not None)
        out.append(vals[len(vals) // 2] if vals else None)
    return out


def axis_probe(fc, level, seconds, aborted):
    """One MANUAL leg per axis and sign. Returns [(axis, demand, levels)]."""
    _await_kill_state(fc)
    out = []
    for axis, demand in axis_legs(level):
        ok, why = fc.set_mode('MANUAL')
        if ok:
            ok, why = fc.arm()
        if not ok:
            print(f'{axis} {demand:+.2f}: not run -- {why}')
            break
        cmd = dict(fwd=0.0, lat=0.0, up=0.0, yaw=0.0)
        cmd[axis] = demand
        rows, sampler = [], RpmSampler(fc)
        t0 = sampler.t0
        try:
            while time.monotonic() - t0 < seconds and not aborted():
                fc.manual(**cmd)
                rows.extend(sampler.signed_rows())
                time.sleep(0.05)
        finally:
            for _ in range(5):
                fc.manual(0.0, 0.0, 0.0, 0.0)
                time.sleep(0.05)
            dok, dwhy = fc.disarm()
        lv = held_level(rows, seconds)
        out.append((axis, demand, lv))
        cells = ' '.join('    --' if v is None else f'{v:6d}' for v in lv)
        print(f'{axis:3} {demand:+.2f}  {cells}   {"" if dok else "DISARM: " + dwhy}')
        if not dok or aborted():
            break
        time.sleep(1.0)
    return out


def _connect(dev):
    guard = PortGuard(dev)
    guard.acquire()          # a second opener reboots the board mid-procedure
    conn = None
    try:
        conn = mavutil.mavlink_connection(dev, baud=115200,
                                          source_system=sp.SOURCE_SYSID,
                                          source_component=sp.SOURCE_COMPID)
        hb = conn.wait_heartbeat(timeout=10)
        if hb is None:
            raise SystemExit(f'no heartbeat on {dev}')
        hb._mono = time.monotonic()
        return guard, conn, SrotFC(conn, log=None)
    except BaseException:
        if conn is not None:
            conn.close()
        guard.release()
        raise



def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('action', choices=('briefing', 'test', 'detect', 'map', 'axes'))
    ap.add_argument('--dev', default='/dev/ttyUSB0')
    ap.add_argument('--motor', type=int, default=1, help='test: 1..8')
    ap.add_argument('--throttle', type=float, default=15.0, help='test: -100..100')
    ap.add_argument('--seconds', type=float, default=2.0, help='test: duration')
    ap.add_argument('--outputs', default='1,2,3,4,5,6,7,8',
                    help='map: comma-separated outputs, in order')
    ap.add_argument('--out', help='map: write the records here as JSON')
    ap.add_argument('--yes', action='store_true',
                    help='detect: supply the confirmation token')
    A = ap.parse_args()

    guard, conn, fc = _connect(A.dev)
    try:
        with SrotStandaloneLink(fc) as link:
            def aborted():
                try:
                    link.check()
                except RuntimeError:
                    return True
                return False

            if A.action == 'briefing':
                print(fc.motor_detect_briefing())
                return 0

            if A.action == 'axes':
                print('axis demand ' + ' '.join(f'    o{i}' for i in range(1, 9)))
                res = axis_probe(fc, A.throttle / 100.0, A.seconds, aborted)
                if A.out:
                    with open(A.out, 'w') as fh:
                        json.dump({'level': A.throttle / 100.0, 'seconds': A.seconds,
                                   'legs': res}, fh, indent=2)
                return 0 if len(res) == 8 else 1

            if A.action == 'map':
                outs = [int(x) for x in A.outputs.split(',') if x.strip()]
                recs = map_outputs(fc, outs, A.throttle, A.seconds, aborted)
                if A.out:
                    with open(A.out, 'w') as fh:
                        json.dump({'throttle': A.throttle, 'seconds': A.seconds,
                                   'records': recs}, fh, indent=2)
                bad = [r for r in recs if not r.get('ran') or r.get('verdict') != 'ok']
                return 1 if bad or len(recs) < len(outs) else 0

            rev = fc.read_behaviour_rev()
            if A.action == 'detect' and (rev is None or rev < 15):
                print(f'REFUSED: firmware behaviour rev {rev} -- MOTOR_DETECT '
                      f'requires rev 15 correlated start/result/validity evidence')
                return 2

            if not fc.is_armed():
                print('not armed. Both actions drive thrusters and the board '
                      'refuses them disarmed -- arm from Bondor or `mongla arm`, '
                      'with the hull restrained or the props off.')
                return 2

            if A.action == 'test':
                print(f'motor {A.motor} at {A.throttle:.0f}% for {A.seconds:.1f}s '
                      f'-- WATCH WHICH ONE TURNS')
                ok, why = fc.motor_test(A.motor, A.throttle, seconds=A.seconds,
                                         abort_fn=aborted)
            else:
                # No token on the command line by default: `--yes` is the operator
                # saying it after having been shown the briefing, and without it the
                # driver returns the briefing rather than running.
                ok, why = fc.motor_detect(sp.MOTOR_DETECT_TOKEN if A.yes else None,
                                          abort_fn=aborted)
            print(why)
            return 0 if ok else 1
    finally:
        conn.close()
        guard.release()


if __name__ == '__main__':
    raise SystemExit(main())
