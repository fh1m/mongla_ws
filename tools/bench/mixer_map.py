#!/usr/bin/env python3
"""Measure what the mixer ACTUALLY does, using the Pico's console as readback.

Why this exists. `srot_fc.py` states plainly that this backend has no output
readback -- "SROT has no RC-channel readback (MANUAL_CONTROL only)" -- and the
SOTA ledger rates the allocation gap BLOCKED on that: the achieved wrench is
computed on the board every tick and, as far as the MAVLink wire is concerned,
transmitted nowhere. Every published anti-windup design in this family needs it.

It is not transmitted nowhere. It is on the OTHER USB device. The board presents
two:

    /dev/ttyUSB0   CH340 (1a86:7523)    the ESP32. MAVLink.
    /dev/ttyACM0   Pico 2 (2e8a:000f)   the RP2350's ESC console, which prints
                                        every motor's commanded and output value
                                        at 2 Hz:

    link=1 armed=0 bidir=1 rpm_mode=0 loop=0 | M1[cmd=0 out=0 rpm=0 pres=0 e=0
    d=0 c=0 n=998] M2[...] ... M8[...]

So the readback exists, on a console nobody connected, in text, at 2 Hz. That is
enough to measure the mixer on a bench with NO THRUSTERS ATTACHED, because a
mixer is a linear map from six axis demands to eight motor commands and none of
that involves force.

What this measures (no thrusters, no water, no load cell):
    * the mixer matrix B, column by column: drive one axis, read eight outputs
    * the effective sign of every motor -- the product of CAL_MDIRn,
      MOT_n_DIRECTION and FRAME_REVERSE, which no display anywhere shows
    * the COMMAND deadband: the demand below which `out` stays 0

What it cannot measure. Force. Thrust per RPM, the physical stiction floor, and
the current signature of a dead thruster all need a motor on the end of the
wire. Do not read a column of this matrix as newtons.

    python3 tools/bench/mixer_map.py --dry          # disarmed: does anything move?
    python3 tools/bench/mixer_map.py --arm          # the real sweep
"""
from __future__ import annotations
import os
os.environ['MAVLINK20'] = '1'   # before pymavlink, or ESC/v2 frames decode as UNKNOWN (fc/_srot_base.py)

import argparse
import json
import re
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

# By-id, not the numbered node. Measured on 2026-09-22: the CH340 re-enumerates
# spontaneously -- it vanished mid-sweep, came back as /dev/ttyUSB1, then as
# /dev/ttyUSB0 again. A tool holding the number loses the board, or later opens
# whatever takes the freed number. These names are stable across re-enumeration,
# which is the same reason `connection_config.py` matches on them.
MAV_GLOB = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'   # ESP32, MAVLink
PICO_GLOB = '/dev/serial/by-id/usb-Raspberry_Pi_Pico_2_*-if00'  # RP2350 console
BAUD = 1000000


def _resolve(pattern: str, what: str) -> str:
    from glob import glob
    hits = sorted(glob(pattern))
    if not hits:
        raise SystemExit(f'no {what} at {pattern} -- is the board plugged in?')
    if len(hits) > 1:
        raise SystemExit(f'{len(hits)} candidates for {what}: {hits}. Refusing '
                         f'to pick one.')
    return hits[0]

AXES = ('fwd', 'lat', 'up', 'yaw')
HOLD_S = 4.0                   # the Pico prints at 2 Hz, so hold for >= 4 lines
SETTLE_S = 1.5                 # let the previous demand wash out before reading
MC_AXIS_MAX, MC_Z_NEUTRAL, MC_Z_MAX = 1000, 500, 1000

_MOTOR = re.compile(
    r'M(\d+)\[cmd=(-?\d+) out=(-?\d+) rpm=(-?\d+) pres=(-?\d+) '
    r'e=(\d+) d=(\d+) c=(\d+) n=(\d+)\]')
_HEAD = re.compile(r'link=(\d+) armed=(\d+) bidir=(\d+) rpm_mode=(\d+) loop=(\d+)')


# Bidirectional DSHOT is two halves, not a signed range around a midpoint.
#
#     48 .. 1047    direction A, magnitude = v - 48
#   1048 .. 2047    direction B, magnitude = v - 1048
#
# Both halves count UPWARD from their own floor, so the two zeros are 48 and
# 1048 -- there is no single neutral. Reading the console as "deviation from
# 1048" makes every direction-A motor look like a large negative number: at a
# 0.02 demand M1 reads 229 and M2 reads 1230, which are magnitudes 181 and 182
# in opposite directions, NOT -819 and +182. Decoded the wrong way the mixer
# comes out asymmetric and the heave row appears to have a 3 % imbalance that
# does not exist. Measured 2026-09-22.
DSHOT_A_MIN, DSHOT_B_MIN, DSHOT_SPAN = 48, 1048, 999

# Vectorized diagnostic decoder; production Board lifetime uses the shared
# mongla_control driver/link. Run this tool from the workspace (source path is
# added below) or with mongla_control installed. Copying this file alone to /tmp
# is no longer a supported board connection workflow. No ROS runtime is needed
# for low-level FC/link imports. The scalar/vector decoder contract is tested.
def dshot_signed(v):
    """Throttle code -> signed magnitude; STOP and both band floors are zero."""
    import numpy as np
    v = np.asarray(v, dtype=float)
    if not np.all(np.isfinite(v) & (v == np.floor(v))
                  & ((v == 0) | ((v >= 48) & (v <= 2047)))):
        raise ValueError('not a DShot stop/throttle code')
    return np.where(v == 0, 0,
                    np.where(v >= DSHOT_B_MIN, v - DSHOT_B_MIN, -(v - DSHOT_A_MIN)))


# ─────────────────────────────────────────────────────── the Pico console ──

class PicoConsole:
    """Reads the RP2350's telemetry lines in a thread. Read-only: this never
    writes to the Pico. It is a debug console on a microcontroller that drives
    DShot, and we have no contract for what it accepts."""

    def __init__(self, port: str | None = None):
        import serial
        self.port = port or _resolve(PICO_GLOB, 'Pico console')
        self.ser = serial.Serial(self.port, BAUD, timeout=1.0)
        self.lines: list[tuple[float, str]] = []
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        buf = b''
        while not self._stop.is_set():
            buf += self.ser.read(256)
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                text = raw.decode('utf8', 'replace').strip()
                if text:
                    self.lines.append((time.time(), text))

    def __enter__(self):
        self._t.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        self._t.join(timeout=2.0)
        self.ser.close()

    def since(self, t0: float) -> list[dict]:
        """Every complete motor report stamped after t0."""
        out = []
        for t, text in list(self.lines):
            if t < t0:
                continue
            motors = _MOTOR.findall(text)
            if len(motors) != 8:
                continue          # a torn line: do not half-read it
            head = _HEAD.search(text)
            out.append({
                't': t,
                'armed': int(head.group(2)) if head else None,
                'cmd': [int(m[1]) for m in motors],
                'out': [int(m[2]) for m in motors],
                'rpm': [int(m[3]) for m in motors],
                'n': [int(m[8]) for m in motors],
                'e': [int(m[5]) for m in motors],
            })
        return out


# ──────────────────────────────────────────────────────────── the board ──

def _unit_to_mc(u: float) -> int:
    return int(round(max(-1.0, min(1.0, u)) * MC_AXIS_MAX))


def _unit_to_mc_z(u: float) -> int:
    return int(round(MC_Z_NEUTRAL + max(-1.0, min(1.0, u)) * MC_Z_NEUTRAL))


class Board:
    """One exclusive serial owner, using the same receive/heartbeat contract as missions."""
    def __init__(self, port: str | None = None):
        from pymavlink import mavutil
        source = Path(__file__).resolve().parents[2] / 'src' / 'mongla_control'
        if source.is_dir():
            sys.path.insert(0, str(source))
        from mongla_control.fc import srot_protocol as sp
        from mongla_control.fc.port_guard import PortGuard
        from mongla_control.fc.srot_fc import SrotFC
        from mongla_control.fc.srot_link import SrotStandaloneLink
        port = port or _resolve(MAV_GLOB, 'SROT MAVLink port')
        self.guard = PortGuard(port)
        self.guard.acquire()
        self.mav = None
        self.link = None
        self.dry_run = False
        try:
            self.mav = mavutil.mavlink_connection(
                port, baud=BAUD, source_system=sp.SOURCE_SYSID,
                source_component=sp.SOURCE_COMPID)
            hb = self.mav.wait_heartbeat(timeout=10)
            if hb is None:
                raise RuntimeError('no vehicle heartbeat')
            hb._mono = time.monotonic()
            self.fc = SrotFC(self.mav)
            self.link = SrotStandaloneLink(self.fc)
            self.link.__enter__()
        except BaseException:
            self.close()
            raise

    def param(self, name: str, timeout: float = 2.0):
        self.link.check()
        return self.fc.get_param(name, timeout=timeout)

    def manual(self, fwd=0.0, lat=0.0, up=0.0, yaw=0.0) -> None:
        self.link.check()
        if self.dry_run and self.fc.armed_state() is not False:
            raise RuntimeError('dry sweep lost confirmed DISARMED state')
        self.fc.manual(fwd, lat, up, yaw)

    def stream(self, seconds: float, **axes) -> None:
        """Hold the raw stick demand at 20 Hz; no host-side expo compensation."""
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.manual(**axes)
            time.sleep(0.05)

    def set_mode(self, mode_int: int) -> bool:
        from mongla_control.fc import srot_protocol as sp
        self.link.check()
        ok, why = self.fc.set_mode(sp.mode_name(mode_int), timeout=3.0)
        if not ok:
            print(f'mode {mode_int} not confirmed: {why}')
        return ok

    def mode(self, timeout: float = 3.0):
        from mongla_control.fc import srot_protocol as sp
        self.link.check()
        return sp.MODE_INTS.get(self.fc.get_mode())

    def arm(self, on: bool) -> bool:
        # DISARM is still attempted when the receive worker has failed. The
        # missing confirmation will remain visible instead of reporting safe.
        ok, why = self.fc.arm() if on else self.fc.disarm()
        if not ok:
            print(f'{"ARM" if on else "DISARM"} UNCONFIRMED: {why}')
        return ok

    def close(self) -> None:
        try:
            if self.link is not None:
                self.link.__exit__(None, None, None)
        finally:
            try:
                if self.mav is not None:
                    self.mav.close()
            finally:
                self.guard.release()


# ───────────────────────────────────────────────────────── the experiment ──

def read_config(b: Board) -> dict:
    """The three places a motor's sign lives, read live rather than assumed."""
    cfg = {'CAL_MDIR': [], 'MOT_DIRECTION': []}
    for i in range(1, 9):
        cfg['CAL_MDIR'].append(b.param(f'CAL_MDIR{i}'))
        cfg['MOT_DIRECTION'].append(b.param(f'MOT_{i}_DIRECTION'))
    for name in ('FRAME_REVERSE', 'MOT_SPIN_MIN', 'PILOT_EXPO'):
        cfg[name] = b.param(name)
    return cfg


def sweep(b: Board, pico: PicoConsole, *, armed: bool,
          levels=(0.3, -0.3)) -> list[dict]:
    """Drive one axis at a time and record what the eight motors were told."""
    rows = []
    for axis in AXES:
        for level in levels:
            b.stream(SETTLE_S, **{axis: 0.0})
            t0 = time.time()
            b.stream(HOLD_S, **{axis: level})
            reports = pico.since(t0 + 0.5)
            rows.append({'axis': axis, 'level': level, 'armed_requested': armed,
                         'reports': reports})
            print(f'  {axis:>4} {level:+.2f}: {len(reports)} reports'
                  + (f'  cmd={reports[-1]["cmd"]}' if reports else '  (none)'),
                  flush=True)
    b.stream(SETTLE_S)
    return rows


def ladder(b: Board, pico: PicoConsole, axis: str = 'fwd') -> list[dict]:
    """Demand ladder on one axis: what does the board DO with the number we send?

    Two rows close on this (both were assumptions):

    G-04  `PILOT_EXPO` is 0.30 and the vision loop divides nothing out, so the
          gain it thinks it has is not the gain it gets. If the echoed curve is
          straight, the parameter does not do what the doc says.
    B-2   the COMMAND deadband -- the demand below which the motor is told
          nothing at all. NOT the physical stiction floor, which needs a motor.
          `VISION_YAW_MIN_PCT` is 5.0 and `MOT_SPIN_MIN` is 0.15; whether a 5 %
          demand survives to the wire is measurable here and was never measured.
    """
    rows = []
    levels = (0.0, 0.02, 0.05, 0.08, 0.10, 0.15, 0.20, 0.30,
              0.45, 0.60, 0.80, 1.00)
    print(f'\nDEMAND LADDER on {axis}:')
    print('        ' + ' '.join(f'M{i + 1}'.rjust(5) for i in range(8)))
    for lv in levels:
        b.stream(SETTLE_S, **{axis: 0.0})
        t0 = time.time()
        b.stream(HOLD_S, **{axis: lv})
        reps = pico.since(t0 + 0.5)
        cmd = [r['cmd'] for r in reps]
        out = [r['out'] for r in reps]
        med = ([sorted(c[i] for c in cmd)[len(cmd) // 2] for i in range(8)]
               if cmd else None)
        medo = ([sorted(c[i] for c in out)[len(out) // 2] for i in range(8)]
                if out else None)
        rows.append({'axis': axis, 'level': lv, 'cmd_median': med,
                     'out_median': medo, 'n_reports': len(reps)})
        # ALL EIGHT. `up` drives M5..M8 and leaves M1..M4 at neutral, so a
        # printout of the first four shows a column of 1048 and hides the
        # entire result -- which is exactly what it did on the first run.
        print(f'  {lv:4.2f}: cmd '
              + (' '.join(f'{v:5d}' for v in med) if med else '(none)'),
              flush=True)
    b.stream(SETTLE_S)
    return rows


MODE_STABILIZE, MODE_DEPTH_HOLD, MODE_AUTO = 0, 2, 23


def verify_mode_refusal(b: Board, pico: PicoConsole) -> dict:
    """With no barometer, DEPTH_HOLD and AUTO must be REFUSED.

    The contract: an unhealthy baro refuses DEPTH_HOLD/AUTO/PATTERN, and since
    `SROT_MOVE` enters AUTO, that means every move verb is denied -- the vehicle
    arms and simply will not move. The Bar30 is not connected on this bench, so
    the refusal is testable directly.

    This is the interlock, not a nicety. If AUTO were accepted with no
    barometer, `depth::update()` would close a loop on a measurement that does
    not exist, and the SURFACE failsafe routes through the same loop.
    """
    out = {}
    for name, want in (('STABILIZE', MODE_STABILIZE), ('DEPTH_HOLD', MODE_DEPTH_HOLD),
                       ('AUTO', MODE_AUTO)):
        b.set_mode(MODE_STABILIZE)
        time.sleep(1.5)
        b.mode()
        b.set_mode(want)
        time.sleep(1.5)
        got = b.mode()
        took = (got == want)
        out[name] = {'requested': want, 'observed': got, 'took': took}
        verdict = 'ACCEPTED' if took else 'refused'
        flag = ''
        if name in ('DEPTH_HOLD', 'AUTO') and took:
            flag = '   ERROR: ACCEPTED WITH NO BAROMETER -- the interlock did not hold'
        if name == 'STABILIZE' and not took:
            flag = '   ERROR: the control mode itself was refused; nothing below is valid'
        print(f'  {name:<11} requested {want:>2} -> observed {got}   {verdict}{flag}',
              flush=True)
    b.set_mode(MODE_STABILIZE)
    time.sleep(1.0)
    return out


def verify_saturation(b: Board, pico: PicoConsole) -> dict:
    """The mixer scales down UNIFORMLY WITHIN EACH GROUP when it saturates, and
    the two groups are independent (`mixer.cpp:44-66`).

    That independence is a deliberate fix with a worked example in their own
    comment: it "used to compute ONE maxabs across all eight thrusters", so a
    saturating forward command scaled down roll and pitch even though the
    vertical motors were nowhere near their limits -- "a hard forward burst
    silently cost a third of the vehicle's roll/pitch authority, in the
    manoeuvre where you want it most."

    THE PREDICTION, written before the run. fwd = 1.0 with lat = 0.5, both
    shaped by PILOT_EXPO (1.000 and 0.3875), against the +-1 matrix:

        M1 = -1.000 + 0.3875 = -0.6125      M3 = +1.000 + 0.3875 = +1.3875
        M2 = -1.000 - 0.3875 = -1.3875      M4 = +1.000 - 0.3875 = +0.6125

    maxabs = 1.3875, so the group scales by 1/1.3875 = 0.7207 and the four
    normalised outputs are 0.4414, 1.0, 1.0, 0.4414 -- which through the thrust
    curve and the floor are about 657, 999, 999, 657 counts.

    FALSIFIER: if adding heave changes the HORIZONTAL numbers, or if adding a
    saturating surge changes the VERTICAL ones, the groups are coupled and their
    fix is not doing what the comment says.
    """
    cases = (('fwd 1.0 alone', {'fwd': 1.0}),
             ('fwd 1.0 + lat 0.5', {'fwd': 1.0, 'lat': 0.5}),
             ('up 0.5 alone', {'up': 0.5}),
             ('fwd 1.0 + lat 0.5 + up 0.5', {'fwd': 1.0, 'lat': 0.5, 'up': 0.5}))
    out = {}
    print('        ' + ' '.join(f'M{i + 1}'.rjust(5) for i in range(8)))
    for label, axes in cases:
        b.stream(SETTLE_S)
        t0 = time.time()
        b.stream(HOLD_S, **axes)
        reps = pico.since(t0 + 0.5)
        if not reps:
            print(f'  {label:<28} (no console reports)')
            continue
        med = [sorted(r['cmd'][i] for r in reps)[len(reps) // 2] for i in range(8)]
        out[label] = med
        print(f'  {label:<28} ' + ' '.join(f'{v:5d}' for v in med), flush=True)
    b.stream(SETTLE_S)
    return out


def summarise(rows: list[dict]) -> None:
    print('\nmeasured mixer -- per-motor `cmd` at each axis demand')
    print(f'{"axis":>5} {"level":>6}  ' + ' '.join(f'M{i}'.rjust(6) for i in range(1, 9)))
    moved = False
    for r in rows:
        if not r['reports']:
            print(f'{r["axis"]:>5} {r["level"]:+6.2f}  (no console reports)')
            continue
        last = r['reports'][-1]['cmd']
        moved = moved or any(v != 0 for v in last)
        print(f'{r["axis"]:>5} {r["level"]:+6.2f}  '
              + ' '.join(str(v).rjust(6) for v in last))
    if not moved:
        print('\nERROR: EVERY motor command stayed 0 for every axis. Either the mode '
              'discards MANUAL_CONTROL (AUTO and SURFACE both do, silently), or '
              'the mixer does not run while disarmed. This is a refusal, not a '
              'measurement: nothing here says what the mixer would do.')


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--arm', action='store_true',
                    help='arm before sweeping (PROPELLERS MUST BE CLEAR)')
    ap.add_argument('--dry', action='store_true',
                    help='disarmed only -- does the mixer preview at all?')
    ap.add_argument('--ladder', metavar='AXIS',
                    help='demand ladder on one axis (implies --arm)')
    ap.add_argument('--verify', action='store_true',
                    help='mode interlocks and group saturation (implies --arm)')
    ap.add_argument('--out', default='mixer_map.json')
    a = ap.parse_args()
    if a.dry and (a.arm or a.ladder or a.verify):
        ap.error('--dry cannot be combined with an armed experiment')
    if a.ladder or a.verify:
        a.arm = True
    if not (a.arm or a.dry):
        ap.error('pass --dry, --arm or --ladder AXIS')

    pico = PicoConsole()
    b = None
    result = {'taken': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')}
    try:
        with pico:
            b = Board()
            time.sleep(2.0)
            if not pico.since(0):
                print(f'ERROR: no motor reports on {pico.port} in 2 s -- is this the '
                      f'Pico console? Refusing to guess.')
                return 2
            if not b.arm(False):
                print('REFUSED: initial DISARM is unconfirmed; no sweep will start')
                return 2
            b.dry_run = True
            result['config'] = read_config(b)
            print('live direction configuration:')
            for k, v in result['config'].items():
                print(f'  {k:<14} {v}')

            if not b.set_mode(0):
                print('REFUSED: STABILIZE was not confirmed; no sweep')
                return 2
            time.sleep(1.0)
            if not (a.ladder or a.verify):
                print('\nDISARMED sweep:')
                result['disarmed'] = sweep(b, pico, armed=False)
                summarise(result['disarmed'])

            if a.arm:
                b.dry_run = False
                print('\nARMING -- propellers must be clear.')
                if not b.arm(True):
                    print('REFUSED: ARM unconfirmed')
                    return 2
                time.sleep(2.0)
                armed_now = pico.since(time.time() - 1.5)
                state = armed_now[-1]['armed'] if armed_now else None
                print(f'  Pico reports armed={state}')
                if state != 1:
                    print('ERROR: the board did not arm. Not sweeping: a sweep that '
                          'reads zeros because arming failed looks exactly like '
                          'a mixer that does nothing.')
                elif a.ladder:
                    result['ladder'] = ladder(b, pico, a.ladder)
                elif a.verify:
                    print('\nMODE INTERLOCKS (no barometer connected):')
                    result['modes'] = verify_mode_refusal(b, pico)
                    print('\nGROUP SATURATION:')
                    result['saturation'] = verify_saturation(b, pico)
                else:
                    print('\nARMED sweep:')
                    result['armed'] = sweep(b, pico, armed=True)
                    summarise(result['armed'])
    finally:
        # Safety rule 1: always have a disarm path. This runs on every exit,
        # including an exception and a Ctrl-C.
        try:
            if b is not None and b.arm(False):
                print('\nDISARM confirmed')
            else:
                print('WARNING: DISARM UNCONFIRMED -- check the kill switch')
        except Exception as exc:
            print(f'WARNING: DISARM FAILED: {exc} -- kill the board power')
        if b is not None:
            b.close()

    Path(a.out).write_text(json.dumps(result, indent=2))
    print(f'wrote {a.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
