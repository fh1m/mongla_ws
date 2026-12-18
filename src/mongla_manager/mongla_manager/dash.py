"""mongla-dash: the vehicle on one terminal screen, for the tmux session.

The manager's own output is everything every node says, the board's
telemetry block every two seconds among it: complete, and unreadable at a
glance. This reads the same graph and draws what an operator looks for:

  top     armed, mode, depth, heading, packs, the link, the mission
  left    the board's six lines, graded; the verb running and the last ones
  bottom  every node's log, newest last, a repeated line counted not reprinted

It also writes the one-line summary tmux's status bar shows
(`~/.cache/mongla/status`), so the bar says ARMED from any window.

Keys: q quit, w warnings only, p pause the log, c clear it.
The raw output stays in the session's `raw` window and in manager.log.
"""
from __future__ import annotations

import curses
import json
import math
import os
import re
import time
from collections import deque
from pathlib import Path

STATUS_FILE = Path.home() / '.cache' / 'mongla' / 'status'
FRESH_S = 2.0
LOG_KEEP = 400
# The board's lines, as the manager names them on /diagnostics ("mongla: <key>").
BOARD_LINES = (('link', 'board_link'), ('leak', 'leak'), ('kill', 'thruster_power'),
               ('baro', 'barometer'), ('heading', 'heading_ref'), ('latch', 'safety_latch'))
LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
RUN_GLYPH = {'done': '+', 'failed': 'x', 'refused': 'x', 'canceled': '-', 'running': '>'}


def num(v, nd=2, unit=''):
    """A number, or `--` when absent: a missing value is never drawn as 0."""
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return '--' + (f' {unit}' if unit else '')
    return f'{v:.{nd}f}' + (f' {unit}' if unit else '')


# A repeat is the same node saying the same thing up to its numbers ("Bar30
# #2023 ... idle" then "#2024"), among its last REPEAT_WINDOW lines: the board
# interleaves four, so only the line before would never match.
REPEAT_WINDOW = 12
_DIGITS = re.compile(r'[-+]?\d+(\.\d+)?')
# The manager's periodic telemetry block (srot_telemetry_period_s): drawn in
# its own box, by its first word, never in the log.
BLOCK = re.compile(r'^\[SROT \] (\S+)')


class LogBook:
    """Every node's log lines, newest last; a repeat moves to the bottom with
    its count and newest text instead of taking another row."""

    def __init__(self, keep: int = LOG_KEEP):
        self.rows: deque = deque(maxlen=keep)

    def add(self, stamp: float, level: int, node: str, text: str) -> None:
        text = ' '.join(text.split())
        key = _DIGITS.sub('#', text)
        for i in range(len(self.rows) - 1, max(-1, len(self.rows) - 1 - REPEAT_WINDOW), -1):
            r = self.rows[i]
            if r[2] == node and _DIGITS.sub('#', r[3]) == key:
                del self.rows[i]
                self.rows.append((stamp, max(r[1], level), node, text, r[4] + 1))
                return
        self.rows.append((stamp, level, node, text, 1))

    def view(self, n: int, warn_only: bool = False) -> list:
        rows = [r for r in self.rows if not warn_only or r[1] >= 30]
        return rows[-n:] if n > 0 else []


def cells(text: str, width: int, cell: int = 22) -> list:
    """A board line of `a | b | c` laid out as rows of fixed-width cells.

    The board joins its readings with ' | '; printed whole, a line runs past half
    the screen and is cut mid-reading. As cells, every reading starts on a column
    and the block reads as a table. A line with no ' | ' stays one row.
    """
    parts = [p.strip() for p in text.split(' | ') if p.strip()]
    if len(parts) < 2:
        return [text[:width]]
    per = max(1, width // cell)
    return [''.join(p[:cell - 1].ljust(cell) for p in parts[i:i + per]).rstrip()
            for i in range(0, len(parts), per)]


def _named(named: dict, key: str):
    """A board channel's value, or None when absent or stale (the manager sends NaN)."""
    v = named.get(key)
    return None if v is None or not math.isfinite(v) else v


def power_rows(named: dict, pack, rail) -> list:
    """The hull and its power, as (label, text, colour pair) rows.

    From the SROT power board over ESP-NOW (HULL_KPA, KILL, the thruster pack) and the
    board itself. Absent renders '--', never 0: a zero hull pressure reads as a vacuum.
    Pairs: 3 good, 4 alarm, 6 absent, 0 plain.
    """
    kpa, dkpa = _named(named, 'HULL_KPA'), _named(named, 'HULL_DKPA')
    hull_c = _named(named, 'HULL_C')
    # The air's temperature beside it: sealed air gains ~0.3 kPa per degree C.
    hull = ('--  (no power-board link)' if kpa is None else
            f"{num(kpa, 1)} kPa" + (f"   {dkpa:+.2f} kPa since sealed" if dkpa is not None
                                    else '   no sealed reference (HULL_REF_KPA)')
            + (f"   air {hull_c:.1f} C" if hull_c is not None else ''))
    leak, kill = _named(named, 'LEAK'), _named(named, 'KILL')
    fault = _named(named, 'KILL_FAULT')
    gaps, gapms = _named(named, 'ESPN_GAPS'), _named(named, 'ESPN_GAPMS')
    curr, wtemp = _named(named, 'CURR'), _named(named, 'WTEMP')
    kill_txt = ('--  (no power-board link)' if kill is None else
                'ENGAGED' if kill >= 0.5 else 'clear') + ('   FAULT' if fault and fault >= 0.5 else '')
    return [
        ('pack', f"{num(pack, 2)} V thrusters   {num(rail, 2)} V electronics   {num(curr, 1)} A",
         6 if pack is None else 0),
        ('hull', hull, 6 if kpa is None else 0),
        ('leak', '--' if leak is None else 'WET' if leak >= 0.5 else 'dry',
         6 if leak is None else 4 if leak >= 0.5 else 3),
        ('kill', kill_txt, 6 if kill is None else 4 if kill >= 0.5 or (fault and fault >= 0.5) else 3),
        ('esp-now', '--' if gaps is None else f"{gaps:.0f} gaps, longest {num(gapms, 0)} ms"
         + ('   (no link now)' if kill is None else ''), 6 if gaps is None or kill is None else 0),
        ('water', f"{num(wtemp, 1)} C", 6 if wtemp is None else 0),
    ]


def health_rows(statuses: dict) -> list:
    """[(label, level 0-3 or None, message)] for the board's six lines."""
    out = []
    for label, key in BOARD_LINES:
        hit = next((v for k, v in statuses.items() if k == key or k.endswith(f': {key}')), None)
        out.append((label, None if hit is None else hit[0], '' if hit is None else hit[1]))
    return out


def status_line(snap: dict, now: float) -> str:
    """The tmux bar's text: what must be read from any window."""
    st = snap.get('state')
    if not st or now - snap.get('state_at', 0) > FRESH_S:
        return 'NO STATE'
    parts = ['ARMED' if st['armed'] else 'disarmed', st['mode'] or 'mode --',
             f"{num(-st['depth_m'] if math.isfinite(st['depth_m']) else None, 2)} m",
             f"{num(st['yaw_deg'], 0)} deg"]
    pack = snap.get('pack')
    if pack is not None:
        parts.append(f'{num(pack, 1)} V')
    doing = snap.get('doing') or {}
    if doing.get('now'):
        parts.append(doing['now']['verb'])
    return '  '.join(parts)


class Dash:
    def __init__(self, node):
        from diagnostic_msgs.msg import DiagnosticArray
        from mongla_interfaces.msg import BoardLink, MonglaState
        from rcl_interfaces.msg import Log
        from sensor_msgs.msg import BatteryState
        from std_msgs.msg import String
        self.node = node
        self.snap: dict = {}
        self.log = LogBook()
        self.health: dict = {}
        self.block: dict = {}
        self.warn_only = self.paused = False
        node.create_subscription(MonglaState, '/mongla/state', self._on_state, 10)
        node.create_subscription(BatteryState, '/mongla/thruster_pack', self._pack, 10)
        node.create_subscription(String, '/mongla/doing', self._on_doing, 10)
        node.create_subscription(String, '/mongla/mission_alive', self._on_mission, 10)
        node.create_subscription(DiagnosticArray, '/diagnostics', self._diag, 10)
        node.create_subscription(BoardLink, '/mongla/board_link', self._link, 10)
        node.create_subscription(Log, '/rosout', self._rosout, 100)

    def _on_state(self, m):
        self.snap['state'] = {'armed': m.armed, 'mode': m.mode, 'depth_m': m.depth_m,
                              'yaw_deg': m.yaw_deg, 'rail': m.battery_voltage}
        self.snap['state_at'] = time.monotonic()

    def _pack(self, m):
        self.snap['pack'] = m.voltage

    def _on_doing(self, m):
        try:
            self.snap['doing'] = json.loads(m.data)
        except ValueError:
            pass

    def _on_mission(self, m):
        self.snap['mission'], self.snap['mission_at'] = m.data, time.monotonic()

    def _diag(self, m):
        for s in m.status:
            lvl = s.level if isinstance(s.level, int) else int.from_bytes(s.level, 'little')
            self.health[s.name] = (lvl, s.message)

    def _link(self, m):
        self.snap['link'] = (m.bytes_per_s, m.host_lost_pct)
        self.snap['named'] = {n.name: n.value for n in m.named}

    def _rosout(self, m):
        if self.paused or m.level < 20:
            return
        b = BLOCK.match(m.msg)
        if b:
            self.block[b.group(1)] = (time.monotonic(), m.msg[8:].strip())
            return
        self.log.add(time.time(), m.level, m.name.split('.')[-1], m.msg)

    # -- drawing ------------------------------------------------------------
    def draw(self, scr) -> None:
        now = time.monotonic()
        h, w = scr.getmaxyx()
        scr.erase()
        C = curses.color_pair
        bold, dim = curses.A_BOLD, curses.A_DIM
        st = self.snap.get('state')
        fresh = st and now - self.snap.get('state_at', 0) <= FRESH_S
        # Banner.
        scr.addnstr(0, 0, ' ' * w, w, C(1))
        scr.addnstr(0, 1, ' MONGLA ', w - 2, C(1) | bold)
        x = 10
        if not fresh or st is None:
            scr.addnstr(0, x, ' NO STATE: is the manager running? ', max(0, w - x - 1), C(4) | bold)
        else:
            armed = ' ARMED ' if st['armed'] else ' disarmed '
            for txt, attr in ((armed, C(4 if st['armed'] else 1) | bold), (f" {st['mode'] or '--'} ", C(1)),
                              (f" depth {num(-st['depth_m'] if math.isfinite(st['depth_m']) else None)} m ", C(1)),
                              (f" hdg {num(st['yaw_deg'], 0)} ", C(1)),
                              (f" pack {num(self.snap.get('pack'), 1)} V ", C(1)),
                              (f" rail {num(st['rail'], 1)} V ", C(1))):
                if x + len(txt) < w:
                    scr.addstr(0, x, txt, attr)
                    x += len(txt) + 1
        link = self.snap.get('link')
        if link:
            txt = f' link {num(link[0] / 1000, 1)} kB/s {num(link[1], 1)}% lost '
            if w - len(txt) - 1 > x:
                scr.addstr(0, w - len(txt) - 1, txt, C(1) | dim)
        # Board lines.
        row = 2
        scr.addnstr(row, 1, 'BOARD', w - 2, C(2) | bold)
        for label, lvl, msg in health_rows(self.health):
            row += 1
            if row >= h - 3:
                break
            glyph, pair = ('●', (3, 5, 4, 4)[lvl]) if lvl is not None else ('○', 6)
            scr.addnstr(row, 1, f'{glyph} {label:<8}', 12, C(pair) | bold)
            scr.addnstr(row, 13, msg or 'not graded yet', max(0, w // 2 - 15), C(6) if lvl is None else 0)
        # The board's own telemetry block, newest of each kind.
        if self.block:
            row += 2
            scr.addnstr(row, 1, 'BOARD SAYS', w - 2, C(2) | bold)
        for kind, (at, text) in sorted(self.block.items()):
            for line in cells(text, max(1, w // 2 - 2)):
                row += 1
                if row >= h - 6:
                    break
                scr.addnstr(row, 1, line, max(0, w // 2 - 2), C(6) | (dim if now - at > 5 else 0))
        # Verbs, right half.
        col, r2 = w // 2 + 1, 2
        alive = self.snap.get('mission') if now - self.snap.get('mission_at', -9) < 2 else None
        scr.addnstr(r2, col, f"MISSION  {alive or 'none running'}", max(0, w - col - 1), C(2) | bold)
        doing = self.snap.get('doing') or {}
        cur = doing.get('now')
        r2 += 1
        if cur:
            ran = doing.get('stamp', 0) - cur.get('since', 0)
            fields = ' '.join(f'{k}={v}' for k, v in (cur.get('fields') or {}).items())
            scr.addnstr(r2, col, f"> {cur['verb']}  {fields}  {ran:.1f} s", max(0, w - col - 1), C(7) | bold)
        else:
            scr.addnstr(r2, col, '  idle', max(0, w - col - 1), dim)
        for r in (doing.get('recent') or [])[:5]:
            r2 += 1
            if r2 >= 9:
                break
            took = r.get('ended', 0) - r.get('since', 0)
            pair = {'done': 3, 'failed': 4, 'refused': 4, 'canceled': 5}.get(r.get('state'), 6)
            scr.addnstr(r2, col, f"{RUN_GLYPH.get(r.get('state'), '?')} {r['verb']:<14}{r.get('state', ''):<9}{took:5.1f} s  {r.get('message', '')}",
                        max(0, w - col - 1), C(pair))
        # Hull and power, right half under the verbs.
        r2 = max(r2, 8) + 2
        if r2 < h - 4:
            scr.addnstr(r2, col, 'HULL AND POWER', max(0, w - col - 1), C(2) | bold)
            for label, text, pair in power_rows(self.snap.get('named') or {}, self.snap.get('pack'),
                                                st['rail'] if st else None):
                r2 += 1
                if r2 >= h - 3:
                    break
                scr.addnstr(r2, col, f'{label:<9}', 9, C(6))
                scr.addnstr(r2, col + 9, text, max(0, w - col - 10), C(pair) | (bold if pair == 4 else 0))
        # Log.
        top = max(10, row + 1, r2 + 1)
        if top >= h - 1:
            return
        title = f"LOG  {'warnings only' if self.warn_only else 'info and up'}{'  PAUSED' if self.paused else ''}   q quit  w warnings  p pause  c clear"
        scr.addnstr(top, 0, '─' * w, w, C(6))
        scr.addnstr(top, 1, f' {title} ', max(0, w - 2), C(2) | bold)
        for i, (stamp, lvl, node, text, n) in enumerate(self.log.view(h - top - 1, self.warn_only)):
            y = top + 1 + i
            pair = 4 if lvl >= 40 else 5 if lvl >= 30 else 0
            head = time.strftime('%H:%M:%S', time.localtime(stamp)) + f' {node[:16]:<16} '
            scr.addnstr(y, 0, head, w, C(6))
            tail = text + (f'  (x{n})' if n > 1 else '')
            scr.addnstr(y, len(head), tail, max(0, w - len(head)), C(pair))

    def write_status(self) -> None:
        try:
            STATUS_FILE.parent.mkdir(parents=True, exist_ok=True)
            tmp = STATUS_FILE.with_suffix('.tmp')
            tmp.write_text(status_line(self.snap, time.monotonic()) + '\n')
            os.replace(tmp, STATUS_FILE)
        except OSError:
            pass

    def keys(self, scr) -> bool:
        k = scr.getch()
        if k in (ord('q'), 27):
            return False
        if k == ord('w'):
            self.warn_only = not self.warn_only
        elif k == ord('p'):
            self.paused = not self.paused
        elif k == ord('c'):
            self.log.rows.clear()
        return True


def _colors() -> None:
    curses.start_color()
    curses.use_default_colors()
    sea, teal, red, amber, grey, glass = 69, 44, 196, 208, 245, 152
    if curses.COLORS < 256:
        sea, teal, red, amber, grey, glass = (curses.COLOR_BLUE, curses.COLOR_CYAN, curses.COLOR_RED,
                                              curses.COLOR_YELLOW, curses.COLOR_WHITE, curses.COLOR_CYAN)
    curses.init_pair(1, curses.COLOR_WHITE, 17 if curses.COLORS >= 256 else curses.COLOR_BLUE)  # banner
    curses.init_pair(2, sea, -1)      # headings
    curses.init_pair(3, teal, -1)     # ok
    curses.init_pair(4, red, -1)      # error, armed
    curses.init_pair(5, amber, -1)    # warning
    curses.init_pair(6, grey, -1)     # quiet
    curses.init_pair(7, glass, -1)    # running


def run(scr, node, rclpy) -> None:
    curses.curs_set(0)
    _colors()
    scr.nodelay(True)
    dash = Dash(node)
    last_status = 0.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if not dash.keys(scr):
            return
        try:
            dash.draw(scr)
        except curses.error:          # a window too small for a line: skip that frame
            pass
        scr.refresh()
        if time.monotonic() - last_status >= 1.0:
            dash.write_status()
            last_status = time.monotonic()


def main(argv=None) -> int:
    import rclpy
    rclpy.init(args=argv)
    node = rclpy.create_node('mongla_dash')
    try:
        curses.wrapper(run, node, rclpy)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
