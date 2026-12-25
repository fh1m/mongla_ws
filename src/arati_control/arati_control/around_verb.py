"""`around`: what stands around the hull, as the run remembers it (`around.py`).

Mixed into `Arati`; the map arrives through `around_provider`, injected by the manager.
"""
from __future__ import annotations

import math


class AroundVerb:
    """`around`; mixed into `Arati`."""

    around_provider = None       # () -> (Around.record(), flow_path.Travel), or None

    def around(self, target_class=''):
        """One line for each sure thing: name, metres, side, how well known, how long ago.
        `final_value` is the range of the nearest, m. Fails when nothing is known."""
        with self._command_scope('around'):
            got = self.around_provider() if self.around_provider else None
            if got is None:
                return self._make_result(False, 'around: no path from the downward camera, so nowhere to put '
                                                'anything (flow:=false, or no floor in view)', final_value=math.nan)
            record, here = got
            name, h = str(target_class).strip().lower(), math.radians(here.heading_deg)
            rows = []
            for t in record['things']:
                if t['sure'] and (not name or t['name'] == name):
                    dx, dy = t['x_m'] - here.x_m, t['y_m'] - here.y_m
                    rows.append((math.hypot(dx, dy), math.degrees(math.remainder(math.atan2(dy, dx) - h, 2 * math.pi)), t))
            rows.sort(key=lambda r: r[0])
            lines = [f"{t['name']} {far:.1f} m, {abs(to):.0f} deg {'right' if to >= 0 else 'left'}, "
                     f"+/- {t['sd_m']:.1f} m, seen {t['ago_s']:.0f} s ago" + (f" ({t['mark']})" if t['mark'] else '')
                     for far, to, t in rows]
            maybe = sum(not t['sure'] for t in record['things'])
            tail = f' | {maybe} more not sure yet' if maybe else ''
            for line in lines:
                self.log.info(f'[SEEN ] {line}')
            return self._make_result(bool(rows), 'around: ' + ('; '.join(lines) or 'nothing sure') + tail,
                                     final_value=rows[0][0] if rows else math.nan)
