"""`travel`: how far the hull has gone and how fast it is going.

Read off the downward camera's own path (`flow_path.py`), with the board's
model speed beside it. Nothing moves and it works disarmed, so a hull pushed
along a tape by hand checks the distance measurement before any water.

Mixed into `Arati`; the reading arrives through `travel_provider`, injected by
the manager, so this package stays rclpy-free.
"""
from __future__ import annotations

import math


class TravelVerb:
    """`travel`; mixed into `Arati`."""

    travel_provider = None       # () -> flow_path.Travel, or None with no manager path
    _travel_mark = None

    def travel(self, phase='read'):
        """`mark` starts a leg here; `read` says what was driven since the mark.

        With no mark, or one from before the last arm or disarm, `read` counts
        from that arm or disarm. `final_value` is the straight-line distance, m.
        Fails when the camera gives no speed now: the number would be old.
        """
        with self._command_scope('travel'):
            if phase not in ('read', 'mark'):
                return self._make_result(False, f"travel: phase is read or mark, not '{phase}'",
                                         final_value=math.nan)
            now = self.travel_provider() if self.travel_provider else None
            if now is None or not now.samples:
                return self._make_result(
                    False, 'travel: no speed from the downward camera yet (flow:=false, no '
                           'floor in view, or no heading from the board)', final_value=math.nan)
            if phase == 'mark':
                self._travel_mark = now
                return self._make_result(now.measuring, 'travel: marked here'
                                         + self._quiet(now), final_value=0.0)
            mark = self._travel_mark
            marked = mark is not None and mark.run == now.run
            leg = now.since(mark if marked else now.origin())
            board = ('' if not math.isfinite(now.board_vx_mps) else
                     f', board model {now.board_vx_mps:+.2f} / {now.board_vy_mps:+.2f} '
                     f'(sigma {now.board_sigma_mps:.2f})')
            speed = (f'{now.vx_mps:+.2f} / {now.vy_mps:+.2f} m/s forward / right'
                     if now.measuring else 'unknown')
            line = (f'{leg} since the {"mark" if marked else "last arm or disarm"} | '
                    f'camera speed {speed}{board}{self._quiet(now)}')
            self.log.info(f'[DIST ] {line}')
            return self._make_result(now.measuring, f'travel: {line}', final_value=leg.distance_m)

    @staticmethod
    def _quiet(now) -> str:
        return '' if now.measuring else f' | NOT MEASURING: no speed for {now.age_s:.1f} s'
