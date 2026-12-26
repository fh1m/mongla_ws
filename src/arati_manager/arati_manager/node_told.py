"""Where the props should stand, by hand: the course file's places, on the axes of the run's own path.

Someone on the deck drags the props into place on Batighor's map (or runs `course_survey`), and the vehicle knows roughly where
to look before a camera has found anything. Told, never seen: such a place is published beside the map of the run and not on it
(`told` in `/arati/around`), a search turns to it, and the board is given it only for a flight to a thing nobody has seen yet.

The pool's axes start in the middle of the starting zone with bearing 0 towards the gate. So does the hull: its path begins where
it was armed, and the way its bow pointed then is bearing 0, unless `start_at` said otherwise.
"""
from __future__ import annotations

import math
import os
import time

from arati_control import line
from arati_control.flow_path import heading_at
from std_msgs.msg import String

COURSE_TOPIC = '/arati/course'      # what a mission names with `use_course`, latched
BY_HAND_SD_M = 1.5                  # a prop put on a map from the deck, by eye
AT_IT_M = 0.3                       # the hull is at a point of a way
DRIFT_M = 2.0                       # further off than this it is another thing of that name, or the tape was wrong
MEASURED_SD_M = 0.3                 # taped, and the hull a hand's width off the middle of the zone


class ToldMixin:
    def _setup_told(self, latched) -> None:
        self._course_file, self._course_props, self._course_ways, self._told_bearing = ('', None), [], {}, None      # bearing 0 of the pool, rad on the board's compass
        self._course_named = str(self.get_parameter('course').value or '').strip()
        self.create_subscription(String, COURSE_TOPIC, lambda m: setattr(self, '_course_named', m.data.strip()), latched)
        self.create_timer(1.0, self._read_course, callback_group=self.timer_group)

    def _read_course(self) -> None:
        """The file again when it was written since: a prop dragged on the map is known within a second."""
        name = self._course_named
        if not name:
            return
        source, when = self._course_file
        try:
            if source and self._course_read == name and os.stat(source).st_mtime == when:
                return
            from arati_localization.course_map import load_course
            course = load_course(name)
            self._course_file, self._course_read = (course.source, os.stat(course.source).st_mtime), name
            self._course_ways = {**course.ways, **({'drawn': course.path} if course.path else {})}
            self._course_props = [((p.detect_class or p.name).strip().lower(), float(p.x_m), float(p.y_m),
                                   MEASURED_SD_M if p.measured else BY_HAND_SD_M) for p in course.props.values() if p.has_position]
        except Exception as exc:                # noqa: BLE001 -- a file being edited by hand, once a second
            if str(exc) != self.__dict__.get('_course_why'):
                self._course_why = str(exc)
                self.get_logger().warning(f'[TOLD ] the course {name} cannot be read: {exc}')
            return
        self._course_why = None
        self.get_logger().info(f'[TOLD ] {name}: ' + (', '.join(f'{n} {x:.1f} m ahead, {y:+.1f} right' for n, x, y, _ in self._course_props)
                                                    or 'no prop has a place'))

    def _way_from_here(self, name: str) -> tuple:
        """`(points from the hull, what it is)` of a way drawn on the pool's map. Raises ValueError when it cannot be had.

        The first point is left out when the hull is there already. A finger draws hundreds; those that make the shape are sent."""
        self._read_course()
        ways, key = self._course_ways, str(name).strip().lower()
        if key not in ways:
            raise ValueError(f'no way {name!r} on the map of {self._course_named or "any course (none is set)"}'
                             + (f'; it has {", ".join(sorted(ways))}' if ways else ', and nothing is drawn there'))
        path, yaw = getattr(self, '_flow_path', None), heading_at(self._yaw_history, time.time())
        if path is None or yaw is None or self._travel_now() is None:
            raise ValueError('where the hull is now is not known yet: no speed from the downward camera, or no heading')
        north, dx, dy = self._pool_lies(path.run, yaw, self._around_map(path).things)
        held = self._held_yaw()
        bow = math.radians(held) if math.isfinite(held) else yaw            # the board starts from the way it holds, and the bow swings on it
        c, s = math.cos(north), math.sin(north)
        on_path = [line.Point(c * x - s * y + dx, s * x + c * y + dy) for x, y in ways[key]]
        points = line.from_here(on_path, path.x, path.y, bow)
        while len(points) > 1 and math.hypot(points[0].ahead, points[0].right) < AT_IT_M:
            points = points[1:]
        points, off = line.thinned(points)
        far = math.hypot(points[0].ahead, points[0].right)
        return points, f'{key!r} of {self._course_named}, its first point {far:.1f} m from here, drawn within {100 * off:.0f} cm'

    def _told_things(self, run, yaw, seen=()) -> list:
        """`(name, x, y, sd)` on the path's axes; [] while the hull's start is not known. `yaw`: the bow now, rad."""
        lies = self._pool_lies(run, yaw, seen)
        if lies is None:
            return []
        north, dx, dy = lies
        c, s = math.cos(north), math.sin(north)
        return [(n, c * x - s * y + dx, s * x + c * y + dy, sd) for n, x, y, sd in self._course_props]

    def _pool_lies(self, run, yaw, seen=()):
        """`(north, x, y)`: how the pool lies on the path's axes, the way bearing 0 points and where the start zone's middle is.

        `seen`: the map's things. The path drifts by a hand's width every ten metres, so the pool is laid where the MEASURED prop
        seen last was found, when that is within `DRIFT_M` of where it was told."""
        begun = self.__dict__.get('_told_run')
        if begun is None or begun[0] != run:
            if yaw is None:
                return None
            begun = self._told_run = (run, yaw)
        north = self._told_bearing if self._told_bearing is not None else begun[1]
        c, s = math.cos(north), math.sin(north)
        taped = {n: (c * x - s * y, s * x + c * y) for n, x, y, sd in self._course_props if sd <= MEASURED_SD_M}
        off = [(k.last_t, k.x - taped[k.name][0], k.y - taped[k.name][1]) for k in seen if k.sure and k.name in taped]
        off = [o for o in off if math.hypot(*o[1:]) <= DRIFT_M]
        _, dx, dy = max(off, default=(0.0, 0.0, 0.0))
        return north, dx, dy
