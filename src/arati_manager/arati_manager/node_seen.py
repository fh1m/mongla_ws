"""What the cameras see, told to the board and put on the map of the run: every thing found, as a place.

Mixed into `AUVManagerNode`. The board keeps the places and closes the loop on them (firmware
`control/target_track.h`); `go_to_seen` is the move. What a sighting is made of is `arati_control.seen`.
"""
from __future__ import annotations

import json
import math
import time

from std_msgs.msg import String

from arati_control import seen
from arati_control.around import Around, Sight
from arati_control.flow_path import heading_at
from arati_control.motion_vision.control import EDGE_MARGIN
from arati_vision.box_place import box_bearing, box_place, cut_off, lying, place_below, round_below, whole_height
from arati_vision.optics import rectifier_for
from arati_vision.stamps import capture_monotonic
from arati_vision.target_geometry import height_for, lies_under, mouth_for, width_for


FLOOR_KEPT_S = 60.0                 # 24 m at the speed a mission swims, 9 cm of SAUVC's slope at the worst
FLOOR_HEIGHT_MAX_AGE_S = 1.0        # a hull at a held depth over a flat floor: it changes slowly
# A thing seen from above: its middle in the picture, the lean taken out, and its top, which is
# nearer than the floor by an amount nobody measured, so the error grows away from the middle.
BELOW_SD_M, BELOW_SD_SHARE = 0.03, 0.15
SOON = 10               # tries of 0.05 s
AGREE_M = 0.6           # the map and the board may differ by this, and by twice what both doubt
FAR_M = 18.0            # nothing is found from further (measured-bars 175). A flare read past 12 m stood 1.1 m off as a rule, a stub of a box
                        # at the bow, and a size read so wrong is no place
FILLS = 0.9             # of the picture's height: a pole's box as tall as this is a flare 0.7 m off, long known by then, or as often a lane line on the
                        # floor and up the wall (655 of 1795, simulated): it makes no place
HULL_M, OFTEN = 0.4, 0.5         # what is nearer to the hull's middle than its bow is no thing; and to be gone to it was seen half as often as the best
EYES_S = 0.3            # a range of two eyes is of a picture this near in time: they range ten a second, and the hull swims 0.12 m in it
EYES_PX = 40.0          # and of a box whose middle was this near, or half its width
LIKELY = 0.2            # of the pictures the most seen one of its name is in


def _shape(name) -> tuple:
    """`(pole_m, half_m)` of `around.Sight`: how tall a thin pole of this name is, and how far a gate's posts stand from its middle."""
    wide, tall = width_for(name), height_for(name)
    return (tall if tall > 5.0 * wide else 0.0), (0.5 * wide if min(wide, tall) >= 1.0 else 0.0)


def both(size, eyes) -> tuple:
    """One `(range, sigma)` of what a box's size says and what two eyes say; either may be None. Where they agree they are weighed; where
    they do not it is the eyes: a flare cut short or grown by its glare was more than a quarter wrong by its size in 32 of 100 and by two
    eyes in 2 (arati_sim `tools/score_stereo.py`)."""
    if eyes is None or size is None:
        return eyes or size or (None, None)
    (a, sa), (b, sb) = size, eyes
    if abs(a - b) > 2.0 * math.hypot(sa, sb):
        return eyes
    wa, wb = sa ** -2, sb ** -2
    return (wa * a + wb * b) / (wa + wb), (wa + wb) ** -0.5


class SeenMixin:
    """Looks ahead: `forward` (and the stereo pair, when it publishes a range). Looks down: `downward`."""

    def _on_floor_height(self, msg) -> None:
        now, down = time.monotonic(), -float((self.fc.get_attitude() or {}).get('depth', math.nan))
        self._floor_height = (now, float(msg.range))
        if math.isfinite(down):
            self._floor_depth = (now, float(msg.range) + down)

    def _on_two_eyes(self, msg) -> None:
        """The boxes the forward pair could range (`stereo_node`), kept for the pictures around theirs."""
        (taken, unstamped), kept = capture_monotonic(msg.header), []
        if unstamped:
            return                              # of which picture it is cannot be told
        for d in msg.detections:
            c, r = getattr(d.bbox.center, 'position', d.bbox.center), d.results[0]
            far, sd = float(r.pose.pose.position.z), math.sqrt(max(0.0, float(r.pose.covariance[14])))
            if math.isfinite(far) and far > 0.0 and math.isfinite(sd) and sd > 0.0:
                kept.append((str(r.hypothesis.class_id), float(c.x), float(c.y), far, sd))
        self._two_eyes = taken, kept

    def _by_two_eyes(self, box, taken):
        """`(range, sigma)` of this box by the forward pair, or None. Not of a gate: its box is all water, and what stands behind it was
        taken for it in 1 of 7 (`stereo_range`)."""
        when, kept = getattr(self, '_two_eyes', (-math.inf, ()))
        if abs(taken - when) > EYES_S or _shape(box[0])[1] > 0.0:
            return None
        near = [(math.hypot(k[1] - box[1], k[2] - box[2]), k) for k in kept if k[0] == str(box[0])]
        off, k = min(near, default=(math.inf, None))
        return k[3:] if off <= max(EYES_PX, 0.5 * float(box[3])) else None

    def _height_now(self) -> float:
        """Metres from the lens to the floor, or NaN: read off the tiles this second, else the floor's depth as it was last read,
        less the hull's own. A mat has no tiles, and the ball was dropped by what the camera ahead had said (simulated, 2026-12-25)."""
        now, (when, height) = time.monotonic(), getattr(self, '_floor_height', (-math.inf, math.nan))
        if now - when <= FLOOR_HEIGHT_MAX_AGE_S:
            return height
        when, floor = getattr(self, '_floor_depth', (-math.inf, math.nan))
        return floor + float((self.fc.get_attitude() or {}).get('depth', math.nan)) if now - when <= FLOOR_KEPT_S else math.nan

    def _seen_tick(self) -> None:
        for cam in str(self.get_parameter('vision_uplink_camera').value).split(','):
            if cam.strip():
                self._say_seen(cam.strip(), self._tell_seen(cam.strip()))

    def _say_seen(self, cam: str, why) -> None:
        """'' = telling. Said when it changes, so that a mission's log shows a link that stopped."""
        said = self.__dict__.setdefault('_seen_why', {})
        if why is None or said.get(cam) == why:
            return
        said[cam] = why
        self.get_logger().info(f'[SEEN ] not telling the board what {cam} sees: {why}' if why else
                               f'[SEEN ] telling the board where the things {cam} sees stand')

    def _tell_seen(self, cam: str):
        """Puts the new picture's finds on the map (`around.py`) and tells the board of them.
        Why it cannot tell it, '' when it did, None for no news."""
        state = self._vision_state_for(cam, preflight=False)
        picture = state.newest() if state is not None else None
        stamps = self.__dict__.setdefault('_seen_stamps', {})
        if picture is None or picture[0] == stamps.get(cam):
            return None
        taken, boxes = picture
        stamps[cam] = taken
        board_s = self._board_time(time.monotonic() - taken)
        optics = self._seen_optics(cam, state)
        if optics is None:
            return 'no calibration (CameraInfo.k)'
        wide, tall = state.image_size()
        # From above a round thing of a known size is placed by any edge of it.
        whole = [b for b in boxes if (cam == 'downward' and mouth_for(b[0]) > 0.0) or not cut_off(b[1], b[3], wide, EDGE_MARGIN)]
        make = self._from_above if cam == 'downward' else self._from_behind
        made = {id(b): make(cam, optics, self.arati.seen.number(b[0]), b) for b in whole}
        # A gate 1.5 m ahead runs out of the picture on every side: it is not missing.
        partly = {b[0] for b in boxes if id(b) not in made or not whole_height(b[2], b[4], float(tall))}
        made.update(self._remember(cam, state, taken, optics, wide, tall, [(b, made[id(b)]) for b in whole
                                                                     if not isinstance(made[id(b)], str)], partly))
        if not self.fc.keeps_what_is_seen():
            return 'this board does not keep it (revision 27 does)'
        if board_s is None:
            return 'the clocks of the board and this computer are not matched yet'
        for box in self.arati.seen.choose([b for b in whole if id(b) not in self._unlikely], taken):
            sighting = made[id(box)]
            if isinstance(sighting, str):
                return sighting
            self.fc.send_seen(sighting, board_s)
        return ''

    # ---- the map of the run (`arati_control/around.py`)

    def _remember(self, cam, state, taken, optics, wide, tall, found, partly) -> dict:
        """One picture onto the map, laid out from where the hull was when it was taken. Returns, by box,
        what to tell the board instead: the bearing of this picture, and the range to where the thing stands
        by all of them. One picture's range is long wherever a box ends above a pole's foot."""
        self._unlikely = set()
        path = getattr(self, '_flow_path', None)
        if path is None:
            return {}
        t = time.time() - (time.monotonic() - taken)
        yaw, at = heading_at(self._yaw_history, t), path.at(t)
        if yaw is None or at is None:
            return {}
        around, lens, c, d = self._around_map(path), self._lens(cam), math.cos(yaw), math.sin(yaw)

        def out(ahead, right):
            return at[0] + c * ahead - d * right, at[1] + d * ahead + c * right
        eye, sights, whose = out(*lens), [], []
        no_place = {id(box) for box, s in found if not s.placed and (s.range_m > FAR_M or _shape(box[0])[0] > 0.0 and float(box[4]) > FILLS * tall)}
        found = [(box, s) for box, s in found if id(box) not in no_place]
        for box, s in found:
            name, score = str(box[0]).strip().lower(), float(box[5])
            shape = _shape(name)
            if s.placed:
                sights.append(Sight(name, *out(s.ahead, s.right), s.sd_1, s.sd_2, yaw,
                                    math.hypot(s.ahead - lens[0], s.right - lens[1]), score, *shape))
            elif s.range_m > 0.0:
                line = yaw + s.bearing
                sights.append(Sight(name, eye[0] + s.range_m * math.cos(line), eye[1] + s.range_m * math.sin(line),
                                    s.sd_2, s.sd_1 * s.range_m, line, s.range_m, score, *shape))
            whose += [(box, s)] * (len(sights) - len(whose))
        # Only a camera that looks ahead says what is missing: what a camera sees of the floor below
        # it depends on the hull's height and lean, and a thing is out of it in a moment.
        half = 0.0 if cam == 'downward' or not wide > 0.0 else min(
            abs(box_bearing(*optics, x, float(optics[1][1][2]))) for x in (0.0, float(wide)))
        things = around.picture(taken, sights, at=(*eye, yaw), half_view=half, way=path.length_m, blind=path.blind_s,
                       stream=(cam, state.stream()), partly={str(n).strip().lower() for n in partly})
        # The board keeps one place for a name. A wall's mark read as a flare in 6 pictures stood nearer than the flare seen in
        # 300, and the hull went to that: what is seen far less often than another of its name is not told. Nor is what the map knows
        # by another name, or for the post of a gate.
        most = {}
        for k in around.things:
            most[k.name] = max(most.get(k.name, 0), k.hits)
        self._unlikely = {id(box) for (box, _), k in zip(whose, things)
                          if k.hits < LIKELY * most.get(k.name, 0) or k.name != str(box[0]).strip().lower()} | no_place
        return {id(box): s._replace(range_m=math.hypot(k.x - eye[0], k.y - eye[1]), sd_2=k.sd)
                for (box, s), k in zip(whose, things) if k.sure and not s.placed}

    def _around_map(self, path):
        around = self.__dict__.setdefault('_around', Around())
        around.begin(path.run)
        return around

    def _around_tick(self) -> None:
        got = self._around_now()
        if got is not None:
            told = [{'name': n, 'x_m': round(x, 2), 'y_m': round(y, 2), 'sd_m': sd} for n, x, y, sd in self._told_here()]
            path, yaw = self._flow_path, heading_at(self._yaw_history, time.time())
            lies = self._pool_lies(path.run, yaw, self._around_map(path).things)
            # For a map: the hull on the same axes, and how the pool lies on them.
            here = {'here': [round(path.x, 2), round(path.y, 2), None if yaw is None else round(math.degrees(yaw), 1)],
                    'pool': lies and [round(math.degrees(lies[0]), 2), round(lies[1], 2), round(lies[2], 2)]}
            self._around_publisher.publish(String(data=json.dumps({**got[0], **here, 'board': self._board_keeps(), 'told': told})))

    def _told_here(self) -> list:
        """Where the course file puts the props, on the path's axes (`node_told.py`)."""
        path = getattr(self, '_flow_path', None)
        if path is None:
            return []
        return self._told_things(path.run, heading_at(self._yaw_history, time.time()), self._around_map(path).things)

    def _board_keeps(self) -> dict:
        """`{name: [ahead, right, sigma, age, sightings]}` as the board itself keeps them, so that a mission and an operator see when
        the two disagree."""
        kept, names = (self.fc.board_targets() or {}).get('things') or {}, self.arati.seen.names()
        return {names[n]: [round(k.ahead_m, 2), round(k.right_m, 2), round(math.hypot(k.across_m, k.along_m), 2), round(k.age_s, 1), k.sightings]
                for n, k in kept.items() if n in names}

    def _agree_on(self, name) -> str:
        """Before the board flies to `name`: where the map holds it, told, when the board keeps it elsewhere or not at all.

        The board keeps one place for a name and the map several, each with how often it was seen. A blue flare stood 8 m behind
        the hull in the map, and the board had it by the red one, from its first looks (simulated, 2026-12-25). What must be
        kept clear of is set right with it. Returns what was changed, in words."""
        path = getattr(self, '_flow_path', None)
        if path is None or not self.fc.keeps_what_is_seen():
            return ''
        # The heading must be 0.05 s old at the most, and one hiccup of the link at this instant left the board without the Surfacing
        # Square, unsaid: 20 points (simulated, 2026-12-26). So a moment is waited for the next.
        for tries in range(SOON):
            here, yaw, board_s = self._travel_now(), heading_at(self._yaw_history, time.time()), self._board_time(0.0)
            if None not in (here, yaw, board_s):
                break
            time.sleep(0.05)
        else:
            self.get_logger().warning(f'[SEEN ] the board could not be told where {name} stands: no '
                                      + ('way swum' if here is None else 'heading' if yaw is None else 'common clock') + ' of this moment')
            return ''
        around, kept, said = self._around_map(path), self._board_keeps(), []
        key = str(name).strip().lower()
        for one in {key, *(n for n, k in self.arati.seen.numbers.items() if k >= seen.KEEP_CLEAR_FROM)}:
            of = [k for k in around.things if k.name == one and k.sure]
            most = max((k.hits for k in of), default=0)
            # Of several the nearest, but not one seen far less often, nor one where the hull is: a gate's post read as the red flare
            # had been put 0.1 m off, and the board was there at once, 7 m from the flare (simulated, 2026-12-26).
            of = [k for k in of if k.hits >= OFTEN * most and (one != key or k.mark not in ('done', 'avoid')
                                                               and math.hypot(k.x - path.x, k.y - path.y) > HULL_M)]
            has = kept.get(one)
            if of:
                k = min(of, key=lambda k: math.hypot(k.x - path.x, k.y - path.y))
                x, y, sd, by = k.x, k.y, max(0.05, k.sd_now(path.length_m, path.blind_s)), f'by {k.hits} pictures'
            else:                               # never seen: where the course says it should stand, and only for a board that has no place
                told = [t for t in self._told_things(path.run, yaw, around.things) if t[0] == one]
                if has or not told:
                    continue
                (_, x, y, sd), by = min(told, key=lambda t: math.hypot(t[1] - path.x, t[2] - path.y)), 'as the course says, not seen yet'
            dx, dy, c, d = x - path.x, y - path.y, math.cos(yaw), math.sin(yaw)
            ahead, right = c * dx + d * dy, c * dy - d * dx
            off = math.hypot(has[0] - ahead, has[1] - right) if has else math.inf
            if off <= AGREE_M + 2.0 * math.hypot(sd, has[2] if has else 0.0):
                continue
            place = seen.by_place(self.arati.seen.renew(one), ahead, right, sd, sd)
            # What is kept clear of counts for the board from the fifth sighting: this place is made of many.
            if all([self.fc.send_seen(place, board_s - 1e-3 * k) for k in reversed(range(1 if one == key else 5))]):
                said.append(f'{one} is {math.hypot(ahead, right):.1f} m away, {math.degrees(math.atan2(right, ahead)):+.0f} deg, {by}; '
                            'the board ' + (f'had it {off:.1f} m from there' if has else 'did not know it'))
        if said:
            self.get_logger().info('[SEEN ] the board is set right: ' + '; '.join(said))
        return '; '.join(said)

    def _around_now(self):
        """`(what stands around, the path now)`, or None before the camera has measured any path."""
        here = self._travel_now()
        if here is None or not here.samples:
            return None
        path = self._flow_path
        around = self._around_map(path)
        around.swam(path.x, path.y)
        return around.record(t=time.monotonic(), way=path.length_m, blind=path.blind_s), here

    def _on_around_mark(self, msg) -> None:
        try:
            said = json.loads(msg.data)
            if 'never' in said:
                new, free = self.arati.seen.never(said['never'])
                if new or free:
                    self.get_logger().info('[SEEN ] ' + '; '.join(
                        ([f'not to be touched, the board goes round: {", ".join(new)}'] if new else [])
                        + ([f'may be touched again: {", ".join(free)}'] if free else [])))
                return
            run, number, mark = said['run'], int(said['number']), str(said['mark'])
        except (KeyError, TypeError, ValueError) as exc:
            self.get_logger().warning(f'[SEEN ] a mark that cannot be read: {exc}')
            return
        around = self._around_map(self._flow_path)
        if run == around.run and around.mark(number, mark):
            thing = next(k for k in around.things if k.number == number)
            self.get_logger().info(f'[SEEN ] {thing.name} at {thing.x:.1f}, {thing.y:+.1f} m on the path: {mark or "no mark"}')

    def _from_behind(self, cam, optics, number, box):
        name, cx, cy = box[:3]
        height = self._vision_state_for(cam, preflight=False).image_size()[1]
        if (tall := lies_under(name)) > 0.0:
            return self._from_its_foot(cam, optics, number, box, tall, float(height))
        got = box_place(*optics, box[1:5], width_for(name), height_for(name), float(height))
        far, sd = both(got and (got.range_m, got.sd_m), self._by_two_eyes(box, self._seen_stamps[cam]) if cam == 'forward' else None)
        return seen.by_bearing(number, got.bearing if got else box_bearing(*optics, cx, cy), far, self._lens(cam), range_sd=sd)

    def _from_its_foot(self, cam, optics, number, box, tall_m, image_height):
        """What lies on the floor ahead, by where the foot of its box meets the floor: a bearing alone while the floor's depth or the
        hull's lean is not known, or its foot is below the picture."""
        lean, height = self.fc.get_attitude(), self._height_now() + self._forward_above()
        got = None
        if lean is not None and height > tall_m and box[2] + box[4] / 2.0 < image_height - 2.0:
            got = lying(*optics, box[1:5], height, math.radians(lean['roll']), math.radians(lean['pitch']), tall_m)
        return seen.by_bearing(number, got.bearing if got else box_bearing(*optics, box[1], box[2]),
                               got and got.range_m, self._lens(cam), range_sd=got and got.sd_m)

    @staticmethod
    def _forward_above() -> float:
        """How far the forward lens is above the bottom one, metres (`frames.yaml`)."""
        from arati_localization import frames
        at = frames.load()
        return at.downward_cam[2] - at.forward_cam[2] if at.downward_cam and at.forward_cam else 0.0

    def _from_above(self, cam, optics, number, box):
        height = self._height_now()
        lean = self.fc.get_attitude()
        if not height > 0.0:
            return 'the height over the floor is not known'
        if lean is None:
            return 'the board says no attitude'
        lens, tilt, mouth = self._lens(cam), (math.radians(lean['roll']), math.radians(lean['pitch'])), mouth_for(box[0])
        if mouth > 0.0:
            size = self._vision_state_for(cam, preflight=False).image_size()
            at = round_below(*optics, box[1:5], height - mouth, *tilt, width_for(box[0]) / 2, size) if height > mouth else None
            if at is None:
                return 'the hull leans too far, or is down at its rim'
            return seen.by_place(number, lens[0] + at[0], lens[1] + at[1], *at[2:])
        at = place_below(*optics, box[1], box[2], height, *tilt)
        if at is None:
            return 'the hull leans too far'
        return seen.by_place(number, lens[0] + at[0], lens[1] + at[1],
                             *(BELOW_SD_M + BELOW_SD_SHARE * abs(a) for a in at))

    def _seen_optics(self, cam, state):
        """`(rectifier, K)` for the medium the hull is in, built again when the calibration changes."""
        K, D = state.calibration()
        if not K or not K[0] > 0.0:
            return None
        medium = 'air' if self._uplink_n() == 1.0 else 'water'
        key, kept = (tuple(K), tuple(D or ()), medium), self.__dict__.setdefault('_seen_optics_kept', {})
        if kept.get(cam, (None,))[0] != key:
            rect, K_rect, note = rectifier_for([K[0:3], K[3:6], K[6:9]], medium, D)
            kept[cam] = key, (rect, K_rect)
            self.get_logger().info(f'[SEEN ] {cam} optics: {note}')
        return kept[cam][1]

    def _lens(self, cam: str):
        """`(ahead, right)` of a camera from the middle of the hull (`frames.yaml`), 0 when not taped."""
        cache = self.__dict__.setdefault('_lens_cache', {})
        if cam not in cache:
            from arati_localization import frames
            cache[cam] = (getattr(frames.load(), f'{cam}_cam', None) or (0.0, 0.0))[:2]
        return cache[cam]
