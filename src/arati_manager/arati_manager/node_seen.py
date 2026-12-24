"""What the cameras see, told to the board: every thing found, as a place it can fly to.

Mixed into `AUVManagerNode`. The board keeps the places and closes the loop on them (firmware
`control/target_track.h`); `go_to_seen` is the move. What a sighting is made of is `arati_control.seen`.
"""
from __future__ import annotations

import math
import time

from arati_control import seen
from arati_control.motion_vision.control import EDGE_MARGIN
from arati_vision.box_place import box_bearing, box_place, cut_off, place_below
from arati_vision.optics import rectifier_for
from arati_vision.target_geometry import height_for, width_for


FLOOR_HEIGHT_MAX_AGE_S = 1.0        # a hull at a held depth over a flat floor: it changes slowly
# A thing seen from above: its middle in the picture, the lean taken out, and its top, which is
# nearer than the floor by an amount nobody measured, so the error grows away from the middle.
BELOW_SD_M, BELOW_SD_SHARE = 0.03, 0.15


class SeenMixin:
    """Looks ahead: `forward` (and the stereo pair, when it publishes a range). Looks down: `downward`."""

    def _on_floor_height(self, msg) -> None:
        self._floor_height = (time.monotonic(), float(msg.range))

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
        """Tells the board the new picture's finds. Why it cannot, '' when it did, None for no news."""
        if not self.fc.keeps_what_is_seen():
            return 'this board does not keep it (revision 27 does)'
        state = self._vision_state_for(cam, preflight=False)
        picture = state.newest() if state is not None else None
        stamps = self.__dict__.setdefault('_seen_stamps', {})
        if picture is None or picture[0] == stamps.get(cam):
            return None
        taken, boxes = picture
        stamps[cam] = taken
        board_s = self._board_time(time.monotonic() - taken)
        if board_s is None:
            return 'the clocks of the board and this computer are not matched yet'
        optics = self._seen_optics(cam, state)
        if optics is None:
            return 'no calibration (CameraInfo.k)'
        whole = [b for b in boxes if not cut_off(b[1], b[3], state.image_size()[0], EDGE_MARGIN)]
        make = self._from_above if cam == 'downward' else self._from_behind
        for box in self.arati.seen.choose(whole, taken):
            sighting = make(cam, optics, self.arati.seen.number(box[0]), box)
            if isinstance(sighting, str):
                return sighting
            self.fc.send_seen(sighting, board_s)
        return ''

    def _from_behind(self, cam, optics, number, box):
        name, cx, cy = box[:3]
        height = self._vision_state_for(cam, preflight=False).image_size()[1]
        got = box_place(*optics, box[1:5], width_for(name), height_for(name), float(height))
        return seen.by_bearing(number, got.bearing if got else box_bearing(*optics, cx, cy),
                               got and got.range_m, self._lens(cam), range_sd=got and got.sd_m)

    def _from_above(self, cam, optics, number, box):
        when, height = getattr(self, '_floor_height', (-math.inf, math.nan))
        lean = self.fc.get_attitude()
        if time.monotonic() - when > FLOOR_HEIGHT_MAX_AGE_S or not height > 0.0:
            return 'the height over the floor is not known'
        if lean is None:
            return 'the board says no attitude'
        at = place_below(*optics, box[1], box[2], height, math.radians(lean['roll']), math.radians(lean['pitch']))
        if at is None:
            return 'the hull leans too far'
        lens = self._lens(cam)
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
