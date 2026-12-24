"""Where the thing in a box is from the lens: its range from its known width, and its bearing.

The one copy of this arithmetic: the mission's `range_to` and what the manager tells the board
both read it.
"""
from __future__ import annotations

import math


def _through(rect, points):
    return points if rect is None else rect.rectify(points)     # None: air, and no lens to undo


def box_bearing(rect, K_rect, cx: float, cy: float) -> float:
    """Radians right of the lens to a point of the picture, through the port."""
    u = float(_through(rect, [[cx, cy]])[0][0])
    return math.atan2(u - float(K_rect[0][2]), float(K_rect[0][0]))


def box_place(rect, K_rect, cx: float, cy: float, w_px: float, width_m: float):
    """`(range_m, metres of range for one pixel of width, radians right of the lens)`, or None.

    Both EDGES go through the port, then the pinhole at K_rect: a box's width shrinks by the
    refraction at ITS field angle.
    """
    if w_px <= 0.0:
        return None
    e = _through(rect, [[cx - w_px / 2.0, cy], [cx + w_px / 2.0, cy]])
    left, right = float(e[0][0]), float(e[1][0])
    f_px, wide = float(K_rect[0][0]), abs(right - left)
    if wide <= 0.0:
        return None
    z, u = f_px * width_m / wide, 0.5 * (left + right) - float(K_rect[0][2])
    slant = math.hypot(1.0, u / f_px)
    return z * slant, slant * z * z / (f_px * width_m), math.atan2(u, f_px)


def cut_off(cx: float, w_px: float, image_width: float, margin: float) -> bool:
    """Whether a box runs out of the side of the picture, so that its width and its middle are the
    picture's and not the thing's, by `margin` half-widths. False when the picture's size is unknown."""
    band = image_width / 2.0 * margin
    return image_width > 0.0 and (cx - w_px / 2.0 <= band or cx + w_px / 2.0 >= image_width - band)


def place_below(rect, K_rect, cx: float, cy: float, height_m: float, roll: float, pitch: float):
    """`(ahead, right)` of the lens, level metres, of what a camera that looks down sees at a point
    of the picture `height_m` below it. The top of the picture is ahead. Roll and pitch (radians, the
    board's signs) take the lean out: 3 degrees of pitch moves the picture 5 cm at 1 m. None when the
    ray does not go down."""
    u, v = (float(c) for c in _through(rect, [[cx, cy]])[0])
    ahead, right = -(v - float(K_rect[1][2])) / float(K_rect[1][1]), (u - float(K_rect[0][2])) / float(K_rect[0][0])
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    x, y, z = ahead * cp + (right * sr + cr) * sp, right * cr - sr, -ahead * sp + (right * sr + cr) * cp
    return (height_m * x / z, height_m * y / z) if z > 0.2 and height_m > 0.0 else None
