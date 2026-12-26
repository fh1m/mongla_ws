"""Where the thing in a box is from the lens: its range from its known size, and its bearing.

The one copy of this arithmetic: the mission's `range_to` and what the manager tells the board
both read it.
"""
from __future__ import annotations

import math
from typing import NamedTuple

END_PX = 4.0            # a box that ends this near the edge of the picture may go on beyond it


def _through(rect, points):
    return points if rect is None else rect.rectify(points)     # None: air, and no lens to undo


def box_bearing(rect, K_rect, cx: float, cy: float) -> float:
    """Radians right of the lens to a point of the picture, through the port."""
    u = float(_through(rect, [[cx, cy]])[0][0])
    return math.atan2(u - float(K_rect[0][2]), float(K_rect[0][0]))


LEAN_SD = math.radians(1.0)     # what the board's roll and pitch, the lens's own and a wave leave
LONGEST_M = 8.0         # the drums' mat, seen from its end
EDGE_SD_PX = 3.0        # what a box's width or height reads wrong by, from its two edges together
WIDE_SD, TALL_SD = 0.06, 0.03   # and the share that stays at any size: a thing turned away is
                                # narrower, and nothing upright is shorter


class Place(NamedTuple):
    range_m: float
    sd_m: float
    bearing: float          # radians right of the lens


def box_place(rect, K_rect, box, width_m: float, height_m: float = math.nan, image_height: float = 0.0):
    """The `Place` of an upright thing of a known size in a box `(cx, cy, w, h)` px, or None.

    Its width and its height each give a range; they are weighted by how well a box of that many
    pixels tells it. A bump flare is 5 px wide and 220 tall at 5 m: its height places it. The
    height counts only when `image_height` is known and both ends are in the picture.

    The EDGES go through the port, then the pinhole at K_rect: a box shrinks by the refraction at
    ITS field angle.
    """
    cx, cy, w_px, h_px = (float(v) for v in box)
    if w_px <= 0.0:
        return None
    e = _through(rect, [[cx - w_px / 2.0, cy], [cx + w_px / 2.0, cy],
                        [cx, cy - h_px / 2.0], [cx, cy + h_px / 2.0]])
    f_px, wide, tall = float(K_rect[0][0]), abs(float(e[1][0] - e[0][0])), abs(float(e[3][1] - e[2][1]))
    says = []
    if width_m > 0.0 and wide > 0.0:
        says.append((f_px * width_m / wide, math.hypot(EDGE_SD_PX / wide, WIDE_SD)))
    if height_m > 0.0 and tall > 0.0 and whole_height(cy, h_px, image_height):
        says.append((float(K_rect[1][1]) * height_m / tall, math.hypot(EDGE_SD_PX / tall, TALL_SD)))
    if not says:
        return None
    weights = [1.0 / share ** 2 for _, share in says]
    z = math.exp(sum(w * math.log(far) for w, (far, _) in zip(weights, says)) / sum(weights))
    u = 0.5 * float(e[0][0] + e[1][0]) - float(K_rect[0][2])
    slant = math.hypot(1.0, u / f_px)
    return Place(z * slant, z * slant / math.sqrt(sum(weights)), math.atan2(u, f_px))


def whole_height(cy: float, h_px: float, image_height: float) -> bool:
    """Whether the top and the foot of a box are both in the picture."""
    return image_height > 0.0 and cy - h_px / 2.0 > END_PX and cy + h_px / 2.0 < image_height - END_PX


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


def on_the_floor(rect, K_rect, cx: float, cy: float, height_m: float, roll: float, pitch: float):
    """`(ahead, right)` level metres from a lens that looks AHEAD to the point of a level floor `height_m` below it that it sees at a
    point of the picture, or None when that ray does not come down within 30 heights. Angles as in `place_below`."""
    u, v = (float(c) for c in _through(rect, [[cx, cy]])[0])
    right, down = (u - float(K_rect[0][2])) / float(K_rect[0][0]), (v - float(K_rect[1][2])) / float(K_rect[1][1])
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    x, y, z = cp + (right * sr + down * cr) * sp, right * cr - down * sr, -sp + (right * sr + down * cr) * cp
    return (height_m * x / z, height_m * y / z) if height_m > 0.0 and z > math.hypot(x, y) / 30.0 else None


def lying(rect, K_rect, box, height_m: float, roll: float, pitch: float, tall_m: float):
    """The `Place` of the middle of a wide thing that lies on the floor with others on it no taller than `tall_m`: the drums on their mat,
    whose width in the picture says nothing, for it is 8 m one way and 2 the other. The foot of its box is its near edge, the top the
    top of what stands furthest. None when the foot is no point of the floor."""
    cx, cy, _, h = (float(v) for v in box)
    near = on_the_floor(rect, K_rect, cx, cy + h / 2, height_m, roll, pitch)
    if near is None:
        return None
    far = on_the_floor(rect, K_rect, cx, cy - h / 2, height_m - tall_m, roll, pitch)
    a = math.hypot(*near)
    b = min(math.hypot(*far) if far else math.inf, a + LONGEST_M)
    b = max(a, b)
    middle = (a + b) / 2.0
    # A degree of lean, against the angle it is seen under; and it may be nearer or further within its own depth.
    sd = math.hypot(middle ** 2 / height_m * LEAN_SD, (b - a) / 4.0, 0.05 * middle)
    return Place(middle, sd, math.atan2(near[1], near[0]))


def round_below(rect, K_rect, box, height_m: float, roll: float, pitch: float, radius_m: float, image_size):
    """`(ahead, right, sd_ahead, sd_right)` of the MIDDLE of a round thing seen from above, `height_m` below the lens, or None.

    A drum 0.6 m wide does not fit in a picture 0.48 m high, so the middle of its box is the picture's as much as the drum's: a
    ball was let go 33 cm off one (simulated, 2026-12-25). Its size is known, so one edge in the picture is enough: the middle is
    a radius from it. With neither edge of an axis in sight the drum fills the picture, and its middle is no further from the
    picture's than what is left of the radius.
    """
    (cx, cy, w, h), (wide, tall) = (float(v) for v in box), (float(v) for v in image_size)

    def at(x, y):
        return place_below(rect, K_rect, x, y, height_m, roll, pitch)
    top, foot, left, right = (at(cx, cy - h / 2), at(cx, cy + h / 2), at(cx - w / 2, cy), at(cx + w / 2, cy))
    if None in (top, foot, left, right):
        return None

    def middle(low, high, low_seen, high_seen):
        if low_seen and high_seen:
            return (low + high) / 2, 0.03
        if low_seen or high_seen:
            return (low + radius_m if low_seen else high - radius_m), 0.05
        return (low + high) / 2, max(0.05, radius_m - (high - low) / 2)
    ahead, sd_ahead = middle(foot[0], top[0], cy + h / 2 < tall - END_PX, cy - h / 2 > END_PX)
    aside, sd_aside = middle(left[1], right[1], cx - w / 2 > END_PX, cx + w / 2 < wide - END_PX)
    return ahead, aside, sd_ahead, sd_aside
