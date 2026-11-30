"""Where each tool is, relative to the camera that aims it.

`config/tool_geometry.yaml` holds the numbers and the sign convention; this
resolves a tool name to an offset in metres and to the pixel correction that
puts the TARGET ON THE TOOL'S AXIS instead of the camera's.

The defect this exists for. Every vision align centres the target on the
CAMERA axis and then actuates a device mounted somewhere else. The axes are
parallel, so **the miss equals the offset at every range** -- it does not shrink
as you close in. A 10 cm offset misses a 4.75 cm-radius torpedo opening from
1 m and from 3 m alike, and nothing logged a fault because from the camera's
point of view the shot was perfectly centred.

Why this is a table and not an operator parameter -- the `target_width_m`
lesson, which shipped a metric path that had never once run because the number
defaulted to 0.0. A quantity that must be typed correctly, per mission, under
pressure, for an answer whose wrongness is invisible is not a parameter. Same
reasoning, same shape, same file layout.

The correction is range-dependent, which is the part that makes this more
than a constant. To sit on the tool's axis the target must appear at

    u = cx + fx * x / Z        v = cy + fy * y / Z

so the pixel shift is LARGE up close and small far away -- exactly inverted
from the intuition that says a fixed mount is a fixed error. `Z` comes from
`target_pose.optical_depth_m` (camera-frame Z, not slant range), which is metric only since the flat-port
refraction fix; before that this correction could not have been computed
correctly even with the offsets measured.
"""
import math
import os

_CACHE = {}


def _load():
    if _CACHE:
        return _CACHE
    import yaml
    here = os.path.dirname(os.path.abspath(__file__))
    for cand in (os.path.join(here, '..', 'config', 'tool_geometry.yaml'),
                 os.path.join(here, 'config', 'tool_geometry.yaml')):
        cand = os.path.abspath(cand)
        if os.path.isfile(cand):
            with open(cand) as fh:
                _CACHE.update((yaml.safe_load(fh) or {}).get('tools', {}) or {})
            break
    else:
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('mongla_vision')
            path = os.path.join(share, 'config', 'tool_geometry.yaml')
            if os.path.isfile(path):
                with open(path) as fh:
                    _CACHE.update((yaml.safe_load(fh) or {}).get('tools', {}) or {})
        except Exception:                                   # noqa: BLE001
            pass
    return _CACHE


def offset_m(tool: str):
    """(x, y, z) metres in the camera optical frame, or None if unknown.

    x +right, y +DOWN (image-Y), z +forward -- the camera's convention, not the
    world's, because the correction it feeds is a pixel offset.
    """
    e = _load().get(str(tool or '').strip())
    if not e:
        return None
    if not all(k in e for k in ('x', 'y', 'z')):
        return None       # a missing number is absent, not a measured zero (vl_3 F7)
    return (float(e['x']), float(e['y']), float(e['z']))


def is_measured(tool: str) -> bool:
    """False when the entry is a placeholder reading zero.

    A zero offset and an unmeasured one are the same number and not the same
    CLAIM. `camera_forward` is exactly zero from itself; `torpedo` is zero
    because nobody has held a tape to it. Collapsing those would make the
    warning that matters unprintable.
    """
    e = _load().get(str(tool or '').strip())
    return (bool(e) and not bool(e.get('unmeasured', False))
            and all(k in e for k in ('x', 'y', 'z')))


def tool_camera(tool: str) -> str:
    """The camera whose optical frame the tool's offset is measured in, or ''."""
    e = _load().get(str(tool or '').strip()) or {}
    return str(e.get('camera', '') or '')


def known_tools():
    return sorted(_load())


def pixel_offset(tool: str, *, fx: float, fy: float, optical_depth_m: float,
                 camera: str = ''):
    """Signed pinhole (du, dv) from the principal point to the TOOL's axis.

    `optical_depth_m` is camera-frame tvec.z. Euclidean/slant range and the
    target normal's tilt are different quantities and cannot stand in for Z.

    Returns None when it cannot be computed -- unknown or unmeasured tool, no
    calibration, or no range. An unmeasured entry reads zero, and a zero it
    has not earned is a plausible number standing in for an absent one. Refusing is the point: the caller then aims the camera, as the
    stack always did, and says so. A guessed correction moves the aim point
    with false confidence, which is strictly worse than a known-absent one.
    """
    off = offset_m(tool)
    if off is None or not is_measured(tool) or not (fx > 0.0 and fy > 0.0):
        return None
    # The offset is in ONE camera's optical frame; applied in the other
    # camera's image it is a wrong correction, not a small one (vl_3 F1).
    own = tool_camera(tool)
    if camera and own and camera != own:
        return None
    if not (optical_depth_m and math.isfinite(optical_depth_m)
            and optical_depth_m > 1e-3):
        return None
    x, y, _z = off
    return (fx * x / float(optical_depth_m), fy * y / float(optical_depth_m))
