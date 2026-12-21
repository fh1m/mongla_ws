"""Constructed Euclidean grid coordinates for independent solver fixtures."""
import numpy as np


def patch_object_points(ref_pts, centre_px, width_px: float, width_m: float):
    """Scale an explicitly Euclidean 2-D grid into plane metres, or None.

    This helper does not calibrate a photograph. Perspective in a snapped
    reference is not removed by scaling its width; using such coordinates as
    a target plane invents the enrollment orientation. Runtime anchors must
    not use this adapter. It remains useful for constructed frontal grids in
    solver tests; measured feature coordinates go directly to `solve_pnp`.

    `centre_px`, `ref_pts` and `width_px` must describe the same Euclidean
    grid. The origin is the region's centre and the grid has z = 0.

    The origin is the region's centre in frame pixels, not half its width:
    the anchor keeps FULL-FRAME keypoints, so `w / 2` put the origin at the
    frame's left edge plus half a box, and a box away from the corner moved
    every object point by its own offset (second-pass audit 2026-11-19).
    """
    ref = np.asarray(ref_pts, np.float64).reshape(-1, 2)
    if not (width_px > 0.0 and width_m > 0.0) or len(ref) == 0:
        return None
    m_per_px = float(width_m) / float(width_px)
    obj = np.zeros((len(ref), 3), np.float64)
    obj[:, 0] = (ref[:, 0] - float(centre_px[0])) * m_per_px
    obj[:, 1] = (ref[:, 1] - float(centre_px[1])) * m_per_px
    return obj
