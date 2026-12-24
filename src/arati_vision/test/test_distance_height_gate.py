"""B05 / B10 -- the height that scales optical flow into metres.

Two defects, one file, one class: a value that means "we could not measure
this" was turned into a number that means "we measured zero".

  B05  the caller passed `self._last_height or 0.0` into
       `DistanceAccumulator.add`, whose FIRST guard is `if height_m is None:
       return`. The coercion made that guard unreachable, so an unmeasurable
       frame was integrated as `+= proj * 0.0 / f_px` -- recorded as "the
       vehicle did not move" instead of skipped as "we could not tell".

  B10  `_last_height` had no clock. If depth stopped arriving, flow kept being
       scaled by the last known height for ever. Metres-per-pixel is directly
       proportional to height, so the distance kept integrating at a stale
       scale, with a plausible number and no warning.

B05's rule now lives where the distance comes from: `flow_velocity` refuses an
unknown height (`test_flow_velocity.py`), and the distance is the integral of
that gated velocity, so a refused interval is skipped, never added as zero.
These test the freshness rule and the output side. The node these were written
against (distance_estimation_node) was retired for flow_node; the B10 tests
now guard flow_node, which had lost the fix.
"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))



# --------------------------------------------------------------------------- #
#  B10 -- the latch expires
# --------------------------------------------------------------------------- #
def _flow_stub(depth_m, rx):
    from arati_vision.flow.flow_node import FlowVelocityNode

    class _Stub:
        _pool_depth = 1.6
        _lens_below_baro = 0.0
        _depth_m = depth_m
        _depth_t = rx
        _floor_pts = []
        _odom_xy = None
        _fresh_height = FlowVelocityNode._fresh_height
        _floor_depth_now = FlowVelocityNode._floor_depth_now
        _floor_known = FlowVelocityNode._floor_known
        _floor_by_tiles = lambda self, now: None
        _dive_floor = FlowVelocityNode._dive_floor
        _dive_on = False
    return _Stub()


def test_the_height_latch_expires():
    """flow_node's `_fresh_height` gives the height while the depth is fresh
    and None once it is stale -- the B10 fix, carried over when the old
    distance node was retired."""
    from arati_vision.flow.flow_constants import HEIGHT_STALE_S
    s = _flow_stub(-0.7, 100.0)
    assert s._fresh_height(100.0) == pytest.approx(0.9)          # same instant
    assert s._fresh_height(100.0 + HEIGHT_STALE_S - 0.01) == pytest.approx(0.9)
    assert s._fresh_height(100.0 + HEIGHT_STALE_S + 0.01) is None
    assert HEIGHT_STALE_S > 1.0, 'must not gate on ordinary depth jitter'


def test_a_height_that_never_arrived_is_None_not_zero():
    assert _flow_stub(None, None)._fresh_height(1.0) is None


def test_the_evaluation_asks_for_a_fresh_height_every_frame():
    """The guard is only a guard if the frame path uses it: the height must
    be recomputed from `_fresh_height`, never held from an earlier frame."""
    import time
    from test_flow_runtime_contracts import _tracking_node
    n = _tracking_node(time.time())
    heights = iter([1.0, None])
    n._fresh_height = lambda now: next(heights)
    n._evaluate((10., 0.), .01, .13, time.time(), 40)
    assert len(n.velocities) == 1 and n._last_height == 1.0
    n._evaluate((10., 0.), .01, .13, time.time(), 40)
    assert len(n.velocities) == 1 and n._last_height is None
    assert n._n_refused == 1


def test_the_debug_topic_reports_an_absent_height_as_nan():
    """B05's rule on the output side: no height is NaN, not 0.0."""
    import inspect
    from arati_vision.flow.flow_publish import FlowPublishMixin
    src = inspect.getsource(FlowPublishMixin._publish_distance)
    assert "float('nan') if self._last_height is None" in src
    assert 'self._last_height or 0.0' not in src


def test_a_tile_only_floor_gives_no_depth_height_and_no_error():
    """Issue #298: no survey and no pool depth raised ValueError on min([]),
    which dropped the frame that the tile height could have scaled."""
    s = _flow_stub(-0.7, 100.0)
    s._pool_depth = float('nan')
    assert s._fresh_height(100.0) is None
