"""The ladder must not act on a detection it would not bet the hull on.

B-59. `lock_node._on_det` accepted the highest-scoring box with `score > 0`
as THE target, at full authority. Measured on real Mirpur footage,
`gate_sharks` claims a `gate` on **90.8 % of gate-free frames** at conf
0.15 -- half-frame boxes over empty turquoise at 0.44-0.56, confirmed by
rendering them. So on open water the ladder locked onto nothing: the follower
seeded on it, the anchor enrolled against it, and the vision verbs drove the
hull at it.

Why the bar is here and not only in the detector. The detector's `conf` is
deliberately permissive because the tracker needs low-scoring boxes to keep
association across a gap. What may be ASSOCIATED and what may be ACTED ON are
different questions; conflating them turned a 0.15 detector bar into a 0.15
control bar.

These tests drive `_on_det` directly rather than standing up a node, so they
exercise the shipped acceptance logic without a ROS graph.
"""
from __future__ import annotations

import types
import time

import pytest

pytest.importorskip('vision_msgs')
from vision_msgs.msg import (Detection2D,        # noqa: E402
                             ObjectHypothesisWithPose)
from arati_interfaces.msg import DetectionFrame  # noqa: E402
from arati_vision.detection.stream import StreamGate  # noqa: E402
import sys as _sys_ct
import pathlib as _pl_ct
_sys_ct.path.insert(0, str(_pl_ct.Path(__file__).resolve().parents[3] / 'tools'))


def _det(score: float, name: str = 'gate', cx: float = 320.0,
         cy: float = 240.0, size: float = 80.0) -> Detection2D:
    d = Detection2D()
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = name
    h.hypothesis.score = float(score)
    d.results = [h]
    d.bbox.center.position.x = cx
    d.bbox.center.position.y = cy
    d.bbox.size_x = size
    d.bbox.size_y = size
    return d


class _Stub:
    """The minimum `_on_det` touches. Built by hand so the test cannot pass
    because some unrelated node wiring changed."""

    def __init__(self, act_conf: float):
        import threading
        self._stream = StreamGate()
        self._stream.identity = ('acting-fixture', 1)
        self._stream.model_identity, self._stream.stamp = 'gate', (1, 0)
        self._gen = 0
        self._act_conf = act_conf
        self._cls = ''
        self._lock = threading.Lock()
        self._stamp_warned = True          # silence the capture-time warning
        self._det_box = None
        self._det_conf = 0.0
        self._det_cls = ''
        self._det_t = 0.0
        self._det_header = None
        self._det_msg_t = 0.0
        self._det_dt = None
        self._det_late = None
        self._held_box, self._held_conf, self._held_t = None, 0.0, 0.0
        self._held_header = None
        self._lock_centre = None
        self._gray = None

    def _held_from(self, weak):
        from arati_vision.lock_frames import LockFramesMixin
        return LockFramesMixin._held_from(self, weak)

    def get_logger(self):
        return types.SimpleNamespace(warn=lambda *a, **k: None,
                                     info=lambda *a, **k: None)


def _on_det(stub, msg):
    from arati_vision.lock_node import LockNode
    LockNode._on_det(stub, msg)


def _msg(*dets) -> DetectionFrame:
    from rclpy.time import Time
    m = DetectionFrame(producer_id='acting-fixture', generation=1,
                       model_identity='gate', observed=True)
    m.header.stamp = Time(seconds=time.time()).to_msg()
    m.detections = list(dets)
    return m


def test_a_box_below_the_acting_bar_is_not_acted_on():
    """The hallucination case, at its measured score. An open-water `gate`
    at 0.44-0.56 must not become the target when the bar is 0.60."""
    s = _Stub(act_conf=0.60)
    _on_det(s, _msg(_det(0.52)))
    assert s._det_box is None
    assert s._det_conf == 0.0


def test_a_confident_box_is_accepted():
    s = _Stub(act_conf=0.60)
    _on_det(s, _msg(_det(0.81)))
    assert s._det_box is not None
    assert s._det_conf == pytest.approx(0.81)
    assert s._det_cls == 'gate'


def test_the_shipped_default_still_clears_the_real_gate():
    """0.45 is the shipped bar. On gate.mkv the real gate scores 0.52-0.81 and
    98.9 % of frames clear 0.45, so the bar must not reject the low end of the
    true distribution."""
    s = _Stub(act_conf=0.45)
    _on_det(s, _msg(_det(0.52)))
    assert s._det_box is not None


def test_the_bar_bites_only_because_of_the_bar():
    """Injection-verify. The SAME detection, only the bar changes: it must be
    accepted below and rejected above, or these tests prove nothing."""
    low, high = _Stub(act_conf=0.30), _Stub(act_conf=0.60)
    _on_det(low, _msg(_det(0.52)))
    _on_det(high, _msg(_det(0.52)))
    assert low._det_box is not None, 'a 0.52 box must pass a 0.30 bar'
    assert high._det_box is None, 'the same box must fail a 0.60 bar'


def test_a_coasted_track_is_still_refused():
    """score == 0 marks a Kalman-coasted track, not an observation. The old
    `score > 0` test existed for this and the new bar must keep doing it."""
    s = _Stub(act_conf=0.45)
    _on_det(s, _msg(_det(0.0)))
    assert s._det_box is None


def test_the_best_box_above_the_bar_wins_not_the_best_overall():
    """A box below the bar must not become the target merely by being present,
    and among acceptable boxes the highest scorer wins."""
    s = _Stub(act_conf=0.45)
    _on_det(s, _msg(_det(0.44, cx=100.0), _det(0.70, cx=500.0)))
    assert s._det_conf == pytest.approx(0.70)
    assert s._det_box[0] > 400.0, 'took the 0.44 box that should be refused'


def test_an_empty_frame_clears_the_target():
    s = _Stub(act_conf=0.45)
    _on_det(s, _msg(_det(0.90)))
    assert s._det_box is not None
    _on_det(s, _msg())
    assert s._det_box is None, 'a frame with nothing must not keep the old box'


def test_a_frame_with_only_sub_bar_boxes_also_clears_the_target():
    """The regression that would reintroduce B-59 quietly: if a sub-bar
    frame left the previous box standing, the ladder would keep acting on a
    target the detector has stopped confirming."""
    s = _Stub(act_conf=0.60)
    _on_det(s, _msg(_det(0.90)))
    _on_det(s, _msg(_det(0.50)))
    assert s._det_box is None


def test_the_class_filter_still_applies():
    s = _Stub(act_conf=0.45)
    s._cls = 'gate'
    _on_det(s, _msg(_det(0.99, name='repair')))
    assert s._det_box is None


# ── hull roll, and the -1.0 "no data" convention ───────────────────────────


def test_the_detector_cadence_is_read_off_capture_stamps():
    """Issue #33: the live window is sized by the detector's OWN interval,
    taken from capture stamps of every message -- a frame with no match still
    proves the detector ran. A 15 fps camera must read as 1/15 s."""
    import time
    stub = _Stub(act_conf=0.5)
    t0 = time.time() - 1.5                       # every stamp in the past
    for i in range(20):
        m = _msg()                                   # no match: still a tick
        s = t0 + i / 15.0
        m.header.stamp.sec, m.header.stamp.nanosec = int(s), int((s % 1) * 1e9)
        _on_det(stub, m)
    assert stub._det_dt == pytest.approx(1 / 15.0, rel=0.02)


def test_how_late_boxes_come_is_read_off_their_stamps():
    """94 to 122 ms in the simulator: the fixed 48 ms called nine in ten of them late."""
    import time
    stub = _Stub(act_conf=0.5)
    for late in (0.12, 0.09, 0.09, 0.09):
        m, s = _msg(), time.time() - late
        m.header.stamp.sec, m.header.stamp.nanosec = int(s), int((s % 1) * 1e9)
        _on_det(stub, m)
    assert 0.11 < stub._det_late < 0.13


# --------------------------------------------------------------------------- #
#  HELD: a box under the bar may keep the lock where it is, and nothing else
# --------------------------------------------------------------------------- #
def _locked_at(cx, cy, act_conf=0.45):
    import numpy as np
    s = _Stub(act_conf=act_conf)
    s._lock_centre = (cx, cy)
    s._gray = np.zeros((480, 640), np.uint8)
    s._confirms = 2
    return s


def test_a_weak_box_where_the_lock_is_is_held():
    s = _locked_at(320.0, 240.0)
    _on_det(s, _msg(_det(0.20, cx=340.0, cy=250.0)))
    assert s._det_box is None                       # never acted on
    assert s._held_box is not None and s._held_conf == pytest.approx(0.20)


def test_a_weak_box_far_from_the_lock_is_not():
    """Outside the prior region the acting bar still applies: 0.25 x 640 is
    160 px, the radius measured in measured-bars section 56."""
    s = _locked_at(100.0, 240.0)
    _on_det(s, _msg(_det(0.30, cx=500.0, cy=240.0)))
    assert s._held_box is None


def test_with_no_lock_nothing_is_held():
    """A weak box keeps a target; it never starts one."""
    s = _locked_at(320.0, 240.0)
    s._lock_centre = None
    _on_det(s, _msg(_det(0.30)))
    assert s._held_box is None


def test_the_nearest_weak_box_is_held_not_the_highest():
    """Locality is the evidence a weak box is the target; its score is not
    -- the band under the bar holds confident boxes on empty water (B-59)."""
    s = _locked_at(320.0, 240.0)
    _on_det(s, _msg(_det(0.40, cx=420.0), _det(0.15, cx=325.0)))
    assert s._held_conf == pytest.approx(0.15)


def test_a_strong_box_clears_the_held_one():
    s = _locked_at(320.0, 240.0)
    _on_det(s, _msg(_det(0.20)))
    _on_det(s, _msg(_det(0.80)))
    assert s._held_box is None and s._det_box is not None


def test_a_weak_box_of_another_class_is_not_held():
    s = _locked_at(320.0, 240.0)
    s._cls = 'gate'
    _on_det(s, _msg(_det(0.30, name='shark')))
    assert s._held_box is None


def test_a_lock_seen_once_is_not_held():
    """One false strong box was what HELD kept alive on gate-free water
    (measured-bars section 72). A lock must be seen twice first."""
    s = _locked_at(320.0, 240.0)
    s._confirms = 1
    _on_det(s, _msg(_det(0.20, cx=330.0)))
    assert s._held_box is None


def test_strong_boxes_count_toward_the_confirmation():
    s = _locked_at(320.0, 240.0)
    s._confirms = 0
    _on_det(s, _msg(_det(0.80)))
    _on_det(s, _msg(_det(0.80)))
    _on_det(s, _msg(_det(0.20, cx=330.0)))
    assert s._held_box is not None
