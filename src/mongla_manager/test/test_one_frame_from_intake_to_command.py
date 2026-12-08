"""One frame's identity, carried from the manager's intake to the authority a
vision verb gives it (#529, item 3).

Each stage has its own tests: the clock conversion (`mongla_vision.stamps`),
the stream gate, the manager's held state and the freshness law. This file
joins them. A detection message goes in through `VisionState._on_detections`,
comes out as the `Sample` a verb reads, and is graded by the same `_authority`
and `_is_evidence` the align and move loops call. Every case names what the
command side is allowed to conclude.
"""
import time
from types import SimpleNamespace

import pytest

from mongla_control.motion_vision.freshness import _authority, _is_evidence
from mongla_manager.vision_state import VisionState


class _Log:
    def info(self, *_a, **_k): pass
    def warn(self, *_a, **_k): pass
    def warning(self, *_a, **_k): pass
    def debug(self, *_a, **_k): pass
    def error(self, *_a, **_k): pass


class _Node:
    def create_subscription(self, *_a, **_k):
        return object()

    def get_logger(self):
        return _Log()


def _state():
    vs = VisionState(_Node(), camera='t', default_image_size=(640, 480))
    vs._image_size = (640, 480)
    vs._info_seen = True
    return vs


def _frame(age_s=0.02, *, cx=320.0, producer='det-a', generation=1, model='gate@1',
           observed=True, boxes=True, stamp=None):
    """A detection frame captured `age_s` ago on the wall clock."""
    at = time.time() - age_s
    sec, nanosec = (int(at), int((at % 1.0) * 1e9)) if stamp is None else stamp
    bbox = SimpleNamespace(center=SimpleNamespace(x=cx, y=240.0), size_x=80.0, size_y=80.0)
    det = SimpleNamespace(bbox=bbox, results=[SimpleNamespace(
        hypothesis=SimpleNamespace(class_id='gate', score=0.9))])
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        producer_id=producer, generation=generation, model_identity=model,
        observed=observed, detections=[det] if boxes and observed else [])


def _command(vs):
    """(sample, authority, may this box end a verb) as the vision loops see it."""
    sample = vs.bbox_error('gate')
    if sample is None:
        return None, 0.0, False
    authority = _authority(sample, coast_s=0.0)
    return sample, authority, _is_evidence(sample, authority)


def test_a_current_frame_reaches_the_command_with_its_capture_age():
    vs = _state()
    vs._on_detections(_frame(age_s=0.02, cx=480.0))
    sample, authority, evidence = _command(vs)
    assert sample.ex == pytest.approx(0.5)
    assert authority == 1.0 and evidence


def test_the_age_the_command_decays_on_is_the_capture_age_not_the_arrival():
    vs = _state()
    vs._on_detections(_frame(age_s=0.30))            # captured 0.3 s before it arrived
    sample, authority, _evidence = _command(vs)
    assert 0.30 <= sample.age_s < 0.40
    assert authority < 1.0


@pytest.mark.parametrize('name,frame', [
    ('zero stamp', dict(stamp=(0, 0))),
    ('ten seconds old', dict(age_s=10.0)),
    ('ten seconds ahead', dict(age_s=-10.0)),
])
def test_a_frame_with_an_unusable_capture_time_gives_the_command_nothing(name, frame):
    vs = _state()
    vs._on_detections(_frame(**frame))
    assert _command(vs) == (None, 0.0, False), name
    # It did not move the stream forward either: the next current frame is taken.
    vs._on_detections(_frame(age_s=0.02))
    assert _command(vs)[2], f'{name} blocked the frame after it'


def test_a_frame_that_stops_arriving_loses_its_authority_and_cannot_end_a_verb():
    vs = _state()
    vs._on_detections(_frame(age_s=0.02))
    assert _command(vs)[2]
    vs._latest_stamp -= 5.0                 # five seconds with nothing new
    sample, authority, evidence = _command(vs)
    assert sample is None or (authority == 0.0 and not evidence)


def test_a_frame_older_than_the_one_held_does_not_replace_it():
    vs = _state()
    vs._on_detections(_frame(age_s=0.02, cx=480.0))
    vs._on_detections(_frame(age_s=0.30, cx=160.0))       # arrived late
    sample, _authority_now, evidence = _command(vs)
    assert sample.ex == pytest.approx(0.5) and evidence
    assert vs._stream_error == 'old or duplicate capture'


def test_a_reset_from_the_detector_clears_what_the_command_could_act_on():
    vs = _state()
    vs._on_detections(_frame(age_s=0.05))
    assert _command(vs)[2]
    vs._on_detections(_frame(age_s=0.02, observed=False))
    assert _command(vs) == (None, 0.0, False)


def test_a_new_model_generation_starts_empty_and_the_old_one_cannot_return():
    vs = _state()
    vs._on_detections(_frame(age_s=0.08, cx=480.0, generation=1, model='gate@1'))
    assert _command(vs)[2]
    # The detector announces the next generation with a frame that saw nothing.
    vs._on_detections(_frame(age_s=0.05, generation=2, model='drum@1', boxes=False))
    assert _command(vs) == (None, 0.0, False)
    # A frame of the old generation, still in flight, is newer on the clock.
    vs._on_detections(_frame(age_s=0.01, cx=480.0, generation=1, model='gate@1'))
    assert _command(vs) == (None, 0.0, False)
    assert vs._stream_error == 'older generation'


def test_a_second_producer_cannot_supply_the_command_with_an_older_capture():
    vs = _state()
    vs._on_detections(_frame(age_s=0.02, cx=480.0, producer='det-a'))
    vs._on_detections(_frame(age_s=0.20, cx=160.0, producer='det-b'))
    assert _command(vs)[0].ex == pytest.approx(0.5)
    assert vs._stream_error == 'older producer capture'
