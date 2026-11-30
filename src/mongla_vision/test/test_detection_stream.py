"""Model authority travels with empty frames, across reordering and restarts."""
from types import SimpleNamespace as N
from mongla_vision.detection.stream import StreamGate


def frame(producer='a', generation=1, sec=10, model='gate', detections=()):
    return N(producer_id=producer,generation=generation,model_identity=model,
             header=N(stamp=N(sec=sec,nanosec=0)),detections=detections)


def test_empty_frame_changes_model_and_old_queued_frames_cannot_restore_it():
    g=StreamGate()
    assert g.check(frame(detections=('old gate',))).changed
    d=g.check(frame(generation=2,sec=11,model='rescue'))
    assert d.accepted and d.changed
    assert not g.check(frame(sec=12,detections=('old gate',))).accepted
    assert g.identity==('a',2) and g.model_identity=='rescue'
    assert g.check(frame(generation=2,sec=12,model='rescue')).accepted


def test_restart_is_distinct_and_delayed_first_seen_writer_is_rejected():
    g=StreamGate()
    assert g.check(frame(generation=9)).accepted
    assert not g.check(frame(producer='late',sec=9)).accepted
    assert g.check(frame(producer='b',sec=11)).changed
    assert not g.check(frame(producer='a',generation=10,sec=12)).accepted
    assert g.identity==('b',1)


def test_generation_and_capture_must_move_forward_together():
    g=StreamGate();g.check(frame())
    assert not g.check(frame()).accepted
    assert not g.check(frame(model='rescue',sec=11)).accepted
    assert not g.check(frame(generation=2,sec=9)).accepted
    assert g.check(frame(generation=2,sec=10)).changed
    assert not g.check(frame(sec=0)).accepted
    assert not g.check(N(detections=[])).accepted


def test_retired_memory_is_bounded_but_capture_watermark_is_not_reset():
    g=StreamGate(retired_limit=2)
    for i in range(6): assert g.check(frame(producer=str(i),sec=10+i)).accepted
    assert len(g._retired)==2
    assert not g.check(frame(producer='0',sec=10)).accepted
    assert g.stamp==(15,0)


def test_switch_reset_carries_authority_but_is_not_an_observation():
    g = StreamGate()
    assert g.check(frame()).observed
    reset = frame(generation=2, sec=11, model='rescue')
    reset.observed = False
    decision = g.check(reset)
    assert decision.accepted and decision.changed and not decision.observed
    assert g.identity == ('a', 2)
    assert not g.check(frame(sec=12)).accepted
    observation = frame(generation=2, sec=12, model='rescue')
    observation.observed = True
    assert g.check(observation).observed


def test_new_detector_generation_does_not_inherit_confidence_noise_scale():
    from mongla_vision.tracking.kalman import TrackKalmanSmoother
    from mongla_vision.tracking.confidence import ConfidenceModel

    smoother = TrackKalmanSmoother(adaptive_noise=True)
    for i in range(60):
        smoother._conf_model.observe(0.8 + i / 1000)
    new_model_score = 0.4
    assert smoother._conf_model.nsa_factor(new_model_score) != (
        ConfidenceModel().nsa_factor(new_model_score))
    smoother.reset()
    assert smoother._conf_model.nsa_factor(new_model_score) == (
        ConfidenceModel().nsa_factor(new_model_score))
