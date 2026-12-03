"""Recorded bytes must be interpreted with their own declared message type."""
import sys
from types import ModuleType, SimpleNamespace as N
import pytest
from mongla_vision.detection.recorded import RecordedDetections


def make_decoder(monkeypatch, typename):
    class Legacy: pass
    class Envelope: pass
    classes={'vision_msgs/msg/Detection2DArray':Legacy,
             'mongla_interfaces/msg/DetectionFrame':Envelope}
    u=ModuleType('rosidl_runtime_py.utilities');u.get_message=classes.__getitem__
    r=ModuleType('rclpy.serialization')
    seen=[]
    def decode(data, cls):seen.append(cls);return data
    r.deserialize_message=decode
    monkeypatch.setitem(sys.modules,'rosidl_runtime_py.utilities',u)
    monkeypatch.setitem(sys.modules,'rclpy.serialization',r)
    reader=N(get_all_topics_and_types=lambda:[N(name='/det',type=typename)])
    return RecordedDetections(reader),seen,classes


def test_legacy_bag_keeps_legacy_type_and_has_no_invented_provenance(monkeypatch):
    decoder,seen,classes=make_decoder(monkeypatch,'vision_msgs/msg/Detection2DArray')
    legacy=N(detections=[])
    assert decoder.decode('/det',legacy) is legacy
    assert seen==[classes['vision_msgs/msg/Detection2DArray']]
    assert not hasattr(legacy,'generation')


def test_new_bags_skip_reset_and_refuse_mixed_model_populations(monkeypatch):
    decoder,seen,classes=make_decoder(monkeypatch,'mongla_interfaces/msg/DetectionFrame')
    def msg(gen,observed=True):return N(observed=observed,producer_id='p',generation=gen,model_identity='gate',detections=[])
    assert decoder.decode('/det',msg(1,False)) is None
    assert decoder.decode('/det',msg(1)).observed
    with pytest.raises(ValueError,match='spans detector generations'):
        decoder.decode('/det',msg(2))
    assert all(c is classes['mongla_interfaces/msg/DetectionFrame'] for c in seen)


def test_unknown_recorded_schema_is_not_guessed(monkeypatch):
    decoder,_,_=make_decoder(monkeypatch,'unknown/msg/Array')
    with pytest.raises(ValueError,match='unsupported recorded'):
        decoder.decode('/det',b'bytes')
