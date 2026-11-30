# Accepted conf/max_det changes can be lost while a detector is loading

## Reproduced behavior

The asynchronous single-model loader can publish a ready detector with older scalar settings after the parameter callback has accepted newer values. This is separate from the class-filter install race fixed in the capture follow-up stack: that repair serializes `_pending_allowlist` with installation, but ordinary `conf` and `max_det` do not have an equivalent pending handoff.

At audited base `dbc61f00834e5c7dd194dc7eceac61355689df18` and after the three capture follow-up fixes, the real `_load_single_model_async` and `_on_parameter_change` methods produced:

```json
{"accepted": true, "loaded": {"conf": 0.45, "max_det": 100}, "requested": {"conf": 0.8, "max_det": 3}}
```

The fixture substitutes detector construction and ROS boundary types; it does not simulate Hailo timing or claim hardware execution. It forces a legal interleaving instead of relying on a probabilistic thread race.

## Cause and impact

1. The loader passes the launch/rebuild `conf` and `max_det` snapshot into `make_detector`.
2. While construction is in progress, `_det` is `None` and the single-model registry is empty.
3. A `conf` or `max_det` callback loops over no detectors, reports success, and retains no pending value for the new model.
4. The completed detector is installed using its older construction values.

The node can therefore acknowledge a stricter confidence threshold or smaller output cap while the model continues using the older values. Recovery reads parameters before starting reconstruction, which handles updates made before that snapshot; updates accepted during construction still encounter the same gap.

Source anchors:

- [Construction snapshot and install](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_vision/mongla_vision/detector_setup.py#L199-L258).
- [Confidence update iterates loaded models only](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_vision/mongla_vision/detector_setup.py#L501-L510).
- [Maximum detection count has the same handoff gap](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_vision/mongla_vision/detector_setup.py#L549-L557).
- [Recovery snapshots live parameters before rebuilding](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_vision/mongla_vision/detector_node.py#L466-L509).

## Deterministic regression to add

Using the small `_LoadingNode` / `_Detector` fixture in the class-filter handoff test, inject a scalar parameter callback from the fake constructor:

```python
def test_scalar_settings_accepted_during_load_reach_ready_model(monkeypatch):
    node = _LoadingNode()

    def construct(**kw):
        detector = _Detector(kw['class_allowlist'])
        detector.conf, detector.max_det = kw['conf'], kw['max_det']
        detector.update_conf = lambda value: setattr(detector, 'conf', value)
        detector.update_max_det = lambda value: setattr(detector, 'max_det', value)
        result = node._on_parameter_change([
            SimpleNamespace(name='conf', value=0.8),
            SimpleNamespace(name='max_det', value=3),
        ])
        assert result.successful
        return detector

    monkeypatch.setattr(S, 'make_detector', construct)
    node._apply_assoc_conf = lambda detector: None
    node._load_single_model_async(
        model_path='fixture', device='auto', conf=0.45, iou=0.5,
        imgsz=640, half=False, max_det=100,
        allowlist=node._pending_allowlist)
    assert (node._det.conf, node._det.max_det) == (0.8, 3)
```

The current implementation leaves `(0.45, 100)` at the final assertion. The executed observation fixture verified that exact outcome; the regression above expresses the desired contract. As a positive control, the same callback and detector protocol successfully apply `(0.8, 3)` after the model is installed.

## Acceptance

- An acknowledged live value either reaches the detector installed at the next ready boundary or is explicitly refused while loading; it cannot be silently lost.
- Cover updates during construction, between final settings and installation, and after installation, including recovery.
- Preserve per-model override precedence and the current association/acting-floor semantics.
- Review `assoc_conf` and `masks` at the same boundary, but do not label them reproduced by this scalar fixture: they have a later parameter read and need separate interleavings.
- Keep construction and accelerator configuration outside the short model publication lock; do not solve the race by holding that lock through a full model build.
- Run the regression under the existing ROS Humble and Jazzy CI. Hardware is not needed to prove this handoff bug.
