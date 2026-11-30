"""Adversarial receipt-age scoring, without ROS or a camera connected."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

PATH = Path(__file__).resolve().parents[1] / 'tools/bench/vision_latency_bench.py'
SPEC = importlib.util.spec_from_file_location('receipt_age_bench', PATH)
BENCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BENCH)


def frame(stamp_ns, observed=True):
    return NS(header=NS(stamp=NS(sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9),
                        frame_id='fixture_optical'), observed=observed,
              producer_id='fixture', generation=3, model_identity='fixture-model')


def session(cameras=('forward',), streams=('det',), seconds=1, warmup=0, budget=50):
    return BENCH._Session(cameras, streams, seconds, warmup, 10**9, budget)


def test_invalid_and_future_stamps_cannot_improve_age_percentiles():
    s = session()
    for i, stamp in enumerate((0, 3_000_000_000, 1_990_000_000, 1_900_000_000)):
        s.observe('forward', 'det', frame(stamp), 2_000_000_000, 1_000_000_000 + i * 10**6)
    report = s.report(2 * 10**9, 'completed')
    d = report['streams']['forward']['det']
    assert d['counts'] == {'valid_age': 2, 'invalid_clock': 1, 'future_stamp': 1, 'reset_envelope': 0}
    assert d['valid_age_ms']['median'] == 55
    assert d['valid_age_ms']['p99'] == 100
    assert d['over_age_budget'] == 1
    assert report['budget_status'] == 'failed_or_incomplete'
    assert len(d['samples']) == 4
    assert json.loads(json.dumps(report, allow_nan=False)) == report


def test_reset_is_not_an_empty_completed_inference():
    s = session()
    s.observe('forward', 'det', frame(1_990_000_000, observed=False), 2 * 10**9, 10**9)
    report = s.report(2 * 10**9, 'completed')
    d = report['streams']['forward']['det']
    assert d['counts']['reset_envelope'] == 1
    assert d['valid_age_ms'] is None
    assert d['observed_receipt_hz'] == 0
    assert report['budget_status'] == 'failed_or_incomplete'


def test_empty_detection_with_valid_envelope_is_still_an_observation():
    s = session()
    msg = frame(1_990_000_000)
    msg.detections = []
    s.observe('forward', 'det', msg, 2 * 10**9, 10**9)
    report = s.report(2 * 10**9, 'completed')
    assert report['budget_status'] == 'passed_observed_receipt_samples'
    assert report['streams']['forward']['det']['samples'][0]['generation'] == 3
    assert not report['physical_exposure_verified']
    assert not report['controller_consumption_measured']
    assert not report['clock_mapping_verified']


def test_interruption_uses_elapsed_duration_and_never_passes_a_full_run():
    s = session(seconds=60)
    for i in range(2):
        s.observe('forward', 'det', frame(1_990_000_000), 2 * 10**9, (1 + i) * 10**9)
    report = s.report(3 * 10**9, 'interrupted')
    assert report['measurement_seconds'] == 2
    assert report['streams']['forward']['det']['observed_receipt_hz'] == 1
    assert report['budget_status'] == 'failed_or_incomplete'


def test_warmup_deadline_and_missing_camera_remain_visible():
    s = session(cameras=('forward', 'downward'), warmup=1)
    for mono in (10**9, 2 * 10**9, 3 * 10**9):
        s.observe('forward', 'det', frame(1_990_000_000), 2 * 10**9, mono)
    report = s.report(4 * 10**9, 'completed')
    assert report['measurement_seconds'] == 1
    assert report['streams']['forward']['det']['counts']['valid_age'] == 1
    assert report['streams']['downward']['det']['valid_age_ms'] is None
    assert report['budget_status'] == 'failed_or_incomplete'


def test_no_budget_is_not_a_performance_pass():
    s = session(budget=None)
    s.observe('forward', 'det', frame(10**9), 2 * 10**9, 10**9)
    report = s.report(2 * 10**9, 'completed')
    assert report['budget_status'] == 'not_requested'
    assert report['streams']['forward']['det']['over_age_budget'] is None


def test_invalid_nsec_and_uninitialized_ros_clock_are_not_valid_ages():
    s = session()
    msg = frame(10**9)
    msg.header.stamp.nanosec = 10**9
    s.observe('forward', 'det', msg, 2 * 10**9, 10**9)
    s.observe('forward', 'det', frame(10**9), 0, 10**9 + 1)
    assert s.report(2 * 10**9, 'completed')['streams']['forward']['det']['counts']['invalid_clock'] == 2


@pytest.mark.parametrize('args', [
    ['--seconds', '0'], ['--seconds', 'nan'], ['--seconds', 'inf'],
    ['--warmup', '-1'], ['--max-age-ms', '0'], ['--max-age-ms', 'nan'],
    ['--cameras', ','], ['--streams', 'image,typo'],
])
def test_invalid_run_is_rejected_before_ros_is_initialized(args):
    with pytest.raises(SystemExit) as exc:
        BENCH.main(args)
    assert exc.value.code == 2
