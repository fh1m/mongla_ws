"""The bottom_track arc turns slowly enough for the board's control flow.

flow_frame refuses a control sample when the hull turned more than
CONTROL_FLOW_MAX_ROTATION_RAD inside its baseline. An arc faster than that
over the longest baseline flies on a starved estimator: the planned 15 deg/s
arc lost every control sample (owner's analysis, 2026-12-20).
"""
import math

from mongla_planner.missions import bottom_track
from mongla_vision.flow.flow_frame import (CONTROL_FLOW_MAX_BASELINE_S,
                                           CONTROL_FLOW_MAX_ROTATION_RAD)


def test_the_arc_rate_fits_every_control_baseline_with_margin():
    turned = math.radians(abs(bottom_track.ARC_RATE_DEG_S)) * CONTROL_FLOW_MAX_BASELINE_S
    assert turned <= 0.9 * CONTROL_FLOW_MAX_ROTATION_RAD, turned


def test_the_arc_still_turns_ninety_degrees():
    assert abs(abs(bottom_track.ARC_RATE_DEG_S) * bottom_track.ARC_S - 90.0) < 1.0


def test_a_fifteen_degree_arc_would_be_refused():
    turned = math.radians(15.0) * 0.12
    assert turned > CONTROL_FLOW_MAX_ROTATION_RAD


def test_the_fast_arc_turns_past_the_median_gate_and_ninety_degrees_back():
    """It exists to exercise control_flow_turns (measured-bars §135): every
    baseline of it turns past what the median path trusts."""
    turned = math.radians(abs(bottom_track.FAST_ARC_RATE_DEG_S)) * 0.12
    assert turned > CONTROL_FLOW_MAX_ROTATION_RAD
    assert abs(bottom_track.FAST_ARC_RATE_DEG_S * bottom_track.FAST_ARC_S + 90.0) < 1.0
