"""The composed detector's launcher refuses a parameter change it would ignore.

`mongla_detector_dual` copies its parameters into the nodes it starts, once.
A later `ros2 param set /mongla_detector_dual paused false` used to answer
"Set parameter successful" and change nothing: the detector that runs is
`/mongla_detector_forward`, and it kept logging PAUSED (Kutum, 2026-12-09).
"""
import pytest

from mongla_vision import detector_dual_node as dn


def test_the_reason_names_the_node_that_holds_it():
    why = dn.runtime_set_refusal(['paused'])
    assert '/mongla_detector_forward' in why and 'paused' in why


def test_a_live_set_is_refused():
    rclpy = pytest.importorskip('rclpy')
    from rclpy.parameter import Parameter
    rclpy.init()
    try:
        node = dn._Launcher()
        try:
            result = node.set_parameters([Parameter('paused', value=False)])[0]
            assert not result.successful and 'mongla_detector_forward' in result.reason
            assert node.get_parameter('paused').value is dn._DEFAULTS['paused']
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
