"""A Ctrl-C that arrives twice stops a node cleanly.

A terminal Ctrl-C reaches every process of a launch twice: the terminal
signals the process group and `ros2 launch` forwards its own. On Kutum
(2026-11-19) the second landed inside `destroy_node()`: every Python node of
`vision_pi` printed a KeyboardInterrupt traceback and exited -2, and the
detector was interrupted inside the Hailo VDevice's `__exit__`. The teardown
now starts with `spin.deaf_to_ctrl_c()`. These tests hold the helper's
behaviour and that every spinning node calls it before tearing down: the
manager too, whose disarm confirmation the second Ctrl-C interrupted (#533).
"""
import os
import re
import signal
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / 'mongla_runtime'))

# Every spinning `main` in the workspace is held, found by reading the source,
# so a new node cannot be missed by a list. Exempt only the operator utilities
# run alone from a terminal: no `ros2 launch` forwards a second SIGINT to them.
TERMINAL_ONLY = {
    'mongla_vision/mongla_vision/utils/check_pipeline.py',
    'mongla_vision/mongla_vision/utils/check_thrust.py',
    'mongla_vision/mongla_vision/utils/check_tracker.py',
    'mongla_vision/mongla_vision/utils/display_node.py',
    'mongla_vision/mongla_vision/utils/switch_camera.py',
    'mongla_vision/mongla_vision/utils/water_check.py',
}


def _spinning_mains():
    for path in sorted(SRC.glob('*/*/**/*.py')):
        rel = path.relative_to(SRC).as_posix()
        if '/test/' in f'/{rel}' or rel in TERMINAL_ONLY:
            continue
        src = path.read_text()
        if '\ndef main' in src and '.spin' in src[src.index('\ndef main'):]:
            yield rel, src


NODES = [rel for rel, _ in _spinning_mains()]

def test_after_the_call_a_ctrl_c_does_not_raise():
    from mongla_runtime.spin import deaf_to_ctrl_c
    before = signal.getsignal(signal.SIGINT)
    try:
        deaf_to_ctrl_c()
        os.kill(os.getpid(), signal.SIGINT)      # would raise KeyboardInterrupt
    finally:
        signal.signal(signal.SIGINT, before)


def test_the_discovery_finds_the_nodes_that_matter():
    # A glob that found nothing would pass the test below vacuously.
    for rel in ('mongla_manager/mongla_manager/auv_manager_node.py',
                'mongla_vision/mongla_vision/detector_node.py',
                'mongla_batighor/mongla_batighor/helm.py',
                'mongla_localization/mongla_localization/localization_node.py'):
        assert rel in NODES, rel
    for rel in TERMINAL_ONLY:
        assert (SRC / rel).exists(), f'{rel}: exempted but gone; drop it'


def test_every_node_goes_deaf_before_it_tears_down():
    for rel, src in _spinning_mains():
        main = src[src.index('\ndef main'):]
        m = re.search(r'\n(\s+)finally:\n((?:\1\s+.*\n|\s*\n)+)', main)
        assert m, f'{rel}: main has no finally'
        first = [ln.strip() for ln in m.group(2).splitlines() if ln.strip()
                 and not ln.strip().startswith(('#', 'from ', 'import '))][0]
        assert first.startswith('deaf_to_ctrl_c()'), (
            f'{rel}: the teardown starts with {first!r}; a second Ctrl-C would land inside it')


def test_no_launched_node_spins_an_executor_by_hand():
    # `spin()` and `spin_executor()` know every form a Ctrl-C takes on Jazzy;
    # a hand-written `ex.spin()` caught only some, and the manager exited 1 on
    # the RCLError form after a clean disarm (#533).
    for rel, src in _spinning_mains():
        main = src[src.index('\ndef main'):]
        hand = re.findall(r'\n\s*(?!rclpy\.)\w+\.spin\(\)', main)
        assert not hand, f'{rel}: {hand}; use mongla_runtime.spin.spin_executor'
