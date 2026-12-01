"""Every topic a shipped Foxglove/Lichtblick layout plots must be one we publish.

A layout pointing at a renamed topic shows an empty panel at the pool, which
looks exactly like a dead sensor.
"""
import json
import pathlib
import re

import pytest

from mongla_batighor.seat import CAMERAS
from mongla_vision.capture_roles import ROLES as CAPTURE_ROLES

_SRC = pathlib.Path(__file__).resolve().parents[2]
_LAYOUTS = sorted((_SRC / 'mongla_batighor' / 'layouts').glob('*.json'))
_CAMERA_SOURCE = _SRC / 'mongla_vision' / 'mongla_vision' / 'camera_node.py'


def _published():
    text = '\n'.join(p.read_text(errors='ignore') for p in _SRC.rglob('*.py')
                     if '/test/' not in str(p))
    return text


def _topics(layout):
    found = set()
    for cfg in layout['configById'].values():
        image = cfg.get('imageMode', {})
        for v in [cfg.get('topicPath'), cfg.get('topicToRender'), image.get('imageTopic')] \
                + list(image.get('annotations', {})) \
                + [p['value'] for p in cfg.get('paths', [])]:
            if v:
                found.add(v.split('.', 1)[0])
    return found


def _capture_publisher(topic, camera_source):
    """Resolve capture_three's roles only against the camera node's publishers.

    A physical right camera does not imply a right semantic detector, so using
    every generic `{ns}` publisher for that role would hide a real missing node.
    """
    prefix = '/mongla/vision/'
    if not topic.startswith(prefix):
        return False
    role, _, leaf = topic[len(prefix):].partition('/')
    if role not in CAPTURE_ROLES or not leaf:
        return False
    return bool(re.search(
        rf"create_publisher\(\s*[\w.]+\s*,\s*f'{{ns}}/{re.escape(leaf)}'\s*,",
        camera_source))


@pytest.mark.parametrize('path', _LAYOUTS, ids=lambda p: p.name)
def test_every_layout_topic_is_published_somewhere(path):
    src = _published()
    camera_source = _CAMERA_SOURCE.read_text()
    layout = json.loads(path.read_text())
    for topic in _topics(layout):
        if topic.startswith('/mongla/move/_action'):
            continue                                    # the action server's own
        if _capture_publisher(topic, camera_source):
            continue
        # Matched on the last two segments, since 'compressed' alone names
        # every image topic. A camera's own topics are built from `{ns}`.
        cam, leaf = topic.rsplit('/', 2)[-2:]
        literal = topic in src
        alts = [rf"f'[^']*/{re.escape(cam)}/{re.escape(leaf)}'"]
        if cam in CAMERAS:
            alts.append(rf"f'[^']*{{ns(?:_out)?}}/{re.escape(leaf)}'")
        # A solver variant publishes `<base>_<variant>` (pnp_node.py), and a
        # launch file passes the variant by name.
        if cam in CAMERAS and '_' in leaf:
            base, var = leaf.rsplit('_', 1)
            if re.search(rf"{{ns}}/{re.escape(base)}' \+ \(f'_{{variant}}'", src) \
                    and re.search(rf"'variant':\s*'{re.escape(var)}'", src):
                alts.append('.')
        templated = any(re.search(a, src) for a in alts)
        assert literal or templated, f'{path.name}: nothing publishes {topic}'


def test_capture_role_discovery_requires_a_real_camera_publisher():
    src = _CAMERA_SOURCE.read_text()
    for role in CAPTURE_ROLES:
        assert _capture_publisher(f'/mongla/vision/{role}/capture_metadata', src)
    topic = '/mongla/vision/forward_right/capture_metadata'
    renamed = src.replace("f'{ns}/capture_metadata'", "f'{ns}/removed_capture_metadata'")
    assert renamed != src
    assert not _capture_publisher(topic, renamed)
    assert not _capture_publisher(topic, "# f'{ns}/capture_metadata'")
    assert not _capture_publisher('/mongla/vision/unconfigured/capture_metadata', src)
    assert not _capture_publisher('/mongla/vision/forward_right/detections', src)


def test_the_layouts_are_found():
    # A moved folder parametrizes the test above over nothing, and passes.
    assert len(_LAYOUTS) >= 5, _LAYOUTS


# std_msgs types carry no header. Lichtblick 1.30 plots a path by its header
# stamp unless the path says `receiveTime`, so a plot of one of these topics
# without it stays empty while the topic publishes (seen on Kutum, 2026-11-12,
# the `flow` layout's distance and quality plots).
_HEADERLESS = ('Float32', 'Float64', 'UInt8', 'Int32', 'Bool', 'String',
               'Float32MultiArray', 'Float64MultiArray')


def _headerless(src, topic):
    # An action's feedback message (goal id and feedback) has no header: the
    # pixel-error plots read /mongla/move/_action/feedback and drew nothing
    # by header stamp (found by mutation, 2026-11-21).
    if topic.endswith('/_action/feedback'):
        return True
    # On the last two segments, as above: the leaf alone let a calibration's
    # `{NS}/state` (a String) pass for /mongla/state (stamped).
    parent, leaf = topic.rsplit('/', 2)[-2:]
    names = [rf"f?'[^']*/{re.escape(parent)}/{re.escape(leaf)}'"]
    if parent in ('forward', 'downward'):
        names.append(rf"f'[^']*{{ns}}/{re.escape(leaf)}'")
    kinds = '|'.join(_HEADERLESS)
    return any(re.search(rf"create_publisher\(\s*(?:{kinds})\s*,\s*{n}", src)
               for n in names)


@pytest.mark.parametrize('path', _LAYOUTS, ids=lambda p: p.name)
def test_a_plot_of_a_headerless_topic_is_stamped_on_arrival(path):
    src = _published()
    for name, cfg in json.loads(path.read_text())['configById'].items():
        for p in cfg.get('paths', []):
            topic = p['value'].split('.', 1)[0]
            if _headerless(src, topic):
                assert p.get('timestampMethod') == 'receiveTime', (
                    f'{path.name} {name}: {topic} has no header, so this plot '
                    f'draws nothing unless the path sets timestampMethod receiveTime')


def test_the_headerless_check_sees_a_headerless_topic():
    # A regex that matches nothing passes every layout above.
    src = _published()
    assert _headerless(src, '/mongla/vision/downward/flow_quality')
    assert not _headerless(src, '/mongla/vision/downward/velocity')
    assert not _headerless(src, '/mongla/state')
    assert _headerless(src, '/mongla/move/_action/feedback')
