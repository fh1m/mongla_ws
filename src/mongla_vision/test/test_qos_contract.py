"""Every end of every vision link, checked against the rule the middleware uses.

Why this file exists
--------------------
A RELIABLE subscriber against a BEST_EFFORT publisher receives NOTHING. rclpy
logs one warning at construction and is silent afterwards, so the symptom is a
node that starts clean, reports healthy, and never gets a message.

It has happened twice on the same topic. When `image_raw` became a BEST_EFFORT
mailbox, five subscribers were updated and one was missed -- `vision_state`,
the CONTROL HOST -- whose frame counter then sat at 0 for ever. And
`preflight.wait_vision_state_ready` gated on exactly that counter, so every
mission's first vision verb burned its full 10 s timeout and reported "did not
pass within 10s", which reads as a slow pipeline rather than a QoS mismatch.

The comment warning about this was already present, in FIVE files. So the
mechanism is not another comment: it is `mongla_vision.qos`, one table both
ends import, plus these tests.

Two layers, deliberately:
  * the PAIRINGS, computed -- so a future policy change is checked, not eyeballed
  * a SOURCE SCAN -- so a new file that constructs its own QoSProfile for one of
    these topics is caught rather than quietly bypassing the table
"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mongla_vision import qos                                    # noqa: E402

SRC = Path(__file__).resolve().parents[2]          # .../src


# --------------------------------------------------------------------------- #
#  The compatibility rule itself
# --------------------------------------------------------------------------- #

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402


# The rule the middleware applies, kept here because only the guard needs it:
# the publisher must offer at least what the subscriber requests.
# Weakest-to-strongest. A publisher satisfies a subscriber when it offers a
# policy at least as strong as the one requested.
_RELIABILITY_RANK = {ReliabilityPolicy.BEST_EFFORT: 0,
                     ReliabilityPolicy.RELIABLE:    1}
_DURABILITY_RANK  = {DurabilityPolicy.VOLATILE:        0,
                     DurabilityPolicy.TRANSIENT_LOCAL: 1}


def is_compatible(pub: QoSProfile, sub: QoSProfile) -> bool:
    """True when a subscriber with `sub` will receive from a publisher `pub`.

    Depth plays no part -- it is a local queue size, not a contract, and a
    mismatch there costs latency rather than delivery.
    """
    try:
        return (_RELIABILITY_RANK[pub.reliability]
                >= _RELIABILITY_RANK[sub.reliability]
                and _DURABILITY_RANK[pub.durability]
                >= _DURABILITY_RANK[sub.durability])
    except KeyError:
        # SYSTEM_DEFAULT / UNKNOWN resolve in the middleware, not here. Say so
        # rather than answering True and being believed.
        raise ValueError(
            f'cannot compare non-concrete QoS: pub={pub.reliability}/'
            f'{pub.durability} sub={sub.reliability}/{sub.durability}')


def test_best_effort_publisher_cannot_feed_a_reliable_subscriber():
    """THE bug, stated as an assertion. If this ever returns True, every other
    test in this file is meaningless."""
    assert not is_compatible(qos.IMAGE, qos.DETECTIONS)


def test_a_reliable_publisher_does_feed_a_best_effort_subscriber():
    """The other direction is fine -- the publisher offers more than asked."""
    assert is_compatible(qos.DETECTIONS, qos.IMAGE)


def test_a_volatile_publisher_cannot_feed_a_transient_local_subscriber():
    """Durability is the second axis, and it is the one that silently cost the
    console its class chips."""
    assert not is_compatible(qos.DETECTIONS, qos.LATCHED)
    assert is_compatible(qos.LATCHED, qos.DETECTIONS)


def test_an_unresolved_policy_raises_rather_than_answering_true():
    """SYSTEM_DEFAULT resolves in the middleware, not here. Answering `True`
    for something we cannot evaluate is how a checker becomes a rubber stamp."""
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    bad = QoSProfile(depth=1, reliability=ReliabilityPolicy.SYSTEM_DEFAULT)
    with pytest.raises(ValueError):
        is_compatible(bad, qos.IMAGE)


# --------------------------------------------------------------------------- #
#  The links we actually run
# --------------------------------------------------------------------------- #
#   topic                 publisher          subscribers
_LINKS = [
    ('image_raw',      qos.IMAGE,       [qos.IMAGE]),
    ('image_debug',    qos.DEBUG_IMAGE, [qos.DEBUG_IMAGE, qos.IMAGE]),
    ('camera_info',    qos.CAMERA_INFO, [qos.CAMERA_INFO, qos.DETECTIONS, qos.IMAGE]),
    ('detections',     qos.DETECTIONS,  [qos.DETECTIONS, qos.IMAGE]),
    ('tracks',         qos.DETECTIONS,  [qos.DETECTIONS]),
    ('classes_filter', qos.LATCHED,     [qos.LATCHED, qos.DETECTIONS]),
]


@pytest.mark.parametrize('topic,pub,subs', _LINKS, ids=[l[0] for l in _LINKS])
def test_every_declared_link_delivers(topic, pub, subs):
    for sub in subs:
        assert is_compatible(pub, sub), (
            f'{topic}: publisher {pub.reliability}/{pub.durability} cannot '
            f'feed subscriber {sub.reliability}/{sub.durability}')


def test_image_is_a_mailbox_not_a_queue():
    """Depth 1 is load-bearing, not a default. A full V4L2 queue was measured
    holding the OLDEST frames -- 396 ms of staleness -- because something
    treated a frame stream as a backlog. `qos_profile_sensor_data` is depth 5
    and is NOT a substitute."""
    from rclpy.qos import ReliabilityPolicy, qos_profile_sensor_data
    assert qos.IMAGE.depth == 1
    assert qos.IMAGE.reliability == ReliabilityPolicy.BEST_EFFORT
    assert qos_profile_sensor_data.depth != qos.IMAGE.depth


def test_calibration_is_latched():
    """A subscriber that joins after the camera must still receive K, or every
    pixel->bearing conversion silently falls back to a guessed FOV."""
    from rclpy.qos import DurabilityPolicy
    assert qos.CAMERA_INFO.durability == DurabilityPolicy.TRANSIENT_LOCAL


# --------------------------------------------------------------------------- #
#  The source scan -- catches a new file that bypasses the table
# --------------------------------------------------------------------------- #
_GUARDED = ('image_raw', 'image_debug', 'camera_info', 'detections',
            'tracks', 'classes_filter')

# Files allowed to hand-roll a profile for a guarded topic, each with a reason.
_EXEMPT = {
    # sim/replay source: a dropped frame there is a LOST SAMPLE, not a stale
    # one, so depth 5 is deliberate. Still BEST_EFFORT, so still compatible.
    'cameras/ros_topic.py',
}


def _guarded_calls(path: Path):
    """Yield (lineno, text) for create_publisher/create_subscription calls that
    name a guarded topic. Parsed, not pattern-matched: a regex anchored at the
    line's end skipped a call followed by a comment (issue #381)."""
    import ast
    text = path.read_text()
    for node in ast.walk(ast.parse(text)):
        if not isinstance(node, ast.Call):
            continue
        f = node.func
        name = f.attr if isinstance(f, ast.Attribute) else getattr(f, 'id', '')
        if name not in ('create_publisher', 'create_subscription'):
            continue
        call = ast.get_source_segment(text, node) or ''
        if not any(f'/{t}' in call or f"'{t}'" in call for t in _GUARDED):
            continue
        yield node.lineno, ' '.join(call.split())


def test_no_file_hand_rolls_a_qos_for_a_guarded_topic():
    offenders = []
    for path in sorted(SRC.rglob('*.py')):
        if '/test/' in str(path) or '/build/' in str(path):
            continue
        rel = str(path)
        if any(rel.endswith(e) for e in _EXEMPT):
            continue
        for lineno, call in _guarded_calls(path):
            if 'QoSProfile(' in call or 'qos_profile_sensor_data' in call:
                offenders.append(
                    f'{path.relative_to(SRC)}:{lineno}  {call[:110]}')
    assert not offenders, (
        'these construct their own QoS for a topic mongla_vision.qos owns; '
        'import the shared profile instead:\n  ' + '\n  '.join(offenders))


def test_the_control_host_does_not_subscribe_to_raw_images():
    """`vision_state` is the CONTROL host. It steers on detections and has no
    use for pixels; subscribing costs a full-frame deserialisation per message
    on the machine that owes a 50 Hz loop. It also used to be the one broken
    QoS pairing in the tree."""
    vs = SRC / 'mongla_manager' / 'mongla_manager' / 'vision_state.py'
    # Match the CALL, not the word -- the file explains this fix in a comment,
    # and a substring search on 'image_raw' fires on the explanation.
    raw = [f'{n}: {c}' for n, c in _guarded_calls(vs) if 'image_raw' in c]
    assert not raw, 'vision_state subscribes to image_raw again:\n  ' + \
        '\n  '.join(raw)


def test_the_scan_would_notice_a_new_offender(tmp_path):
    """The guard the guard needs. A source scan that matches nothing passes for
    free, which is exactly how the `_srot_drive` grep stayed green through the
    change it existed to catch."""
    bad = tmp_path / 'offender.py'
    bad.write_text(
        "node.create_subscription(\n"
        "    Image, f'{ns}/image_raw', cb,\n"
        "    QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))\n")
    found = [c for _, c in _guarded_calls(bad) if 'QoSProfile(' in c]
    assert found, 'the scan does not detect a hand-rolled QoS on a guarded topic'


def test_a_comment_after_the_call_does_not_hide_it(tmp_path):
    """Issue #381."""
    bad = tmp_path / 'offender.py'
    bad.write_text(
        "node.create_subscription(Image, '/x/image_raw', cb,\n"
        "    QoSProfile(depth=5))  # tuned on the bench\n")
    assert [c for _, c in _guarded_calls(bad) if 'QoSProfile(' in c]
