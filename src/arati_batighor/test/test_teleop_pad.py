"""Legacy pad decoding is diagnostic only; shipped layouts use named requests."""
import json

from arati_batighor.operate import TELEOP_TOPIC, teleop_step
from arati_batighor import views


def test_each_key_is_one_short_step():
    assert teleop_step(1.0, 0.0)[0] == 'move_forward'
    assert teleop_step(-1.0, 0.0)[0] == 'move_back'
    assert teleop_step(0.0, 1.0) == ('yaw_left', json.dumps({'target': 15.0}))
    assert teleop_step(0.0, -1.0)[0] == 'yaw_right'
    assert teleop_step(0.0, 0.0) is None
    assert json.loads(teleop_step(1.0, 0.0)[1])['duration'] <= 1.0


def test_anonymous_pad_is_not_offered_by_the_generated_drive_view():
    assert TELEOP_TOPIC == '/arati/batighor/teleop'  # legacy diagnostic sink
    config = views.build('drive')['configById']
    assert not any(key.startswith('Teleop!') for key in config)


def test_the_buttons_only_send_verbs_open_to_everyone():
    from arati_batighor.crew import ANYONE
    for cmd in ('stop', 'surface', 'disarm'):
        kind, cfg = views.call(cmd, '#000000', '')
        assert kind == 'CallService' and json.loads(cfg['requestPayload'])['cmd'] in ANYONE
