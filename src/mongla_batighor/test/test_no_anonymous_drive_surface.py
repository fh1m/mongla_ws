"""Installed bridge/layouts must offer only the operator-attributed Helm path."""
import ast
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_browser_cannot_publish_anonymous_drive_topics():
    tree = ast.parse((ROOT/'launch/batighor.launch.py').read_text())
    limits = next(ast.literal_eval(n.value) for n in tree.body
                  if isinstance(n, ast.Assign)
                  and any(isinstance(t, ast.Name) and t.id == 'BRIDGE_LIMITS' for t in n.targets))
    assert 'clientPublish' not in limits['capabilities']
    assert limits['client_topic_whitelist'] == ['^$']
    assert limits['service_whitelist'] == ['^/mongla/batighor/helm$']


def test_all_shipped_helm_layout_copies_keep_named_commands_and_remove_anonymous_pad():
    for directory in (ROOT/'layouts', ROOT/'layouts/layouts'):
        for name in ('helm', 'command', 'batighor', 'batighor_pilot'):
            config = json.loads((directory/f'{name}.json').read_text())['configById']
            assert not any(key.startswith('Teleop!') for key in config)
            assert any(k in key for k in ('ControlCenter!', 'Command!', 'Helm!') for key in config)
