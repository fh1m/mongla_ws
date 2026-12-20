"""A published topic nobody reads, and a subscription nobody feeds.

The third sweep, and the last one that was not enforced. Three of the four
reachability sweeps already fail the build: modules
(`test_no_capability_is_built_and_unreachable`), functions
(`test_no_function_is_built_and_uncalled`) and shipped constants
(`test_shipped_constants_match_the_ledger`). Topics were a report nobody had to
read, and reports get read once.

This cannot be a zero-tolerance check, and pretending otherwise would make it
useless. A published topic with no in-graph subscriber is often a DIAGNOSTIC —
the CLI, Foxglove, a bag and an operator are all real consumers the scanner
cannot see. A subscription with no in-graph publisher is usually fed by the
BOARD or a driver. So the bar is not "zero", it is **"no new ones"**: the
known set is listed here with the consumer or producer named, and anything
outside it fails.

That is exactly how the last real finding surfaced. `/target_pose_fused`
sat on the published-and-unread list three separate times and was written up
as "genuinely unread" in a tool comment — until someone checked and found
`MonglaMission._wait_fused_pose` subscribing to it through a VARIABLE, which
the regex could not see. The sweep was wrong, the list was stale, and nothing
forced the recheck.
"""
from __future__ import annotations

import pathlib
import re
import subprocess
import sys

_ROOT = pathlib.Path(__file__).resolve().parents[3]
_TOOL = _ROOT / 'tools' / 'ci' / 'topic_wiring_sweep.py'

# Published with no in-graph subscriber -> the consumer that DOES read it.
PUBLISHED_UNREAD = {
    '/capture_metadata':
        'capture provenance for a human: Batighor Inspect places a RawMessages '
        'panel for each configured camera (views.py, inspect). The browser '
        'subscribes while that view is open; the camera publishes only when '
        'watched. test_views.py verifies each camera has a placed consumer.',
    '/anchor_decomposition':
        'a DIAGNOSTIC. The anchor\'s rotation and scale, published beside the '
        'lock so a consumer can fuse them; nothing is forced to. Read on a '
        'scorecard and in Foxglove.',
    '/mongla/esc_rpm':
        'operator telemetry. 958/958 frames read exactly 0 with nothing '
        'attached, so it is watched by a human rather than acted on.',
    '/mongla/esc_temp':
        'operator telemetry: each ESC\'s temperature, NaN where it has not '
        'reported. Read by Batighor (the Thrust panel, last reading with its '
        'age) and by the review from the bag; the board warns on its own limit '
        '(FS_ESC_TEMP, srot #201), so nothing in the graph acts on it.',
    '/mongla/flow_path':
        'operator telemetry: the track the downward camera and the board '
        'heading alone say the hull drove since it last armed '
        '(mongla_control/flow_path.py). Read by Batighor\'s Track instrument '
        'in the Flow view and by the bottom-tracking review from the bag; the '
        'localization filter fuses the flow itself, so nothing in the graph '
        'acts on this copy.',
    '/mongla/flow_path/status':
        'operator telemetry: the flow path\'s length, distance from the start, '
        'blind time and holes, and whether the lever arm was removed. Read by '
        'Batighor\'s Track instrument; nothing acts on it.',
    '/mongla/pos_hold':
        'operator telemetry: which point a flow hold holds (anchor ID, '
        'reacquisitions, state, loss cause, sigma; srot PH_V/PH_STAT). Read by '
        'tools/pool/bottom_track_score.py from the bag; pause reads the same '
        'reports from fc.hold_reports_since, not from this topic.',
    '/mongla/hold_score':
        'operator telemetry: the last 20 s of the board\'s CTRL_TRACE scored '
        'against the water bars (mongla_control/hold_score.py). Read by '
        'Batighor\'s Hold instrument in the Thrust view and judged by the crew '
        'between dives; the review scores the same bars from the tlog. Nothing '
        'in the graph acts on it.',
    '/mongla/safety':
        'operator telemetry: leak, kill and the barometer as tri-states '
        '(node_telemetry.safety_of). Read by Batighor (the Vehicle tab\'s '
        'Indicator lamps), watched by a human.',
    '/mongla/command_frame':
        'operator telemetry: each vision command\'s frame-to-command (bead a2c), '
        'read by Batighor\'s chain node only while someone watches the Chain '
        'view, and plotted there; nothing acts on it.',
    '/mongla/velocity_uplink':
        'operator telemetry: the body velocity successfully sent to SROT, '
        'plotted alongside flow and filter velocity in the Batighor Flow '
        'tab (views.py). Board receipt is a separate measurement.',
    '/mongla/velocity_uplink/status':
        'operator telemetry: the velocity sender state and refusal reason, '
        'shown in the Batighor Navigation aiding strip (views.py).',
    '/annotations':
        'what the vision stack sees, for a human: mongla_batighor/overlay.py '
        'publishes it and Lichtblick\'s image panel draws it over the '
        'camera\'s JPEG (layouts/*.json name it; test_layouts.py holds that). '
        'Built only while someone watches.',
    '/flow_annotations':
        'the flow node\'s tracked point pairs, for a human: overlay.py turns '
        '`flow_tracks` into them and Batighor\'s `flow` layout draws them '
        'over the downward camera. Built only while someone watches.',
    '/floor_read':
        'where on the picture the tile grating and the lane line were read '
        '(flow/floor_read.py), as data. mongla_batighor/overlay.py reads it '
        'while someone watches (`Watched`) and draws /floor_annotations; the '
        'flow node builds it only while it has a subscriber.',
    '/floor_annotations':
        'the floor read drawn for a human: every grout line and the lane '
        'centreline over the downward camera, in Batighor\'s cockpit, flow '
        'and mission views. Built only while someone watches.',
    '/mongla/batighor/course':
        'for a human: the course file a run uses (pool outline, props, '
        'soundings), from mongla_batighor/course.py, latched; the Map and '
        'Localization map instruments draw it.',
    '/flow_tracks':
        'the tracked pairs as data. mongla_batighor/overlay.py reads it, but '
        'subscribes only while someone watches (`Watched`, a table of '
        'subscriptions this sweep cannot see), and draws /flow_annotations.',
    '/undistorted/compressed':
        'a running calibration\'s preview with its current fit applied, for '
        'a human: Batighor\'s `calibrate` layout shows it beside the raw '
        'picture, so straight edges show whether the fit is right. Built '
        'only while someone watches.',
    '/mongla/batighor/stages':
        'for a human: which perception stages have a publisher, per camera, '
        'from mongla_batighor/overlay.py once a second; the Vision instrument '
        '(panels/instruments/extension.js, STAGES_TOPIC) draws it.',
    '/mongla/batighor/chain':
        'for a human: each chain stage\'s rate and age, from '
        'mongla_batighor/chain.py twice a second; the Chain instrument '
        '(panels/instruments/extension.js) draws it.',
    '/mongla/mission/countdown':
        'for a human: the untether countdown, from a mission\'s countdown() '
        '(mongla_planner/dsl_report.py) once a second, latched; the Vitals '
        'instrument (panels/instruments/extension.js, countdownOf) draws it.',
    '/mongla/batighor/log_tail':
        'for a human: the helm\'s last 200 log lines as one latched message, '
        'from mongla_batighor/helm.py, so a browser that joins late sees '
        'them; the Control Center\'s log (panels/control/extension.js, LOG) '
        'draws it.',
    '/mongla/mission/source':
        'for a human: the running mission\'s file, latched by the runner '
        '(mongla_planner/mission.py, MissionText); the MissionText instrument '
        '(panels/instruments/extension.js) shows it in Batighor\'s mission view.',
    '/mongla/mission/line':
        'for a human: the line of the mission\'s file that sent each verb, '
        'latched by the runner (mission.py, MissionText); the MissionText '
        'instrument marks it.',
    '/hud':
        'each camera\'s caption (model, rate, lateness, paused or silent), from '
        'mongla_batighor/overlay.py: the captions under the pictures '
        '(panels/instruments/extension.js, hudTopic) draw it, and chain.py '
        'reads it for a paused detector.',
    '/mongla/batighor/pool_scene':
        'for a human: the course in 3D, from mongla_batighor/course.py, '
        'latched; Lichtblick\'s 3D panel draws it (views.py, scene()).',
    '/mongla/batighor/scene':
        'for a human: the demand as an arrow on the hull, from '
        'mongla_batighor/overlay.py (demand_scene), built only while someone '
        'watches; Lichtblick\'s 3D panel draws it (views.py, scene()).',
    '/mongla/localization/aiding':
        'a DIAGNOSTIC of which aiding sources the filter accepted. Read in a '
        'bag after a run, never in the loop.',
    '/mongla/flow/height_source':
        'read by the mission RUNNER process (mongla_planner/preflight.py), '
        'which refuses to start a mission while it says none.',
}

# Subscribed with no in-graph publisher -> what actually feeds it.
SUBSCRIBED_UNFED = {
    '/mongla/doing':
        'published by the manager through `doing.TOPIC`, a constant the '
        'scanner cannot resolve; the mongla-up dashboard (dash.py) reads it.',
    '/rosout':
        'published by rclpy for every node; the mongla-up dashboard shows it '
        'as the filtered log.',
    '/mongla/batighor/teleop':
        'published by a browser: Lichtblick\'s Teleop panel, through the '
        'bridge\'s client_topic_whitelist (batighor.launch.py); helm.py reads it.',
    '/target_pose':
        'published by `pnp_node`, whose topic name is built with a variant '
        'suffix the scanner cannot resolve. Real, and launched.',
    '/parameter_events':
        'published by rclpy for every node (each parameter set or declared); '
        'the Batighor overlay reads each detector\'s `paused` from it.',
}


def _sweep():
    r = subprocess.run([sys.executable, str(_TOOL)],
                       capture_output=True, text=True, cwd=_ROOT)
    assert r.returncode == 0, r.stdout + r.stderr
    pub, sub, section = set(), set(), None
    for line in r.stdout.splitlines():
        if 'PUBLISHED' in line:
            section = pub
        elif 'SUBSCRIBED' in line:
            section = sub
        elif section is not None:
            m = re.match(r'\s+(/\S+)', line)
            if m:
                section.add(m.group(1))
    return pub, sub


def test_the_sweep_runs():
    """A guard whose tool moved silently stops guarding."""
    assert _TOOL.is_file()
    pub, sub = _sweep()
    assert pub or sub, 'the sweep found nothing at all -- did its regex break?'


def test_no_new_published_and_unread_topic():
    """The enforced half. A new row here means a capability publishes into
    the void -- the repo's oldest defect, one level up from the module sweep."""
    pub, _ = _sweep()
    new = pub - set(PUBLISHED_UNREAD)
    assert not new, (
        'topic(s) published with no in-graph reader and no entry here:\n  '
        + '\n  '.join(sorted(new)) +
        '\nName the consumer. If it is a diagnostic, add it above WITH the '
        'human or tool that reads it. If nothing reads it, it is not wired.')


def test_no_new_subscription_without_a_publisher():
    _, sub = _sweep()
    new = sub - set(SUBSCRIBED_UNFED)
    assert not new, (
        'topic(s) subscribed with no in-graph publisher and no entry here:\n  '
        + '\n  '.join(sorted(new)) +
        '\nName the producer -- the board, a driver, or a node whose topic '
        'string the scanner cannot resolve.')


def test_the_lists_shrink_rather_than_rot():
    """And the other direction. An entry here that the sweep no longer
    reports has been WIRED -- delete the row. Leaving it lets the next real
    one hide behind a stale exemption, which is how `/target_pose_fused`
    survived three passes."""
    pub, sub = _sweep()
    stale_pub = set(PUBLISHED_UNREAD) - pub
    stale_sub = set(SUBSCRIBED_UNFED) - sub
    assert not (stale_pub | stale_sub), (
        'these are no longer reported by the sweep -- they got wired, so '
        'remove them from this file:\n  '
        + '\n  '.join(sorted(stale_pub | stale_sub)))


def test_every_entry_names_its_consumer():
    """A bare exemption is an exemption nobody can challenge."""
    for name, why in {**PUBLISHED_UNREAD, **SUBSCRIBED_UNFED}.items():
        assert len(why) > 30, f'{name} has no stated consumer/producer'
