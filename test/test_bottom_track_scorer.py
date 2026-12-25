"""The bottom-tracking scorer passes the routes whose answer was chosen and fails
each wrong one, before any water run depends on it (measured-bars section 131)."""
import math
import sys

import pytest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'pool'))
import bottom_track_score as bts  # noqa: E402


def test_the_self_test_passes():
    assert bts.self_test() == 0


def test_a_scorer_that_ignores_the_heading_fails_its_self_test(monkeypatch):
    monkeypatch.setattr(bts, '_body', lambda dn, de, yaw: (dn, de))
    assert bts.self_test() == 1


def test_a_truth_file_with_the_wrong_number_of_legs_fails():
    run, truth = bts.synthetic()
    truth['legs'] = truth['legs'][:3]
    rows, _, ok = bts.score(run, truth)
    assert rows == [] and not ok


def test_the_mission_flies_the_legs_the_truth_template_names():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'arati_planner'))
    from arati_planner.missions import bottom_track
    legs = bottom_track.legs()
    assert len(legs) == 10
    assert {axis for _, axis, _ in legs} == {'surge', 'sway'}
    assert sum(1 for *_, turn in legs if turn) == 4
    assert bottom_track.ARC_S * bottom_track.ARC_RATE_DEG_S == 90.0
    end = bottom_track.CURVE_M / math.radians(bottom_track.CURVE_DEG)      # a quarter circle's radius
    assert f'"forward_m": {end:.2f}, "right_m": {end:.2f}, "curve"' in bottom_track.__doc__


def test_the_arc_is_scored_on_its_chord_and_kept_out_of_every_closure():
    run, truth = bts.synthetic()
    t_end = run['reports'][-1][0]
    n, e = run['path'][-1][1]
    yaw = run['yaw'][-1][1]
    run['goals'].append(('arc', t_end + 0.01, t_end + 0.02 * 200 + 0.3, bts.SUCCEEDED))
    for k in range(1, 300):                      # an arc after the loop: 0.9 m on
        t = t_end + 0.02 * k
        run['reports'].append((t, 'arc' if k < 200 else '', 'cruise' if k < 200 else ''))
        run['path'].append((t, (n + 0.9 * min(k, 200) / 200, e)))
        run['yaw'].append((t, yaw))
        run['blind'].append((t, 0.0))
    import math
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    truth['legs'].append({'forward_m': 0.9 * c, 'right_m': -0.9 * s_})
    truth['closures'] = [{'name': 'loop', 'legs': [1, 5]}]
    _, closures, ok = bts.score(run, truth)
    assert not ok and closures[0][0] == 'invalid'     # an arc may not close a loop
    truth['closures'] = [{'name': 'box', 'legs': [1, 4]}]
    rows, closures, ok = bts.score(run, truth)
    assert ok and closures[0][1] < closures[0][2]
    assert rows[4]['type'] == 'arc' and rows[4]['detour_m'] is None


def test_the_old_loop_legs_form_is_one_validated_closure():
    run, truth = bts.synthetic()
    del truth['closures']
    truth.update(closes=True, loop_legs=4)
    assert bts.score(run, truth)[2]
    truth['loop_legs'] = 5
    assert not bts.score(run, truth)[2]


def test_the_filters_track_is_reported_only_within_one_frame():
    run, truth = bts.synthetic()
    run['odom'] = [(t, (p[0], p[1], 'odom_ned')) for t, p in run['path']]
    rows, _, ok = bts.score(run, truth)
    assert ok and all(r['odom'] is not None for r in rows)
    assert abs(rows[0]['odom'][0] - rows[0]['flow'][0]) < 1e-9
    legs = bts.legs_from(run)
    t_mid = 0.5 * (legs[1]['t0'] + legs[1]['t1'])
    run['odom'] = [(t, (p[0], p[1], 'pool' if t > t_mid else 'odom_ned')) for t, p in run['path']]
    rows, _, _ = bts.score(run, truth)
    assert rows[1]['odom'] is None and rows[0]['odom'] is not None   # anchored mid-leg: not read


def test_every_translating_board_move_is_a_leg():
    """The board reports move_distance as 'distance'; a scorer without it cut no
    legs from the run. Every translating MV_TYPE name must be one, but 'target': it ends
    where the cameras see a prop, and nobody can tape that."""
    from arati_control.fc import srot_protocol as sp
    names = set(sp.MV_TYPE_NAMES.values())
    assert {'distance', 'forward', 'back', 'strafe_left', 'strafe_right', 'arc'} <= names
    assert names - {'turn', 'dive', 'stop', 'hold', 'style', 'target'} == set(bts.TRANSLATIONS)
    run = {'reports': [(0.0, 'distance', 'cruise'), (5.0, 'distance', 'done'),
                       (6.0, 'hold', 'cruise'), (9.0, 'hold', 'done'),
                       (10.0, 'distance', 'cruise'), (15.0, 'distance', 'done')],
           'goals': [('a', -0.1, 5.5, 'SUCCEEDED'), ('p', 5.9, 9.5, 'SUCCEEDED'),
                     ('b', 9.9, 15.5, 'SUCCEEDED')]}
    assert [leg['goal'] for leg in bts.legs_from(run)] == ['a', 'b']


def test_a_mode_change_just_before_a_leg_is_not_a_leg():
    """The leg's first report is stamped 20 ms before the action accepts it, inside the
    set_mode that bottom_track sends first (BUGS B-180)."""
    run = {'reports': [(0.05, 'distance', 'cruise'), (0.4, 'distance', 'cruise')],
           'goals': [('b382d477aa', 0.0, 0.07, 'SUCCEEDED'), ('9b4e5981bb', 0.07, 5.0, 'SUCCEEDED')],
           'verbs': {'b382d477': 'set_mode', '9b4e5981': 'move_distance'}}
    assert [leg['goal'] for leg in bts.legs_from(run)] == ['9b4e5981bb']


def test_the_oldest_sample_is_the_one_a_gap_leaves_not_the_slowest_to_arrive():
    run = {'reports': [(1.0, 'distance', 'cruise')], 'goals': [('a', 1.0, 3.0, 'ABORTED')],
           'camera': [(0.2, 0.1), (0.9, 0.8), (1.5, 1.4), (1.75, 1.59), (2.0, 1.8)]}
    assert bts.oldest_sample_s(run) == pytest.approx(0.7)      # 1.5, holding the one from 0.8
    assert bts.oldest_sample_s({**run, 'camera': []}) is None


def test_the_operators_recorder_keeps_everything_the_scorer_reads():
    import re
    script = (Path(bts.__file__).parent / 'pool_record.sh').read_text()
    for name in ('ALLOW_DEBUG', 'ALLOW_FULL'):
        allow = re.search(rf"^{name}='(.*)'$", script, re.M).group(1)
        assert [t for t in bts.WANTED if not re.search(allow, t)] == [], name


def test_a_real_bag_of_the_real_messages_is_read(tmp_path):
    """read_bag on an MCAP written with the messages the vehicle publishes. It read
    `AratiState.yaw`, which does not exist (`yaw_deg`), and every synthetic test
    passed because none of them went through a bag."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import PointStamped, TwistWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from arati_interfaces.msg import AratiState, MoveReport
    bag = tmp_path / 'run'
    w = rosbag2_py.SequentialWriter()
    try:
        w.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
               rosbag2_py.ConverterOptions('cdr', 'cdr'))
    except RuntimeError:
        pytest.skip('no mcap storage plugin')
    topics = {'/arati/move/_action/status': 'action_msgs/msg/GoalStatusArray',
              '/arati/move_report': 'arati_interfaces/msg/MoveReport',
              '/arati/flow_path': 'geometry_msgs/msg/PointStamped',
              '/arati/flow_path/status': 'std_msgs/msg/String',
              '/arati/state': 'arati_interfaces/msg/AratiState',
              '/arati/board_velocity': 'geometry_msgs/msg/TwistWithCovarianceStamped',
              '/arati/odom': 'nav_msgs/msg/Odometry',
              '/arati/doing': 'std_msgs/msg/String'}
    for i, (name, typ) in enumerate(topics.items()):
        try:                                   # jazzy numbers its topics
            meta = rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format='cdr')
        except TypeError:                      # humble does not
            meta = rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr')
        w.create_topic(meta)
    from action_msgs.msg import GoalStatus, GoalStatusArray
    for k in range(10):
        t = 1_000_000_000 * (k + 1)
        gs = GoalStatus(); gs.goal_info.goal_id.uuid = [7] * 16
        gs.goal_info.stamp.sec = 1; gs.status = 2 if k < 9 else 4
        arr = GoalStatusArray(); arr.status_list = [gs]
        rep = MoveReport(); rep.type = 'distance'; rep.phase = 'cruise' if k < 6 else 'done'
        pt = PointStamped(); pt.point.x = 0.1 * k
        st = String(); st.data = '{"blind_s": 0.0}'
        ms = AratiState(); ms.yaw_deg = 30.0
        bv = TwistWithCovarianceStamped(); bv.twist.twist.linear.x = 0.2
        od = Odometry(); od.header.frame_id = 'odom_ned'
        do = String(); do.data = '{"now": {"goal": "07070707", "verb": "move_distance"}, "recent": []}'
        for name, m in zip(topics, (arr, rep, pt, st, ms, bv, od, do)):
            w.write(name, serialize_message(m), t)
    del w
    run, _ = bts.read_bag(bag)
    assert len(run['reports']) == 10 and len(run['path']) == 10
    assert run['yaw'] and run['yaw'][0][1] == 30.0
    assert run['board'] and run['odom'] and run['blind']
    assert run['goals'] == [('07' * 16, 1.0, 10.0, 'SUCCEEDED')]
    assert run['verbs'] == {'07070707': 'move_distance'}
    legs = bts.legs_from(run)
    assert len(legs) == 1 and legs[0]['type'] == 'distance' and legs[0]['t1'] == 10.0


def test_hold_retakes_are_reported_from_pos_hold():

    holds = [(0.0, {'active': True, 'anchor': 1, 'reacquisitions': 0, 'loss': 'none'}),
             (5.0, {'active': True, 'anchor': 2, 'reacquisitions': 1, 'loss': 'uncertainty'}),
             (6.0, {'active': False})]
    assert bts.hold_summary(holds) == ([1, 2], 1, ['uncertainty'])
    assert bts.hold_summary([]) == ([], 0, [])


# Issue #813: four independent verdicts, so a good flow score cannot stand in for
# an arrival, a hold or a route it never measured.

def _planned(truth, scale=1.0):
    for leg in truth['legs']:
        leg['planned'] = {'forward_m': leg['forward_m'] / scale, 'right_m': leg['right_m'] / scale}
    truth['holds'] = [{'after_leg': k, 'drift_m': 0.01} for k in range(1, len(truth['legs']) + 1)]
    return truth


def _judge(run, truth):
    _, _, ok = bts.score(run, truth)
    return bts.verdicts(run, truth, ok)


def test_every_truth_present_and_good_passes():
    run, truth = bts.synthetic()
    v, overall = _judge(run, _planned(truth))
    assert {k: st for k, (st, _) in v.items()} == dict.fromkeys(v, 'PASS') and overall == 'PASS'


def test_control_flow_and_tape_both_short_measure_well_but_did_not_arrive():
    """Control 1: a 1 m command that stopped at 0.8 m, measured perfectly."""
    run, truth = bts.synthetic(scale=0.8)
    for leg in truth['legs']:
        leg['forward_m'] *= 0.8
        leg['right_m'] *= 0.8
    v, overall = _judge(run, _planned(truth, scale=0.8))
    assert v['measurement'][0] == 'PASS'
    assert v['arrival'][0] == 'FAIL' and 'planned' in v['arrival'][1]
    assert overall == 'FAIL'


def test_control_a_hold_that_lost_its_point_fails_beside_good_flow():
    """Control 2: anchor 1 holds, then anchor 2 with a re-take and a camera loss."""
    run, truth = bts.synthetic()
    run['holds'] = [(1.0, {'active': True, 'anchor': 1, 'reacquisitions': 0, 'loss': 'none'}),
                    (9.0, {'active': True, 'anchor': 2, 'reacquisitions': 1, 'loss': 'camera'})]
    v, overall = _judge(run, _planned(truth))
    assert v['measurement'][0] == 'PASS' and v['hold'][0] == 'FAIL' and overall == 'FAIL'


def test_a_good_arrival_followed_by_drift_fails_the_hold():
    run, truth = bts.synthetic()
    truth = _planned(truth)
    truth['holds'][1]['drift_m'] = 0.08
    v, overall = _judge(run, truth)
    assert v['arrival'][0] == 'PASS' and v['hold'][0] == 'FAIL' and overall == 'FAIL'


@pytest.mark.parametrize('missing', ['planned', 'holds', 'closures'])
def test_missing_truth_is_inconclusive_never_a_pass(missing):
    run, truth = bts.synthetic()
    truth = _planned(truth)
    if missing == 'planned':
        del truth['legs'][2]['planned']
    else:
        del truth[missing]
    v, overall = _judge(run, truth)
    assert overall == 'INCONCLUSIVE'
    assert 'INCONCLUSIVE' in {st for st, _ in v.values()} and 'FAIL' not in {st for st, _ in v.values()}


def test_a_failed_action_fails_the_route_whatever_the_track():
    run, truth = bts.synthetic()
    run['goals'] = [(g, a, e, 'ABORTED' if g == 'leg3' else st) for g, a, e, st in run['goals']]
    v, overall = _judge(run, _planned(truth))
    assert v['route'][0] == 'FAIL' and 'ABORTED' in v['route'][1] and overall == 'FAIL'


def test_the_route_closes_on_the_tape_not_on_flow():
    """Flow and tape agree on every leg, but the taped box does not come back:
    the route fails even though measurement passes."""
    run, truth = bts.synthetic(turning=True)
    truth = _planned(truth)
    # The taped route: the last leg ran 0.5 m, and the flow saw exactly that; the
    # square misses its start by 0.5 m against a 0.35 m closure bar.
    truth['legs'][3]['forward_m'] = 0.5
    truth['legs'][3]['planned'] = {'forward_m': 0.5, 'right_m': 0.0}
    t0, t1 = bts._leg_window(run, 3)
    def shrink(t, p, start=bts._interp(run['path'], bts._times(run['path']), t0, 1.0)):
        if t <= t0:
            return p
        f = 0.5 if t >= t1 else 1 - 0.5 * (t - t0) / (t1 - t0)
        return (start[0] + f * (p[0] - start[0]), start[1] + f * (p[1] - start[1]))
    run['path'] = [(t, shrink(t, p)) for t, p in run['path']]
    truth['closures'] = [{'name': 'square', 'legs': [1, 4]}]
    v, _ = _judge(run, truth)
    assert v['route'][0] == 'FAIL' and 'taped route' in v['route'][1]


def test_goal_ids_stay_distinct_across_the_run():
    run, _ = bts.synthetic(turning=True)
    ids = [g for g, *_ in run['goals']]
    assert len(ids) == len(set(ids))
    assert len({leg['goal'] for leg in bts.legs_from(run)}) == len(bts.legs_from(run))
