"""The bottom-tracking scorer passes the routes whose answer was chosen and fails
each wrong one, before any water run depends on it (measured-bars section 131)."""
import sys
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
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'mongla_planner'))
    from mongla_planner.missions import bottom_track
    legs = bottom_track.legs()
    assert len(legs) == 10
    assert {axis for _, axis, _ in legs} == {'surge', 'sway'}
    assert sum(1 for *_, turn in legs if turn) == 4


def test_the_filters_track_is_reported_only_within_one_frame():
    run, truth = bts.synthetic()
    run['odom'] = [(t, (p[0], p[1], 'odom_ned')) for t, p in run['path']]
    rows, _, ok = bts.score(run, truth)
    assert ok and all(r['odom'] is not None for r in rows)
    assert abs(rows[0]['odom'][0] - rows[0]['flow'][0]) < 1e-9
    legs = bts.cut_legs(run['reports'])
    t_mid = 0.5 * (legs[1][0] + legs[1][1])
    run['odom'] = [(t, (p[0], p[1], 'pool' if t > t_mid else 'odom_ned')) for t, p in run['path']]
    rows, _, _ = bts.score(run, truth)
    assert rows[1]['odom'] is None and rows[0]['odom'] is not None   # anchored mid-leg: not read
