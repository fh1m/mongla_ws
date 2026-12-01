"""Each localization entry point refuses a non-finite or degenerate input before it
moves any state (issues #303 #304 #316 #328 #329 #335 #341 #342 #344 #368 #370
#392 #393 #419 #420 #427)."""
import math

import numpy as np
import pytest

from mongla_localization import course_map as cm
from mongla_localization import frames
from mongla_localization.command_velocity import CommandVelocityModel
from mongla_localization.floor_plane import intersect
from mongla_localization.heading_anchor import anchor_from
from mongla_localization.inekf import RIEKF, so3_exp, so3_log
from mongla_localization.pose_cluster import RULE_VIEWPOINT, Fused
from mongla_localization.resection import fix_from_bearings
from mongla_localization.retro import Retrodictor

NAN, INF = float('nan'), float('inf')


@pytest.mark.parametrize('axis', [(1, 0, 0), (0, 1, 0), (0, 0, 1),
                                  (1 / math.sqrt(2), -1 / math.sqrt(2), 0)])
@pytest.mark.parametrize('theta', [math.pi, math.pi - 1e-6, math.pi - 5e-4])
def test_so3_log_round_trips_a_half_turn(axis, theta):
    w = theta * np.array(axis)
    back = so3_exp(so3_log(so3_exp(w)))
    assert np.allclose(back, so3_exp(w), atol=1e-6)


def test_so3_log_of_diag_1_m1_m1_is_a_half_turn_about_x():
    got = so3_log(np.diag([1.0, -1.0, -1.0]))
    assert np.allclose(np.abs(got), [math.pi, 0.0, 0.0], atol=1e-9)


@pytest.mark.parametrize('bad', [NAN, INF])
def test_a_nonfinite_imu_sample_leaves_the_estimate_as_it_was(bad):
    f = RIEKF()
    f.predict([0.0, 0.0, 0.01], [0.0, 0.0, -9.81], 0.02)
    before = (f.X.p.copy(), f.X.v.copy(), f.X.R.copy())
    f.predict([0.0, 0.0, 0.0], [bad, 0.0, -9.81], 0.02)
    f.predict([bad, 0.0, 0.0], [0.0, 0.0, -9.81], 0.02)
    f.predict([0.0, 0.0, 0.0], [0.0, 0.0, -9.81], NAN)
    assert all(np.array_equal(a, b) for a, b in zip(before, (f.X.p, f.X.v, f.X.R)))
    f.predict([0.0, 0.0, 0.0], [0.0, 0.0, -9.81], 0.02)
    assert np.all(np.isfinite(f.X.p))


@pytest.mark.parametrize('bad', [NAN, INF])
def test_a_frames_file_with_a_nonfinite_offset_is_refused(tmp_path, bad):
    p = tmp_path / 'frames.yaml'
    p.write_text(f'imu_to:\n  downward_cam: [0.1, 0.0, {"." + str(bad).lower()}]\n')
    with pytest.raises(ValueError, match='not finite'):
        frames.load(p)


def test_a_zero_offset_is_still_a_measurement(tmp_path):
    p = tmp_path / 'frames.yaml'
    p.write_text('imu_to:\n  downward_cam: [0.0, 0.0, 0.0]\n')
    assert frames.load(p).downward_cam == (0.0, 0.0, 0.0)


_CAM = dict(fx=600.0, fy=600.0, cx=320.0, cy=240.0)


@pytest.mark.parametrize('field', ['u', 'v', 'plane_below_m', 'pitch_deg', 'fx'])
@pytest.mark.parametrize('bad', [NAN, INF])
def test_the_floor_plane_refuses_a_nonfinite_input(field, bad):
    args = dict(u=320.0, v=400.0, plane_below_m=1.0, pitch_deg=30.0, **_CAM)
    assert intersect(**args) is not None                      # the finite control
    args[field] = bad
    assert intersect(**args) is None


def test_the_retrodictor_refuses_a_nonfinite_time():
    rd = Retrodictor(RIEKF(), horizon_s=2.0)
    assert rd.run(1.0, lambda f: None)
    assert rd.run(NAN, lambda f: None) is False
    assert rd.refused == 1 and len(rd._events) == 1 and rd._events[-1].t == 1.0


def _fused(yaw=0.0):
    return Fused(decided=True, yaw_deg=yaw, support=10, spread_deg=1.0,
                 rule=RULE_VIEWPOINT)


@pytest.mark.parametrize('bad', [NAN, INF, -INF])
def test_a_heading_anchor_refuses_nonfinite_angles(bad):
    assert anchor_from(_fused(), 30.0, 0.0).ok                # the finite control
    assert not anchor_from(_fused(), bad, 0.0).ok
    assert not anchor_from(_fused(), 30.0, bad).ok
    assert not anchor_from(_fused(bad), 30.0, 0.0).ok


@pytest.mark.parametrize('lam', [0.0, -0.5, 1.5, NAN])
def test_a_forgetting_factor_outside_0_1_is_refused(lam):
    with pytest.raises(ValueError, match='forgetting'):
        CommandVelocityModel(lam=lam)


_MAP = {'a': (0.0, 10.0), 'b': (10.0, 0.0)}


def test_resection_control_fix_is_where_the_bearings_cross():
    fix = fix_from_bearings({'a': 90.0, 'b': 0.0}, _MAP)
    assert fix.ok and fix.x_m == pytest.approx(0.0) and fix.y_m == pytest.approx(0.0)


def test_resection_refuses_a_crossing_the_bearings_point_away_from():
    # Bearing 0 is +x, 90 is +y. The same two lines, each sighting pointing AWAY
    # from its prop, still cross at the origin with zero residual.
    assert not fix_from_bearings({'a': 270.0, 'b': 180.0}, _MAP).ok


@pytest.mark.parametrize('bad', [NAN, INF])
def test_resection_refuses_a_nonfinite_landmark_or_bearing(bad):
    assert not fix_from_bearings({'a': 90.0, 'b': 0.0},
                                 {'a': (0.0, bad), 'b': (10.0, 0.0)}).ok
    assert not fix_from_bearings({'a': bad, 'b': 0.0}, _MAP).ok


@pytest.mark.parametrize('row', ['[.nan, 0, 1.2]', '[0, .inf, 1.2]', '[0, 0, .inf]'])
def test_a_course_file_with_a_nonfinite_floor_sounding_is_refused(tmp_path, monkeypatch, row):
    from mongla_localization.course_survey import survey_pool
    monkeypatch.setenv(cm._ENV, str(tmp_path))
    path = survey_pool('sauvc26', floor=[(0.0, 0.0, 1.2)])
    path.write_text(path.read_text().replace('- - 0.0\n    - 0.0\n    - 1.2',
                                             f'- {row}'))
    assert row in path.read_text()
    with pytest.raises(ValueError, match='finite'):
        cm.load_course('sauvc26')


@pytest.mark.parametrize('sounding', [(NAN, 0.0, 1.2), (0.0, INF, 1.2), (0.0, 0.0, INF)])
def test_the_survey_refuses_a_nonfinite_sounding_before_writing(tmp_path, monkeypatch,
                                                                sounding):
    from mongla_localization.course_survey import survey_pool
    monkeypatch.setenv(cm._ENV, str(tmp_path))
    with pytest.raises(ValueError, match='finite'):
        survey_pool('sauvc26', floor=[sounding])
    assert not (tmp_path / 'sauvc26.yaml').exists()


@pytest.mark.parametrize('corner', ['[.nan, 0]', '[0, .inf]'])
def test_a_nonfinite_outline_corner_is_refused(corner):
    raw = [[0, 0], [10, 0], [10, 5]]
    assert cm._outline_points(raw, 'x')
    import yaml
    raw[1] = yaml.safe_load(corner)
    with pytest.raises(ValueError, match='finite'):
        cm._outline_points(raw, 'x')
