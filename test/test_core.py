"""Numerical tests for the active modules (no running ROS simulator required)."""
import copy
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import pytest

from mpc_controller.track import Track
from mpc_controller.frenet import FrenetProjector
from mpc_controller.track_loader import TrackLoaderMixin
from mpc_controller.math_utils import wrap_pi
from mpc_controller.learning import LearningMixin


def make_track(tmp_path):
    # Synthetic fixture only: a closed circle, no experimental claims.
    theta = np.linspace(0, 2 * np.pi, 120, endpoint=False)
    p = tmp_path / 'circle.csv'
    np.savetxt(p, np.column_stack([10*np.cos(theta), 10*np.sin(theta),
                                   np.full(len(theta), 1.5), np.full(len(theta), 1.5)]),
               delimiter=',', header='x_m,y_m,w_tr_left_m,w_tr_right_m', comments='')
    return TrackLoaderMixin()._load_track(str(p))


def make_managers(tmp_path):
    pytest.importorskip('osqp')
    from mpc_controller.racing_line import RacingLineManager
    from mpc_controller.speed_profile import VelocityProfileManager
    track = make_track(tmp_path)
    line = RacingLineManager(track, FrenetProjector(track), 0., str(tmp_path), 0,
                             0.5, 0., 0.2, 11, 0.31)
    speed = VelocityProfileManager(track, line, str(tmp_path), 0.8, 8., 10., 0.03, 0.99)
    return track, line, speed


def test_periodic_track_and_projection(tmp_path):
    track = make_track(tmp_path)
    assert isinstance(track, Track)
    assert abs(track.L - 20*np.pi) < 0.02
    assert np.allclose(track.kappa, 0.1, atol=1e-3)
    proj = FrenetProjector(track)
    for s in [0., 0.02, 1., track.L - 0.03, track.L + 0.04]:
        x, y = proj.frenet_to_global(s, 0.2)
        sp, ey, heading = proj.project(x, y, track.theta_at(s))
        ds = (sp - s + track.L/2) % track.L - track.L/2
        assert abs(ds) < 0.02
        assert abs(ey - 0.2) < 0.01
        assert abs(wrap_pi(heading)) < 0.01


def test_managers_and_spawn_worker(tmp_path):
    track, line, speed = make_managers(tmp_path)
    assert np.all(np.isfinite(speed.speed_profile))
    assert np.all(speed.speed_profile >= speed.vx_min - 1e-9)
    assert np.all(speed.speed_profile <= speed.vx_max + 1e-9)
    # Invalid synthetic lap exercises real spawn/pickle and rollback path.
    # No track exit is inferred from this fabricated data.
    X = np.column_stack([np.full(len(track.s), 2.), np.zeros((len(track.s), 3)),
                         track.s, np.zeros(len(track.s))])
    cloned_line, cloned_speed = copy.deepcopy((line, speed))
    with ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context('spawn')) as pool:
        result = pool.submit(LearningMixin._learn_completed_lap, cloned_line,
                             cloned_speed, None, 0, 0, 0, 30., False, X).result(timeout=30)
    new_line, new_speed, _, _, accepted, _, _ = result
    assert new_speed.line_mgr is new_line
    assert not accepted
    assert np.array_equal(new_line.best_line, line.best_line)


def test_actual_line_candidate_qp(tmp_path):
    track, line, speed = make_managers(tmp_path)
    line.prepare_next_candidate(2)
    assert np.all(np.isfinite(line.active_line()))
    assert len(line.active_line()) == len(track.s)
    assert line.candidate_active
    speed._rebuild_speed_profile()
    assert np.all(np.isfinite(speed.speed_profile))
