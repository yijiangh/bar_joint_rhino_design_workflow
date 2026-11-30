"""A base's tolerance to the drive's placement error (`core.base_tolerance.certify`)."""

import numpy as np


def _base(x_mm=1000.0, y_mm=-500.0, yaw=0.7):
    frame = np.eye(4)
    frame[:3, :3] = [[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]]
    frame[:3, 3] = (x_mm, y_mm, 0.0)
    return frame


def _forward_wall(base, wall_mm):
    """Passes while the base has moved less than `wall_mm` along its planned heading."""
    def check(frame):
        return float((frame[:3, 3] - base[:3, 3]) @ base[:3, 0]) < wall_mm
    return check


def test_moved_goes_along_the_base_axes_and_turns_about_its_z():
    from core import base_tolerance

    base = _base(yaw=np.pi / 2.0)
    frame = base_tolerance.moved(base, 10.0, 0.0, np.pi / 2.0)
    assert np.allclose(frame[:3, 3], base[:3, 3] + [0.0, 10.0, 0.0])      # forward is the base's x axis: world +y
    assert np.allclose(frame[:3, 0], [-1.0, 0.0, 0.0])


def test_directions_are_unit_vectors_spread_over_the_sphere():
    from core import base_tolerance

    d = base_tolerance.directions(32)
    assert d.shape == (38, 3)
    assert np.allclose(d[:6], np.vstack([np.eye(3), -np.eye(3)]))   # the pure ones first
    assert np.allclose(np.linalg.norm(d, axis=1), 1.0)
    assert np.allclose(d.mean(axis=0), 0.0, atol=0.1)


def test_a_base_that_never_fails_costs_one_check_per_direction():
    from core import base_tolerance

    result = base_tolerance.certify(_base(), lambda frame: True)
    assert result.k == base_tolerance.K_MAX and result.failing is None
    assert result.checks == 1 + len(base_tolerance.directions())


def test_a_planned_base_that_fails_has_no_tolerance():
    from core import base_tolerance

    result = base_tolerance.certify(_base(), lambda frame: False)
    assert result.k == 0.0 and result.checks == 1


def test_the_tolerance_is_the_smallest_radius_over_the_directions():
    from core import base_tolerance

    base = _base()
    result = base_tolerance.certify(base, _forward_wall(base, 25.0))     # a wall 2.5 sigma ahead
    forward = base_tolerance.directions()[:, 0]
    exact = min(base_tolerance.K_MAX, (2.5 / forward[forward > 0]).min())
    assert exact - base_tolerance.RESOLUTION <= result.k <= exact
    ahead = float((result.failing[:3, 3] - base[:3, 3]) @ base[:3, 0])
    assert ahead >= 25.0                                                   # the failing base is past the wall
    # Far fewer checks than a bisection in every direction (about 5 each).
    assert result.checks < 2 * base_tolerance.DIRECTIONS


def test_a_turn_limit_counts_in_sigmas_of_turn():
    from core import base_tolerance

    base = _base()
    limit = np.radians(1.5) * 1.2                                          # 1.2 sigma of turn

    def check(frame):
        return abs(np.arctan2(frame[1, 0], frame[0, 0]) - 0.7) < limit

    result = base_tolerance.certify(base, check)
    turn = np.abs(base_tolerance.directions()[:, 2])
    exact = (1.2 / turn[turn > 0]).min()
    assert exact - base_tolerance.RESOLUTION <= result.k <= exact


def test_words_give_the_tolerance_in_sigmas_mm_and_degrees():
    from core import base_tolerance

    assert base_tolerance.words(2.0) == "2.0 sigma (20 mm, or 3.0 deg turning in place)"
    assert base_tolerance.words(3.0).startswith("at least 3.0 sigma")
