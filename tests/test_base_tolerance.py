"""A base's tolerance to the drive's placement error (`core.base_tolerance.certify`)."""

import numpy as np
import pytest

from core import base_tolerance


def _base(x_mm=1000.0, y_mm=-500.0, yaw=0.7):
    frame = np.eye(4)
    frame[:3, :3] = [[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]]
    frame[:3, 3] = (x_mm, y_mm, 0.0)
    return frame


def _many(check):
    """`certify`'s check over many bases from one over a single base."""
    return lambda frames: [check(frame) for frame in frames]


def _forward_wall(base, wall_mm):
    """Passes while the base has moved less than `wall_mm` along its planned heading."""
    return _many(lambda frame: float((frame[:3, 3] - base[:3, 3]) @ base[:3, 0]) < wall_mm)


def test_moved_goes_along_the_base_axes_and_turns_about_its_z():
    base = _base(yaw=np.pi / 2.0)
    frame = base_tolerance.moved(base, 10.0, 0.0, np.pi / 2.0)
    assert np.allclose(frame[:3, 3], base[:3, 3] + [0.0, 10.0, 0.0])      # forward is the base's x axis: world +y
    assert np.allclose(frame[:3, 0], [-1.0, 0.0, 0.0])


def test_directions_are_unit_vectors_spread_over_the_sphere():
    d = base_tolerance.directions(32)
    assert d.shape == (38, 3)
    assert np.allclose(d[:6], np.vstack([np.eye(3), -np.eye(3)]))   # the pure ones first
    assert np.allclose(np.linalg.norm(d, axis=1), 1.0)
    assert np.allclose(d.mean(axis=0), 0.0, atol=0.1)


def test_a_base_that_never_fails_costs_one_check_per_direction():
    result = base_tolerance.certify(_base(), _many(lambda frame: True))
    assert result.k == base_tolerance.K_MAX and result.failing is None
    assert result.checks == 1 + len(base_tolerance.directions())


def test_a_planned_base_that_fails_has_no_tolerance():
    result = base_tolerance.certify(_base(), _many(lambda frame: False))
    assert result.k == 0.0 and np.allclose(result.failing, _base())


def test_the_tolerance_is_the_smallest_radius_over_the_directions():
    base = _base()
    result = base_tolerance.certify(base, _forward_wall(base, 25.0))     # a wall 2.5 sigma ahead
    forward = base_tolerance.directions()[:, 0]
    exact = min(base_tolerance.K_MAX, (2.5 / forward[forward > 0]).min())
    assert exact - base_tolerance.RESOLUTION <= result.k <= exact
    ahead = float((result.failing[:3, 3] - base[:3, 3]) @ base[:3, 0])
    assert ahead >= 25.0                                                   # the failing base is past the wall
    # Only the directions that fail at a size are looked at again: fewer checks than a bisection in every one (5 each).
    assert result.checks < 3 * base_tolerance.DIRECTIONS


def test_a_turn_limit_counts_in_sigmas_of_turn():
    base = _base()
    limit = np.radians(1.5) * 1.2                                          # 1.2 sigma of turn

    def check(frame):
        return abs(np.arctan2(frame[1, 0], frame[0, 0]) - 0.7) < limit

    result = base_tolerance.certify(base, _many(check))
    turn = np.abs(base_tolerance.directions()[:, 2])
    exact = (1.2 / turn[turn > 0]).min()
    assert exact - base_tolerance.RESOLUTION <= result.k <= exact


def test_words_give_the_tolerance_in_sigmas_mm_and_degrees():
    assert base_tolerance.words(2.0) == "2.0 sigma (20 mm, or 3.0 deg turning in place)"
    assert base_tolerance.words(3.0).startswith("at least 3.0 sigma")


# ---------------------------------------------------------------------------
# raise_margin: to where the tolerance is larger
# ---------------------------------------------------------------------------

def _corridor(front=12.0, back=40.0, blocked=lambda x: False):
    """A base at the origin, facing +X, between a wall `front` mm ahead and one `back` mm behind; a limit that does not
    change with the base stands 1 mm off."""

    def measure(frames):
        out = []
        for frame in frames:
            x = float(frame[0, 3])
            out.append(None if blocked(x) else {"front": front - x, "back": back + x, "fixed": 1.0})
        return out

    return measure


def test_the_estimate_is_the_distance_to_the_nearest_limit_in_sigmas():
    """12 mm to the front wall, 10 mm per sigma: 1.2 sigma. The limit the base cannot change does not count."""
    found = base_tolerance.estimate(np.eye(4), _corridor())
    assert found.k == pytest.approx(1.2) and found.key == "front"
    # ? Where the forward probe cannot be measured, the one behind gives the same slope.
    beside = base_tolerance.estimate(np.eye(4), _corridor(blocked=lambda x: x > 0.5))
    assert beside.k == pytest.approx(1.2)
    assert base_tolerance.estimate(np.eye(4), _corridor(blocked=lambda x: x != 0.0)) is None


def test_the_margin_is_raised_to_the_middle_of_the_corridor_or_to_the_aim():
    """52 mm wide: the middle is 14 mm back, 2.6 sigma from both walls. With less to reach, it stops sooner."""
    raised = base_tolerance.raise_margin(np.eye(4), _corridor(), lambda frame: True, aim=3.5)
    assert raised.margin.k == pytest.approx(2.6, abs=0.02)
    assert raised.frame[0, 3] == pytest.approx(-14.0, abs=0.2)
    assert abs(raised.frame[1, 3]) < 1e-6 and raised.frame[1, 0] == pytest.approx(0.0, abs=1e-9)  # nothing else moves
    near = base_tolerance.raise_margin(np.eye(4), _corridor(), lambda frame: True, aim=2.0)
    assert near.margin.k >= 2.0 - 1e-6 and near.frame[0, 3] == pytest.approx(-8.0, abs=0.2)


def test_a_base_not_allowed_is_not_taken_and_the_margin_never_drops():
    """Bases more than 5 mm back are not allowed (no way out): it ends there, better than it started. Esc keeps the
    start."""
    seen = []
    raised = base_tolerance.raise_margin(np.eye(4), _corridor(), lambda frame: frame[0, 3] >= -5.0, aim=3.5,
                                         on_step=lambda steps, frame, margin: seen.append(margin.k))
    assert -5.0 <= raised.frame[0, 3] < -4.0
    assert seen == sorted(seen) and raised.margin.k > 1.2
    stopped = base_tolerance.raise_margin(np.eye(4), _corridor(), lambda frame: True, aim=3.5, stop=lambda: True)
    assert stopped.steps == 0 and np.allclose(stopped.frame, np.eye(4))


def test_it_is_the_slope_that_counts_not_the_distance():
    """A limit 9 mm off that closes 10 mm per sigma holds 0.9 sigma, one 2 mm off that closes 1 mm per sigma holds 2: the
    base moves away from the first (B36, 2 Dec 2026: 9.9 mm of clearance, 0.8 sigma)."""

    def measure(frames):
        return [{"far, fast": 9.0 - f[0, 3], "near, slow": 2.0 + 0.1 * f[0, 3]} for f in frames]

    raised = base_tolerance.raise_margin(np.eye(4), measure, lambda frame: True, aim=3.5)
    assert raised.frame[0, 3] < -5.0
    assert raised.margin.k == pytest.approx(1.45, abs=0.02)


def test_it_moves_out_of_an_overlap_and_on_to_the_margin_in_one_search():
    """12 mm into the front wall: 1.2 sigma below 0. It goes on past clear, to the middle of the corridor."""
    seen = []
    raised = base_tolerance.raise_margin(np.eye(4), _corridor(front=-12.0, back=64.0), lambda frame: True, aim=3.5,
                                         clear_within=3, on_step=lambda steps, frame, margin: seen.append(margin.k))
    assert base_tolerance.estimate(np.eye(4), _corridor(front=-12.0, back=64.0)).k == pytest.approx(-1.2)
    assert raised.margin.k == pytest.approx(2.6, abs=0.02)
    assert raised.frame[0, 3] == pytest.approx(-38.0, abs=0.2)
    assert seen == sorted(seen)


def test_a_base_not_clear_after_a_few_tries_is_given_up():
    """A corridor 10 mm narrower than the robot is never clear, and a wall whose slope keeps falling short only creeps:
    with `clear_within` it stops after that many tries, refused ones counted."""
    stuck = base_tolerance.raise_margin(np.eye(4), _corridor(front=-30.0, back=20.0), lambda frame: True, aim=3.5,
                                        clear_within=3)
    assert stuck.margin.k < 0.0
    asked = []
    never = base_tolerance.raise_margin(np.eye(4), _corridor(front=-12.0, back=64.0),
                                        lambda frame: asked.append(1) and False, aim=3.5, clear_within=3)
    assert never.steps == 0 and len(asked) == 3
    # ? A base that is clear is not given up for being slow.
    asked.clear()
    base_tolerance.raise_margin(np.eye(4), _corridor(), lambda frame: asked.append(1) and False, aim=3.5, clear_within=3)
    assert len(asked) > 3
