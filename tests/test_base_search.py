"""The base search's proposals around a picked base (`core.base_search.proposals`)."""

import numpy as np

GROUND = (np.array([[-5000.0, -5000.0, 0.0], [5000.0, -5000.0, 0.0], [5000.0, 5000.0, 0.0], [-5000.0, 5000.0, 0.0]]),
          np.array([[0, 1, 2], [0, 2, 3]]))
# Two arms, shoulders 0.26 m either side at 0.6 m height; flange targets 0.35 m either side of the origin at 1 m.
LIMITS = [(np.array([0.12, side * 0.26, 0.6]), np.array([dx, side * 0.35, 1.0]), 0.95)
          for side in (1, -1) for dx in (-0.05, 0.0)]
SETTINGS = dict(step_mm=50.0, yaw_steps=72, prefer=0.65, near_m=0.3, weight=0.25, spacing_mm=200.0, max_checks=300,
                refine_evals=40, radius_mm=1000.0, facing_range=np.pi / 2.0)


def _snap(point_mm):
    return np.array([point_mm[0], point_mm[1], 0.0]), np.array([0.0, 0.0, 1.0])


def _seed(x_mm, y_mm):
    frame = np.eye(4)
    frame[:3, 3] = (x_mm, y_mm, 0.0)
    return frame


def test_the_first_proposal_is_the_descent_from_the_seed():
    from core import base_search

    seed = _seed(-750.0, 100.0)
    first = next(base_search.proposals([GROUND], LIMITS, lambda frame: 1.0, _snap, seed_frame_mm=seed,
                                       log=lambda line: None, **SETTINGS))
    assert 1.0 < np.hypot(*(first[:2, 3] - seed[:2, 3])) < 400.0     # moved, but locally
    assert first[:3, 0] @ seed[:3, 0] > 0.0                           # still facing the seed's way


def test_the_search_carries_on_past_the_seed():
    from core import base_search

    search = base_search.proposals([GROUND], LIMITS, lambda frame: 1.0, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                   log=lambda line: None, **SETTINGS)
    assert len([frame for _, frame in zip(range(3), search)]) == 3


def test_nothing_is_proposed_where_the_robot_always_collides():
    from core import base_search

    found = list(base_search.proposals([GROUND], LIMITS, lambda frame: None, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                       log=lambda line: None, **SETTINGS))
    assert found == []


def _facing_deg(frame):
    from core import base_search

    return np.degrees(base_search.frame_yaw(frame))


def test_a_cell_that_collides_at_its_cheapest_heading_is_tried_turned():
    """Every spot collides at the first heading asked there and is clear at any other."""
    from core import base_search

    def blocked_first(frame, asked=None):
        spot = (round(frame[0, 3], 3), round(frame[1, 3], 3))
        first = spot not in asked
        asked.setdefault(spot, _facing_deg(frame))
        return None if first or abs(asked[spot] - _facing_deg(frame)) < 1e-6 else 1.0

    def run(**extra):
        asked = {}
        search = base_search.proposals([GROUND], LIMITS, lambda frame: blocked_first(frame, asked), _snap,
                                       seed_frame_mm=_seed(-750.0, 100.0), log=lambda line: None,
                                       **dict(SETTINGS, refine_evals=0, max_checks=40), **extra)
        return [frame for _, frame in zip(range(3), search)]

    assert run() == []                          # one heading per cell: every cell collides
    assert len(run(headings_per_cell=6)) == 3   # turned, the cells stand clear


def test_the_other_headings_of_a_cell_are_spread_out():
    from core import base_search

    seen = []

    def check(frame):
        seen.append(_facing_deg(frame))
        return None

    at, up = np.array([-750.0, 100.0, 0.0]), np.array([0.0, 0.0, 1.0])
    yaws = np.linspace(-np.pi, np.pi, 72, endpoint=False)
    allowed = base_search.base_region.feasible_yaws(at[None, :], up[None, :], LIMITS, yaws)[0]
    first = float(yaws[np.argmax(allowed)])
    assert base_search._clear_heading(at, up, first, 0.0, LIMITS, check, prefer=0.65, yaw_steps=72, facing=None,
                                      facing_range=np.pi, count=4) is None
    assert 1 < len(seen) <= 4
    gaps = [abs((a - b + 180.0) % 360.0 - 180.0) for i, a in enumerate(seen) for b in seen[:i]]
    assert min(gaps) >= 20.0 - 1e-6


def test_cells_clear_only_turned_come_after_the_cells_clear_at_their_best_heading():
    """Left of x = -300 every spot collides at the first heading asked there (clear turned); right of it, clear."""
    from core import base_search

    asked = {}

    def check(frame):
        spot = (round(frame[0, 3], 3), round(frame[1, 3], 3))
        first = spot not in asked
        asked.setdefault(spot, _facing_deg(frame))
        if frame[0, 3] >= -300.0:
            return 1.0
        return None if first or abs(asked[spot] - _facing_deg(frame)) < 1e-6 else 1.0

    lines = []
    search = base_search.proposals([GROUND], LIMITS, check, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                   log=lines.append, headings_per_cell=6,
                                   **dict(SETTINGS, refine_evals=0))
    found = list(search)
    pocket = [frame[0, 3] < -300.0 for frame in found]
    assert any(pocket) and not all(pocket)
    assert pocket == sorted(pocket)               # every clear-at-best cell first, then the turned ones
    assert any("collided there turned" in line for line in lines)


def test_a_near_miss_lets_the_next_proposals_come_close():
    """Without feedback every later proposal keeps the spacing; after near misses they may come within it."""
    from core import base_search

    def gaps(missed_by):
        search = base_search.proposals([GROUND], LIMITS, lambda frame: 1.0, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                       log=lambda line: None, missed_by=missed_by, **SETTINGS)
        found = [frame[:2, 3] for _, frame in zip(range(8), search)]
        return min(np.hypot(*(a - b)) for i, a in enumerate(found) for b in found[:i])

    assert gaps(None) >= 200.0 - 1e-6
    assert gaps(lambda frame: -0.001) < 200.0          # missed by 1 mm: look close around it
    assert gaps(lambda frame: -0.050) >= 200.0 - 1e-6  # missed by 50 mm: not a near miss


def test_drive_cost_takes_the_freer_way_forward_or_backward():
    """A wall 50 mm behind the robot: backward is blocked, forward is free, so the room to drive in costs nothing."""
    from core import base_search

    def wall_behind(frame):          # clearance in metres; None where it collides
        return None if frame[0, 3] < -50.0 else 1.0

    def walls_both(frame):
        return None if abs(frame[0, 3]) > 50.0 else 1.0

    def tight_ahead(frame):          # forward collides, backward 0.1 m clear
        return None if frame[0, 3] > 50.0 else 0.1

    base = np.eye(4)                 # heading +x
    assert base_search.drive_cost(base, wall_behind, 0.3, 0.25, 100.0) == 0.0
    assert base_search.drive_cost(base, walls_both, 0.3, 0.25, 100.0) == 0.25
    expected = float(base_search.crowding(0.1, 0.3, 0.25))
    assert abs(base_search.drive_cost(base, tight_ahead, 0.3, 0.25, 100.0) - expected) < 1e-12


def test_the_search_asks_for_the_drive_poses_of_every_base_it_costs():
    """With the drive cost on, every base the search costs is also checked moved 100 mm forward and backward."""
    from core import base_search

    asked = []

    def check(frame):
        asked.append(np.array(frame))
        return 1.0

    first = next(base_search.proposals([GROUND], LIMITS, check, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                       log=lambda line: None, drive_mm=100.0, drive_weight=0.25,
                                       **dict(SETTINGS, refine_evals=0)))
    assert first is not None
    bases = [f for f in asked if not any(np.allclose(f[:3, 3], g[:3, 3] + s * 100.0 * g[:3, 0])
                                         for g in asked for s in (1.0, -1.0))]
    for base in bases:
        for sign in (1.0, -1.0):
            assert any(np.allclose(f[:3, 3], base[:3, 3] + sign * 100.0 * base[:3, 0]) for f in asked)
