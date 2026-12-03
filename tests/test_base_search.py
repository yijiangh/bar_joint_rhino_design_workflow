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
    found = list(base_search.proposals([GROUND], LIMITS, check, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                       log=lines.append, headings_per_cell=6,
                                       **dict(SETTINGS, refine_evals=0, spacing_mm=200.0)))
    # Each proposal's line says whether its cell was taken turned, in the order they were proposed.
    turned = [", turned (" in line for line in lines if "base_search: proposal" in line]
    pocket = [frame[0, 3] < -300.0 for frame in found]
    assert len(turned) == len(pocket) and any(pocket) and not all(pocket)
    assert turned == sorted(turned)               # every cell at its best heading first, then the turned ones
    assert all(late for late, inside in zip(turned, pocket) if inside)


def test_a_failed_base_is_kept_clear_of_in_position_and_heading():
    from core import base_search

    for spacing in (50.0, 200.0):
        search = base_search.proposals([GROUND], LIMITS, lambda frame: 1.0, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                       log=lambda line: None, **dict(SETTINGS, spacing_mm=spacing))
        found = [frame for _, frame in zip(range(8), search)]
        alike = [np.hypot(*(a[:2, 3] - b[:2, 3])) for i, a in enumerate(found) for b in found[:i]
                 if abs((_facing_deg(a) - _facing_deg(b) + 180.0) % 360.0 - 180.0) < 45.0 - 1e-6]
        assert len(found) == 8 and min(alike) >= spacing - 1e-6


def _walls(behind_mm, ahead_mm):
    """Free along x until a wall behind (-x) or ahead (+x)."""
    return lambda frame: -behind_mm <= frame[0, 3] <= ahead_mm


def test_one_free_side_is_a_way_out():
    from core import base_search

    base = np.eye(4)  # heading +x
    assert base_search.drives_out(base, _walls(1000.0, 50.0), 1000.0)
    assert base_search.drives_out(base, _walls(50.0, 1000.0), 1000.0)
    assert not base_search.drives_out(base, _walls(200.0, 50.0), 1000.0)    # B172: 200 mm behind, 50 ahead
    assert base_search.drives_out(base, _walls(0.0, 0.0), 0.0)              # off


def test_a_thing_in_the_way_is_not_jumped():
    """Free 500 mm away, blocked before: the search's one check passes it, the requirement does not."""
    from core import base_search

    def free(frame):
        return not 150.0 < abs(frame[0, 3]) < 300.0

    assert base_search.looks_out(np.eye(4), free, 1000.0)
    assert not base_search.drives_out(np.eye(4), free, 1000.0)


def test_one_look_either_way_is_enough_while_searching():
    from core import base_search

    asked = []
    assert base_search.looks_out(np.eye(4), lambda frame: asked.append(frame[0, 3]) or True, 1000.0)
    assert asked == [-500.0]
    assert base_search.looks_out(np.eye(4), _walls(50.0, 600.0), 1000.0)
    assert not base_search.looks_out(np.eye(4), _walls(200.0, 50.0), 1000.0)


def test_only_bases_with_a_way_out_are_proposed():
    """The way out is free only from bases that face at least 40 degrees away from +x."""
    from core import base_search

    search = base_search.proposals([GROUND], LIMITS, lambda frame: 1.0, _snap, seed_frame_mm=_seed(-750.0, 100.0),
                                   free=lambda frame: abs(_facing_deg(frame)) >= 40.0, log=lambda line: None,
                                   drive_mm=1000.0, headings_per_cell=6, **SETTINGS)
    found = [frame for _, frame in zip(range(4), search)]
    assert len(found) == 4 and all(abs(_facing_deg(frame)) >= 40.0 - 1e-6 for frame in found)


def test_keep_out_regions_are_in_position_and_heading():
    from core import base_search

    regions = base_search._Regions()
    assert not regions.holds(0.0, 0.0, 0.0)
    regions.add(0.0, 0.0, 200.0, 0.0, np.radians(45.0))
    assert regions.holds(60.0, 0.0, np.radians(20.0))
    assert not regions.holds(60.0, 0.0, np.radians(90.0))
    assert not regions.holds(250.0, 0.0, 0.0)


# ---------------------------------------------------------------------------
# BestBase: a base that works but holds too little does not end the search
# ---------------------------------------------------------------------------

def _walk(margins, more=2):
    """The base taken from a list of bases: None = fails, else its certified margin; as the solve's loop goes."""
    from core.base_search import BestBase

    works, tried = BestBase(2.0, more), 0
    for index, sigmas in enumerate(margins):
        if works.given_up(index):
            break
        tried += 1
        if sigmas is not None and works.add(index, sigmas, f"base {index}"):
            break
    return works.best and works.best[0], tried


def test_the_first_base_with_enough_margin_ends_the_search():
    assert _walk([None, 2.5, 3.0]) == (1, 2)


def test_after_a_weak_base_the_search_goes_on_and_takes_a_better_one():
    assert _walk([0.4, None, 3.0, 3.0]) == (2, 3)


def test_when_no_base_holds_enough_the_best_of_a_few_is_taken():
    """Two more after the first weak one, failed ones counted; then the best of those that worked, not the last."""
    assert _walk([None, 0.4, 1.3, 0.9, 3.0]) == (2, 4)
    assert _walk([None, None]) == (None, 2)


def test_a_base_that_could_not_be_certified_is_taken_only_when_no_other_works():
    from core.base_search import BestBase

    alone = BestBase(2.0, 2)
    assert alone.add(0, None, "unmeasured") and alone.best[2] == "unmeasured"
    after = BestBase(2.0, 2)
    assert not after.add(0, 0.4, "weak")
    assert not after.add(1, None, "unmeasured")
    assert after.best[2] == "weak" and after.count == 2


def test_when_the_ground_is_used_up_it_is_walked_once_more_closer_to_the_bases_tried():
    """With a spacing that covers the whole search circle, one base tried leaves no other (B40's corridor). Then
    `close_mm` gives more, each at least that far from every one before it that faces a similar way."""
    import itertools

    from core import base_search

    def bases(**options):
        settings = dict(SETTINGS, refine_evals=0, spacing_mm=5000.0, **options)
        return list(itertools.islice(base_search.proposals([GROUND], LIMITS, lambda frame: 1.0, _snap,
                                                      seed_frame_mm=_seed(-750.0, 100.0), log=lambda line: None,
                                                      **settings), 6))

    def similar(a, b):
        return abs((base_search.frame_yaw(a) - base_search.frame_yaw(b) + np.pi) % (2 * np.pi) - np.pi) < base_search.SIMILAR

    few, more = bases(), bases(close_mm=50.0)
    assert 0 < len(few) < len(more)
    assert np.allclose(few, more[:len(few)])  # what came before is as it was
    for a, b in itertools.combinations(more, 2):
        assert not similar(a, b) or np.hypot(*(a[:2, 3] - b[:2, 3])) >= 50.0 - 1e-6
