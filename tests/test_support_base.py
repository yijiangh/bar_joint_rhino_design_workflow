"""Which bases a support robot's hold is tried at, and what ends the search (`core.support_base`); no planner."""

from types import SimpleNamespace

import numpy as np
import pytest


SEED = np.eye(4)
OTHER = np.array([[1.0, 0.0, 0.0, 300.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
GROUND = (np.array([[-5000.0, -5000.0, 0.0], [5000.0, -5000.0, 0.0], [5000.0, 5000.0, 0.0], [-5000.0, 5000.0, 0.0]]),
          np.array([[0, 1, 2], [0, 2, 3]]))


@pytest.fixture
def hold(monkeypatch):
    """`solve_hold` with the IK and the checks replaced: `run(...)` -> (solved, why, bases tried)."""
    from core import process_planning, support_base, support_ik

    def run(*, works=lambda base: True, boxed_in=False, gripper_hits=(), proposals=(OTHER,), **options):
        tried = []

        def solve(_planner, _state, base_mm, _tool0, *, check_collision):
            return SimpleNamespace(base=base_mm) if not check_collision or works(np.asarray(base_mm)) else None

        monkeypatch.setattr(support_ik, "solve_support_ik", solve)
        monkeypatch.setattr(support_ik, "extract_group_config", lambda *_: {"joint_names": [], "joint_values": []})
        monkeypatch.setattr(support_base, "stowed_check",
                            lambda *_, **__: SimpleNamespace(free=lambda frame: not boxed_in))
        monkeypatch.setattr(support_base, "searched_bases", lambda *_, **__: iter(proposals))
        monkeypatch.setattr(support_base, "wrist_reach", lambda *_: {})
        monkeypatch.setattr(process_planning, "hold_leave_state", lambda *_, **__: None)
        monkeypatch.setattr(process_planning, "hold_collisions", lambda *_, **__: [])
        monkeypatch.setattr(process_planning, "hold_grasp_collisions", lambda *_, **__: list(gripper_hits))
        process = SimpleNamespace(actions={"B1_H": SimpleNamespace(robot="robots/alice")},
                                  robots={"robots/alice": SimpleNamespace(urdf="alice.urdf")})
        solved, why = support_base.solve_hold(process, {}, "bars/B1", None, None, None, SEED, np.eye(4), [GROUND],
                                              on_try=lambda label, base: tried.append(label), log=lambda line: None,
                                              **options)
        return solved, why, tried
    return run


def test_single_keeps_the_picked_base_as_it_is(hold):
    """The user's own base: not moved, and a missing way out is no reason to refuse it."""
    solved, why, tried = hold(mode="single", boxed_in=True)
    assert np.allclose(solved.base_mm, SEED) and why == "" and tried == ["seed"]


def test_single_does_not_search_when_the_picked_base_fails(hold):
    solved, why, tried = hold(mode="single", works=lambda base: False)
    assert solved is None and tried == ["seed"] and "1 base" in why


def test_optimised_keeps_a_picked_base_that_works(hold):
    solved, _why, tried = hold(mode="optimise", boxed_in=True)
    assert tried == ["seed"] and np.allclose(solved.base_mm, SEED)


def test_a_saved_base_that_fails_is_searched_around(hold):
    solved, _why, tried = hold(mode="optimise", works=lambda base: base[0, 3] > 100.0)
    assert tried == ["seed", "optimised 1"] and np.allclose(solved.base_mm, OTHER)


def test_a_searched_base_needs_a_way_out(hold):
    assert hold(mode="optimise", boxed_in=True, works=lambda base: base[0, 3] > 100.0)[0] is None


def test_a_gripper_that_collides_at_the_grasp_ends_the_search(hold):
    """No base moves the gripper: say so after the first one instead of trying them all."""
    solved, why, tried = hold(mode="optimise", works=lambda base: False, proposals=(OTHER,) * 5,
                              gripper_hits=["where it grips: tools/alice/SupportGripper x robots/cindy"])
    assert solved is None and tried == ["seed"] and "pick another grasp" in why


def test_esc_stops_before_the_next_base(hold):
    solved, why, tried = hold(mode="optimise", stop=lambda: True)
    assert solved is None and tried == [] and "Esc" in why


@pytest.mark.parametrize("approach_pan, counts", [(-140.0, True), (-32.8, False)])
def test_an_approach_on_another_branch_does_not_count(monkeypatch, approach_pan, counts):
    """B39: the approach solved with the pan 120° from the grasp (the elbow flipped): no straight move joins them."""
    from core import support_base, support_ik

    groups = iter([{"joint_names": ["ur_arm_shoulder_pan_joint"], "joint_values": [float(np.radians(value))]}
                   for value in (-152.8, approach_pan)])
    monkeypatch.setattr(support_ik, "solve_support_ik", lambda *_, **__: SimpleNamespace())
    monkeypatch.setattr(support_ik, "extract_group_config", lambda *_: next(groups))
    solved, why = support_base._solve_at(None, None, None, SEED, np.eye(4), False, clear=None)
    assert (solved is not None) == counts
    assert why == "" if counts else "another IK branch" in why and "120°" in why
