"""Which bases a support robot's hold is tried at, what ends the search, and which chain of IK branches is kept at one
(`core.support_base`); no planner, but for the last test (the planning fixture, ssik through its sidecar)."""

from types import SimpleNamespace

import numpy as np
import pytest


SEED = np.eye(4)
OTHER = np.array([[1.0, 0.0, 0.0, 300.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
GROUND = (np.array([[-5000.0, -5000.0, 0.0], [5000.0, -5000.0, 0.0], [5000.0, 5000.0, 0.0], [-5000.0, 5000.0, 0.0]]),
          np.array([[0, 1, 2], [0, 2, 3]]))


@pytest.fixture
def hold(monkeypatch):
    """`solve_hold` with the IK and the checks replaced: `run(...)` -> (solved, why, bases tried).

    `table`: the chains every base has (tamp's placement code runs, `_solve_ranked` replaced); None: that code cannot
    run, so the gradient IK solves. `run.seen`: what was called, and the log.
    """
    from core import process_planning, support_base, support_ik

    def run(*, works=lambda base: True, boxed_in=False, gripper_hits=(), proposals=(OTHER,), table=None, miss=0.0,
            **options):
        tried = []
        seen = run.seen = {"gradient": 0, "ranked": 0, "gripper at": [], "log": []}

        def solve(_planner, _state, base_mm, _tool0, *, check_collision):
            seen["gradient"] += 1
            return SimpleNamespace(base=base_mm) if not check_collision or works(np.asarray(base_mm)) else None

        def ranked(_place, _planner, _state, _cell, base_mm, _table, _clear, log=print):
            seen["ranked"] += 1
            return (SimpleNamespace(base_mm=np.asarray(base_mm)), "") if works(np.asarray(base_mm)) else (None, "no")

        def gripper(_process, _store, _bar, _base, held, log=print):
            seen["gripper at"].append(held)
            return list(gripper_hits)

        monkeypatch.setattr(support_base, "placement", lambda *_, **__: None if table is None else "placement")
        monkeypatch.setattr(support_base, "chains_at", lambda *_: table)
        monkeypatch.setattr(support_base, "ssik_miss", lambda *_: miss)
        monkeypatch.setattr(support_base, "_solve_ranked", ranked)
        monkeypatch.setattr(support_ik, "solve_support_ik", solve)
        monkeypatch.setattr(support_ik, "extract_group_config", lambda *_: {"joint_names": [], "joint_values": []})
        monkeypatch.setattr(support_base, "stowed_check",
                            lambda *_, **__: SimpleNamespace(free=lambda frame: not boxed_in))
        monkeypatch.setattr(support_base, "searched_bases", lambda *_, **__: iter(proposals))
        monkeypatch.setattr(support_base, "wrist_reach", lambda *_: {})
        monkeypatch.setattr(process_planning, "hold_leave_state", lambda *_, **__: None)
        monkeypatch.setattr(process_planning, "hold_collisions", lambda *_, **__: [])
        monkeypatch.setattr(process_planning, "hold_grasp_collisions", gripper)
        process = SimpleNamespace(actions={"B1_H": SimpleNamespace(robot="robots/alice")},
                                  robots={"robots/alice": SimpleNamespace(urdf="alice.urdf")})
        solved, why = support_base.solve_hold(process, {}, "bars/B1", None, None, None, SEED, np.eye(4), [GROUND],
                                              on_try=lambda label, base: tried.append(label), log=seen["log"].append,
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


def _table(*chains, fixed=None):
    """A `ChainTable` of (pan at the grasp, pan at the approach, smallest distance) chains, degrees and metres."""
    from core import support_base  # noqa: F401  (puts tamp on the path)
    from husky_assembly_tamp.placement.chain import Chain, ChainTable

    return ChainTable([Chain({"held": {PAN: float(np.radians(held))}, "approach": {PAN: float(np.radians(near))}},
                             {("held", "robots/alice/ur_arm_forearm_link", "bars/B2"): low})
                       for held, near, low in chains], dict(fixed or {}))


PAN = "ur_arm_shoulder_pan_joint"


def test_the_chains_solve_a_hold_where_tamps_placement_runs(hold):
    """Collisions on, ssik backend, a solver that fits: no gradient IK, also not for the check of the gripper."""
    solved, _why, tried = hold(mode="optimise", works=lambda base: base[0, 3] > 100.0, table=_table((10.0, 20.0, 0.02)))
    assert tried == ["seed", "optimised 1"] and np.allclose(solved.base_mm, OTHER)
    assert hold.seen["ranked"] == 2 and hold.seen["gradient"] == 0
    assert hold.seen["gripper at"] == [{PAN: pytest.approx(np.radians(10.0))}]  # a chain's joints at the grasp


def test_collisions_off_is_solved_by_the_gradient_ik(hold):
    solved, _why, _tried = hold(mode="single", table=_table((10.0, 20.0, 0.02)), collisions=False)
    assert solved is not None and hold.seen["ranked"] == 0 and hold.seen["gradient"] == 2


def test_an_ssik_solver_of_another_urdf_is_not_used(hold):
    """Its answers miss the flange target on this robot: the gradient IK solves, and one line says so."""
    solved, _why, tried = hold(mode="optimise", works=lambda base: base[0, 3] > 100.0, table=_table((10.0, 20.0, 0.02)),
                               miss=0.003)
    assert tried == ["seed", "optimised 1"] and solved is not None and hold.seen["ranked"] == 0
    assert [line for line in hold.seen["log"] if "does not fit" in line and "3.00 mm" in line]


def test_an_overlap_no_base_changes_ends_the_search(hold):
    """`ChainTable.fixed`: the gripper at its target in something, here at the approach."""
    fixed = {("approach", "tools/alice/SupportGripper", "robots/cindy"): -0.008}
    solved, why, tried = hold(mode="optimise", works=lambda base: False, proposals=(OTHER,) * 5,
                              table=_table((10.0, 20.0, 0.02), fixed=fixed))
    assert solved is None and tried == ["seed"] and "pick another grasp" in why
    assert "at its approach: tools/alice/SupportGripper x robots/cindy" in why and not hold.seen["gripper at"]


@pytest.fixture
def ranked(monkeypatch):
    """`_solve_ranked` on made-up chains, each followed to itself: `run(table, ...)` -> (solved, why, log)."""
    from core import support_base, support_ik
    from husky_assembly_tamp.placement import probe, solve

    def run(table, *, collides=lambda held_pan: [], compas_fails=lambda held_pan: False):
        log = []
        monkeypatch.setattr(probe, "ChainProbe", lambda _planner, _arms, _roles, _targets, _worlds, chain, base, **_: (
            lambda _u: probe.Trial(True, distances=chain.distances, data=probe.Followed(base, chain.joints))))
        monkeypatch.setattr(support_base, "_posed", lambda _state, _base, joints: dict(joints))
        monkeypatch.setattr(support_ik, "extract_group_config",
                            lambda posed, *_: {"joint_names": list(posed), "joint_values": list(posed.values())})
        monkeypatch.setattr(solve, "full_check", lambda _planner, states: (
            ("approach", "in collision\nmore") if compas_fails(pan(states["held"])) else ("", "")))
        place = support_base.Placement(None, {}, {}, {}, lambda a, b: True, lambda part: part.split("/")[-1], ())
        solved, why = support_base._solve_ranked(place, None, None, None, SEED, table,
                                                 lambda solved: collides(pan(solved.held_state)), log=log.append)
        return solved, why, log

    def pan(joints):
        return round(float(np.degrees(joints[PAN])), 1)

    run.pan = lambda solved: pan(dict(zip(solved.held["joint_names"], solved.held["joint_values"])))
    return run


def test_the_clearest_chain_is_kept_and_equals_stay_in_the_tables_order(ranked):
    """Chains clearer than the band tie (their distances are not listed): the table's order, nearest the saved pose."""
    solved, why, _log = ranked(_table((10.0, 20.0, 0.004), (50.0, 60.0, 0.008), (90.0, 100.0, 0.008)))
    assert why == "" and ranked.pan(solved) == 50.0 and np.allclose(solved.base_mm, SEED)
    assert solved.approach["joint_values"] == [pytest.approx(np.radians(60.0))]


def test_a_chain_whose_approach_is_on_another_branch_is_passed_over(ranked):
    """B39's failure, in the chains: the approach nearest the grasp's branch is another one (the pan 120° away). The
    next chain is tried; a whole turn between the two poses is no other branch."""
    solved, why, log = ranked(_table((-152.8, -32.8, 0.009), (10.0, 380.0, 0.008)))
    assert why == "" and ranked.pan(solved) == 10.0
    assert [line for line in log if "another IK branch" in line and "120°" in line]
    solved, why, _log = ranked(_table((-152.8, -32.8, 0.009)))
    assert solved is None and "another IK branch" in why


def test_a_chain_must_pass_the_last_checks(ranked):
    """compas_fab's own check of the two states, then the hold while it lasts (`clear`); the next chain is tried."""
    table = _table((10.0, 20.0, 0.009), (50.0, 60.0, 0.008), (90.0, 100.0, 0.007))
    solved, _why, log = ranked(table, compas_fails=lambda held: held == 10.0,
                               collides=lambda held: ["release, held: a x b"] if held == 50.0 else [])
    assert ranked.pan(solved) == 90.0
    assert [line for line in log if "compas_fab's collision check fails at the approach (in collision)" in line]
    solved, why, _log = ranked(table, collides=lambda held: ["release, held: a x b"])
    assert solved is None and why == "release, held: a x b"


@pytest.mark.parametrize("low, words", [(0.0004, "no IK branch keeps 1 mm clearance; the best is 0.4 mm apart"),
                                        (-0.003, "every IK branch collides; the best is 3.0 mm deep")])
def test_no_chain_with_the_clearance_says_which_pair(ranked, low, words):
    """The rule of Cindy's solve: every pair the base can change `config.BASE_NUDGE_CLEARANCE_M` apart."""
    solved, why, _log = ranked(_table((10.0, 20.0, low), (50.0, 60.0, low - 0.001)))
    assert solved is None and why == f"{words} (ur_arm_forearm_link <-> B2, at the grasp)"


def test_no_chain_is_out_of_reach(ranked):
    assert "on no IK branch" in ranked(_table())[1]


@pytest.mark.parametrize("approach_pan, counts", [(-140.0, True), (-32.8, False)])
def test_an_approach_on_another_branch_does_not_count(monkeypatch, approach_pan, counts):
    """B39: the approach solved with the pan 120° from the grasp (the elbow flipped): no straight move joins them.
    The gradient IK's, where the chains cannot be used; theirs: `test_a_chain_whose_approach_is_on_another_branch_...`.
    """
    from core import support_base, support_ik

    groups = iter([{"joint_names": ["ur_arm_shoulder_pan_joint"], "joint_values": [float(np.radians(value))]}
                   for value in (-152.8, approach_pan)])
    monkeypatch.setattr(support_ik, "solve_support_ik", lambda *_, **__: SimpleNamespace())
    monkeypatch.setattr(support_ik, "extract_group_config", lambda *_: next(groups))
    solved, why = support_base._solve_at(None, None, None, SEED, np.eye(4), False, clear=None)
    assert (solved is not None) == counts
    assert why == "" if counts else "another IK branch" in why and "120°" in why


# ---------------------------------------------------------------------------
# The whole solve on the planning fixture
# ---------------------------------------------------------------------------

from test_process_planning import setup  # noqa: E402,F401  (the fixture)


def test_alices_hold_on_the_fixture_is_solved_by_the_chains(setup, monkeypatch):  # noqa: F811
    """`solve_hold` at the saved base, through tamp's placement code with her own ssik solver: her saved arm pose is
    kept (the nearest of the chains that are clear), the flange is on the grasp and on the approach, one IK branch."""
    from husky_assembly_tamp.keyframe import config as tamp_config, ssik_client
    from scaffolding_assembly_core.kinematics import link_pose
    from core import keyframe_store, process_planning, process_source, support_base

    try:
        ssik_client.solve("alice", np.eye(4), max_solutions=1)
    except Exception as exc:  # noqa: BLE001 -- no sidecar on this machine
        pytest.skip(f"ssik is not available: {exc}")
    monkeypatch.setattr(tamp_config, "IK_BACKEND", "ssik")
    process, store, _reach, tool0, _rebuild = setup
    alice = "robots/alice"
    saved = process.actions["B1_HR"].movements[0].start.robots[alice]
    base_mm, tool0_mm = (np.array(pose.matrix(), dtype=float) for pose in (saved.base, tool0))
    base_mm[:3, 3] *= 1000.0
    tool0_mm[:3, 3] *= 1000.0
    mirror, state = process_planning.hold_solve_state(process, store, "bars/B1", log=lambda *_: None)
    log = []
    with mirror.lend() as planner:
        solved, why = support_base.solve_hold(process, store, "bars/B1", planner, state, mirror.cell, base_mm, tool0_mm,
                                              None, mode="single", log=log.append)
    assert solved is not None, (why, log)
    assert [line for line in log if line.startswith("chain 1 of")], log
    held, approach = (dict(zip(group["joint_names"], group["joint_values"]))
                      for group in (solved.held, solved.approach))
    for joints, flange_mm in ((held, tool0_mm), (approach, keyframe_store.approach_tool0_from_grasp(tool0_mm))):
        flange = link_pose(process.robots[alice].urdf, saved.base, joints, "ur_arm_tool0")
        assert np.allclose(np.array(flange.position) * 1000.0, np.asarray(flange_mm)[:3, 3], atol=1e-2)
    assert process_source.branch_step([held, approach])[1] < np.radians(45.0)
    assert process_source.branch_step([held, dict(saved.joints)])[1] < 1e-3
    assert np.allclose(solved.base_mm, base_mm)


def test_an_error_while_listing_the_ik_branches_falls_back_to_the_gradient_ik(hold, monkeypatch):
    """E.g. this robot's ssik solver is not built: the hold is still solved, as before the chains."""
    from core import support_base

    def broken(*_):
        raise RuntimeError("ssik solve error (alice)")

    run = hold
    original = monkeypatch.setattr

    def setattr_but_chains(target, name, value, *a, **k):
        original(target, name, broken if name == "chains_at" else value, *a, **k)

    monkeypatch.setattr = setattr_but_chains
    solved, why, tried = run(mode="single", table="a table")
    assert solved is not None and why == "" and tried == ["seed"]
    assert run.seen["ranked"] == 0 and run.seen["gradient"] > 0
    assert any("could not be listed" in line for line in run.seen["log"]), run.seen["log"]
    assert support_base.chains_at is broken
