"""ResolveCollision's base nudge (`core.base_nudge` on tamp's `placement`): the frame, the branch tests, and the whole
chain on the planning fixture (ssik through its sidecar; skipped without it)."""

from contextlib import contextmanager
from types import SimpleNamespace

import numpy as np
import pytest

from core import base_nudge
from husky_assembly_tamp.placement import solve
from husky_assembly_tamp.placement.branch import _arm_pose_and_jacobian, branch_change, follow_arm, wrapped
from husky_assembly_tamp.placement.frame import frame_at, nudge_of, turn_centre

# ---------------------------------------------------------------------------
# frame_at / turn_centre
# ---------------------------------------------------------------------------

SEED = np.array([[0.0, -1.0, 0.0, 1000.0],
                 [1.0, 0.0, 0.0, 2000.0],
                 [0.0, 0.0, 1.0, 50.0],
                 [0.0, 0.0, 0.0, 1.0]])  # facing world +Y, standing at (1000, 2000, 50) mm


def test_no_nudge_is_the_seed_and_a_shift_follows_the_seeds_own_axes():
    assert np.allclose(frame_at(SEED, (0, 0, 0), (300.0, 0.0), 0.5), SEED)
    shifted = frame_at(SEED, (0.010, 0.0, 0.0), (300.0, 0.0), 0.5)  # 10 mm along the seed's x = world +Y
    assert np.allclose(shifted[:3, 3], [1000.0, 2010.0, 50.0])
    assert np.allclose(shifted[:3, :3], SEED[:3, :3])


def test_a_turn_keeps_the_centre_where_it_was_and_the_ground_plane():
    centre = (300.0, 100.0)
    turned = frame_at(SEED, (0.0, 0.0, 0.5 * np.radians(10.0)), centre, 0.5)  # 10 degrees
    point = np.array([*centre, 0.0, 1.0])
    assert np.allclose(turned @ np.linalg.solve(turned, SEED @ point), SEED @ point)
    assert np.allclose((np.linalg.inv(SEED) @ turned @ point)[:3], (*centre, 0.0))
    assert np.allclose(turned[:3, 2], SEED[:3, 2])
    assert np.degrees(np.arccos(np.clip(turned[:3, 0] @ SEED[:3, 0], -1, 1))) == pytest.approx(10.0)


def test_nudge_of_undoes_frame_at():
    centre = (300.0, 100.0)
    for u in ((0.0, 0.0, 0.0), (0.012, -0.004, 0.0), (-0.003, 0.02, 0.5 * np.radians(4.0))):
        assert np.allclose(nudge_of(SEED, frame_at(SEED, u, centre, 0.5), centre, 0.5), u)


def test_turn_centre_is_the_targets_centroid_in_the_seeds_plane():
    local = np.array([[400.0, 300.0, 900.0], [400.0, -300.0, 900.0], [600.0, 300.0, 700.0], [600.0, -300.0, 700.0]])
    world = (SEED @ np.c_[local, np.ones(4)].T).T[:, :3]
    centre, rho = turn_centre(SEED, world)
    assert np.allclose(centre, (500.0, 0.0))
    assert rho == pytest.approx(np.hypot(0.1, 0.3))


# ---------------------------------------------------------------------------
# branch_change
# ---------------------------------------------------------------------------

LOWER, UPPER = [-2 * np.pi] * 6, [2 * np.pi] * 6
SEEDQ = [0.3, -1.2, 1.5, -1.0, 1.2, 0.4]


def test_a_nearby_pose_is_on_the_branch():
    assert branch_change(np.add(SEEDQ, 0.05), SEEDQ, LOWER, UPPER, np.radians(45), 1.0, 1.2) == ""


def test_the_elbow_and_wrist_signs_and_their_singular_bands():
    flipped = list(SEEDQ)
    flipped[2] = -0.2
    assert branch_change(flipped, SEEDQ, LOWER, UPPER, np.radians(45)).startswith("elbow (it would flip")
    near = list(SEEDQ)
    near[4] = np.radians(1.0)
    assert branch_change(near, SEEDQ, LOWER, UPPER, np.radians(45)).startswith("wrist (near a singular")
    # * q5 near pi is singular too: sin q5 goes through 0 there.
    at_pi = list(SEEDQ)
    at_pi[4] = np.pi - np.radians(1.0)
    assert branch_change(at_pi, SEEDQ, LOWER, UPPER, np.radians(180)).startswith("wrist (near a singular")


def test_the_shoulder_by_the_jacobian_the_spread_and_the_limits():
    assert branch_change(SEEDQ, SEEDQ, LOWER, UPPER, np.radians(45), -1.0, 1.0).startswith("shoulder (it would flip")
    assert branch_change(SEEDQ, SEEDQ, LOWER, UPPER, np.radians(45), 0.05, 1.0).startswith("shoulder (near")
    far = list(SEEDQ)
    far[0] += np.radians(60)
    assert branch_change(far, SEEDQ, LOWER, UPPER, np.radians(45)).startswith("configuration")
    assert branch_change(SEEDQ, SEEDQ, [0.5] * 6, UPPER, np.radians(45)).startswith("joints")


# ---------------------------------------------------------------------------
# The whole chain on the planning fixture
# ---------------------------------------------------------------------------

from test_process_planning import setup  # noqa: E402,F401  (the fixture)


def _ssik_or_skip():
    from husky_assembly_tamp.keyframe import ssik_client
    try:
        ssik_client.solve("left", np.eye(4) @ np.diag([1, 1, 1, 1]) + np.array([[0, 0, 0, 0.4], [0, 0, 0, 0.1],
                                                                                 [0, 0, 0, 0.3], [0, 0, 0, 0]]))
    except Exception as exc:  # noqa: BLE001
        pytest.skip(f"ssik sidecar not available: {exc}")


CRATE = "obstacles/crate"
BOX = "obstacles/box"
FOREARM = "robots/cindy/left_ur_arm_forearm_link"


def _placed(setup, name, at, box_m, target, gap):
    """The fixture's process with a cube `box_m` wide at `at(s)`, s found by secant steps from 0.3 until the
    smallest signed distance (as PyBullet measures it, at assembled) between the cube and `target` is `gap`.

    Args:
        at: s -> the cube's centre (3,), metres.
        target: part -> True for the robot parts that count.
    """
    from scaffolding_assembly_core.geometry import BoxShape, Geometry, Pose
    from scaffolding_assembly_core.process import BodySpec
    from core.process_planning import movement, pose_distances

    _process, store, reach, _, rebuild = setup
    keyframes = dict(approach=reach, assembled=reach, retreat=reach)
    box = BoxShape((box_m, box_m, box_m))

    def build(s):
        return rebuild(bodies={name: BodySpec(name, Pose(tuple(at(s))), Geometry((box,), (box,)))}, **keyframes)

    def distance(process):
        scene = process.scene_at(movement(process, "bars/B1", "J", "J_insert"))
        found = pose_distances(store, scene, "robots/cindy", 1.0, log=lambda *_: None)
        return min(d for (a, b), d in found.items() if name in (a, b) and target(b if a == name else a))

    s0, d0 = 0.3, distance(build(0.3))
    s, d = s0 - (d0 - gap), None
    for _ in range(8):
        d = distance(build(s))
        if abs(d - gap) < 1e-4:
            break
        s, s0, d0 = s - (d - gap) * (s - s0) / (d - d0), s, d
    assert d == pytest.approx(gap, abs=2e-4)
    return build(s)


def _with_crate(setup, overlap: float = 0.003, along: float = 0.5):
    """The fixture's process with a 40 mm crate `overlap` metres into Cindy's left forearm at the reach pose.

    Placed out from the forearm, `along` of the way from the elbow to wrist 1 (the forearm, because the fixture's
    reach pose is its home pose with the elbows bent: anything on the upper arm hits it at home too), square to the
    arm and level, then moved in until the signed distance (as PyBullet measures it) is -overlap.
    """
    from scaffolding_assembly_core.geometry import Pose
    from scaffolding_assembly_core.kinematics import link_pose

    _process, _store, reach, _, rebuild = setup
    urdf = rebuild(approach=reach, assembled=reach, retreat=reach).robots["robots/cindy"].urdf
    start, end = (np.array(link_pose(urdf, Pose(), reach, f"left_ur_arm_{link}").position)
                 for link in ("forearm_link", "wrist_1_link"))
    middle = start + along * (end - start)
    out = np.cross(end - start, [0.0, 0.0, 1.0])
    out /= np.linalg.norm(out)
    if out[:2] @ middle[:2] < 0.0:
        out = -out
    return _placed(setup, CRATE, lambda s: middle + s * out, 0.04, lambda part: part == FOREARM, -overlap)


def _with_box_behind(setup, gap: float = 0.020):
    """The fixture's process with a 100 mm box behind Cindy's chassis, low (centre 0.2 m up), `gap` metres from the
    nearest of her parts: what limits the base's margin."""
    return _placed(setup, BOX, lambda s: np.array([-0.4 - s, 0.0, 0.2]), 0.1,
                   lambda part: part.startswith("robots/cindy/"), gap)


@contextmanager
def _reach_chain(setup, process):
    """At the seed (the world origin), with the planner lent: the clearest chain through the reach pose at assembled.

    Yields:
        SimpleNamespace: planner, movements, scenes, arms (left, right), moving (`BaseGroups`), band (first pass),
        table (`ChainTable`), chain.
    """
    from core.process_planning import KEYFRAME_MOVEMENTS, keyframe_movements, movement

    _process, store, reach, _, _rebuild = setup
    mirror, movements = keyframe_movements(process, store, "bars/B1")
    scenes = {role: process.scene_at(movement(process, "bars/B1", *KEYFRAME_MOVEMENTS[role]))
              for role in base_nudge.ROLES}
    seed = np.eye(4)
    with mirror.lend() as planner:
        arms, moving = base_nudge.arms_of(planner, "robots/cindy", movements["M2"].start_state)
        band = base_nudge.RANKING_BAND_M
        table = base_nudge.chain_table(planner, store, "robots/cindy", movements, scenes, seed, arms=arms,
                                       depends=moving.depends, band=band)
        # * The bar was built from the reach pose: some chain goes through it.
        names = [name for arm in arms for name in arm.joints]

        def off(chain):
            return max(abs(wrapped(chain.joints["M2"][name] - reach[name])) for name in names)

        through = [chain for chain in table.chains if off(chain) < 1e-3]
        assert through
        chain = max(through, key=lambda chain: chain.lowest(band))
        yield SimpleNamespace(planner=planner, movements=movements, scenes=scenes, arms=arms, moving=moving,
                              band=band, table=table, chain=chain, store=store, process=process)


def _probe(at, band):
    from core.process_planning import home_check

    return base_nudge.ChainProbe(
        at.planner, at.store, "robots/cindy", at.movements, at.scenes, at.chain, np.eye(4),
        snap=lambda point: (np.asarray(point, dtype=float), np.array([0.0, 0.0, 1.0])),
        home_check=home_check(at.process, at.store, "bars/B1", log=lambda *_: None), arms=at.arms,
        depends=at.moving.depends, band=band, max_mm=150.0, max_deg=10.0, branch_deg=45.0, log=lambda *_: None)


def _raise(at, aim, **options):
    """`base_tolerance.raise_margin` on the chain, as RSIKKeyframe runs it: (the probe, what it raised, the trial
    there)."""
    from core import base_tolerance
    from core.process_planning import home_distances

    band = base_nudge.MARGIN_BAND_M
    probe = _probe(at, band)
    home = home_distances(at.process, at.store, "bars/B1", band, log=lambda *_: None)
    raised = base_tolerance.raise_margin(np.eye(4), lambda frames: probe.limits(frames, 0.001, home),
                                         lambda frame: True, aim=aim, far=band, max_steps=15, **options)
    return probe, raised, probe.at([raised.frame])[0]


def test_resolve_moves_the_base_off_a_crate_and_its_poses_pass_the_full_check(setup):
    """A crate 3 mm into the left forearm: the base moves until every pair the base can change keeps 1 mm and on to a
    margin, on the same branch, with the real home check; the poses it followed there pass compas_fab's full check."""
    _ssik_or_skip()
    with _reach_chain(setup, _with_crate(setup)) as at:
        chain, band = at.chain, at.band
        assert not at.table.fixed
        # * At the seed the crate is the only thing overlapping along the chain (the forearm, maybe the upper arm): 3 mm
        #   at assembled, deeper at the retreat, where the arms pull back towards it.
        overlaps = {key: round(d, 4) for key, d in chain.distances.items() if d < 0}
        assert all(CRATE in key for key in overlaps), overlaps
        assert overlaps[("M2", FOREARM, CRATE)] == pytest.approx(-0.003, abs=3e-4)
        here = _probe(at, band)(np.zeros(3))
        assert here.allowed
        assert here.lowest(band) == pytest.approx(chain.lowest(band), abs=2e-4)  # the same poses, two ways
        steps = []
        probe, raised, trial = _raise(at, 1.0, on_step=lambda n, frame, margin: steps.append(margin.k))
        assert steps == sorted(steps)  # every kept step raised the estimate
        assert raised.margin.k >= 0.0, raised.margin.key
        assert trial.allowed and trial.lowest(probe.band) >= 0.001
        moved_mm, turned_deg = probe.moved(nudge_of(np.eye(4), raised.frame, probe.centre_mm, probe.rho_m))
        assert 0.0 < moved_mm <= 150.0 and abs(turned_deg) <= 10.0
        assert solve.full_check(at.planner, trial.data.states) == ("", "")


def test_the_base_moves_off_a_box_and_its_certified_tolerance_grows(setup):
    """A box 10 mm behind the chassis, nothing overlapping: the base is clear, but may miss its spot by less than a
    sigma backward. It moves away from the box; the certified tolerance, which the search does not use, grows with the
    estimate, every pair keeps 1 mm, and the poses pass compas_fab's full check."""
    from core import base_tolerance
    from core.process_planning import home_distances

    _ssik_or_skip()
    with _reach_chain(setup, _with_box_behind(setup, gap=0.010)) as at:
        assert at.chain.lowest(at.band) >= 0.001  # clear at the seed: only the margin is missing
        band = base_nudge.MARGIN_BAND_M
        probe = _probe(at, band)
        home = home_distances(at.process, at.store, "bars/B1", band, log=lambda *_: None)

        def certified(frame):
            def check(frames):
                return [trial.allowed and trial.lowest(band) >= 0.001 for trial in probe.at(frames)]

            return base_tolerance.certify(frame, check).k

        def measure(frames):
            return probe.limits(frames, 0.001, home)

        before = base_tolerance.estimate(np.eye(4), measure, far=band)
        assert any(BOX in str(part) for part in before.key), before.key
        assert before.k == pytest.approx(certified(np.eye(4)), abs=0.3)
        raised = base_tolerance.raise_margin(np.eye(4), measure, lambda frame: True, aim=2.5, far=band, max_steps=15)
        assert raised.steps > 0
        assert raised.margin.k > before.k + 0.5
        assert certified(raised.frame) > certified(np.eye(4)) + 0.5
        trial = probe.at([raised.frame])[0]
        assert trial.allowed and trial.lowest(band) >= 0.001
        assert solve.full_check(at.planner, trial.data.states) == ("", "")


def test_the_ranked_solve_finds_a_chain_at_least_as_clear_as_tamps_without_its_collision_checks(setup, monkeypatch):
    """The ranked solve's core (RSIKKeyframe `_solve_chain_ranked`): every chain at a base from ssik's branches,
    measured with the core's distances only (no compas_fab collision check), the best followed by Newton's method
    onto the targets. It is clear, and keeps at least the clearance of the chain tamp's greedy solver picks."""
    import time

    from husky_assembly_tamp.keyframe import config as tamp_config
    from husky_assembly_tamp.keyframe import ik_keyframe
    from core import config

    _ssik_or_skip()
    monkeypatch.setattr(tamp_config, "IK_BACKEND", "ssik")
    _process, _store, reach, _, rebuild = setup
    with _reach_chain(setup, rebuild(approach=reach, assembled=reach, retreat=reach)) as at:
        real, calls = at.planner.check_collision, []
        monkeypatch.setattr(at.planner, "check_collision", lambda *a, **k: (calls.append(1), real(*a, **k))[1])
        started = time.perf_counter()
        table = base_nudge.chain_table(at.planner, at.store, "robots/cindy", at.movements, at.scenes, np.eye(4),
                                       arms=at.arms, depends=at.moving.depends, band=at.band)
        ranked_s = time.perf_counter() - started
        monkeypatch.setattr(at.planner, "check_collision", real)
        assert calls == []  # branches listed without a single compas_fab collision check
        assert not table.fixed
        chains = sorted(table.chains, key=lambda c: -c.lowest(at.band))
        assert chains
        best = chains[0]
        trial = _probe(SimpleNamespace(**{**vars(at), "chain": best}), at.band)(np.zeros(3))
        assert trial.allowed, (trial.why, trial.detail)
        assert trial.lowest(at.band) >= config.BASE_NUDGE_CLEARANCE_M  # the solve's rule: 1 mm, as ResolveCollision
        assert solve.full_check(at.planner, trial.data.states) == ("", "")

        started = time.perf_counter()
        solved = ik_keyframe.solve_keyframe_chain(
            at.planner, [(role, at.movements[role]) for role in base_nudge.ROLES], np.eye(4), check_collision=True,
            home_conf_12=config.HUSKY_DUAL_ARM_HOME_CONF_12)
        greedy_s = time.perf_counter() - started
        assert solved is not None

        names = [name for arm in at.arms for name in arm.joints]

        def same(chain):
            return all(abs(wrapped(chain.joints[role][name] - solved[role].robot_configuration[name])) < np.radians(2.0)
                       for role in base_nudge.ROLES for name in names)

        greedy = next((c for c in chains if same(c)), None)
        assert greedy is not None  # tamp's chain is one of the ranked ones
        assert best.lowest(at.band) >= greedy.lowest(at.band)
        print(f"ranked table {ranked_s:.2f} s ({len(chains)} chains), tamp's greedy solve {greedy_s:.2f} s")


def test_the_home_check_is_the_monitors_home_in_the_way_homes_world(setup):
    """`process_planning.home_check`: the R_home target joints (the fixed home the monitor plans its way home to) in
    the R_home scene. At the fixture's base the arms at home touch nothing; a box where wrist 1 is at home fails it."""
    from scaffolding_assembly_core.geometry import BoxShape, Geometry, Pose
    from scaffolding_assembly_core.kinematics import link_pose
    from scaffolding_assembly_core.process import BodySpec
    from core import config
    from core.process_planning import home_check, movement

    _process, store, reach, _, rebuild = setup
    process = rebuild(approach=reach, assembled=reach, retreat=reach)
    home = movement(process, "bars/B1", "R", "R_home").target.joints["robots/cindy"]
    names = [f"{side}_ur_arm_{joint}" for side in ("left", "right") for joint in (
        "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")]
    assert [home[name] for name in names] == pytest.approx(list(config.HUSKY_DUAL_ARM_HOME_CONF_12), abs=1e-12)
    assert home_check(process, store, "bars/B1", log=lambda *_: None)(np.eye(4)) is not None

    wrist = link_pose(process.robots["robots/cindy"].urdf, Pose(), home, "left_ur_arm_wrist_1_link").position
    box = BoxShape((0.05, 0.05, 0.05))
    boxed = rebuild(bodies={BOX: BodySpec(BOX, Pose(tuple(wrist)), Geometry((box,), (box,)))},
                    approach=reach, assembled=reach, retreat=reach)
    assert home_check(boxed, store, "bars/B1", log=lambda *_: None)(np.eye(4)) is None


def test_an_arm_is_followed_at_any_heading_of_the_base(setup):
    """The Jacobian is the world's however the base is turned, so Newton's method converges at every heading."""
    from compas.geometry import Frame

    process, _store, *_ = setup
    with _reach_chain(setup, process) as at:
        names, end = at.arms[0].joints, at.arms[0].end_link
        for degrees in (0.0, 60.0, 90.0, 178.0):
            angle = np.radians(degrees)
            frame = np.eye(4)
            frame[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
            at.planner.set_robot_cell_state(base_nudge.pose_state(at.movements["M2"], at.chain.joints["M2"], frame))
            seed = np.array([at.chain.joints["M2"][name] for name in names])
            wanted = seed + np.radians([1.0, -1.0, 1.5, 1.0, -1.0, 2.0])
            point, rotation, _ = _arm_pose_and_jacobian(at.planner.client, names, end, wanted)
            target = Frame(point.tolist(), rotation[:, 0].tolist(), rotation[:, 1].tolist())
            found = follow_arm(at.planner.client, names, end, seed, target)
            assert found is not None, degrees
            assert np.allclose(found[0], wanted, atol=1e-4), degrees


def test_a_support_robots_one_arm_goes_through_the_same_code(setup):
    """tamp's placement for one arm: Alice's chains at her hold's base from her own ssik solver, her saved pose among
    them, and one followed to a base turned and moved off it, where her flange is still at the grasp."""
    from core import config, process_planning
    from husky_assembly_tamp.placement import arms, chain, probe
    from scaffolding_assembly_core.kinematics import link_pose
    from scaffolding_assembly_core.geometry import Pose
    from scaffolding_assembly_core.mirrors.compas import frame_from_pose

    _ssik_or_skip()
    process, store, _reach, tool0, _rebuild = setup
    alice, urdf = "robots/alice", process.robots["robots/alice"].urdf
    saved = process.actions["B1_HR"].movements[0].start.robots[alice]
    base_mm = np.array(saved.base.matrix())
    base_mm[:3, 3] *= 1000.0
    higher = Pose((*tool0.position[:2], tool0.position[2] + 0.03), tool0.orientation)
    targets = {"held": {"arm": frame_from_pose(tool0)}, "approach": {"arm": frame_from_pose(higher)}}
    mirror, state = process_planning.hold_solve_state(process, store, "bars/B1", log=lambda *_: None)
    worlds = {role: process_planning.PoseWorld(store, process_planning.hold_scene(process, "bars/B1"), alice,
                                               ["ur_arm"], log=lambda *_: None) for role in targets}
    with mirror.lend() as planner:
        arm = arms.arm(planner.client.robot_cell, "arm", config.SUPPORT_GROUP, "alice")
        depends = arms.base_groups(alice, planner.client.robot_cell.robot_model, [arm.joints], state).depends
        table = chain.chain_table(planner, [arm], list(targets), targets, worlds, base_mm, depends=depends, band=0.05)
        assert 1 <= len(table.chains) <= 8

        def off(found):
            return max(abs(wrapped(found.joints["held"][name] - saved.joints[name])) for name in arm.joints)

        mine = min(table.chains, key=off)
        assert off(mine) < 1e-3
        followed = probe.ChainProbe(planner, [arm], list(targets), targets, worlds, mine, base_mm, depends=depends,
                                    band=0.05)
        here, there = followed.many([np.zeros(3), np.array([0.006, -0.004, 0.01])])
        assert here.allowed and there.allowed, (here.why, there.why, there.detail)
        assert here.lowest(0.05) == pytest.approx(mine.lowest(0.05), abs=1e-4)
        moved = there.data.frame.copy()
        moved[:3, 3] /= 1000.0
        flange = link_pose(urdf, Pose.from_matrix(moved), {**saved.joints, **there.data.joints["held"]}, "ur_arm_tool0")
        assert np.allclose(flange.position, tool0.position, atol=1e-5)
        assert solve.certify(followed, -1.0)[0].k > 0.0  # ? -1 m: only her reach and her branch limit it


def test_many_bases_are_measured_as_the_core_would_with_a_full_sync_each(setup):
    """`ChainProbe.many` syncs each pose once and moves only the robot; the distances are the core's for each base."""
    from core import process_planning
    from core.process_display import place
    from scaffolding_assembly_core.geometry import Pose

    process = _with_crate(setup)
    store = setup[1]
    with _reach_chain(setup, process) as at:
        probe = _probe(at, at.band)
        points = [np.zeros(3), np.array([0.004, 0.0, 0.0]), np.array([-0.003, 0.005, 0.002]), np.array([9.0, 0.0, 0.0])]
        trials = probe.many(points)
        assert [trial.why for trial in trials] == ["", "", "", "bound"]
        assert [world.syncs for world in probe._worlds.values()] == [1, 1, 1]
        for u, trial in zip(points[:3], trials):
            frame = probe.frame(u)
            base = frame.copy()
            base[:3, 3] /= 1000.0
            expected = {}
            for role in base_nudge.ROLES:
                scene = at.scenes[role].copy()
                place(scene, "robots/cindy", Pose.from_matrix(base), trial.data.joints[role])
                expected.update({(role, a, b): d for (a, b), d in process_planning.pose_distances(
                    store, scene, "robots/cindy", at.band).items() if at.moving.depends(a, b)})
            assert trial.distances and set(trial.distances) == set(expected)
            assert max(abs(trial.distances[key] - expected[key]) for key in expected) < 1e-6
            # * Alone, after the syncs above used the same planning world: it notices and syncs its scenes again.
            alone = probe(u)
            assert set(alone.distances) == set(expected)
            assert max(abs(alone.distances[key] - expected[key]) for key in expected) < 1e-6
            # * The compas_fab states, built on demand, are those poses.
            state = trial.data.states["M2"]
            assert state.robot_base_frame is not None
            assert all(abs(state.robot_configuration[name] - value) < 1e-12
                       for name, value in trial.data.joints["M2"].items())


def test_the_base_searchs_home_check_is_compas_fabs_for_the_whole_state_at_each_base(setup):
    """`HomeCheck` writes the scene once and moves the robot: same verdicts as compas_fab's check of the full state."""
    from compas_fab.backends import CollisionCheckError
    from husky_assembly_tamp.keyframe.dual_arm_ik import apply_base_frame_mm
    from core import base_search

    process = _with_box_behind(setup, 0.020)
    with _reach_chain(setup, process) as at:
        check = base_search.HomeCheck(at.planner, at.movements, 0.0, log=lambda line: None)
        verdicts = []
        for n, (x, y, degrees) in enumerate([(0, 0, 0), (-60, 0, 0), (-400, 0, 0), (300, 100, 90), (-300, 50, 178)]):
            angle = np.radians(degrees)
            frame = np.eye(4)
            frame[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
            frame[:2, 3] = (x, y)
            clear = check(frame) is not None
            state = at.movements["M4"].start_state.copy()
            state.robot_configuration = at.movements["M4"].target_configuration.copy()
            apply_base_frame_mm(state, frame)
            if n % 2:
                assert (check(frame) is not None) == clear  # ? the world still as it wrote it
            try:
                at.planner.check_collision(state, {"full_report": False, "verbose": False})
                expected = True
            except CollisionCheckError:
                expected = False
            assert clear == expected, (x, y, degrees)
            verdicts.append(clear)
        assert True in verdicts and False in verdicts
