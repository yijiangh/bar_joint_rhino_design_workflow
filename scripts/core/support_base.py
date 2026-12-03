"""Where a support robot (Alice, Belle) stands for a hold: the bases tried, and what one must pass.

RSIKKeyframe's support flow and RSIKKeyframeAll's support pass both solve a hold here (`solve_hold`). The bases come
from the search Cindy uses (`base_search.proposals`), with one arm and two flange targets (held, approach). Her arm at
home is the SRDF's stow pose (`config.SUPPORT_STOW_CONF_6`). Rhino-free; needs a lent planner.

A base counts when the arm reaches the grasp and the approach there on one IK branch, every pair of parts the base can
change at least `config.BASE_NUDGE_CLEARANCE_M` apart, and the hold is clear where it is let go and at every pose Cindy
has while it lasts (`process_planning.hold_collisions`). A base the search proposes must also have a straight way out,
both when the robot arrives and when it leaves. The picked or saved base is always tried first, as it is, and a missing
way out is only printed there; with ``"single"`` it is the only one.

The arm poses at a base come from the code Cindy's do (`husky_assembly_tamp.placement`, here with one arm and the poses
`ROLES`): every chain of IK branches from ssik, the clearest first, followed by Newton's method, kept after the last
checks (`_solve_ranked`). The base is not moved for the chain: the search around it is this module's. Where that cannot
run (collisions off, tamp's IK backend not ssik, or an ssik solver that does not fit the robot's URDF), they come from
compas_fab's gradient IK (`_solve_at`).

The grasp fixes where the gripper is. When the first base fails, the gripper is checked on its own: if it hits something
there (B47: Cindy's wrist), no base can work and the search ends with that reason.
"""

from __future__ import annotations

import os
from types import SimpleNamespace
from typing import Callable, Iterator, NamedTuple, Optional, Tuple

import numpy as np

import session_log
from core import base_region, base_search, config, keyframe_store, process_planning, process_source, support_ik

#: `store` key of the support arms' `base_region.wrist_reach`: it takes about a second to find.
REACH_KEY = "bar_joint:support_wrist_reach"
#: A hold's two poses, the grasp first: its IK branch fixes the approach's. And their words in a line.
ROLES = ("held", "approach")
POSES = {"held": "the grasp", "approach": "the approach"}
#: Where an overlap no base changes is (`ChainTable.fixed`), as `process_planning.hold_grasp_collisions` words it.
FIXED_AT = {"held": "where it grips", "approach": "at its approach"}
#: Distances are listed up to this while ranking the chains at a base, metres; chains clearer than this tie, and the one
#: nearest the saved pose goes first (`Placement.near`). ? Cindy's 68 mm would rank a hold's chains by chance: the UR's
#: base and upper arm are 15.2 to 15.4 mm apart at every pose (measured on the six holds of 261120_tolerance_autosolve),
#: so that pair would be the smallest distance of every clear chain.
RANKING_BAND_M = 0.010
#: ssik's answer may leave the flange this far from its target on the robot's URDF, metres and radians. Farther: the
#: solver was built from another URDF (ssik's are built from one calibrated URDF each).
SSIK_FIT = 1.0e-4


class Solved(NamedTuple):
    """A hold that works: the base (4, 4) in mm, its two states, and the arm's joints in each as keyframe groups."""

    base_mm: np.ndarray
    held_state: object
    approach_state: object
    held: dict
    approach: dict


class Placement(NamedTuple):
    """What the ranked solve of one hold needs (`placement`).

    Attributes:
        arm: The support arm (tamp's `placement.arms.Arm`).
        targets: Role -> {"arm": the flange's world frame, a compas `Frame` in metres}.
        flanges: Role -> the same as (4, 4) matrices, metres.
        worlds: Role -> the world the pose is measured in (`process_planning.PoseWorld`); one for both, the hold's
            solve scene.
        depends: (part, part) -> does the base change their distance? (`BaseGroups.depends`)
        short: A part id without the robot's prefix, for the lines.
        near: The arm's six joints that chains of equal clearance are ranked by, nearest first: the hold's saved pose,
            so a hold that still works keeps its arm pose; none saved: the stow pose.
    """

    arm: object
    targets: dict
    flanges: dict
    worlds: dict
    depends: Callable
    short: Callable
    near: Tuple[float, ...]


def _ground():
    """tamp's ground geometry (loaded late: tamp is on the path once `process_planning` has loaded the core)."""
    from husky_assembly_tamp.keyframe import walkable_ground  # noqa: PLC0415
    return walkable_ground


def stowed_check(planner, state, near_m: float, log=print) -> base_search.HomeCheck:
    """The support robot with its arm stowed in a planning state: `base_search.HomeCheck`, as for Cindy."""
    stowed = state.robot_configuration.copy()
    for joint, value in zip(process_planning.UR_JOINT_NAMES, config.SUPPORT_STOW_CONF_6):
        stowed[f"ur_arm_{joint}"] = float(value)
    return base_search.HomeCheck(
        planner, {"M4": SimpleNamespace(target_configuration=stowed, start_state=state)}, near_m, log=log)


def wrist_reach(store: dict, urdf) -> dict:
    """`base_region.wrist_reach` of the support arm, kept in `store` while the URDF does not change."""
    key = (os.path.abspath(str(urdf)), os.stat(str(urdf)).st_mtime_ns)
    cache = store.setdefault(REACH_KEY, {})
    if key not in cache:
        cache[key] = {"arm": base_region.wrist_reach(urdf, config.SUPPORT_TOOL0_LINK)}
    return cache[key]


def searched_bases(check, reach: dict, seed_mm, tool0_mm, soups, log=print) -> Iterator[np.ndarray]:
    """The bases `base_search` proposes for a hold around its picked or saved one (`config.IK_BASE_SEARCH_*`)."""
    targets = {}
    for name, flange in (("held", tool0_mm), ("approach", keyframe_store.approach_tool0_from_grasp(tool0_mm))):
        metres = np.array(flange, dtype=float)
        metres[:3, 3] /= 1000.0
        targets[name] = {"arm": metres}
    return base_search.proposals(
        soups, base_region.constraints(reach, targets), check,
        lambda point_mm: _ground().closest_point_on_meshes(soups, point_mm),
        seed_frame_mm=seed_mm, free=check.free, log=log, **base_search.search_settings())


def random_bases(seed_mm, soups) -> Iterator[np.ndarray]:
    """Up to `IK_BASE_SAMPLE_MAX_ITER` random bases on the ground within `IK_BASE_SAMPLE_RADIUS`, same heading."""
    yaw = base_search.frame_yaw(seed_mm)
    for offset in _ground().sample_base_offsets(int(config.IK_BASE_SAMPLE_MAX_ITER),
                                                float(config.IK_BASE_SAMPLE_RADIUS)):
        point, normal = _ground().closest_point_on_meshes(soups, seed_mm[:3, 3] + offset)
        if point is not None:
            yield base_region.base_frames(np.asarray(point)[None, :], np.asarray(normal)[None, :], [yaw])[0]


def attempts(mode: str, seed_mm, searched: Callable, soups) -> Iterator[Tuple[str, np.ndarray]]:
    """(label, base) in the order to try: the seed as it is, then what `mode` adds.

    ? Cindy's search leaves the seed out: its descent gives her more margin. A hold has no margin to gain, so a base the
    user picked is kept when it works.
    """
    yield "seed", seed_mm
    if not soups:
        return
    if mode == "optimise":
        for number, frame in zip(range(1, int(config.IK_BASE_SEARCH_MAX_PROPOSALS) + 1), searched()):
            yield f"optimised {number}", frame
    elif mode == "sample":
        for number, frame in enumerate(random_bases(seed_mm, soups), start=1):
            yield f"sample {number}", frame


def placement(process, store: dict, bar: str, planner, state, tool0_mm, log=print) -> Optional[Placement]:
    """A hold as tamp's placement code takes it; None, with a line why, where that code cannot run.

    Args:
        process, store, bar, planner, state, tool0_mm: As `solve_hold`.
    """
    from husky_assembly_tamp.keyframe import config as tamp  # noqa: PLC0415
    from husky_assembly_tamp.placement import arms  # noqa: PLC0415
    from scaffolding_assembly_core.mirrors.compas import frame_from_pose  # noqa: PLC0415

    robot_id = process.actions[f"{process_planning.short(bar)}_H"].robot
    name = robot_id.split("/", 1)[1]
    if tamp.IK_BACKEND != "ssik" or name not in tamp.SSIK_ARM_BUILD:
        why = f"no ssik solver for {name}" if tamp.IK_BACKEND == "ssik" else "tamp's IK backend is not ssik"
        log(f"[!] {why}: the arm poses come from the gradient IK, the first that is clear.")
        return None
    cell = planner.client.robot_cell
    arm = arms.arm(cell, "arm", config.SUPPORT_GROUP, name)
    poses = {"held": process_source.pose_from_mm(tool0_mm),
             "approach": process_source.pose_from_mm(keyframe_store.approach_tool0_from_grasp(tool0_mm))}
    # ? One world for both poses: they are measured in the same scene, so it is synced once per base, not twice.
    world = process_planning.PoseWorld(store, process_planning.hold_scene(process, bar), robot_id, arms=["ur_arm"],
                                       log=lambda *_: None)
    prefix = f"{robot_id}/"
    # ? An unsolved hold's arm is at 0 in its scene (`scenes.seeded`).
    saved = tuple(float(state.robot_configuration[name]) for name in arm.joints)
    return Placement(arm, {role: {"arm": frame_from_pose(pose)} for role, pose in poses.items()},
                     {role: np.array(pose.matrix(), dtype=float) for role, pose in poses.items()},
                     {role: world for role in ROLES},
                     arms.base_groups(robot_id, cell.robot_model, [arm.joints], state).depends,
                     lambda part: part[len(prefix):] if part.startswith(prefix) else part,
                     saved if any(saved) else tuple(float(value) for value in config.SUPPORT_STOW_CONF_6))


def chains_at(place: Placement, planner, base_mm):
    """Every chain of IK branches of a hold at a base (tamp's `placement.chain.chain_table`), nearest `place.near`
    first.

    `solve_ranked` sorts them by clearance and keeps this order among equals.
    """
    from husky_assembly_tamp.placement import chain  # noqa: PLC0415
    from husky_assembly_tamp.placement.branch import wrapped  # noqa: PLC0415

    table = chain.chain_table(planner, [place.arm], ROLES, place.targets, place.worlds, base_mm, depends=place.depends,
                              band=RANKING_BAND_M)
    table.chains.sort(key=lambda found: float(np.linalg.norm(
        wrapped([found.joints["held"][name] - value for name, value in zip(place.arm.joints, place.near)]))))
    return table


def ssik_miss(urdf, place: Placement, base_mm, chain) -> float:
    """How far a chain's joints, as ssik gave them, leave the flange from the grasp on this URDF: the largest
    difference of the two (4, 4) frames, metres and radians. Above `SSIK_FIT`: the solver is another robot's."""
    from scaffolding_assembly_core.kinematics import link_pose  # noqa: PLC0415

    flange = link_pose(urdf, process_source.pose_from_mm(base_mm), chain.joints["held"], place.arm.end_link)
    return float(np.max(np.abs(np.array(flange.matrix(), dtype=float) - place.flanges["held"])))


def _posed(state, base_mm, joints):
    """A copy of a planning state with the robot at a base and these joints."""
    from scaffolding_assembly_core.mirrors.compas import filled  # noqa: PLC0415

    posed = state.copy()
    support_ik.apply_base_frame_mm(posed, base_mm)
    posed.robot_configuration = filled(state.robot_configuration, joints)
    return posed


def _solve_ranked(place: Placement, planner, state, cell, base_mm, table, clear: Callable,
                  log=print) -> Tuple[Optional[Solved], str]:
    """One base, every IK branch looked at: tamp's `placement.solve.solve_ranked` without a move of the base.

    The chains of `table`, the clearest first (clearer than `RANKING_BAND_M`: in the table's order), each followed by
    Newton's method from ssik's joints onto the two targets (so the saved joints are exact in PyBullet). One is kept
    when it stays on its branch, keeps every pair the base can change `config.BASE_NUDGE_CLEARANCE_M` apart, and passes
    the last checks: approach and grasp on one IK branch, compas_fab's full collision check of both states, and `clear`.

    Args:
        table: The chains at this base (`placement.chain.chain_table`).
        clear: Solved -> what the hold collides with while it lasts, [] for nothing.

    Returns:
        tuple: (the hold, "") or (None, why not).
    """
    from husky_assembly_tamp.placement import probe, solve  # noqa: PLC0415

    band, need = RANKING_BAND_M, float(config.BASE_NUDGE_CLEARANCE_M)
    branch_deg = float(config.BASE_NUDGE_MAX_BRANCH_DEG)
    kept, said = [], []

    def follow(chain):
        return probe.ChainProbe(planner, [place.arm], ROLES, place.targets, place.worlds, chain, base_mm,
                                depends=place.depends, band=band, branch_deg=branch_deg, names=POSES)(np.zeros(3))

    def refused(trial) -> str:
        # ! A chain goes on at the approach with the branch nearest the grasp's (`placement.chain._nearest`). Where
        #   that branch does not reach the approach, the nearest is another one (the elbow flipped), and no straight
        #   move joins the two.
        name, step = process_source.branch_step([trial.data.joints[role] for role in ROLES])
        if step > np.radians(branch_deg):
            return (f"the approach is on another IK branch than the grasp ({name} {np.degrees(step):.0f}° apart): "
                    f"no straight move joins them")
        states = [_posed(state, base_mm, trial.data.joints[role]) for role in ROLES]
        role, why = solve.full_check(planner, dict(zip(ROLES, states)))
        if role:
            return f"compas_fab's collision check fails at {POSES[role]} ({(why.splitlines() or [''])[0]})"
        solved = Solved(np.array(base_mm, dtype=float), *states,
                        *(support_ik.extract_group_config(posed, config.SUPPORT_GROUP, cell) for posed in states))
        found = clear(solved)
        if not found:
            kept.append(solved)
        return "; ".join(found)

    def keep(trial, rank) -> str:
        why = refused(trial)
        if why:
            said.append(why)
            log(f"chain {rank}: {why}.")
        return "refused" if why else ""

    with session_log.step("follow chains"):
        found = solve.solve_ranked(table, base_mm, need=need, band=band, follow=follow, keep=keep, short=place.short,
                                   names=POSES, tries=len(table.chains), caught=session_log.caught, log=log)
    if found.trial is not None:
        return kept[-1], ""
    if found.why in ("collides", "close"):
        best = max(table.chains, key=lambda chain: chain.lowest(band))
        role, a, b = best.nearest() or ("held", "?", "?")
        head = ("every IK branch collides" if found.why == "collides"
                else f"no IK branch keeps {1000.0 * need:.0f} mm clearance")
        return None, (f"{head}; the best is {solve.gap_words(best.lowest(band))} ({place.short(a)} <-> "
                      f"{place.short(b)}, at {POSES[role]})")
    return None, {"fixed": "the gripper overlaps something at its target",
                  "reach": "the arm reaches the grasp and its approach on no IK branch"}.get(
                      found.why, said[-1] if said else "no clear IK branch can be followed onto its targets")


def _solve_at(planner, state, cell, base_mm, tool0_mm, collisions: bool,
              clear: Callable) -> Tuple[Optional[Solved], str]:
    """One base by compas_fab's gradient IK, where `_solve_ranked` cannot run: the arm at the grasp, then at the
    approach, then `clear`. The hold, or None and why not."""
    held = support_ik.solve_support_ik(planner, state, base_mm, tool0_mm, check_collision=collisions)
    if held is None:
        return None, "no clear arm pose at the grasp"
    # ? From the held pose: the same IK branch, so the straight move between them stays short.
    approach = support_ik.solve_support_ik(planner, held, base_mm, keyframe_store.approach_tool0_from_grasp(tool0_mm),
                                           check_collision=collisions)
    if approach is None:
        return None, "the grasp works, the approach does not"
    groups = [support_ik.extract_group_config(pose, config.SUPPORT_GROUP, cell) for pose in (held, approach)]
    # ! The IK starts again from a random pose when its first try fails, and may then land on another branch (B39:
    #   the elbow flipped, 120° on the pan). No straight move joins the two, so such a base does not count.
    name, step = process_source.branch_step([dict(zip(g["joint_names"], g["joint_values"])) for g in groups])
    if step > np.radians(float(config.BASE_NUDGE_MAX_BRANCH_DEG)):
        return None, (f"the approach is on another IK branch than the grasp ({name} {np.degrees(step):.0f}° apart): "
                      f"no straight move joins them")
    solved = Solved(np.array(base_mm, dtype=float), held, approach, *groups)
    found = clear(solved) if collisions else []
    return (None, "; ".join(found)) if found else (solved, "")


@session_log.timed()
def solve_hold(process, store: dict, bar: str, planner, state, cell, seed_mm, tool0_mm, soups, *,
               mode: str = "optimise", collisions: bool = True,
               stop: Callable = lambda: False, on_try: Callable = lambda label, base: None,
               on_result: Callable = lambda label, base, ok: None, log=print) -> Tuple[Optional[Solved], str]:
    """Solve a support robot's hold at the first base that works.

    Args:
        process: The document as a process, with the hold in it (its grasp is picked).
        store: Where the mirrors are kept.
        bar: The held bar, e.g. "bars/B47".
        planner, state, cell: The support robot's lent planner, the state from `process_planning.hold_solve_state`,
            and its cell.
        seed_mm: The picked or saved base (4, 4), mm.
        tool0_mm: The flange at the grasp (4, 4), mm.
        soups: The ground the bases may stand on, as triangle soups; none: only the seed is tried.
        mode: The BaseSearch answer: ``"single"`` the seed only, as it is; ``"sample"`` the seed, then random bases;
            ``"optimise"`` the seed, then the bases of the search around it.
        collisions: The Collisions toggle; off also means no way out is asked.
        stop: Asked before each base; True ends the search (Esc).
        on_try, on_result: Called before and after each base, for the preview.

    Returns:
        tuple: (the hold, "") or (None, why not).
    """
    robot_id = process.actions[f"{process_planning.short(bar)}_H"].robot
    seed_mm = np.asarray(seed_mm, dtype=float)
    drive_mm = float(config.IK_BASE_SEARCH_DRIVE_MM)
    arriving = stowed_check(planner, state, float(config.IK_BASE_SEARCH_CLEARANCE_MM) / 1000.0, log=log)
    leaving = stowed_check(planner, process_planning.hold_leave_state(process, store, bar), 0.0, log=log)

    def clear(solved):
        held, approach = (dict(zip(group["joint_names"], group["joint_values"]))
                          for group in (solved.held, solved.approach))
        return process_planning.hold_collisions(process, store, bar, process_source.pose_from_mm(solved.base_mm), held,
                                                approach, log=lambda *_: None)

    def boxed_in(base_mm) -> str:
        """Why she cannot drive straight in or out with her arm stowed; "" when she can."""
        for check, when in ((arriving, "arriving"), (leaving, "leaving")):
            if not base_search.drives_out(base_mm, check.free, drive_mm):
                return f"no straight way of {drive_mm:.0f} mm, backward or forward, when {when}"
        return ""

    def searched():
        return searched_bases(arriving, wrist_reach(store, process.robots[robot_id].urdf), seed_mm, tool0_mm, soups,
                              log=log)

    def grasp_hits(base_mm, table) -> Optional[str]:
        """What the gripper itself hits at the grasp, "" for nothing; None when the arm does not reach it from here.

        `table`: the chains at this base; any of them has the gripper at the grasp. None: the gradient IK finds a pose.
        """
        if table is not None and table.fixed:
            return "; ".join(f"{FIXED_AT[role]}: {a} x {b}"
                             for (role, a, b), _depth in sorted(table.fixed.items(), key=lambda item: item[1]))
        if table is not None:
            held = table.chains[0].joints["held"] if table.chains else None
        else:
            posed = support_ik.solve_support_ik(planner, state, base_mm, tool0_mm, check_collision=False)
            group = None if posed is None else support_ik.extract_group_config(posed, config.SUPPORT_GROUP, cell)
            held = None if group is None else dict(zip(group["joint_names"], group["joint_values"]))
        if held is None:
            return None
        return "; ".join(process_planning.hold_grasp_collisions(
            process, store, bar, process_source.pose_from_mm(base_mm), held, log=lambda *_: None))

    # * The arm poses at a base: tamp's placement code, Cindy's, where it can run; else the gradient IK.
    place = placement(process, store, bar, planner, state, tool0_mm, log=log) if collisions else None
    fit_known = False
    tried, hits = 0, None if collisions else ""
    for label, base_mm in attempts(mode, seed_mm, searched, soups):
        if stop():
            return None, "stopped by Esc"
        tried += 1
        log(f"trying base ({label}) at ({base_mm[0, 3]:.0f}, {base_mm[1, 3]:.0f}, {base_mm[2, 3]:.0f}) mm ...")
        on_try(label, base_mm)
        table = None
        if place is not None:
            try:
                with session_log.step("rank chains", bar):
                    table = chains_at(place, planner, base_mm)
            except Exception as exc:  # noqa: BLE001 -- e.g. this robot's ssik solver is not built: the old way still works
                session_log.caught(exc)
                log(f"[!] the IK branches could not be listed ({type(exc).__name__}: {exc}): the arm poses come from "
                    "the gradient IK, the first that is clear.")
                place = None
        if table is not None and table.chains and not fit_known:
            miss, fit_known = ssik_miss(process.robots[robot_id].urdf, place, base_mm, table.chains[0]), True
            if miss > SSIK_FIT:
                log(f"[!] the ssik solver does not fit this robot's URDF (its answer leaves the flange "
                    f"{1000.0 * miss:.2f} mm off the grasp): the arm poses come from the gradient IK, the first that "
                    f"is clear.")
                place = table = None
        if table is not None:
            solved, why = _solve_ranked(place, planner, state, cell, base_mm, table, clear, log=log)
        else:
            solved, why = _solve_at(planner, state, cell, base_mm, tool0_mm, collisions, clear)
        if solved is not None and collisions:
            why = boxed_in(base_mm)
            if why and label != "seed":
                solved = None
            elif why:
                log(f"[!] ({label}) {why}. The base is kept: it is the picked or saved one.")
        on_result(label, base_mm, solved is not None)
        if solved is not None:
            log(f"[OK] held + approach solved ({label}).")
            return solved, ""
        log(f"[x] ({label}) {why}.")
        if hits is None:
            hits = grasp_hits(base_mm, table)
            if hits:
                why = f"the gripper itself collides at this grasp, whatever the base ({hits}): pick another grasp"
                log(f"[X] {why}.")
                return None, why
    why = f"none of the {tried} base(s) tried works"
    log(f"[X] {why}.")
    return None, why
