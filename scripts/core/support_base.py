"""Where a support robot (Alice, Belle) stands for a hold: the bases tried, and what one must pass.

RSIKKeyframe's support flow and RSIKKeyframeAll's support pass both solve a hold here (`solve_hold`). The bases come
from the search Cindy uses (`base_search.proposals`), with one arm and two flange targets (held, approach). Her arm at
home is the SRDF's stow pose (`config.SUPPORT_STOW_CONF_6`). Rhino-free; needs a lent planner.

A base counts when the arm reaches the grasp and the approach there without a collision, and the hold is clear where it
is let go and at every pose Cindy has while it lasts (`process_planning.hold_collisions`). A base the search proposes
must also have a straight way out, both when the robot arrives and when it leaves. The picked or saved base is always
tried first, as it is, and a missing way out is only printed there; with ``"single"`` it is the only one.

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


class Solved(NamedTuple):
    """A hold that works: the base (4, 4) in mm, its two states, and the arm's joints in each as keyframe groups."""

    base_mm: np.ndarray
    held_state: object
    approach_state: object
    held: dict
    approach: dict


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
        step_mm=float(config.IK_BASE_SEARCH_STEP_MM), yaw_steps=int(config.IK_BASE_SEARCH_YAW_STEPS),
        prefer=float(config.IK_BASE_SEARCH_PREFERRED_EXTENSION),
        near_m=float(config.IK_BASE_SEARCH_CLEARANCE_MM) / 1000.0,
        weight=float(config.IK_BASE_SEARCH_CLEARANCE_WEIGHT), spacing_mm=float(config.IK_BASE_SEARCH_SPACING_MM),
        close_mm=float(config.IK_BASE_SEARCH_CLOSE_MM),
        max_checks=int(config.IK_BASE_SEARCH_MAX_CHECKS), refine_evals=int(config.IK_BASE_SEARCH_REFINE_EVALS),
        seed_frame_mm=seed_mm, radius_mm=float(config.IK_BASE_SAMPLE_RADIUS),
        facing_range=float(np.radians(config.IK_BASE_SEARCH_FACING_DEG)),
        headings_per_cell=int(config.IK_BASE_SEARCH_HEADINGS_PER_CELL), free=check.free,
        drive_mm=float(config.IK_BASE_SEARCH_DRIVE_MM), log=log)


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


def _solve_at(planner, state, cell, base_mm, tool0_mm, collisions: bool,
              clear: Callable) -> Tuple[Optional[Solved], str]:
    """One base: the arm at the grasp, then at the approach, then `clear`. The hold, or None and why not."""
    held = support_ik.solve_support_ik(planner, state, base_mm, tool0_mm, check_collision=collisions)
    if held is None:
        return None, "no clear arm pose at the grasp"
    # ? From the held pose: the same IK branch, so the straight move between them stays short.
    approach = support_ik.solve_support_ik(planner, held, base_mm, keyframe_store.approach_tool0_from_grasp(tool0_mm),
                                           check_collision=collisions)
    if approach is None:
        return None, "the grasp works, the approach does not"
    groups = [support_ik.extract_group_config(pose, config.SUPPORT_GROUP, cell) for pose in (held, approach)]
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

    def grasp_hits(base_mm) -> Optional[str]:
        """What the gripper itself hits at the grasp, "" for nothing; None when the arm does not reach it from here."""
        held = support_ik.solve_support_ik(planner, state, base_mm, tool0_mm, check_collision=False)
        if held is None:
            return None
        group = support_ik.extract_group_config(held, config.SUPPORT_GROUP, cell)
        return "; ".join(process_planning.hold_grasp_collisions(
            process, store, bar, process_source.pose_from_mm(base_mm),
            dict(zip(group["joint_names"], group["joint_values"])), log=lambda *_: None))

    tried, hits = 0, None if collisions else ""
    for label, base_mm in attempts(mode, seed_mm, searched, soups):
        if stop():
            return None, "stopped by Esc"
        tried += 1
        log(f"trying base ({label}) at ({base_mm[0, 3]:.0f}, {base_mm[1, 3]:.0f}, {base_mm[2, 3]:.0f}) mm ...")
        on_try(label, base_mm)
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
            hits = grasp_hits(base_mm)
            if hits:
                why = f"the gripper itself collides at this grasp, whatever the base ({hits}): pick another grasp"
                log(f"[X] {why}.")
                return None, why
    why = f"none of the {tried} base(s) tried works"
    log(f"[X] {why}.")
    return None, why
