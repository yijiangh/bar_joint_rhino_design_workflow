"""Is a bar's saved IK still right?  -- replay it against today's document.

A saved IK keyframe is only joint angles and a robot base frame (the
``KEY_ASSEMBLY_*`` / ``KEY_SUPPORT_*`` user text on the bar).  Nothing records
what it was solved against, so when a joint, a bar, the walkable ground or
another bar's IK changes, the old keyframe silently stops fitting.  This module
reads the document as a process (``core.process_source``, the same read
RSExportProcess and the viewers do) and asks the questions the solver asked
when it accepted each pose -- no re-solve:

* **reach**: the core's plan check B15 (``plan_check.unreached_targets``):
  forward kinematics of each arm's flange vs that pose's target, which the
  process rebuilds from the tools placed today (``core.ik_status`` reports the
  same thing on RSExportProcess and RSIKKeyframeAll);
* **collision**: every pose of the bar in the process (approach, assembled,
  hold, retreat, home, and the releases it triggers; ``core.plan_steps``) is
  checked on the robots' planning worlds (``process_planning.scene_collisions``,
  what the viewers' CheckCollision runs) -- with the bars built so far and the
  support robots where the schedule has them, so another bar's changed hold
  shows up here;
* **wrist 1 clearance**: on the assembly robot's approach, assembled and retreat
  poses, each arm's wrist 1 at least ``config.OWN_TOOL_MIN_GAP_M`` from the tool
  on that arm (``process_planning.bar_own_tool_gaps``). Free of contact is not
  enough there: the lab monitor solves the pose again at the robot's live base.
  A pose under it is an error, as a collision: it goes into ``BarIKReport.tight``,
  which makes the bar stale (CheckIK paints it red rather than amber);
* **ground**: the saved base still standing on a walkable ground, not floating,
  sunk or tilted against it;
* **support keyframe** (the robot holding the bar): its assignment in today's
  hold plan, and its grasp still on the bar;
* **missing**: a bar with no assembly keyframe, or one today's hold plan holds
  with no support keyframe, is reported as unsolved (nothing to replay).

The tolerances are ``config.IK_CHECK_*``.  The small numpy helpers at the top
are Rhino-free and unit-tested; everything below them needs Rhino and the core
(it builds the planning worlds on first use) and imports lazily.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# * ---------------------------------------------------------------------------
# * Pure helpers (numpy only)
# * ---------------------------------------------------------------------------


def frame_error(target_mm, actual_mm) -> tuple:
    """``(distance_mm, angle_deg)`` between two 4x4 frames (translation in mm)."""
    target = np.asarray(target_mm, dtype=float)
    actual = np.asarray(actual_mm, dtype=float)
    distance = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
    relative = target[:3, :3].T @ actual[:3, :3]
    cos_angle = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return distance, float(np.degrees(np.arccos(cos_angle)))


def point_to_segment_mm(point, start, end) -> float:
    """Distance from *point* to the segment *start*-*end* (same units in and out)."""
    p, a, b = (np.asarray(v, dtype=float) for v in (point, start, end))
    ab = b - a
    length_sq = float(ab @ ab)
    t = 0.0 if length_sq == 0.0 else float(np.clip((p - a) @ ab / length_sq, 0.0, 1.0))
    return float(np.linalg.norm(p - (a + t * ab)))


def axis_angle_deg(u, v) -> float:
    """Angle between two LINES (0..90 deg): a direction and its reverse count as the same."""
    u, v = np.asarray(u, dtype=float), np.asarray(v, dtype=float)
    cos_angle = abs(float(u @ v)) / (float(np.linalg.norm(u)) * float(np.linalg.norm(v)))
    return float(np.degrees(np.arccos(min(1.0, cos_angle))))


def base_ground_error(base_mm, ground_point, ground_normal) -> tuple:
    """How a base frame sits against the ground point nearest to it.

    Args:
        base_mm: the 4x4 base frame (mm); its origin stands on the ground and
            its +Z is the ground's up normal when it was placed.
        ground_point: the closest ground point to the base origin (mm).
        ground_normal: the ground's up normal there.

    Returns:
        ``(height_mm, beside_mm, tilt_deg)`` -- the origin's height above the
        ground along the normal (negative = below), its distance from the ground
        point across the normal (non-zero = past the ground's edge), and the
        angle between the base's +Z and the normal.
    """
    base = np.asarray(base_mm, dtype=float)
    normal = np.asarray(ground_normal, dtype=float)
    normal = normal / np.linalg.norm(normal)
    offset = base[:3, 3] - np.asarray(ground_point, dtype=float)
    height = float(offset @ normal)
    beside = float(np.linalg.norm(offset - height * normal))
    z_axis = base[:3, 2] / np.linalg.norm(base[:3, 2])
    tilt = float(np.degrees(np.arccos(np.clip(float(z_axis @ normal), -1.0, 1.0))))
    return height, beside, tilt


def reach_problem(label: str, target_mm, actual_mm, tol_mm: float, tol_deg: float):
    """A sentence when *actual_mm* misses *target_mm*, else ``None``."""
    distance, angle = frame_error(target_mm, actual_mm)
    if distance <= tol_mm and angle <= tol_deg:
        return None
    return f"{label} {distance:.1f} mm / {angle:.1f} deg from its target"


def ground_problem(label: str, base_mm, ground_point, ground_normal,
                   tol_mm: float, tol_deg: float):
    """A sentence when a base no longer stands on its ground, else ``None``."""
    if ground_point is None:
        return f"{label}: no walkable ground found under it"
    height, beside, tilt = base_ground_error(base_mm, ground_point, ground_normal)
    if beside > tol_mm:
        return f"{label} {beside:.0f} mm past the edge of the walkable ground"
    if abs(height) > tol_mm:
        where = "above" if height > 0 else "below"
        return f"{label} {abs(height):.0f} mm {where} the walkable ground -- did the ground move?"
    if tilt > tol_deg:
        return f"{label} tilted {tilt:.1f} deg against the walkable ground"
    return None


@dataclass
class BarIKReport:
    """What the check found for one bar."""

    bar_id: str
    seq: int = None
    assembly: list = field(default_factory=list)   # problems with the assembly keyframe
    support: list = field(default_factory=list)    # problems with the support keyframe
    missing: list = field(default_factory=list)    # keyframes the bar needs but has never been given
    notes: list = field(default_factory=list)      # hints that do not flag the bar by themselves
    #: Assembly poses whose wrist 1 is closer to its own tool than ``config.OWN_TOOL_MIN_GAP_M``, e.g.
    #: "assembled: right wrist 1 is 0.36 mm from its tool (needs 1.0 mm)". Free of contact here, but the lab monitor
    #: solves them again at the live base and found contact (B35, 19 Nov 2026): an error, so the bar is stale.
    tight: list = field(default_factory=list)
    #: The base's tolerance to the drive's error in sigmas (`base_tolerance_of`), None when not measured.
    tolerance: float = None
    #: The tolerance in words, with what fails just outside it; or why it could not be measured.
    tolerance_line: str = ""

    @property
    def stale(self) -> bool:
        """True when the bar's saved IK must be recalculated: a problem with a keyframe, or wrist 1 too close."""
        return bool(self.assembly or self.support or self.tight)

    @property
    def unsolved(self) -> bool:
        """True when the bar lacks a keyframe it needs: no assembly IK, or no support IK for a held bar."""
        return bool(self.missing)


def flag_colours(reports, missing_colour, tight_colour, stale_colour) -> dict:
    """Bar id -> the colour CheckIK paints it; a bar with none of the three flags is left out.

    The last flag that applies wins: missing a keyframe (pink), then needs recalculation (amber), then wrist 1 too
    close to its tool (red). A red bar needs recalculation too (`BarIKReport.stale`), and the Clean prompt offers it.

    Args:
        reports: ``BarIKReport`` per bar.
        missing_colour, tight_colour, stale_colour: The three colours, e.g. as (r, g, b).
    """
    out = {}
    for report in reports:
        for colour, flagged in ((missing_colour, report.unsolved), (stale_colour, report.stale),
                                (tight_colour, bool(report.tight))):
            if flagged:
                out[report.bar_id] = colour
    return out


# * ---------------------------------------------------------------------------
# * Rhino + core part (lazy imports: the helpers above are tested without Rhino)
# * ---------------------------------------------------------------------------


def _short(bar: str) -> str:
    """"bars/B10" -> "B10"."""
    return bar.split("/", 1)[-1]


def ground_soups(grounds_map: dict, soup_cache: dict) -> list:
    """Every walkable ground as a triangle soup (``_bar_ground_soups``, for all grounds).

    A ground that cannot be meshed is skipped and named on the command line: a base
    standing on it would then be reported as off the ground.
    """
    from core import rhino_walkable_ground as rwg

    soups = []
    for gid, oid in grounds_map.items():
        if gid not in soup_cache:
            try:
                soup_cache[gid] = rwg._walkable_np._mesh_to_soup(rwg.brep_to_compas_mesh(oid))
            except Exception as exc:  # noqa: BLE001 -- one bad ground must not stop the check
                soup_cache[gid] = None
                print(f"ik_check: walkable ground {gid!r} could not be meshed and is skipped ({exc}).")
        if soup_cache[gid] is not None:
            soups.append(soup_cache[gid])
    return soups


def _base_on_ground(label: str, base_mm, soups):
    """The base-vs-ground sentence, or ``None`` (also ``None`` with no ground in the model)."""
    from core import config
    from core import rhino_walkable_ground as rwg

    if not soups:
        return None
    point, normal = rwg._walkable_np.closest_point_on_meshes(soups, np.asarray(base_mm)[:3, 3])
    return ground_problem(
        label, base_mm, point, normal,
        float(config.IK_CHECK_BASE_GROUND_TOL_MM), float(config.IK_CHECK_BASE_TILT_TOL_DEG),
    )


def _is_assembly_action(action_id: str) -> bool:
    """True for a jointing (J) or release (R) action id; False for a hold (H) or its release (HR)."""
    return action_id.rsplit("_", 1)[-1] in ("J", "R")


def reach_problems(process) -> tuple:
    """What the core's plan check B15 says: ``(assembly, support)``, each ``{bar id: sentence}``.

    The assembly robot's poses (J and R actions) land in the first dict, the support
    robots' (H and HR) in the second; the sentence names the worst miss per pose.
    """
    from core.ik_status import stale_from
    from scaffolding_assembly_core.process.plan_check import unreached_targets

    misses = list(unreached_targets(process))
    assembly = stale_from([m for m in misses if _is_assembly_action(m.action)])
    support = stale_from([m for m in misses if not _is_assembly_action(m.action)])
    return assembly, support


def _collision_summary(process, store: dict, scene, log) -> str:
    """The colliding pairs of a scene as one line, or ``""`` when it is clear."""
    from core import process_planning

    pairs = process_planning.scene_collisions(process, store, scene, log=log)
    return "; ".join(f"{a} x {b}" for a, b in pairs)


def check_support_keyframe(process, bar_id: str, bar_oid, payload: dict, soups: list, to_mm: float) -> list:
    """Problems with one bar's saved support (holding) keyframe that need no planning world; ``[]`` when it holds.

    Reach and collision of the support poses come from :func:`reach_problems` and the
    hold / release steps in :func:`check_all`; this part checks the hold plan, the
    grasp and the base.

    Args:
        process: the document as a process.
        bar_id (str): the held bar.
        bar_oid: its curve.
        payload (dict): ``keyframe_store.read_bar_support_keyframe`` of the bar.
        soups (list): every walkable ground (:func:`ground_soups`).
        to_mm (float): document units -> mm.
    """
    from core import config
    from core.rhino_helpers import curve_endpoints

    robot = payload["robot_name"]
    hold = process.actions.get(f"{bar_id}_H")
    if hold is None:
        return [f"support ({robot}): the bar is no longer held in today's hold plan -- this keyframe is unused"]
    planned = _short(hold.robot)
    if planned.lower() != robot.lower():
        return [f"support: solved for {robot}, but today's hold plan gives the bar to {planned}"]

    problems = []
    label = f"support ({robot})"

    # * The grasp was picked ON the bar's centre line, Z along the bar.
    start, end = (np.asarray(p, dtype=float) * to_mm for p in curve_endpoints(bar_oid))
    grasp = np.asarray(payload["grasp_frame_world_mm"], dtype=float)
    off_mm = point_to_segment_mm(grasp[:3, 3], start, end)
    off_deg = axis_angle_deg(grasp[:3, 2], end - start)
    if off_mm > float(config.IK_CHECK_GRASP_TOL_MM) or off_deg > float(config.IK_CHECK_GRASP_TOL_DEG):
        problems.append(f"{label}: grasp {off_mm:.1f} mm / {off_deg:.1f} deg off the bar -- the bar moved")

    ground = _base_on_ground(f"{label}: base", payload["base_frame_world_mm"], soups)
    if ground:
        problems.append(ground)
    return problems


def missing_keyframes(has_assembly: bool, has_support: bool, hold_robot: str = None) -> list:
    """The keyframes a bar needs but does not have, as sentences; ``[]`` when none is missing.

    Args:
        has_assembly (bool): the bar carries an assembly keyframe.
        has_support (bool): the bar carries a support keyframe (a broken one counts as there:
            it is reported as a support problem instead).
        hold_robot (str): the support robot today's hold plan gives the bar to ("alice"), or
            ``None`` when the bar is not held.
    """
    out = []
    if not has_assembly:
        out.append("assembly: no IK yet -- solve it with RSIKKeyframe")
    if hold_robot is not None and not has_support:
        out.append(f"support ({hold_robot}): no IK yet -- today's hold plan has {hold_robot} hold this bar; "
                   "solve it with RSIKKeyframe once the assembly IK is solved")
    return out


def saved_hold_works(process, store: dict, bar_id: str, collisions: bool = True, log=print) -> bool:
    """Does the hold saved on a bar still reach its targets and, with `collisions`, touch nothing while it lasts?

    False too when no arm pose is saved.
    """
    from core import process_planning

    if bar_id in reach_problems(process)[1]:
        return False
    found = process_planning.saved_hold_collisions(process, store, f"bars/{bar_id}", log=log)
    return found is not None and (not collisions or not found)


def holds_without_pose(process) -> list:
    """Every hold whose support robot has no arm pose, e.g. "B47 held by alice", in schedule order.

    ! Such a robot is left out of the scene from that hold on, until a later hold poses it: every check of those steps
    ! passes as if it were not there.
    """
    actions = [process.actions[action_id] for action_id in process.schedule]
    return [f"{_short(action.bar)} held by {_short(action.robot)}" for action in actions if action.type == "bar_holding"
            and not any(m.target is not None and (m.target.joints or {}).get(action.robot) for m in action.movements)]


def plan_collisions(process, store: dict, log=print) -> tuple:
    """Every pose of the whole process in which a robot collides (RSExportProcess): CheckIK's collision check, alone.

    About 0.4 s per pose. Bars without IK have no pose to check, and a support robot without an arm pose is not in the
    scene (`holds_without_pose`).

    Returns:
        tuple: ``(hits, unchecked, poses)``: one line per colliding pose, e.g. "B47 hold: robots/alice x
        robots/cindy/right_ur_arm_wrist_1_link", one per pose whose check failed, and the number of poses.
    """
    from core import plan_steps

    hits, unchecked = [], []
    steps, _skipped = plan_steps.timeline(process)
    for step in steps:
        try:
            hit = _collision_summary(process, store, plan_steps.step_scene(process, step), log)
        except Exception as exc:  # noqa: BLE001 -- reported, never passed
            unchecked.append(f"{step.label}: {type(exc).__name__}: {exc}")
            continue
        if hit:
            hits.append(f"{step.label}: {hit}")
    return hits, unchecked, len(steps)


def check_all(process, store: dict, bar_map: dict, progress=print) -> list:
    """Check every real bar: its saved assembly and support keyframes, and the ones it lacks.

    A bar without an assembly keyframe, or held in today's hold plan without a support keyframe,
    gets the missing ones in ``BarIKReport.missing`` (``unsolved``). A bar with no keyframe at all
    is reported that way and nothing else is checked for it.

    Args:
        process: the document as a process (``process_source.RhinoProcessSource(...).build().process``),
            read fresh: a process from before a joint moved would miss exactly the change to find.
        store (dict): where the planning worlds are kept between commands (Rhino's ``sc.sticky``).
        bar_map (dict): ``{bar_id: (bar_oid, seq)}`` of the real bars (``get_real_bar_seq_map``).
        progress: where to print the per-bar progress line.

    Returns:
        list[BarIKReport]: one per checked bar, in assembly order.  A bar whose
        check raised is reported as "could not be checked", never passed.
    """
    from core import keyframe_store, plan_steps, process_planning
    from core.rhino_helpers import doc_unit_scale_to_mm
    from core.rhino_walkable_ground import get_all_walkable_grounds

    reach_assembly, reach_support = reach_problems(process)
    soups = ground_soups(get_all_walkable_grounds(), {})
    to_mm = doc_unit_scale_to_mm()
    reports = {}

    def report_of(bar_id: str) -> BarIKReport:
        """The report of a bar, made on first use (a release step is charged to the held bar)."""
        if bar_id not in reports:
            reports[bar_id] = BarIKReport(bar_id, bar_map[bar_id][1] if bar_id in bar_map else None)
        return reports[bar_id]

    for bar_id, (bar_oid, seq) in sorted(bar_map.items(), key=lambda item: item[1][1]):
        keyframe = keyframe_store.read_assembly_keyframe(bar_oid)
        support, support_error = None, None
        try:
            support = keyframe_store.read_bar_support_keyframe(bar_oid)
        except RuntimeError as exc:
            support_error = str(exc)
        hold = process.actions.get(f"{bar_id}_H")
        missing = missing_keyframes(keyframe is not None, support is not None or support_error is not None,
                                    _short(hold.robot) if hold is not None else None)
        if keyframe is None and support is None and support_error is None:
            # Nothing saved: say what it needs; there is no pose of its own to check.
            report_of(bar_id).missing += missing
            continue

        progress(f"  checking {bar_id} (step {seq}) ...")
        report = report_of(bar_id)
        report.missing += missing
        # * Reach: the core compared every saved pose with the targets the tools give today.
        if bar_id in reach_assembly:
            report.assembly.append(reach_assembly[bar_id])
        if bar_id in reach_support:
            report.support.append(reach_support[bar_id])
        # * Collision: every pose of this bar in the process, on the planning worlds.
        try:
            for step in plan_steps.bar_steps(process, f"bars/{bar_id}"):
                hit = _collision_summary(process, store, plan_steps.step_scene(process, step), progress)
                if not hit:
                    continue
                line = f"{step.label}: collides -- {hit}"
                if isinstance(step.pose, tuple):
                    # A release step: the support robot letting go of an earlier bar, so it is that bar's hold.
                    report_of(_short(step.pose[1])).support.append(line)
                elif step.pose == plan_steps.HOLD:
                    report.support.append(line)
                else:
                    report.assembly.append(line)
        except Exception as exc:  # noqa: BLE001 -- reported, never passed
            report.assembly.append(f"could not be checked for collisions: {exc}")
        # * Wrist 1 against its own tool: free of contact is not enough (config.OWN_TOOL_MIN_GAP_M).
        try:
            for pose, gaps in process_planning.bar_own_tool_gaps(process, store, f"bars/{bar_id}", log=progress):
                report.tight.append(f"{pose}: {process_planning.own_tool_gap_line(gaps)}")
        except Exception as exc:  # noqa: BLE001 -- reported, never passed
            report.assembly.append(f"wrist 1 could not be checked against its tool: {exc}")
        # * Ground: the assembly robot's saved base.
        if keyframe is not None:
            ground = _base_on_ground("base", keyframe["base_frame_world_mm"], soups)
            if ground:
                report.assembly.append(ground)
        # * The support keyframe: hold plan, grasp, base.
        if support_error is not None:
            report.support.append(f"support: {support_error}")
        elif support is not None:
            try:
                report.support += check_support_keyframe(process, bar_id, bar_oid, support, soups, to_mm)
            except Exception as exc:  # noqa: BLE001 -- reported, never passed
                report.support.append(f"support: could not be checked: {exc}")
        if (report.assembly or report.tight) and support is not None and not report.support:
            report.notes.append(
                "its support keyframe passed, but re-check it after re-solving the assembly: "
                "the hold scene stands the assembly robot at this bar's assembled pose"
            )
    return sorted(reports.values(), key=lambda r: (r.seq is None, r.seq))


# * ---------------------------------------------------------------------------
# * Base tolerance: how far Cindy's base may miss before the saved chain breaks
# * ---------------------------------------------------------------------------


def _failure_words(trial, band: float) -> str:
    """Why a moved base failed, from its `base_nudge.Trial`: a refusal, or the nearest pair and its pose."""
    from core import base_nudge

    if not trial.allowed:
        if trial.why == "home":
            return "the robot, arms at home, hits the scene"
        return f"{trial.detail or 'the arms'}: {trial.why}" if trial.why in ("reach", "branch") else trial.why
    role, a, b = trial.nearest() or ("M2", "", "")
    gap_mm = 1000.0 * trial.distances.get((role, a, b), band)
    a, b = (part.rsplit("/", 1)[-1] for part in (a, b))  # "robots/cindy/left_ur_arm_forearm_link" -> its link
    return f"{base_nudge.POSES[role]}: {a} x {b} ({gap_mm:.1f} mm)"


def base_tolerance_of(process, store: dict, bar_id: str, base_mm, log=print) -> tuple:
    """The tolerance of a bar's saved assembly base to the drive's error: `chain_tolerance` of its saved chain.

    Args:
        process: The document as a process (with this bar's IK).
        store: Where the planning worlds are kept.
        bar_id: E.g. "B52".
        base_mm: The saved base frame (4, 4), mm.

    Returns:
        tuple: (`base_tolerance.Tolerance`, the sigma it used (forward mm, sideways mm, turn radians), why the base
        just outside it fails, or "" when nothing failed).

    Raises:
        ValueError: When a pose of the chain has no saved joints in the process.
    """
    from core import base_nudge, process_planning

    bar = f"bars/{bar_id}"
    robot_id = process.actions[f"{bar_id}_J"].robot
    mirror, movements = process_planning.keyframe_movements(process, store, bar, log=log)
    configurations, scenes = {}, {}
    for role in base_nudge.ROLES:
        movement = process_planning.movement(process, bar, *process_planning.KEYFRAME_MOVEMENTS[role])
        joints = movement.target.joints.get(robot_id)
        if not joints:
            raise ValueError(f"no saved joints at {base_nudge.POSES[role]}")
        configurations[role] = mirror.configuration(joints)
        scenes[role] = process.scene_at(movement)
    with mirror.lend() as planner:
        return chain_tolerance(planner, store, robot_id, movements, scenes, configurations, base_mm,
                               process_planning.home_check(process, store, bar, log=log), log=log)


def chain_tolerance(planner, store: dict, robot_id: str, movements, scenes, configurations, base_mm, home_check,
                    log=print) -> tuple:
    """The tolerance of a base to the drive's error, for one chain of arm poses there (`core.base_tolerance.certify`).

    A moved base passes when the chain (approach, assembled, retreat; the bar held as the process has it) can be
    followed there on its own IK branch, every pair the base can change keeps ``config.BASE_NUDGE_CLEARANCE_M``,
    and the robot with its arms at home does not hit the scene: ResolveCollision's `base_nudge.ChainProbe`, so the
    branch is followed by Newton's method from the chain's joints. Only the three keyframe poses are checked, not the
    straight motions between them; the walkable ground is not looked at. 5 to 10 s.

    Args:
        planner: The robot's lent planner.
        store: Where the planning worlds are kept.
        robot_id: E.g. "robots/cindy".
        movements: Role -> keyframe movement (`process_planning.keyframe_movements`).
        scenes: Role -> the movement's core scene.
        configurations: Role -> the robot's full compas configuration of the chain at this base.
        base_mm: The base frame (4, 4), mm.
        home_check: `process_planning.home_check` of the bar.

    Returns:
        tuple: As `base_tolerance_of`.
    """
    from husky_assembly_tamp.keyframe import dual_arm_ik

    from core import base_nudge, base_tolerance, config

    seed = np.asarray(base_mm, dtype=float)
    chain = base_nudge.Chain(dict(configurations), {})
    clearance = float(config.BASE_NUDGE_CLEARANCE_M)
    band = clearance + 0.005  # pairs farther than this are not listed (they count as `band`)
    forward_mm, sideways_mm, turn_deg = (float(value) for value in config.BASE_TOLERANCE_SIGMA)
    sigma = (forward_mm, sideways_mm, float(np.radians(turn_deg)))
    failed = {}  # base frame -> its trial, of every base that failed
    rcell = planner.client.robot_cell
    groups = dual_arm_ik.resolve_arm_groups(rcell)
    arms = [list(rcell.get_configurable_joint_names(group)) for group in groups]
    moving = base_nudge.base_groups(robot_id, rcell.robot_model, arms, movements["M2"].start_state)
    probe = base_nudge.ChainProbe(
        planner, store, robot_id, movements, scenes, chain, seed,
        snap=lambda point: (np.asarray(point, dtype=float), None), home_check=home_check,
        depends=moving.depends, groups=groups, band=band, max_mm=np.inf, max_deg=np.inf,
        branch_deg=float(config.BASE_NUDGE_MAX_BRANCH_DEG), log=log)

    def check_many(frames) -> list:
        trials = probe.many([base_nudge.nudge_of(seed, frame, probe.centre_mm, probe.rho_m) for frame in frames])
        passed = [trial.allowed and trial.lowest(band) >= clearance for trial in trials]
        failed.update((frame.tobytes(), trial) for frame, trial, ok in zip(frames, trials, passed) if not ok)
        return passed

    result = base_tolerance.certify(seed, check_many, sigma=sigma)
    why = ""
    if result.failing is not None:
        # * Where the failing base stands from the saved one, in the base's own axes, so it can be checked by hand.
        local = np.linalg.solve(seed, np.asarray(result.failing, dtype=float))
        turn_deg = float(np.degrees(np.arctan2(local[1, 0], local[0, 0])))
        why = (f"at {local[0, 3]:+.0f} mm forward, {local[1, 3]:+.0f} mm left, turned {turn_deg:+.1f} deg: "
               + _failure_words(failed[result.failing.tobytes()], band))
    return result, sigma, why


def check_tolerances(process, store: dict, reports, bar_map: dict, progress=print, stop=lambda: False) -> None:
    """Measure the assembly base's tolerance of every bar with a sound assembly keyframe; fills `BarIKReport.tolerance`.

    A stale bar is skipped: its saved chain no longer fits, so its tolerance would mean nothing.

    Args:
        process, store: As `check_all`.
        reports: `check_all`'s reports.
        bar_map: ``{bar_id: (bar_oid, seq)}`` of the real bars.
        stop: Asked before each bar; True (Esc) leaves the rest unmeasured, and their line says so.
    """
    import time

    from core import base_tolerance, keyframe_store

    stopped = False
    for report in reports:
        if report.stale or report.bar_id not in bar_map:
            continue
        stopped = stopped or stop()
        if stopped:
            report.tolerance_line = "not measured (Esc)"
            continue
        keyframe = keyframe_store.read_assembly_keyframe(bar_map[report.bar_id][0])
        if keyframe is None:
            continue
        progress(f"  measuring the base tolerance of {report.bar_id} (step {report.seq}) ...")
        started = time.perf_counter()
        try:
            result, sigma, why = base_tolerance_of(process, store, report.bar_id, keyframe["base_frame_world_mm"],
                                                   log=progress)
        except Exception as exc:  # noqa: BLE001 -- reported, never passed
            report.tolerance_line = f"could not be measured: {exc}"
            continue
        report.tolerance = result.k
        report.tolerance_line = base_tolerance.words(result.k, sigma) + (f"; just outside it, {why}" if why else "") \
            + f" [{result.checks} bases, {time.perf_counter() - started:.0f} s]"


__all__ = [
    "BarIKReport",
    "axis_angle_deg",
    "base_ground_error",
    "base_tolerance_of",
    "chain_tolerance",
    "check_all",
    "check_tolerances",
    "check_support_keyframe",
    "flag_colours",
    "frame_error",
    "ground_problem",
    "ground_soups",
    "missing_keyframes",
    "point_to_segment_mm",
    "reach_problem",
    "reach_problems",
]
