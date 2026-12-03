"""Cindy's keyframe chain for tamp's placement code: what limits one IK branch of a bar's poses as her base moves.

The solve at a base ranks every chain of IK branches there (`chain_table`), and moves the base for the best one -- x, y
and a turn about the ground normal -- until the chain (approach, assembled, retreat) keeps every pair the base can
change at least `config.BASE_NUDGE_CLEARANCE_M` apart, as PyBullet measures it, and on to where the drive may miss the
base by more. ResolveCollision in RSIKKeyframe runs the same move for a chain the user picks. docs/note.md section 37.

How that works is in `husky_assembly_tamp.placement`, for one arm or two, so that the execution monitor can judge a
base the same way: the chains (`chain.Chain`: role -> {joint name: radians}), the probe that follows one to a moved
base, the move and the certification. Here is only what makes it Cindy's chain in this repo:

- her three poses (`ROLES`), her two arms and what moves with her base (`arms_of`), and the worlds the poses are
  measured in (`process_planning.PoseWorld`: the core's scenes and distances), behind `chain_table` and `ChainProbe`;
- compas_fab states of a chain's poses, for the preview, the last checks and what is saved (`pose_state`,
  `FollowedPoses`).
"""

from __future__ import annotations

from typing import Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from core import base_search  # ? read its constants when used: a stale Rhino copy may lack a new name
from core import config  # (puts husky_assembly_tamp on sys.path)
from husky_assembly_tamp.placement import arms as _arms
from husky_assembly_tamp.placement import chain as _chain
from husky_assembly_tamp.placement import probe as _probe

#: How far pairs are listed, metres: while ranking the chains at a base (anything farther ties), and while moving the
#: base (beyond what the drive's error, 3 sigma, and one step can close).
RANKING_BAND_M, MARGIN_BAND_M = 0.068, 0.12
#: Pose names of the keyframe roles, for messages.
POSES = {"M1": "approach (M1)", "M2": "assembled (M2)", "M3": "retreat (M3)"}
ROLES = ("M1", "M2", "M3")

#: Why the base cannot be moved from where it is, by `Trial.why`; and the overlap no base can change.
MESSAGES = {
    "home": "At this base the robot, arms at home, already hits the scene, so it cannot be moved from here. Try "
            "another base.",
    "ground": "This base is more than 1 mm off the walkable ground, so it cannot be moved from here.",
    "branch": "At this base {detail} cannot be followed, so it cannot be moved from here.",
    "fixed": "{pairs} overlap with the tools at their targets: no IK branch or base can fix that. Move the tool or "
             "the bar.",
}


def overlap_parts(distances: Mapping, role: str) -> List[str]:
    """The parts that overlap something (distance below 0) at one pose: what the preview paints red."""
    return [part for key, distance in distances.items() if key[0] == role and distance < 0.0 for part in key[1:]]


def arms_of(planner, robot_id: str, state) -> Tuple[Tuple[_arms.Arm, _arms.Arm], _arms.BaseGroups]:
    """Cindy's two arms in the planner's cell, and how each part moves when her base does.

    Args:
        planner: The lent planner.
        robot_id: E.g. "robots/cindy".
        state: A compas_fab state of the cell: which bodies hang on which links (a keyframe movement's start state).

    Returns:
        tuple: (the left and the right `Arm`, the `BaseGroups`). `chain_table` and `ChainProbe` take the arms and the
        groups' `depends`.
    """
    rcell = planner.client.robot_cell
    arms = _arms.dual_arms(rcell)
    return arms, _arms.base_groups(robot_id, rcell.robot_model, [arm.joints for arm in arms], state)


def joints_of(configuration) -> Dict[str, float]:
    """A compas configuration as {joint name: radians}: a solved state's pose for a `Chain`."""
    return dict(zip(configuration.joint_names, (float(value) for value in configuration.joint_values)))


def pose_state(movement, joints: Mapping[str, float], frame_mm):
    """A pose as a compas_fab state: the movement's start state (its attachments) with the robot at a base.

    Args:
        movement: The pose's keyframe movement.
        joints: {joint name: radians}, e.g. `Chain.joints[role]`; a joint not named keeps the movement's value.
        frame_mm: The base frame (4, 4), mm.
    """
    from husky_assembly_tamp.keyframe.dual_arm_ik import apply_base_frame_mm  # noqa: PLC0415
    from scaffolding_assembly_core.mirrors.compas import filled  # noqa: PLC0415

    state = movement.start_state.copy()
    apply_base_frame_mm(state, frame_mm)
    state.robot_configuration = filled(movement.start_state.robot_configuration, joints)
    return state


def _worlds(store: dict, scenes: Mapping[str, object], robot_id: str, log) -> Dict[str, object]:
    """Role -> the world its pose is measured in."""
    from core import process_planning  # noqa: PLC0415

    return {role: process_planning.PoseWorld(store, scenes[role], robot_id, log=log) for role in ROLES}


def _targets(movements: Mapping[str, object]) -> Dict[str, Mapping[str, object]]:
    """Role -> {"left", "right"} -> the flange's world frame, metres."""
    return {role: movements[role].target_ee_frames for role in ROLES}


def chain_table(planner, store: dict, robot_id: str, movements: Mapping[str, object], scenes: Mapping[str, object],
                seed_mm, *, arms: Sequence[_arms.Arm], depends: Callable[[str, str], bool], band: float,
                log=print) -> _chain.ChainTable:
    """Every chain at the seed base, one per approach pair: tamp's `placement.chain.chain_table` of Cindy's three poses.

    Args:
        planner: The lent planner.
        store: Where the mirrors are kept.
        robot_id: The planned robot.
        movements: Role -> keyframe movement (`process_planning.keyframe_movements`).
        scenes: Role -> the movement's core scene (`process.scene_at`).
        seed_mm: The seed base frame (4, 4), mm.
        arms, depends: From `arms_of`: the two arms, and its groups' `depends`.
        band: Distances are listed up to this, metres.
    """
    return _chain.chain_table(planner, arms, ROLES, _targets(movements), _worlds(store, scenes, robot_id, log), seed_mm,
                              depends=depends, band=band)


class FollowedPoses:
    """`Trial.data` of a `ChainProbe`: the base and the arms' joints at each pose, and their compas_fab states.

    Attributes:
        frame: The base frame (4, 4), mm.
        joints: Role -> both arms' 12 joints, {name: radians}.
        states: Role -> the pose as a compas_fab state (`pose_state`), for compas_fab's checks, the preview and what is
            saved. Built when first asked for: each is a copy of the whole scene, and most trials are only measured.
    """

    def __init__(self, movements, frame, joints: Mapping[str, Mapping[str, float]]):
        self._movements, self.frame, self.joints = movements, frame, dict(joints)
        self._states = None

    @property
    def states(self) -> Dict[str, object]:
        if self._states is None:
            self._states = {role: pose_state(self._movements[role], joints, self.frame)
                            for role, joints in self.joints.items()}
        return self._states


class ChainProbe(_probe.ChainProbe):
    """Cindy's three keyframe poses at a nudged base: tamp's `placement.probe.ChainProbe`, its `Trial.data` a
    `FollowedPoses`."""

    def __init__(self, planner, store: dict, robot_id: str, movements, scenes, chain: _chain.Chain, seed_mm, *,
                 arms: Sequence[_arms.Arm], depends: Callable[[str, str], bool], band: float,
                 snap: Callable = _probe.anywhere, home_check: Callable = _probe.unchecked,
                 max_mm: float = float("inf"), max_deg: float = float("inf"), branch_deg: Optional[float] = None,
                 log=print):
        """
        Args:
            planner: The lent planner.
            store: Where the mirrors are kept.
            robot_id: The planned robot.
            movements, scenes: Role -> keyframe movement, and its core scene.
            chain: The chain to follow: one of `chain_table`'s, or a `Chain` of saved joints.
            seed_mm: The seed base frame (4, 4), mm.
            arms, depends: From `arms_of`: the two arms, and its groups' `depends`.
            band: Distances are listed up to this, metres.
            snap: point_mm -> (ground point mm, normal), or (None, None) off the ground. Left out: no ground check.
            home_check: frame -> None where the robot, arms at home, collides (`process_planning.home_check`). Left
                out: no home check.
            max_mm, max_deg: How far the base may move and turn from the seed. Left out: any distance.
            branch_deg: How far any joint may get from the chain's at the seed, degrees; None:
                ``config.BASE_NUDGE_MAX_BRANCH_DEG``.
        """
        if branch_deg is None:
            branch_deg = float(config.BASE_NUDGE_MAX_BRANCH_DEG)
        super().__init__(planner, arms, ROLES, _targets(movements), _worlds(store, scenes, robot_id, log), chain,
                         seed_mm, depends=depends, band=band, snap=snap, home_check=home_check, max_mm=max_mm,
                         max_deg=max_deg, branch_deg=branch_deg, off_ground_mm=float(base_search.OFF_GROUND_MM),
                         names=POSES, poses=lambda frame, joints: FollowedPoses(movements, frame, joints))
