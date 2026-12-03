"""Generic, joint-pair-agnostic constants used across the toolchain.

Per-pair geometry (block-from-bar transforms, contact distances, screw
offsets, asset filenames) lives in :mod:`core.joint_pair` and the
``joint_pairs.json`` registry.  Anything that is *not* tied to a specific
joint pair belongs here.

All distances are in millimetres; all angles are in radians.
"""

from __future__ import annotations

import json
import os
import sys

import numpy as np

from core.transforms import orthonormalize_rotation


try:
    from core import config_generated_ik as _generated_ik
except ImportError:  # Optional: only required for IK workflows.
    _generated_ik = None


_CORE_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.dirname(_CORE_DIR)
REPO_ROOT = os.path.dirname(SCRIPTS_DIR)

# ---------------------------------------------------------------------------
# husky_assembly_tamp submodule (the offline planner package)
# ---------------------------------------------------------------------------
# ! The dual-arm IK solvers, the keyframe chain solve, and the base search live
# ! in the husky_assembly_tamp submodule now (its `keyframe` package), together
# ! with their tuning constants. Rhino has no pip install, so the submodule is
# ! put on sys.path here -- config.py is imported first by every entry script,
# ! which wires the path for all later `husky_assembly_tamp.*` imports too.
_TAMP_ROOT = os.path.join(REPO_ROOT, "external", "husky_assembly_tamp")
#: Whether the tamp submodule is checked out. ! The IK commands need it; the schema 2 export and RSCheckProcess do not.
HAS_TAMP = os.path.isdir(os.path.join(_TAMP_ROOT, "husky_assembly_tamp"))
if HAS_TAMP and _TAMP_ROOT not in sys.path:
    sys.path.insert(0, _TAMP_ROOT)

if HAS_TAMP:
    # Solver tuning is owned by the solver package; re-imported here so Rhino-side
    # call sites keep reading `config.IK_*` with ONE definition project-wide. This
    # import is cheap (os/sys only -- no compas / pybullet).  The base-search values
    # (IK_BASE_SAMPLE_*, IK_BASE_STANDOFF_MM) are NOT imported: Rhino keeps its own,
    # defined below.
    from husky_assembly_tamp.keyframe.config import (  # noqa: E402
        IK_BACKEND,
        IK_MAX_DESCEND_ITERATIONS,
        IK_MAX_RESTART_ITER,
        IK_TOLERANCE_POSITION,
        IK_TOLERANCE_ORIENTATION,
    )
else:
    # * Without tamp the IK tuning is unknown; the IK commands fail on these Nones.
    print(f"core.config: husky_assembly_tamp submodule missing at {_TAMP_ROOT}; "
          "IK commands are unavailable (run `git submodule update --init --recursive`).")
    IK_BACKEND = IK_MAX_DESCEND_ITERATIONS = IK_MAX_RESTART_ITER = None
    IK_TOLERANCE_POSITION = IK_TOLERANCE_ORIENTATION = None


def _as_matrix(value) -> np.ndarray:
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4):
        raise ValueError("Expected a 4x4 transform matrix.")
    matrix = np.array(matrix, dtype=float, copy=True)
    matrix[:3, :3] = orthonormalize_rotation(matrix[:3, :3])
    matrix[3, :] = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    return matrix


def _as_triplet(value) -> tuple[float, float, float]:
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,):
        raise ValueError("Expected a 3-vector.")
    return tuple(float(component) for component in vector)


# Bar parameters
# Bar parameters (shared across every joint pair)
BAR_RADIUS = 10.0

# UI: color used to highlight bars the user has just picked, across all
# interactive scripts that show selection feedback (snap, brace, …).
SELECTED_BAR_COLOR = (30, 100, 220)  # blue

# UI: preview colors shared by several commands -- one definition each, so a
# color keeps one meaning everywhere (docs/color_preview_reference.md).
#: The four solver variants of a joint pair or candidate bar, in variant order.
VARIANT_PREVIEW_COLORS = (
    (230, 80, 80),    # red
    (80, 80, 230),    # blue
    (80, 200, 80),    # green
    (200, 160, 50),   # amber
)
#: RSJointPlace > JointOnly previews, by joint kind.
GROUND_PREVIEW_COLOR = (180, 120, 60)
MOCAP_PREVIEW_COLOR = (60, 150, 200)
#: How closely a bar's MoCap marker layout may map onto itself by some OTHER
#: rigid motion before the export refuses it as ambiguous (mm).  About twice the
#: Motive per-marker noise; see ``core.mocap_layout_check``.
MOCAP_LAYOUT_TOL_MM = 2.0
#: RSCheckMoCapLayout: two bars whose marker layouts match within this (mm) are
#: reported as ones Motive could mix up.  Wider than MOCAP_LAYOUT_TOL_MM on
#: purpose -- it flags layouts that are merely CLOSE, not only identical.  The
#: command asks for it each run, with this as the default.
MOCAP_SIMILAR_TOL_MM = 5.0
#: One colour per group of look-alike bars, as (name, rgb); the name is what the
#: report prints.  Cycled when there are more groups than colours.
MOCAP_SIMILAR_GROUP_COLORS = (
    ("gold", (240, 190, 0)),
    ("magenta", (220, 0, 180)),
    ("cyan", (0, 200, 230)),
    ("lime", (150, 220, 0)),
    ("brown", (140, 90, 40)),
    ("navy", (20, 40, 140)),
)
#: A bar the export would refuse: its own layout fits itself in two poses.
MOCAP_REFUSED_COLOR = (170, 0, 0)  # dark red
#: Walkable-ground breps assigned to a bar.
WALKABLE_GROUND_HIGHLIGHT_COLOR = (60, 200, 90)
#: Bodies reported in collision.
COLLISION_COLOR = (255, 40, 40)
#: Arm reach outline: clear, or touching an obstacle / the ground edge.
REACH_CLEAR_COLOR = (100, 100, 220)
REACH_TOUCH_COLOR = (255, 100, 100)
#: Translucent robot that follows the cursor while a base is picked.
GHOST_ROBOT_COLOR = (180, 180, 220)

# UI: RSUpdatePreview paints broken model links so they are visible without
# reading the command history. Neither case can be auto-repaired (the bar is
# gone / the joint needs RSJointPlace) -- see
# `core.rhino_joint_refresh.find_broken_links`.
ORPHAN_LINK_COLOR = (175, 55, 10)   # orange -- joint/tool whose parent bar is gone
# Muted indigo, deliberately: a green bare-bar color is hard to tell apart from
# the green R-side robotic tools, and a bright purple competes with the orange
# orphan color for attention. This one reads as "flagged" without shouting.
BARE_BAR_COLOR = (75, 55, 110)      # dark indigo -- registered bar carrying no joint

# Output / optimizer tuning
DEFAULT_NEW_BAR_LENGTH = 500.0
OPTIMIZER_RANDOM_RESTARTS = 12
OPTIMIZER_TRANSLATION_PERTURBATION = 50.0


# ---------------------------------------------------------------------------
# Managed Rhino layers
# ---------------------------------------------------------------------------
# All Rhino layers our scripts manage live as sublayers of one root layer.
# The all-caps ``MANAGED`` prefix signals to the user that these layers are
# owned by the toolchain and should not be edited manually.  (Rhino rejects
# layer names that start with a bracket like ``[`` or ``{``.)  On every
# command entry we (1) ensure the root + all sublayers exist and are
# visible, and (2) evict any stray objects on those sublayers back to
# ``DEFAULT_LAYER``.


# ---------------------------------------------------------------------------
# IK keyframe workflow
# ---------------------------------------------------------------------------

# Robot identity and planning groups (compas_fab / PyBullet)
ROBOT_ID = "dual-arm_husky_Cindy"
LEFT_GROUP = "base_left_arm_manipulator"
RIGHT_GROUP = "base_right_arm_manipulator"
LEFT_TOOL_NAME = "AssemblyLeftTool"
RIGHT_TOOL_NAME = "AssemblyRightTool"

# URDF/SRDF locations (relative to repo root `asset/husky_urdf/`)
# HUSKY_URDF_FILENAME is just the filename; LocalPackageMeshLoader.load_urdf()
# implicitly prepends the package's `urdf/` subfolder (see compas_robots
# resources/basic.py). HUSKY_SRDF_REL_PATH keeps the `config/` subfolder
# because SRDF uses `build_path(dirname, basename)` which does not.
HUSKY_PKG_PATH = os.path.join(REPO_ROOT, "asset", "husky_urdf")
HUSKY_URDF_PKG_NAME = "mt_husky_dual_ur5_e_moveit_config"
HUSKY_URDF_FILENAME = "husky_dual_ur5_e_no_base_joint_All_Calibrated.urdf"
HUSKY_SRDF_REL_PATH = os.path.join("config", "dual_arm_husky.srdf")

# Linear-mate (LM) offsets, in mm. Two knobs rather than one, because approach
# and retreat want different clearances: the approach is a short, well-conditioned
# straight push into the mate, while the retreat has to pull the tools fully clear
# of the just-mated joint before the free move home.
#
# Approach (M1 target = M2 start): BOTH tool0 frames translated by
# ``-unit(avg(male z)) * LM_APPROACH_DISTANCE`` off the assembled pose -- one
# shared axis, so the bar stays rigid between the arms
# (`core.process_builder.Builder.jointing`, the transfer's link targets).
LM_APPROACH_DISTANCE = 30.0  # mm (15 mm until 2026-10-29)
# Retreat (M3 target): bar released, so each arm pulls back INDEPENDENTLY along
# its OWN male joint's world -Z by this distance
# (`core.process_builder.Builder.release`, the retreat's lines).
LM_RETREAT_DISTANCE = 50.0  # mm

#: The robots' parked poses, copied from crl-husky's config/robots/<serial>/park.yaml, where the monitor and the
#: simulators read them. ! Copy them again when crl-husky's files change, so the export and the robots stow alike.
PARK_DIR = os.path.join(REPO_ROOT, "asset", "park")


def park_arms(serial: str) -> dict:
    """The stowed arm joints in one robot's park.yaml, radians, pan to wrist 3, by its key (arm, left_arm, ...)."""
    arms = {}
    with open(os.path.join(PARK_DIR, f"{serial}.yaml"), encoding="utf-8") as f:
        for line in f:
            key, _, value = line.partition(":")
            if key.endswith("arm") and value.strip().startswith("["):  # * flow lists of degrees; no YAML in Rhino
                arms[key.strip()] = np.radians(json.loads(value)).tolist()
    return arms


# Cindy's (0806) stowed arms, her "home" for Plan M4 (return-to-home after bar placement). Order matches the canonical
# left-then-right arm joint order (HUSKY_DUAL_UR5e_JOINT_NAMES[0] + [1]): 6 left arm joints, then 6 right.
HUSKY_DUAL_ARM_HOME_CONF_12 = np.array(park_arms("0806")["left_arm"] + park_arms("0806")["right_arm"])

# The 12-DOF home split into its two 6-DOF arm halves, keeping the authored
# left-then-right order (first 6 -> left arm, last 6 -> right arm). These feed
# the process's home target (`core.process_source`, Cindy's R_home), so the
# exported process and every preview show the same home pose.
HOME_CONF_LEFT_6 = HUSKY_DUAL_ARM_HOME_CONF_12[:6].tolist()
HOME_CONF_RIGHT_6 = HUSKY_DUAL_ARM_HOME_CONF_12[6:].tolist()

# IK base sampling fallback.  Rhino's own values (tamp's own default differs:
# 20 iterations); Rhino passes them to tamp explicitly.
IK_BASE_SAMPLE_RADIUS = 1000.0  # mm
IK_BASE_SAMPLE_MAX_ITER = 10
# How far BEHIND the bar the mobile base stands (mm), for EVERY automatic base
# placement in Rhino: RSIKKeyframeAll (its prompt default), RSIKKeyframe's Flip,
# RSAssignAndShowWalkableGround, the batch fill on entry to the IK, preview and
# export commands (``rhino_walkable_ground.ensure_ground_and_base``) and the
# RSUpdatePreview tool-side check.  The base is offset from the bar's ground
# projection by this distance, OPPOSITE the average male-joint insertion direction
# (the way the bar is pushed to mate), so it faces along the insertion direction
# and moving forward carries the bar into the assembly.  Tunable.
#
# Equal to the OUTER entry of ``BASE_GUIDE_OFFSETS_MM`` below, so an auto-placed
# base lands on the outer base-guide line RSIKKeyframe / RSIKKeyframeAll draw.
# Rhino takes this step itself (``rhino_walkable_ground.default_base_frame_for_bar``):
# tamp's ``derive_seed_base`` always stands at tamp's own standoff (700 mm, used by
# the offline planner's base search) and takes no argument for it.
IK_BASE_STANDOFF_MM = 625.0  # mm

# RSIKMaintenance > CheckIK: how far a saved IK keyframe may drift from today's
# model before the bar is flagged for recalculation (core.ik_check).  The solver
# reaches its targets to 1e-5 m / 1e-5 rad, so anything near these limits means
# the model moved, not solver noise.
#: Arm flange vs its target (a joint, the bar or a tool moved).
IK_CHECK_TCP_TOL_MM = 1.0
IK_CHECK_TCP_TOL_DEG = 0.5
#: Robot base vs the walkable ground under it (the ground moved).  Looser than
#: the flange: a base snapped onto a curved ground's brep sits a little off its
#: tessellated mesh.
IK_CHECK_BASE_GROUND_TOL_MM = 10.0
IK_CHECK_BASE_TILT_TOL_DEG = 3.0
#: A support grasp vs the held bar's centre line (the bar moved).
IK_CHECK_GRASP_TOL_MM = 1.0
IK_CHECK_GRASP_TOL_DEG = 0.5
#: Bars whose saved IK must be recalculated.
IK_STALE_COLOR = (230, 160, 30)  # amber
#: Cindy's wrist 1 against the tool on that same arm: the gap each of her saved poses should keep, in metres, as
#: PyBullet measures it (each convex shape padded by about 1 mm, so 1.0 mm is about 3 mm true). The tool may touch
#: wrist 2, wrist 3, flange and tool0, but wrist 1 only gets a contact check, and contact-only was not enough in the
#: lab: the monitor solves every pose again at the robot's live base, and on 19 Nov 2026 B35 lost 0.27 to 0.38 mm
#: to that drift and up to 0.2 mm on its straight retreat (report "Monitor limits a Rhino design must meet").
#: 1.0 mm leaves about 0.4 mm. A pose under it (``core.process_planning.own_tool_gaps``) is an error, as a collision:
#: RSIKKeyframe and RSIKKeyframeAll do not accept the chain at that base, CheckIK marks the bar as needing
#: recalculation (red, ``COLLISION_COLOR``), and RSExportProcess stops before writing, naming each pose.
OWN_TOOL_MIN_GAP_M = 0.001
#: The one clearance rule of the keyframe chain, in metres as PyBullet measures it (about 3 mm true): every pair the
#: base can change keeps this on all three keyframes. RSIKKeyframe's ranked solve accepts a chain only with it (moving
#: the base to reach it, as ResolveCollision does, when a chain is closer or overlaps a little), and CheckIK's tolerance measures how far the base may miss before it
#: breaks. The same scale as OWN_TOOL_MIN_GAP_M, so such a chain also passes the wrist 1 flag.
BASE_NUDGE_CLEARANCE_M = 0.001
#: The solve moves the base to resolve collisions, as ResolveCollision does, when the best IK branch there overlaps by
#: no more than this, metres (or keeps less than BASE_NUDGE_CLEARANCE_M). Deeper ones are left to the next base. (2 Dec
#: 2026: of 13 bases 10 to 40 mm deep, the three 17 to 27 mm deep at B21, B35 and B169 ended at 3 sigma.)
BASE_NUDGE_FROM_OVERLAP_M = 0.030
#: The solve gives a base up when it is not clear after this many tried steps. (All 13 bases that cleared on 2 Dec 2026 did
#: so within 2; the ones that did not went on for up to a minute.) ResolveCollision goes on as long as it helps.
BASE_NUDGE_CLEAR_WITHIN = 3
#: How far ResolveCollision may move the base origin (mm) and turn it (degrees) from the base the user picked.
BASE_NUDGE_MAX_MM = 150.0
BASE_NUDGE_MAX_DEG = 10.0
#: Kept steps at most (each takes about 1 s).
BASE_NUDGE_MAX_STEPS = 25
#: How far any arm joint may get from the candidate's own, degrees, before it counts as another IK branch.
BASE_NUDGE_MAX_BRANCH_DEG = 45.0
#: How far the base is moved on once it is clear: until the estimated tolerance (sigmas of BASE_TOLERANCE_SIGMA,
#: `core.base_tolerance.raise_margin`) is this, or as far up as it goes within the limits above and with a straight way
#: out. A little over the 3 sigma the certification looks for, because the estimate can be high.
BASE_NUDGE_MARGIN_SIGMA = 3.5
#: Write one JSON line per bar RSIKKeyframe / RSIKKeyframeAll solves (`core.ik_json_log`): the bases tried, the clearest
#: IK branches at each, how far the base was moved, its margin, and the chain that solved. Next to the session log, as
#: `logs/rs_session_..._ik.jsonl`; nothing is printed. Read at the start of each command.
IK_JSON_LOG = True
#: RSIKMaintenance > CheckIK > Tolerance (`core.base_tolerance`): how far Cindy's base may miss its saved spot before
#: the saved IK chain (approach, assembled, retreat, the bar held) collides or leaves its branch. One sigma of the
#: drive's error: forward mm, sideways mm, turn degrees (lab drives, 26 Nov 2026: median 4 mm / 1.0 deg, 90th
#: percentile 9 mm / 2.4 deg). A pose at a moved base passes while every pair the base can change keeps
#: BASE_NUDGE_CLEARANCE_M, as ResolveCollision asks (so wrist 1 keeps its gap to its own tool too). Only the three
#: keyframe poses are checked, not the straight insert and retreat motions between them.
BASE_TOLERANCE_SIGMA = (10.0, 10.0, 1.5)
#: A base should hold this many sigmas. The base search goes on when a base that works is certified under it
#: (IK_BASE_SEARCH_WEAK_TRIES); CheckIK names the bars whose base holds less.
BASE_TOLERANCE_WARN_SIGMA = 2.0

# ---------------------------------------------------------------------------
# Base-placement guide lines (core.base_guide_geom / core.base_guide_viz)
#
# Both IK keyframe commands draw a set of ground lines that show WHERE the
# mobile base may stand for a bar:
#   - the line joining the bar's two assembly-joint centers, projected onto the
#     walkable ground (offset 0);
#   - that line offset AGAINST the assembly direction by each distance below;
#   - the "extension line" joining all those lines' midpoints -- the line the
#     placed base origin sits on.
# The outer offset is the default standoff, IK_BASE_STANDOFF_MM (see above).
# ---------------------------------------------------------------------------
BASE_GUIDE_OFFSETS_MM = (375.0, 500.0, 625.0)

# ---------------------------------------------------------------------------
# Base heading degeneracy thresholds (core.rhino_walkable_ground.resolve_bar_heading)
#
# The base heading is the average of the bar's anchor-joint insertion axes (each
# joint block's local +Z). A male half's +Z is -bar_X spun about the bar axis by
# its `jr`, i.e. HORIZONTAL and PERPENDICULAR to the bar -- so two anchors on one
# bar can point in opposite directions and cancel, and `jr` can tip an axis
# near-vertical. Either way the naive average degenerates into numerical noise
# and the base lands on an arbitrary side. These two knobs detect that:
#   - an axis whose ground-plane (horizontal) component is shorter than
#     MIN_HORIZONTAL carries no usable azimuth and is discarded;
#   - a set of axes whose mean resultant length (|sum of units| / count) is below
#     CANCEL_TOL is treated as cancelling -> the open-side fallback is used.
# ---------------------------------------------------------------------------
INSERTION_DIR_MIN_HORIZONTAL = 0.20  # ~78 deg from horizontal
INSERTION_DIR_CANCEL_TOL = 0.30      # |sum(unit axes)| / n

# User-text key stamped on a JOINT BLOCK when the user picks that joint's tool
# side BY HAND (RSJointEdit's tool cycle). Value = the chosen side, "left" or
# "right". The automatic heading rule
# (`core.rhino_tool_place.assign_tool_sides_from_heading`) never overwrites a
# joint carrying this, so a deliberate manual edit is not silently undone on the
# next RSUpdatePreview / IK run. It lives on the joint block rather than the tool
# instance because re-placing a tool deletes and recreates the tool object.
# Cleared by an explicit base Flip (that IS the user re-deciding the side).
KEY_TOOL_SIDE_MANUAL = "tool_side_manual"
# NOTE: the IK solver tuning constants (IK_MAX_DESCEND_ITERATIONS,
# IK_MAX_RESTART_ITER, IK_TOLERANCE_*, IK_BACKEND) and the ssik sidecar wiring
# live in `husky_assembly_tamp.keyframe.config` with the solvers; they are
# re-imported near the top of this file so Rhino call sites keep reading
# `config.IK_*`.  The base-search values are Rhino's own (see above).

# IK solver tuning (compas_fab PyBullet planner)
# How many candidate IK solutions the PyBullet planner generates in ONE
# inverse_kinematics() call: it descends from up to this many internal random
# seeds and returns the first collision-free one (raises if none of them are
# collision-free). Higher = more chances to find a collision-free pose, slower.
# NOTE: only the single-arm SUPPORT robot uses this (see
# core.support_ik). The dual-arm path forces max_results=1 (deterministic
# single descent) and owns its own random restarts in solve_dual_arm_ik so the
# two arms are resampled together -- see IK_MAX_RESTART_ITER (now in the tamp
# keyframe config).
# TODO This seems unnecessary for me and should be using the same IK_MAX_RESTART_ITER as the dual arm
IK_MAX_RESULTS = 20

ARM_SIDES = ("left", "right")


def _sanitize_bar_grasp_to_tool0(raw):
    """{gripper_kind: 4x4 mm} -> orthonormal float matrices."""
    if raw is None:
        return {}
    return {str(k): _as_matrix(v) for k, v in raw.items()}


BAR_GRASP_TO_TOOL0 = _sanitize_bar_grasp_to_tool0(
    getattr(_generated_ik, "BAR_GRASP_TO_TOOL0", None) if _generated_ik is not None else None
)


# ---------------------------------------------------------------------------
# Robot roster (one assembly robot + two support robots)
# ---------------------------------------------------------------------------
# Cindy is the dual-arm assembly robot (constants near the top of this file:
# ROBOT_ID, HUSKY_URDF_*). Alice and Belle are the single-arm support robots.
# They are functionally equivalent but each has its OWN calibrated URDF with
# different kinematic numbers, so a keyframe solved for one is invalid for the
# other. When a support robot is needed and both are free, the alphabetically
# first one is picked (Alice before Belle) -- see core.hold_schedule.

ASSEMBLY_ROBOT_NAME = "Cindy"
SUPPORT_ROBOT_NAMES = ("Alice", "Belle")  # alphabetical = assignment priority

# Per-support-robot identity and asset locations. All support robots share the
# same URDF package, planning group, and gripper tool below.
SUPPORT_ROBOTS = {
    "Alice": {
        "robot_id": "single-arm_husky_Alice",
        "urdf_filename": "husky_ur5_e_no_base_joint_Alice_Calibrated.urdf",
        "srdf_rel_path": os.path.join("config", "husky.srdf"),
    },
    "Belle": {
        "robot_id": "single-arm_husky_Belle",
        "urdf_filename": "husky_ur5_e_no_base_joint_Belle_Calibrated.urdf",
        "srdf_rel_path": os.path.join("config", "belle.srdf"),
    },
}

# Robot name -> compas_fab robot id, for every robot in the roster.
ROBOT_IDS = {ASSEMBLY_ROBOT_NAME: ROBOT_ID}
ROBOT_IDS.update({name: SUPPORT_ROBOTS[name]["robot_id"] for name in SUPPORT_ROBOT_NAMES})

SUPPORT_URDF_PKG_NAME = "mt_husky_moveit_config"
SUPPORT_GROUP = "manipulator"  # arm-only chain (ur_arm_base_link -> ur_arm_tool0)
SUPPORT_TOOL_NAME = "SupportGripper"
SUPPORT_TOOL_TOUCH_LINKS = ["ur_arm_wrist_3_link"]

# Robotiq gripper Rhino block (origin = tool0). Block must be pre-baked in doc.
ROBOTIQ_GRIPPER_BLOCK = "Robotiq_Gripper"
ROBOTIQ_GRIPPER_TOOL_MESH = os.path.join(REPO_ROOT, "asset", "Robotiq_Gripper_m.obj")

# ---------------------------------------------------------------------------
# Frozen-robot obstacles (multi-robot scenes on a single-robot planner)
# ---------------------------------------------------------------------------
# The compas_fab pybullet backend plans for ONE robot per client. Every OTHER
# robot present in a scene is frozen as a static articulated ToolModel
# obstacle. These are the fixed lookup names of each frozen robot: the key
# under which its ToolModel is registered in `rcell.tool_models[...]` at cell
# build, and the key under which its per-step base frame + arm configuration
# are set in `state.tool_states[...]` at query time. One name per robot, so
# scene code can always find "the frozen copy of robot X" no matter whose
# planning session it lives in.
OBSTACLE_TOOL_NAMES = {
    "Cindy": "ObstacleRobotCindy",
    "Alice": "ObstacleRobotAlice",
    "Belle": "ObstacleRobotBelle",
}

# Flange (tool0) link each robot's end-effector tool is WELDED to when that
# robot is frozen as an obstacle inside another robot's cell. The tools are
# separate ToolModels in a robot's own cell, so without this weld a frozen
# robot would appear (and collide) bare-armed -- and its gripper/tools sit
# exactly where the other robot is working.
SUPPORT_TOOL0_LINK = "ur_arm_tool0"

# The support robots' arm while they drive: Alice's (0804) park.yaml, the same as Belle's (0805). The base search for
# a hold (core.support_base) needs a pose to check the base and its way out with; the process has none.
SUPPORT_STOW_CONF_6 = park_arms("0804")["arm"]
ASSEMBLY_TOOL0_LINKS = {
    "left": "left_ur_arm_tool0",
    "right": "right_ur_arm_tool0",
}

# Where a robot that is NOT in the scene gets parked: far away, on the ground,
# identity rotation. Used for a support robot before its first deployment or
# after its release, and for Cindy in release-time scenes (she is assumed to
# have finished assembly and driven away). Parking -- never hiding -- keeps
# collision checking on while making it geometrically impossible to trigger.
ROBOT_PARKED_BASE_FRAME_MM = [
    [1.0, 0.0, 0.0, 50000.0],
    [0.0, 1.0, 0.0, 50000.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
]

# How far the support gripper backs off from the grasp pose along the gripper
# tool0 -Z axis (mm). The hold's linear approach starts here and the release's
# linear retreat ends here (same line, reversed).
SUPPORT_LM_DISTANCE_MM = 100.0

# NOTE the legacy `ik_support` / `ik_assembly` single-key blobs are gone:
# everything is written to (and read from) the split KEY_ASSEMBLY_* /
# KEY_SUPPORT_* keys below. RSClearIKKeyframe still scrubs the legacy keys
# off old bars.

# ---------------------------------------------------------------------------
# IK keyframe user-text keys (written on the bar curve).
#
# Splits the legacy `ik_assembly` / `ik_support` JSON blobs into one key per
# logical concept so callers can read/edit them individually and the registry
# is human-greppable. All values are JSON-encoded strings:
#   - *_BASE_FRAME       -> 4x4 list-of-lists, world mm
#   - *_IK_APPROACH/...  -> {"left": {"joint_names": [...], "joint_values": [...]},
#                            "right": {...}}
# ASSEMBLY = dual-arm Husky (rs_ik_keyframe). SUPPORT = single-arm support
# robot (rs_ik_support_keyframe).
KEY_ASSEMBLY_BASE_FRAME = "assembly_robot_base_frame_world_mm"
KEY_ASSEMBLY_IK_APPROACH = "assembly_ik_approach"
KEY_ASSEMBLY_IK_ASSEMBLED = "assembly_ik_assembled"
# Retreat = the M3 target pose (bar released, both arms pull back along the
# joint -Z by LM_RETREAT_DISTANCE). rs_ik_keyframe now solves this third keyframe and
# saves its per-arm config here, next to approach/assembled.
KEY_ASSEMBLY_IK_RETREAT = "assembly_ik_retreat"
KEY_SUPPORT_BASE_FRAME = "support_robot_base_frame_world_mm"
KEY_SUPPORT_IK_APPROACH = "support_ik_approach"
KEY_SUPPORT_IK_HELD = "support_ik_held"
# Which support robot this bar's hold keyframe was solved FOR ("Alice"/"Belle").
# The keyframe is only valid for that robot's calibrated URDF. Always validated
# against a fresh core.hold_schedule.derive_hold_plan() on read -- a mismatch
# means the sequence was edited after solving and the hold must be re-solved.
KEY_SUPPORT_ROBOT = "support_robot_name"
# The manually picked grasp frame on the held bar (4x4 list, world mm). Stored
# so the support IK can be re-solved non-interactively against a changed scene
# without re-picking, and so the exported holding action can rebuild its
# Cartesian targets.
KEY_SUPPORT_GRASP_FRAME = "support_grasp_frame_world_mm"
# NOTE the support keys hold ONE arm's config: {"joint_names": [...],
# "joint_values": [...]} -- deliberately NOT the assembly keys' {left, right}
# wrapper, since support robots have a single arm.

# Dynamic preview / committed preview layer
SUPPORT_PREVIEW_LAYER = "IKSupportPreview"


# Layer-path spelling and the managed root live with the joint naming rules
# (the joint layers are built from them); re-exported here for the non-joint
# managed layers below.
from core.joint_name_conventions import (  # noqa: E402
    JOINT_LAYERS as _JOINT_LAYERS,
    LAYER_PATH_SEP,
    MANAGED_LAYER_ROOT,
    managed_layer as _managed_layer,
)

LAYER_BAR_CENTERLINES = _managed_layer("Bar Centerlines")
LAYER_BAR_TUBE_PREVIEWS = _managed_layer("Bar Tube Previews")
LAYER_TOOL_INSTANCES = _managed_layer("Robotic Tool Instances")
LAYER_WALKABLE_GROUND = _managed_layer("Walkable Ground")

# Joint layers, roles and every other joint name: core.joint_name_conventions.

# Static environment obstacle meshes (tables, walls, scaffolding, etc.). Any
# mesh or brep placed on this layer becomes a static `obstacles/<name>` body of
# the process (`core.process_source`) and is checked for collision against the
# robots, tools, and grasped workpieces.
LAYER_ENVIRONMENT = MANAGED_LAYER_ROOT + LAYER_PATH_SEP + "Environment Obstacles"
# Cached preview meshes (robot links, tools, bodies), by part id. Baked once on first
# `ik_viz.update_state(...)`; toggled visible only inside a preview session.
LAYER_IK_CACHE = MANAGED_LAYER_ROOT + LAYER_PATH_SEP + "IK Cache"

# Back-compat alias used by IK keyframe scripts.
WALKABLE_GROUND_LAYER = LAYER_WALKABLE_GROUND

# ---------------------------------------------------------------------------
# WalkableGround association (bar -> which ground surface(s) the base samples on)
#
# Each WalkableGround brep gets a stable id (e.g. "WG0") stored as user-text so
# it survives copy/paste and matches the id used in the exported
# ``WalkableGround.json``. Each bar curve stores the comma-separated list of the
# ground ids it may sample its robot base on. ``rs_assign_and_show_walkable_ground`` fills
# these in (auto by distance, then hand-editable); the batch export copies the
# bar's list into its BarAction JSON.
# ---------------------------------------------------------------------------

# User-text key on a WalkableGround brep holding its stable id (e.g. "WG0").
KEY_WALKABLE_GROUND_ID = "walkable_ground_id"
# Prefix used when minting a new ground id.
WALKABLE_GROUND_ID_PREFIX = "WG"
# User-text key on a bar curve: comma-separated ground ids (e.g. "WG0,WG1").
KEY_BAR_WALKABLE_GROUND_IDS = "walkable_ground_ids"

# Auto-association heuristic knobs. A bar is associated with any ground whose
# closest point to the bar centerline is within this distance, capped at
# ``WALKABLE_ASSOC_MAX_COUNT`` grounds (nearest first). The single nearest ground
# is always kept even if it sits beyond the distance cutoff, so every bar gets at
# least one ground to stand on.
WALKABLE_ASSOC_MAX_DIST_MM = 2500.0
WALKABLE_ASSOC_MAX_COUNT = 2

# ---------------------------------------------------------------------------
# Robot base-frame visualization (RSShowBarActionPlan)
#
# The mobile-base "footprint" rectangle drawn on the ground at each solved robot
# base frame, so the assembly-wide map shows where the robot stands for each bar.
# Dimensions are the base extents in mm: length along the base +X (heading),
# width along +Y. Approximate Husky footprint -- adjust to taste; purely cosmetic.
# ---------------------------------------------------------------------------
BASE_FOOTPRINT_LENGTH_MM = 990.0   # along base +X (heading)
BASE_FOOTPRINT_WIDTH_MM = 670.0    # along base +Y
# Axis-triad arm length (mm) for the X/Y/Z lines at the base origin.
BASE_FRAME_AXIS_LEN_MM = 400.0
# Layer the base-frame markers are baked onto (cleared when the viewer exits).
LAYER_BASE_FRAME_PREVIEW = MANAGED_LAYER_ROOT + LAYER_PATH_SEP + "Base Frame Preview"

# Layer the base-placement GUIDE lines are baked onto (see BASE_GUIDE_OFFSETS_MM).
# Deliberately a separate layer from LAYER_BASE_FRAME_PREVIEW: `base_frame_viz.
# draw_base_frames` clears its own layer before drawing, which would otherwise
# wipe the guides every time a base marker is re-baked. Like the two layers above
# it is NOT in MANAGED_LAYERS -- the managed-layer enforcer would evict the guide
# lines as strays.
LAYER_BASE_GUIDE_PREVIEW = MANAGED_LAYER_ROOT + LAYER_PATH_SEP + "Base Guide Preview"

# ---------------------------------------------------------------------------
# Arm reachability ghost (RSIKKeyframe base pick)
#
# A translucent sphere per arm, centered on that arm's mount link and sized to
# the UR5e's nominal reach, ghosted at the candidate base so the user can see
# what the robot can actually touch from there. Cosmetic: the real reachability
# test is still the IK solve.
# ---------------------------------------------------------------------------
ARM_REACH_RADIUS_MM = 850.0  # UR5e nominal reach, per arm
# URDF link each arm is bolted to (fixed joints all the way from the root link),
# used to place the reach spheres relative to the mobile-base frame.
ARM_MOUNT_LINKS = {
    "left": "left_ur_arm_base_link",
    "right": "right_ur_arm_base_link",
}

# ---------------------------------------------------------------------------
# Base region (RSIKKeyframe DEBUG view, core.base_region / core.base_region_viz)
#
# Marks on the walkable ground wherever every flange target of the bar is within
# the arms' reach for at least one base heading: dots, heading arrows, and crosses
# where the robot collides standing there. An outer bound only. What each mark
# means, and how to remove the whole feature: see the core.base_region_viz docstring.
# ---------------------------------------------------------------------------
DEBUG_BASE_REGION = False
DEBUG_BASE_REGION_STEP_MM = 50.0   # ground grid spacing
DEBUG_BASE_REGION_YAW_STEPS = 72   # base headings tested per ground point (5 deg apart)
DEBUG_BASE_REGION_DOT_PX = 4       # dot size on screen
# The crosses cost one planner collision check per possible cell, by far the slow
# part. The budget only keeps a huge region from hanging Rhino: cells past it stay
# unchecked, and the console says how many.
DEBUG_BASE_REGION_COLLISIONS = True
DEBUG_BASE_REGION_COLLISION_BUDGET_S = 60.0  # measured: about 12 ms per check, ~900 cells for one bar
# What the dots' shade (dark = better) and the arrows mean:
#   "heading": the width of the longest range of base headings that works; arrow = its middle.
#   "cost":    the cost a base optimiser would descend on -- how far the arms are from a
#              partly extended pose, at the best heading there; arrow = that heading.
#              It is the cost of the base search below (IK_BASE_SEARCH_*), clearance included.
DEBUG_BASE_REGION_SHADE = "cost"

# ---------------------------------------------------------------------------
# Base search (RSIKKeyframe and RSIKKeyframeAll alike): where to try the IK chain: the BaseSearch choice at the collision-options prompt. This is
# its first default; then the last answer is kept for the session. The IK chain is the
# yes / no on every base.
#   "single":   only the picked / placed base, as it is: it is not moved.
#   "sample":   the picked base, then random points within IK_BASE_SAMPLE_RADIUS of the picked base, same heading.
#   "optimise": bases proposed by core.base_search -- cheapest arm extension over all
#               flange targets, clear of the scene with the arms at home -- starting at
#               the picked base and staying within IK_BASE_SAMPLE_RADIUS of it (the circle
#               drawn around it) and within IK_BASE_SEARCH_FACING_DEG of its heading.
# ---------------------------------------------------------------------------
IK_BASE_SEARCH = "optimise"
IK_BASE_SEARCH_MAX_PROPOSALS = 20         # optimised bases the arms are tried at; the first is the picked one's
# A base that works but is certified under BASE_TOLERANCE_WARN_SIGMA does not end the search: so many more bases are
# tried, and the best of all is taken.
IK_BASE_SEARCH_WEAK_TRIES = 5
# How far a proposal may be turned from the picked heading. The bar's left / right tools
# were assigned from that heading: past 90 deg the arms would cross.
IK_BASE_SEARCH_FACING_DEG = 90.0
IK_BASE_SEARCH_STEP_MM = 50.0             # ground grid the search starts from
IK_BASE_SEARCH_YAW_STEPS = 72             # headings per ground cell (5 deg apart)
IK_BASE_SEARCH_PREFERRED_EXTENSION = 0.65  # shoulder-to-wrist distance over reach that costs nothing
# Penalty where the robot (arms at home) is nearer than this to the scene, rising to
# WEIGHT at contact (the arm cost runs from 0 to 1). 0 mm = off.
IK_BASE_SEARCH_CLEARANCE_MM = 300.0
IK_BASE_SEARCH_CLEARANCE_WEIGHT = 0.25
# The way out: Cindy (arms at home) must be able to drive this far straight backward or forward
# from a base; she drives in and back out the same way, so one free side is enough. A
# requirement: a base without one is skipped (BaseSearch = Single: a warning), and no base is
# moved to one. While searching, one check 500 mm away stands for it. 0 = off.
IK_BASE_SEARCH_DRIVE_MM = 1000.0
# After a base the arms failed at, starts and descents keep this far from it, unless they face
# another way (45 deg or more). Closer, the search circles one bad spot: seven hard bars took 44
# tries at 50 mm, 24 at 100, 20 at 200 (and B52 failed at 50 and 100).
IK_BASE_SEARCH_SPACING_MM = 200.0
# Only when no ground is left at that distance and no base is good enough yet: once more, this far from the bases tried.
# In a corridor 200 mm can cover every place there is (B40). 0 = off.
IK_BASE_SEARCH_CLOSE_MM = 50.0
IK_BASE_SEARCH_MAX_CHECKS = 300           # grid cells collision-checked per run, ~12 ms each
# Headings a grid cell is collision-checked at before it is given up: its cheapest first, then
# the next cheapest at least 20 deg apart; 10 covers every heading within FACING_DEG (90) of
# the placed one. A base that collides facing one way often stands clear turned (B40, B52:
# 5 of 36 reachable headings clear, not the cheapest; 6 headings missed them). Up to this
# many planner calls (~12 ms each) per colliding cell.
IK_BASE_SEARCH_HEADINGS_PER_CELL = 10
IK_BASE_SEARCH_REFINE_EVALS = 40          # cost evaluations of the descent per proposal; 0 = none
# DEBUG view of what the search did: an arrow where a cost was computed, a green / red
# circle where a collision check ran, a line along each descent. See core.base_search_viz.
DEBUG_BASE_SEARCH_TRACE = True
# Also draw the ground grid the search ranked (a short arrow per 50 mm cell, shaded by arm
# cost). Dense: it covers the whole search circle, so it is off unless asked for.
DEBUG_BASE_SEARCH_GRID = False

# Layer holding the text-dot markers RSUpdatePreview drops on broken links. A
# block instance's object color only reaches sub-objects whose color source is
# "by parent", and the robotic-tool assets carry baked colors, so recoloring the
# instance is invisible on them -- a colored dot beside the object is what
# actually shows. Deliberately NOT in MANAGED_LAYERS: the managed-layer enforcer
# would evict these markers as strays.
LAYER_DIAGNOSTIC_MARKS = MANAGED_LAYER_ROOT + LAYER_PATH_SEP + "Diagnostic Marks"

# Layer holding the marker label dots, redrawn by RSExportProcess from the process:
# numbered text dots + marker-pair lines at every designed MoCap marker, named
# after the monitor's markers (core.rhino_mocap_markers, core.process_markers).
# NOT in MANAGED_LAYERS, for the same reason as LAYER_DIAGNOSTIC_MARKS.
LAYER_MOCAP_MARKER_LABELS = MANAGED_LAYER_ROOT + LAYER_PATH_SEP + "MoCap Marker Labels"

MANAGED_LAYERS = (
    LAYER_BAR_CENTERLINES,
    LAYER_BAR_TUBE_PREVIEWS,
    # Every joint layer, from core.joint_name_conventions -- a new Subtype is
    # managed the moment it is declared there, with no edit here.
    *_JOINT_LAYERS,
    LAYER_TOOL_INSTANCES,
    LAYER_WALKABLE_GROUND,
    LAYER_ENVIRONMENT,
)
# NOTE: ``LAYER_IK_CACHE`` is intentionally NOT in ``MANAGED_LAYERS``: the
# managed-layer enforcer makes every listed layer visible on every entry-point
# call, but the IK preview cache should stay hidden outside an active session.
DEFAULT_LAYER = "Default"
