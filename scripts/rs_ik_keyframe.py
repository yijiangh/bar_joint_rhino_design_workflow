#! python 3
# Python packages: requirements-rhino.txt, installed and put on sys.path by `rhino_env.activate()` below.
"""RSIKKeyframe - The one IK keyframe button (assembly + support flows).

ONE button, staged by the picked bar's state:

- ASSEMBLY flow (default): solve the dual-arm robot's approach / assembled /
  retreat keyframes for the picked bar.
- SUPPORT flow: when the picked bar needs holding (non-empty
  ``supported_until``) AND its assembly keyframe is already solved, a
  re-click runs the support-robot flow instead — pick the gripper grasp on
  the held bar, pick the assigned support robot's base, solve its held +
  approach keyframes, and validate the future release. Either flow can be
  redone independently by clicking again.

The ASSEMBLY flow needs a bar that carries exactly two tool-bearing joints,
each with a robotic tool block placed by ``rs_joint_edit`` (one tool name
ending 'L' for the left arm, one ending 'R' for the right). The placed tool
block instances ARE the wrist+tool proxies; their world origins are tool0
(the robot flange frame) for IK. The assembly flow then:

1. Resolves left/right tool block instances on the picked bar.
2. Prompts for a base point on a Brep in the ``Walkable Ground`` layer
   (under MANAGED Scaffolding) and a heading point defining the base X-axis.
3. Solves dual-arm IK (left then right group). If unreachable, samples
   base frames in a circle around the pick and re-snaps each to the same
   Brep face.
4. Previews the robot via ``core.ik_viz``.
5. Repeats 3-4 for the approach pose, offset along
   ``-unit(avg(tool_z_L, tool_z_R)) * LM_APPROACH_DISTANCE``.
6. On accept, writes the split ``KEY_ASSEMBLY_*`` user-text keys on the bar
   curve; robot meshes are cleared.

Planning runs on the shared core (``core.process_planning``): the document is read
into a schema 2 process (``core.process_source``), each keyframe's scene comes from
``Process.scene_at`` and is synced into the robot's ``CompasFabMirror``, whose
planner the tamp solvers borrow. Previews draw the same scene posed by the
solver's states (``process_planning.state_scene``, drawn by ``core.ik_viz``). No PyBullet session
is needed: the mirrors own their PyBullet worlds.

Right after the base point + heading are chosen (step 2), the command offers an
off-ramp: continue the in-Rhino solve as normal, or just save the base frame on
the bar and exit (solve later with RSIKKeyframe or RSIKKeyframeAll). Pressing
Enter continues the in-Rhino solve, so the default flow is unchanged.
"""

from __future__ import annotations

import contextlib
import importlib
import os
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import rhino_env  # noqa: E402  (before any package import: requirements-rhino.txt)

rhino_env.activate()

import session_log  # noqa: E402

from types import SimpleNamespace

import numpy as np
import Rhino
import rhinoscriptsyntax as rs
import scriptcontext as sc


from core import base_guide_geom as _base_guide_geom_module
from core import base_guide_viz as _base_guide_viz_module
from core import base_nudge as _base_nudge_module
from core import base_tolerance as _base_tolerance_module
from core import ik_check as _ik_check_module
from core import ik_json_log as _ik_json_log_module
from core import base_region_viz as _base_region_viz_module
from core import base_search as _base_search_module
from core import base_search_viz as _base_search_viz_module
from core import config as _config_module
from core import dynamic_preview as _dynamic_preview_module
from core import highlight_env as _highlight_env_module
from core import hold_schedule as _hold_schedule_module
from core import ik_viz as _ik_viz_module
from core import keyframe_store as _keyframe_store_module
from core import reach_check
from core import reach_viz as _reach_viz_module
from core import rhino_tool_place as _rhino_tool_place_module
from core import rhino_walkable_ground as _rhino_walkable_ground_module
from core import support_grasp_pick as _support_grasp_pick_module
from core import support_ik as _support_ik_module
from core import process_builder as _process_builder_module
from core import process_display as _process_display_module
from core import process_planning as _process_planning_module
from core import process_source as _process_source_module
# The shared solvers live in the husky_assembly_tamp submodule (importing
# core.config above put it on sys.path) -- ONE implementation used by both this
# command and the headless planner.
from husky_assembly_tamp.keyframe import dual_arm_ik as _dual_arm_ik_module
from husky_assembly_tamp.keyframe import ik_keyframe as _ik_keyframe_module
from core.rhino_bar_pick import pick_bar
# Reload BEFORE the from-import below, not in _reload_runtime_modules().  A
# `from X import name` resolves against whatever copy of X is already in
# sys.modules, so the first run after a new helper is added to
# rhino_bar_registry would raise ImportError at THIS line -- long before any
# reload inside main() could run, and the only cure would be restarting Rhino.
# Reloading first re-executes the file from disk, so the names below are always
# the ones on disk.  Same reload-then-use order as rs_clear_color_preview.
from core import rhino_bar_registry as _rhino_bar_registry_module

importlib.reload(_rhino_bar_registry_module)

from core.rhino_bar_registry import (  # noqa: E402 -- must follow the reload
    BAR_ID_KEY,
    COLOR_FAILED,
    collect_hold_inputs,
    get_bar_seq_map,
    get_supported_until,
    repair_on_entry,
    reset_sequence_colors,
    restore_object_colors,
    show_sequence_colors,
    snapshot_object_colors,
)
from core.rhino_helpers import doc_unit_scale_to_mm
from core.rhino_helpers import (
    block_instance_xform_mm,
    coerce_brep,
    np_mm_to_xform,
    suspend_redraw,
)
from core.rhino_tool_place import find_tool_for_joint
from core.robotic_tool import arm_side_from_tool_name
from core import joint_name_conventions as jnc
# Base-frame math shared with the headless sampler. These are pure numpy (no
# Rhino), so they live in the tamp `keyframe.walkable_ground` module and are
# imported under the private names this script already uses at its call sites.
from husky_assembly_tamp.keyframe.walkable_ground import (
    frame_from_origin_normal_heading as _frame_from_origin_normal_heading,
    sample_base_offsets as _sample_base_offsets,
)


# ---------------------------------------------------------------------------
# Module reload (matches rs_joint_place.py pattern)
# ---------------------------------------------------------------------------


def _reload_runtime_modules():
    """Re-import the core runtime modules so edits take effect without restarting Rhino.

    Rebinds the module-level globals (``config``, ``process_planning``, ``ik_keyframe``,
    etc.) to freshly reloaded copies. Matches the reload pattern used by
    ``rs_joint_place.py`` so a saved change to any shared solve-path module is
    picked up on the next command run.

    Returns:
        None.
    """
    global base_guide_geom, base_guide_viz, config, dual_arm_ik
    global dynamic_preview, highlight_env, keyframe_store
    global hold_schedule, ik_keyframe, ik_viz, reach_viz
    global rhino_tool_place, rhino_walkable_ground
    global support_grasp_pick, support_ik
    global process_display, process_planning, process_source
    config = importlib.reload(_config_module)
    dynamic_preview = importlib.reload(_dynamic_preview_module)
    highlight_env = importlib.reload(_highlight_env_module)
    ik_viz = importlib.reload(_ik_viz_module)
    # Keyframe user text (the persistent store), support IK on a lent planner,
    # hold derivation, pickers.
    keyframe_store = importlib.reload(_keyframe_store_module)
    support_ik = importlib.reload(_support_ik_module)
    hold_schedule = importlib.reload(_hold_schedule_module)
    support_grasp_pick = importlib.reload(_support_grasp_pick_module)
    # Base-placement guide lines + the arm reach-volume ghost. Reloaded here so
    # tweaking a guide offset / sphere radius takes effect without a Rhino restart.
    base_guide_geom = importlib.reload(_base_guide_geom_module)
    base_guide_viz = importlib.reload(_base_guide_viz_module)
    reach_viz = importlib.reload(_reach_viz_module)
    global base_region_viz  # DEBUG view, removable (see its docstring)
    global base_search
    base_search = importlib.reload(_base_search_module)
    global base_search_viz  # DEBUG view, removable (see its docstring)
    base_search_viz = importlib.reload(_base_search_viz_module)
    base_region_viz = importlib.reload(_base_region_viz_module)
    rhino_tool_place = importlib.reload(_rhino_tool_place_module)
    rhino_walkable_ground = importlib.reload(_rhino_walkable_ground_module)
    # dual_arm_ik + ik_keyframe (from the tamp submodule) solve the chained IK
    # against the process's movements. Reloaded so edits to the shared solve
    # path take effect without restarting Rhino.
    dual_arm_ik = importlib.reload(_dual_arm_ik_module)
    ik_keyframe = importlib.reload(_ik_keyframe_module)
    # * document -> process -> scene -> mirror (plans) / ik_viz (previews).
    # * The core itself is never reloaded (core.core_lib).
    importlib.reload(_process_builder_module)
    process_source = importlib.reload(_process_source_module)
    process_planning = importlib.reload(_process_planning_module)
    process_display = importlib.reload(_process_display_module)
    # ResolveCollision's base nudge (after base_search and process_planning, which it uses).
    global base_nudge
    base_nudge = importlib.reload(_base_nudge_module)
    global ik_json_log, ik_check, base_tolerance
    ik_json_log = importlib.reload(_ik_json_log_module)
    base_tolerance = importlib.reload(_base_tolerance_module)
    ik_check = importlib.reload(_ik_check_module)


_reload_runtime_modules()


# ---------------------------------------------------------------------------
# Rhino <-> numpy helpers (doc units -> mm)
# ---------------------------------------------------------------------------


def _point_to_mm(point) -> np.ndarray:
    """Convert a point to a length-3 numpy array in millimeters.

    Accepts either a Rhino point (with ``.X`` / ``.Y`` / ``.Z``) or any
    3-element sequence; the coordinates are scaled from document units to mm.

    Args:
        point: a ``Rhino.Geometry.Point3d`` or a 3-element (x, y, z) sequence.

    Returns:
        np.ndarray: the point as ``[x, y, z]`` floats in millimeters.
    """
    scale = doc_unit_scale_to_mm()
    if hasattr(point, "X"):
        return np.array([point.X, point.Y, point.Z], dtype=float) * scale
    return np.asarray(point, dtype=float) * scale


def _unit(vector: np.ndarray) -> np.ndarray:
    """Return the unit-length version of ``vector``.

    Args:
        vector (np.ndarray): any non-zero vector.

    Returns:
        np.ndarray: ``vector`` scaled to length 1.

    Raises:
        ValueError: if ``vector`` is (near) zero length and cannot be unitized.
    """
    norm = float(np.linalg.norm(vector))
    if norm < 1e-9:
        raise ValueError("Cannot unitize a zero-length vector.")
    return np.asarray(vector, dtype=float) / norm


# ---------------------------------------------------------------------------
# Block / layer helpers
# ---------------------------------------------------------------------------


def _has_block_definition(name) -> bool:
    """Return True if a live block definition named ``name`` exists in the document.

    Args:
        name (str): the block definition name to look for.

    Returns:
        bool: True if a non-deleted instance definition with that name exists.
    """
    for idef in sc.doc.InstanceDefinitions:
        if idef is not None and not idef.IsDeleted and idef.Name == name:
            return True
    return False


# ---------------------------------------------------------------------------
# Bar -> (left tool, right tool) resolution
# ---------------------------------------------------------------------------


def _males_on_bar(bar_id):
    """Return list of joint block instance oids whose ``parent_bar_id`` matches.

    Scans BOTH the male-joint layer and the ground-joint layer: assembly IK
    treats any tool-bearing joint instance on the bar as an arm anchor, so a
    bar with one male + one ground (or two grounds) is a valid 2-anchor
    configuration.  The variable name is kept as ``males`` for back-compat
    with downstream code that just consumes opaque block-instance oids.
    """
    out = []
    for layer in jnc.TOOL_BEARING_LAYERS:
        if not rs.IsLayer(layer):
            continue
        out.extend(
            oid
            for oid in rs.ObjectsByLayer(layer) or []
            if rs.GetUserText(oid, jnc.UT_PARENT_BAR) == bar_id
        )
    return out


def _resolve_arm_tools_on_bar(bar_oid):
    """Return ``(bar_id, left_tuple, right_tuple)`` where each tuple is
    ``(male_joint_oid, tool_oid)``, or ``(None, error_message)`` on failure.

    Failures are reported as a 2-tuple so the caller can re-prompt without
    aborting the whole command.
    """
    bar_id = rs.GetUserText(bar_oid, BAR_ID_KEY)
    if not bar_id:
        return None, f"Picked curve has no '{BAR_ID_KEY}' user-text; not a registered bar."

    males = _males_on_bar(bar_id)
    if len(males) != 2:
        # Name them: the count says the bar is wrong, the ids say which joints
        # to go and look at.
        found = [rs.GetUserText(oid, jnc.UT_JOINT_ID) or "<no joint_id>" for oid in males]
        listed = ", ".join(sorted(found)) if found else "none"
        message = (
            f"Bar '{bar_id}' has {len(males)} tool-bearing joint block(s) "
            f"(male+ground) -- {listed}; need exactly 2 (single-joint flow not "
            "yet supported)."
        )
        # This counts BLOCKS, not distinct joints, so a duplicated block
        # instance makes an otherwise-fine bar fail the check.  Say so, because
        # "3 joints" on a bar that visibly has 2 is otherwise baffling.
        repeated = sorted({j for j in found if found.count(j) > 1})
        if repeated:
            message += (
                f"  NOTE: {', '.join(repeated)} appears more than once -- that is "
                "a duplicate block instance (copy/paste, or a re-place that left "
                "the old one behind), not a real extra joint.  Delete the extra "
                "block and the bar should pass."
            )
        return None, message

    left = right = None
    for moid in males:
        jid = rs.GetUserText(moid, jnc.UT_JOINT_ID)
        if not jid:
            return None, f"Male block on bar '{bar_id}' is missing 'joint_id' user-text."
        toid = find_tool_for_joint(jid)
        if toid is None:
            return None, (
                f"Joint '{jid}' on bar '{bar_id}' has no robotic tool placed. "
                "Run RSJointEdit / tool-cycle first."
            )
        tname = rs.GetUserText(toid, jnc.UT_TOOL_NAME) or ""
        side = arm_side_from_tool_name(tname)
        if side is None:
            return None, (
                f"Tool '{tname}' on joint '{jid}' has no L/R suffix in its name; "
                "cannot decide arm side."
            )
        if side == "left":
            if left is not None:
                return None, f"Bar '{bar_id}' has two LEFT-suffix tools; need one L + one R."
            left = (moid, toid)
        else:
            if right is not None:
                return None, f"Bar '{bar_id}' has two RIGHT-suffix tools; need one L + one R."
            right = (moid, toid)

    if left is None or right is None:
        missing = "left" if left is None else "right"
        return None, f"Bar '{bar_id}' is missing the {missing}-arm tool (need one L + one R)."

    return (bar_id, left, right), None


def _detect_flow(bar_oid, bar_id):
    """Decide which flow the picked bar gets: "assembly", "support", or None.

    "support" only when the bar needs holding (non-empty ``supported_until``)
    AND its assembly keyframe is already solved — then the user is asked
    (default Support) so the assembly solve stays redoable too.

    Args:
        bar_oid: Rhino object id of the picked bar curve.
        bar_id (str): the bar's id.

    Returns:
        str | None: "assembly", "support", or None on cancel.
    """
    needs_hold = bool(get_supported_until(bar_oid))
    has_assembly = keyframe_store.has_ik_keyframe(bar_oid)
    if not (needs_hold and has_assembly):
        return "assembly"
    choice = rs.GetString(
        f"Bar {bar_id} needs holding and its assembly keyframe is solved. "
        "Solve which keyframe?",
        "Support",
        ["Support", "Assembly"],
    )
    if choice is None:
        return None
    return "assembly" if str(choice).strip().lower().startswith("a") else "support"


def _pick_bar_and_detect_flow():
    """Pick a registered bar, then route it to the assembly or support flow.

    Loops until a valid pick or cancel.  The L/R tool layout is a requirement of
    the ASSEMBLY flow only, so it is checked after the routing decision -- the
    support flow needs no tools on the bar at all.

    On rejection the bar's tool-bearing JOINT blocks are painted
    :data:`COLOR_FAILED` (the same pink as a failed IK solve, and as a fake bar
    -- all three mean "the robot will not be building this one").  The joints,
    not the bar: you just clicked the bar, so you already know which one it is;
    what you cannot see is which joint blocks are on it, which is exactly what
    the count is complaining about.  A pick with no tool-bearing joints to point
    at -- an unregistered curve, or a bar carrying none -- is the one exception,
    and the picked object itself is marked instead.

    Only one pick is marked at a time: picking another bar clears the previous
    mark, and so does leaving the command, because a rejection is a fact about
    the pick you just made, not a lasting property of the model.

    Returns:
        tuple | None: ``("support", bar_id, bar_oid, None, None)`` or
        ``("assembly", bar_id, bar_oid, left_tuple, right_tuple)``, or None
        on cancel.
    """
    seq_map = get_bar_seq_map()
    flag_token = None

    def _clear_flag():
        """Put the last rejected pick back to whatever colors it had before."""
        nonlocal flag_token
        if flag_token is not None:
            restore_object_colors(flag_token)
            flag_token = None

    def _flag(bar_oid, bar_id, message):
        """Mark the offending joints (or the pick, if it has none) and say why."""
        nonlocal flag_token
        _clear_flag()
        # Snapshot rather than reset-to-by-layer on the way out: these blocks
        # may already carry a sequence color or a broken-link mark, and this
        # flag must not swallow it.
        targets = _males_on_bar(bar_id) if bar_id else []
        targets = [oid for oid in targets if rs.IsObject(oid)]
        if not targets:
            targets = [bar_oid]
        flag_token = snapshot_object_colors(targets)
        for oid in targets:
            rs.ObjectColorSource(oid, 1)  # by object, so the flag beats the layer
            rs.ObjectColor(oid, COLOR_FAILED)
        rs.Redraw()
        print(f"RSIKKeyframe: {message} Pick another bar or press Esc to cancel.")

    try:
        while True:
            bar_oid = pick_bar(
                "Pick the bar to keyframe (assembly flow; re-click a solved "
                "unstable bar for support)"
            )
            if bar_oid is None:
                return None
            bar_id = rs.GetUserText(bar_oid, BAR_ID_KEY)
            # Registry membership first: _detect_flow reads the bar's hold state
            # and solved-keyframe state, both of which assume a registered bar.
            if not bar_id or bar_id not in seq_map:
                named = f"bar '{bar_id}'" if bar_id else "the picked curve"
                _flag(bar_oid, bar_id, f"{named} is not in the bar registry.")
                continue
            flow = _detect_flow(bar_oid, bar_id)
            if flow is None:
                return None
            if flow == "support":
                return "support", bar_id, bar_oid, None, None
            result, err = _resolve_arm_tools_on_bar(bar_oid)
            if err is not None:
                _flag(bar_oid, bar_id, err)
                continue
            _bid, left, right = result
            return "assembly", bar_id, bar_oid, left, right
    finally:
        _clear_flag()
        rs.Redraw()


# ---------------------------------------------------------------------------
# WalkableGround picking
# ---------------------------------------------------------------------------


_WALKABLE_FILTER = rs.filter.surface | rs.filter.polysurface | rs.filter.extrusion


def _as_brep(object_id):
    """Return the Brep geometry for `object_id`, converting from Extrusion if needed.

    `rs.coercebrep` returns None for Rhino Extrusion objects (e.g. a closed
    box primitive); we call `.ToBrep()` on the extrusion geometry so the
    downstream closest-point + face-normal code works uniformly.
    """
    brep = rs.coercebrep(object_id)
    if brep is not None:
        return brep
    rhobj = rs.coercerhinoobject(object_id, True, True)
    geom = getattr(rhobj, "Geometry", None)
    if isinstance(geom, Rhino.Geometry.Extrusion):
        return geom.ToBrep(False)
    raise RuntimeError(f"Object {object_id} is not a Brep, Surface or Extrusion.")


def _breps_in_layer(layer_name):
    """Return the surface / polysurface / extrusion object ids on a layer.

    Creates the layer if it does not exist yet (and then returns an empty list).

    Args:
        layer_name (str): the layer to scan.

    Returns:
        list: Rhino object ids on that layer whose type is surface, polysurface
        or extrusion; other object types are skipped.
    """
    if not rs.IsLayer(layer_name):
        rs.AddLayer(layer_name)
        return []
    accepted = {rs.filter.surface, rs.filter.polysurface, rs.filter.extrusion}
    return [
        oid for oid in rs.ObjectsByLayer(layer_name) or []
        if rs.ObjectType(oid) in accepted
    ]


def _pick_walkable_brep():
    """Resolve the WalkableGround brep that base frames will be sampled on.

    If the WalkableGround layer holds exactly one brep it is returned directly;
    otherwise the user is prompted to pick one. A message box is shown (and None
    returned) when the layer is empty or the picked object is on the wrong layer.

    Returns:
        Guid or None: the chosen brep / extrusion object id, or None on cancel
        or an invalid pick.
    """
    candidates = _breps_in_layer(config.WALKABLE_GROUND_LAYER)
    if not candidates:
        rs.MessageBox(
            f"Layer '{config.WALKABLE_GROUND_LAYER}' has no surface/polysurface/extrusion. "
            "Add one (e.g. a surface patch or a closed box) and try again.",
            0,
            "RSIKKeyframe",
        )
        return None
    if len(candidates) == 1:
        return candidates[0]
    oid = rs.GetObject(
        f"Pick a Brep / Extrusion on the '{config.WALKABLE_GROUND_LAYER}' layer",
        filter=_WALKABLE_FILTER,
    )
    if oid is None or rs.ObjectLayer(oid) != config.WALKABLE_GROUND_LAYER:
        rs.MessageBox(
            f"Please pick an object that belongs to layer '{config.WALKABLE_GROUND_LAYER}'.",
            0,
            "RSIKKeyframe",
        )
        return None
    return oid


def _resolve_sampling_brep_for_base(seed_base_frame_mm, brep_id):
    """Pick the WalkableGround brep the seed base frame sits closest to.

    Used on the retry-same-base path, where ``brep_id`` may have been dropped
    (reuse path). If a brep is already known it is returned unchanged; with a
    single candidate that one is used; otherwise every candidate is tested by
    snapping the seed origin onto it and the nearest one wins.

    Args:
        seed_base_frame_mm (np.ndarray): 4x4 mm base frame whose origin is matched.
        brep_id: an already-resolved brep object id, or None to search.

    Returns:
        Guid or None: the best-matching brep object id, or None if the layer
        holds no usable breps.
    """
    if brep_id is not None:
        return brep_id

    candidates = _breps_in_layer(config.WALKABLE_GROUND_LAYER)
    if not candidates:
        return None
    if len(candidates) == 1:
        return candidates[0]

    seed_origin_mm = seed_base_frame_mm[:3, 3]
    best_oid = None
    best_dist = None
    for candidate_oid in candidates:
        try:
            brep = _as_brep(candidate_oid)
        except RuntimeError:
            continue
        snapped_origin_mm, _normal = _snap_to_brep(brep, seed_origin_mm)
        if snapped_origin_mm is None:
            continue
        dist = float(np.linalg.norm(snapped_origin_mm - seed_origin_mm))
        if best_dist is None or dist < best_dist:
            best_dist = dist
            best_oid = candidate_oid
    return best_oid


def _closest_point_on_brep(brep, point_doc):
    """Return (point_doc, normal_world) of the closest surface point to `point_doc`."""
    best = None
    for face in brep.Faces:
        ok, u, v = face.ClosestPoint(point_doc)
        if not ok:
            continue
        close_pt = face.PointAt(u, v)
        dist = close_pt.DistanceTo(point_doc)
        if best is None or dist < best[0]:
            normal = face.NormalAt(u, v)
            best = (dist, close_pt, normal)
    if best is None:
        return None, None
    _, pt, normal = best
    return pt, normal


def _world_from_base_doc_xform(origin_doc, normal_doc, heading_doc_vec):
    """Doc-unit Rhino.Geometry.Transform with origin=origin_doc, Z=normal,
    X = heading_doc_vec projected onto the plane perp to Z.
    """
    z = Rhino.Geometry.Vector3d(normal_doc)
    z.Unitize()
    v = Rhino.Geometry.Vector3d(heading_doc_vec)
    x_raw = v - (v * z) * z
    if x_raw.Length < 1e-9:
        return None
    x_raw.Unitize()
    y = Rhino.Geometry.Vector3d.CrossProduct(z, x_raw)
    xform = Rhino.Geometry.Transform(1.0)
    xform[0, 0], xform[0, 1], xform[0, 2], xform[0, 3] = x_raw.X, y.X, z.X, origin_doc.X
    xform[1, 0], xform[1, 1], xform[1, 2], xform[1, 3] = x_raw.Y, y.Y, z.Y, origin_doc.Y
    xform[2, 0], xform[2, 1], xform[2, 2], xform[2, 3] = x_raw.Z, y.Z, z.Z, origin_doc.Z
    xform[3, 0], xform[3, 1], xform[3, 2], xform[3, 3] = 0.0, 0.0, 0.0, 1.0
    return xform


def _show_context(scene, robot_id, layer_key, mesh_mode):
    """Draw a scene without its acting robot: the built bars and the other robots where they stand.

    The acting robot is parked (hidden by ik_viz), so it reads as the robot about to be placed; the support
    robots holding bars at this moment and Cindy (in the support flow) stay on screen as the collision context.

    Args:
        scene: The planning moment's scene (from the process); not changed.
        robot_id (str): The robot being placed, e.g. "robots/cindy".
        layer_key (str): The ik_viz sub-layer to draw on.
        mesh_mode (str): Which mesh set to show.
    """
    context = scene.copy()
    process_display.place(context, robot_id, enabled=False)
    ik_viz.update_state(context, layer_key=layer_key, mesh_mode=mesh_mode)


def _ghost_meshes(scene, robot_id, layer_key, mesh_mode=None):
    """Rhino meshes of a robot's links and tools at zero joints and the world origin, for the cursor ghost.

    Copied from the core's geometry (`ik_viz.robot_meshes`, visual meshes); the scene's context (`_show_context`)
    is drawn too, so the ghost moves through the built structure and the robots already there.

    Args:
        scene: The planning moment's scene; not changed.
        robot_id (str): Whose ghost.
        layer_key (str): The ik_viz sub-layer the context is drawn on.
        mesh_mode (str | None): The context's mesh set; None keeps the user's.
    """
    meshes = ik_viz.robot_meshes(process_display.ghost_scene(scene, robot_id).robots[robot_id])
    _show_context(scene, robot_id, layer_key, mesh_mode or ik_viz.get_mesh_mode())
    return meshes


def _bake_robot_meshes_at_zero():
    """Cindy's ghost meshes for the base pick, from this run's planning scene (see `_PREVIEW`)."""
    return _ghost_meshes(_PREVIEW["scene"], _PREVIEW["robot"], _PREVIEW["layer"])


def _reach_sphere_meshes(rcell):
    """Return the two arm reach-volume spheres, or ``[]`` if unavailable.

    Handed to the ghost conduit as ``extra_meshes`` so they follow the candidate
    base with the robot. Never raises: a failed preview must not break the pick.
    """
    try:
        return reach_viz.reach_sphere_meshes(rcell.robot_model)
    except Exception as exc:  # noqa: BLE001 -- preview must not break the pick
        session_log.caught(exc)
        print(f"RSIKKeyframe: reach spheres unavailable ({exc}).")
        return []


# ---------------------------------------------------------------------------
# Base-placement guide lines
# ---------------------------------------------------------------------------


def _draw_base_guides_for_bar(bar_oid, bar_id, joint_a_mm, joint_b_mm,
                              standoff_mm=None, flip=False):
    """Bake the 5 base-placement guide lines for one bar; return its diag or None.

    Drawn right after the bar pick so the guides are on screen through the
    walkable-ground pick and both phases of the base pick: the user can read the
    375 / 500 / 625 mm standoffs straight off the ground and drop the base on the
    yellow extension line. Bars with no assigned / meshable WalkableGround are
    skipped with a note rather than blocking the pick.

    Args:
        flip (bool): negate the resolved heading, putting the guides -- and so
            the base that follows them -- on the OTHER side of the bar. There
            are exactly two sensible sides (see
            ``base_guide_geom.perpendicular_headings``) and
            ``resolve_bar_heading`` picks one automatically, so this is the
            user's override when it picks the awkward one. The returned diag
            carries the flipped heading. The L/R tools are not touched.
    """
    standoff = float(config.IK_BASE_STANDOFF_MM if standoff_mm is None else standoff_mm)
    try:
        grounds = rhino_walkable_ground.get_all_walkable_grounds()
        soups = rhino_walkable_ground._bar_ground_soups(bar_oid, grounds)
        if not soups:
            print(f"RSIKKeyframe: bar '{bar_id}' has no assigned WalkableGround; "
                  "skipping the base guide lines.")
            return None
        center_mm = 0.5 * (np.asarray(joint_a_mm, dtype=float)
                           + np.asarray(joint_b_mm, dtype=float))
        ground_point, ground_normal = (
            rhino_walkable_ground._walkable_np.closest_point_on_meshes(soups, center_mm)
        )
        if ground_point is None:
            return None
        diag = rhino_walkable_ground.resolve_bar_heading(
            bar_oid, bar_id, soups, ground_point, ground_normal, standoff,
            verbose=True,
        )
        if flip and diag.get("heading") is not None:
            # The two sides are +n / -n about the bar, so the flip is a straight
            # negation -- no need to re-resolve anything.
            diag["heading"] = -np.asarray(diag["heading"], dtype=float)
        guides = base_guide_geom.build_base_guides(
            soups, joint_a_mm, joint_b_mm, diag["heading"]
        )
        base_guide_viz.draw_base_guides({bar_id: guides})
        sc.doc.Views.Redraw()
        diag["ground_normal"] = ground_normal
        return diag
    except Exception as exc:  # noqa: BLE001 -- guides are an aid, never a blocker
        session_log.caught(exc)
        print(f"RSIKKeyframe: base guide lines unavailable ({exc}).")
        return None


# ---------------------------------------------------------------------------
# Reach-circle clip geometry (obstacle footprints + walkable boundary)
# ---------------------------------------------------------------------------


def _walkable_ground_plane(brep):
    """Return a representative ``Rhino.Geometry.Plane`` for a walkable brep.

    Origin = area centroid snapped onto the brep; normal = the surface normal
    there. This is the flat-ground plane the reach-circle clip curves live in.
    Returns None if no plane can be derived.
    """
    try:
        amp = Rhino.Geometry.AreaMassProperties.Compute(brep)
    except Exception:
        amp = None
    if amp is not None:
        pt, normal = _closest_point_on_brep(brep, amp.Centroid)
        if pt is not None and normal is not None:
            return Rhino.Geometry.Plane(pt, normal)
    try:
        face = brep.Faces[0]
        u = face.Domain(0).Mid
        v = face.Domain(1).Mid
        return Rhino.Geometry.Plane(face.PointAt(u, v), face.NormalAt(u, v))
    except Exception:
        return None


def _rect_curve_in_plane(plane, bbox_in_plane):
    """Return a closed rectangle curve (world/doc coords) for a plane-aligned
    bounding box -- the obstacle footprint fallback when a brep does not section
    the ground plane."""
    lo = bbox_in_plane.Min
    hi = bbox_in_plane.Max
    corners = [
        plane.PointAt(lo.X, lo.Y),
        plane.PointAt(hi.X, lo.Y),
        plane.PointAt(hi.X, hi.Y),
        plane.PointAt(lo.X, hi.Y),
        plane.PointAt(lo.X, lo.Y),
    ]
    poly = Rhino.Geometry.Polyline()
    for c in corners:
        poly.Add(c)
    return poly.ToNurbsCurve()


def _brep_footprint_in_plane(brep, plane, tol):
    """Return the obstacle brep's footprint curves in ``plane``: the section
    where the brep crosses the plane, or a bbox rectangle fallback when it floats
    clear of the plane. Curves need not be closed (obstacles clip by crossing)."""
    curves = None
    try:
        rc, xs, _pts = Rhino.Geometry.Intersection.BrepPlane(brep, plane, tol)
        if rc and xs:
            curves = list(xs)
    except Exception:
        curves = None
    if curves:
        joined = Rhino.Geometry.Curve.JoinCurves(curves, tol)
        return [c for c in (joined or curves) if c is not None]
    try:
        bb = brep.GetBoundingBox(plane)
    except Exception:
        bb = None
    if bb is not None and bb.IsValid:
        rect = _rect_curve_in_plane(plane, bb)
        if rect is not None:
            return [rect]
    return []


def _mesh_footprint_in_plane(mesh, plane, tol):
    """Return an obstacle mesh's footprint curves in ``plane``: the section where
    the mesh crosses the plane, or a plane-aligned bbox rectangle fallback when it
    floats clear of (or sits coincident with) the plane."""
    polylines = None
    try:
        polylines = Rhino.Geometry.Intersection.MeshPlane(mesh, plane)
    except Exception:
        polylines = None
    curves = []
    for pl in polylines or []:
        if pl is not None and pl.Count >= 2:
            c = pl.ToNurbsCurve()
            if c is not None:
                curves.append(c)
    if curves:
        joined = Rhino.Geometry.Curve.JoinCurves(curves, tol)
        return [c for c in (joined or curves) if c is not None]
    try:
        bb = mesh.GetBoundingBox(plane)
    except Exception:
        bb = None
    if bb is not None and bb.IsValid:
        rect = _rect_curve_in_plane(plane, bb)
        if rect is not None:
            return [rect]
    return []


def _obstacle_footprints_in_plane(oid, plane, tol):
    """Footprint curves of an environment obstacle in ``plane``, for either a
    mesh or a brep/surface/polysurface/extrusion object.

    Environment obstacles may be meshes or breps, so a brep-only path would drop
    the meshes and the reach circle would never clamp against them. Meshes are
    sectioned with ``MeshPlane``; brep-like objects go through
    ``rhino_helpers.coerce_brep`` + ``_brep_footprint_in_plane``."""
    if rs.IsMesh(oid):
        mesh = rs.coercemesh(oid)
        if mesh is None:
            return []
        return _mesh_footprint_in_plane(mesh, plane, tol)
    try:
        brep = coerce_brep(oid)
    except Exception:
        brep = None
    if brep is None:
        return []
    return _brep_footprint_in_plane(brep, plane, tol)


def _walkable_boundary_loop(brep, tol):
    """Return the walkable brep's outer boundary as one closed curve (longest
    joined naked-edge loop), or None. Used to clamp the reach circle to the
    ground edge."""
    try:
        edges = brep.DuplicateNakedEdgeCurves(True, False)
    except Exception:
        edges = None
    if not edges:
        return None
    joined = Rhino.Geometry.Curve.JoinCurves(list(edges), tol)
    if not joined:
        return None
    best = None
    best_len = -1.0
    for c in joined:
        if c is None:
            continue
        try:
            length = c.GetLength()
        except Exception:
            continue
        if length > best_len:
            best_len = length
            best = c
    return best


def _plane_from_frame_mm(frame_mm):
    """Return a doc-unit ``Plane`` at a base frame's origin, normal = base +Z."""
    origin_doc, _x_axis_doc, z_axis_doc = _frame_mm_to_doc_marker(frame_mm)
    return Rhino.Geometry.Plane(origin_doc, z_axis_doc)


def _curve_to_plane_polygon(curve, plane, count=64):
    """Sample ``curve`` into a list of (u, v) points in ``plane`` coordinates.

    The reach-circle clip runs pure-2D math against these polygons (see
    ``dynamic_preview.compute_reach_outline``), so we tessellate each Rhino curve
    ONCE here instead of intersecting NURBS geometry on every mouse-move.
    """
    pts = []
    try:
        params = curve.DivideByCount(count, True)
    except Exception:
        params = None
    if not params:
        try:
            params = [curve.Domain.Min, curve.Domain.Max]
        except Exception:
            return pts
    for t in params:
        p = curve.PointAt(t)
        ok, pp = plane.RemapToPlaneSpace(p)
        if ok:
            pts.append((pp.X, pp.Y))
    return pts


def _gather_reach_clip_curves(plane, walkable_brep=None):
    """Precompute the reach-circle clip polygons in ``plane`` (2D plane coords).

    Obstacle footprints come from every object on ``config.LAYER_ENVIRONMENT``
    (meshes and brep-like objects alike, via ``_obstacle_footprints_in_plane``);
    the walkable boundary (when ``walkable_brep`` is given) clamps the circle to
    the ground edge. Curves are tessellated to polygons up front so the live
    preview clamp is cheap float math. Returns ``{"plane": Plane,
    "boundary": [(u,v),...] | None, "obstacles": [[(u,v),...], ...]}``.
    """
    if plane is None:
        return {"plane": None, "boundary": None, "obstacles": []}
    tol = sc.doc.ModelAbsoluteTolerance
    obstacles = []
    if rs.IsLayer(config.LAYER_ENVIRONMENT):
        for oid in rs.ObjectsByLayer(config.LAYER_ENVIRONMENT) or []:
            try:
                footprints = _obstacle_footprints_in_plane(oid, plane, tol)
            except Exception:
                footprints = []
            for footprint in footprints:
                poly = _curve_to_plane_polygon(footprint, plane)
                if len(poly) >= 2:
                    obstacles.append(poly)
    boundary = None
    if walkable_brep is not None:
        loop = _walkable_boundary_loop(walkable_brep, tol)
        if loop is not None:
            bpoly = _curve_to_plane_polygon(loop, plane)
            if len(bpoly) >= 3:
                boundary = bpoly
    return {"plane": plane, "boundary": boundary, "obstacles": obstacles}


@session_log.timed()
def _pick_base_frame_on_walkable(brep_id, reach_meshes=None):
    """Pick base origin + heading on the walkable brep, with the dual-arm
    robot's mesh tracking the cursor. Returns
    (base_origin_mm, base_normal, heading_mm, seed_base_frame_mm) or all None.

    ``reach_meshes`` (from :func:`_reach_sphere_meshes`) are drawn as translucent
    arm reach volumes moving with the ghost robot.
    """
    brep = _as_brep(brep_id)
    robot_meshes = _bake_robot_meshes_at_zero()

    # Reach-circle preview: obstacle footprints + walkable boundary in the brep's
    # tangent plane, precomputed once (static) and reused on every mouse-move.
    radius_doc = float(config.IK_BASE_SAMPLE_RADIUS) / doc_unit_scale_to_mm()
    tol = sc.doc.ModelAbsoluteTolerance
    clip_curves = _gather_reach_clip_curves(_walkable_ground_plane(brep), brep)

    with dynamic_preview.mesh_preview(robot_meshes, alpha=0.4,
                                      extra_meshes=reach_meshes) as conduit:
        def _update_reach(center_pt, normal_v):
            """Rebuild the clipped reach outline at ``center_pt`` and push it to the
            ghost-preview conduit (drawn on the same redraw tick as the ghost)."""
            try:
                curve, overlaps = dynamic_preview.compute_reach_outline(
                    center_pt, normal_v, radius_doc, clip_curves, tol
                )
                conduit.set_reach_outline(curve, overlaps)
            except Exception as exc:  # noqa: BLE001 -- preview must not break the pick
                session_log.caught(exc)
                print(f"RSIKKeyframe: reach outline failed ({exc}).")

        # Phase A: base origin on brep.
        def _xform_phase_a(cursor_doc):
            """Ghost-robot transform while picking the base origin.

            Snaps the cursor onto the brep and builds a base frame there with a
            temporary world +X heading (the real heading is chosen in phase B).

            Args:
                cursor_doc (Rhino.Geometry.Point3d): the live cursor point.

            Returns:
                Rhino.Geometry.Transform or None: the base frame at the snapped
                point, or None when the cursor is off the brep.
            """
            close_pt, normal = _closest_point_on_brep(brep, cursor_doc)
            if close_pt is None:
                return None
            _update_reach(close_pt, normal)
            world_x = Rhino.Geometry.Vector3d(1.0, 0.0, 0.0)
            return _world_from_base_doc_xform(close_pt, normal, world_x)

        picker_a = dynamic_preview.TrackingGetPoint(conduit, _xform_phase_a)
        picker_a.SetCommandPrompt("Pick base origin on WalkableGround brep")
        picker_a.Constrain(brep, -1, -1, False)
        if session_log.ask(picker_a) != Rhino.Input.GetResult.Point:
            return None, None, None, None
        picked_doc = picker_a.Point()
        close_pt, normal = _closest_point_on_brep(brep, picked_doc)
        if close_pt is None:
            return None, None, None, None
        _update_reach(close_pt, normal)  # lock the circle at the confirmed origin

        # Phase B: heading point.
        def _xform_phase_b(cursor_doc):
            """Ghost-robot transform while picking the heading point.

            Keeps the origin fixed at the phase-A pick and aims the base +X from
            that origin toward the current cursor.

            Args:
                cursor_doc (Rhino.Geometry.Point3d): the live cursor point.

            Returns:
                Rhino.Geometry.Transform or None: the base frame with +X toward
                the cursor, or None if the heading is degenerate.
            """
            heading_vec = Rhino.Geometry.Vector3d(
                cursor_doc.X - close_pt.X,
                cursor_doc.Y - close_pt.Y,
                cursor_doc.Z - close_pt.Z,
            )
            return _world_from_base_doc_xform(close_pt, normal, heading_vec)

        picker_b = dynamic_preview.TrackingGetPoint(conduit, _xform_phase_b)
        picker_b.SetCommandPrompt("Pick heading point (defines base +X)")
        picker_b.SetBasePoint(close_pt, True)
        if session_log.ask(picker_b) != Rhino.Input.GetResult.Point:
            return None, None, None, None
        heading_doc = picker_b.Point()

    base_origin_mm = _point_to_mm(close_pt)
    normal_v = np.array([normal.X, normal.Y, normal.Z], dtype=float)
    heading_mm = _point_to_mm(heading_doc)
    try:
        seed_base = _frame_from_origin_normal_heading(base_origin_mm, normal_v, heading_mm)
    except RuntimeError as exc:
        rs.MessageBox(str(exc), 0, "RSIKKeyframe")
        return None, None, None, None
    return base_origin_mm, normal_v, heading_mm, seed_base


# ---------------------------------------------------------------------------
# Interactive prompts
# ---------------------------------------------------------------------------


_BASE_SEARCH_KEY = "bar_joint:base_search_mode"
#: ``sc.sticky`` key: the last PostOptimize answer of the collision-options prompt.
_POST_OPTIMIZE_KEY = "bar_joint:post_optimize"
#: The BaseSearch answers of the collision-options prompt, in prompt order, and the mode each one is.
BASE_SEARCH_MODES = (("Single", "single"), ("Random", "sample"), ("Optimised", "optimise"))


def _ask_collision_options(env_count: int = 0, offer_base_search: bool = False):
    """Prompt for IK collision flags + the robot mesh display mode (+ the base search).

    Returns ``(collisions, mesh_mode)`` or ``None`` on cancel; with ``offer_base_search`` also a
    ``BaseSearch`` choice as a 3rd value, the mode of `_solve_chain_with_sampling` (``"single"`` /
    ``"sample"`` / ``"optimise"``, see ``BASE_SEARCH_MODES``), and a ``PostOptimize`` toggle as a 4th
    (bool, see `_post_optimize`). ``Collisions`` is one switch: on, every pair the core lists is checked
    (the robot against itself, its tools, the bars, the obstacles and the other robots).
    RSIKKeyframe and RSIKKeyframeAll both ask it here, so one answer means the same in both;
    the last answers are remembered for the session (first defaults: ``config.IK_BASE_SEARCH``,
    ``config.IK_POST_OPTIMIZE``).
    The `mesh_mode` toggle picks between ``ik_viz.MESH_MODE_VISUAL`` and
    ``MESH_MODE_COLLISION`` for the previews. The previous choice is
    cached in `sc.sticky` (via ik_viz.set_mesh_mode) so subsequent runs in
    the same session start with the user's last selection pre-toggled.
    """
    current_mesh_mode = ik_viz.get_mesh_mode()
    is_collision_default = current_mesh_mode == ik_viz.MESH_MODE_COLLISION

    go = Rhino.Input.Custom.GetOption()
    go.SetCommandPrompt(f"Collision options (env={env_count} bodies)")
    opt_collisions = Rhino.Input.Custom.OptionToggle(True, "Off", "On")
    opt_mesh = Rhino.Input.Custom.OptionToggle(is_collision_default, "Visual", "Collision")
    go.AddOptionToggle("Collisions", opt_collisions)
    go.AddOptionToggle("MeshMode", opt_mesh)
    modes = [mode for _name, mode in BASE_SEARCH_MODES]
    search_index, search_option, opt_post = None, None, None
    if offer_base_search:
        current = sc.sticky.get(_BASE_SEARCH_KEY, getattr(config, "IK_BASE_SEARCH", "optimise"))
        search_index = modes.index(current) if current in modes else modes.index("optimise")
        search_option = go.AddOptionList("BaseSearch", [name for name, _mode in BASE_SEARCH_MODES], search_index)
        opt_post = Rhino.Input.Custom.OptionToggle(
            bool(sc.sticky.get(_POST_OPTIMIZE_KEY, getattr(config, "IK_POST_OPTIMIZE", False))), "Off", "On")
        go.AddOptionToggle("PostOptimize", opt_post)
    go.AcceptNothing(True)
    while True:
        result = session_log.ask(go)
        if result == Rhino.Input.GetResult.Option:
            if search_option is not None and go.OptionIndex() == search_option:
                search_index = go.Option().CurrentListOptionIndex
            continue
        if result == Rhino.Input.GetResult.Nothing:
            mesh_mode = ik_viz.MESH_MODE_COLLISION if bool(opt_mesh.CurrentValue) else ik_viz.MESH_MODE_VISUAL
            ik_viz.set_mesh_mode(mesh_mode)
            if search_option is None:
                return bool(opt_collisions.CurrentValue), mesh_mode
            sc.sticky[_BASE_SEARCH_KEY] = modes[search_index]
            sc.sticky[_POST_OPTIMIZE_KEY] = bool(opt_post.CurrentValue)
            return bool(opt_collisions.CurrentValue), mesh_mode, modes[search_index], bool(opt_post.CurrentValue)
        return None


def _ask_accept(prompt="Accept this IK keyframe and save it on the bar", allow_accept=True):
    """Prompt the user to accept the current keyframe or retry / give up.

    Enter (accept-nothing) defaults to retrying the same base. When
    ``allow_accept`` is False the ``Accept`` option is hidden -- used on failure
    prompts where there is nothing to accept.

    Args:
        prompt (str): the command prompt text.
        allow_accept (bool): whether to offer the ``Accept`` option.

    Returns:
        str: one of ``"accept"`` / ``"retry_same_base"`` / ``"retry_new_base"``
        / ``"give_up"``.
    """
    go = Rhino.Input.Custom.GetOption()
    go.SetCommandPrompt(prompt)
    accept_idx = go.AddOption("Accept") if allow_accept else None
    retry_same_idx = go.AddOption("RetrySameBase")
    retry_new_idx = go.AddOption("RetryNewBase")
    give_up_idx = go.AddOption("GiveUp")
    go.SetCommandPromptDefault("RetrySameBase")
    go.AcceptNothing(True)
    while True:
        result = session_log.ask(go)
        if result == Rhino.Input.GetResult.Nothing:
            return "retry_same_base"
        if result == Rhino.Input.GetResult.Option:
            chosen = go.OptionIndex()
            if allow_accept and chosen == accept_idx:
                return "accept"
            if chosen == retry_same_idx:
                return "retry_same_base"
            if chosen == retry_new_idx:
                return "retry_new_base"
            if chosen == give_up_idx:
                return "give_up"
            continue
        return "give_up"


# ---------------------------------------------------------------------------
# * Planning on the core: process -> scene -> CompasFabMirror (plans); the scene, posed by a state, is drawn
# ---------------------------------------------------------------------------

#: The ik_viz layer, planning scene and acting robot this run's assembly previews use. Set by `_use_preview`; the
#: planner's states (its mirror's, synced with this scene) are drawn as this scene posed by them
#: (`process_planning.state_scene`).
_PREVIEW = {"layer": ik_viz.LAYER_KEY_ASSEMBLY, "scene": None, "robot": None}


def _use_preview(scene, robot_id, layer_key=ik_viz.LAYER_KEY_ASSEMBLY):
    """Draw this run's previews as `scene` with `robot_id` posed by the solver's states, on `layer_key`."""
    _PREVIEW.update(layer=layer_key, scene=scene, robot=robot_id)


def _draw_state(view, state, layer_key, mesh_mode):
    """Draw a solver's state: `view` (scene, robot id) posed by it (`process_planning.state_scene`)."""
    scene, robot_id = view
    ik_viz.update_state(process_planning.state_scene(scene, robot_id, state), robot_id=robot_id,
                        layer_key=layer_key, mesh_mode=mesh_mode)


@session_log.timed()
def _core_process(command):
    """The document as a schema 2 process, with the session's geometry cache; prints what was left out."""
    result = process_source.RhinoProcessSource(command, process_source.geometry_cache(sc.sticky)).build()
    for problem in result.problems:
        print(f"{command} (core): {problem}")
    return result.process


def _core_release_report(command, bar_id, held_bars=None):
    """Run the core release check for the holds released after `bar_id` (or `held_bars`); report-only."""
    try:
        process = _core_process(command)
        held = held_bars if held_bars is not None else process_planning.releases_after(process, f"bars/{bar_id}")
        failures = []
        for held_bar in held:
            verdict = process_planning.release_check(process, sc.sticky, held_bar)
            print(f"{command}: release check for held bar {held_bar}: {verdict}")
            if not verdict.startswith("OK"):
                failures.append(f"{held_bar}: {verdict}")
        if failures:
            rs.MessageBox("Release-time check flagged problems:\n\n" + "\n".join(failures), 0, command)
    except Exception as exc:  # noqa: BLE001 -- report-only: never lose an accepted keyframe to this
        session_log.caught(exc)
        print(f"{command}: release check skipped ({exc}).")


def _render_preview_pose(state, mesh_mode):
    """Render one solved keyframe pose on the cached preview meshes.

    Shared by the first assembled-pose preview and the ``TogglePose`` cycle in
    :func:`_ask_accept_with_pose_preview`. Draws the preview scene posed by
    ``state`` (a state of the mirror the solve ran on) and forces the chosen mesh
    mode (visual / collision) visible.

    Args:
        state (RobotCellState): The keyframe pose to show.
        mesh_mode (str): ``ik_viz.MESH_MODE_VISUAL`` or ``ik_viz.MESH_MODE_COLLISION``.

    Returns:
        None.
    """
    rs.EnableRedraw(False)
    try:
        _draw_state((_PREVIEW["scene"], _PREVIEW["robot"]), state, _PREVIEW["layer"], mesh_mode)
    finally:
        rs.EnableRedraw(True)
        sc.doc.Views.Redraw()


def _ask_accept_with_pose_preview(
    display_frames,
    render_fn,
    initial_index: int = 0,
    prompt: str = "Accept this IK keyframe and save it on the bar",
    back_label: str = None,
    allow_accept: bool = True,
    allow_optimize: bool = False,
):
    """Accept/retry prompt that also cycles through the solved keyframes.

    Behaves like :func:`_ask_accept` (Accept / RetrySameBase / RetryNewBase /
    GiveUp) but adds a ``TogglePose`` option -- also bound to Enter -- that steps
    through ``display_frames`` and re-renders each pose via ``render_fn`` without
    leaving the prompt. This mirrors RSShowIK's Enter-to-cycle behaviour so the
    user can inspect every keyframe (approach / assembled / retreat / home)
    before deciding, instead of only seeing the assembled pose.

    Args:
        display_frames (list): ``[(label, state), ...]`` keyframes to cycle.
        render_fn (callable): ``render_fn(state)`` -- pushes a state to the
            planner + Rhino preview (see :func:`_render_preview_pose`).
        initial_index (int): index of the pose the caller already rendered; the
            cycle continues from here so the first Enter advances to the next one.
        prompt (str): base command prompt; the current pose label is appended.
        back_label (str | None): when given (e.g. ``"BackToCandidates"``), this option
            replaces RetrySameBase and returns ``"back"``, and Esc returns ``"back"`` too:
            a preview opened from inside another prompt goes one level up.
        allow_accept (bool): False hides ``Accept``: the chain is shown, but cannot be saved.
        allow_optimize (bool): offer ``Optimize`` (returns ``"optimize"``): the caller post-optimises the chain on
            screen (`_post_optimize`) and opens the preview again.

    Returns:
        str: one of ``"accept"`` / ``"retry_same_base"`` / ``"retry_new_base"`` /
        ``"give_up"``, ``"optimize"`` with ``allow_optimize``, or ``"back"`` with ``back_label``.
    """
    idx = initial_index % len(display_frames)

    def _advance():
        """Step to the next keyframe, render it, and echo which one is showing."""
        nonlocal idx
        idx = (idx + 1) % len(display_frames)
        label, state = display_frames[idx]
        render_fn(state)
        print(f"RSIKKeyframe: previewing '{label}' keyframe.")

    while True:
        label = display_frames[idx][0]
        go = Rhino.Input.Custom.GetOption()
        go.SetCommandPrompt(f"{prompt} [now: {label}; Enter/TogglePose to cycle keyframes]")
        accept_idx = go.AddOption("Accept") if allow_accept else None
        optimize_idx = go.AddOption("Optimize") if allow_optimize else None
        toggle_idx = go.AddOption("TogglePose")
        retry_same_idx = go.AddOption(back_label or "RetrySameBase")
        retry_new_idx = go.AddOption("RetryNewBase")
        give_up_idx = go.AddOption("GiveUp")
        go.AcceptNothing(True)

        result = session_log.ask(go)
        if result == Rhino.Input.GetResult.Nothing:
            # Enter cycles to the next keyframe (RSShowIK parity).
            _advance()
            continue
        if result == Rhino.Input.GetResult.Option:
            chosen = go.OptionIndex()
            if allow_accept and chosen == accept_idx:
                return "accept"
            if allow_optimize and chosen == optimize_idx:
                return "optimize"
            if chosen == toggle_idx:
                _advance()
                continue
            if chosen == retry_same_idx:
                return "back" if back_label else "retry_same_base"
            if chosen == retry_new_idx:
                return "retry_new_base"
            if chosen == give_up_idx:
                return "give_up"
            continue
        return "back" if back_label else "give_up"


def _ask_reuse_saved_base():
    """Prompt 'Reuse saved base frame?' with [Reuse|NewPick|Flip]; default = Reuse.

    ``Flip`` stands the robot on the OTHER side of the bar. The side is normally
    decided for you by ``resolve_bar_heading`` (it averages the anchor insertion
    axes), and until now the only way to overrule it was to run RSIKKeyframeAll
    and use its FlipOne -- this is the single-bar equivalent.

    Returns:
        str: ``"reuse"`` / ``"new"`` / ``"flip"``, or ``None`` on Esc.
    """
    go = Rhino.Input.Custom.GetOption()
    go.SetCommandPrompt(
        "Saved base frame found on this bar; press Enter to reuse, or Flip to "
        "stand on the other side of the bar"
    )
    reuse_idx = go.AddOption("Reuse")
    new_idx = go.AddOption("NewPick")
    flip_idx = go.AddOption("Flip")
    go.AcceptNothing(True)
    while True:
        result = session_log.ask(go)
        if result == Rhino.Input.GetResult.Nothing:
            return "reuse"
        if result == Rhino.Input.GetResult.Option:
            chosen = go.OptionIndex()
            if chosen == reuse_idx:
                return "reuse"
            if chosen == new_idx:
                return "new"
            if chosen == flip_idx:
                return "flip"
            continue
        return None


def _ask_save_base_or_continue():
    """After the base pose is set, ask whether to solve IK now or just save + exit.

    This is the off-ramp for "indicate the base pose now, solve the keyframes
    later": the robot base frame has just been written on the bar, so choosing to
    stop here leaves that base on the bar and skips the slow IK chain solve (a later
    RSIKKeyframe offers to reuse it; RSIKKeyframeAll solves from it). Enter / the
    default is ``Continue`` so the normal solve path is unchanged for anyone who
    just presses Enter.

    ``Repick`` is the way back: the base you just placed is the one thing you
    cannot re-judge until you see the robot standing at it, and before this the
    only escape was Esc and re-running the whole command.

    Returns:
        str: ``"continue"`` to solve the IK chain in Rhino now, ``"save_and_exit"``
        to keep the already-saved base and stop, ``"repick"`` to go back and
        choose another base, or ``"cancel"`` on Esc.
    """
    go = Rhino.Input.Custom.GetOption()
    go.SetCommandPrompt(
        "Base frame set -- Continue to the in-Rhino IK solve, Repick the base, "
        "or save the base and exit (to solve the keyframes headlessly)"
    )
    continue_idx = go.AddOption("Continue")
    repick_idx = go.AddOption("Repick")
    save_exit_idx = go.AddOption("SaveBaseAndExit")
    go.SetCommandPromptDefault("Continue")
    go.AcceptNothing(True)
    while True:
        result = session_log.ask(go)
        if result == Rhino.Input.GetResult.Nothing:
            return "continue"
        if result == Rhino.Input.GetResult.Option:
            chosen = go.OptionIndex()
            if chosen == continue_idx:
                return "continue"
            if chosen == repick_idx:
                return "repick"
            if chosen == save_exit_idx:
                return "save_and_exit"
            continue
        return "cancel"


def _preview_robot_at_base(template_state, base_frame_mm, mesh_mode):
    """Render the dual-arm robot at `base_frame_mm` with the template's arm config.

    Cheap visualization for the reuse-base prompt: no IK, just the preview
    scene with the robot at the saved base. Caller is responsible for clearing
    via `ik_viz.end_session()`.
    """
    state = template_state.copy()
    support_ik.apply_base_frame_mm(state, base_frame_mm)
    _draw_state((_PREVIEW["scene"], _PREVIEW["robot"]), state, _PREVIEW["layer"], mesh_mode)


def _hide_inactive_tool_blocks(active_bar_id):
    """Hide every tool-instance whose joint isn't on `active_bar_id`. Returns
    a list of oids that were actually hidden (so caller can restore).
    """
    if not rs.IsLayer(config.LAYER_TOOL_INSTANCES):
        return []
    active_joint_ids = set()
    for layer in jnc.TOOL_BEARING_LAYERS:
        if not rs.IsLayer(layer):
            continue
        for oid in rs.ObjectsByLayer(layer) or []:
            if (
                rs.GetUserText(oid, jnc.UT_PARENT_BAR) == active_bar_id
                and rs.GetUserText(oid, jnc.UT_JOINT_ID)
            ):
                active_joint_ids.add(rs.GetUserText(oid, jnc.UT_JOINT_ID))
    hidden = []
    for oid in rs.ObjectsByLayer(config.LAYER_TOOL_INSTANCES) or []:
        jid = rs.GetUserText(oid, jnc.UT_JOINT_ID)
        if jid in active_joint_ids:
            continue
        if rs.IsObjectHidden(oid):
            continue
        if rs.HideObject(oid):
            hidden.append(oid)
    return hidden


def _show_objects(oids):
    """Un-hide every object id in ``oids`` (skipping ids that no longer exist).

    Args:
        oids (list): Rhino object ids to show, e.g. those returned by
            :func:`_hide_inactive_tool_blocks`. None is treated as empty.

    Returns:
        None.
    """
    for oid in oids or []:
        if rs.IsObject(oid):
            rs.ShowObject(oid)


# ---------------------------------------------------------------------------
# IK solving with base sampling
# ---------------------------------------------------------------------------


def _frame_mm_to_doc_marker(frame_mm):
    """Return ``(origin_doc, x_axis_doc, z_axis_doc)`` from a 4x4 mm frame.

    Origin is scaled into doc units; axes are unit vectors so they pass through
    untouched. Used to feed the IKSampleVizConduit which draws in doc units.
    """
    scale_from_mm = 1.0 / doc_unit_scale_to_mm()
    origin_doc = Rhino.Geometry.Point3d(
        float(frame_mm[0, 3]) * scale_from_mm,
        float(frame_mm[1, 3]) * scale_from_mm,
        float(frame_mm[2, 3]) * scale_from_mm,
    )
    x_axis_doc = Rhino.Geometry.Vector3d(
        float(frame_mm[0, 0]), float(frame_mm[1, 0]), float(frame_mm[2, 0])
    )
    z_axis_doc = Rhino.Geometry.Vector3d(
        float(frame_mm[0, 2]), float(frame_mm[1, 2]), float(frame_mm[2, 2])
    )
    return origin_doc, x_axis_doc, z_axis_doc


def _open_ik_sample_viz(seed_base_frame_mm, sample_radius_mm, clip_curves=None,
                        robot_meshes=None):
    """Create + enable an IK-sampling viz conduit and draw the seed marker + circle.

    Draws seed origin + X-axis arrow + sampling circle in the seed's tangent plane
    immediately; the solver loop then pushes ghost-robot xforms and per-attempt
    markers through the returned conduit.

    Unlike a ``with`` context, the conduit is NOT auto-disabled -- the caller owns
    its lifetime and must call :func:`_close_ik_sample_viz`. This lets the circle,
    the per-attempt sample markers, and the seed/sample X-axis arrows stay visible
    AFTER the solve finishes (through the accept/retry prompt) so the user can see
    which bases were tried, instead of them vanishing the instant the solve returns.

    Redraw is forced on so the conduit renders even when the surrounding command has
    suspended redraws; the caller restores the redraw state.

    Args:
        seed_base_frame_mm (np.ndarray): 4x4 mm base frame the search starts at.
        sample_radius_mm (float): the sampling circle's radius.
        clip_curves (dict | None): precomputed reach-clip polygons.
        robot_meshes (list | None): the ghost robot's link meshes at zero
            config; ``None`` uses the assembly robot's (the support flow
            passes its own robot's meshes instead).
    """
    rs.EnableRedraw(True)
    if robot_meshes is None:
        # Via the shared helper so any active context previews (frozen holding
        # robots) survive the harvest's cache-layer hide.
        robot_meshes = _bake_robot_meshes_at_zero()
    scale_from_mm = 1.0 / doc_unit_scale_to_mm()
    arrow_len_mm = max(50.0, 0.4 * float(sample_radius_mm))
    origin_doc, x_axis_doc, z_axis_doc = _frame_mm_to_doc_marker(seed_base_frame_mm)
    conduit = dynamic_preview.IKSampleVizConduit(robot_meshes, alpha=0.35)
    conduit.Enabled = True
    conduit.set_seed_and_circle(
        origin_doc,
        x_axis_doc,
        z_axis_doc,
        float(sample_radius_mm) * scale_from_mm,
        arrow_len_mm * scale_from_mm,
        clip_curves=clip_curves,
        tol=sc.doc.ModelAbsoluteTolerance,
    )
    return conduit


def _close_ik_sample_viz(conduit):
    """Disable a conduit opened by :func:`_open_ik_sample_viz` (no-op if ``None``)."""
    if conduit is not None:
        conduit.Enabled = False
        sc.doc.Views.Redraw()


def _snap_to_brep(brep, origin_mm):
    """Project a millimeter point onto the closest point of a brep.

    Args:
        brep (Rhino.Geometry.Brep): the surface to snap onto.
        origin_mm (np.ndarray): the point (mm) to project.

    Returns:
        tuple: ``(snapped_origin_mm, normal)`` where ``snapped_origin_mm`` is a
        length-3 mm array and ``normal`` is the surface normal there as a
        length-3 array; ``(None, None)`` if no closest point was found.
    """
    scale_from_mm = 1.0 / doc_unit_scale_to_mm()
    pt_doc = Rhino.Geometry.Point3d(*(origin_mm * scale_from_mm))
    close_pt, normal = _closest_point_on_brep(brep, pt_doc)
    if close_pt is None:
        return None, None
    return _point_to_mm(close_pt), np.array([normal.X, normal.Y, normal.Z], dtype=float)


def _reach_inputs(urdf, ordered):
    """What `reach_check.out_of_reach` needs for a chain: each arm's reach and the flange targets, or ({}, {}).

    Args:
        urdf: The robot's URDF, or None for no reach check.
        ordered (list): ``[(role, movement), ...]`` with ``target_ee_frames`` {"left", "right"} in metres.
    """
    if urdf is None:
        return {}, {}
    try:
        reach = {side: reach_check.arm_reach(urdf, f"{side}_ur_arm_tool0") for side in ("left", "right")}
        targets = {role: {side: tuple(frame.point) for side, frame in (movement.target_ee_frames or {}).items()}
                   for role, movement in ordered}
    except Exception as exc:  # noqa: BLE001 -- the check is a shortcut: without it the solver decides
        session_log.caught(exc)
        print(f"RSIKKeyframe: reach check unavailable ({type(exc).__name__}: {exc}).")
        return {}, {}
    return reach, targets


_WRIST_REACH_KEY = "bar_joint:base_search_reach"


def _optimised_bases(planner, movements, brep_id, urdf, seed_base_frame_mm, *,
                     soups=None, command="RSIKKeyframe"):
    """Base frames proposed by `core.base_search` for this chain on one WalkableGround brep, cheapest first.

    Args:
        planner: The lent planner (collision checks of the robot at home).
        movements (dict): ``{"M1": .., "M2": .., "M3": .., "M4": ..}`` from ``process_planning.keyframe_movements``.
        brep_id: The WalkableGround brep the bases stand on; not read when ``soups`` is given.
        urdf: The robot's URDF.
        seed_base_frame_mm (np.ndarray): The picked base; the search stays within
            ``config.IK_BASE_SAMPLE_RADIUS`` of it and ``config.IK_BASE_SEARCH_FACING_DEG`` of its heading.
        soups (list | None): The ground as triangle soups, in place of ``brep_id`` (RSIKKeyframeAll has a
            bar's grounds in this form already).
        command (str): The command name the progress lines start with.

    Returns:
        iterator: 4x4 mm base frames; each ``next`` runs the search for one more.
    """
    from core import base_region  # noqa: PLC0415

    # The reach search takes about a second and module reloads drop its cache: keep it for the session.
    path = os.path.abspath(str(urdf))
    key = (path, os.stat(path).st_mtime_ns)
    cache = sc.sticky.setdefault(_WRIST_REACH_KEY, {})
    if key not in cache:
        cache.clear()
        cache[key] = {side: base_region.wrist_reach(path, f"{side}_ur_arm_tool0") for side in ("left", "right")}
    targets = {role: {side: _dual_arm_ik_module.frame_to_m_matrix(frame)
                      for side, frame in (movements[role].target_ee_frames or {}).items()}
               for role in ("M1", "M2", "M3")}
    limits = base_region.constraints(cache[key], targets)
    walkable = rhino_walkable_ground._walkable_np
    if soups is None:
        soups = [walkable._mesh_to_soup(rhino_walkable_ground.brep_to_compas_mesh(brep_id))]
    near_m = float(config.IK_BASE_SEARCH_CLEARANCE_MM) / 1000.0
    trace = base_search.Trace()
    base_search_viz.show(trace)  # DEBUG view (config.DEBUG_BASE_SEARCH_TRACE); switched off when the command ends
    check = base_search.HomeCheck(planner, movements, near_m)
    return base_search.proposals(
        soups, limits, check,
        lambda point_mm: walkable.closest_point_on_meshes(soups, point_mm),
        step_mm=float(config.IK_BASE_SEARCH_STEP_MM), yaw_steps=int(config.IK_BASE_SEARCH_YAW_STEPS),
        prefer=float(config.IK_BASE_SEARCH_PREFERRED_EXTENSION), near_m=near_m,
        weight=float(config.IK_BASE_SEARCH_CLEARANCE_WEIGHT), spacing_mm=float(config.IK_BASE_SEARCH_SPACING_MM),
        max_checks=int(config.IK_BASE_SEARCH_MAX_CHECKS), refine_evals=int(config.IK_BASE_SEARCH_REFINE_EVALS),
        seed_frame_mm=seed_base_frame_mm, radius_mm=float(config.IK_BASE_SAMPLE_RADIUS),
        facing_range=float(np.radians(config.IK_BASE_SEARCH_FACING_DEG)),
        headings_per_cell=int(getattr(config, "IK_BASE_SEARCH_HEADINGS_PER_CELL", 1)), free=check.free,
        drive_mm=float(getattr(config, "IK_BASE_SEARCH_DRIVE_MM", 0.0)),
        log=lambda line: print(f"{command}: {line}"), trace=trace,
    )


_SLOW_IK_WARNED_KEY = "bar_joint:slow_ik_warned"


def warn_slow_ik_backend(command):
    """Say that IK runs on the slow fallback solver: a line on every run, a message box once per session."""
    if config.IK_BACKEND == "ssik":
        return
    # getattr: a Rhino session started before this attribute existed still holds the old module.
    why = getattr(rhino_env, "ik_fallback_reason", "") or "HUSKY_IK_BACKEND=gradient is set"
    print(f"{command}: WARNING: IK runs on the slow 'gradient' solver ({why}). Each failed base takes ~20 s and "
          "InspectCandidates is not offered. Set up ssik: README, 'Analytical IK solver (ssik)'.")
    if not sc.sticky.get(_SLOW_IK_WARNED_KEY):
        sc.sticky[_SLOW_IK_WARNED_KEY] = True
        rs.MessageBox(
            "IK is running on the slow fallback solver ('gradient'), not ssik.\n\n"
            f"Reason: {why}.\n\n"
            "Expect about 20 s per failed robot base, more failures, and no InspectCandidates option.\n"
            "Setup: README, section 'Analytical IK solver (ssik)'.", 48, command)


def _certify(planner, movements, solved, base_mm, *, parts, robot_id, command="RSIKKeyframe", run=None):
    """Measure and print how far the drive may miss a solved base before its arm poses fail; always, after every solve.

    CheckIK's tolerance (`ik_check.chain_tolerance`, 5 to 10 s), for the chain about to be shown or saved. It only tells:
    a small margin is a warning, not a refusal.

    Returns:
        float | None: The margin in sigmas (capped at `base_tolerance.K_MAX`), None when it could not be measured.
    """
    started = time.perf_counter()
    try:
        with session_log.step("certify the base"):
            result, sigma, why = ik_check.chain_tolerance(
                planner, sc.sticky, robot_id, movements, parts.scenes,
                {role: solved[role].robot_configuration.copy() for role in base_nudge.ROLES}, base_mm, parts.home,
                log=lambda line: print(f"{command}: {line}"))
    except Exception as exc:  # noqa: BLE001 -- never lose a solved chain to its measurement
        session_log.caught(exc)
        print(f"{command}: the base's margin could not be measured ({type(exc).__name__}: {exc}).")
        return None
    warn = float(config.BASE_TOLERANCE_WARN_SIGMA)
    print(f"{command}: {'WARNING: small margin' if result.k < warn else 'margin'}: the base may miss its spot by "
          f"{base_tolerance.words(result.k, sigma)}" + (f"; just outside it, {why}" if why else "") + ".")
    if run is not None:
        run.margin(result, why, time.perf_counter() - started)
    return float(result.k)


def _margin_note(sigmas) -> str:
    """A margin for a preview prompt, e.g. "; margin 0.3 sigma, under 2"; "" when there is none."""
    if sigmas is None:
        return ""
    warn = float(config.BASE_TOLERANCE_WARN_SIGMA)
    return (f"; margin {'at least ' if sigmas >= base_tolerance.K_MAX else ''}{sigmas:.1f} sigma"
            + (f", under {warn:.0f}" if sigmas < warn else ""))


#: `_solve_chain_ranked`'s reasons in words, for the JSON log.
_WHY_WORDS = {"tight": "wrist 1 too close to its tool", "close": "too little clearance", "collides": "overlaps",
              "reach": "no chain", "fixed": "a tool at its target overlaps something"}


@session_log.timed()
def _solve_chain_with_sampling(planner, movements, seed_base_frame_mm,
                               brep_id, heading_mm, collisions,
                               viz=None, urdf=None, base_search="single", soups=None, command="RSIKKeyframe",
                               *, scene, robot_id, tight_out=None, process=None, bar=None, post_optimize=False,
                               tried_out=None, chain_cache=None, margin_out=None):
    """Solve the M1->M2->M3 IK chain at the bases that ``base_search`` gives, until one works.

    The ONE base search of both RSIKKeyframe and RSIKKeyframeAll (``BaseSearch`` in
    `_ask_collision_options`): ``"single"`` tries the seed only; ``"sample"`` the seed, then
    ``config.IK_BASE_SAMPLE_MAX_ITER`` random bases around it; ``"optimise"`` up to
    ``config.IK_BASE_SEARCH_MAX_PROPOSALS`` bases from `core.base_search`, the first one optimised from the
    seed; the arms are not tried at the seed itself. The chain solve is the yes / no on each.
    ``"single"`` is how a user keeps their own base: it is not moved to resolve collisions, and a base without a
    straight way out is only warned about.

    A base frame is accepted only when the WHOLE chain solves (approach ->
    assembled -> retreat) and, with collisions checked, every pose of it keeps wrist 1
    ``config.OWN_TOOL_MIN_GAP_M`` from the tool on that arm (`_own_tool_check`): a chain
    that solves with wrist 1 too close fails at that base, as one that collides. The chain itself is solved by
    ``husky_assembly_tamp.keyframe.ik_keyframe.solve_keyframe_chain`` -- one place, shared with the
    headless test. This wrapper only adds the Rhino-specific base search: try the
    seed base, then sample offsets on the WalkableGround brep and re-snap each.

    If ``brep_id`` is None (reuse-saved-base path, RSIKKeyframeAll) the search
    stands its bases on the WalkableGround nearest the seed (or on ``soups``).

    When ``viz`` is an ``IKSampleVizConduit`` (see ``core.dynamic_preview``), the
    ghost robot is positioned at each attempt's base frame before the IK call,
    and a failed/succeeded sample marker is appended after each attempt (idx 0,
    the seed, is omitted because the seed marker already covers it).

    Args:
        planner: the dual-arm planner.
        movements (dict): ``{"M1": .., "M2": .., "M3": ..}`` from
            ``process_planning.keyframe_movements``.
        seed_base_frame_mm (np.ndarray): 4x4 mm base frame to try first.
        brep_id: WalkableGround brep oid the samples snap to, or None to disable
            sampling.
        heading_mm (np.ndarray): heading point (mm) the sampled frames keep their
            +X toward.
        collisions (bool): check collisions (the Collisions option).
        viz: optional ``IKSampleVizConduit`` for live base-sampling visualization
            (ghost robot + per-attempt markers), or None to disable it.
        urdf: the robot's URDF; when given, a base whose arms cannot reach the
            flange targets by distance alone (``core.reach_check``) is skipped
            without calling the solver.
        base_search (str): ``"single"``, ``"sample"`` or ``"optimise"`` (see above).
        soups (list | None): the ground as triangle soups, in place of ``brep_id`` for the
            optimised search (RSIKKeyframeAll). Without ``brep_id`` the random samples stand on
            the WalkableGround nearest the seed.
        command (str): the command name the search's progress lines start with.
        scene: the bar's J_transfer scene, which the wrist 1 check is synced with.
        robot_id (str): the solved robot, e.g. "robots/cindy".
        tight_out (list | None): gets the label of each base ("seed", "optimised 2") whose chain solved but
            brought wrist 1 too close to its tool, so the caller can say why the search failed.
        process, bar: the document as a process and the bar ("bars/B12"). Given, with collisions checked:
            every base is first checked with the arms at home, where the way home ends
            (`process_planning.home_check`, the monitor's pose and world); with the ssik backend too, each base
            is solved by `_solve_chain_ranked` (every IK branch, most clearance first, every pair at least
            ``config.BASE_NUDGE_CLEARANCE_M``; it may move the base to reach that) instead of tamp's greedy
            `solve_keyframe_chain`, which stays for the gradient backend and for collisions off.
        post_optimize (bool): the PostOptimize toggle: `_post_optimize` then moves the base of the chain that solved
            as ResolveCollision does. The base returned is then the moved one. Not with ``"single"``.
        tried_out (list | None): gets ``(label, base frame)`` of every base tried, in order, the seed first (also
            the ones skipped as out of reach or with the arms at home hitting something), for InspectCandidates.
        chain_cache (dict | None): InspectCandidates' cache: the ranked solve puts each base's chains there.
        margin_out (list | None): gets the certified margin of the base handed back, in sigmas (`_certify`), or None
            when it could not be measured. Nothing with collisions off.

    Returns:
        tuple: ``(solved_states, used_base_frame_mm)`` on success where
        ``solved_states`` is ``{"M1": state, "M2": state, "M3": state}``, or
        ``(None, None)`` if no sampled base solves the whole chain.
    """
    check_collision = bool(collisions)
    ranked = process is not None and check_collision and config.IK_BACKEND == "ssik"
    rejected = []  # the bases whose chain solved with wrist 1 too close
    # * Built once for the whole search: the scenes, arm groups and home check every base shares (`_nudge_parts`).
    shared = SimpleNamespace(parts=None, process=process, bar=bar, robot_id=robot_id)
    home = _nudge_parts(planner, shared, movements).home if process is not None and check_collision else None
    # * Each base's chains, clearest first (the ranked solve fills it): InspectCandidates and the JSON log show them.
    chain_cache = {} if chain_cache is None else chain_cache

    # * The optional JSON log (config.IK_JSON_LOG): one line for this bar, written in the `finally` below.
    run = ik_json_log.Run(getattr(config, "IK_JSON_LOG", False), command, bar, base_search=base_search,
                          post_optimize=bool(post_optimize), collisions=check_collision, ranked=ranked)

    ordered = [("M1", movements["M1"]), ("M2", movements["M2"]), ("M3", movements["M3"])]
    reach, flange_targets = _reach_inputs(urdf, ordered)

    def _attempts():
        """(label, base frame) in the order to try: the optimised bases; or the seed, then random samples if asked."""
        optimise = base_search == "optimise" and urdf is not None
        if not optimise:
            yield "seed", seed_base_frame_mm
        if base_search not in ("sample", "optimise"):
            return
        ground_id = brep_id
        if ground_id is None and (soups is None or base_search == "sample"):
            # A reused (or batch-placed) base comes without its ground: the WalkableGround it stands on.
            ground_id = _resolve_sampling_brep_for_base(seed_base_frame_mm, None)
            if ground_id is None and soups is None:
                print(f"{command}: no WalkableGround under the base; trying the seed base frame only.")
                if optimise:
                    yield "seed", seed_base_frame_mm
                return
        if optimise:
            # Built lazily: each proposal costs planner collision checks, and the first often solves.
            try:
                found = _optimised_bases(planner, movements, ground_id, urdf, seed_base_frame_mm,
                                         soups=soups, command=command)
                for number in range(1, int(config.IK_BASE_SEARCH_MAX_PROPOSALS) + 1):
                    with session_log.step("base_search proposal", str(number)):
                        frame = next(found, None)
                    if frame is None:
                        break
                    yield f"optimised {number}", frame
                return
            except Exception as exc:  # noqa: BLE001 -- fall back to the random samples below
                session_log.caught(exc)
                print(f"{command}: optimised base search failed ({type(exc).__name__}: {exc}); "
                      "trying the seed and bases at random instead.")
                yield "seed", seed_base_frame_mm
        if ground_id is None:
            print(f"{command}: random base samples need a WalkableGround brep; trying the seed base frame only.")
            return
        brep = _as_brep(ground_id)
        sample_heading_mm = heading_mm if heading_mm is not None else _heading_mm_from_base_frame(seed_base_frame_mm)
        count = int(config.IK_BASE_SAMPLE_MAX_ITER)
        for number, offset in enumerate(_sample_base_offsets(count, config.IK_BASE_SAMPLE_RADIUS), start=1):
            sample_origin_mm = seed_base_frame_mm[:3, 3] + offset
            snapped_origin, normal = _snap_to_brep(brep, sample_origin_mm)
            if snapped_origin is None:
                continue
            try:
                yield (f"sample {number}/{count}",
                       _frame_from_origin_normal_heading(snapped_origin, normal, sample_heading_mm))
            except RuntimeError:
                continue

    # Force redraws on while the viz is driving the ghost preview; many callers
    # wrap this function in `rs.EnableRedraw(False)` which otherwise would
    # short-circuit `sc.doc.Views.Redraw()` from the conduit's setters.
    prev_redraw = rs.EnableRedraw(True) if viz is not None else None

    total = 0
    skipped = 0
    homeless = 0  # bases where the arms at home would hit something
    boxed_in = 0  # bases she could not drive straight out of
    try:
        for idx, (label, base_frame) in enumerate(_attempts()):
            total = idx + 1
            if tried_out is not None:
                tried_out.append((label, np.array(base_frame, dtype=float)))
            run.base(label, base_frame)
            origin = base_frame[:3, 3]
            print(
                f"RSIKKeyframe: trying base frame ({label}) "
                f"at ({origin[0]:.1f}, {origin[1]:.1f}, {origin[2]:.1f}) mm ..."
            )
            if viz is not None:
                viz.set_ghost_xform(np_mm_to_xform(base_frame))
            too_far = reach_check.out_of_reach(base_frame, reach, flange_targets) if reach else []
            if too_far:
                print(f"RSIKKeyframe: [x] base frame ({label}) skipped, out of reach: {'; '.join(too_far)}.")
                run.outcome("out of reach", "; ".join(too_far))
                if viz is not None and label != "seed":
                    sample_origin_doc, sample_x_doc, _z = _frame_mm_to_doc_marker(base_frame)
                    viz.add_tried(sample_origin_doc, sample_x_doc, success=False)
                skipped += 1
                continue
            # * The arms at home, where the way home ends: the monitor's pose and world (`process_planning.home_check`).
            try:
                home_clear = home is None or home(base_frame) is not None
            except Exception as exc:  # noqa: BLE001 -- this base fails; the search goes on
                session_log.caught(exc)
                print(f"{command}: [x] base frame ({label}): the arms at home could not be checked "
                      f"({type(exc).__name__}: {exc}).")
                home_clear = False
            if not home_clear:
                print(f"{command}: [x] base frame ({label}) skipped: with the arms at home the robot would hit "
                      "something there.")
                homeless += 1
                run.outcome("arms at home hit something")
                if viz is not None and label != "seed":
                    sample_origin_doc, sample_x_doc, _z = _frame_mm_to_doc_marker(base_frame)
                    viz.add_tried(sample_origin_doc, sample_x_doc, success=False)
                continue
            # * A straight way out, backward or forward (config.IK_BASE_SEARCH_DRIVE_MM): she drives in and out by it.
            boxed = home is not None and not shared.parts.way_out(base_frame)
            if boxed and base_search == "single":
                print(f"{command}: WARNING: no straight way out of your base: she hits something within "
                      f"{float(config.IK_BASE_SEARCH_DRIVE_MM):.0f} mm both backward and forward.")
            elif boxed:
                print(f"{command}: [x] base frame ({label}) skipped: no straight way out, she hits something within "
                      f"{float(config.IK_BASE_SEARCH_DRIVE_MM):.0f} mm both backward and forward.")
                boxed_in += 1
                run.outcome("no straight way out")
                if viz is not None and label != "seed":
                    sample_origin_doc, sample_x_doc, _z = _frame_mm_to_doc_marker(base_frame)
                    viz.add_tried(sample_origin_doc, sample_x_doc, success=False)
                continue
            solved, chain, too_close = None, None, False
            if ranked:
                tried_key = np.asarray(base_frame, dtype=float).tobytes()  # ? the solve may hand back a moved base
                try:
                    with session_log.step("solve chain ranked", label):
                        solved, chain, base_frame, why = _solve_chain_ranked(
                            planner, movements, base_frame, process=process, bar=bar, robot_id=robot_id, scene=scene,
                            brep_id=brep_id, command=command, shared=shared, cache=chain_cache,
                            move=base_search != "single")
                    too_close = why == "tight"
                    run.outcome("solved" if solved is not None else _WHY_WORDS.get(why, why),
                                chains=chain_cache.get(tried_key, ([],))[0], band=shared.parts.band)
                except Exception as exc:  # noqa: BLE001 -- this base fails; the search goes on
                    session_log.caught(exc)
                    print(f"{command}: [x] the chain solve at base frame ({label}) failed ({type(exc).__name__}: "
                          f"{exc}).")
            else:
                with session_log.step("solve_keyframe_chain", label):
                    solved = ik_keyframe.solve_keyframe_chain(
                        planner,
                        ordered,
                        base_frame,
                        check_collision=check_collision,
                        verbose_pairs=check_collision,
                        # The ssik backend orders cold candidate pairs by distance to
                        # home; the solver takes it as an explicit argument now.
                        home_conf_12=config.HUSKY_DUAL_ARM_HOME_CONF_12,
                    )
                # * Wrist 1 against its own tool: an error, as a collision (config.OWN_TOOL_MIN_GAP_M).
                if solved is not None and check_collision:
                    tight = _own_tool_check(command, scene, robot_id, solved)
                    too_close = tight is None or bool(tight)
                run.outcome(_WHY_WORDS["tight"] if too_close else "solved" if solved is not None else "no chain")
            if viz is not None and label != "seed":
                sample_origin_doc, sample_x_doc, _z = _frame_mm_to_doc_marker(base_frame)
                viz.add_tried(sample_origin_doc, sample_x_doc, success=solved is not None and not too_close)
            if too_close:
                print(f"{command}: [x] chain solved on attempt {idx + 1} ({label}), but wrist 1 is too close to its "
                      "tool: not accepted.")
                rejected.append(label)
                continue
            if solved is not None:
                print(
                    f"RSIKKeyframe: [OK] M1->M2->M3 IK chain solved on attempt {idx + 1} ({label})."
                )
                solved_at = base_frame  # before the post-optimise
                if post_optimize and ranked and base_search != "single":  # ? "single" keeps the user's base
                    try:
                        solved, base_frame = _post_optimize(
                            planner, movements, solved, base_frame, process=process, bar=bar, robot_id=robot_id,
                            scene=scene, brep_id=brep_id, chain=chain, command=command, run=run)
                    except Exception as exc:  # noqa: BLE001 -- never lose a solved chain to the post-optimise
                        session_log.caught(exc)
                        print(f"{command}: post-optimise failed ({type(exc).__name__}: {exc}); keeping the solved "
                              "chain.")
                run.solved(solved, base_frame, solved_at)
                if process is not None and check_collision:
                    sigmas = _certify(planner, movements, solved, base_frame, parts=shared.parts, robot_id=robot_id,
                                      command=command, run=run)
                    if margin_out is not None:
                        margin_out.append(sigmas)
                return solved, base_frame
            print(f"RSIKKeyframe: [x] chain IK failed on attempt {idx + 1} ({label}).")
    finally:
        run.write()
        if prev_redraw is not None:
            rs.EnableRedraw(prev_redraw)
    if tight_out is not None:
        tight_out.extend(rejected)
    if rejected:
        print(f"{command}: [X] at {len(rejected)} base(s) ({', '.join(rejected)}) the chain solved, but wrist 1 came "
              f"within {1000.0 * float(config.OWN_TOOL_MIN_GAP_M):.1f} mm of its tool. RSIKKeyframe's "
              "InspectCandidates > ResolveCollision moves the base until wrist 1 keeps the gap.")
    if not total:
        print(f"{command}: [X] no base to try the arms at: every one near the picked base collides with the arms at home, "
              "is out of reach or has no straight way out. Pick another base.")
    elif skipped == total:
        print(
            f"RSIKKeyframe: [X] all {total} base frame(s) are out of the arms' reach: "
            "pick a base closer to the bar (inside the reach spheres)."
        )
    else:
        print(
            f"RSIKKeyframe: [X] chain IK failed for all {total} attempt(s)"
            + (f" ({skipped} skipped as out of reach)" if skipped else "")
            + (f" ({homeless} skipped: the arms at home would hit something there)" if homeless else "")
            + (f" ({boxed_in} skipped: no straight way out)" if boxed_in else "")
            + ". Consider raising IK_BASE_SEARCH_MAX_PROPOSALS (optimised search) or "
            "IK_BASE_SAMPLE_RADIUS / IK_BASE_SAMPLE_MAX_ITER (random samples) in config.py."
        )
    return None, None


# ---------------------------------------------------------------------------
# Split user-text writers (one logical concept per key)
# ---------------------------------------------------------------------------


def _build_group_pair(state, rcell):
    """Extract the left + right arm joint configs from a cell state.

    Args:
        state (RobotCellState): the solved cell state to read joint values from.
        rcell (RobotCell): used to name the per-group joints.

    Returns:
        dict: ``{"left": <left group config>, "right": <right group config>}``.
    """
    return {
        "left": dual_arm_ik.extract_group_config(state, config.LEFT_GROUP, rcell),
        "right": dual_arm_ik.extract_group_config(state, config.RIGHT_GROUP, rcell),
    }


def _write_assembly_base_frame(bar_oid, base_frame_mm):
    """Save the robot base frame on the bar as JSON user-text.

    Args:
        bar_oid: Rhino object id of the bar curve.
        base_frame_mm (np.ndarray): 4x4 mm base frame stored under
            ``config.KEY_ASSEMBLY_BASE_FRAME``.

    Returns:
        None.
    """
    keyframe_store.write_assembly_base_frame(bar_oid, base_frame_mm)
    print(f"RSIKKeyframe: saved '{config.KEY_ASSEMBLY_BASE_FRAME}' on bar.")


def _write_assembly_keyframes(bar_oid, approach_state, assembled_state, retreat_state, rcell):
    """Write the three solved keyframes (approach / assembled / retreat) on the bar.

    Each is the per-arm joint config extracted from the corresponding solved
    movement state: ``approach`` = M1's solution, ``assembled`` = M2's, ``retreat``
    = M3's. ``core.process_source`` reads them into the process's targets.

    Args:
        bar_oid: Rhino object id of the bar curve.
        approach_state, assembled_state, retreat_state (RobotCellState): the
            solved M1 / M2 / M3 states from ``ik_keyframe.solve_keyframe_chain``.
        rcell (RobotCell): used to name the per-group joints.

    Returns:
        None.
    """
    keyframe_store.write_assembly_keyframes(bar_oid, _build_group_pair(approach_state, rcell),
                                            _build_group_pair(assembled_state, rcell),
                                            _build_group_pair(retreat_state, rcell))
    print(
        f"RSIKKeyframe: saved '{config.KEY_ASSEMBLY_IK_APPROACH}' + "
        f"'{config.KEY_ASSEMBLY_IK_ASSEMBLED}' + '{config.KEY_ASSEMBLY_IK_RETREAT}' on bar."
    )


def _read_saved_assembly_base_frame(bar_oid):
    """Return previously-saved base frame as a 4x4 np.ndarray (mm), or None (missing or broken)."""
    return keyframe_store.read_assembly_base_frame(bar_oid)


def _heading_mm_from_base_frame(base_frame_mm):
    """Reconstruct a 'heading point' (origin + 100mm * X-axis) from a saved base frame.

    Used so the sampling code in `_solve_chain_with_sampling` (which derives the
    base X from `heading - origin`) keeps the same X direction across reuse.
    """
    origin = np.asarray(base_frame_mm[:3, 3], dtype=float)
    x_axis = np.asarray(base_frame_mm[:3, 0], dtype=float)
    return origin + 100.0 * x_axis


def _collect_target_context(
    target_bar_id,
    left_tool_oid,
    right_tool_oid,
):
    """Focus the canvas on the target bar and read its two tool0 frames.

    Colors the sequence up to this bar (hiding unbuilt bars), hides tool blocks
    that belong to other bars, and reads each placed tool block instance's world
    transform -- which is tool0 (the flange frame) at the assembled pose.

    Args:
        target_bar_id (str): the bar being assembled.
        left_tool_oid: Rhino object id of the left-arm tool block instance.
        right_tool_oid: Rhino object id of the right-arm tool block instance.

    Returns:
        tuple: ``(extra_hidden_tools, tool0_left_final, tool0_right_final)`` where
        ``extra_hidden_tools`` is the list of tool oids hidden (for restore) and
        the two tool0 values are 4x4 mm matrices.
    """
    # ---- UX: focus the canvas on this bar (hide unbuilt + inactive tools).
    show_sequence_colors(target_bar_id, show_unbuilt=False)
    extra_hidden_tools = _hide_inactive_tool_blocks(target_bar_id)

    # tool0 (flange frame) IS the tool block instance world transform.
    tool0_left_final = block_instance_xform_mm(left_tool_oid)
    tool0_right_final = block_instance_xform_mm(right_tool_oid)
    print(
        f"RSIKKeyframe: target Ln bar = {target_bar_id} "
        f"(left tool = {rs.BlockInstanceName(left_tool_oid)}, "
        f"right tool = {rs.BlockInstanceName(right_tool_oid)})."
    )
    return extra_hidden_tools, tool0_left_final, tool0_right_final


def _resolve_seed_base_frame(
    template_state,
    saved_base,
    seed_base_frame,
    brep_id,
    heading_mm,
    allow_saved_base_prompt,
    reach_meshes=None,
    bar_oid=None,
    bar_id=None,
    joint_a_mm=None,
    joint_b_mm=None,
):
    """Decide which robot base frame to seed the IK solve with.

    Called once per loop turn in ``main``. If a base frame is already in
    hand it is passed straight back. Otherwise this offers to reuse a base
    frame saved on the bar (with a cheap robot preview at that frame), and
    failing that, walks the user through picking a fresh base origin and
    heading on the WalkableGround brep.

    Args:
        template_state: Neutral cell state copied for the reuse-base preview.
        saved_base: Base frame previously stored on the bar as a 4x4 numpy
            matrix (mm), or None if the bar has no saved frame.
        seed_base_frame: Base frame already chosen this run as a 4x4 numpy
            matrix (mm), or None to resolve a new one.
        brep_id: WalkableGround brep object id that base sampling snaps to,
            or None when sampling should stay disabled (reuse path).
        heading_mm: Heading point (mm) defining the base +X direction, or
            None to derive it during this call.
        allow_saved_base_prompt: When True, offer to reuse ``saved_base``;
            set False on retries so the prompt does not reappear.
        reach_meshes: Arm reach-volume spheres shown with the ghost robot
            during the pick (see :func:`_reach_sphere_meshes`).
        bar_oid: The bar centerline curve id, needed only by the ``Flip``
            answer to re-place the base on the other side. Omit and Flip
            degrades to a normal new pick.
        bar_id (str): The bar id, same purpose as *bar_oid*.
        joint_a_mm, joint_b_mm: The two anchor-joint centers (mm), used to
            re-draw the guide lines on the flipped side.

    Returns:
        The tuple ``(seed_base_frame, brep_id, heading_mm,
        allow_saved_base_prompt)`` once a base frame is resolved, or None if
        the user cancelled at the reuse prompt or the walkable-ground pick.
    """
    if seed_base_frame is not None:
        return seed_base_frame, brep_id, heading_mm, allow_saved_base_prompt

    if allow_saved_base_prompt and saved_base is not None:
        # Default mesh-mode for the preview matches the user's last choice.
        preview_mode = ik_viz.get_mesh_mode()
        # Flip does NOT leave this prompt: it moves the candidate base to the
        # other side, redraws the ghost + guides there, and asks again -- so you
        # can look at both sides before committing, and a second Flip puts you
        # back. `flip_state` is what makes that toggle: the base is always
        # re-derived from the bar, never mirrored from the previous answer, so
        # repeated flips cannot drift.
        flip_state = False
        while True:
            _preview_robot_at_base(template_state, saved_base, preview_mode)
            # Reach circle at the candidate base, clipped against obstacles + the
            # nearest walkable brep's edge (this path never picks a brep of its own).
            with dynamic_preview.reach_circle_viz() as _reach:
                try:
                    reuse_brep_id = _resolve_sampling_brep_for_base(saved_base, None)
                    reuse_brep = _as_brep(reuse_brep_id) if reuse_brep_id is not None else None
                    clip_curves = _gather_reach_clip_curves(
                        _plane_from_frame_mm(saved_base), reuse_brep
                    )
                    radius_doc = float(config.IK_BASE_SAMPLE_RADIUS) / doc_unit_scale_to_mm()
                    origin_doc, _x, z_axis_doc = _frame_mm_to_doc_marker(saved_base)
                    _reach.set_reach_outline(
                        *dynamic_preview.compute_reach_outline(
                            origin_doc, z_axis_doc, radius_doc, clip_curves,
                            sc.doc.ModelAbsoluteTolerance,
                        )
                    )
                except Exception as exc:  # noqa: BLE001 -- preview must not break the prompt
                    session_log.caught(exc)
                    print(f"RSIKKeyframe: reach preview failed ({exc}).")
                answer = _ask_reuse_saved_base()

            if answer != "flip":
                break

            if bar_oid is None:
                print("RSIKKeyframe: cannot flip -- this run has no bar geometry "
                      "in hand; use NewPick instead.")
                continue
            # Re-derive from the bar with the heading negated rather than
            # mirroring the matrix: default_base_frame_for_bar also re-snaps the
            # origin onto the ground, which a mirrored matrix would not do (the
            # two sides of a bar are rarely at the same height).
            flip_diag = {}
            flipped = rhino_walkable_ground.default_base_frame_for_bar(
                bar_oid, bar_id, flip=not flip_state,
                diag_out=flip_diag, verbose=True,
            )
            if flipped is None:
                print("RSIKKeyframe: cannot flip -- no assigned/meshable "
                      "WalkableGround on the other side; the base is unchanged.")
                continue
            flip_state = not flip_state
            saved_base = flipped
            side = "the other side" if flip_state else "the original side"
            print(f"RSIKKeyframe: base moved to {side} of the bar. "
                  "Flip again to go back, or Enter to use it.")
            # Keep the guides on the side the base now stands, so what is on
            # screen matches where the robot is.
            if joint_a_mm is not None and joint_b_mm is not None:
                _draw_base_guides_for_bar(
                    bar_oid, bar_id, joint_a_mm, joint_b_mm, flip=flip_state
                )

        if answer is None:
            print("RSIKKeyframe: cancelled at base-frame reuse prompt.")
            ik_viz.end_session()
            return None
        if answer == "reuse":
            if flip_state:
                print("RSIKKeyframe: using the flipped base (skipping "
                      "walkable-ground pick).")
            else:
                print("RSIKKeyframe: reusing saved base frame (skipping "
                      "walkable-ground pick).")
            seed_base_frame = saved_base
            heading_mm = _heading_mm_from_base_frame(saved_base)
            # brep_id stays None -> sampling fallback is disabled in this run.
        ik_viz.end_session()

    if seed_base_frame is None:
        brep_id = _pick_walkable_brep()
        if brep_id is None:
            return None
        _base_origin_mm, _base_normal, heading_mm, seed_base_frame = (
            _pick_base_frame_on_walkable(brep_id, reach_meshes=reach_meshes)
        )
        if seed_base_frame is None:
            return None

    return seed_base_frame, brep_id, heading_mm, allow_saved_base_prompt


# ---------------------------------------------------------------------------
# ssik candidate inspection (debug aid on chain failure)
# ---------------------------------------------------------------------------


def _ask_chain_failure(allow_inspect: bool, prompt: str = None):
    """Prompt after a failed IK solve: inspect candidates / retry / give up.

    Like ``_ask_accept(allow_accept=False)`` but adds an ``InspectCandidates``
    option (only with the ssik backend and collisions on). Enter/Esc give up.

    Args:
        allow_inspect (bool): show the ``InspectCandidates`` option.
        prompt (str | None): command-line prompt; ``None`` uses the dual-arm
            chain wording (the support flow passes its own).

    Returns:
        str: ``"inspect"`` / ``"retry_same_base"`` / ``"retry_new_base"`` /
        ``"give_up"``.
    """
    go = Rhino.Input.Custom.GetOption()
    if prompt is None and allow_inspect:
        prompt = "IK chain failed. Inspect candidates, retry the same base, retry a new base, or give up"
    elif prompt is None:
        # Say why the option is missing: without ssik there are no candidate pairs to show.
        prompt = ("IK chain failed (InspectCandidates needs the ssik solver and collisions on). "
                  "Retry the same base, retry a new base, or give up")
    go.SetCommandPrompt(prompt)
    inspect_idx = go.AddOption("InspectCandidates") if allow_inspect else None
    retry_same_idx = go.AddOption("RetrySameBase")
    retry_new_idx = go.AddOption("RetryNewBase")
    give_up_idx = go.AddOption("GiveUp")
    go.AcceptNothing(True)
    while True:
        result = session_log.ask(go)
        if result == Rhino.Input.GetResult.Nothing:
            return "give_up"
        if result == Rhino.Input.GetResult.Option:
            chosen = go.OptionIndex()
            if allow_inspect and chosen == inspect_idx:
                return "inspect"
            if chosen == retry_same_idx:
                return "retry_same_base"
            if chosen == retry_new_idx:
                return "retry_new_base"
            if chosen == give_up_idx:
                return "give_up"
            continue
        return "give_up"


def _oids_for_offenders(offenders, mesh_mode, robot_id, layer_key):
    """Map resolved ``(kind, name)`` offenders to the Rhino oids to red-highlight.

    ``offenders`` come already named + classified from the tamp enumerators
    (``dual_arm_ik.enumerate_ssik_candidate_pairs``,
    ``support_ik.enumerate_support_ik_candidates``), named by the planning cell's
    keys: link names of the planned robot, tool ids ("tools/AT3L", "robots/alice")
    and body ids ("bars/B3"). As process ids (links become "robots/<name>/<link>")
    each resolves to its drawn part on the preview (``ik_viz.objects_of``).

    Args:
        offenders (list): ``[(kind, name), ...]`` with ``kind`` in ``{"link",
            "tool", "rigid_body"}``.
        mesh_mode (str): which mesh mode's GUIDs to color.
        robot_id (str): the planned robot, e.g. "robots/cindy".
        layer_key (str): the preview's sub-layer key.

    Returns:
        list: Rhino object ids to highlight (may repeat; caller dedups on apply).
    """
    ids = [f"{robot_id}/{name}" if kind == "link" else name for kind, name in offenders]
    return ik_viz.objects_of(ids, layer_key, mesh_mode)


def _apply_red_highlight(oids):
    """Paint `oids` red; return the oids that were actually recolored (for revert)."""
    applied = []
    with suspend_redraw():
        for oid in oids or []:
            try:
                rs.ObjectColor(oid, config.COLLISION_COLOR)
            except Exception:
                continue
            applied.append(oid)
    return applied


def _revert_red_highlight(oids):
    """Restore each oid's color source to ByLayer (undo `_apply_red_highlight`)."""
    if not oids:
        return  # ? nothing painted: no redraw (about 1 s each in a batch)
    with suspend_redraw():
        for oid in oids or []:
            try:
                rs.ObjectColorSource(oid, 0)  # 0 = ByLayer
            except Exception:
                continue


def _own_tool_check(command, scene, robot_id, solved):
    """Print the solved poses whose wrist 1 is too close to its own tool; ``{pose name: gaps}``, or None.

    An error, as a collision: a chain with such a pose is not accepted (the base search goes on, the preview hides
    Accept), and neither is one the check could not run on (None). The rule is ``process_planning.own_tool_gaps``
    (``config.OWN_TOOL_MIN_GAP_M``); CheckIK and RSExportProcess ask the same question of the saved poses.

    Args:
        command (str): the command name for the printed lines.
        scene: a scene the chain's mirror was synced with (the bar's J_transfer scene).
        robot_id (str): the solved robot.
        solved (dict): ``{"M1": approach, "M2": assembled, "M3": retreat}`` solved states.

    Returns:
        dict | None: ``{pose name: gaps}``, empty when every pose keeps the gap; None when it could not be checked.
    """
    try:
        found = process_planning.keyframe_own_tool_gaps(sc.sticky, scene, robot_id, solved)
    except Exception as exc:  # noqa: BLE001 -- printed, and the chain is not accepted
        session_log.caught(exc)
        print(f"{command}: [x] wrist 1 could not be checked against its tool ({type(exc).__name__}: {exc}).")
        return None
    for pose, gaps in found:
        print(f"{command}: [x] {pose}: {process_planning.own_tool_gap_line(gaps)}.")
    return dict(found)


def _own_tool_renderer(display_frames, tight, mesh_mode):
    """The accept prompt's ``render_fn``: draw a pose, and paint red the wrist 1 and tool of an arm too close.

    Red is ``config.COLLISION_COLOR``, as the inspect cycle paints colliding parts.

    Args:
        display_frames (list): ``[(pose name, state), ...]`` as built, before any label is changed.
        tight (dict): ``{pose name: gaps}`` from :func:`_own_tool_check`.
        mesh_mode (str): the preview's mesh mode.

    Returns:
        tuple: ``(render, clear)``: ``render(state)`` draws a pose; ``clear()`` takes the red off (call it once the
        prompt is done).
    """
    gaps_of = {id(state): tight.get(label) for label, state in display_frames}
    painted = []

    def clear():
        if painted:
            _revert_red_highlight(painted)
            ik_viz.restore_colors(_PREVIEW["layer"])
            del painted[:]
            sc.doc.Views.Redraw()

    def render(state):
        clear()
        _render_preview_pose(state, mesh_mode)
        gaps = gaps_of.get(id(state))
        if gaps:
            parts = [part for pair in gaps for part in pair]
            painted.extend(_apply_red_highlight(ik_viz.objects_of(parts, _PREVIEW["layer"], mesh_mode)))
            sc.doc.Views.Redraw()

    return render, clear


def _preview_solved(solved, movements, scene, robot_id, mesh_mode, prompt, back_label=None, check_collision=True,
                    allow_optimize=False):
    """The IK preview after a solve: the three keyframes and home, the wrist 1 check, and the Accept prompt.

    The one preview of every solved chain: after a normal solve (`_main`) and after ResolveCollision, which passes
    ``back_label="BackToCandidates"``. Starts on the assembled pose; Enter / TogglePose steps through the rest.
    A pose with wrist 1 too close to its tool (`_own_tool_check`) is red, and Accept is not offered: the base search
    never returns such a chain, but ResolveCollision's last solve can choose a slightly different arm pose.

    Args:
        solved (dict): ``{"M1": approach, "M2": assembled, "M3": retreat}`` solved states.
        movements (dict): the keyframe movements ("M4" carries the home configuration).
        scene: the bar's J_transfer scene (what the wrist 1 check is synced with).
        robot_id (str): the solved robot.
        mesh_mode (str): the preview's mesh mode.
        prompt (str): the prompt; the pose on screen is appended.
        back_label (str | None): see `_ask_accept_with_pose_preview`.
        check_collision (bool): the solve's collision toggles (their OR). Off, as for a collision, a pose too close
            is still shown red, but Accept stays.
        allow_optimize (bool): offer ``Optimize`` (see `_ask_accept_with_pose_preview`).

    Returns:
        str: the action `_ask_accept_with_pose_preview` returned.
    """
    # The three solved keyframes plus the fixed home pose the arms return to after the
    # retreat (M4's target): every keyframe can be stepped through, as in RSShowIK.
    display_frames = [("approach", solved["M1"]), ("assembled", solved["M2"]), ("retreat", solved["M3"])]
    home_cfg = movements["M4"].target_configuration
    if home_cfg is not None:
        # Reuse the retreat state (right base frame + released collision context) with the home joints.
        home_state = solved["M3"].copy()
        home_state.robot_configuration = home_cfg.copy()
        display_frames.append(("home", home_state))
    # * Wrist 1 against its own tool, before the user decides: printed, in the
    #   label of the pose on screen, and red on the preview (wrist 1 and the tool).
    tight = _own_tool_check("RSIKKeyframe", scene, robot_id, solved)
    refused = check_collision and (tight is None or bool(tight))
    tight = tight or {}
    render_pose, clear_own_tool_red = _own_tool_renderer(display_frames, tight, mesh_mode)
    display_frames = [
        (f"{label} ({process_planning.own_tool_gap_line(tight[label], brief=True)})" if label in tight else label,
         state)
        for label, state in display_frames
    ]
    if refused:
        gap_mm = 1000.0 * float(config.OWN_TOOL_MIN_GAP_M)
        why = (f"wrist 1 closer than {gap_mm:.1f} mm to its tool at {', '.join(tight)}" if tight
               else "wrist 1 could not be checked against its tool")
        print(f"RSIKKeyframe: [x] not accepted: {why}.")
        prompt = f"NOT ACCEPTED ({why}). Look at the poses, then go back or retry"
    try:
        # Preview the assembled (mated) pose first -- the representative keyframe.
        render_pose(solved["M2"])
        print("RSIKKeyframe: full M1->M2->M3 chain reachable. Previewing "
              "assembled pose (Enter / TogglePose to step through keyframes)...")
        return _ask_accept_with_pose_preview(display_frames, render_pose, initial_index=1, prompt=prompt,
                                             back_label=back_label, allow_accept=not refused,
                                             allow_optimize=allow_optimize)
    finally:
        clear_own_tool_red()


def escape_pressed():
    """True once the user pressed Esc since the last call, and forgets the press: for a long run that polls it.

    Shared with RSIKKeyframeAll (its batch). Never raises: where the key cannot be read, the run cannot be stopped.
    """
    try:
        Rhino.RhinoApp.Wait()  # let Rhino see the key press; a running script does not pump messages
        # ! Not `Rhino.RhinoApp.EscapeKeyPressed`: that is an event, and an event object is always true.
        return bool(sc.escape_test(False, True))  # no exception; True = forget the press once read
    except Exception as exc:  # noqa: BLE001
        session_log.caught(exc)
        return False


def _draw_with_red(state, oids, mesh_mode, painted):
    """Draw a pose on the preview and paint `oids` red; `painted` (a list) keeps what to take the red off.

    The one "pose plus red parts" of the candidate cycle and ResolveCollision.
    """
    _revert_red_highlight(painted)
    del painted[:]
    _render_preview_pose(state, mesh_mode)
    painted.extend(_apply_red_highlight(oids))
    sc.doc.Views.Redraw()


def _short(part):
    """A part id without the planned robot's prefix: "robots/cindy/left_ur_arm_forearm_link" -> "left_ur_arm_forearm_link"."""
    prefix = f"{_PREVIEW['robot']}/"
    return part[len(prefix):] if part.startswith(prefix) else part


def _gap_words(distance):
    """A signed distance (metres, as PyBullet measures it) in words: "3.1 mm deep" or "0.4 mm apart"."""
    return f"{-1000.0 * distance:.1f} mm deep" if distance < 0.0 else f"{1000.0 * distance:.1f} mm apart"


def _pose_word(role):
    """ "M1" -> "approach"."""
    return base_nudge.POSES[role].split(" ")[0]


def _chain_line(chain, band):
    """One candidate's chain at your base in words, per pose: "approach 3.1 mm deep: a <-> b; assembled clear; ..."."""
    need = float(config.BASE_NUDGE_CLEARANCE_M)
    parts = []
    for role, (low, pair) in chain.per_pose(band).items():
        if pair is None or low >= need:
            parts.append(f"{_pose_word(role)} clear")
        else:
            parts.append(f"{_pose_word(role)} {_gap_words(low)}: {_short(pair[0])} <-> {_short(pair[1])}")
    return "; ".join(parts)


def _chain_tag(chain, band):
    """The short form for the prompt: "3.1 mm deep at approach", "clear along the chain", or why there is none."""
    if chain is None:
        return "no approach branch leads to it"
    need = float(config.BASE_NUDGE_CLEARANCE_M)
    nearest = chain.nearest()
    low = chain.distances[nearest] if nearest else band
    if low >= need:
        return "clear along the chain"
    needs = "" if low < 0.0 else f" (needs {1000.0 * need:.1f})"
    return f"{_gap_words(low)}{needs} at {_pose_word(nearest[0])}"


class _BaseStep:
    """What `_cycle_chains` returns when the user asks for the next (+1) or previous (-1) base."""

    def __init__(self, step: int):
        self.step = step


def _cycle_chains(chains, band, pose_of, resolve=None, where="", bases=1):
    """Step through the chains of IK branches at a base in the viewport, each pose's overlaps red.

    Enter / ``Next`` and ``Prev`` step through the chains, ``TogglePose`` through a chain's approach, assembled and
    retreat (each chain opens on its tightest pose), ``ResolveCollision`` (with `resolve`) moves the base for the
    chain on screen, ``NextBase`` / ``PrevBase`` (with more than one base) go to another base, ``Done`` / Esc exit.
    The line under each chain gives each pose's nearest pair. Highlights are always cleared on exit.

    Args:
        chains (list): `base_nudge.Chain`s, clearest first.
        band (float): the distances' band, metres (`base_nudge.band_for`).
        pose_of (callable): (chain, role) -> the state to draw.
        resolve (callable | None): index -> None (back to this chain) or the decided preview to return.
        where (str): which base this is, for the prompt, e.g. "base 1/4: optimised 2".
        bases (int): how many bases there are to switch between.

    Returns:
        None, a `_BaseStep`, or what `resolve` returned for a chain the user resolved and decided on.
    """
    mesh_mode = ik_viz.MESH_MODE_COLLISION
    count = len(chains)
    painted = []

    def tightest(chain):
        nearest = chain.nearest()
        return nearest[0] if nearest else "M2"

    idx = 0
    pose = tightest(chains[0])

    def _show(announce=True):
        """Draw chain `idx` at pose `pose` with its overlaps red; print its line."""
        chain = chains[idx]
        ids = base_nudge.overlap_parts(chain.distances, pose)
        _draw_with_red(pose_of(chain, pose), ik_viz.objects_of(ids, _PREVIEW["layer"], mesh_mode), mesh_mode, painted)
        if announce:
            print(f"RSIKKeyframe: chain {idx + 1}/{count} -- {_chain_line(chain, band)}")
        else:
            print(f"RSIKKeyframe: showing {base_nudge.POSES[pose]}.")

    _show()
    try:
        while True:
            chain = chains[idx]
            go = Rhino.Input.Custom.GetOption()
            hint = "; ResolveCollision moves the base until this chain is clear" if resolve else ""
            at = f"{where}; " if where else ""
            go.SetCommandPrompt(f"Inspect the chains of IK branches [{at}{idx + 1}/{count}: {_chain_tag(chain, band)}; "
                                f"now: {_pose_word(pose)}] -- Enter/Next, Prev{hint}")
            next_idx = go.AddOption("Next")
            prev_idx = go.AddOption("Prev")
            toggle_idx = go.AddOption("TogglePose")
            resolve_idx = go.AddOption("ResolveCollision") if resolve is not None else None
            next_base_idx = go.AddOption("NextBase") if bases > 1 else None
            prev_base_idx = go.AddOption("PrevBase") if bases > 1 else None
            done_idx = go.AddOption("Done")
            go.AcceptNothing(True)
            result = session_log.ask(go)
            if result == Rhino.Input.GetResult.Nothing:
                idx = (idx + 1) % count
                pose = tightest(chains[idx])
                _show()
                continue
            if result != Rhino.Input.GetResult.Option:
                break
            chosen = go.OptionIndex()
            if chosen in (next_idx, prev_idx):
                idx = (idx + (1 if chosen == next_idx else -1)) % count
                pose = tightest(chains[idx])
                _show()
            elif chosen == toggle_idx:
                pose = base_nudge.ROLES[(base_nudge.ROLES.index(pose) + 1) % len(base_nudge.ROLES)]
                _show(announce=False)
            elif next_base_idx is not None and chosen in (next_base_idx, prev_base_idx):
                return _BaseStep(1 if chosen == next_base_idx else -1)
            elif resolve_idx is not None and chosen == resolve_idx:
                _revert_red_highlight(painted)
                del painted[:]
                try:
                    decided = resolve(idx)
                except Exception as exc:  # noqa: BLE001 -- never lose the command (and its base search) to it
                    session_log.caught(exc)
                    print(f"RSIKKeyframe: ResolveCollision failed ({type(exc).__name__}: {exc}); back to chain "
                          f"{idx + 1}/{count} at this base.")
                    decided = None
                if decided is not None:
                    return decided
                pose = tightest(chain)
                _show(announce=False)
            elif chosen == done_idx:
                break
    finally:
        _revert_red_highlight(painted)
        sc.doc.Views.Redraw()
    return None


def _nudge_parts(planner, ctx, movements):
    """What the chain ranking and ResolveCollision share, built once per command: scenes, arm groups, pair test,
    the home check (`process_planning.home_check`) and the way out (`base_search.drives_out` with it)."""
    if ctx.parts is None:
        # ? The arms at home where the way home ends, as the execution monitor plans it.
        home = process_planning.home_check(ctx.process, sc.sticky, ctx.bar,
                                           log=lambda line: print(f"RSIKKeyframe: {line}"))
        drive_mm = float(getattr(config, "IK_BASE_SEARCH_DRIVE_MM", 0.0))
        rcell = planner.client.robot_cell
        groups = dual_arm_ik.resolve_arm_groups(rcell)
        arms = [list(rcell.get_configurable_joint_names(group)) for group in groups]
        scenes = {role: ctx.process.scene_at(process_planning.movement(
            ctx.process, ctx.bar, *process_planning.KEYFRAME_MOVEMENTS[role])) for role in base_nudge.ROLES}
        moving = base_nudge.base_groups(ctx.robot_id, rcell.robot_model, arms, movements["M2"].start_state)
        ctx.parts = SimpleNamespace(
            groups=groups, scenes=scenes, depends=moving.depends, body_world=moving.body_world,
            band=base_nudge.band_for(2.0 * float(config.BASE_NUDGE_CLEARANCE_M)),
            home=home, way_out=lambda frame: base_search.drives_out(frame, home, drive_mm))
    return ctx.parts


def _turn_deg(seed_mm, frame_mm):
    """How far a base frame is turned from the seed about its normal, degrees (left positive)."""
    local = np.linalg.solve(np.asarray(seed_mm, dtype=float), np.asarray(frame_mm, dtype=float))
    return float(np.degrees(np.arctan2(local[1, 0], local[0, 0])))


def _move_words(seed_mm, frame_mm, turned_deg):
    """How far a base moved and turned from the seed, in the robot's own terms:
    "moved 15 mm (14 left, 6 forward), turned 0.9 deg left"."""
    local = np.linalg.solve(np.asarray(seed_mm, dtype=float), np.append(np.asarray(frame_mm)[:3, 3], 1.0))[:3]
    forward, left = float(local[0]), float(local[1])
    parts = [f"{abs(left):.0f} {'left' if left >= 0 else 'right'}",
             f"{abs(forward):.0f} {'forward' if forward >= 0 else 'back'}"]
    turn = f"turned {abs(turned_deg):.1f} deg {'left' if turned_deg >= 0 else 'right'}"
    return f"moved {float(np.hypot(forward, left)):.0f} mm ({', '.join(parts)}), {turn}"


def _stop_text(outcome, room=False):
    """How a nudge ended short of its goal, in `base_nudge.MESSAGES`' words; `room`: the room pass's."""
    words = dict(steps=outcome.steps, evaluations=base_nudge.MAX_EVALUATIONS, max_mm=float(config.BASE_NUDGE_MAX_MM),
                 max_deg=float(config.BASE_NUDGE_MAX_DEG), detail=outcome.detail or "the arms' configuration")
    key = outcome.status
    if key == "start":
        # ? The same at your base for every candidate: no point trying another one.
        key = {"home": "start_home", "ground": "start_ground"}.get(outcome.why, "start_branch")
    elif key == "refused":
        key = outcome.why or "optimum"
    if room:
        key = {"optimum": "room_optimum", "steps": "room_steps"}.get(key, key)
    return base_nudge.MESSAGES.get(key, base_nudge.MESSAGES["optimum"]).format(**words)


def _report_stop(outcome, label):
    """Say why ResolveCollision stopped without clearing: a line for Esc, else one message box (`base_nudge.MESSAGES`)."""
    if outcome.status == "stopped":
        print("RSIKKeyframe: ResolveCollision: " + _stop_text(outcome))
        return
    at_start = outcome.status == "start"
    text = _stop_text(outcome)
    nearest = outcome.trial.nearest()
    if nearest is not None:
        role, a, b = nearest
        text += (f"\n\nLeft at the best base: {_gap_words(outcome.trial.distances[nearest])} "
                 f"({_short(a)} <-> {_short(b)}, {base_nudge.POSES[role]}).")
    if not at_start:
        text += f"\n\nTry another chain (this was {label}), or another base."
    print("RSIKKeyframe: ResolveCollision: " + " ".join(text.split()))
    rs.MessageBox(text, 0, "RSIKKeyframe")


def _room_gap(trial, body_world, band):
    """The nearest gap of Cindy's body at a trial: (metres, (role, part, part)); (`band`, None) when none is listed."""
    body = {key: d for key, d in trial.distances.items() if body_world(key[1], key[2])}
    key = base_nudge.nearest_key(body)
    return (body[key], key) if key else (band, None)


def _room_words(outcome, room, need, band, body_world):
    """How the room pass ended, e.g. "the body's nearest gap is 31 mm (base_link <-> bars/B9, assembled (M2)), short
    of 50: left_ur_arm_forearm_link <-> bars/B12 (approach (M1)) is down to 1.4 mm apart, near the 1.0 mm every pair
    keeps."."""
    low, key = _room_gap(outcome.trial, body_world, band)
    if key is None or low >= room:
        return f"Cindy's body keeps {1000.0 * room:.0f} mm from everything around it."
    text = (f"the body's nearest gap is {1000.0 * low:.0f} mm ({_short(key[1])} <-> {_short(key[2])}, "
            f"{base_nudge.POSES[key[0]]}), short of {1000.0 * room:.0f}: ")
    held = outcome.trial.nearest()
    if held is not None and held != key and outcome.trial.distances[held] < need + 2.0 * base_nudge.FLOOR_MARGIN_M:
        # ? A pair at the floor (the LP keeps them FLOOR_MARGIN_M above it) is what holds the base back.
        return text + (f"{_short(held[1])} <-> {_short(held[2])} ({base_nudge.POSES[held[0]]}) is down to "
                       f"{_gap_words(outcome.trial.distances[held])}, near the {1000.0 * need:.1f} mm every pair keeps.")
    return text + _stop_text(outcome, room=True)


def _make_room(probe, cleared, parts, need, steps_max, mesh_mode, label, draw=True):
    """ResolveCollision's room pass: from the cleared base, give Cindy's body ``config.BASE_NUDGE_BODY_ROOM_M``.

    The same search again (`base_nudge.raise_clearance`), started where the first pass cleared: the minimum it raises
    is over the body against the world (`BaseGroups.body_world`), up to the room, and every pair keeps `need` as a
    floor. A preference: however it ends, Esc included, it hands back the roomiest base it kept, which is clear.

    Args:
        probe: The first pass's `base_nudge.ChainProbe`; its band is widened here to see the body's pairs.
        cleared: The first pass's "clear" `Outcome`.
        draw: Draw each step's pose on the preview; False where there is none (RSIKKeyframeAll's post-optimise).

    Returns:
        tuple: (the `Outcome` whose `u` and `trial` the chain check takes, its band in metres).
    """
    room = float(config.BASE_NUDGE_BODY_ROOM_M)
    aim = room + need
    band = base_nudge.band_for(aim)
    probe.band = band  # ? the body's pairs out to the room, and as far again as one step can bring a pair in
    print(f"RSIKKeyframe: ResolveCollision: making room: moving on until Cindy's body is {1000.0 * room:.0f} mm from "
          f"everything, every pair keeping {1000.0 * need:.1f} mm. Esc keeps the base reached so far.")
    painted = []

    def on_step(steps, u, trial):
        """One line per accepted step; draw the pose that holds the body's nearest gap."""
        low, key = _room_gap(trial, parts.body_world, band)
        role = key[0] if key else "M2"
        pair = f"{_short(key[1])} <-> {_short(key[2])}, {base_nudge.POSES[role]}" if key else "nothing near"
        moved_mm, turned = probe.moved(u)
        print(f"RSIKKeyframe: ResolveCollision: room step {steps}/{steps_max}: body {1000.0 * low:.0f} mm (wants "
              f"{1000.0 * room:.0f}; {pair}); base {moved_mm:.0f} mm, {turned:.1f} deg from yours")
        if draw:
            _draw_with_red(trial.data.states[role], [], mesh_mode, painted)

    escape_pressed()  # forget an Esc pressed before
    try:
        with session_log.step("ResolveCollision room", label):
            outcome = base_nudge.raise_clearance(
                probe, need=room, aim=aim, band=band, max_steps=steps_max, stop=escape_pressed, on_step=on_step,
                counts=lambda key: parts.body_world(key[1], key[2]), floor=need, start=cleared.u)
    finally:
        _revert_red_highlight(painted)
    if outcome.status == "start":
        # ? The cleared base itself, measured farther out: refused only if the IK went another way this time.
        print("RSIKKeyframe: ResolveCollision: room: could not start from the cleared base; keeping it.")
        return cleared, band
    print(f"RSIKKeyframe: ResolveCollision: room after {outcome.steps} steps: "
          f"{_room_words(outcome, room, need, band, parts.body_world)}")
    return outcome, band


def _resolve_collision(planner, movements, seed_mm, chain, index, count, ctx):
    """ResolveCollision on one chain: nudge the base until it is clear, give the body room, check it, open the preview.

    The nudge is ResolveCollision's clearance pass (`_clearance_pass` on a bounded `base_nudge.ChainProbe`); then, with
    ``config.BASE_NUDGE_BODY_ROOM_M``, the room pass (`_make_room`). A chain clear at your base is not moved. The poses
    are the probe's own at the final base (Newton's method from the chain's joints), kept after the wrist 1 check
    (`_own_tool_check`) and compas_fab's full collision check (`base_nudge.full_check`): the same end as
    post-optimise. Nothing is written here: the preview's Accept, back in `_main`, writes the base and the keyframes.

    Returns:
        None (back to the chains, the user's base unchanged), or (action, solved, base) once the user decided in
        the preview (``"accept"``, ``"retry_new_base"`` or ``"give_up"``).
    """
    parts = _nudge_parts(planner, ctx, movements)
    band, need = parts.band, float(config.BASE_NUDGE_CLEARANCE_M)
    label = f"chain {index + 1}/{count}"
    back = f"RSIKKeyframe: ResolveCollision: back to {label} at this base."
    mesh_mode = ik_viz.MESH_MODE_COLLISION
    steps_max = int(config.BASE_NUDGE_MAX_STEPS)
    max_mm, max_deg = float(config.BASE_NUDGE_MAX_MM), float(config.BASE_NUDGE_MAX_DEG)
    room_note = ""  # the room pass's result, for the preview prompt
    probe = _probe_for(planner, movements, chain, seed_mm, parts, ctx.robot_id, bounded=True, brep_id=ctx.brep_id)
    if chain.lowest(band) >= need:
        print("RSIKKeyframe: ResolveCollision: this chain is already clear at this base; checking it there ...")
    else:
        print(f"RSIKKeyframe: ResolveCollision: {label}, {_chain_tag(chain, band)} along the chain; moving the base "
              f"up to {max_mm:.0f} mm / {max_deg:.0f} deg. Press Esc to stop after the step in progress.")
    painted = []
    first = chain.nearest()

    def on_step(steps, u, trial):
        """One line per accepted step; draw the pose that holds the smallest distance, its overlaps red."""
        role, a, b = trial.nearest() or (first[0] if first else "M2", "", "")
        moved_mm, turned = probe.moved(u)
        left = trial.distances.get((role, a, b), band)
        print(f"RSIKKeyframe: ResolveCollision: step {steps}/{steps_max}: {_gap_words(left)} "
              f"({_short(a)} <-> {_short(b)}, {base_nudge.POSES[role]}); base {moved_mm:.0f} mm, "
              f"{turned:.1f} deg from yours")
        ids = base_nudge.overlap_parts(trial.distances, role)
        _draw_with_red(trial.data.states[role], ik_viz.objects_of(ids, _PREVIEW["layer"], mesh_mode), mesh_mode,
                       painted)

    try:
        outcome = _clearance_pass(probe, band, label, on_step=on_step)
    finally:
        _revert_red_highlight(painted)
    if outcome.status != "clear":
        _report_stop(outcome, label)
        print(back)
        return None
    moved_from_seed = outcome.steps > 0
    if moved_from_seed:
        moved_mm, turned_deg = probe.moved(outcome.u)
        print(f"RSIKKeyframe: ResolveCollision: clear after {outcome.steps} steps: base moved {moved_mm:.0f} mm, "
              f"turned {turned_deg:.1f} deg.")
        room = float(config.BASE_NUDGE_BODY_ROOM_M)
        if room > 0.0:
            outcome, room_band = _make_room(probe, outcome, parts, need, steps_max, mesh_mode, label)
            low, _key = _room_gap(outcome.trial, parts.body_world, room_band)
            room_note = (f"; body {1000.0 * room:.0f}+ mm from everything" if low >= room else
                         f"; body {1000.0 * low:.0f} mm from the nearest (wants {1000.0 * room:.0f})")
    frame, solved = probe.frame(outcome.u), outcome.trial.data.states
    moved_mm, turned_deg = probe.moved(outcome.u)
    with session_log.step("ResolveCollision checks", label):
        gaps = _own_tool_check("RSIKKeyframe", ctx.scene, ctx.robot_id, solved)
        role, why = ("", "") if gaps is None or gaps else base_nudge.full_check(planner, solved)
    if gaps is None or gaps or role:
        text = ("wrist 1 comes too close to its tool there" if gaps is None or gaps else
                f"compas_fab's collision check fails at {base_nudge.POSES[role]} ({why})")
        print(f"RSIKKeyframe: ResolveCollision: the chain is clear, but {text}.")
        rs.MessageBox(f"The chain is clear, but {text}.\n\nTry another chain (this was {label}), or another base.",
                      0, "RSIKKeyframe")
        print(back)
        return None
    if ctx.viz is not None and moved_from_seed:
        origin_doc, x_doc, _z = _frame_mm_to_doc_marker(frame)
        ctx.viz.add_tried(origin_doc, x_doc, success=True)
    escape_pressed()  # an Esc pressed during the checks must not answer the preview
    if not parts.way_out(frame):
        # ? Shown, not refused: the user looks at this base and decides.
        print("RSIKKeyframe: ResolveCollision: WARNING: no straight way out of this base, backward or forward.")
        room_note += "; NO STRAIGHT WAY OUT"
    margin_note = _margin_note(_certify(planner, movements, solved, frame, parts=parts, robot_id=ctx.robot_id))
    if moved_from_seed:
        prompt = (f"IK preview at the resolved base: {_move_words(seed_mm, frame, turned_deg)} from the base inspected"
                  f"{room_note}{margin_note}. Accept saves this base and the keyframes")
    else:
        prompt = f"IK preview at the base inspected, on {label}{margin_note}. Accept saves the keyframes"
    action = ctx.preview(solved, prompt)
    if action == "back":
        print(back)
        return None
    return action, solved, frame


def _same_branches(chain, solved, movements, base_mm, groups, rcell) -> bool:
    """True when a chain's three poses are the solved ones' IK branches: every arm joint within 2 degrees, wrapped."""
    def joints(state):
        return np.asarray([v for group in groups for v in base_nudge.group_values(state, group, rcell)])

    return all(float(np.max(np.abs(base_nudge.wrapped(
        joints(base_nudge.chain_state(movements, chain, role, base_mm)) - joints(solved[role]))))) < np.radians(2.0)
        for role in base_nudge.ROLES)


def _probe_for(planner, movements, chain, base_mm, parts, robot_id, *, bounded=False, brep_id=None,
               command="RSIKKeyframe"):
    """A `base_nudge.ChainProbe` that follows `chain` from `base_mm` (Newton's method from its ssik joints).

    Args:
        bounded: As ResolveCollision: the walkable ground, the home check and ``config.BASE_NUDGE_MAX_MM`` /
            ``_MAX_DEG``. False: none of them, for the solve at one fixed base (which never checked them either).
        brep_id: The WalkableGround the base stands on (bounded only), or None to look it up.
    """
    if bounded:
        ground = _resolve_sampling_brep_for_base(base_mm, brep_id)
        brep = _as_brep(ground) if ground is not None else None
        snap = (lambda point: _snap_to_brep(brep, point)) if brep is not None else \
            (lambda point: (np.asarray(point, dtype=float), None))
        home = parts.home
        max_mm, max_deg = float(config.BASE_NUDGE_MAX_MM), float(config.BASE_NUDGE_MAX_DEG)
    else:
        snap = lambda point: (np.asarray(point, dtype=float), None)  # noqa: E731
        home = lambda frame: float("nan")  # noqa: E731
        max_mm = max_deg = np.inf
    return base_nudge.ChainProbe(
        planner, sc.sticky, robot_id, movements, parts.scenes, chain, base_mm, snap=snap, home_check=home,
        depends=parts.depends, groups=parts.groups, band=parts.band, max_mm=max_mm, max_deg=max_deg,
        branch_deg=float(config.BASE_NUDGE_MAX_BRANCH_DEG), log=lambda line: print(f"{command}: {line}"))


#: How many chains the ranked solve follows at one base, most clearance first, before it declines the base.
_RANKED_TRIES = 6


def _chain_at(trial):
    """The chain as a probe followed it at a trial's base: its joints the followed ones, its distances the trial's.

    So a probe started from that base (post-optimise) begins on exactly the joints that were checked.
    """
    return base_nudge.Chain({role: trial.data.states[role].robot_configuration.copy() for role in base_nudge.ROLES},
                            dict(trial.distances))


def _clearance_pass(probe, band, label, on_step=None, esc=True):
    """ResolveCollision's first pass: move the base until every pair of the probe's chain keeps
    ``config.BASE_NUDGE_CLEARANCE_M`` (`base_nudge.raise_clearance`). Esc stops it; the result is never worse than
    the start. Ends at once, unmoved, when the chain keeps it already.

    Args:
        probe: A bounded `base_nudge.ChainProbe` (`_probe_for`).
        band: The probe's band, metres.
        label: For the session log.
        on_step: As `raise_clearance` takes it.
        esc: Esc stops it (forgetting a press from before). False inside the automatic solve: an Esc there is left for
            the caller (RSIKKeyframeAll stops before the next bar) and never gives up a base on its own.

    Returns:
        base_nudge.Outcome: How it ended.
    """
    need = float(config.BASE_NUDGE_CLEARANCE_M)
    if esc:
        escape_pressed()  # forget an Esc pressed before
    with session_log.step("clearance pass", label):
        return base_nudge.raise_clearance(probe, need=need, aim=2.0 * need, band=band,
                                          max_steps=int(config.BASE_NUDGE_MAX_STEPS),
                                          stop=escape_pressed if esc else (lambda: False), on_step=on_step)


def _solve_chain_ranked(planner, movements, base_mm, *, process, bar, robot_id, scene, brep_id=None,
                        command="RSIKKeyframe", shared=None, cache=None, move=True):
    """The chain solve at one base, every IK branch looked at; in place of tamp's greedy `solve_keyframe_chain`.

    tamp's solve commits to the first collision-free approach pair nearest home and lets assembled and retreat each
    follow it with one branch, so one bad guess declines the base. Here (collisions on, ssik backend):

    1. Every chain at the base (`base_nudge.chain_table`): ssik's branches of approach, assembled and retreat, one
       chain per approach pair, each later pose on the branch nearest the one before (the straight insert and retreat
       cannot change branch), every pose measured with the core's distance check (signed, the pairs the base can
       change; wrist 1 against its tool among them).
    2. Best first, by the smallest distance along the chain: followed by Newton's method from ssik's joints onto the
       targets (`base_nudge.ChainProbe` at this base), so the saved joints are exact in PyBullet. It must stay on its
       branch and keep every pair ``config.BASE_NUDGE_CLEARANCE_M`` apart: the one rule of the solve, ResolveCollision
       and CheckIK's tolerance. Up to `_RANKED_TRIES` chains.
    3. Resolve collisions: when no chain keeps it, the clearest one, if it overlaps by no more than
       ``config.BASE_NUDGE_FROM_OVERLAP_M``, gets ResolveCollision's clearance pass (`_clearance_pass`; not with `move`
       off, the user's own base): the base moves, within ``config.BASE_NUDGE_MAX_MM`` / ``_MAX_DEG`` and on the ground,
       with the arms at home clear, until it keeps it.
    4. Kept only after wrist 1 keeps ``config.OWN_TOOL_MIN_GAP_M`` from its tool (`_own_tool_check`) and compas_fab's
       full collision check passes (`base_nudge.full_check`); else the next chain.

    Returns:
        tuple: (solved {"M1", "M2", "M3"} states, the chain as followed at the base returned (`_chain_at`), that
        base frame (4, 4) mm, "") on success, else (None, None, `base_mm`, why): "tight" (a chain held but wrist 1
        came too close), "close" (no chain keeps the clearance, nor reached it by moving), "collides", "reach" (no
        chain: an arm cannot reach a target, or no approach branch carries through) or "fixed" (a tool at its target
        overlaps something).

    `shared` is the base search's ``SimpleNamespace(parts, process, bar, robot_id)``, so `_nudge_parts` is built once
    per search; None builds it here. `cache` (InspectCandidates' ``ctx.cache``) gets this base's chains, clearest
    first, and the fixed overlaps, so InspectCandidates shows them without measuring again.
    """
    base_mm = np.asarray(base_mm, dtype=float)
    shared = shared or SimpleNamespace(parts=None, process=process, bar=bar, robot_id=robot_id)
    parts = _nudge_parts(planner, shared, movements)
    band, need = parts.band, float(config.BASE_NUDGE_CLEARANCE_M)
    with session_log.step("rank chains", bar):
        table = base_nudge.chain_table(planner, sc.sticky, robot_id, movements, parts.scenes, base_mm, "M1", {},
                                       parts.depends, band, parts.groups,
                                       log=lambda line: print(f"{command}: {line}"))
    chains = sorted((chain for chain in table.chains if chain is not None), key=lambda chain: -chain.lowest(band))
    if cache is not None:
        cache[base_mm.tobytes()] = (chains, table.fixed)
    if table.fixed:
        pairs = ", ".join(sorted({f"{_short(a)} <-> {_short(b)}" for _role, a, b in table.fixed}))
        print(f"{command}: [x] {pairs} overlap with the tools at their targets: no IK branch or base changes that.")
        return None, None, base_mm, "fixed"
    if not chains:
        print(f"{command}: [x] no chain of IK branches here: an arm cannot reach a target, or no approach branch "
              "carries through assembled and retreat.")
        return None, None, base_mm, "reach"
    tight = False

    def kept(states, rank) -> bool:
        """The last two checks of a chain's poses: wrist 1 against its tool, and compas_fab's full check."""
        nonlocal tight
        gaps = _own_tool_check(command, scene, robot_id, states)
        if gaps is None or gaps:
            tight = True
            print(f"{command}: chain {rank}: wrist 1 too close to its tool; trying the next.")
            return False
        role, why = base_nudge.full_check(planner, states)
        if role:
            print(f"{command}: chain {rank}: compas_fab's collision check fails at {base_nudge.POSES[role]} ({why}); "
                  "trying the next.")
            return False
        return True

    near = []  # (rank, chain): keeps less than `need`, or overlaps a little
    overlap = float(config.BASE_NUDGE_FROM_OVERLAP_M) if move else 0.0
    for rank, chain in enumerate(chains[:_RANKED_TRIES], start=1):
        low = chain.lowest(band)
        if low < 0.0 and not near and low >= -overlap:
            near.append((rank, chain))  # the best there is: every later one overlaps more
            break
        if low < 0.0:
            role, a, b = chain.nearest()
            print(f"{command}: [x] every remaining chain of IK branches overlaps something; the best is "
                  f"{_gap_words(low)} ({_short(a)} <-> {_short(b)}, {base_nudge.POSES[role]}).")
            break
        with session_log.step("follow chain", str(rank)):
            trial = _probe_for(planner, movements, chain, base_mm, parts, robot_id, command=command)(np.zeros(3))
        if not trial.allowed:
            print(f"{command}: chain {rank} ({_gap_words(low)}): {trial.detail or trial.why}; trying the next.")
            continue
        here = trial.lowest(band)
        if here < 0.0:
            print(f"{command}: chain {rank}: overlaps once on its targets ({_gap_words(here)}); trying the next.")
            continue
        if here < need:
            print(f"{command}: chain {rank}: {_gap_words(here)}, short of the {1000.0 * need:.1f} mm every pair "
                  "keeps.")
            near.append((rank, chain))
            continue
        if kept(trial.data.states, rank):
            print(f"{command}: chain {rank} of {len(chains)}: {_gap_words(here)} along approach, assembled and "
                  "retreat.")
            return trial.data.states, _chain_at(trial), base_mm, ""
    for rank, chain in near[:1] if move else []:
        # * The clearest chain, too close or overlapping a little: ResolveCollision's clearance pass from this base.
        print(f"{command}: no chain keeps {1000.0 * need:.1f} mm here; moving the base for chain {rank} "
              f"({_gap_words(chain.lowest(band))}) as ResolveCollision does ...")
        probe = _probe_for(planner, movements, chain, base_mm, parts, robot_id, bounded=True, brep_id=brep_id,
                           command=command)
        outcome = _clearance_pass(probe, band, bar, esc=False)
        if outcome.status != "clear":
            why = (f"cannot move from this base ({outcome.why or 'refused'})" if outcome.status == "start"
                   else " ".join(_stop_text(outcome).split()))
            print(f"{command}: [x] chain {rank}: {why}")
            break
        if not parts.way_out(probe.frame(outcome.u)):
            print(f"{command}: [x] chain {rank}: clear at the moved base, but there is no straight way out of it.")
            break
        if kept(outcome.trial.data.states, rank):
            moved_mm, turned_deg = probe.moved(outcome.u)
            print(f"{command}: chain {rank}: {_gap_words(outcome.trial.lowest(band))} along the chain after moving the "
                  f"base {moved_mm:.0f} mm and turning it {turned_deg:.1f} deg.")
            return outcome.trial.data.states, _chain_at(outcome.trial), probe.frame(outcome.u), ""
    close = bool(near) and near[0][1].lowest(band) >= 0.0
    return None, None, base_mm, "tight" if tight else ("close" if close else "collides")


def _post_optimize(planner, movements, solved, base_mm, *, process, bar, robot_id, scene, brep_id, chain=None,
                   command="RSIKKeyframe", run=None):
    """Move the base of a solved chain as ResolveCollision does: the PostOptimize toggle, and Optimize in the preview.

    1. The chain: `chain` when the ranked solve (`_solve_chain_ranked`) found it, already the one with the most
       clearance. Otherwise (the preview's Optimize, or a chain from tamp's solver) every chain at this base is ranked
       (`base_nudge.chain_table`) and the best replaces the solved one when it keeps ``config.IK_BRANCH_MIN_GAIN_M``
       more.
    2. ResolveCollision's two passes on it, from this base: every pair the base can change to
       ``config.BASE_NUDGE_CLEARANCE_M`` (`base_nudge.raise_clearance`), then Cindy's body to
       ``config.BASE_NUDGE_BODY_ROOM_M`` (`_make_room`), within ``config.BASE_NUDGE_MAX_MM`` / ``_MAX_DEG``, on the
       walkable ground with the arms at home clear. Esc stops a pass and keeps the base reached so far.
    3. The poses are the passes' own: Newton's method from the chain's joints at the final base, measured with the
       core's distance check, then the wrist 1 check (`_own_tool_check`) and compas_fab's full collision check
       (`base_nudge.full_check`). No second chain solve. The same chain at an unmoved base is the solved one, kept
       as it is.

    `run` (`ik_json_log.Run`, optional) gets the clearance before and after. Where the base moved, that costs one more
    evaluation (about 1.5 s), at the base it moved from and only with the JSON log on.

    Returns:
        tuple: (solved states, base frame (4, 4) mm): the better chain and its base, or the ones given.
    """
    base_mm = np.asarray(base_mm, dtype=float)
    ctx = SimpleNamespace(parts=None, process=process, bar=bar, robot_id=robot_id)
    parts = _nudge_parts(planner, ctx, movements)
    band, need = parts.band, float(config.BASE_NUDGE_CLEARANCE_M)
    mine = chain
    if chain is None:
        rcell = planner.client.robot_cell
        print(f"{command}: post-optimise: measuring every IK branch at this base ...")
        with session_log.step("post-optimise: rank branches", bar):
            table = base_nudge.chain_table(planner, sc.sticky, robot_id, movements, parts.scenes, base_mm, "M1", {},
                                           parts.depends, band, parts.groups,
                                           log=lambda line: print(f"{command}: {line}"))
        chains = [found for found in table.chains if found is not None]
        if not chains:
            print(f"{command}: post-optimise: no chain to compare; keeping the solved one.")
            return solved, base_mm
        best = max(chains, key=lambda found: found.lowest(band))
        mine = next((found for found in chains
                     if _same_branches(found, solved, movements, base_mm, parts.groups, rcell)), None)
        gain = float(config.IK_BRANCH_MIN_GAIN_M)
        chain = best if mine is None or best.lowest(band) >= mine.lowest(band) + gain else mine
        if chain is not mine:
            was = _gap_words(mine.lowest(band)) if mine is not None else "not measured"
            print(f"{command}: post-optimise: another IK branch keeps {_gap_words(best.lowest(band))} along the "
                  f"chain (the solved one: {was}).")

    steps_max = int(config.BASE_NUDGE_MAX_STEPS)
    probe = _probe_for(planner, movements, chain, base_mm, parts, robot_id, bounded=True, brep_id=brep_id,
                       command=command)
    print(f"{command}: post-optimise: moving the base as ResolveCollision does (Esc keeps the base reached so far) ...")
    outcome = _clearance_pass(probe, band, "post-optimise")
    if outcome.status == "clear":
        if float(config.BASE_NUDGE_BODY_ROOM_M) > 0.0:
            outcome, _room_band = _make_room(probe, outcome, parts, need, steps_max, ik_viz.MESH_MODE_COLLISION,
                                             "post-optimise", draw=False)
        u, trial = outcome.u, outcome.trial
    else:
        print(f"{command}: post-optimise: the base stays: {' '.join(_stop_text(outcome).split())}")
        if chain is mine:
            return solved, base_mm
        # * Only the better branch, at this base: its poses as Newton's method finds them here.
        u, trial = np.zeros(3), probe(np.zeros(3))
        if not trial.allowed or trial.lowest(band) < 0.0:
            print(f"{command}: post-optimise: that branch does not hold once followed; keeping the solved chain.")
            return solved, base_mm

    def gaps_of(found):
        """A trial's nearest pair, and the nearest one of Cindy's body against the world, for the JSON log."""
        body = {key: value for key, value in found.distances.items() if parts.body_world(key[1], key[2])}
        return {"all_pairs": ik_json_log.gap_entry(found.distances, probe.band),
                "body": ik_json_log.gap_entry(body, probe.band)}

    frame = probe.frame(u)
    moved = float(np.linalg.norm(frame[:3, 3] - base_mm[:3, 3])) > 0.5 or abs(_turn_deg(base_mm, frame)) > 0.05
    if chain is mine and not moved:
        # ? Same branch, same base: the solved chain is the answer as it is.
        print(f"{command}: post-optimise: the base stays where the chain solved: every pair keeps "
              f"{1000.0 * need:.1f} mm and the body has its room already.")
        if run is not None and run.on:
            run.post(gaps_of(trial), gaps_of(trial))
        return solved, base_mm
    if moved and not parts.way_out(frame):
        print(f"{command}: post-optimise: there is no straight way out of the moved base; keeping the solved one.")
        return solved, base_mm
    gaps = _own_tool_check(command, scene, robot_id, trial.data.states)
    if gaps is None or gaps:
        print(f"{command}: post-optimise: there wrist 1 comes too close to its tool; keeping the solved one.")
        return solved, base_mm
    role, why = base_nudge.full_check(planner, trial.data.states)
    if role:
        print(f"{command}: post-optimise: there compas_fab's collision check fails at {base_nudge.POSES[role]} "
              f"({why}); keeping the solved one.")
        return solved, base_mm
    if moved:
        print(f"{command}: post-optimise: base {_move_words(base_mm, frame, _turn_deg(base_mm, frame))} from where "
              "the chain solved.")
    else:
        print(f"{command}: post-optimise: the base stays; the chain is on the branch with more clearance.")
    if run is not None and run.on:
        try:
            states = trial.data.states  # ? taken first: the probe below is evaluated again
            run.post(gaps_of(probe(np.zeros(3))), gaps_of(trial))
            return states, frame
        except Exception as exc:  # noqa: BLE001 -- the log never costs the result
            session_log.caught(exc, "the IK JSON log")
    return trial.data.states, frame


def _inspect_ssik_candidates(planner, movements, base_frame_mm, mesh_mode, ctx, bases=None):
    """InspectCandidates: every chain of IK branches at each base the solve tried, as it saw them; ResolveCollision.

    The ranked solve's own table (`base_nudge.chain_table`: one chain per approach pair, each pose measured with the
    core's distances), clearest first, so what is shown is what the solve declined. Each chain opens on its tightest
    pose with its overlaps red; ResolveCollision (`_resolve_collision`) moves the base for one.

    The bases are your base and every base the search tried after it (`bases`), the one whose clearest chain keeps the
    most first: NextBase / PrevBase step through them. A table the solve measured is in ``ctx.cache`` already
    (`_solve_chain_ranked` puts it there); a base it skipped (out of reach, or the arms at home hitting something) is
    measured when it is shown. Offered with collisions on and the ssik backend.

    Args:
        planner: the dual-arm planner.
        movements (dict): the ``{"M1".."M4": Movement}`` built for this bar.
        base_frame_mm (np.ndarray): the seed base the user is on.
        mesh_mode (str): the user's normal mesh mode, restored when inspection ends.
        ctx (SimpleNamespace): what ResolveCollision needs from `_main` (see there).
        bases (list | None): ``(label, base frame)`` of every base tried, the seed first; None = the seed only.

    Returns:
        None, or (action, solved, base) when the user resolved a chain and decided in its preview.
    """
    try:
        parts = _nudge_parts(planner, ctx, movements)
    except Exception as exc:  # noqa: BLE001 -- back to the failure prompt
        session_log.caught(exc)
        rs.MessageBox(f"The chains of IK branches could not be measured: {type(exc).__name__}: {exc}", 0,
                      "RSIKKeyframe")
        return None
    seed = np.asarray(base_frame_mm, dtype=float)
    listed = [(label, np.asarray(frame, dtype=float)) for label, frame in (bases or [("seed", seed)])]

    def table_at(frame):
        """(chains clearest first, fixed overlaps) at a base, measured once; None when it could not be measured."""
        key = frame.tobytes()
        if key not in ctx.cache:
            print("RSIKKeyframe: measuring every chain of IK branches at this base (a few seconds) ...")
            try:
                with session_log.step("InspectCandidates: rank chains", ctx.bar):
                    table = base_nudge.chain_table(
                        planner, sc.sticky, ctx.robot_id, movements, parts.scenes, frame, "M1", {},
                        parts.depends, parts.band, parts.groups, log=lambda line: print(f"RSIKKeyframe: {line}"))
            except Exception as exc:  # noqa: BLE001 -- this base cannot be shown; the others can
                session_log.caught(exc)
                print(f"RSIKKeyframe: the chains at this base could not be measured ({type(exc).__name__}: {exc}).")
                return None
            ctx.cache[key] = (sorted((chain for chain in table.chains if chain is not None),
                                     key=lambda chain: -chain.lowest(parts.band)), table.fixed)
        return ctx.cache[key]

    def best_of(frame):
        """The clearest chain's smallest distance at a base the solve measured; -inf when unmeasured or none."""
        found = ctx.cache.get(frame.tobytes())
        return found[0][0].lowest(parts.band) if found and found[0] else -np.inf

    # * The best base first: the one whose clearest chain keeps the most (bases not measured yet go last).
    listed.sort(key=lambda item: -best_of(item[1]))
    count = len(listed)
    which, step, empty = 0, 1, 0
    # Show collision meshes so overlaps are visible; restore the user's mode after.
    ik_viz.set_active_mesh_mode(_PREVIEW["layer"], ik_viz.MESH_MODE_COLLISION)
    try:
        while True:
            label, frame = listed[which]
            moved = ("your base" if np.allclose(frame, seed) else
                     _move_words(seed, frame, _turn_deg(seed, frame)) + " from yours")
            print(f"RSIKKeyframe: base {which + 1}/{count} ({label}): {moved}.")
            found = table_at(frame)
            chains, fixed = found if found else ([], ())
            if not chains:
                print("RSIKKeyframe: no chain of IK branches at this base: an arm cannot reach a target of approach, "
                      "assembled or retreat, or no approach branch carries through.")
                empty += 1
                if empty >= count:
                    rs.MessageBox("No chain of IK branches at " + ("this base" if count == 1 else "any base tried")
                                  + ": an arm cannot reach a target of approach, assembled or retreat, or no approach "
                                  "branch carries through.\n\nAlmost always a modeling problem: a placed tool block, "
                                  "or the base.", 0, "RSIKKeyframe")
                    return None
                which = (which + step) % count
                continue
            empty = 0
            resolve = None
            if fixed:
                pairs = ", ".join(sorted({f"{_short(a)} <-> {_short(b)}" for _role, a, b in fixed}))
                text = base_nudge.MESSAGES["fixed"].format(pairs=pairs)
                if count == 1:
                    rs.MessageBox(text, 0, "RSIKKeyframe")
                else:
                    print(f"RSIKKeyframe: {text}")
            else:
                def resolve(index, frame=frame, chains=chains):
                    return _resolve_collision(planner, movements, frame, chains[index], index, len(chains), ctx)

            def pose_of(chain, pose, frame=frame):
                return base_nudge.chain_state(movements, chain, pose, frame)

            outcome = _cycle_chains(chains, parts.band, pose_of, resolve, where=f"base {which + 1}/{count}: {label}",
                                    bases=count)
            if not isinstance(outcome, _BaseStep):
                return outcome
            step = outcome.step
            which = (which + step) % count
    finally:
        ik_viz.set_active_mesh_mode(_PREVIEW["layer"], mesh_mode)
        sc.doc.Views.Redraw()


# ---------------------------------------------------------------------------
# Support flow (the staged re-click path for bars that need holding)
# ---------------------------------------------------------------------------


# ik_viz sub-layer the support robot's solved / candidate poses are drawn on.
SUPPORT_SOLVE_LAYER_KEY = "SupportSolve"


def _ask_accept_support(prompt: str) -> bool:
    """Simple Accept/Reject prompt for the support flow."""
    answer = rs.GetString(prompt, "Accept", ["Accept", "Reject"])
    if answer is None:
        return False
    return str(answer).strip().lower().startswith("a")


def _render_support_pose(sr_view, state, mesh_mode):
    """Draw one support-robot pose on its solve sub-layer (pure viz, no push); `sr_view` is (hold scene, robot id)."""
    rs.EnableRedraw(False)
    try:
        _draw_state(sr_view, state, SUPPORT_SOLVE_LAYER_KEY, mesh_mode)
    finally:
        rs.EnableRedraw(True)
        sc.doc.Views.Redraw()


def _cycle_support_candidates(sr_view, label, candidates):
    """Step through support IK candidates, red-highlighting each pose's offenders.

    The single-arm twin of :func:`_cycle_chains`: renders one
    candidate at a time in collision meshes (so overlaps are visible),
    highlights the colliding links / tools / bars red, and prints the
    collision summary. Enter / ``Next`` advance, ``Prev`` goes back,
    ``Done`` / Esc exit. Highlights are always cleared on exit.

    Args:
        sr_view (tuple): (hold scene, support robot id) the candidates are drawn in.
        label (str): which target these candidates are for ("held"/"approach").
        candidates (list): ``enumerate_support_ik_candidates`` candidate dicts.
    """
    mesh_mode = ik_viz.MESH_MODE_COLLISION
    idx = 0
    highlighted = []

    def _show(i):
        _revert_red_highlight(highlighted)
        cand = candidates[i]
        _render_support_pose(sr_view, cand["state"], mesh_mode)
        new_oids = _apply_red_highlight(
            _oids_for_offenders(cand["offenders"], mesh_mode, sr_view[1], SUPPORT_SOLVE_LAYER_KEY)
        )
        sc.doc.Views.Redraw()
        status = "CLEAR (no collision)" if not cand["in_collision"] else cand["summary"]
        print(f"RSIKKeyframe(support): [{label}] candidate {i + 1}/{len(candidates)} -- {status}")
        return new_oids

    highlighted = _show(idx)
    try:
        while True:
            cand = candidates[idx]
            tag = "clear" if not cand["in_collision"] else f"{cand['num_offending_pairs']} hit(s)"
            go = Rhino.Input.Custom.GetOption()
            go.SetCommandPrompt(
                f"[{label}] candidate {idx + 1}/{len(candidates)} ({tag}). "
                "Enter/Next, Prev, or Done"
            )
            next_idx = go.AddOption("Next")
            prev_idx = go.AddOption("Prev")
            done_idx = go.AddOption("Done")
            go.AcceptNothing(True)
            result = session_log.ask(go)
            if result == Rhino.Input.GetResult.Nothing:
                idx = (idx + 1) % len(candidates)
                highlighted = _show(idx)
                continue
            if result == Rhino.Input.GetResult.Option:
                chosen = go.OptionIndex()
                if chosen == next_idx:
                    idx = (idx + 1) % len(candidates)
                elif chosen == prev_idx:
                    idx = (idx - 1) % len(candidates)
                elif chosen == done_idx:
                    break
                else:
                    continue
                highlighted = _show(idx)
                continue
            break
    finally:
        _revert_red_highlight(highlighted)
        sc.doc.Views.Redraw()


def _inspect_support_candidates(sr_planner, sr_view, template_state, base_frame_mm,
                                tool0_grasp_mm, collisions,
                                mesh_mode):
    """Diagnose a support IK failure by cycling the failing target's candidates.

    Finds which of the two targets fails at ``base_frame_mm`` (held first,
    then approach), enumerates every REACHABLE solution for it (colliding
    ones included — see
    ``support_ik.enumerate_support_ik_candidates``) and lets the user
    step through them with the offenders highlighted. An empty candidate list
    is itself the answer: the target is unreachable from this base, which is a
    base-placement / grasp problem rather than a collision one.

    Args:
        sr_planner: the support robot's planner (its mirror, lent).
        sr_view (tuple): (hold scene, support robot id), drawn for previews and highlights.
        template_state (RobotCellState): the hold-time scene state.
        base_frame_mm (np.ndarray): the base the user is on.
        tool0_grasp_mm (np.ndarray): the flange target at the grasp.
        collisions (bool): check collisions (the Collisions option).
        mesh_mode (str): the user's normal mesh mode, restored on exit.
    """
    check_collision = bool(collisions)
    approach_tool0_mm = keyframe_store.approach_tool0_from_grasp(tool0_grasp_mm)

    print("RSIKKeyframe(support): locating which target fails at this base ...")
    held_state = support_ik.solve_support_ik(
        sr_planner, template_state, base_frame_mm, tool0_grasp_mm,
        check_collision=check_collision,
    )
    if held_state is None:
        label, target_mm, seed_state = "held", tool0_grasp_mm, template_state
    else:
        approach_state = support_ik.solve_support_ik(
            sr_planner, held_state, base_frame_mm, approach_tool0_mm,
            check_collision=check_collision,
        )
        if approach_state is not None:
            rs.MessageBox(
                "Both targets solved on this re-run, so there are no failing "
                "candidates to inspect. (Gradient IK is non-deterministic -- try "
                "the solve again.)",
                0, "RSIKKeyframe",
            )
            return
        label, target_mm, seed_state = "approach", approach_tool0_mm, held_state

    print(f"RSIKKeyframe(support): enumerating reachable '{label}' solutions ...")
    result = support_ik.enumerate_support_ik_candidates(
        sr_planner, seed_state, base_frame_mm, target_mm,
    )
    candidates = result["candidates"]
    print(
        f"RSIKKeyframe(support): '{label}' -> {result['n_reachable']} reachable "
        f"solution(s), {sum(1 for c in candidates if not c['in_collision'])} collision-free."
    )
    if not candidates:
        rs.MessageBox(
            f"The '{label}' target is UNREACHABLE from this base -- the solver found "
            "no arm pose that gets there at all, with collision checking off.\n\n"
            "That is a placement problem, not a collision one: move the robot base "
            "(RetryNewBase) or re-pick the grasp pose.",
            0, "RSIKKeyframe",
        )
        return

    # Show collision meshes so overlaps are visible; restore the user's mode after.
    ik_viz.set_active_mesh_mode(SUPPORT_SOLVE_LAYER_KEY, ik_viz.MESH_MODE_COLLISION)
    try:
        _cycle_support_candidates(sr_view, label, candidates)
    finally:
        ik_viz.set_active_mesh_mode(SUPPORT_SOLVE_LAYER_KEY, mesh_mode)
        sc.doc.Views.Redraw()


@session_log.timed()
def _solve_support_pair_with_sampling(
    sr_planner,
    template_state,
    seed_base_frame_mm,
    tool0_grasp_mm,
    brep_id,
    heading_mm,
    collisions,
    viz=None,
    check=None,
):
    """Solve the HELD then the APPROACH keyframe, sampling bases on failure.

    Per base attempt: solve IK for the flange AT the grasp (held); if that
    works, solve the approach pose (grasp backed off along tool0 -Z by
    ``SUPPORT_LM_DISTANCE_MM``) seeded from the held configuration, so the
    two configs sit on the same IK branch and the linear approach between
    them stays short. Both must succeed at the SAME base.

    Args:
        sr_planner: the support robot's planner (cell pushed).
        template_state (RobotCellState): scene state to fork per attempt.
        seed_base_frame_mm (np.ndarray): the user-picked base (first attempt).
        tool0_grasp_mm (np.ndarray): flange pose at the grasp, world mm.
        brep_id: WalkableGround object id for snapping base samples.
        heading_mm (np.ndarray): heading point fixing sampled bases' +X.
        collisions (bool): check collisions (the Collisions option).
        viz: optional ``IKSampleVizConduit`` -- the ghost robot is moved to
            each attempt's base before solving and a success/fail marker is
            added after, so the user can see which bases were tried.

    Returns:
        tuple: ``(held_state, approach_state, used_base_frame_mm)`` or
        ``(None, None, None)`` when every attempt failed.
    """
    check_collision = bool(collisions)
    approach_tool0_mm = keyframe_store.approach_tool0_from_grasp(tool0_grasp_mm)

    attempts = [np.asarray(seed_base_frame_mm, dtype=float)]
    brep = support_grasp_pick.as_brep(brep_id)
    for offset in _sample_base_offsets(config.IK_BASE_SAMPLE_MAX_ITER, config.IK_BASE_SAMPLE_RADIUS):
        sample_origin_mm = attempts[0][:3, 3] + offset
        snapped_origin, normal = support_grasp_pick.snap_to_brep(brep, sample_origin_mm)
        if snapped_origin is None:
            continue
        try:
            sample_frame = support_grasp_pick.frame_from_origin_normal_heading(
                snapped_origin, normal, heading_mm
            )
        except RuntimeError:
            continue
        attempts.append(sample_frame)

    # Force redraws on while the viz drives the ghost preview; the caller may
    # have suspended them, which would otherwise swallow the conduit updates.
    prev_redraw = rs.EnableRedraw(True) if viz is not None else None

    total = len(attempts)
    try:
        for idx, base_frame in enumerate(attempts):
            label = "seed" if idx == 0 else f"sample {idx}/{total - 1}"
            origin = base_frame[:3, 3]
            print(
                f"RSIKKeyframe(support): trying base ({label}) at "
                f"({origin[0]:.1f}, {origin[1]:.1f}, {origin[2]:.1f}) mm ..."
            )
            if viz is not None:
                viz.set_ghost_xform(np_mm_to_xform(base_frame))
            held_state = support_ik.solve_support_ik(
                sr_planner,
                template_state,
                base_frame,
                tool0_grasp_mm,
                check_collision=check_collision,
                verbose_pairs=check_collision,
            )
            approach_state = None
            if held_state is not None:
                # Approach seeded from the held config (same branch, short move).
                approach_state = support_ik.solve_support_ik(
                    sr_planner,
                    held_state,
                    base_frame,
                    approach_tool0_mm,
                    check_collision=check_collision,
                )
            solved = held_state is not None and approach_state is not None
            found = []
            if solved and check is not None:
                # The candidate must also clear its release scene (what was built while it held).
                try:
                    found = check(base_frame, held_state, approach_state)
                except Exception as exc:  # noqa: BLE001 -- a failed check must not stop the sampling
                    session_log.caught(exc)
                    found = [f"release check failed ({type(exc).__name__}: {exc})"]
                solved = not found
            # Marker for every sampled base (idx 0 is the seed, already marked
            # by the seed arrow), so the tried/failed history stays on screen.
            if viz is not None and idx > 0:
                sample_origin_doc, sample_x_doc, _z = _frame_mm_to_doc_marker(base_frame)
                viz.add_tried(sample_origin_doc, sample_x_doc, success=solved)
            if held_state is None:
                print(f"RSIKKeyframe(support): [x] held IK failed ({label}).")
                continue
            if approach_state is None:
                print(f"RSIKKeyframe(support): [x] held OK but approach failed ({label}).")
                continue
            if found:
                print(f"RSIKKeyframe(support): [x] held + approach solved but collide in the release scene "
                      f"({label}): {'; '.join(found)}")
                continue
            print(
                f"RSIKKeyframe(support): [OK] held + approach solved on attempt "
                f"{idx + 1}/{total} ({label})."
            )
            return held_state, approach_state, base_frame
    finally:
        if prev_redraw is not None:
            rs.EnableRedraw(prev_redraw)
    print(
        f"RSIKKeyframe(support): [X] all {total} base attempt(s) failed. Consider "
        "increasing IK_BASE_SAMPLE_RADIUS / IK_BASE_SAMPLE_MAX_ITER, or re-pick the grasp."
    )
    return None, None, None


@session_log.timed()
def _run_support_flow(bar_id: str, bar_oid, stack, after):
    """The support-robot half of the button: hold keyframe for one held bar.

    Steps: derive the hold plan (which robot, until when) -> show the moment
    the bar is built (Cindy holding it at her assembled pose, other holders in
    place) -> pick the grasp (ghost gripper) -> build the hold into the process
    and plan in its scene on the support robot's mirror -> pick the base
    (ghost robot) -> solve held + approach IK with base sampling -> preview ->
    write the split KEY_SUPPORT_* user-text on accept; the release is checked
    in its own moment once the command's planners are returned.

    Args:
        bar_id (str): the held bar's id.
        bar_oid: the held bar's Rhino object id.
        stack (contextlib.ExitStack): holds the mirror's lent planner until the command ends.
        after (list): callables run once the command's planners are returned (release check).
    """
    # * ---- 1. Hold plan: which robot takes this bar, and until when.
    bar_seq, supported, timing = collect_hold_inputs()
    try:
        hold_plan = hold_schedule.derive_hold_plan(bar_seq, supported, config.SUPPORT_ROBOT_NAMES, timing)
    except RuntimeError as exc:
        rs.MessageBox(str(exc), 0, "RSIKKeyframe")
        return
    if bar_id not in hold_plan:
        rs.MessageBox(
            f"Bar {bar_id} has supported_until set, but every stabilizer is "
            "assembled EARLIER — it never needs a hold. Nothing to solve.",
            0,
            "RSIKKeyframe",
        )
        return
    entry = hold_plan[bar_id]
    robot_name = entry["robot_name"]
    robot_id = process_source.robot_id(robot_name)
    print(
        f"RSIKKeyframe(support): {robot_name} holds {bar_id} from step "
        f"{entry['hold_start_seq']} and lets go {hold_schedule.describe_release(entry)}."
    )

    # * ---- 2. The hold is anchored to Cindy's assembled keyframe: it must be solved.
    try:
        keyframe_store.load_assembly_payload(bar_oid)
    except RuntimeError as exc:
        rs.MessageBox(str(exc), 0, "RSIKKeyframe")
        return

    # ! Focus the canvas on this step, exactly like the assembly flow does:
    # bars later in the sequence are HIDDEN (only the already-built structure
    # plus the held bar remain), and tool blocks belonging to other bars go
    # away. The held bar's own stabilizers stay visible in purple on purpose --
    # that is the "what must be built before this hold can release" cue.
    show_sequence_colors(bar_id, show_unbuilt=False)
    extra_hidden_tools = _hide_inactive_tool_blocks(bar_id)

    gripper_ghost = None
    env_token = None
    keep_highlight = False
    # Everything past the canvas focus lives in this try, so every exit path --
    # solved, cancelled, or an error -- restores the hidden bars + tools.
    try:
        bar_curve = rs.coercecurve(bar_oid)
        if bar_curve is None:
            rs.MessageBox("Could not coerce the held bar to a Curve.", 0, "RSIKKeyframe")
            return

        # * ---- 3. The backdrop the grasp is picked around: the moment the bar is
        # built (Cindy still holds it, other holders in place), without this
        # support robot.
        try:
            process = _core_process("RSIKKeyframe")
            built = process.scene_at(process_planning.movement(process, f"bars/{bar_id}", "R", "R_ungrasp"))
            _show_context(built, robot_id, SUPPORT_SOLVE_LAYER_KEY, ik_viz.get_mesh_mode())
        except Exception as exc:  # noqa: BLE001 -- context viz must not block the pick
            session_log.caught(exc)
            print(f"RSIKKeyframe(support): context preview failed ({exc}); proceeding without.")

        # * ---- 4. Grasp pick (persisted immediately).
        grasp_mm, tool0_mm = support_grasp_pick.pick_grasp_frame_on_bar(bar_curve)
        if grasp_mm is None:
            return
        keyframe_store.write_support_grasp_frame(bar_oid, grasp_mm)

        # * The hold exists in the process once its grasp is picked: solve in its scene, on its robot's mirror.
        try:
            process = _core_process("RSIKKeyframe")
            sr_mirror, template_state = process_planning.hold_solve_state(process, sc.sticky, f"bars/{bar_id}")
            hold_scene = process_planning.hold_scene(process, f"bars/{bar_id}", 0)
            sr_view = (hold_scene, robot_id)
        except (KeyError, ValueError, RuntimeError) as exc:
            rs.MessageBox(f"Cannot build the hold scene of {bar_id}: {exc}", 0, "RSIKKeyframe")
            return
        sr_planner = stack.enter_context(sr_mirror.lend())
        sr_cell = sr_mirror.cell
        # Keep a see-through gripper at the picked pose on screen from here
        # through the base pick and the solve preview (a display conduit, not
        # a baked object — no layers involved, always visible).
        ghost_meshes = support_grasp_pick.gripper_block_meshes()
        if ghost_meshes is None:
            return
        gripper_ghost = dynamic_preview.MeshPreviewConduit(ghost_meshes, alpha=0.35)
        gripper_ghost.update_xform(np_mm_to_xform(tool0_mm))
        gripper_ghost.Enabled = True
        sc.doc.Views.Redraw()
        if not _ask_accept_support(
            "Inspect the gripper preview at the picked grasp pose. "
            "Accept to proceed to base-point selection"
        ):
            print("RSIKKeyframe(support): cancelled at gripper preview.")
            return

        # * ---- 5. Base pick (persisted immediately; ghost = assigned robot).
        brep_id = support_grasp_pick.pick_walkable_brep()
        if brep_id is None:
            return

        env_token = highlight_env.highlight_env_for_ik(bar_id)
        collision_opts = _ask_collision_options(env_count=len(process.bodies))
        if collision_opts is None:
            return
        collisions, mesh_mode = collision_opts

        # * ---- 6. Base + solve loop: pick a base, solve held + approach with
        # base sampling, and on failure let the user inspect the candidates and
        # retry the same or a new base (mirrors the assembly flow).
        seed_base_frame = None
        heading_mm = None
        def release_check(base_mm, held_st, approach_st):
            """A candidate must clear the hold's release scene (the second of `hold.hold_scenes`)."""
            joints = lambda st: support_ik.extract_group_config(st, config.SUPPORT_GROUP, sr_cell)  # noqa: E731
            held_j, approach_j = (dict(zip(j["joint_names"], j["joint_values"]))
                                  for j in (joints(held_st), joints(approach_st)))
            return process_planning.hold_release_collisions(
                process, sc.sticky, f"bars/{bar_id}", process_source.pose_from_mm(base_mm), held_j, approach_j)

        # The support robot's own ghost meshes drive the base pick and the sampling viz.
        sampling_ghost_meshes = _ghost_meshes(hold_scene, robot_id, SUPPORT_SOLVE_LAYER_KEY, mesh_mode)
        held_state = approach_state = used_base = None
        while True:
            if seed_base_frame is None:
                _origin_mm, _normal, heading_mm, seed_base_frame = (
                    support_grasp_pick.pick_base_frame_on_walkable(brep_id, robot_name, sampling_ghost_meshes)
                )
                if seed_base_frame is None:
                    return
                keyframe_store.write_support_base_frame(bar_oid, seed_base_frame)

            # Sampling circle + seed arrow + per-attempt markers, kept alive
            # PAST the solve so the tried/failed history is still on screen
            # while the user decides what to do next.
            solve_brep = support_grasp_pick.as_brep(brep_id)
            solve_clip = _gather_reach_clip_curves(
                _plane_from_frame_mm(seed_base_frame), solve_brep
            )
            viz = _open_ik_sample_viz(
                seed_base_frame, config.IK_BASE_SAMPLE_RADIUS, solve_clip,
                robot_meshes=sampling_ghost_meshes,
            )
            try:
                print(f"RSIKKeyframe(support): solving {robot_name}'s held + approach IK ...")
                held_state, approach_state, used_base = _solve_support_pair_with_sampling(
                    sr_planner, template_state, seed_base_frame,
                    tool0_mm, brep_id, heading_mm, collisions,
                    viz=viz, check=release_check if collisions else None,
                )
                # Drop the moving ghost but keep the circle + markers on screen.
                viz.set_ghost_xform(None)
                if held_state is not None:
                    break

                while True:
                    action = _ask_chain_failure(
                        allow_inspect=True,
                        prompt=(
                            f"{robot_name}'s support IK failed at every sampled base. "
                            "Inspect candidates, retry the same base, retry a new base, or give up"
                        ),
                    )
                    if action == "inspect":
                        _inspect_support_candidates(
                            sr_planner, sr_view, template_state, seed_base_frame,
                            tool0_mm, collisions, mesh_mode,
                        )
                        continue
                    break
            finally:
                _close_ik_sample_viz(viz)

            if action == "retry_same_base":
                print("RSIKKeyframe(support): retrying with the same base frame.")
                continue
            if action == "retry_new_base":
                print("RSIKKeyframe(support): retrying with a different base frame.")
                seed_base_frame = None
                heading_mm = None
                continue
            print("RSIKKeyframe(support): gave up after the IK failure.")
            return

        held_cfg = support_ik.extract_group_config(held_state, config.SUPPORT_GROUP, sr_cell)
        approach_cfg = support_ik.extract_group_config(approach_state, config.SUPPORT_GROUP, sr_cell)

        # * ---- 7. Preview + accept -> write the split keys. The release is checked
        # in its own moment (core release check) once the keyframe is saved.
        _render_support_pose(sr_view, held_state, mesh_mode)
        print(f"RSIKKeyframe(support): {robot_name}'s held pose reachable. Previewing...")

        if _ask_accept_support(
            f"Accept {robot_name}'s support keyframe and save it on bar {bar_id}"
        ):
            keyframe_store.write_bar_support_keyframe(
                bar_oid, robot_name, used_base, grasp_mm, approach_cfg, held_cfg,
            )
            print(
                f"RSIKKeyframe(support): saved {robot_name}'s support keyframe "
                f"(split keys) on bar {bar_id}."
            )
            keep_highlight = True
            after.append(lambda: _core_release_report("RSIKKeyframe", bar_id, [f"bars/{bar_id}"]))
        else:
            print("RSIKKeyframe(support): rejected; bar user-text keeps only the grasp/base picks.")

    finally:
        if gripper_ghost is not None:
            gripper_ghost.Enabled = False
        if env_token is not None and not keep_highlight:
            highlight_env.revert_env_highlight(env_token)
        ik_viz.end_session()
        # Restore the canvas: un-hide the other bars' tool blocks and drop the
        # sequence colors / hidden unbuilt bars. Own try/except so a failure
        # here can never mask the real outcome (same as the assembly flow).
        try:
            _show_objects(extra_hidden_tools)
            reset_sequence_colors()
        except Exception as exc:  # noqa: BLE001
            session_log.caught(exc)
            print(f"RSIKKeyframe(support): failed to restore the canvas ({exc}); continuing.")
        sc.doc.Views.Redraw()


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


def main():
    """Run the command; planners lent by the mirrors are returned before the follow-up checks run."""
    after = []
    with contextlib.ExitStack() as stack:
        _main(stack, after)
    for task in after:
        task()


def _main(stack, after):
    """Run the dual-arm IK keyframe command end to end.

    Reloads the runtime modules and picks a bar that carries the required L/R
    tools. Reads the document into a process and syncs the bar's keyframe scenes
    into Cindy's mirror once, then loops: resolve a robot base frame (reuse
    saved / pick fresh), solve the approach -> assembled -> retreat IK chain on
    the mirror's planner (sampling base offsets on failure), preview the solved
    keyframes, and on Accept write the base frame + keyframes back onto the bar
    as user-text. Restores canvas colors / hidden tools on exit.

    Returns:
        None.
    """
    _reload_runtime_modules()
    warn_slow_ik_backend("RSIKKeyframe")
    repair_on_entry(float(config.BAR_RADIUS), "RSIKKeyframe")
    rhino_walkable_ground.ensure_ground_and_base("RSIKKeyframe")

    rs.UnselectAllObjects()
    picked = _pick_bar_and_detect_flow()
    if picked is None:
        return
    flow, target_bar_id, target_bar_oid, left_tuple, right_tuple = picked
    if flow == "support":
        _run_support_flow(target_bar_id, target_bar_oid, stack, after)
        return
    # The male/ground joint oids ARE needed past the pick now: their block origins
    # are the two grab points the base guide lines are built from.
    (left_joint_oid, left_tool_oid) = left_tuple
    (right_joint_oid, right_tool_oid) = right_tuple

    # Base-placement guides (the reference lines): drawn before the walkable-ground
    # pick so they are on screen for the whole base pick.
    # ! The L/R tools are never changed here, whichever way the base stands or turns:
    # ! only RSUpdatePreview and RSJointEdit set them.
    joint_a_mm = block_instance_xform_mm(left_joint_oid)[:3, 3]
    joint_b_mm = block_instance_xform_mm(right_joint_oid)[:3, 3]
    guide_diag = _draw_base_guides_for_bar(
        target_bar_oid, target_bar_id, joint_a_mm, joint_b_mm
    )
    # A base saved on the bar that faces the other way is the user's choice of
    # side (a Flip or a NewPick of an earlier run): draw the guides on that side.
    saved_side_base = _read_saved_assembly_base_frame(target_bar_oid)
    if (guide_diag is not None and saved_side_base is not None
            and float(np.dot(saved_side_base[:3, 0], guide_diag["heading"])) < 0.0):
        print("RSIKKeyframe: the base saved on this bar stands on the other side; "
              "the guides follow it.")
        _draw_base_guides_for_bar(
            target_bar_oid, target_bar_id, joint_a_mm, joint_b_mm, flip=True
        )

    extra_hidden_tools, tool0_left_final, tool0_right_final = _collect_target_context(
        target_bar_id,
        left_tool_oid,
        right_tool_oid,
    )

    # * The movements are the process's transfer / insert / retreat (+ home), synced into Cindy's mirror;
    # * the tool blocks just placed are the flange targets. Previews draw the same scene posed by the solves.
    try:
        process = _core_process("RSIKKeyframe")
        bar = f"bars/{target_bar_id}"
        mirror, movements = process_planning.keyframe_movements(process, sc.sticky, bar)
        scene = process.scene_at(process_planning.movement(process, bar, "J", "J_transfer"))
        robot_id = process.actions[f"{target_bar_id}_J"].robot
        _use_preview(scene, robot_id)
        planner = stack.enter_context(mirror.lend())
        rcell = mirror.cell
        neutral_seed_state = movements["M3"].start_state.copy()
    except Exception as exc:  # noqa: BLE001 -- also pybullet / compas_fab / file errors: restore the canvas
        session_log.caught(exc)
        rs.MessageBox(f"Cannot build the movements of {target_bar_id}: {type(exc).__name__}: {exc}", 0,
                      "RSIKKeyframe")
        _show_objects(extra_hidden_tools)
        reset_sequence_colors()
        base_guide_viz.clear_base_guides()
        return

    env_token = None
    keep_highlight = False
    # * The base the bar has now, and whether it carries keyframes. The base is written as soon as one is picked (so a
    #   Ctrl+C mid-solve keeps it), but when the command then ends without saving new keyframes, the old keyframes
    #   would stand at a base they were not solved for (stale IK, plan check B15): the old base goes back in `finally`.
    #   Not after SaveBaseAndExit, which keeps the picked base on purpose.
    original_base = _read_saved_assembly_base_frame(target_bar_oid)
    had_keyframes = keyframe_store.has_ik_keyframe(target_bar_oid)
    keyframes_saved = False
    base_kept = False
    try:
        sc.doc.Views.Redraw()

        # Green = what this solve collides with: the bars in the planning scene, as the core decides.
        env_token = highlight_env.highlight_env_for_ik(target_bar_id, scene)

        collision_opts = _ask_collision_options(env_count=len(process.bodies), offer_base_search=True)
        if collision_opts is None:
            return
        collisions, mesh_mode, base_search_mode, post_optimize = collision_opts

        # * The moment of this bar's transfer without Cindy: the built bars and the
        # support robots holding bars at this step, where the collision scene has
        # them. They are real obstacles for this solve, so the base pick shows them.
        try:
            _show_context(scene, robot_id, _PREVIEW["layer"], mesh_mode)
        except Exception as exc:  # noqa: BLE001 -- context viz must not block the solve
            session_log.caught(exc)
            print(f"RSIKKeyframe: context preview skipped ({exc}).")

        seed_base_frame = None
        brep_id = None
        heading_mm = None
        saved_base = _read_saved_assembly_base_frame(target_bar_oid)
        allow_saved_base_prompt = True
        # InspectCandidates' ranking along the chain, by base: reopening it at the same base is quick.
        inspect_cache = {}
        # Arm reach volumes, built once and reused by every ghost this run.
        reach_meshes = _reach_sphere_meshes(rcell)
        # DEBUG view (config.DEBUG_BASE_REGION): marks where the base can stand at all; gone when `stack` closes.
        stack.callback(base_search_viz.hide)
        stack.enter_context(base_region_viz.painted(
            target_bar_oid, movements, process.robots[robot_id].urdf, planner))

        while True:
            # A base is "freshly decided" this turn only when we don't already
            # hold one: the first turn, or after RetryNewBase cleared it. On
            # RetrySameBase seed_base_frame is still set, so the save/continue
            # off-ramp below is skipped and we go straight back into the solve.
            base_freshly_decided = seed_base_frame is None
            base_resolution = _resolve_seed_base_frame(
                neutral_seed_state,
                saved_base,
                seed_base_frame,
                brep_id,
                heading_mm,
                allow_saved_base_prompt,
                reach_meshes=reach_meshes,
                bar_oid=target_bar_oid,
                bar_id=target_bar_id,
                joint_a_mm=joint_a_mm,
                joint_b_mm=joint_b_mm,
            )
            if base_resolution is None:
                return
            seed_base_frame, brep_id, heading_mm, allow_saved_base_prompt = base_resolution

            # Persist the base frame ASAP so a Ctrl+C mid-IK still leaves it on
            # the bar for the next run's reuse path.
            _write_assembly_base_frame(target_bar_oid, seed_base_frame)

            # The tools stay as they are, however the base stands or turns (see the bar
            # pick above). Say so when they no longer fit it, so crossed arms are no surprise.
            if base_freshly_decided:
                try:
                    if rhino_tool_place.tools_cross_at_base(target_bar_id, seed_base_frame):
                        print("RSIKKeyframe: from this base the left tool's joint is on the robot's right, "
                              "so the arms cross. The tools are left as they are; swap them with "
                              "RSJointEdit if that is not intended.")
                except Exception as exc:  # noqa: BLE001 -- a hint only, never block the solve
                    session_log.caught(exc)

            # ! Off-ramp: with the base pose now set + saved, let the user stop
            # here and run the (slow) keyframe IK solve headlessly instead of in
            # Rhino. "Save and exit" just returns -- the base is already on the bar
            # and the headless solver reads it via `--base saved`. Only offered on a
            # freshly-decided base (not RetrySameBase); Enter = Continue keeps the
            # normal in-Rhino solve for the default path.
            if base_freshly_decided:
                # Keep a translucent ghost of the robot at the chosen base visible
                # while the user decides Continue vs SaveBaseAndExit -- it used to
                # vanish the moment the base pick finished (the pick's own
                # mesh_preview conduit closed on return).
                base_ghost = dynamic_preview.MeshPreviewConduit(
                    _bake_robot_meshes_at_zero(), alpha=0.4,
                    extra_meshes=reach_meshes,
                )
                base_ghost.Enabled = True
                base_ghost.update_xform(np_mm_to_xform(seed_base_frame))
                try:
                    decision = _ask_save_base_or_continue()
                finally:
                    base_ghost.Enabled = False
                    sc.doc.Views.Redraw()
                if decision == "cancel":
                    print("RSIKKeyframe: cancelled at the base save/continue prompt.")
                    return
                if decision == "repick":
                    # Straight back to the top of this loop, which re-resolves a
                    # base whenever seed_base_frame is None.  Unlike the
                    # RetryNewBase paths below, allow_saved_base_prompt stays
                    # TRUE on purpose: Repick means "take me back to the
                    # Reuse / NewPick / Flip prompt", and the base just placed
                    # becomes the candidate there -- so Flip can move it to the
                    # other side without re-picking from scratch.
                    print("RSIKKeyframe: back to the base-frame prompt.")
                    saved_base = seed_base_frame
                    seed_base_frame = None
                    heading_mm = None
                    brep_id = None
                    allow_saved_base_prompt = True
                    continue
                if decision == "save_and_exit":
                    base_kept = True
                    print(
                        f"RSIKKeyframe: base frame saved on bar '{target_bar_id}'; "
                        "skipped the in-Rhino IK solve.\n"
                        "  Solve its keyframes later with RSIKKeyframe (Reuse) or "
                        "RSIKKeyframeAll; RSExportProcess writes the base into the process."
                    )
                    return

            # ---- IK + viewport-redraw lock around the solve+preview block.
            rs.EnableRedraw(False)
            # Open the base-sampling viz and keep it alive PAST the solve so the
            # drawn circle + tried-sample markers + seed arrow stay visible through
            # the accept/retry prompt below (the user can see which bases were
            # tried). It is torn down in the `finally` once they decide.
            _solve_brep = _as_brep(brep_id) if brep_id is not None else None
            _solve_clip = _gather_reach_clip_curves(
                _plane_from_frame_mm(seed_base_frame), _solve_brep
            )
            viz = _open_ik_sample_viz(
                seed_base_frame, config.IK_BASE_SAMPLE_RADIUS, _solve_clip
            )
            resolved = False
            try:
                # * S
                print("RSIKKeyframe: solving M1->M2->M3 IK chain ...")
                too_close_at = []
                tried_bases = []  # every base the solve tried, for InspectCandidates' NextBase / PrevBase
                margins = []  # the certified margin of the base that solved
                solved, used_base = _solve_chain_with_sampling(
                    planner, movements, seed_base_frame,
                    brep_id, heading_mm, collisions,
                    viz=viz, urdf=process.robots[robot_id].urdf, base_search=base_search_mode,
                    scene=scene, robot_id=robot_id, tight_out=too_close_at,
                    process=process, bar=bar, post_optimize=post_optimize,
                    tried_out=tried_bases, chain_cache=inspect_cache, margin_out=margins,
                )
                # Drop the moving ghost robot but keep the circle + tried markers +
                # seed arrow, so the "what was tried" history stays on screen without
                # overlapping the assembled-pose preview shown below.
                viz.set_ghost_xform(None)
                if solved is None:
                    rs.EnableRedraw(True)
                    # ssik and collisions on: InspectCandidates shows every chain of IK branches at the
                    # seed base (the ranked solve's table), its overlaps red, and ResolveCollision.
                    allow_inspect = config.IK_BACKEND == "ssik" and collisions
                    hint = ("\n\nInspectCandidates shows every chain of IK branches at each base tried, the best "
                            "base first (NextBase / PrevBase); ResolveCollision there moves the base to clear one."
                            if allow_inspect else "")
                    wrist = (f"\n\nAt {len(too_close_at)} base(s) ({', '.join(too_close_at)}) the chain solved, but "
                             f"wrist 1 came within {1000.0 * float(config.OWN_TOOL_MIN_GAP_M):.1f} mm of its tool "
                             "(the poses are in the command history)." if too_close_at else "")
                    rs.MessageBox("IK failed for the assembly chain (all samples exhausted)." + wrist + hint, 0,
                                  "RSIKKeyframe")
                    # * What ResolveCollision needs; its preview is the one below (BackToCandidates
                    #   instead of RetrySameBase), and what the user decides there comes back here.
                    resolve_ctx = SimpleNamespace(
                        cache=inspect_cache, parts=None, process=process, bar=bar, robot_id=robot_id, scene=scene,
                        brep_id=brep_id, viz=viz, check_collision=collisions,
                        preview=lambda done, prompt: _preview_solved(
                            done, movements, scene, robot_id, mesh_mode, prompt, back_label="BackToCandidates",
                            check_collision=collisions))
                    decided = None
                    while True:
                        action = _ask_chain_failure(allow_inspect)
                        if action == "inspect":
                            decided = _inspect_ssik_candidates(
                                planner, movements, seed_base_frame, mesh_mode, resolve_ctx,
                                # ? The optimised search does not try the arms at the picked base: shown all the same.
                                bases=tried_bases + ([] if any(label == "seed" for label, _frame in tried_bases)
                                                     else [("your base", seed_base_frame)]),
                            )
                            if decided is not None:
                                break
                            continue
                        break
                    if decided is not None:
                        action, solved, used_base = decided
                        resolved = True
                    elif action == "retry_same_base":
                        print("RSIKKeyframe: retrying the IK chain with the same robot base frame.")
                        saved_base = seed_base_frame
                        brep_id = _resolve_sampling_brep_for_base(seed_base_frame, brep_id)
                        allow_saved_base_prompt = False
                        ik_viz.end_session()
                        continue
                    elif action == "retry_new_base":
                        print("RSIKKeyframe: retrying the IK chain with a different robot base frame.")
                        saved_base = seed_base_frame
                        seed_base_frame = None
                        heading_mm = None
                        brep_id = None
                        allow_saved_base_prompt = False
                        ik_viz.end_session()
                        continue
                    else:
                        print("RSIKKeyframe: gave up after IK chain failure.")
                        return

                # used_base may differ from seed_base_frame if the sampling fallback
                # (or ResolveCollision) found a better location; it is the base all three
                # keyframes share. Ask INSIDE the try so the sampling viz (circle + tried
                # markers + seed arrow) is still on screen while the user decides.
                stored_base = used_base
                if not resolved:
                    # * Optimize: post-optimise the chain on screen (best branch, then ResolveCollision's two passes
                    #   from its base) and show the result; as often as asked.
                    can_optimize = collisions and config.IK_BACKEND == "ssik"
                    prompt = ("IK preview ready. Accept, optimize for clearance, retry the same base, retry a new "
                              "base, or give up" if can_optimize else
                              "IK preview ready. Accept, retry the same base, retry a new base, or give up")
                    # ? The base search, or the solve's clearance pass, may have moved it: say so before Accept.
                    if (float(np.linalg.norm(used_base[:3, 3] - seed_base_frame[:3, 3])) > 0.5
                            or abs(_turn_deg(seed_base_frame, used_base)) > 0.05):
                        moved = _move_words(seed_base_frame, used_base, _turn_deg(seed_base_frame, used_base))
                        print(f"RSIKKeyframe: the chain solved at a base {moved} from yours.")
                        prompt = f"IK preview at a base {moved} from yours. " + prompt[len("IK preview ready. "):]
                    prompt += _margin_note(margins[-1] if margins else None)
                    while True:
                        action = _preview_solved(
                            solved, movements, scene, robot_id, mesh_mode, prompt,
                            check_collision=collisions, allow_optimize=can_optimize,
                        )
                        if action != "optimize":
                            break
                        try:
                            better, better_base = _post_optimize(
                                planner, movements, solved, stored_base, process=process, bar=bar,
                                robot_id=robot_id, scene=scene, brep_id=brep_id)
                        except Exception as exc:  # noqa: BLE001 -- never lose the solved chain to it
                            session_log.caught(exc)
                            print(f"RSIKKeyframe: Optimize failed ({type(exc).__name__}: {exc}); the chain on "
                                  "screen stays.")
                            continue
                        if better is solved:
                            print("RSIKKeyframe: Optimize found nothing better; the chain on screen stays.")
                            continue
                        solved, stored_base = better, better_base
                        moved = _move_words(used_base, stored_base, _turn_deg(used_base, stored_base))
                        certify_ctx = SimpleNamespace(parts=None, process=process, bar=bar, robot_id=robot_id)
                        sigmas = _certify(planner, movements, solved, stored_base, robot_id=robot_id,
                                          parts=_nudge_parts(planner, certify_ctx, movements))
                        prompt = (f"IK preview, optimized: {moved} from where the chain solved. Accept saves this "
                                  "base and the keyframes" + _margin_note(sigmas))
            finally:
                rs.EnableRedraw(True)
                # Tear down this attempt's sampling viz now that the user has seen it
                # and decided; a fresh viz is opened on the next loop turn (retry).
                _close_ik_sample_viz(viz)
                viz = None

            if action == "accept":
                _write_assembly_base_frame(target_bar_oid, stored_base)
                _write_assembly_keyframes(
                    target_bar_oid, solved["M1"], solved["M2"], solved["M3"], rcell,
                )
                keyframes_saved = True
                # ! Release check: if any hold's release follows this bar, its
                # ! scene is now determined -- check it once the planners are
                # ! returned. Report-only: the accepted assembly keyframe is
                # ! never lost to a support-side problem.
                after.append(lambda: _core_release_report("RSIKKeyframe", target_bar_id))
                keep_highlight = True
                break

            if action == "retry_same_base":
                print("RSIKKeyframe: retrying IK with the same robot base frame.")
                _write_assembly_base_frame(target_bar_oid, stored_base)
                saved_base = stored_base
                seed_base_frame = stored_base
                heading_mm = _heading_mm_from_base_frame(stored_base)
                brep_id = _resolve_sampling_brep_for_base(stored_base, brep_id)
                allow_saved_base_prompt = False
                ik_viz.end_session()
                continue

            if action == "retry_new_base":
                print("RSIKKeyframe: retrying IK with a different robot base frame.")
                # ? After ResolveCollision the base on offer is still yours, not the resolved one.
                saved_base = seed_base_frame if resolved else stored_base
                seed_base_frame = None
                heading_mm = None
                brep_id = None
                allow_saved_base_prompt = False
                ik_viz.end_session()
                continue

            if resolved:
                print("RSIKKeyframe: gave up; bar keyframes unchanged; the resolved base was not kept.")
            else:
                print("RSIKKeyframe: gave up; bar keyframes unchanged.")
            return

    finally:
        if had_keyframes and original_base is not None and not keyframes_saved and not base_kept:
            try:
                current = _read_saved_assembly_base_frame(target_bar_oid)
                if current is None or not np.allclose(current, original_base, atol=1e-6):
                    _write_assembly_base_frame(target_bar_oid, original_base)
                    print("RSIKKeyframe: no new keyframes, so the bar's base from before is put back: its saved "
                          "keyframes belong to it.")
            except Exception as exc:  # noqa: BLE001 -- never fail the command's cleanup
                session_log.caught(exc)
        rs.EnableRedraw(True)
        ik_viz.end_session()
        if env_token is not None and not keep_highlight:
            highlight_env.revert_env_highlight(env_token)
        # Base guide lines are transient: gone on EVERY exit -- solved, ESC at any
        # prompt, or an exception. Its own try/except so a failure here can never
        # mask the real outcome (same reason as the color restore below).
        try:
            base_guide_viz.clear_base_guides()
            sc.doc.Views.Redraw()
        except Exception as exc:  # noqa: BLE001
            session_log.caught(exc)
            print(f"RSIKKeyframe: failed to clear base guide lines ({exc}); continuing.")
        # Restore canvas exactly like RSSequenceEdit exit path.
        try:
            _show_objects(extra_hidden_tools)
            reset_sequence_colors()
        except Exception as exc:  # noqa: BLE001 -- never let cleanup mask the real outcome
            session_log.caught(exc)
            print(f"RSIKKeyframe: failed to restore sequence colors ({exc}); continuing.")


if __name__ == "__main__":
    session_log.run(__file__, main)
