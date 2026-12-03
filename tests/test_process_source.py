"""`core.process_source` on a fake Rhino document (`fake_rhino`): three bars, a hold, a fake bar, one walkable ground.

Same layout as `test_process_builder.py`, but read through the Rhino API as RSExportProcess does, in mm.
"""

import importlib

import numpy as np
import pytest

import fake_rhino
from fake_rhino import Brep, Doc, Obj
from test_process_builder import CINDY_URDF, PKG

pytestmark = pytest.mark.skipif(not CINDY_URDF.is_file(), reason="asset/husky_urdf submodule not checked out")

DOWN = np.diag([1.0, -1.0, -1.0])     # z axis pointing down: 180° about x
TURN = np.diag([-1.0, -1.0, 1.0])     # the T20/Ground seat: 180° about z


def _xform(rotation, position) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation, position
    return matrix


@pytest.fixture
def source(request):
    """A fake document installed as the Rhino API; yields the `core.process_source` module over it.

    Parametrized indirectly, the parameter is extra user text on B2, e.g. `{"supported_release": "after_insert"}`.
    """
    from core import config, joint_name_conventions as jnc
    from core.robotic_tool import get_active_pair

    b2_text = {"supported_until": "B3", **getattr(request, "param", {})}
    doc = Doc()
    for bar, y, z, seq, extra in (("B1", 0, 50, 1, {}), ("B2", 300, 50, 2, b2_text),
                                  ("B3", 150, 100, 3, {}), ("B4", 600, 50, 4, {"scaffolding.fake_bar": "1"})):
        doc.add(Obj(config.LAYER_BAR_CENTERLINES, {"bar_type": "scaffolding_bar", "bar_id": bar, "bar_seq": str(seq),
                                                   config.KEY_BAR_WALKABLE_GROUND_IDS: "WG0", **extra},
                    start=(0, y, z), end=(1000, y, z)))
    doc.add(Obj(config.LAYER_WALKABLE_GROUND, {config.KEY_WALKABLE_GROUND_ID: "WG0"}, brep=Brep((-2500, 2500, -2500,
                                                                                                  2500))))
    tcp = {side: tool.M_tcp_from_block for side, tool in get_active_pair().items()}
    names = {side: tool.name for side, tool in get_active_pair().items()}
    halves = [("G1-T20-0", jnc.GROUND, "T20_Ground", "B1", (200, 0, 0), "left"),
              ("G1-T20-1", jnc.GROUND, "T20_Ground", "B1", (800, 0, 0), "right"),
              ("G2-T20-0", jnc.GROUND, "T20_Ground", "B2", (800, 300, 0), "right"),
              ("J1-2", jnc.FEMALE, "T20_Female", "B1", (500, 0, 50), None),
              ("J1-2", jnc.MALE, "T20_Male", "B2", (200, 300, 50), "left"),
              ("J1-3", jnc.FEMALE, "T20_Female", "B1", (300, 0, 50), None),
              ("J1-3", jnc.MALE, "T20_Male", "B3", (300, 50, 100), "left"),
              ("J2-3", jnc.FEMALE, "T20_Female", "B2", (600, 300, 50), None),
              ("J2-3", jnc.MALE, "T20_Male", "B3", (600, 250, 100), "right"),
              ("J4-3", jnc.FEMALE, "T20_Female", "B4", (900, 600, 50), None)]
    for jid, subtype, block, bar, position, side in halves:
        xform = _xform(DOWN, position)
        doc.add(Obj(jnc.joint_layer(subtype), {jnc.UT_JOINT_ID: jid, jnc.UT_PARENT_BAR: bar},
                    name=jnc.object_name(jid, subtype), block=block, xform=xform))
        if side:
            seat = _xform(TURN if subtype == jnc.GROUND else np.eye(3), (0, 0, 0))
            tool0 = xform @ np.linalg.inv(tcp[side] @ seat)
            doc.add(Obj(config.LAYER_TOOL_INSTANCES, {jnc.UT_JOINT_ID: jid, jnc.UT_TOOL_NAME: names[side]},
                        block="tool", xform=tool0))
    grasp = _xform(np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float), (500, 300, 50))
    b2 = next(oid for oid, o in doc.objects.items() if o.text.get("bar_id") == "B2")
    doc.objects[b2].text[config.KEY_SUPPORT_GRASP_FRAME] = str(grasp.tolist())
    fake_rhino.install(doc)
    try:
        yield importlib.import_module("core.process_source")  # * fresh: uninstall() drops it from sys.modules
    finally:
        fake_rhino.uninstall()


def test_document_becomes_a_valid_process(source, tmp_path):
    """Bodies, mates, robots and actions; written and read back with no A or B errors."""
    from scaffolding_assembly_core.process import write
    from scaffolding_assembly_core.process.plan_check import check_plan

    result = source.RhinoProcessSource("RSExportProcess").build()
    process = write(result.process, tmp_path / "process", package_dirs=[PKG])
    assert process.schedule == ("B1_J", "B1_R", "B2_J", "B2_H", "B2_R", "B3_J", "B3_R", "B2_HR")
    assert "bars/B4" not in process.bodies and "joints/J4-3_female" not in process.bodies
    assert any("fake bars" in p for p in result.problems)
    assert ("joints/J1-2_female", "joints/J1-2_male") in process.mates
    assert ("ground/WG0", "joints/G1-T20-0_ground") in process.mates
    assert process.bodies["joints/J1-2_male"].part == "T20/Male" and process.bodies["joints/J1-2_male"].mount == \
        "bars/B2"
    bar = process.bodies["bars/B1"]
    assert np.allclose(bar.assembly_pose.position, (0.5, 0.0, 0.05)) and bar.geometry.collision[0].height == pytest.approx(1)
    assert process.producer.command == "RSExportProcess"
    insert = next(m for m in process.actions["B1_J"].movements if m.id == "B1_J_insert")
    assert np.allclose(insert.line["robots/cindy/left_ur_arm_tool0"].direction, (0, 0, -1))
    report = check_plan(process)
    assert report.ok, report.errors


def test_export_range_never_reads_the_later_bars(source, tmp_path):
    """A range export B2..B2: B3 and its halves are never read (and not reported), B2's hold has no release, the
    range is recorded in the producer; From B3 starts with B1 and B2 built and Alice holding B2."""
    from scaffolding_assembly_core.process import write
    from scaffolding_assembly_core.process.plan_check import check_plan

    result = source.RhinoProcessSource("RSExportProcess").build(export_range=("B2", "B2"))
    process = write(result.process, tmp_path / "until_B2", package_dirs=[PKG])
    assert process.schedule == ("B2_J", "B2_H", "B2_R")
    assert "bars/B3" not in process.bodies and not process.halves_of("bars/B3")
    assert not any("no live parent bar" in p for p in result.problems), result.problems
    assert process.actions["B2_H"].supports_until == ()
    assert process.producer.command == "RSExportProcess B2..B2"
    report = check_plan(process)
    assert report.ok, report.errors

    result = source.RhinoProcessSource("RSExportProcess").build(export_range=("B3", "B3"))
    process = write(result.process, tmp_path / "from_B3", package_dirs=[PKG])
    assert process.schedule == ("B3_J", "B3_R", "B2_HR")
    first = process.actions["B3_J"].movements[0].start
    assert first.built >= {"bars/B1", "bars/B2"}
    assert [h.to for h in first.attached["bars/B2"]] == ["robots/alice/ur_arm_tool0"]
    report = check_plan(process)
    assert report.ok, report.errors
    # * B2's hold began before From: its release has no bar_holding in the folder, a warning only.
    assert [w for w in report.warnings if w.startswith("B12")] == [
        "B12: B2_HR: no earlier bar_holding of bars/B2 by robots/alice"]


@pytest.mark.parametrize("source", [{"supported_release": "after_insert"}], indirect=True)
def test_hold_lets_go_after_the_insert(source, tmp_path):
    """B2 held until B3, AfterInsert: Alice lets go of B2 between B3's insert and Cindy's release of B3."""
    from scaffolding_assembly_core.process import write
    from scaffolding_assembly_core.process.plan_check import check_plan

    result = source.RhinoProcessSource("RSExportProcess").build()
    process = write(result.process, tmp_path / "process", package_dirs=[PKG])
    assert process.schedule == ("B1_J", "B1_R", "B2_J", "B2_H", "B2_R", "B3_J", "B2_HR", "B3_R")
    assert process.actions["B2_H"].supports_until == ("bars/B3",)
    # * Cindy still grips B3 while Alice lets go.
    assert process.actions["B2_HR"].movements[0].start.robots.get("robots/cindy") is not None
    report = check_plan(process)
    assert report.ok, report.errors


@pytest.mark.parametrize("source", [{"supported_release": "before_insert"}], indirect=True)
def test_hold_lets_go_before_the_insert(source, tmp_path):
    """B2 held until B3, BeforeInsert: Alice lets go before B3's insert, so B3 is left out of `supports_until` and
    the plan check B12 still passes."""
    from scaffolding_assembly_core.process import write
    from scaffolding_assembly_core.process.plan_check import check_plan

    result = source.RhinoProcessSource("RSExportProcess").build()
    process = write(result.process, tmp_path / "process", package_dirs=[PKG])
    assert process.schedule == ("B1_J", "B1_R", "B2_J", "B2_H", "B2_R", "B2_HR", "B3_J", "B3_R")
    assert process.actions["B2_H"].supports_until == ()
    report = check_plan(process)
    assert report.ok, report.errors


def test_keyframe_groups_merge():
    """Rhino's per-arm keyframe record becomes one joint map; a support record is one group."""
    from core.process_source import joints_from_groups

    groups = {"left": {"joint_names": ["a", "b"], "joint_values": [1, 2]},
              "right": {"joint_names": ["c"], "joint_values": [3]}}
    assert joints_from_groups(groups) == {"a": 1.0, "b": 2.0, "c": 3.0}
    assert joints_from_groups({"joint_names": ["x"], "joint_values": [0.5]}) == {"x": 0.5}
    assert joints_from_groups(None) is None


def test_keyframe_lifts_move_into_the_window():
    """A shoulder lift a whole turn outside -270° to +90° is read as the same pose inside it; other joints stay."""
    from core.process_source import joints_from_groups

    pan, lift = "ur_arm_shoulder_pan_joint", "ur_arm_shoulder_lift_joint"
    joints = joints_from_groups({"joint_names": [pan, lift], "joint_values": list(np.radians([400.0, 328.3]))})
    assert np.degrees([joints[pan], joints[lift]]) == pytest.approx([400.0, -31.7])
    inside = float(np.radians(-90.0))
    groups = {"left": {"joint_names": ["left_ur_arm_shoulder_lift_joint"], "joint_values": [inside]},
              "right": {"joint_names": ["right_ur_arm_shoulder_lift_joint"], "joint_values": [np.radians(252.6)]}}
    joints = joints_from_groups(groups)
    assert joints["left_ur_arm_shoulder_lift_joint"] == inside
    assert np.degrees(joints["right_ur_arm_shoulder_lift_joint"]) == pytest.approx(-107.4)


PAN, LIFT, ELBOW, WRIST = (f"left_ur_arm_{joint}_joint" for joint in ("shoulder_pan", "shoulder_lift", "elbow",
                                                                         "wrist_1"))
FULL, WINDOW, HALF = (-2 * np.pi, 2 * np.pi), (-1.5 * np.pi, 0.5 * np.pi), (-np.pi, np.pi)


def _chain(poses_deg, home_deg, limits):
    """`chain_joints` in degrees: (the poses, the joints without a common turn)."""
    from core.process_source import chain_joints

    poses, split = chain_joints([None if pose is None else {n: float(np.radians(v)) for n, v in pose.items()}
                                 for pose in poses_deg],
                                {n: float(np.radians(v)) for n, v in home_deg.items()}, limits)
    return [None if pose is None else {n: float(np.degrees(v)) for n, v in pose.items()} for pose in poses], split


def test_a_chain_takes_the_turn_nearest_home():
    """B165: the right pan at -308° is the pose at +52°, 28° from home instead of 388°; all three poses move alike."""
    poses, split = _chain([{PAN: -307.9}, {PAN: -300.0}, {PAN: -310.0}], {PAN: 79.9}, {PAN: FULL})
    assert [pose[PAN] for pose in poses] == pytest.approx([52.1, 60.0, 50.0]) and split == []


def test_a_chain_stays_on_one_turn_when_a_pose_alone_would_not():
    """Home at 0°: 170° is nearest as it is and 190° alone would be -170°, but the three keep one turn."""
    poses, _split = _chain([{WRIST: 170.0}, {WRIST: 190.0}, {WRIST: 175.0}], {WRIST: 0.0}, {WRIST: FULL})
    assert [pose[WRIST] for pose in poses] == pytest.approx([170.0, 190.0, 175.0])
    # * Written a turn apart by the IK (179° then -179°): the same turn again, 2° apart.
    poses, _split = _chain([{WRIST: 179.0}, {WRIST: -179.0}], {WRIST: 0.0}, {WRIST: FULL})
    assert poses[1][WRIST] - poses[0][WRIST] == pytest.approx(2.0)


def test_a_chain_keeps_to_the_limits_before_home():
    """Nearest home would leave the limits at one pose: the turn that keeps every pose inside is taken."""
    limits = {WRIST: (float(np.radians(-240.0)), float(np.radians(240.0)))}
    poses, split = _chain([{WRIST: 100.0}, {WRIST: 110.0}], {WRIST: -200.0}, limits)
    assert [pose[WRIST] for pose in poses] == pytest.approx([100.0, 110.0]) and split == []
    # * The lift's window and the elbow's range are one turn wide: home has no say.
    poses, split = _chain([{LIFT: -31.7, ELBOW: 100.0}], {LIFT: -300.0, ELBOW: -160.7}, {LIFT: WINDOW, ELBOW: HALF})
    assert poses[0] == pytest.approx({LIFT: -31.7, ELBOW: 100.0}) and split == []


def test_a_chain_across_a_limit_is_named():
    """No single turn holds a chain that crosses the lift's window: each pose is written inside, and the joint named."""
    poses, split = _chain([{LIFT: 85.0}, {LIFT: -265.0}], {LIFT: 0.0}, {LIFT: WINDOW})
    assert [pose[LIFT] for pose in poses] == pytest.approx([85.0, -265.0]) and split == [LIFT]


def test_a_chain_leaves_unsolved_poses_and_other_joints():
    """A pose not solved stays None; a joint that is no arm joint is not touched; values on their turn stay exact."""
    value = float(np.radians(12.3))
    from core.process_source import chain_joints

    poses, split = chain_joints([{PAN: value, "gripper": 9.0}, None], {}, {PAN: FULL})
    assert poses == [{PAN: value, "gripper": 9.0}, None] and split == []
    assert chain_joints([None, None], {}, {}) == ([None, None], [])


def test_branch_step_names_the_joint_that_turns_most():
    """B39: wrist 3 from -180.5° to +180° is half a degree; the pan's 120° is the step that tells the branches apart."""
    from core.process_source import branch_step

    approach = {n: float(np.radians(v)) for n, v in {PAN: -32.8, ELBOW: 44.9, WRIST: -180.5}.items()}
    held = {n: float(np.radians(v)) for n, v in {PAN: -152.8, ELBOW: -41.5, WRIST: 180.0}.items()}
    name, step = branch_step([approach, None, held])
    assert name == PAN and np.degrees(step) == pytest.approx(120.0)
    assert branch_step([approach]) == (None, 0.0)


@pytest.mark.parametrize("name, actions", [("YH_ik_test.3dm", 5), ("examples/Example4_two_box.3dm", 45)])
def test_real_documents_write(name, actions, tmp_path):
    """Real documents (read with rhino3dm) become processes that pass the file checks; bars without tools are named."""
    pytest.importorskip("rhino3dm")
    from pathlib import Path
    from scaffolding_assembly_core.process import write

    fake_rhino.install(fake_rhino.doc_from_3dm(Path(__file__).resolve().parents[1] / name))
    try:
        result = importlib.import_module("core.process_source").RhinoProcessSource("RSExportProcess").build()
    finally:
        fake_rhino.uninstall()
    process = write(result.process, tmp_path / "process", package_dirs=[PKG])
    assert len(process.actions) == actions
    assert any("needs a left and a right tool" in p for p in result.problems)


def test_geometry_cache_keeps_objects(source):
    """Two builds with one cache share every Geometry, Tool and robot model; a resized bar gets a new Geometry."""
    from scaffolding_assembly_core.process.scenes import process_model

    store = {}
    first = source.RhinoProcessSource("x", source.geometry_cache(store)).build().process
    second = source.RhinoProcessSource("x", source.geometry_cache(store)).build().process
    assert all(second.bodies[b].geometry is first.bodies[b].geometry for b in first.bodies)
    assert len({id(body.geometry) for body in first.bodies.values()}) == len(first.bodies)  # never shared
    assert all(second.tools[t] is first.tools[t] for t in first.tools)
    assert process_model(second, "robots/cindy") is process_model(first, "robots/cindy")
    rs = __import__("rhinoscriptsyntax")
    b1 = next(oid for oid in rs.AllObjects() if rs.GetUserText(oid, "bar_id") == "B1")
    rs.coercerhinoobject(b1).end = (900, 0, 50)
    third = source.RhinoProcessSource("x", source.geometry_cache(store)).build().process
    assert third.bodies["bars/B1"].geometry is not first.bodies["bars/B1"].geometry
    assert third.bodies["bars/B2"].geometry is first.bodies["bars/B2"].geometry
