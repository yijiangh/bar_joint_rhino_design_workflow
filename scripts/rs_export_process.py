#! python 3
# Python packages: requirements-rhino.txt, installed and put on sys.path by `rhino_env.activate()` below.
"""RSExportProcess - write the document as a schema 2 process folder, then run the file and plan checks.

The process comes from `core.process_source.RhinoProcessSource` (bars, halves, ground, obstacles, robots, tools, mates,
and the actions built from each bar's keyframes) and is written by the core's `write`. Bars without IK are exported
with `null` bases and joints. `source/` gets a copy of the document as it is open, saved or not, and the two registries;
your own .3dm is never written. Writing needs no compas_fab or tamp. It is the only export command.

Before anything is written it checks Cindy's saved poses for wrist 1 closer than `config.OWN_TOOL_MIN_GAP_M` to the tool
on that arm (`core.process_planning.bar_own_tool_gaps`, the bars CheckIK paints red). That is an error, as a collision:
the export stops and names each pose, e.g. "B35 assembled: right wrist 1 is 0.36 mm from its tool (needs 1.0 mm)". The
check runs on Cindy's planning world (PyBullet); when it cannot run, the export stops too and says why.

After the write it checks every pose of the plan for collisions of any robot (`core.ik_check.plan_collisions`, what
CheckIK runs; about a minute for 34 bars). The plan checks (B) do not look for them. A collision does not stop the
export: the files are there, and the final box opens with a warning that names each pose. So does every hold whose
support robot has no arm pose or no grasp picked: that robot is missing from the check until its next hold.

First it asks which bars to export (`core.rhino_export_range`): Enter or All exports every bar; FromBar / UntilBar pick
a range. A range export holds the bars up to Until and the actions of From..Until, the earlier bars built in its first
state (`process_builder.cut_to_range`); the range goes into `producer.command`.

Then a folder dialog asks for the process folder itself: pick one, or make a new folder; the files go into it. If it
already holds any of process.json, actions/, meshes/, robots/, runs/, source/, a window offers Overwrite, Pick another
folder or Cancel export. Other files in it (desktop.ini, ...) are never looked at. A folder whose source/ holds the
document you have open is refused: the export would replace it.

The MoCap markers travel in `process.json` on their halves. Before anything is written, `core.process_markers` checks
them: a MoCap half without markers, or a bar the monitor could not fit uniquely (fewer than 3 markers, or a layout that
fits itself in a second pose within `config.MOCAP_LAYOUT_TOL_MM`), stops the export with a message naming it. After
the write, every designed marker is labelled on the layer "MoCap Marker Labels" (`core.rhino_mocap_markers`).
"""

from __future__ import annotations

import importlib
import os
import shutil
import sys
import time

import rhinoscriptsyntax as rs
import scriptcontext as sc

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import rhino_env  # noqa: E402  (before any package import: requirements-rhino.txt)

rhino_env.activate()

import session_log  # noqa: E402

from core import config as _config_module  # noqa: E402
from core import core_lib  # noqa: E402,F401  (puts scaffolding_assembly_core on sys.path; never reloaded)
from core import process_builder as _process_builder_module  # noqa: E402
from core import process_markers as _process_markers_module  # noqa: E402
from core import process_source as _process_source_module  # noqa: E402
from core import rhino_export_range as _export_range_module  # noqa: E402
from core import rhino_mocap_markers as _rhino_mocap_markers_module  # noqa: E402
from core import rhino_walkable_ground as _walkable_module  # noqa: E402
from core.ik_status import stale_from, stale_ik_lines  # noqa: E402
from core.rhino_bar_registry import get_real_bar_seq_map, repair_on_entry  # noqa: E402
from scaffolding_assembly_core.process import ProcessError, write  # noqa: E402
from scaffolding_assembly_core.process.plan_check import check_plan  # noqa: E402
from rs_check_process import PROCESS_FOLDER_STICKY_KEY, report_lines  # noqa: E402


# What an export puts in the process folder (`doc/process_format.md` §2): the core's `write` makes process.json,
# actions/, meshes/ and robots/ (emptying actions/*.json and meshes/ first), `_write_sources` makes source/, and the
# export adds an empty runs/ (the monitor's). Anything else in the folder (desktop.ini, notes, ...) is never looked at.
PROCESS_ENTRIES = ("process.json", "actions", "meshes", "robots", "runs", "source")


def _entry_label(name: str) -> str:
    """`actions` -> `actions/`; `process.json` stays."""
    return name if "." in name else f"{name}/"


def _ask_existing(folder: str, found: list, command: str):
    """Ask what to do with a folder that already holds process entries: "overwrite", "repick", or None (give up).

    Args:
        folder: The picked folder.
        found: The `PROCESS_ENTRIES` already in it.
        command: The command name, for the window title.
    """
    import Eto.Drawing as drawing
    import Eto.Forms as forms
    import Rhino

    # Eto constructors take no keyword arguments under Rhino's CPython: construct, then assign.
    def label(text):
        control = forms.Label()
        control.Text = text
        return control

    def button(text, choice):
        control = forms.Button()
        control.Text = text

        def on_click(_sender, _args):
            chosen[0] = choice
            dialog.Close(True)

        control.Click += on_click
        return control

    chosen = [None]  # * closing the window or Esc: give up
    dialog = forms.Dialog[bool]()
    dialog.Title = command
    dialog.Padding = drawing.Padding(12)
    text = (f"{folder}\n\nalready holds: {', '.join(_entry_label(n) for n in found)}\n\n"
            "Overwrite: this export replaces process.json, actions/, meshes/, robots/ and source/\n"
            "    (runs/ and solutions/ keep what is in them).\n"
            "Pick another folder: back to the folder dialog.\n"
            "Cancel export: nothing is written.")
    overwrite, repick, give_up = (button("Overwrite", "overwrite"), button("Pick another folder", "repick"),
                                  button("Cancel export", None))
    buttons = forms.DynamicLayout()
    buttons.Spacing = drawing.Size(8, 0)
    buttons.AddRow(None, overwrite, repick, give_up)
    layout = forms.DynamicLayout()
    layout.Spacing = drawing.Size(0, 12)
    layout.AddRow(label(text))
    layout.AddRow(buttons)
    dialog.Content = layout
    dialog.DefaultButton = repick  # ? Enter never overwrites
    dialog.AbortButton = give_up
    try:
        parent = Rhino.UI.RhinoEtoApp.MainWindow
    except Exception:  # noqa: BLE001
        parent = None
    dialog.ShowModal(parent) if parent is not None else dialog.ShowModal()
    return chosen[0]


def _holds_open_document(folder: str) -> bool:
    """Is the .3dm open in Rhino inside this folder's source/, which the export replaces?"""
    if not sc.doc.Path:
        return False
    source, document = (os.path.normcase(os.path.realpath(path)) for path in (os.path.join(folder, "source"), sc.doc.Path))
    return document.startswith(source + os.sep)


def _pick_folder(command: str):
    """Ask for the process folder itself (pick one, or make a new folder); None if cancelled.

    The files go straight into the picked folder. When it already holds any of `PROCESS_ENTRIES`, a window offers
    Overwrite, Pick another folder (the folder dialog again) or Cancel export; other files never count. A folder with the
    open document in its source/ is refused, and the dialog comes again.

    Args:
        command: The command name, for the dialog title.
    """
    last = sc.sticky.get(PROCESS_FOLDER_STICKY_KEY)
    # ? Starting at the last process folder: Windows opens its parent with it selected, so Select Folder re-exports
    # ? there and New folder makes a sibling. Without one (or once it is gone), start at the .3dm's folder.
    start = last if last and os.path.isdir(os.path.dirname(last)) else (
        os.path.dirname(sc.doc.Path) if sc.doc.Path else None)
    # ? BrowseForFolder titles the dialog "<title>: <message>", so the message leaves out the command name.
    message = "select the process folder, or make a new folder"
    print(f"{command}: {message}")
    while True:
        folder = rs.BrowseForFolder(folder=start, message=message, title=command)
        if not folder:
            return None
        start = folder
        if _holds_open_document(folder):
            print(f"{command}: {folder} refused: its source/ holds the document you have open.")
            rs.MessageBox(f"The document you have open is in this folder's source/, which the export replaces:\n\n"
                          f"{sc.doc.Path}\n\nPick another folder, or save your document somewhere else first.",
                          _WARNING_BOX, command)
            continue
        found = [name for name in PROCESS_ENTRIES if os.path.exists(os.path.join(folder, name))]
        if found:
            choice = _ask_existing(folder, found, command)
            if choice is None:
                return None
            if choice == "repick":
                continue
        sc.sticky[PROCESS_FOLDER_STICKY_KEY] = folder
        return folder


def _write_sources(folder: str, config) -> str:
    """Fill source/ (never read back): a copy of the open document, as the plan was built from it, and the registries.

    The copy is written by Rhino next to what is there; only then the old files go (a renamed document would otherwise
    leave its old copy). Your own .3dm, its name and its unsaved changes stay as they are.

    Returns:
        str: "" when done, else what went wrong, for the history and the box. The plan files are not affected.
    """
    import Rhino

    source = os.path.join(folder, "source")
    # ? A document never saved has no name: the folder's.
    name = os.path.splitext(os.path.basename(sc.doc.Path or f"{os.path.basename(os.path.normpath(folder))}.3dm"))[0]
    fresh = os.path.join(source, "_writing.3dm")
    try:
        os.makedirs(source, exist_ok=True)
        options = Rhino.FileIO.FileWriteOptions()
        options.SuppressDialogBoxes = True
        options.UpdateDocumentPath = False  # ! the open document keeps its name and its "modified" mark
        options.WriteUserData = True
        options.IncludeRenderMeshes = False  # ? as Save Small: Rhino makes them again when the file is opened
        if not sc.doc.Write3dmFile(fresh, options) or not os.path.isfile(fresh):
            raise OSError("Rhino could not write the copy")
        for entry in os.listdir(source):
            path = os.path.join(source, entry)
            if os.path.isdir(path):
                shutil.rmtree(path)
            elif path != fresh:
                os.remove(path)
        os.replace(fresh, os.path.join(source, f"{name}.3dm"))
        for registry in ("joint_pairs.json", "robotic_tools.json"):
            shutil.copy2(os.path.join(config.SCRIPTS_DIR, "core", registry), source)
    except Exception as exc:  # noqa: BLE001 -- the plan is written: the export goes on and says so
        session_log.caught(exc)
        return (f"NO COPY OF THE RHINO FILE IN source/ ({type(exc).__name__}: {exc}). The plan is not affected, but what is "
                "in source/ may be from an earlier export. Save your document yourself.")
    return ""


#: The most wrong poses a message box lists; the command history has them all.
_OWN_TOOL_BOX_LINES = 12
#: rs.MessageBox: OK button with the warning icon.
_WARNING_BOX = 48


def _own_tool_errors(process) -> tuple:
    """Cindy's saved poses whose wrist 1 is too close to its own tool: ``(lines, why not checked)``.

    An error, as a collision: any line, or a check that cannot run, stops the export. In schedule order, one line per
    pose, e.g. "B35 assembled: right wrist 1 is 0.36 mm from its tool (needs 1.0 mm)".

    Returns:
        tuple: ``(lines, None)`` once checked (no lines: every pose keeps the gap), ``([], reason)`` when the check
        could not run, e.g. "RuntimeError: ...".
    """
    lines = []
    try:
        from core import process_planning  # ? PyBullet: imported only for this check
        for action_id in process.schedule:
            action = process.actions[action_id]
            if action.type == "bar_jointing":
                lines += [f"{action.bar.split('/', 1)[-1]} {pose}: {process_planning.own_tool_gap_line(gaps)}"
                          for pose, gaps in process_planning.bar_own_tool_gaps(process, sc.sticky, action.bar)]
    except Exception as exc:  # noqa: BLE001 -- the export stops, saying why
        session_log.caught(exc)
        return [], f"{type(exc).__name__}: {exc}"
    return lines, None


def _stop_on_own_tool(process, command, config) -> bool:
    """Check wrist 1 against its tool before anything is written; True (and say which poses) when the export stops."""
    with session_log.step("check wrist 1 against its tool"):
        wrong, not_checked = _own_tool_errors(process)
    gap_mm = 1000.0 * float(config.OWN_TOOL_MIN_GAP_M)
    if not_checked is not None:
        text = (f"Export stopped, nothing was written: wrist 1 could not be checked against its tool "
                f"({not_checked}). The check runs on Cindy's planning world (PyBullet).")
        print(f"{command}: {text}")
        rs.MessageBox(text, 0, command)
        return True
    if not wrong:
        return False
    fix = ("Re-solve these bars with RSIKKeyframe (InspectCandidates > ResolveCollision moves the base until wrist 1 "
           "keeps the gap), or roll the tool on the bar. CheckIK paints them red.")
    head = (f"Export stopped, nothing was written: wrist 1 comes closer than {gap_mm:.1f} mm to the tool on its arm "
            f"at {len(wrong)} saved pose(s). The lab monitor solves each pose again at the robot's live base, and "
            "found contact at such a pose (B35, 19 Nov 2026).")
    print(f"{command}: {head}\n  " + "\n  ".join(wrong) + f"\n  {fix}")
    shown = wrong[:_OWN_TOOL_BOX_LINES]
    more = (f"\n... and {len(wrong) - len(shown)} more in the command history" if len(wrong) > len(shown) else "")
    rs.MessageBox(f"{head}\n\n" + "\n".join(shown) + more + f"\n\n{fix}", 0, command)
    return True


def _collision_warning(process, missing_holds, command) -> tuple:
    """Check every pose of the plan for collisions: ``(text for the command history, text for the box or "")``.

    Args:
        missing_holds: `SourceResult.missing_holds`, the planned holds that are not in the process.
    """
    print(f"{command}: checking every pose of the plan for collisions (about a minute for 34 bars) ...")
    unposed = [f"{bar.split('/')[-1]}: no grasp picked" for bar in missing_holds]
    try:
        with session_log.step("check the plan for collisions"):
            from core import ik_check  # ? PyBullet: imported only for this check
            ik_check = importlib.reload(ik_check)
            unposed += ik_check.holds_without_pose(process)
            hits, unchecked, poses = ik_check.plan_collisions(process, sc.sticky, log=lambda *_: None)
    except Exception as exc:  # noqa: BLE001 -- the box says so
        session_log.caught(exc)
        hits, unchecked, poses = [], [f"the whole plan: {type(exc).__name__}: {exc}"], 0
    if not hits and not unchecked and not unposed:
        return f"Collisions: none at the {poses} poses of the plan", ""
    full, box = [], []
    for wrong, head in ((hits, f"DO NOT RUN THIS PLAN: ROBOTS COLLIDE at {len(hits)} pose(s)"),
                        (unchecked, "NOT CHECKED FOR COLLISIONS"),
                        (unposed, f"NO ARM POSE FOR {len(unposed)} HOLD(S): the support robot was left out of the collision "
                                  "check from there until its next hold")):
        if wrong:
            more = len(wrong) - _OWN_TOOL_BOX_LINES
            full.append("\n  ".join([f"!!! {head}"] + wrong))
            box.append("\n".join([head] + wrong[:_OWN_TOOL_BOX_LINES]
                                 + ([f"... and {more} more in the command history"] if more > 0 else [])))
    if hits:
        fix = ("Solve these bars again with RSIKKeyframe (at a hold or release: the support robot of the held bar), "
               "then export again.")
        full.append(f"  {fix}")
        box.append(fix)
    if unposed:
        fix = "Solve these holds with RSIKKeyframe (pick another grasp if it finds none), then export again."
        full.append(f"  {fix}")
        box.append(fix)
    return "\n".join(full), "\n\n".join(box)


def export(command: str = "RSExportProcess") -> None:
    """Build, write and check the process; print everything and show a summary."""
    config = importlib.reload(_config_module)
    importlib.reload(_process_builder_module)
    process_source = importlib.reload(_process_source_module)
    process_markers = importlib.reload(_process_markers_module)
    rhino_mocap_markers = importlib.reload(_rhino_mocap_markers_module)
    export_range_prompt = importlib.reload(_export_range_module)
    repair_on_entry(float(config.BAR_RADIUS), command)
    importlib.reload(_walkable_module).ensure_ground_and_base(command)

    seq_map = get_real_bar_seq_map()
    export_range = None
    if seq_map:
        picked = export_range_prompt.prompt_export_range(seq_map, command)
        if picked is None:
            print(f"{command}: cancelled.")
            return
        ordered = sorted(seq_map, key=lambda bar: seq_map[bar][1])
        export_range = None if picked == (ordered[0], ordered[-1]) else picked  # * every bar: no range
    folder = _pick_folder(command)
    if not folder:
        print(f"{command}: cancelled.")
        return
    started = time.perf_counter()
    try:
        result = process_source.RhinoProcessSource(command, process_source.geometry_cache(sc.sticky),
                                                 fresh_versions=True).build(export_range=export_range)
    except ProcessError as exc:
        print(f"{command}: the document cannot be exported:\n  " + "\n  ".join(exc.problems))
        rs.MessageBox(f"Not exported: {len(exc.problems)} problem(s) in the document.\n\nDetails in the command "
                      "history.", 0, command)
        return
    # ! The MoCap layout check runs before anything is written: a refused export leaves the folder untouched.
    mocap_problems = process_markers.check_layouts(result.process, float(config.MOCAP_LAYOUT_TOL_MM))
    if mocap_problems:
        print(f"{command}: export stopped, nothing was written: the MoCap markers cannot be read by the monitor:\n  "
              + "\n  ".join(mocap_problems) + f"\n  {process_markers.LAYOUT_HINT}")
        rs.MessageBox("Export stopped, nothing was written:\n\n" + "\n\n".join(mocap_problems)
                      + f"\n\n{process_markers.LAYOUT_HINT}", 0, command)
        return
    # ! So does wrist 1 too close to its own tool. On the document's process: its models are the ones Cindy's
    # ! planning world was built on.
    if _stop_on_own_tool(result.process, command, config):
        return
    built = time.perf_counter()
    lines = [f"{command}: built in {built - started:.1f} s"]
    if result.problems:
        lines += [f"Notes ({len(result.problems)}):"] + [f"  {p}" for p in result.problems]
    try:
        with session_log.step("write process folder", folder):
            written = write(result.process, folder, overwrite=True, package_dirs=[config.HUSKY_PKG_PATH])
    except ProcessError as exc:
        lines += [f"A (file checks): FAILED, nothing usable written; {len(exc.problems)} problem(s)"]
        lines += [f"  {p}" for p in exc.problems]
        print("\n".join(lines))
        rs.MessageBox(f"A (file checks) failed: {len(exc.problems)} problem(s).\n\nDetails in the command history.",
                      0, command)
        return
    with session_log.step("write source/"):
        source_problem = _write_sources(folder, config)
    # ? Empty until the monitor records a run there; made here so every process folder has the full layout.
    os.makedirs(os.path.join(folder, "runs"), exist_ok=True)
    with session_log.step("label MoCap markers"):
        n_markers = rhino_mocap_markers.label_markers_in_rhino(written)
    with session_log.step("check plan (B)"):
        report = check_plan(written)
    # The core's verdict on the saved IK (B15), by bar: these bars export as solved, with poses that miss.
    stale = stale_from(report.unreached)
    n = sum(len(a.movements) for a in written.actions.values())
    # ? By the insert, not the last movement: a ground bar's jointing ends with the operator's fix_foundation step.
    solved = sum(1 for a in written.actions.values() if a.type == "bar_jointing"
                 and any(m.id.endswith("_J_insert") and m.target.joints for m in a.movements))
    jointing = sum(1 for a in written.actions.values() if a.type == "bar_jointing")
    lines += [f"Wrote {folder} in {time.perf_counter() - built:.1f} s: {len(written.bodies)} bodies, "
              f"{len(written.mates)} mates, {len(written.actions)} actions, {n} movements; "
              f"{solved}/{jointing} bars with IK", "A (file checks): passed"] + report_lines(report)
    lines.append(source_problem or "source/: a copy of the document as it is open now (your own .3dm is not saved)")
    if n_markers:
        lines.append(f"MoCap: {n_markers} markers labelled on layer '{config.LAYER_MOCAP_MARKER_LABELS}'")
    lines += stale_ik_lines(stale)
    lines.append(f"Wrist 1 against its tool: every saved pose keeps {1000.0 * float(config.OWN_TOOL_MIN_GAP_M):.1f} mm")
    # ? On the document's process, as the wrist 1 check above. Last in the history, first in the box.
    collision_text, collision_box = _collision_warning(result.process, result.missing_holds, command)
    print("\n".join(lines + [collision_text]))
    stale_note = (f"\n\nSTALE IK on {len(stale)} bar(s) (plan check B15): their saved robot poses no longer reach "
                  "the bars' tools. Re-run RSIKKeyframe on them, then export again." if stale else "")
    rs.MessageBox((f"{collision_box}\n\n\n" if collision_box else "")
                  + f"Wrote {folder}\n\n{len(written.actions)} actions ({solved}/{jointing} bars with IK), "
                  f"{len(result.problems)} note(s)\nA passed; B {len(report.errors)} error(s), "
                  f"{len(report.warnings)} warning(s){stale_note}"
                  + (f"\n\n{source_problem}" if source_problem else "") + "\n\nDetails in the command history.",
                  _WARNING_BOX if collision_box or source_problem else 0, command)


if __name__ == "__main__":
    session_log.run(__file__, export)
