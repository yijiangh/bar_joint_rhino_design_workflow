"""RSIKKeyframe's base search loop and RSIKKeyframeAll's support pass, outside Rhino.

The command scripts import Rhino at the top, so each test runs in a process of its own with the Rhino modules replaced by
mocks (`STUBS`). What they call (IK, planner, document) is replaced too: the tests are about the order of things.
"""

import subprocess
import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

STUBS = '''
import json, sys, types
from types import SimpleNamespace
from unittest.mock import MagicMock
import numpy as np

class Stub(MagicMock):
    __path__ = []

for name in ("Rhino", "Rhino.Geometry", "Rhino.Input", "Rhino.Input.Custom", "Rhino.Display", "Rhino.DocObjects",
             "Rhino.UI", "System", "System.Drawing", "System.Collections", "System.Collections.Generic",
             "rhinoscriptsyntax", "Eto", "Eto.Forms", "Eto.Drawing"):
    sys.modules[name] = Stub()
sys.modules["Rhino"].Display.DisplayConduit = sys.modules["Rhino.Display"].DisplayConduit = type("Conduit", (), {})
sc = types.ModuleType("scriptcontext")
sc.sticky, sc.doc, sc.escape_test = {}, MagicMock(), lambda *a, **k: False
sys.modules["scriptcontext"] = sc
import rs_ik_keyframe as ikf
ikf.config.IK_JSON_LOG = False
'''

SEARCH = STUBS + '''
def search(whys, margins=(), stop=lambda: False, base_search="optimise"):
    """The loop over bases 0, 1, 2, ...: `whys[i]` is what the solve at base i says ("" = solved)."""
    ikf.config.IK_BACKEND = "ssik"
    bases = [np.eye(4) for _ in whys]
    for i, base in enumerate(bases):
        base[0, 3] = 1000.0 * i
    solved_at, certified = [], iter(margins)
    parts = SimpleNamespace(home=lambda frame: 1.0, way_out=lambda frame: True, band=0.05)
    ikf._nudge_parts = lambda planner, shared, movements: parts
    ikf._reach_inputs = lambda urdf, ordered: ({}, {})
    ikf._base_attempts = lambda *a, **k: ((f"optimised {i}", base) for i, base in enumerate(bases))
    ikf._certify = lambda *a, **k: next(certified)

    def solve(planner, movements, frame, *, cache, **_options):
        why = whys[int(frame[0, 3] // 1000)]
        solved_at.append(int(frame[0, 3] // 1000))
        cache[frame.tobytes()] = ([], {("M2", "tools/cindy/AT3L", "bars/B9"): -0.01} if why == "fixed" else {})
        return (None if why else {"base": solved_at[-1]}), frame, why

    ikf._solve_chain_ranked = solve
    states, base, report = ikf._solve_chain_with_sampling(
        None, {"M1": None, "M2": None, "M3": None}, np.eye(4), process=None, bar="bars/B1", robot_id="robots/cindy",
        scene=None, collisions=True, base_search=base_search, stop=stop)
    return states and states["base"], solved_at, report
'''

SUPPORT = STUBS + '''
import rs_ik_keyframe_all as batch
from core import hold_schedule, rhino_bar_registry

def support_pass(answers, works_still=False):
    """The pass over two holds, B1 (alice) and B2 (belle); `answers[bar]`: the base x of the solved hold, or None.
    Returns (what each solve saw saved, what the pass returned, the bars whose joints were dropped)."""
    saved, seen, dropped = {}, [], []
    holds = {"B1": {"robot_name": "alice", "hold_start_seq": 1}, "B2": {"robot_name": "belle", "hold_start_seq": 2}}
    rhino_bar_registry.get_bar_seq_map = lambda: {"B1": ("o1", 1), "B2": ("o2", 2)}
    rhino_bar_registry.collect_hold_inputs = lambda bars: ({}, {}, {})
    hold_schedule.derive_hold_plan = lambda *a: holds
    batch.rs.GetUserText = lambda oid, key: json.dumps(np.eye(4).tolist())
    ikf.config = batch.ikf.config
    ikf._core_process = lambda command: SimpleNamespace(actions={"B1_H": None, "B2_H": None}, saved=dict(saved))
    ikf._core_release_report = lambda *a: None
    mirror = MagicMock()
    ikf.process_planning = SimpleNamespace(hold_solve_state=lambda process, store, bar: (mirror, None))
    ikf.ik_check = SimpleNamespace(saved_hold_works=lambda *a, **k: works_still)

    def solve_hold(process, store, bar, *a, **k):
        seen.append((bar, dict(process.saved)))
        x = answers[bar.split("/")[1]]
        if x is None:
            return None, "no base works"
        base = np.eye(4)
        base[0, 3] = x
        return SimpleNamespace(base_mm=base, approach={}, held={}), ""

    ikf.support_base = SimpleNamespace(solve_hold=solve_hold)
    ikf.keyframe_store = SimpleNamespace(
        write_bar_support_keyframe=lambda oid, robot, base, *a: saved.__setitem__(robot, float(base[0, 3])),
        drop_support_joints=dropped.append)
    return seen, batch._support_resolve_pass(True, "optimise", [], []), dropped
'''


def _run(setup, body):
    done = subprocess.run([sys.executable, "-c", setup + textwrap.dedent(body)], cwd=str(ROOT / "scripts"),
                          capture_output=True, text=True, encoding="utf8", errors="replace")
    assert done.returncode == 0, done.stdout[-2000:] + done.stderr[-4000:]


def test_the_next_hold_is_solved_beside_the_one_just_saved():
    """Also when that one stayed at its stored base: only its arm pose is new, and the next robot may hit it."""
    _run(SUPPORT, """
        seen, (resolved, need_pick, failed), dropped = support_pass({"B1": 0.0, "B2": 500.0})
        assert seen == [("bars/B1", {}), ("bars/B2", {"alice": 0.0})], seen
        assert resolved == ["B1", "B2"] and not need_pick and not failed and not dropped
    """)


def test_a_hold_that_cannot_be_solved_again_keeps_a_pose_that_still_works():
    _run(SUPPORT, """
        _seen, (resolved, _pick, failed), dropped = support_pass({"B1": None, "B2": 0.0}, works_still=True)
        assert not dropped and resolved == ["B2"] and "still works" in failed[0][1]
        _seen, (resolved, _pick, failed), dropped = support_pass({"B1": None, "B2": 0.0}, works_still=False)
        assert dropped == ["o1"] and "removed" in failed[0][1]
    """)


def test_the_search_ends_where_no_base_can_help():
    """A tool at its target overlaps a bar: the same at every base."""
    _run(SEARCH, """
        found, solved_at, report = search(["fixed", "", ""])
        assert found is None and solved_at == [0] and report.fixed == "tools/cindy/AT3L <-> bars/B9", report
    """)


def test_esc_stops_before_the_next_base_and_keeps_the_best_so_far():
    _run(SEARCH, """
        asked = []
        def third(): asked.append(1); return len(asked) > 2
        found, solved_at, report = search(["reach", "", ""], margins=[0.8, 3.0], stop=third)
        assert (found, solved_at, report.margin, report.stopped) == (1, [0, 1], 0.8, True), report
        found, solved_at, report = search(["reach", ""], stop=lambda: True)
        assert found is None and solved_at == [] and report.stopped
    """)


def test_a_weak_base_is_not_the_end_and_single_takes_the_users_own():
    _run(SEARCH, """
        found, solved_at, report = search(["", "tight", ""], margins=[0.8, 3.0])
        assert (found, solved_at, report.margin, report.tight) == (2, [0, 1, 2], 3.0, ["optimised 1"]), report
        found, solved_at, report = search(["", ""], margins=[0.8], base_search="single")
        assert (found, solved_at, report.margin) == (0, [0], 0.8)
    """)
