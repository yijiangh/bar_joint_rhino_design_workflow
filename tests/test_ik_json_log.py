"""The optional JSON log of the IK solves (`core.ik_json_log`)."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")


def _configuration():
    names = [f"{side}_ur_arm_{joint}_joint" for side in ("right", "left") for joint in JOINTS]
    return SimpleNamespace(joint_names=["front_wheel"] + names, joint_values=[9.0] + [0.1 * i for i in range(12)])


def _chain(distance):
    found = _configuration()
    joints = dict(zip(found.joint_names, found.joint_values))
    return SimpleNamespace(distances={("M3", "a", "b"): distance, ("M1", "c", "d"): 0.02},
                           joints={role: dict(joints) for role in ("M1", "M2", "M3")})


@pytest.fixture
def log(tmp_path, monkeypatch):
    from core import ik_json_log

    monkeypatch.setattr(ik_json_log.session_log, "path", lambda: str(tmp_path / "rs_session_1.log"))
    return ik_json_log, tmp_path / "rs_session_1_ik.jsonl"


def _solve(module, on):
    turned = np.array([[0.0, -1.0, 0.0, 130.0], [1.0, 0.0, 0.0, 40.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    run = module.Run(on, "RSIKKeyframeAll: B52", "bars/B52", base_search="optimise")
    run.base("seed", np.eye(4))
    run.outcome("arms at home hit something")
    run.base("optimised 1", turned)
    run.outcome("solved", chains=[_chain(-0.0042)] * 5, band=0.015)
    run.moved(np.eye(4), turned)
    run.margin(SimpleNamespace(k=1.3125, checks=76), "retreat (M3): a x b (0.3 mm)", 4.04)
    run.base("optimised 2", np.eye(4))
    run.outcome("solved")
    run.margin(SimpleNamespace(k=0.5, checks=60), "", 4.0)
    run.solved({role: SimpleNamespace(robot_configuration=_configuration()) for role in ("M1", "M2", "M3")}, turned, 1)
    run.write()


def test_off_writes_nothing(log):
    module, path = log
    _solve(module, False)
    assert not path.exists()


def test_one_line_per_bar(log):
    module, path = log
    _solve(module, True)
    _solve(module, True)
    lines = path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 2
    data = json.loads(lines[0])
    assert (data["bar"], data["command"], data["result"]) == ("B52", "RSIKKeyframeAll", "solved")
    seed, tried, weaker = data["bases"]
    assert seed["result"] == "arms at home hit something" and "best_chains" not in seed
    assert tried["heading_deg"] == 90.0 and tried["chain_count"] == 5
    assert len(tried["best_chains"]) == module.CHAINS_PER_BASE
    best = tried["best_chains"][0]
    assert (best["clearance_mm"], best["pair"], best["pose"]) == (-4.2, ["a", "b"], "retreat")
    assert best["assembled_joints_deg"]["right"][1] == pytest.approx(np.degrees(0.1), abs=0.01)
    assert tried["turned_deg"] == 90.0 and weaker["margin"]["sigma"] == 0.5
    assert data["solved"]["label"] == "optimised 1"  # the better of the two, not the last
    assert data["margin"] == {"sigma": 1.31, "fails_first": "retreat (M3): a x b (0.3 mm)", "bases_checked": 76,
                              "seconds": 4.0}
    assert tried["moved_mm"] == pytest.approx(np.hypot(130.0, 40.0), abs=0.1)


def test_an_error_in_the_log_does_not_reach_the_solve(log):
    module, path = log
    run = module.Run(True, "RSIKKeyframe", "bars/B1")
    run.outcome("solved")        # no base yet
    run.solved(None, None, None)
    run.write()
    assert json.loads(path.read_text(encoding="utf-8"))["bar"] == "B1"


def test_no_pair_within_the_band():
    from core import ik_json_log

    assert ik_json_log.gap_entry({}, 0.015) == {"clearance_mm": 15.0, "pair": None, "pose": None}
