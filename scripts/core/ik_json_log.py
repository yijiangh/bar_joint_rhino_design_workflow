"""Optional machine-readable log of the IK solves: one JSON line per bar solved (`config.IK_JSON_LOG`).

For each bar: every base tried (position, heading, what came of it, the clearest chains of IK branches there), the chain
that solved, and what the post-optimise changed. Written next to the session log, as ``<session log>_ik.jsonl``, when the
bar's solve ends. Prints nothing. Fields: ``docs/session_log.md``.

Rhino-free (numpy and the standard library).

- ! The log must never cost a solve: every `Run` method swallows its own errors (into the session log) and does nothing
  when the log is off.
"""

from __future__ import annotations

import datetime
import functools
import json
import os
import time
from typing import Optional

import numpy as np
import session_log

#: How many chains are kept per base, clearest first.
CHAINS_PER_BASE = 3
_POSES = {"M1": "approach", "M2": "assembled", "M3": "retreat"}


def file_path() -> Optional[str]:
    """The session's JSON lines file, next to its text log; None when there is no session log."""
    text_log = session_log.path()
    return os.path.splitext(text_log)[0] + "_ik.jsonl" if text_log else None


def base_entry(frame_mm) -> dict:
    """A base frame (4, 4, mm) as position and heading: the angle of its +X from world +X, seen from above."""
    frame = np.asarray(frame_mm, dtype=float)
    return {"x_mm": round(float(frame[0, 3]), 1), "y_mm": round(float(frame[1, 3]), 1),
            "z_mm": round(float(frame[2, 3]), 1),
            "heading_deg": round(float(np.degrees(np.arctan2(frame[1, 0], frame[0, 0]))), 2)}


def joints_deg(configuration) -> dict:
    """The arms' joints of a full robot configuration: {"left": [6], "right": [6]}, shoulder pan to wrist 3."""
    values = dict(zip(configuration.joint_names, configuration.joint_values))
    order = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
    return {side: [round(float(np.degrees(values[f"{side}_ur_arm_{joint}_joint"])), 2) for joint in order]
            for side in ("left", "right")}


def gap_entry(distances, band: float) -> dict:
    """The smallest of some distances {(role, part, part): metres}: mm (negative = overlap), its pair and pose.

    No pair listed means everything is farther than `band`: then `clearance_mm` is the band and the pair is null.
    """
    if not distances:
        return {"clearance_mm": round(1000.0 * float(band), 2), "pair": None, "pose": None}
    key = min(distances, key=distances.get)
    return {"clearance_mm": round(1000.0 * float(distances[key]), 2), "pair": [key[1], key[2]],
            "pose": _POSES.get(key[0], key[0])}


def _quiet(method):
    """Do nothing when the log is off; an error in the log goes to the session log, never to the solve."""
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        if not self.on:
            return
        try:
            method(self, *args, **kwargs)
        except Exception as exc:  # noqa: BLE001
            session_log.caught(exc, "the IK JSON log")
    return wrapper


class Run:
    """One bar's solve, collected as it goes and written as one line by `write`."""

    def __init__(self, on: bool, command: str, bar: Optional[str], **settings):
        self.on = bool(on)
        self._started = time.perf_counter()
        self.data = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "command": command.split(":")[0],
                     "bar": str(bar).split("/")[-1], "settings": settings, "result": "failed", "seconds": None,
                     "bases": [], "solved": None, "post_optimise": None, "margin": None}

    @_quiet
    def base(self, label: str, frame_mm) -> None:
        """A base is being tried."""
        self.data["bases"].append({"label": label, **base_entry(frame_mm), "result": "error"})

    @_quiet
    def outcome(self, result: str, detail=None, chains=None, band: float = 0.0) -> None:
        """What came of the base being tried; `chains` (clearest first) when its IK branches were ranked."""
        entry = self.data["bases"][-1]
        entry["result"] = result
        if detail:
            entry["detail"] = detail
        if chains is not None:
            entry["chain_count"] = len(chains)
            entry["best_chains"] = [{**gap_entry(chain.distances, band),
                                     "assembled_joints_deg": joints_deg(chain.configurations["M2"])}
                                    for chain in chains[:CHAINS_PER_BASE]]

    @_quiet
    def post(self, before: dict, after: dict) -> None:
        """The post-optimise's chain before and after it: {"all_pairs": gap_entry, "body": gap_entry} each."""
        self.data["post_optimise"] = {"before": before, "after": after}

    @_quiet
    def solved(self, states, frame_mm, chain_base_mm) -> None:
        """The poses handed back, their base, and how far the post-optimise moved it from where the chain solved."""
        self.data["result"] = "solved"
        self.data["solved"] = {**base_entry(frame_mm), "joints_deg": {
            _POSES[role]: joints_deg(states[role].robot_configuration) for role in _POSES}}
        if self.data["post_optimise"] is not None:
            frame, start = np.asarray(frame_mm, dtype=float), np.asarray(chain_base_mm, dtype=float)
            local = np.linalg.solve(start, frame)
            self.data["post_optimise"].update(
                moved_mm=round(float(np.linalg.norm(frame[:3, 3] - start[:3, 3])), 1),
                turned_deg=round(float(np.degrees(np.arctan2(local[1, 0], local[0, 0]))), 2))

    @_quiet
    def margin(self, tolerance, why: str, seconds: float) -> None:
        """The certified margin of the base handed back (`ik_check.chain_tolerance`)."""
        self.data["margin"] = {"sigma": round(float(tolerance.k), 2), "fails_first": why or None,
                               "bases_checked": int(tolerance.checks), "seconds": round(float(seconds), 1)}

    @_quiet
    def write(self) -> None:
        """Append the bar's line to the session's file."""
        path = file_path()
        if path is None:
            return
        self.data["seconds"] = round(time.perf_counter() - self._started, 1)
        line = json.dumps(self.data, ensure_ascii=False)
        with open(path, "a", encoding="utf-8") as out:
            out.write(line + "\n")
