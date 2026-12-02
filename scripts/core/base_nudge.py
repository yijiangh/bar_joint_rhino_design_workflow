"""Nudge Cindy's base until one IK branch of a bar's keyframe chain is clear: ResolveCollision in RSIKKeyframe.

When the chain fails at a base, InspectCandidates shows every chain of IK branches there (`chain_table`), and
ResolveCollision takes one of them and moves the base a little; RSIKKeyframe's ranked solve and post-optimise run the
same search on their own. It moves the base a little -- x, y and a turn about the ground normal -- until the chain on that
branch (approach, assembled, retreat) keeps every pair the base can change at least `config.BASE_NUDGE_CLEARANCE_M`
apart, as PyBullet measures it. The poses kept are the followed ones at the new base, after the wrist 1 check and
compas_fab's full collision check (`full_check`).

The goal is the smallest distance D(u) over those pairs. `raise_clearance` raises it by a trust-region sequential
linear program: forward-difference gradients of every pair near the minimum, one `scipy.optimize.linprog` per step
for the step that raises the linearised minimum most, and a ratio test on the gain it really made (docs/note.md §37).

Once clear, a second run of the same search makes room (`config.BASE_NUDGE_BODY_ROOM_M`): it raises the smallest
distance of Cindy's body (`BaseGroups.body_world`) towards that room, every pair keeping the clearance as a floor.

- `frame_at`, `turn_centre`, `raise_clearance`, `Trial`, `Outcome`, `branch_change`, `MESSAGES`: numpy and scipy.
- `base_groups`, `branch_pairs`, `chain_table`, `ChainProbe`, `full_check`: the lent planner (compas_fab, PyBullet)
  and tamp.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Callable, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import linprog

from core import base_search  # ? read its constants when used: a stale Rhino copy may lack a new name

#: Finite-difference step of the three unknowns, metres.
STEP_M = 0.002
#: Trust radius per unknown, metres: the first, the largest, and the one below which the search gives up.
RADIUS_M, RADIUS_MAX_M, RADIUS_MIN_M = 0.010, 0.020, 0.0001
#: No step is worth taking when the predicted gain is below this slope times the trust radius (metres per metre)...
SLOPE_TOL = 0.01
#: ... or below what PyBullet's distances can tell apart, metres: EPA (overlapping) and GJK (apart), times about 3.
NOISE_OVERLAP_M, NOISE_APART_M = 3.0e-4, 5.0e-5
#: A step is kept if it makes at least this share of the gain it predicted.
ACCEPT_RATIO = 0.1
#: With a floor (the room pass), a step's LP keeps every pair this far above it, so that a step lands inside, not on
#: the edge where the distances' curvature would take it under (as `aim` above `need`), metres.
FLOOR_MARGIN_M = 5.0e-4
#: What a metre of move costs in the step's LP, in metres of clearance: a direction that raises the minimum by less
#: than this per metre (below SLOPE_TOL, so never worth a step) stays put instead of moving at random.
MOVE_COST = 1.0e-3
#: How far a point of the robot moves per metre of `u`, at most (shift plus the turn at the chassis' far end):
#: the watch band (`band_for`) must hold every pair that can become the nearest within one step.
LIPSCHITZ = 3.0
#: Where |sin| of the elbow (q3) or of wrist 2 (q5) is below sin 2 degrees, the arm is near a singular pose.
SINGULAR_SIN = float(np.sin(np.radians(2.0)))
#: Where the arm Jacobian's determinant falls below this share of the seed's, it is near a singular pose.
SINGULAR_DET_SHARE = 0.1
#: Following a branch: Newton's method on PyBullet's forward kinematics and Jacobian, from the seed's joints. Its
#: tolerance (metres and radians), its iterations, and the largest joint step per iteration (radians). Measured
#: 2026-11-20: compas_fab's iterative IK needs ~1000 iterations (200-400 ms per pose) for 1e-5 m, and at 1e-4 m its
#: error would swamp a 2 mm finite difference; Newton gets from 15 mm to 1e-7 in 3 iterations, where PyBullet's own
#: link poses stop being more precise. 1e-6 keeps the finite differences' noise near 0.1 %.
NEWTON_TOL, NEWTON_ITERATIONS, NEWTON_MAX_STEP_RAD = 1.0e-6, 25, 0.3
#: Evaluations (trials and probes) before the search gives up, whatever else happens.
MAX_EVALUATIONS = 250
#: Pose names of the keyframe roles, for messages.
POSES = {"M1": "approach (M1)", "M2": "assembled (M2)", "M3": "retreat (M3)"}
ROLES = ("M1", "M2", "M3")

#: The one wording of every way ResolveCollision can end, by `Outcome.status` or, for a refusal, `Outcome.why`.
MESSAGES = {
    "optimum": "Moving the base further no longer reduces the overlap.",
    "steps": "Stopped after {steps} steps (BASE_NUDGE_MAX_STEPS); the overlap was still going down. Raise "
             "BASE_NUDGE_MAX_STEPS in config.py to let it go further.",
    "stopped": "Stopped by Esc after {steps} steps.",
    "evaluations": "Stopped after {evaluations} trial bases (MAX_EVALUATIONS in core/base_nudge.py) without "
                   "clearing it.",
    "bound": "Reached the limit of {max_mm:.0f} mm / {max_deg:.0f} deg from your base (config BASE_NUDGE_MAX_MM / "
             "BASE_NUDGE_MAX_DEG).",
    "ground": "The base would leave the walkable ground.",
    "home": "With the arms at home, the robot would hit the scene at that base.",
    "branch": "Following this branch further would change {detail}, so it would no longer be the candidate you "
              "picked.",
    "reach": "Moving further, {detail} could no longer reach its target on this branch.",
    "stalled": "The distances stopped following their slopes here (two pairs taking turns as the nearest, or "
               "noise), so it stopped.",
    "start_home": "At your base the robot, arms at home, already hits the scene, so ResolveCollision cannot start. "
                  "Use RetryNewBase.",
    "start_ground": "Your base is more than 1 mm off the walkable ground, so ResolveCollision cannot start.",
    "start_branch": "At your base {detail} cannot be followed, so ResolveCollision cannot start.",
    "fixed": "{pairs} overlap with the tools at their targets: no IK branch or base can fix that. Move the tool or "
             "the bar.",
    "floor": "Moving further would bring another pair under BASE_NUDGE_CLEARANCE_M.",
    "room_optimum": "Moving the base further adds no room.",
    "room_steps": "Stopped after {steps} steps (BASE_NUDGE_MAX_STEPS); the room was still growing.",
}


# --- --- --- --- --- THE BASE FRAME --- --- --- --- ---

def turn_centre(seed_mm, targets_mm) -> Tuple[np.ndarray, float]:
    """Where the base turns about, and the scale of a turn: the targets' centroid in the seed's plane.

    Turning about the targets instead of the base origin keeps a turn from looking like a sideways shift to the
    optimiser. Scaled by the targets' RMS distance from the centroid, one unit of turn moves them about as far as
    one unit of shift.

    Args:
        seed_mm: The seed base frame (4, 4), mm.
        targets_mm: The flange targets, (N, 3) world points in mm.

    Returns:
        tuple: (centre (2,) in mm in the seed's own x, y; the RMS radius in metres, at least 0.1).
    """
    seed = np.asarray(seed_mm, dtype=float)
    points = np.asarray(targets_mm, dtype=float).reshape(-1, 3)
    local = (np.linalg.inv(seed) @ np.c_[points, np.ones(len(points))].T).T[:, :2]
    centre = local.mean(axis=0)
    rho = float(np.sqrt(np.mean(np.sum((local - centre) ** 2, axis=1)))) / 1000.0
    return centre, max(rho, 0.1)


def frame_at(seed_mm, u, centre_mm, rho_m: float) -> np.ndarray:
    """The base frame nudged by `u` from the seed: the one place the nudge is turned into a frame.

    Args:
        seed_mm: The seed base frame (4, 4), mm; its z axis is the ground normal.
        u: (dx, dy, rho * d_alpha) in metres: the shift along the seed's own x and y, and the turn about the vertical
            through `centre_mm`, as the distance it moves a point `rho_m` away.
        centre_mm: The turn's centre, (2,) mm in the seed's own x, y (`turn_centre`).
        rho_m: The turn's scale, metres.

    Returns:
        np.ndarray: (4, 4) base frame, mm, in the seed's plane.
    """
    dx, dy, arc = (float(value) for value in u)
    angle = arc / float(rho_m)
    cos, sin = np.cos(angle), np.sin(angle)
    centre = np.asarray(centre_mm, dtype=float)[:2]
    turn = np.eye(4)
    turn[:2, :2] = [[cos, -sin], [sin, cos]]
    turn[:2, 3] = centre - turn[:2, :2] @ centre
    shift = np.eye(4)
    shift[:2, 3] = (1000.0 * dx, 1000.0 * dy)
    return np.asarray(seed_mm, dtype=float) @ shift @ turn


def nudge_of(seed_mm, frame_mm, centre_mm, rho_m: float) -> np.ndarray:
    """The nudge `u` that `frame_at` turns into `frame_mm`: its inverse, for a frame in the seed's plane.

    Args:
        seed_mm, centre_mm, rho_m: As `frame_at`.
        frame_mm: A base frame (4, 4), mm, moved in the seed's plane and turned about its normal.

    Returns:
        np.ndarray: (dx, dy, rho * d_alpha) in metres.
    """
    local = np.linalg.solve(np.asarray(seed_mm, dtype=float), np.asarray(frame_mm, dtype=float))
    angle = float(np.arctan2(local[1, 0], local[0, 0]))
    centre = np.asarray(centre_mm, dtype=float)[:2]
    # frame_at's local transform is shift @ turn: rotation R, translation shift + centre - R centre.
    shift = local[:2, 3] - (centre - local[:2, :2] @ centre)
    return np.array([shift[0] / 1000.0, shift[1] / 1000.0, angle * float(rho_m)])


# --- --- --- --- --- RAISING THE SMALLEST DISTANCE --- --- --- --- ---

@dataclass
class Trial:
    """What `evaluate(u)` found at one nudge.

    Attributes:
        allowed: The base may be used: inside the bounds, on the ground, home clear, every arm on its branch.
        why: Why not, a key of `MESSAGES` ("bound", "ground", "home", "reach", "branch").
        detail: Words for the message, e.g. "the left arm's elbow at assembled (M2)".
        distances: (role, part, part) -> metres, signed (below 0: overlap), of every pair the base can change that
            is within the band, e.g. {("M1", "robots/cindy/left_ur_arm_forearm_link", "bars/B12"): -0.0031}.
        data: The evaluator's, e.g. the base frame and the solved states.
    """

    allowed: bool
    why: str = ""
    detail: str = ""
    distances: Dict[Tuple[str, str, str], float] = field(default_factory=dict)
    data: object = None

    def lowest(self, band: float) -> float:
        """The smallest distance, metres; `band` when no pair is near."""
        return min(self.distances.values(), default=band)

    def nearest(self) -> Optional[Tuple[str, str, str]]:
        """The (role, part, part) with the smallest distance, or None."""
        return nearest_key(self.distances)


@dataclass
class Outcome:
    """How `raise_clearance` ended.

    Attributes:
        status: "clear" (every pair has the clearance), "optimum" (no move within reach raises the minimum),
            "stalled" (the model promised more than the distances gave), "refused" (refused bases in the way, or
            "floor": a pair would come under the floor; see `why`), "steps" (step limit), "evaluations"
            (MAX_EVALUATIONS), "stopped" (Esc), "start" (the start itself is not allowed; see `why`).
        u: The nudge reached, (3,) metres: the best allowed one.
        trial: The evaluation at `u`.
        steps: Accepted steps.
        why, detail: The refusal behind a "refused" or "start" stop, as in `Trial`.
    """

    status: str
    u: np.ndarray
    trial: Trial
    steps: int
    why: str = ""
    detail: str = ""


def band_for(aim: float) -> float:
    """The watch band: list every pair up to this distance, metres, so none can become the nearest unseen in a step."""
    return float(aim + LIPSCHITZ * (RADIUS_MAX_M + STEP_M))


def nearest_key(distances: Mapping) -> Optional[tuple]:
    """The key of the smallest distance in a distances dict (`Trial.distances`, `Chain.distances`), or None."""
    return min(distances, key=distances.get) if distances else None


def overlap_parts(distances: Mapping, role: str) -> List[str]:
    """The parts that overlap something (distance below 0) at one pose: what the preview paints red."""
    return [part for key, distance in distances.items() if key[0] == role and distance < 0.0 for part in key[1:]]


def _best_step(d, slopes, free, radius: float, aim: float, low: float, counted=None,
               floor: Optional[float] = None) -> Tuple[np.ndarray, float]:
    """The LP of one step: the move within `radius` (per unknown) that raises the linearised minimum most.

    Over x = (delta+, delta-, t), delta = delta+ - delta-: minimise -t + MOVE_COST |delta|_1 subject to the rows
    t - g_i . delta <= d_i of the counted pairs and t <= aim. The small cost of moving keeps a direction no pair cares
    about at 0. With `floor`, every pair also keeps d_k + g_k . delta >= min(d_k, floor + FLOOR_MARGIN_M): one at or
    under that may not come closer.

    Args:
        counted: (N,) bool, the pairs the minimum is over; None: all.

    Returns:
        tuple: (delta (3,), the predicted gain t - low); (0, 0) if the LP fails.
    """
    counted = np.ones(len(d), dtype=bool) if counted is None else np.asarray(counted, dtype=bool)
    reach = [(0.0, radius if open_ else 0.0) for open_ in free]
    rows, limits = [np.hstack([-slopes[counted], slopes[counted], np.ones((int(counted.sum()), 1))])], [d[counted]]
    if floor is not None:
        rows.append(np.hstack([-slopes, slopes, np.zeros((len(d), 1))]))
        limits.append(d - np.minimum(d, floor + FLOOR_MARGIN_M))
    solved = linprog(c=[MOVE_COST] * 6 + [-1.0], A_ub=np.vstack(rows), b_ub=np.concatenate(limits),
                     bounds=reach + reach + [(None, aim)], method="highs")
    if not solved.success:
        return np.zeros(3), 0.0
    delta, top = np.asarray(solved.x[:3]) - np.asarray(solved.x[3:6]), float(solved.x[6])
    if top >= aim - 1e-12:
        # ? Capped: any step reaching `aim` is optimal; keep the shortest one along it. Rows that the step brings
        #   closer reach `aim` anyway (t <= d_i + c_i at s = 1); each other row needs s >= its share. The floor rows
        #   hold at s = 0 and s = 1, so at every s between.
        change = slopes @ delta
        shares = [(aim - di) / ci for di, ci in zip(d[counted], change[counted]) if ci > 0.0]
        delta = delta * min(1.0, max([0.0, *shares]))
    return delta, top - low


def raise_clearance(evaluate: Callable[[np.ndarray], Trial], *, need: float, aim: float, band: float,
                    max_steps: int = 25, stop: Callable[[], bool] = lambda: False,
                    on_step: Optional[Callable[[int, np.ndarray, Trial], None]] = None,
                    counts: Optional[Callable[[Tuple[str, str, str]], bool]] = None, floor: Optional[float] = None,
                    start=None) -> Outcome:
    """Move `u` until every pair is at least `need` apart, by raising the smallest distance.

    One iteration: the gradient of every pair listed at `u` or at a probe, by forward differences of `STEP_M`
    (backward where the forward probe is refused; a direction refused both ways stays fixed), kept while `u` does
    not change. Then the LP of `_best_step`,

        maximise t - MOVE_COST |delta|_1  subject to  d_i + g_i . delta >= t  (every pair),  t <= aim,
                 |delta_j| <= radius

    and the trial `u + delta`, kept if its smallest distance rose by at least `ACCEPT_RATIO` of the predicted gain.
    The radius (from `RADIUS_M`, at most `RADIUS_MAX_M`) doubles after a good step (ratio above 0.75) and halves after
    a poor or refused one. Any evaluated point that is allowed and clear ends the search at once, a probe included.
    The bounds on the base are `evaluate`'s: a trial beyond them is refused ("bound") like any other.

    The room pass (ResolveCollision, after a clear) asks two things more. `counts` keeps the pairs the minimum is
    over (Cindy's body against the world), and every listed pair must stay at least `floor` apart: rows of the LP
    (`_best_step`), and a trial under it is refused ("floor"). A probe under it still gives slopes, but never ends
    the search. Each kept step raises the counted minimum and keeps the floor, so the end is never worse than `start`.

    It stops without clearing when the predicted gain is below max(`SLOPE_TOL` * radius, the noise floor), or when
    the radius shrinks below `RADIUS_MIN_M`. Then: "refused" if a direction or the last trial was refused (with that
    reason); else the same LP again at `RADIUS_MAX_M` (same gradients, no evaluation): if no move that far raises the
    linearised minimum by more than max(`SLOPE_TOL` * `RADIUS_MAX_M`, noise), "optimum" -- a value bound: the model
    has no better point within reach, as at a first-order stationary point of D. Otherwise the model promised more
    than the distances gave, "stalled" (a kink where the nearest pair switches, or noise).

    Args:
        evaluate: u -> `Trial`. It must depend on u alone: it is called at probes and trials in any order. With a
            method ``many`` (a list of u -> their trials, `ChainProbe.many`), the forward probes are asked for at once.
        need: The clearance to reach, metres.
        aim: The clearance a step aims for, metres (above `need`, so that a step lands inside, not on the edge).
        band: `evaluate` lists no pair farther than this, metres (`band_for(aim)`); a pair not listed counts as
            `band`.
        max_steps: Accepted steps before "steps".
        stop: Asked before each iteration; True ends with "stopped" (Esc).
        on_step: Called after each accepted step with (steps, u, trial).
        counts: (role, part, part) -> True for a pair the minimum is over; None: every pair.
        floor: Every listed pair keeps at least this, metres; None: no floor.
        start: Where `u` starts, (3,) metres; None: 0, the seed.

    Returns:
        Outcome: How it ended, at the best allowed `u` (each accepted step raises the minimum).
    """
    step, radius = STEP_M, RADIUS_M
    calls = [0]
    many = getattr(evaluate, "many", None) or (lambda points: [evaluate(at) for at in points])

    def counted(at):
        calls[0] += 1
        return evaluate(at)

    def value(trial) -> float:
        """The minimum the search raises: over the counted pairs; `band` when none is listed."""
        return min((d for key, d in trial.distances.items() if counts is None or counts(key)), default=band)

    def kept(trial) -> bool:
        """Every listed pair at least `floor` apart."""
        return floor is None or trial.lowest(band) >= floor

    u = np.zeros(3) if start is None else np.asarray(start, dtype=float).copy()
    here = counted(u)
    if not here.allowed or not kept(here):
        return Outcome("start", u, here, 0, here.why or "floor", here.detail)
    low = value(here)
    if low >= need:
        return Outcome("clear", u, here, 0)
    steps, model, refusal = 0, None, ("", "")

    def ended():
        """A stop without a clear point (see the docstring)."""
        d, slopes, free, mask, probe_refusal = model
        why, detail = probe_refusal if probe_refusal[0] else refusal
        if why:
            return Outcome("refused", u, here, steps, why, detail)
        _delta, widest = _best_step(d, slopes, free, RADIUS_MAX_M, aim, low, mask, floor)
        noise = NOISE_OVERLAP_M if low < -0.002 else NOISE_APART_M
        return Outcome("optimum" if widest < max(SLOPE_TOL * RADIUS_MAX_M, noise) else "stalled", u, here, steps)

    while True:
        if stop():
            return Outcome("stopped", u, here, steps)
        if calls[0] >= MAX_EVALUATIONS:
            return Outcome("evaluations", u, here, steps)
        if model is None:
            # * Gradients by forward differences; backward where forward is refused; fixed where both are.
            free, probes, probe_refusal = np.ones(3, dtype=bool), [], ("", "")
            ahead = many([u + step * axis for axis in np.eye(3)])
            calls[0] += 3
            for j in range(3):
                for sign in (1.0, -1.0):
                    at = u.copy()
                    at[j] += sign * step
                    probe = ahead[j] if sign > 0.0 else counted(at)
                    if probe.allowed:
                        if value(probe) >= need and kept(probe):
                            return Outcome("clear", at, probe, steps + 1)
                        probes.append((j, sign, probe))
                        break
                    if sign < 0.0:
                        probe_refusal = (probe.why, probe.detail)  # ? refused both ways: this direction is fixed
                else:
                    free[j] = False
            keys = sorted(set(here.distances).union(*(probe.distances for _, _, probe in probes)))
            d = np.array([here.distances.get(key, band) for key in keys])
            slopes = np.zeros((len(keys), 3))
            for j, sign, probe in probes:
                slopes[:, j] = [sign * (probe.distances.get(key, band) - here.distances.get(key, band)) / step
                                for key in keys]
            mask = np.array([counts is None or bool(counts(key)) for key in keys], dtype=bool)
            model = (d, slopes, free, mask, probe_refusal)
        d, slopes, free, mask, _probe_refusal = model
        delta, gain = _best_step(d, slopes, free, radius, aim, low, mask, floor)
        noise = NOISE_OVERLAP_M if low < -0.002 else NOISE_APART_M  # ? EPA only once the hulls' cores overlap
        if gain < max(SLOPE_TOL * radius, noise):
            return ended()
        trial = counted(u + delta)
        if trial.allowed and kept(trial):
            if value(trial) >= need:
                return Outcome("clear", u + delta, trial, steps + 1)
            ratio = (value(trial) - low) / gain
        else:
            ratio, refusal = -np.inf, (trial.why, trial.detail) if not trial.allowed else ("floor", "")
        if ratio > ACCEPT_RATIO:
            u, here, low = u + delta, trial, value(trial)
            steps, model, refusal = steps + 1, None, ("", "")
            if on_step is not None:
                on_step(steps, u, here)
            if steps >= max_steps:
                return Outcome("steps", u, here, steps)
            if ratio > 0.75:
                radius = min(2.0 * radius, RADIUS_MAX_M)
        if ratio < 0.25:
            radius *= 0.5
            if radius < RADIUS_MIN_M:
                return ended()


# --- --- --- --- --- THE BRANCH --- --- --- --- ---

def wrapped(angles):
    """Angles wrapped to [-pi, pi)."""
    return (np.asarray(angles, dtype=float) + np.pi) % (2.0 * np.pi) - np.pi


def branch_change(values: Sequence[float], seed: Sequence[float], lower: Sequence[float], upper: Sequence[float],
                  max_rad: float, det: Optional[float] = None, det_seed: Optional[float] = None) -> str:
    """Why one arm's joints are no longer on the seed's IK branch, or "" if they are.

    A UR-type arm (not cuspidal) has 8 branches, told apart by three signs: of sin q3 (elbow), of sin q5 (wrist 2)
    and, with those two, of the arm Jacobian's determinant (shoulder). The branches meet continuously where a sign
    goes through 0 (q3 or q5 at 0 or pi, the wrist centre on the shoulder axis), so a warm IK can slide from one onto
    the other without a jump. So each sign is tested, with a band around 0 where the arm is near singular (which
    also keeps the finite differences away from where they blow up). On the calibrated arm the singular set is
    det J = 0, not exactly q3 = 0 or q5 = 0; the bands cover that small offset. A joint farther than `max_rad` from
    the seed is refused too.

    Args:
        values, seed: The arm's six joints in UR order (shoulder pan ... wrist 3), radians.
        lower, upper: The six joint limits.
        max_rad: The farthest any joint may be from the seed, radians, wrapped.
        det, det_seed: The arm Jacobian's determinant here and at the seed (`arm_jacobian_det`); None skips it.

    Returns:
        str: e.g. "elbow (it would flip)", "wrist (near a singular pose)", "shoulder (near a singular pose)",
        "configuration (it would switch)", "joints (one would leave its limits)"; "" when on the branch.
    """
    q, q0 = np.asarray(values, dtype=float), np.asarray(seed, dtype=float)
    for index, name in ((2, "elbow"), (4, "wrist")):
        here, there = float(np.sin(q[index])), float(np.sin(q0[index]))
        if np.sign(here) != np.sign(there):
            return f"{name} (it would flip)"
        if abs(here) < SINGULAR_SIN:
            return f"{name} (near a singular pose)"
    if det is not None and det_seed is not None and det_seed != 0.0:
        if np.sign(det) != np.sign(det_seed):
            return "shoulder (it would flip)"
        if abs(det) < SINGULAR_DET_SHARE * abs(det_seed):
            return "shoulder (near a singular pose)"
    if float(np.max(np.abs(wrapped(q - q0)))) > max_rad:
        return "configuration (it would switch)"
    if np.any(q < np.asarray(lower, dtype=float)) or np.any(q > np.asarray(upper, dtype=float)):
        return "joints (one would leave its limits)"
    return ""


def _arm_pose_and_jacobian(client, joint_names: Sequence[str], end_link: str, values: Sequence[float]):
    """Pose the arm in PyBullet; return the end link's world frame (position, 3x3 rotation) and its 6x6 Jacobian.

    The Jacobian's linear half is taken at the end link's own origin (PyBullet's `localPosition` is relative to the
    link's centre of mass), its angular half in world axes; columns in `joint_names` order.
    """
    import pybullet  # noqa: PLC0415

    body, cid = client.robot_puid, client.client_id
    for name, value in zip(joint_names, values):
        pybullet.resetJointState(body, client.robot_joint_puids[name], float(value), physicsClientId=cid)
    link = client.robot_link_puids[end_link]
    state = pybullet.getLinkState(body, link, computeForwardKinematics=True, physicsClientId=cid)
    inertial = np.array(pybullet.getMatrixFromQuaternion(state[3])).reshape(3, 3)
    origin_in_com = (-inertial.T @ np.asarray(state[2], dtype=float)).tolist()
    movable = [j for j in range(pybullet.getNumJoints(body, physicsClientId=cid))
               if pybullet.getJointInfo(body, j, physicsClientId=cid)[2] != pybullet.JOINT_FIXED]
    positions = [pybullet.getJointState(body, j, physicsClientId=cid)[0] for j in movable]
    zeros = [0.0] * len(movable)
    linear, angular = pybullet.calculateJacobian(body, link, origin_in_com, positions, zeros, zeros,
                                                 physicsClientId=cid)
    # ? compas_fab loads the robot with a free base; PyBullet fixes it only because the root link has no mass. Had
    #   it a mass, the Jacobian would start with 6 base columns: skip whatever comes before the joints.
    offset = len(linear[0]) - len(movable)
    columns = [offset + movable.index(client.robot_joint_puids[name]) for name in joint_names]
    # ! PyBullet gives a fixed-base robot's Jacobian in the axes of its base, not the world's: turn both halves. Without
    #   it Newton's error shrinks only by 2 sin(heading / 2) per step, and grows once the base is turned past 60 degrees.
    base = np.array(pybullet.getMatrixFromQuaternion(
        pybullet.getBasePositionAndOrientation(body, physicsClientId=cid)[1])).reshape(3, 3)
    jacobian = np.vstack([base @ np.asarray(linear)[:, columns], base @ np.asarray(angular)[:, columns]])
    rotation = np.array(pybullet.getMatrixFromQuaternion(state[5])).reshape(3, 3)
    return np.asarray(state[4], dtype=float), rotation, jacobian


def arm_jacobian_det(client, joint_names: Sequence[str], end_link: str, values: Sequence[float]) -> float:
    """The determinant of one arm's 6x6 Jacobian (linear over angular) at these joints, from PyBullet.

    It does not depend on where the base stands (a rotation of both halves has determinant 1) nor on the point the
    linear half is taken at (that adds a multiple of the angular rows), so the world may be posed anywhere.

    Args:
        client: The planner's compas_fab PyBullet client.
        joint_names: The arm's six joints, in order.
        end_link: The link the Jacobian is taken at, e.g. "left_ur_arm_tool0".
        values: The six joint values.
    """
    return float(np.linalg.det(_arm_pose_and_jacobian(client, joint_names, end_link, values)[2]))


def follow_arm(client, joint_names: Sequence[str], end_link: str, seed: Sequence[float],
               target) -> Optional[Tuple[list, float]]:
    """One arm's joints that put `end_link` on `target`, by Newton's method from `seed`, with the arm Jacobian's
    determinant there (`arm_jacobian_det`); None if it does not converge.

    The robot's base must already stand where it should in PyBullet (set the planner's state first). Each iteration
    solves J dq = e, e the 6-D error (position, rotation vector), with the step capped at `NEWTON_MAX_STEP_RAD`. From a
    seed on the same branch this converges quadratically to the solution on that branch.

    Args:
        client: The planner's compas_fab PyBullet client.
        joint_names: The arm's six joints, in order.
        end_link: The link to place, e.g. "left_ur_arm_tool0".
        seed: The six joints to start from, radians.
        target: The link's world frame, a compas `Frame` in metres.
    """
    from scipy.spatial.transform import Rotation  # noqa: PLC0415

    point = np.asarray(target.point, dtype=float)
    x, y = np.asarray(target.xaxis, dtype=float), np.asarray(target.yaxis, dtype=float)
    wanted = np.column_stack([x, y, np.cross(x, y)])
    q = np.asarray(seed, dtype=float).copy()
    for _ in range(NEWTON_ITERATIONS):
        position, rotation, jacobian = _arm_pose_and_jacobian(client, joint_names, end_link, q)
        error = np.concatenate([point - position, Rotation.from_matrix(wanted @ rotation.T).as_rotvec()])
        if float(np.max(np.abs(error))) < NEWTON_TOL:
            return q.tolist(), float(np.linalg.det(jacobian))
        try:
            dq = np.linalg.solve(jacobian, error)
        except np.linalg.LinAlgError:
            return None
        largest = float(np.max(np.abs(dq)))
        q = q + (dq * (NEWTON_MAX_STEP_RAD / largest) if largest > NEWTON_MAX_STEP_RAD else dq)
    return None


@dataclass(frozen=True)
class BaseGroups:
    """How each part moves when the base moves, the arms following their targets (`base_groups`).

    "arm": the moving arm links (shoulder to wrist 2) and what hangs on them. "body": the links no arm joint moves
    (base link, bulkhead, wheels, the arm mounts) and what hangs on them: they move rigidly with the base. "world":
    the rest -- the scene, other robots, and the links after each arm's last joint (wrist 3, flange, tool0) with the
    tools and the carried bar, which sit at their flange targets.

    Attributes:
        arm, body: The part names of those two groups, e.g. "robots/cindy/left_ur_arm_forearm_link".
    """

    arm: frozenset
    body: frozenset

    def group(self, part: str) -> str:
        """ "arm", "body" or "world"."""
        return "arm" if part in self.arm else "body" if part in self.body else "world"

    def depends(self, a: str, b: str) -> bool:
        """True when the pair's distance changes with the base: any pair with an arm part, and body against world.

        Two world parts stay where they are, up to the IK tolerance; two body parts move together.
        """
        ga, gb = self.group(a), self.group(b)
        return "arm" in (ga, gb) or ga != gb

    def body_world(self, a: str, b: str) -> bool:
        """True for the body against the world: the pairs the room pass pushes apart (BASE_NUDGE_BODY_ROOM_M)."""
        return {self.group(a), self.group(b)} == {"body", "world"}


def base_groups(robot_id: str, model, arms: Sequence[Sequence[str]], state) -> BaseGroups:
    """Each part's `BaseGroups` group: the test of whether a pair's distance changes when the base moves.

    Args:
        robot_id: E.g. "robots/cindy"; links are named "<robot_id>/<link>".
        model: The robot's compas_robots model.
        arms: Each arm's six joints, base to flange.
        state: A compas_fab state of the mirror: which bodies hang on which links.
    """
    from scaffolding_assembly_core.mirrors.compas import subtree  # noqa: PLC0415

    def below(joint: str) -> set:
        return {f"{robot_id}/{name}" for name in subtree(model, model.get_joint_by_name(joint).child.link)}

    arm = set().union(*(below(joints[0]) - below(joints[-1]) for joints in arms))
    at_target = set().union(*(below(joints[-1]) for joints in arms))
    body = {f"{robot_id}/{link.name}" for link in model.links} - arm - at_target
    # ? A body hanging on a link moves with that link: with the arm, or rigidly with the base.
    hung = {name: f"{robot_id}/{item.attached_to_link}" for name, item in state.rigid_body_states.items()
            if item.attached_to_link}
    arm |= {name for name, link in hung.items() if link in arm}
    body |= {name for name, link in hung.items() if link in body}
    return BaseGroups(frozenset(arm), frozenset(body))


# --- --- --- --- --- THE CHAINS AT THE SEED BASE --- --- --- --- ---

@dataclass
class Chain:
    """One chain of IK branches at the seed base: an approach pair and the pairs the chain solver takes after it.

    Attributes:
        configurations: Role -> the robot's full compas configuration at the seed base (ssik's raw joints).
        distances: As `Trial.distances`, at the seed base.
    """

    configurations: Dict[str, object]
    distances: Dict[Tuple[str, str, str], float]

    def lowest(self, band: float) -> float:
        return min(self.distances.values(), default=band)

    def nearest(self) -> Optional[Tuple[str, str, str]]:
        """The (role, part, part) with the smallest distance, or None."""
        return nearest_key(self.distances)

    def per_pose(self, band: float) -> Dict[str, Tuple[float, Optional[Tuple[str, str]]]]:
        """Role -> (its smallest distance, its pair), for the line under a candidate."""
        out = {}
        for role in ROLES:
            pair = nearest_key({key[1:]: value for key, value in self.distances.items() if key[0] == role})
            out[role] = (self.distances[(role, *pair)], pair) if pair else (band, None)
        return out


def group_values(state, group: str, rcell) -> List[float]:
    """One planning group's joint values in a state, in the group's order (tamp's `extract_group_config`)."""
    from husky_assembly_tamp.keyframe.dual_arm_ik import extract_group_config  # noqa: PLC0415

    return [float(v) for v in extract_group_config(state, group, rcell)["joint_values"]]


def chain_state(movements: Mapping[str, object], chain: Chain, role: str, frame_mm):
    """A chain's pose `role` at a base: the movement's state (its attachments) with the base and the chain's joints."""
    from husky_assembly_tamp.keyframe.dual_arm_ik import apply_base_frame_mm  # noqa: PLC0415

    state = movements[role].start_state.copy()
    apply_base_frame_mm(state, frame_mm)
    state.robot_configuration = chain.configurations[role].copy()
    return state


@dataclass
class ChainTable:
    """The chains at a base, per candidate of one role (`chain_table`); the ranked solve and InspectCandidates
    ask for "M1": one chain per approach pair.

    Attributes:
        chains: Per candidate of the failing movement, in its order, the best chain through it, or None when no
            approach branch leads to it.
        fixed: (role, part, part) -> metres, the overlaps the base cannot change (below 0), e.g. a tool at its
            target in a bar.
    """

    chains: List[Optional[Chain]]
    fixed: Dict[Tuple[str, str, str], float]


def branch_pairs(planner, movement, base_mm, groups: Tuple[str, str]) -> dict:
    """Every ssik branch pair of one keyframe movement at a base, as joint values, without any collision check.

    A candidate is the core's joints, ``{"joints": {name: value}}`` for both arms' 12 joints: a pair differs from the
    movement's state only in those, and `chain_table` places them into the core's scene to measure them. No compas
    state per pair: one is a deep copy of the whole scene (175 bodies, about 76 ms), and 64 pairs per pose made the
    copies about 90% of a chain ranking.

    Args:
        planner: The lent planner.
        movement: The keyframe movement: its `start_state` and `target_ee_frames`.
        base_mm: The base frame (4, 4), mm.
        groups: The (left, right) planning groups.

    Returns:
        dict: {"branch_counts": {"left": n, "right": m}, "candidates": [{"joints": {...}}, ...]}, every left branch
        with every right one.
    """
    from husky_assembly_tamp.keyframe import config as tamp_config  # noqa: PLC0415
    from husky_assembly_tamp.keyframe import dual_arm_ik, ssik_client  # noqa: PLC0415
    from core import process_planning  # noqa: PLC0415

    # * ssik wants each target in its arm's base link frame, and that depends on the base alone: stand the robot there
    #   and read the two links. The query itself is tamp's (`dual_arm_ik._ssik_branch_data`), which pushes a whole
    #   state into PyBullet first.
    process_planning.set_base(planner.client, base_mm)
    joints = {}
    for side, group in zip(("left", "right"), groups):
        arm_base = dual_arm_ik.frame_to_m_matrix(
            dual_arm_ik._link_world_frame_m(planner, tamp_config.SSIK_ARM_BUILD[side][0]))
        target = np.linalg.inv(arm_base) @ dual_arm_ik.frame_to_m_matrix(movement.target_ee_frames[side])
        names = list(planner.client.robot_cell.zero_configuration(group).joint_names)
        joints[side] = [dict(zip(names, (float(v) for v in values)))
                        for values in ssik_client.solve(side, target, max_solutions=8)]
    candidates = [{"joints": {**left, **right}} for left in joints["left"] for right in joints["right"]]
    return {"branch_counts": {side: len(found) for side, found in joints.items()}, "candidates": candidates}


def _candidate_joints(candidate) -> Dict[str, float]:
    """A candidate's joints: `branch_pairs`' own, or read once from a tamp candidate's compas state."""
    if "joints" in candidate:
        return candidate["joints"]
    configuration = candidate["state"].robot_configuration
    return dict(zip(configuration.joint_names, (float(v) for v in configuration.joint_values)))


def chain_table(planner, store: dict, robot_id: str, movements: Mapping[str, object], scenes: Mapping[str, object],
                seed_mm, failing: str, enumerated: Mapping[str, dict], depends, band: float,
                groups: Tuple[str, str], log=print) -> ChainTable:
    """Every chain at the seed base, one per approach pair, grouped by the failing movement's pair: the best of each.

    A chain goes forward as tamp's chain solver goes: each arm's next branch is the one nearest its last
    (`dual_arm_ik._nearest_cfg`, imported so the rule stays tamp's). The chains through a candidate of the failing
    movement are those that reach its pair there; the best is the one with the largest smallest distance.

    Args:
        planner: The lent planner.
        store: Where the mirrors are kept.
        robot_id: The planned robot.
        movements: Role -> keyframe movement (`process_planning.keyframe_movements`).
        scenes: Role -> the movement's core scene (`process.scene_at`).
        seed_mm: The seed base frame (4, 4), mm.
        failing: The failing movement's role, e.g. "M2".
        enumerated: Role -> `enumerate_ssik_candidate_pairs` result at the seed, for the roles already enumerated;
            the others are enumerated here.
        depends: `BaseGroups.depends`.
        band: Distances are listed up to this, metres.
        groups: The (left, right) planning groups.
    """
    from husky_assembly_tamp.keyframe import dual_arm_ik  # noqa: PLC0415
    from core import process_planning  # noqa: PLC0415

    from scaffolding_assembly_core.geometry import Pose  # noqa: PLC0415
    from scaffolding_assembly_core.mirrors.compas import filled  # noqa: PLC0415
    from core.process_display import place  # noqa: PLC0415

    rcell = planner.client.robot_cell
    sides = tuple(zip(("left", "right"), groups))
    base_m = np.array(seed_mm, dtype=float)
    base_m[:3, 3] /= 1000.0
    base_pose = Pose.from_matrix(base_m)
    # * A chain's poses as full compas configurations (the boundary to tamp and compas_fab: `ChainProbe`,
    #   `chain_state`): each movement's configuration with the chain's joints (the core's `filled`).
    default = rcell.default_cell_state().robot_configuration
    templates = {role: movements[role].start_state.robot_configuration or default for role in ROLES}
    results = dict(enumerated)
    for role in ROLES:
        if role not in results:
            results[role] = branch_pairs(planner, movements[role], seed_mm, groups)
    # * Per role and arm, the distinct branches; per role, the candidate state of each (left, right) pair, and
    #   each candidate's pair, in the candidates' order.
    group_names = {side: list(rcell.get_configurable_joint_names(group)) for side, group in sides}
    branches, pairs, indices = {}, {}, {}
    for role in ROLES:
        branches[role] = {"left": [], "right": []}
        pairs[role], indices[role] = {}, []
        for candidate in results[role]["candidates"]:
            joints = _candidate_joints(candidate)
            index = []
            for side, _group in sides:
                values = tuple(round(joints[name], 9) for name in group_names[side])
                found = branches[role][side]
                if values not in found:
                    found.append(values)
                index.append(found.index(values))
            pairs[role][tuple(index)] = joints
            indices[role].append(tuple(index))

    def forward(role_from: str, role_to: str, side: str, i: int) -> Optional[int]:
        """The branch of `role_to` nearest branch `i` of `role_from`; None where the arm has none at `role_to`."""
        options = [SimpleNamespace(joint_values=list(v)) for v in branches[role_to][side]]
        if not options:
            return None
        nearest = dual_arm_ik._nearest_cfg(options, list(branches[role_from][side][i]))
        return options.index(nearest)

    # * One chain per approach pair: its pair at each role. None where an arm has no branch at a later pose.
    chains = {}
    for start in pairs["M1"]:
        at, path = start, {"M1": start}
        for role_from, role_to in (("M1", "M2"), ("M2", "M3")):
            at = tuple(forward(role_from, role_to, side, i) for side, i in zip(("left", "right"), at))
            if None in at:
                break
            path[role_to] = at
        if all(path.get(role) in pairs[role] for role in ROLES):
            chains[start] = path
    # * The distances of each pair a chain uses, one role at a time (a check is valid until the next sync).
    measured, fixed = {}, {}
    for role in ROLES:
        needed = sorted({path[role] for path in chains.values()})
        if not needed:
            continue
        # * The core's scene of this pose, the robot at the base with the first pair's joints; each pair's joints
        #   go into the core's check of that scene.
        scene = scenes[role].copy()
        place(scene, robot_id, base_pose, pairs[role][needed[0]])
        check, joint_names, _values = process_planning.arm_check(store, scene, robot_id, band, base_moves=True,
                                                                 log=log)
        for pair in needed:
            values = [float(pairs[role][pair][name]) for name in joint_names]
            found = {}
            for (a, b), distance in check.distances(values, signed=True).items():
                if depends(a, b):
                    found[(role, a, b)] = float(distance)
                elif distance < 0.0:
                    fixed[(role, a, b)] = float(distance)
            measured[(role, pair)] = found
    # * The failing movement's candidates, each with the best chain through it.
    out = []
    for index in indices[failing]:
        best = None
        for path in chains.values():
            if path[failing] != index:
                continue
            chain = Chain({role: filled(templates[role], pairs[role][path[role]]) for role in ROLES},
                          {key: value for role in ROLES for key, value in measured[(role, path[role])].items()})
            if best is None or chain.lowest(band) > best.lowest(band):
                best = chain
        out.append(best)
    return ChainTable(out, fixed)


# --- --- --- --- --- FOLLOWING THE CHAIN AS THE BASE MOVES --- --- --- --- ---

class FollowedPoses:
    """`Trial.data` of a `ChainProbe`: the base and the arms' joints at each pose, and their compas_fab states.

    Attributes:
        frame: The base frame (4, 4), mm.
        joints: Role -> both arms' 12 joints, {name: radians}.
        states: Role -> the pose as a compas_fab state, for tamp, compas_fab's checks, the preview and what is saved.
            Built when first asked for: each is a copy of the whole scene, and most trials are only measured.
    """

    def __init__(self, movements, chain: Chain, frame, joints: Mapping[str, Mapping[str, float]]):
        self._movements, self._chain = movements, chain
        self.frame, self.joints = frame, dict(joints)
        self._states = None

    @property
    def states(self) -> Dict[str, object]:
        if self._states is None:
            self._states = {}
            for role, joints in self.joints.items():
                state = chain_state(self._movements, self._chain, role, self.frame)
                for name, value in joints.items():
                    state.robot_configuration[name] = value
                self._states[role] = state
        return self._states


class ChainProbe:
    """`evaluate` for `raise_clearance`: one chain's three poses at a nudged base.

    Each pose's joints come from Newton's method (`follow_arm`), always started from the chain's joints at the seed
    base, so a trial depends on `u` alone. Each pose's distances come from its own scene (`process_planning.PoseWorld`):
    synced once, then only the robot's base and joints are set. `many` goes pose by pose through all its bases, so it
    syncs each pose once; asking for one base at a time syncs each pose each time. The bounds, the ground and the home
    check come first: a trial that fails them is refused before any IK.
    """

    def __init__(self, planner, store: dict, robot_id: str, movements, scenes, chain: Chain, seed_mm, *,
                 snap: Callable, home_check: Callable, depends: Callable, groups: Tuple[str, str], band: float,
                 max_mm: float, max_deg: float, branch_deg: float, log=print):
        """
        Args:
            planner: The lent planner.
            store: Where the mirrors are kept.
            robot_id: The planned robot.
            movements, scenes: Role -> keyframe movement, and its core scene.
            chain: The chain to follow (`chain_table`).
            seed_mm: The seed base frame (4, 4), mm.
            snap: point_mm -> (ground point mm, normal), or (None, None) off the ground.
            home_check: frame -> None where the robot, arms at home, collides (`process_planning.home_check`).
            depends: `BaseGroups.depends`.
            groups: The (left, right) planning groups.
            band: Distances are listed up to this, metres.
            max_mm, max_deg: How far the base may move and turn from the seed.
            branch_deg: How far any joint may get from the chain's at the seed, degrees.
        """
        from core import process_planning  # noqa: PLC0415

        self._planner = planner
        self._movements, self._chain = movements, chain
        self._worlds = {role: process_planning.PoseWorld(store, scenes[role], robot_id, log=log) for role in ROLES}
        self.seed_mm = np.asarray(seed_mm, dtype=float)
        self._snap, self._home, self._depends = snap, home_check, depends
        self.band, self.max_mm, self.max_deg = float(band), float(max_mm), float(max_deg)
        self._branch = float(np.radians(branch_deg))
        targets = [np.asarray(frame.point, dtype=float) * 1000.0 for role in ROLES
                   for frame in movements[role].target_ee_frames.values()]
        self.centre_mm, self.rho_m = turn_centre(self.seed_mm, targets)
        rcell = planner.client.robot_cell
        model = rcell.robot_model
        sides = tuple(zip(("left", "right"), groups))
        self._names = {side: list(rcell.get_configurable_joint_names(group)) for side, group in sides}
        self._limits = {side: ([model.get_joint_by_name(n).limit.lower for n in names],
                               [model.get_joint_by_name(n).limit.upper for n in names])
                        for side, names in self._names.items()}
        joints = {role: dict(zip(chain.configurations[role].joint_names, chain.configurations[role].joint_values))
                  for role in ROLES}
        self._seeds = {role: {side: [float(joints[role][name]) for name in names] for side, names in self._names.items()}
                       for role in ROLES}
        self._ends = {side: rcell.get_end_effector_link_name(group) for side, group in sides}
        self._dets = {role: {side: arm_jacobian_det(planner.client, self._names[side], self._ends[side],
                                                    self._seeds[role][side]) for side in self._names}
                      for role in ROLES}

    def frame(self, u) -> np.ndarray:
        """The base frame of a nudge, (4, 4) mm."""
        return frame_at(self.seed_mm, u, self.centre_mm, self.rho_m)

    def moved(self, u) -> Tuple[float, float]:
        """(mm the base origin moved, degrees it turned) from the seed."""
        frame = self.frame(u)
        return float(np.linalg.norm(frame[:3, 3] - self.seed_mm[:3, 3])), float(np.degrees(u[2] / self.rho_m))

    def __call__(self, u) -> Trial:
        return self.many([u])[0]

    def many(self, points) -> List[Trial]:
        """The trials at many nudges, as one call each would give, measured pose by pose (one sync per pose)."""
        frames = [self.frame(u) for u in points]
        trials: List[Optional[Trial]] = [self._refused(u, frame) for u, frame in zip(points, frames)]
        joints: List[Dict[str, Dict[str, float]]] = [{} for _ in frames]
        found: List[Dict[Tuple[str, str, str], float]] = [{} for _ in frames]
        for role in ROLES:
            for i, frame in enumerate(frames):
                if trials[i] is not None:
                    continue
                followed, trials[i] = self._follow(role, frame)
                if trials[i] is not None:
                    continue
                joints[i][role] = followed
                for (a, b), distance in self._worlds[role].distances(frame, followed, self.band).items():
                    if self._depends(a, b):
                        found[i][(role, a, b)] = float(distance)
        return [trial or Trial(True, distances=found[i], data=FollowedPoses(self._movements, self._chain, frames[i],
                                                                            joints[i]))
                for i, trial in enumerate(trials)]

    def _refused(self, u, frame) -> Optional[Trial]:
        """Why a base is refused before any IK (the bounds, the ground, the arms at home), or None."""
        moved_mm, turned_deg = self.moved(u)
        if moved_mm > self.max_mm or abs(turned_deg) > self.max_deg:
            return Trial(False, "bound")
        # * On the ground: the nearest ground point within base_search.OFF_GROUND_MM, in plan as the base search
        #   measures it and in height too (this base keeps the seed's plane instead of following the ground).
        ground, _normal = self._snap(frame[:3, 3])
        off = None if ground is None else float(np.linalg.norm(np.asarray(ground, dtype=float) - frame[:3, 3]))
        if off is None or off > base_search.OFF_GROUND_MM:
            return Trial(False, "ground")
        if self._home(frame) is None:
            return Trial(False, "home")
        return None

    def _follow(self, role: str, frame) -> Tuple[Dict[str, float], Optional[Trial]]:
        """Both arms' joints on their targets at a pose and base, on the chain's branch; else ({}, why refused)."""
        from core import process_planning  # noqa: PLC0415

        client = self._worlds[role].ready(self.band)
        process_planning.set_base(client, frame)  # ? where Newton's method needs it
        joints: Dict[str, float] = {}
        for side, names in self._names.items():
            seed = self._seeds[role][side]
            followed = follow_arm(client, names, self._ends[side], seed, self._movements[role].target_ee_frames[side])
            if followed is None:
                return {}, Trial(False, "reach", f"the {side} arm at {POSES[role]}")
            values, det = followed
            change = branch_change(values, seed, *self._limits[side], self._branch, det, self._dets[role][side])
            if change:
                return {}, Trial(False, "branch", f"the {side} arm's {change} at {POSES[role]}")
            joints.update(zip(names, (float(value) for value in values)))
        return joints, None


# --- --- --- --- --- THE FINAL CHECK --- --- --- --- ---

def full_check(planner, states: Mapping[str, object]) -> Tuple[str, str]:
    """compas_fab's full collision check of a chain's poses (tamp's own, CC.1 to CC.5), before they are kept.

    The chain is chosen and moved on the core's distances alone (`chain_table`, `ChainProbe`); this is the one check
    of the joints that are saved with the planner's own collision check, so a pose the two would judge differently is
    never kept.

    Args:
        planner: The lent planner.
        states: Role -> the pose's state ("M1", "M2", "M3"), e.g. `Trial.data.states`.

    Returns:
        tuple: ("", "") when every pose passes; else (the first role that fails, why).
    """
    for role in ROLES:
        try:
            planner.check_collision(states[role], options={"full_report": False, "verbose": False})
        except Exception as exc:  # noqa: BLE001 -- compas_fab's CollisionCheckError, or a check that cannot run
            return role, str(exc) or type(exc).__name__
    return "", ""
