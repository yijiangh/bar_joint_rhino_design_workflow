"""Propose robot bases for a bar's keyframe chain by optimising a cost, instead of sampling them at random.

The cost of a base (ground point and heading) is `base_region.extension_cost` -- how far the arms are from a partly
extended pose over all flange targets -- plus a penalty where the robot, arms at home, stands near the scene. A base
where it collides there is ruled out: the robot returns to home at this same base after the retreat.

`proposals` yields bases around the base the user picked (the seed), which carries what the cost does not know: the
side of the bar to stand on, and the heading the left / right tools were assigned from. So the search stays within a
radius of the seed and within an angle of its heading:

1. Descend from the seed itself: a short derivative-free descent on (x, y, heading) of the full cost.
2. The arm cost of every ground grid cell in the radius at its best allowed heading: closed form, no planner.
3. Walk those cells from the cheapest and ask `HomeCheck` (one planner call each) until one does not collide,
   descend from there, and yield the result. Each cell is checked at its cheapest heading only.
4. Once every cell is used up that way, walk again over the cells that collided (or were passed over beside one that
   did) and check each at a few more of its allowed headings, cheapest first, 20 degrees apart: a robot that collides
   facing one way often stands clear turned 45 degrees, but such a base is worse, so it comes after all the others.
5. Asked again (the IK chain failed there), carry on where the walk stopped, away from the bases already given.

Rhino-free (numpy, scipy and the core; `HomeCheck` needs the planner's compas_fab and PyBullet).

- ! A proposal is not a promise: joint limits, the arms' own collisions on the way and the IK branches are not looked
  at. The caller still solves the chain there.
"""

from __future__ import annotations

from typing import Callable, Iterator, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import minimize

from core import base_region

#: What a base that cannot be used costs in the descent (finite: Nelder-Mead compares values).
_RULED_OUT = 1.0e3
#: A descent step is ruled out when the ground is farther than this from where it asked to stand, in mm.
OFF_GROUND_MM = 1.0
#: The other headings a cell is collision-checked at, when its cheapest collides, are at least this far apart.
HEADING_GAP = np.radians(20.0)
#: A proposal whose IK chain missed the clearance by less than this (mm; the best chain's smallest distance above
#: minus this) is a near miss: the next proposals keep only a grid cell away from it, not the full spacing. A working
#: base is often a turn or a few cm away (B52: 0.8 mm at a proposal, 14.8 mm at a base 130 mm from it).
NEAR_MISS_MM = 5.0


def _shallow_copying(state):
    """`state` as an object whose `copy()` is shallow: a new state sharing the bodies, tools and configuration.

    compas_fab's `set_robot_cell_state` deep-copies the state it is given on every call, to keep it as the client's
    `robot_cell_state` (read only: CC.2 to CC.5 read flags and touch lists from it). For `HomeCheck` that was 85% of
    a check (about 85 ms of 100: the whole scene, every call). Only the base frame changes between its checks, and
    `apply_base_frame_mm` replaces it rather than changing it, so a shallow snapshot stays right.
    ! The state must not be changed in place after a check (only its `robot_base_frame` replaced).
    """
    class ShallowCopying(type(state)):
        def copy(self, cls=None, copy_guid=False):
            twin = object.__new__(type(self))
            twin.__dict__.update(self.__dict__)
            return twin

    quick = object.__new__(ShallowCopying)
    quick.__dict__.update(state.__dict__)
    return quick


class HomeCheck:
    """The robot at a base with its arms at home: does it collide with the scene, and how near is it?

    Uses the planner's own check on the retreat scene (the new bar in place and let go), so it sees what the IK
    solve will see.

    Attributes:
        available (bool): False when the process has no home configuration: every base then passes, unmeasured.
        calls (int): How many bases were checked.
    """

    def __init__(self, planner, movements, near_m: float = 0.0, log=print):
        """
        Args:
            planner: The lent planner.
            movements (dict): The keyframe movements; "M4" carries the home configuration and the retreat scene.
            near_m: Measure the clearance up to this distance in metres; 0 = only collide or not.
            log: Where the one line about a robot that collides with itself goes.
        """
        self._planner, self._near, self._log = planner, float(near_m), log
        self.calls = 0
        home = movements["M4"].target_configuration
        self.available = home is not None
        self._self_checked = False
        self._always_collides = False
        if self.available:
            state = movements["M4"].start_state.copy()
            state.robot_configuration = home.copy()
            self._state = _shallow_copying(state)
            self._link_names = {index: name for name, index in planner.client.robot_link_puids.items()}

    def __call__(self, frame_mm) -> Optional[float]:
        """None where the robot collides; else its clearance in metres, capped at `near_m` (NaN when not measured).

        Args:
            frame_mm: The base frame (4, 4), translation in mm.
        """
        from compas_fab.backends import CollisionCheckError, PyBulletPlanner  # noqa: PLC0415  (heavy, only needed here)
        from husky_assembly_tamp.keyframe.dual_arm_ik import apply_base_frame_mm  # noqa: PLC0415

        if not self.available:
            return float("nan")
        self.calls += 1
        quiet = {"full_report": False, "verbose": False}
        apply_base_frame_mm(self._state, frame_mm)
        if not self._self_checked:
            # Only the robot's links against each other (compas_fab's step CC.1, about 570 link pairs) are the same
            # wherever the base stands: check that once, and everything else per base.
            # ! Not CC.2 once: the core mirror holds the other robots (Alice, Belle) as tools of this planner, so CC.2
            #   is also "Cindy against the support robots", which depends on the base. Checked once at the first base
            #   (often the placed one, overlapping a support robot) it ruled out every base of the search.
            # ? compas_fab's own method, not the mirror's: the mirror's would add CC.6 (tools against the other
            #   robots), which also depends on the base.
            self._self_checked = True
            try:
                PyBulletPlanner.check_collision(self._planner, self._state, options=dict(
                    quiet, _skip_cc2=True, _skip_cc3=True, _skip_cc4=True, _skip_cc5=True))
            except CollisionCheckError as exc:
                self._always_collides = True
                self._log(f"base_search: the robot collides with itself at home, whatever the base: {exc}")
        if self._always_collides:
            return None
        try:
            # Per base: the robot against its tools and the other robots (CC.2, and the mirror's CC.6) and the scene.
            self._planner.check_collision(self._state, options=dict(quiet, _skip_cc1=True))
        except CollisionCheckError:
            return None
        return self._clearance() if self._near > 0.0 else float("nan")

    def _clearance(self) -> float:
        """How near the robot's links are to the scene's standing bodies (the check above left it at the base).

        PyBullet's closest-point query, which the collision check asks with distance 0. Skips what the check skips:
        hidden bodies, bodies the robot carries, and links allowed to touch a body.
        """
        import pybullet  # noqa: PLC0415  (only needed here)

        client, nearest = self._planner.client, self._near
        for name, body_ids in client.rigid_bodies_puids.items():
            body = self._state.rigid_body_states[name]
            if body.is_hidden or body.attached_to_tool or body.attached_to_link:
                continue
            for body_id in body_ids:
                for point in pybullet.getClosestPoints(bodyA=client.robot_puid, bodyB=body_id, distance=self._near,
                                                       physicsClientId=client.client_id):
                    if self._link_names.get(point[3]) not in body.touch_links:  # [3] robot link, [8] distance
                        nearest = min(nearest, point[8])
        return max(nearest, 0.0)


class Trace:
    """What one search did, for `core.base_search_viz` to draw: lists the search appends to as it goes.

    Attributes:
        cells: (base frames (N, 4, 4) in mm, arm costs (N,)) of the ground cells the search ranked in closed form,
            each at its cheapest allowed heading; None before it did.
        costs: (frame, cost) of every base whose full cost was computed.
        checks: (frame, collides) of every base handed to the collision check.
        paths: Per descent, its start and then every base cheaper than all before it.
        proposed: The frames yielded.
    """

    def __init__(self):
        self.cells = None
        self.costs, self.checks, self.paths, self.proposed = [], [], [], []


def crowding(clearance_m, near_m: float, weight: float):
    """The cost of standing near the scene: 0 from `near_m` on, rising with the square to `weight` at contact.

    NaN (not measured) costs nothing. Works on numbers and arrays.
    """
    if near_m <= 0.0:
        return np.zeros_like(np.asarray(clearance_m, dtype=float)) + 0.0
    short = np.clip(1.0 - np.nan_to_num(np.asarray(clearance_m, dtype=float), nan=near_m) / near_m, 0.0, 1.0)
    return weight * short * short


def drive_cost(frame_mm, check: Callable, near_m: float, weight: float, drive_mm: float) -> float:
    """The cost of having no room to drive: the robot (arms at home) moved `drive_mm` forward and backward along its
    heading, each way costing as `crowding` at the moved pose (`weight` where it collides); the cheaper way counts.

    One free way is enough: the robot drives in straight, forward or backward. Two planner checks.
    """
    frame = np.asarray(frame_mm, dtype=float)
    costs = []
    for sign in (1.0, -1.0):
        moved = frame.copy()
        moved[:3, 3] = frame[:3, 3] + sign * float(drive_mm) * frame[:3, 0]
        clearance = check(moved)
        costs.append(float(weight) if clearance is None else float(crowding(clearance, near_m, weight)))
    return min(costs)


def frame_yaw(frame_mm) -> float:
    """The heading of a base frame, in the convention of `base_region.feasible_yaws`."""
    frame = np.asarray(frame_mm, dtype=float)
    ahead, left = base_region.heading_axes(frame[None, :3, 2])
    return float(np.arctan2(frame[:3, 0] @ left[0], frame[:3, 0] @ ahead[0]))


def _turned(yaws, facing: float):
    """How far headings are turned away from `facing`, in radians (0 to pi)."""
    return np.abs((np.asarray(yaws, dtype=float) - facing + np.pi) % (2.0 * np.pi) - np.pi)


def ranked_cells(soups, limits: Sequence[base_region.Constraint], step_mm: float, yaw_steps: int, prefer: float,
                 seed_mm=None, radius_mm: float = 0.0, facing: Optional[float] = None,
                 facing_range: float = np.pi) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Every ground grid cell the arms reach all targets from, at its cheapest heading, cheapest cell first.

    Args:
        seed_mm, radius_mm: Keep only the cells within this distance of this point in plan; no seed = all.
        facing, facing_range: Keep only the headings within this angle of this one, in radians; no facing = all.

    Returns:
        tuple: (points (N, 3) in mm, unit normals (N, 3), headings (N,) in radians, arm costs (N,)).
    """
    lower, upper = base_region.window(limits)
    points, normals = base_region.ground_grid(soups, lower, upper, step_mm)
    yaws = np.linspace(-np.pi, np.pi, int(yaw_steps), endpoint=False)
    if seed_mm is not None and len(points):
        inside = np.hypot(points[:, 0] - seed_mm[0], points[:, 1] - seed_mm[1]) <= radius_mm
        points, normals = points[inside], normals[inside]
    if not len(points):
        return points, normals, np.zeros(0), np.zeros(0)
    allowed = base_region.feasible_yaws(points, normals, limits, yaws)
    if facing is not None:
        allowed &= (_turned(yaws, facing) <= facing_range)[None, :]
    costs = np.where(allowed, base_region.extension_cost(points, normals, limits, yaws, prefer), np.inf)
    cheapest = costs.argmin(axis=1)
    cost = costs[np.arange(len(points)), cheapest]
    order = np.argsort(cost, kind="stable")
    order = order[np.isfinite(cost[order])]
    return points[order], normals[order], yaws[cheapest[order]], cost[order]


def _descend(point_mm, yaw: float, start_cost: float, start_frame, limits, check: Callable, snap: Callable, *,
             step_mm: float, yaw_step: float, prefer: float, near_m: float, weight: float, evals: int,
             seed_mm=None, radius_mm: float = 0.0, facing: Optional[float] = None, facing_range: float = np.pi,
             avoid=(), drive: Optional[Callable] = None, trace: Optional[Trace] = None):
    """Nelder-Mead on (x, y, heading) from one usable base; returns the cheapest (cost, frame) it saw.

    `drive`: ``frame_mm -> cost`` of the room to drive in (`drive_cost`), added to every base's cost; None = none.

    ? Derivative-free: the clearance has kinks wherever another pair of bodies becomes the nearest, and every value
    costs a planner call, so a few dozen evaluations of a 3-variable simplex are the whole budget.
    """
    best = [start_cost, start_frame]
    path = [start_frame] if start_cost < _RULED_OUT else []
    if trace is not None:
        trace.paths.append(path)
        if path:
            trace.costs.append((start_frame, start_cost))

    def cost_at(u) -> float:
        asked = np.array([point_mm[0] + u[0] * step_mm, point_mm[1] + u[1] * step_mm, point_mm[2]])
        if seed_mm is not None and float(np.hypot(asked[0] - seed_mm[0], asked[1] - seed_mm[1])) > radius_mm:
            return _RULED_OUT
        # Descents from different cells run into the same low point: keep off the bases already tried, each by its
        # own radius (x, y, radius in mm).
        if any(float(np.hypot(asked[0] - x, asked[1] - y)) < radius for x, y, radius in avoid):
            return _RULED_OUT
        if facing is not None and float(_turned(yaw + u[2] * yaw_step, facing)) > facing_range:
            return _RULED_OUT
        on_ground, normal = snap(asked)
        if on_ground is None or float(np.hypot(*(np.asarray(on_ground)[:2] - asked[:2]))) > OFF_GROUND_MM:
            return _RULED_OUT
        at, up, heading = np.asarray(on_ground, dtype=float)[None, :], np.asarray(normal, dtype=float)[None, :], \
            [yaw + u[2] * yaw_step]
        if not base_region.feasible_yaws(at, up, limits, heading)[0, 0]:
            return _RULED_OUT
        frame = base_region.base_frames(at, up, heading)[0]
        clearance = check(frame)
        if clearance is None:
            return _RULED_OUT
        value = float(base_region.extension_cost(at, up, limits, heading, prefer)[0, 0]
                      + crowding(clearance, near_m, weight) + (drive(frame) if drive is not None else 0.0))
        if trace is not None:
            trace.costs.append((frame, value))
        if value < best[0]:
            best[:] = [value, frame]
            path.append(frame)
        return value

    if evals > 0:
        simplex = np.vstack([np.zeros(3), np.eye(3)])
        minimize(cost_at, np.zeros(3), method="Nelder-Mead",
                 options={"initial_simplex": simplex, "maxfev": int(evals), "xatol": 0.05, "fatol": 1e-5})
    return best[0], best[1]


def _clear_heading(at, normal, yaw: float, arm_cost: float, limits, check: Callable, *, prefer: float,
                   yaw_steps: int, facing: Optional[float], facing_range: float, count: int,
                   known_to_collide: bool = False):
    """The cheapest heading of one ground cell where the robot does not collide: (yaw, arm cost, frame, clearance).

    The cell's cheapest heading first; if it collides, up to ``count - 1`` more of its allowed headings, cheapest
    first, each at least `HEADING_GAP` from every heading checked. None when all of them collide.
    `known_to_collide`: the cheapest heading was checked before and collided; it is not asked again.
    """
    def checked(heading):
        frame = base_region.base_frames(at[None, :], normal[None, :], [heading])[0]
        return frame, check(frame)

    if not known_to_collide:
        frame, clearance = checked(yaw)
        if clearance is not None:
            return yaw, arm_cost, frame, clearance
    if count <= 1:
        return None
    yaws = np.linspace(-np.pi, np.pi, int(yaw_steps), endpoint=False)
    allowed = base_region.feasible_yaws(at[None, :], normal[None, :], limits, yaws)[0]
    if facing is not None:
        allowed &= _turned(yaws, facing) <= facing_range
    costs = base_region.extension_cost(at[None, :], normal[None, :], limits, yaws, prefer)[0]
    tried = [yaw]
    for i in np.argsort(np.where(allowed, costs, np.inf), kind="stable"):
        if len(tried) >= count or not allowed[i]:
            break
        if float(_turned(np.array(tried), float(yaws[i])).min()) < HEADING_GAP - 1e-9:
            continue
        tried.append(float(yaws[i]))
        frame, clearance = checked(float(yaws[i]))
        if clearance is not None:
            return float(yaws[i]), float(costs[i]), frame, clearance
    return None


def _after_try(missed_by: Optional[Callable], frame, discs, tried, rows: int, step_mm: float, label: str, log):
    """After the caller tried `frame`: on a near miss, narrow its last `rows` keep-away discs and its descent radius
    to one grid cell (a working base is often a few cm or a turn away); returns the discs."""
    if missed_by is None:
        return discs
    missed = missed_by(frame)
    if missed is None or missed * 1000.0 < -NEAR_MISS_MM:
        return discs
    discs = discs.copy()
    discs[-rows:, 2] = 1.5 * step_mm
    x, y, _radius = tried[-1]
    tried[-1] = (x, y, 1.5 * step_mm)
    log(f"base_search: {label} was a near miss (best chain {1000.0 * missed:+.1f} mm): looking close around it too.")
    return discs


def proposals(soups, limits: Sequence[base_region.Constraint], check: Callable, snap: Callable, *,
              step_mm: float, yaw_steps: int, prefer: float, near_m: float, weight: float, spacing_mm: float,
              max_checks: int, refine_evals: int, seed_frame_mm=None, radius_mm: float = 0.0,
              facing_range: float = np.pi, headings_per_cell: int = 1, missed_by: Optional[Callable] = None,
              drive_mm: float = 0.0, drive_weight: float = 0.0, log=print,
              trace: Optional[Trace] = None) -> Iterator[np.ndarray]:
    """Yield base frames (4, 4, translation in mm) for the caller to solve the IK chain at.

    With a seed: first the descent from the seed itself, then the cells around it from the cheapest. The seed itself
    is never yielded (the caller tried it).

    Args:
        soups: The ground as triangle soups, each (vertices (V, 3) in mm, triangles (T, 3) of vertex rows).
        limits: The flange targets as `base_region.constraints`.
        check: `HomeCheck`, or any ``frame_mm -> None | clearance in metres``.
        snap: ``point_mm -> (closest ground point in mm, unit normal)``, or (None, None) off the ground.
        step_mm, yaw_steps: The grid of ground cells and headings the search starts from.
        prefer: The arm extension that costs nothing (see `base_region.extension_cost`).
        near_m, weight: The clearance penalty (see `crowding`).
        spacing_mm: A later proposal starts at least this far from every earlier one.
        max_checks: How many grid cells may be collision-checked in each of the two passes (the descents' checks come
            on top).
        refine_evals: Cost evaluations per descent; 0 = yield the grid cell as it is.
        seed_frame_mm: The base the user picked (4, 4), or None to search the whole ground at any heading.
        radius_mm: How far from the seed, in plan, a base may stand.
        facing_range: How far from the seed's heading a base may be turned, in radians.
        headings_per_cell: How many headings of one cell may be collision-checked, the cheapest first and the
            others at least `HEADING_GAP` apart; 1 = only the cheapest. Each costs a planner call.
        missed_by: ``frame_mm -> metres | None``, asked once the caller has tried a base: the smallest distance of
            the best IK chain there (negative = overlapping), None when not measured. Within `NEAR_MISS_MM` of
            clear, the next proposals keep only a grid cell away from it instead of `spacing_mm`.
        drive_mm, drive_weight: The room to drive in (`drive_cost`): the robot moved this far forward and backward,
            the cheaper way added to every base's cost; 0 = off. Two planner calls per base costed.
        log: Where the progress lines go.
        trace: Filled with what the search does, as it goes.
    """
    if trace is not None:
        unrecorded = check

        def check(frame):
            clearance = unrecorded(frame)
            trace.checks.append((np.array(frame, dtype=float), clearance is None))
            return clearance

    seed_mm = facing = None
    if seed_frame_mm is not None:
        seed_frame_mm = np.asarray(seed_frame_mm, dtype=float)
        seed_mm, facing = seed_frame_mm[:3, 3], frame_yaw(seed_frame_mm)
    yaw_step = 2.0 * np.pi / int(yaw_steps)

    def drive(frame) -> float:
        """The room to drive in at a base, as a cost (`drive_cost`); 0 when off."""
        if drive_mm <= 0.0 or drive_weight <= 0.0:
            return 0.0
        return drive_cost(frame, check, near_m, drive_weight, drive_mm)

    bounds = dict(seed_mm=seed_mm, radius_mm=radius_mm, facing=facing, facing_range=facing_range)
    descent = dict(step_mm=step_mm, yaw_step=yaw_step, prefer=prefer, near_m=near_m, weight=weight,
                   evals=refine_evals, drive=drive, trace=trace, **bounds)
    # Keep-away discs (x, y, radius in mm): around a colliding cell just its neighbours, which mostly collide too;
    # around a base already tried the full spacing.
    discs = np.zeros((0, 3))     # the full spacing around the bases already tried (the seed, the proposals)
    blocked = np.zeros((0, 3))   # just the neighbours of a cell that collides
    tried = []
    given = 0

    if seed_mm is not None:
        at, up = seed_mm[None, :], seed_frame_mm[None, :3, 2]
        start = _RULED_OUT
        if base_region.feasible_yaws(at, up, limits, [facing])[0, 0]:
            clearance = check(seed_frame_mm)
            if clearance is not None:
                start = float(base_region.extension_cost(at, up, limits, [facing], prefer)[0, 0]
                              + crowding(clearance, near_m, weight) + drive(seed_frame_mm))
        # A seed the IK chain failed at keeps the next proposals the full spacing away. A seed that collides at home
        # (or is out of reach) is just a colliding cell: its neighbours may stand clear, turned or a step aside, and
        # the descent below cannot start from it to find them (B40, B52: working bases 130-190 mm from the placed one).
        if start < _RULED_OUT:
            discs = np.vstack([discs, [seed_mm[0], seed_mm[1], spacing_mm]])
            tried.append((seed_mm[0], seed_mm[1], spacing_mm))
            discs = _after_try(missed_by, seed_frame_mm, discs, tried, 1, step_mm, "the picked base", log)
        else:
            blocked = np.vstack([blocked, [seed_mm[0], seed_mm[1], 1.5 * step_mm]])
        cost, frame = _descend(seed_mm, facing, start, seed_frame_mm, limits, check, snap, **descent)
        moved = float(np.hypot(*(frame[:2, 3] - seed_mm[:2])))
        turned = float(np.degrees(_turned(frame_yaw(frame), facing)))
        if cost >= _RULED_OUT:
            log("base_search: the picked base collides at home or is out of reach, and so is everything a step "
                "away; looking further around it.")
        elif moved < 1.0 and turned < 0.5:
            log(f"base_search: the picked base is already the cheapest around (cost {cost:.3f}); looking further.")
        else:
            given += 1
            log(f"base_search: proposal {given} at ({frame[0, 3]:.0f}, {frame[1, 3]:.0f}, {frame[2, 3]:.0f}) mm, "
                f"cost {cost:.3f} (picked base "
                + ("unusable" if start >= _RULED_OUT else f"{start:.3f}")
                + f"; moved {moved:.0f} mm, turned {turned:.0f} deg from it).")
            discs = np.vstack([discs, [frame[0, 3], frame[1, 3], spacing_mm]])
            tried.append((frame[0, 3], frame[1, 3], spacing_mm))
            if trace is not None:
                trace.proposed.append(frame)
            yield frame
            discs = _after_try(missed_by, frame, discs, tried, 1, step_mm, f"proposal {given}", log)

    points, normals, yaws, costs = ranked_cells(soups, limits, step_mm, yaw_steps, prefer, **bounds)
    if trace is not None:
        trace.cells = (base_region.base_frames(points, normals, yaws) if len(points) else np.zeros((0, 4, 4)), costs)
    if not len(points):
        log("base_search: no ground cell "
            + ("within the search radius of the picked base, facing its way, " if seed_mm is not None else "")
            + "has every flange target within the arms' reach.")
        return
    # Two passes over the cells, cheapest first. 1: each at its cheapest heading only, as the arm cost ranks them.
    # 2, once 1 is used up: the cells that collided there, or were passed over beside one that did, at up to
    # `headings_per_cell` headings. A cell that stands clear only turned is a worse base than one clear at its best
    # heading (the chain fails there more often), so it must not take the place of those in the order, nor keep them
    # out with its spacing.
    collided = np.zeros(len(points), dtype=bool)   # collided at its cheapest heading in pass 1
    clear = np.zeros(len(points), dtype=bool)      # clear at its cheapest heading in pass 1 (proposed, or spaced out)
    passes = [1] + ([int(headings_per_cell)] if int(headings_per_cell) > 1 else [])
    for number, count in enumerate(passes, start=1):
        if number == 2:
            blocked = np.zeros((0, 3))  # the colliding cells' discs were about their cheapest heading only
            log(f"base_search: every cell is used up at its best heading ({given} base(s) proposed); trying the cells "
                f"that collided there turned, up to {count} headings each.")
        checks = 0
        for row in range(len(points)):
            at = points[row]
            if number == 2 and clear[row]:
                continue
            if any(len(d) and (np.hypot(d[:, 0] - at[0], d[:, 1] - at[1]) < d[:, 2]).any() for d in (discs, blocked)):
                continue
            if checks >= max_checks:
                log(f"base_search: stopped after {checks} collision-checked cell(s) in pass {number}, "
                    f"{given} base(s) proposed.")
                break
            checks += 1
            found = _clear_heading(at, normals[row], float(yaws[row]), float(costs[row]), limits, check,
                                   prefer=prefer, yaw_steps=yaw_steps, facing=facing, facing_range=facing_range,
                                   count=count, known_to_collide=bool(collided[row]))
            if found is None:
                collided[row] = collided[row] or number == 1
                blocked = np.vstack([blocked, [at[0], at[1], 1.5 * step_mm]])
                continue
            if number == 1:
                clear[row] = True
            yaw, arm_cost, frame, clearance = found
            start = float(arm_cost + crowding(clearance, near_m, weight) + drive(frame))
            cost, frame = _descend(at, yaw, start, frame, limits, check, snap, avoid=tried, **descent)
            given += 1
            moved = float(np.hypot(*(frame[:2, 3] - at[:2])))
            turned = ("" if yaw == float(yaws[row]) else
                      f", turned {np.degrees(float(_turned(yaw, float(yaws[row])))):.0f} deg from its best heading")
            log(f"base_search: proposal {given} at ({frame[0, 3]:.0f}, {frame[1, 3]:.0f}, {frame[2, 3]:.0f}) mm, "
                f"cost {cost:.3f} (grid cell {start:.3f}, moved {moved:.0f} mm; cell {row + 1} of {len(points)} by "
                f"arm cost{turned}, pass {number}, {checks} checked in it).")
            discs = np.vstack([discs, [at[0], at[1], spacing_mm], [frame[0, 3], frame[1, 3], spacing_mm]])
            tried.append((frame[0, 3], frame[1, 3], spacing_mm))
            if trace is not None:
                trace.proposed.append(frame)
            yield frame
            discs = _after_try(missed_by, frame, discs, tried, 2, step_mm, f"proposal {given}", log)
    log(f"base_search: every reachable ground cell is used up ({given} base(s) proposed).")
