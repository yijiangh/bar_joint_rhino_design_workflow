"""Propose robot bases for a bar's keyframe chain by optimising a cost, instead of sampling them at random.

The cost of a base (ground point and heading) is `base_region.extension_cost` -- how far the arms are from a partly
extended pose over all flange targets -- plus a penalty where the robot, arms at home, stands near the scene. A base
where it collides there is ruled out: the robot returns to home at this same base after the retreat.

`proposals` yields bases around the base the user picked (the seed), which carries what the cost does not know: the
side of the bar to stand on, and the heading the left / right tools were assigned from. So the search stays within a
radius of the seed and within an angle of its heading. One loop:

1. Pick a start: the seed first, then the cheapest ground cell not near a base that failed. A cell's arm cost is closed
   form; it must stand clear with the arms at home and have a straight way out (`drives_out`).
2. Descend from it: a short derivative-free descent on (x, y, heading) of the full cost, and yield the result.
3. The caller tries the arms there. Asked again, they failed: remember that base, and go to 1.

The cells are walked twice, first each at its cheapest heading, then turned: a robot that collides facing one way often
stands clear turned, but such a base is worse, so it comes after the others.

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
#: What a base with no straight way out costs on top: more than any usable base, less than _RULED_OUT.
NO_WAY_OUT = 10.0
#: Bases are compared in (x, y, heading): "near" a failed base is near in plan and turned less than this from it. Turned
#: further, the arms work from another side.
SIMILAR = np.radians(45.0)
#: A cell that collides is not asked again for its neighbours (1.5 cells) at headings this near to it.
SIMILAR_COLLIDING = np.radians(10.0)
#: The way out while searching: one check this far backward (and forward, if that hits), in mm. The robot's body is
#: longer than this, so what stands in between is touched by its start or its end; only the stowed arms can pass
#: something (12 of 320 ways called free, around five bars). A base is checked every DRIVE_STEP_MM before it is proposed.
DRIVE_LOOK_MM = 500.0
DRIVE_STEP_MM = 100.0
#: The other headings a cell is collision-checked at, when its cheapest collides, are at least this far apart.
HEADING_GAP = np.radians(20.0)


class BestBase:
    """Which of the bases that work is taken, and when the search may stop: the first that holds enough, or the best after
    a few more.

    Attributes:
        best: (index, sigmas, what was given with it) of the best base so far; None when none works.
        count: How many bases worked.
        more: How many bases are tried after the first that works but holds too little.
    """

    def __init__(self, enough: float, more: int):
        self._enough, self.more = float(enough), int(more)
        self._first = None
        self.best, self.count = None, 0

    def add(self, index: int, sigmas: Optional[float], found) -> bool:
        """A base that works, with its certified margin (None: not measured). True when the search may stop.

        One that was not measured is taken only when no other worked: then there is nothing to compare, and the search
        stops as it does without a certification.
        """
        self.count += 1
        if sigmas is None and self.best is not None:
            return False
        if self.best is None or sigmas > self.best[1]:
            self.best = (index, sigmas, found)
        self._first = index if self._first is None else self._first
        return sigmas is None or sigmas >= self._enough

    def given_up(self, index: int) -> bool:
        """Is the base at `index` one too many after the first that worked?"""
        return self._first is not None and index > self._first + self.more


class HomeCheck:
    """The robot at a base with its arms at home: does it collide with the scene, and how near is it?

    Uses the planner's own check on the retreat scene (the new bar in place and let go), so it sees what the IK
    solve will see. The scene is written to PyBullet once; per base only the robot and its tools are moved there. When
    something else has used the planning world since (an IK solve between two proposals), it is written again.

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
            self._state = movements["M4"].start_state.copy()
            self._state.robot_configuration = home.copy()
            self._written = None  # compas_fab's state object while the world is as `_stand_at` wrote it
            self._carried = []  # (PyBullet body, its pose in the robot's base) of the tools, the arms at home
            self._link_names = {index: name for name, index in planner.client.robot_link_puids.items()}

    def __call__(self, frame_mm) -> Optional[float]:
        """None where the robot collides; else its clearance in metres, capped at `near_m` (NaN when not measured).

        Args:
            frame_mm: The base frame (4, 4), translation in mm.
        """
        from compas_fab.backends import CollisionCheckError, PyBulletPlanner  # noqa: PLC0415  (heavy, only needed here)

        if not self.available:
            return float("nan")
        self.calls += 1
        quiet = {"full_report": False, "verbose": False, "_skip_set_robot_cell_state": True}
        self._stand_at(frame_mm)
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

    def _stand_at(self, frame_mm) -> None:
        """Put the robot, arms at home, and its tools at a base in PyBullet; write the whole scene first if needed."""
        import pybullet  # noqa: PLC0415  (only needed here)
        from husky_assembly_tamp.keyframe.dual_arm_ik import apply_base_frame_mm  # noqa: PLC0415
        from core import process_planning  # noqa: PLC0415

        client = self._planner.client
        world = {"physicsClientId": client.client_id}
        if self._written is None or client.robot_cell_state is not self._written:
            apply_base_frame_mm(self._state, frame_mm)
            self._planner.set_robot_cell_state(self._state)
            self._written = client.robot_cell_state
            # * The arms stay at home, so what they hold keeps its place in the robot's base.
            held = [client.tools_puids[name] for name, tool in self._state.tool_states.items()
                    if tool.attached_to_group is not None and not tool.is_hidden]
            held += [part for name, body in self._state.rigid_body_states.items()
                     if (body.attached_to_tool or body.attached_to_link) and not body.is_hidden
                     for part in client.rigid_bodies_puids.get(name, ())]
            to_base = pybullet.invertTransform(*pybullet.getBasePositionAndOrientation(client.robot_puid, **world))
            self._carried = [(part, pybullet.multiplyTransforms(
                *to_base, *pybullet.getBasePositionAndOrientation(part, **world))) for part in held]
        home = self._state.robot_configuration
        for name, value in zip(home.joint_names, home.joint_values):
            if name in client.robot_joint_puids:
                pybullet.resetJointState(client.robot_puid, client.robot_joint_puids[name], float(value), **world)
        process_planning.set_base(client, frame_mm)
        base = pybullet.getBasePositionAndOrientation(client.robot_puid, **world)
        for part, offset in self._carried:
            pybullet.resetBasePositionAndOrientation(part, *pybullet.multiplyTransforms(*base, *offset), **world)

    def free(self, frame_mm) -> bool:
        """Does the robot stand clear at a base? `__call__` without measuring how clear."""
        near, self._near = self._near, 0.0
        try:
            return self(frame_mm) is not None
        finally:
            self._near = near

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


def _moved(frame_mm, distance_mm: float):
    """A base moved along its own heading, forward (+) or backward (-)."""
    moved = np.array(frame_mm, dtype=float)
    moved[:3, 3] += distance_mm * moved[:3, 0]
    return moved


def looks_out(frame_mm, free: Callable, drive_mm: float) -> bool:
    """Has a base probably a way out? One check `DRIVE_LOOK_MM` away, backward first (the robot faces the bar)."""
    look = min(DRIVE_LOOK_MM, drive_mm)
    return drive_mm <= 0.0 or free(_moved(frame_mm, -look)) or free(_moved(frame_mm, look))


def drives_out(frame_mm, free: Callable, drive_mm: float) -> bool:
    """The requirement: can the robot, arms at home, drive `drive_mm` straight backward or forward without a hit?

    Checked every `DRIVE_STEP_MM`. One side is enough: it drives in and back out the same way. 0 = not asked.
    """
    distances = np.linspace(0.0, drive_mm, max(1, int(np.ceil(drive_mm / DRIVE_STEP_MM))) + 1)[1:]
    return drive_mm <= 0.0 or any(all(free(_moved(frame_mm, sign * d)) for d in distances) for sign in (-1.0, 1.0))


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


class _Regions:
    """Keep-out regions in (x, y, heading): rows of (x, y, radius in mm, heading, angle of headings either side)."""

    def __init__(self):
        self.rows = np.zeros((0, 5))

    def add(self, x: float, y: float, radius: float, yaw: float, angle: float) -> None:
        self.rows = np.vstack([self.rows, [x, y, radius, yaw, angle]])

    def holds(self, x: float, y: float, yaw: float) -> bool:
        """Is a base inside one of the regions, in plan and in heading?"""
        r = self.rows
        return bool(((np.hypot(r[:, 0] - x, r[:, 1] - y) < r[:, 2]) & (_turned(r[:, 3], yaw) < r[:, 4])).any())


def _descend(point_mm, yaw: float, start_cost: float, start_frame, limits, check: Callable, snap: Callable, *,
             step_mm: float, yaw_step: float, prefer: float, near_m: float, weight: float, evals: int,
             seed_mm=None, radius_mm: float = 0.0, facing: Optional[float] = None, facing_range: float = np.pi,
             avoid: Optional[_Regions] = None, drive: Optional[Callable] = None, trace: Optional[Trace] = None):
    """Nelder-Mead on (x, y, heading) from one usable base; returns the cheapest (cost, frame) it saw.

    `drive`: ``frame_mm -> cost`` of the way out, added to every base's cost; None = none.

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
        # Descents from different starts run into the same low point: not onto a base that failed.
        if avoid is not None and avoid.holds(asked[0], asked[1], yaw + u[2] * yaw_step):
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
                   yaw_steps: int, facing: Optional[float], facing_range: float, count: int):
    """The cheapest heading of one ground cell where the robot does not collide: (yaw, arm cost, frame, clearance).

    The cell's cheapest heading first; if it collides, up to ``count - 1`` more of its allowed headings, cheapest
    first, each at least `HEADING_GAP` from every heading checked. None when all of them collide.
    """
    def checked(heading):
        frame = base_region.base_frames(at[None, :], normal[None, :], [heading])[0]
        return frame, check(frame)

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


def search_settings() -> dict:
    """`proposals`' settings from `config.IK_BASE_SEARCH_*`, the same for Cindy and the support robots."""
    from core import config  # noqa: PLC0415 -- read at each search: the commands reload it

    return dict(
        step_mm=float(config.IK_BASE_SEARCH_STEP_MM), yaw_steps=int(config.IK_BASE_SEARCH_YAW_STEPS),
        prefer=float(config.IK_BASE_SEARCH_PREFERRED_EXTENSION),
        near_m=float(config.IK_BASE_SEARCH_CLEARANCE_MM) / 1000.0,
        weight=float(config.IK_BASE_SEARCH_CLEARANCE_WEIGHT), spacing_mm=float(config.IK_BASE_SEARCH_SPACING_MM),
        close_mm=float(config.IK_BASE_SEARCH_CLOSE_MM), max_checks=int(config.IK_BASE_SEARCH_MAX_CHECKS),
        refine_evals=int(config.IK_BASE_SEARCH_REFINE_EVALS), radius_mm=float(config.IK_BASE_SAMPLE_RADIUS),
        facing_range=float(np.radians(config.IK_BASE_SEARCH_FACING_DEG)),
        headings_per_cell=int(config.IK_BASE_SEARCH_HEADINGS_PER_CELL), drive_mm=float(config.IK_BASE_SEARCH_DRIVE_MM))


def proposals(soups, limits: Sequence[base_region.Constraint], check: Callable, snap: Callable, *,
              step_mm: float, yaw_steps: int, prefer: float, near_m: float, weight: float, spacing_mm: float,
              max_checks: int, refine_evals: int, seed_frame_mm=None, radius_mm: float = 0.0,
              facing_range: float = np.pi, headings_per_cell: int = 1, drive_mm: float = 0.0,
              close_mm: float = 0.0, free: Optional[Callable] = None, log=print,
              trace: Optional[Trace] = None) -> Iterator[np.ndarray]:
    """Yield base frames (4, 4, translation in mm) for the caller to try the arms at: the loop of the module docstring.

    Asking for the next one says that the arms failed at the last.

    Args:
        soups: The ground as triangle soups, each (vertices (V, 3) in mm, triangles (T, 3) of vertex rows).
        limits: The flange targets as `base_region.constraints`.
        check: `HomeCheck`, or any ``frame_mm -> None | clearance in metres``.
        snap: ``point_mm -> (closest ground point in mm, unit normal)``, or (None, None) off the ground.
        step_mm, yaw_steps: The grid of ground cells and headings the search starts from.
        prefer: The arm extension that costs nothing (see `base_region.extension_cost`).
        near_m, weight: The clearance penalty (see `crowding`).
        spacing_mm: Starts and descents stay at least this far from every failed base that faces a similar way
            (`SIMILAR`).
        close_mm: When the cells are used up, they are walked once more at this distance from the bases tried, instead of
            `spacing_mm`; 0 = no such walk.
        max_checks: How many grid cells may be collision-checked in each of the walks (the descents' checks come
            on top).
        refine_evals: Cost evaluations per descent; 0 = yield the start as it is.
        seed_frame_mm: The base the user picked (4, 4), the first start, or None to search the whole ground at any
            heading.
        radius_mm: How far from the seed, in plan, a base may stand.
        facing_range: How far from the seed's heading a base may be turned, in radians.
        headings_per_cell: How many headings of one cell the second walk may check, the cheapest first and the others at
            least `HEADING_GAP` apart; 1 = no second walk.
        drive_mm: The way out: only bases the robot can leave straight, backward or forward, for this far are proposed
            (`drives_out`); starts and descents keep to those that look so (`looks_out`). 0 = off.
        free: ``frame_mm -> bool``, `check` without the clearance, for the way out; None: asks `check`.
        log: Where the progress lines go.
        trace: Filled with what the search does, as it goes.
    """
    if free is None:
        measured = check

        def free(frame):
            return measured(frame) is not None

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
    failed = _Regions()     # the bases the arms failed at
    colliding = _Regions()  # the cells that collide or have no way out, so that their neighbours are not asked too
    calls = given = 0

    def drive(frame) -> float:
        """What a base costs for its way out."""
        return 0.0 if looks_out(frame, free, drive_mm) else NO_WAY_OUT

    def stands(frame) -> Optional[float]:
        """`check` for a cell: None for one near a failed base, one that collides and one with no way out."""
        nonlocal calls
        x, y, yaw = float(frame[0, 3]), float(frame[1, 3]), frame_yaw(frame)
        if failed.holds(x, y, yaw) or colliding.holds(x, y, yaw):
            return None
        calls += 1
        clearance = check(frame)
        if clearance is None or not looks_out(frame, free, drive_mm):
            colliding.add(x, y, 1.5 * step_mm, yaw, SIMILAR_COLLIDING)
            return None
        return clearance

    bounds = dict(seed_mm=seed_mm, radius_mm=radius_mm, facing=facing, facing_range=facing_range)

    spacing = float(spacing_mm)

    def fail(frame) -> None:
        failed.add(frame[0, 3], frame[1, 3], spacing, frame_yaw(frame), SIMILAR)

    def base_from(at, yaw, start, frame, where) -> Optional[np.ndarray]:
        """Descend from a start; the base to propose, or None when nothing usable was found from it."""
        nonlocal given
        cost, found = _descend(at, yaw, start, frame, limits, check, snap, step_mm=step_mm,
                               yaw_step=2.0 * np.pi / int(yaw_steps), prefer=prefer, near_m=near_m, weight=weight,
                               evals=refine_evals, avoid=failed, drive=drive, trace=trace, **bounds)
        if cost >= NO_WAY_OUT:
            log(f"base_search: {where}: it collides at home, is out of reach or has no straight way out, and so does "
                "everything a step away.")
            return None
        if not drives_out(found, free, drive_mm):
            log(f"base_search: {where}: no straight way out of ({found[0, 3]:.0f}, {found[1, 3]:.0f}) mm, the base it "
                "leads to.")
            fail(found)
            return None
        given += 1
        log(f"base_search: proposal {given} at ({found[0, 3]:.0f}, {found[1, 3]:.0f}, {found[2, 3]:.0f}) mm, heading "
            f"{np.degrees(frame_yaw(found)):.0f} deg, cost {cost:.3f}; from {where} "
            + ("(unusable" if start >= NO_WAY_OUT else f"(cost {start:.3f}")
            + f"), moved {float(np.hypot(*(found[:2, 3] - at[:2]))):.0f} mm, turned "
            f"{np.degrees(float(_turned(frame_yaw(found), yaw))):.0f} deg.")
        if trace is not None:
            trace.proposed.append(found)
        return found

    if seed_mm is not None:
        at, up = seed_mm[None, :], seed_frame_mm[None, :3, 2]
        start = _RULED_OUT
        if base_region.feasible_yaws(at, up, limits, [facing])[0, 0]:
            clearance = check(seed_frame_mm)
            if clearance is not None:
                start = float(base_region.extension_cost(at, up, limits, [facing], prefer)[0, 0]
                              + crowding(clearance, near_m, weight) + drive(seed_frame_mm))
        frame = base_from(seed_mm, facing, start, seed_frame_mm, "the picked base")
        if frame is not None:
            yield frame
            fail(frame)

    points, normals, yaws, costs = ranked_cells(soups, limits, step_mm, yaw_steps, prefer, **bounds)
    if trace is not None:
        trace.cells = (base_region.base_frames(points, normals, yaws) if len(points) else np.zeros((0, 4, 4)), costs)
    if not len(points):
        log("base_search: no ground cell "
            + ("within the search radius of the picked base, facing its way, " if seed_mm is not None else "")
            + "has every flange target within the arms' reach.")
        return
    # The cells, cheapest first: each at its cheapest heading, then turned. In a corridor one base's spacing can cover every
    # place there is, so last once more, closer to the bases tried (B40: a good base stood 84 mm from one without a way out).
    turned = max(1, int(headings_per_cell))
    walks = [(1, spacing)] + ([(turned, spacing)] if turned > 1 else [])
    if 0.0 < float(close_mm) < spacing:
        walks.append((turned, float(close_mm)))
    for count, spacing in walks:
        failed.rows[:, 2] = spacing
        checks = 0
        for row in range(len(points)):
            if checks >= max_checks:
                log(f"base_search: stopped after {checks} collision-checked cell(s).")
                break
            before = calls
            found = _clear_heading(points[row], normals[row], float(yaws[row]), float(costs[row]), limits, stands,
                                   prefer=prefer, yaw_steps=yaw_steps, facing=facing, facing_range=facing_range,
                                   count=count)
            checks += calls > before
            if found is None:
                continue
            yaw, arm_cost, frame, clearance = found
            frame = base_from(points[row], yaw, float(arm_cost + crowding(clearance, near_m, weight)), frame,
                              f"cell {row + 1} of {len(points)}" + (", turned" if yaw != float(yaws[row]) else ""))
            if frame is not None:
                yield frame
                fail(frame)
    log(f"base_search: every reachable ground cell is used up ({given} base(s) proposed).")
