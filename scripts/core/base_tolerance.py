"""How far a robot base may miss its spot before the keyframes there stop working: the base's tolerance.

The drive puts the base down with an error of about `SIGMA` (forward, sideways in mm, turn in radians). The
tolerance is the largest k such that every base within k sigmas of the planned one passes the caller's check
(``frame_mm -> bool``, e.g. the IK chain with the held bar, and the collision check).

The search looks along the six pure directions (forward, back, left, right, turning either way: the drive's most
likely single errors) and `DIRECTIONS` more spread over the sphere, in (forward / sigma, sideways / sigma,
turn / sigma), each from the planned base outward. The answer is only the smallest radius over all directions, so
a direction is first checked once, at the smallest radius found so far: when it passes there it cannot make the
answer smaller and costs one check. Only a direction that fails there is bisected, about 5 checks each. A base costs about 40 to 80 checks,
instead of a bisection in every direction (about 200).

Rhino-free (numpy only).

- ! Like any search along rays, it assumes the passing bases form no pockets between two directions and that along
  one direction the bases pass up to some radius and then fail. Between the spread directions (gaps up to about
  25 deg) a flat limit can be overstated by about 10 %.
"""

from __future__ import annotations

from typing import Callable, List, NamedTuple, Sequence

import numpy as np

#: The drive's placement error, one sigma: forward mm, sideways mm, turn in radians.
SIGMA = (10.0, 10.0, np.radians(1.5))
#: How many directions to look along besides the six pure ones.
DIRECTIONS = 32
#: Beyond this many sigmas the tolerance is not looked for: such a base is safe enough.
K_MAX = 3.0
#: The bisection stops when the radius is known to this many sigmas.
RESOLUTION = 0.1


class Tolerance(NamedTuple):
    """The result of `certify`.

    Attributes:
        k: The tolerance in sigmas: every base checked within it passed. `k_max` when nothing failed up to it; 0 when
            the planned base itself fails.
        failing (np.ndarray | None): A failing base frame (4, 4) just outside `k`, None when nothing failed.
        checks (int): How many bases were checked.
    """

    k: float
    failing: object
    checks: int


def directions(count: int = DIRECTIONS) -> np.ndarray:
    """The six pure directions first, then `count` spread evenly over the sphere (a Fibonacci lattice):
    (6 + count, 3) unit vectors of (forward, sideways, turn)."""
    i = np.arange(count) + 0.5
    z = 1.0 - 2.0 * i / count
    ring = np.sqrt(1.0 - z * z)
    angle = np.pi * (3.0 - np.sqrt(5.0)) * i
    spread = np.column_stack([ring * np.cos(angle), ring * np.sin(angle), z])
    return np.vstack([np.eye(3), -np.eye(3), spread])


def moved(frame_mm, forward_mm: float, sideways_mm: float, turn: float) -> np.ndarray:
    """The base frame moved in its own plane (along its x and y axes) and turned about its own z axis."""
    frame = np.asarray(frame_mm, dtype=float)
    c, s = np.cos(turn), np.sin(turn)
    local = np.array([[c, -s, 0.0, forward_mm], [s, c, 0.0, sideways_mm], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    return frame @ local


def certify(frame_mm, check_many: Callable[[List[np.ndarray]], Sequence[bool]], *, sigma=SIGMA, count: int = DIRECTIONS,
            k_max: float = K_MAX, resolution: float = RESOLUTION) -> Tolerance:
    """The tolerance of a base: the largest k (up to `k_max`) at which every direction still passes.

    The planned base and every direction at `k_max` first; then the radius is bisected over the directions that failed,
    all at the same size at once. A direction that passes at a size has its own radius beyond it, so only the ones that
    fail there can hold the smallest radius and stay in. Taking the bases of one size together lets the check measure
    them pose by pose (`base_nudge.ChainProbe.many`: one scene sync per pose, not per base).

    Args:
        frame_mm: The planned base frame (4, 4), translation in mm.
        check_many: base frames (mm) -> for each, True where the keyframes work at this base.
        sigma: One sigma of the drive's error (forward mm, sideways mm, turn radians).
        count: How many directions to look along.
        k_max: Look no further than this many sigmas.
        resolution: Bisect until the radius is known to this many sigmas.
    """
    frame = np.asarray(frame_mm, dtype=float)
    scale = np.asarray(sigma, dtype=float)

    def at(direction, k) -> np.ndarray:
        return moved(frame, *(k * direction * scale))

    looked = list(directions(count))
    planned, *passed = check_many([frame] + [at(direction, k_max) for direction in looked])
    checks = 1 + len(looked)
    if not planned:
        return Tolerance(0.0, frame, checks)
    looked = [direction for direction, ok in zip(looked, passed) if not ok]
    if not looked:
        return Tolerance(float(k_max), None, checks)
    low, high, failing = 0.0, float(k_max), at(looked[0], k_max)
    while high - low > resolution:
        middle = 0.5 * (low + high)
        passed = check_many([at(direction, middle) for direction in looked])
        checks += len(looked)
        failed = [direction for direction, ok in zip(looked, passed) if not ok]
        if failed:
            high, looked, failing = middle, failed, at(failed[0], middle)
        else:
            low = middle
    return Tolerance(low, failing, checks)


def words(k: float, sigma=SIGMA, k_max: float = K_MAX) -> str:
    """A tolerance in sigmas and in the drive's own terms, e.g. "2.0 sigma (20 mm, or 3.0 deg turning in place)".

    Args:
        k: The tolerance in sigmas (`Tolerance.k`).
        sigma: One sigma (forward mm, sideways mm, turn radians).
        k_max: The cap the search used: at it, "at least".
    """
    forward, sideways, turn = (float(value) for value in sigma)
    along = (f"{k * forward:.0f} mm" if forward == sideways
             else f"{k * forward:.0f} mm forward, {k * sideways:.0f} mm sideways")
    head = f"at least {k:.1f} sigma" if k >= k_max else f"{k:.1f} sigma"
    return f"{head} ({along}, or {np.degrees(k * turn):.1f} deg turning in place)"
