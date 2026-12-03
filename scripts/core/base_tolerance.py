"""How far a robot base may miss its spot before the keyframes there stop working, and moving it to where that is more.

tamp's `husky_assembly_tamp.placement.tolerance`, shared with the execution monitor, under the name this repo uses.
"""

from core import config  # noqa: F401  (puts husky_assembly_tamp on sys.path)
from husky_assembly_tamp.placement.tolerance import (  # noqa: F401
    DIRECTIONS, K_MAX, RESOLUTION, SIGMA, Margin, Raised, Tolerance, certify, directions, estimate, moved, raise_margin,
    words)
