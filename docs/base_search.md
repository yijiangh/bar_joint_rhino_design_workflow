# Base search: math and algorithm

How RSIKKeyframe and RSIKKeyframeAll choose where to try the IK chain when the picked base fails
(`BaseSearch = Optimised`). Code: `scripts/core/base_region.py` (geometry and cost),
`scripts/core/base_search.py` (search), `scripts/core/base_search_viz.py` (debug trace).
Default values are from `scripts/core/config.py` (`IK_BASE_SEARCH_*`).

The search only proposes bases. Every proposal is accepted or rejected by the full IK chain solve
(approach, assembled, retreat), exactly as for the picked base.

## 1. Order of events

1. Solve the IK chain at the **seed** (the picked or placed base). Success ends here; the search never runs.
2. **Descent from the seed** (section 5). If it moves the base, that is proposal 1; solve the chain there.
3. Only now the **ground grid** is computed (section 4): every cell within the search radius, at its cheapest
   allowed heading, sorted by arm cost. Closed form, no planner, a few milliseconds.
4. **Walk the sorted cells**, cheapest first (pass 1). Per cell, one collision check with the arms at home, at its
   cheapest heading:
   - collides: skip it (red circle) and keep the cells within 75 mm out of this pass;
   - free: run a descent from it, propose the result, solve the chain there.
5. If the chain fails again, continue the walk from where it stopped, skipping cells near earlier proposals.
6. **Pass 2**, once pass 1 is used up: walk again over the cells that collided at their cheapest heading, or were
   kept out beside one that did, and check each at up to 10 of its allowed headings (`HEADINGS_PER_CELL`), cheapest
   first and at least 20 degrees apart. The first clear heading starts a descent and a proposal, as in pass 1.
   A robot that collides facing one way often stands clear turned, but such a base is a worse one: the chain fails
   there more often. So these cells come only after every cell that is clear at its best heading, and do not keep
   those out with their spacing.
7. A seed that collides with the arms at home keeps only its neighbours (75 mm) out of pass 1, as any colliding
   cell. A seed where the chain failed keeps the full spacing (200 mm).
8. **Near misses.** After each base the chain was tried at, the search asks how near it came (the best chain's
   smallest distance, from the ranked solve). Within 5 mm of clear (`NEAR_MISS_MM`), the next proposals keep only
   one grid cell (75 mm) away from it instead of 200 mm: a working base is often a turn or a few cm away. B52:
   proposal 1 at 0.8 mm, a base 130 mm from it at 14.8 mm, which the 200 mm spacing kept out of the search.

Nothing is random. The next start is the cheapest unused cell, not a random location.

Limits: 10 proposals (`MAX_PROPOSALS`), 300 grid-cell checks per pass (`MAX_CHECKS`; the descents' own checks
come on top; in pass 2 a cell costs up to 10 checks).

## 2. Geometry of one arm and one target

Per arm, from the URDF (`wrist_reach`, computed once per session):

- **Pivot** $p$: the origin of the arm's first moving joint, in the base frame. Turning that joint does not move
  the pivot.
- **Wrist point**: the point on the last joint's axis nearest the axis of the joint before it (on a UR, where the
  wrist 2 and wrist 3 axes cross, about 99.5 mm behind the flange). A flange target fixes this point in the world,
  because the point is on the last axis and the last joint does not move it. Written $w$ for a given target.
- **Reach** $R$: the largest distance from pivot to wrist point the joints in between allow, found numerically
  (400 random joint sets, the best 8 refined with Powell's method) plus a 20 mm margin. Joint limits are ignored,
  so $R$ is generous (about 0.947 m for these arms).

A base pose is reachable for a target only if $\lVert w - \text{pivot}_\text{world} \rVert \le R$. This is
necessary, not sufficient: joint limits, orientation of the inner joints and collisions can still fail.

## 3. The base pose and the closed-form heading test

A base is a ground point $o$ with the ground's unit normal $n$, and a heading $\psi$. Heading 0 is world X laid
flat on the ground ($a$, "ahead"); $l = n \times a$ is heading 90 degrees.

Write the pivot in the base frame as $p = (p_x, p_y, p_z)$, with $r = \sqrt{p_x^2 + p_y^2}$ and
$\varphi = \operatorname{atan2}(p_y, p_x)$. In the world the pivot sits at

$$
\text{pivot}(\psi) = o + p_z\,n + r\,\big(\cos(\psi+\varphi)\,a + \sin(\psi+\varphi)\,l\big).
$$

Let $d = w - o - p_z n$, with components $x = d\cdot a$, $y = d\cdot l$, $h = d\cdot n$, and
$\rho = \sqrt{x^2+y^2}$, $\beta = \operatorname{atan2}(y, x)$. By the law of cosines

$$
\lVert w - \text{pivot}(\psi) \rVert^2 = h^2 + \rho^2 + r^2 - 2 r \rho \cos(\psi + \varphi - \beta).
$$

So the reach condition at one ground point is

$$
\cos(\psi + \varphi - \beta) \;\ge\; \frac{h^2 + \rho^2 + r^2 - R^2}{2 r \rho},
$$

which is a single arc of headings centred on $\psi = \beta - \varphi$ (or no heading, or all of them).
`feasible_yaws` tests 72 headings (5 degrees apart) against every target and keeps those that pass all.
The intersection of several arcs can be two separate runs; `widest_run` finds the longest one.

## 4. The cost

**Arm extension** (`extension_cost`). Per target, $e = \lVert w - \text{pivot}(\psi)\rVert / R$, from the
formula above. With the preferred extension $e^* = 0.65$:

$$
c(e) = \begin{cases}
\left(\dfrac{e - e^*}{1 - e^*}\right)^2 & e > e^* \\[2ex]
\left(\dfrac{e^* - e}{e^*}\right)^2 & e \le e^*
\end{cases}
\qquad
E = \frac{1}{6}\sum_{\text{2 arms} \times \text{3 keyframes}} c(e).
$$

$c$ is 0 at the preferred extension and 1 both fully stretched and folded onto the pivot.

**Clearance** (`crowding`). With the arms at home, PyBullet's closest distance $\delta$ from the robot to the
scene's standing bodies, measured up to $\delta_0 = 0.3$ m. With weight $k = 0.25$:

$$
C = k \left(1 - \frac{\min(\delta, \delta_0)}{\delta_0}\right)^2 .
$$

**Room to drive in** (`drive_cost`). The robot drives to its base straight, forward or backward. With the arms at
home, it is moved $s = 100$ mm forward and $s$ backward along its heading (`IK_BASE_SEARCH_DRIVE_MM`). Each way costs
as $C$ at the moved pose, with weight $k_d = 0.25$ (`IK_BASE_SEARCH_DRIVE_WEIGHT`), and $k_d$ where the moved robot
collides. One free way is enough, so the cheaper way counts:

$$
D = \min\big(C_{k_d}(\delta_{+s}),\ C_{k_d}(\delta_{-s})\big).
$$

Two planner calls per base costed (the seed, each grid cell a descent starts from, every descent step). It is a
cost, not a rule: a base with no room either way is still proposed when nothing better is found.

**Total**: $J = E + C + D$. A base that cannot be used gets $J = 1000$ (section 5).

**Grid ranking** (`ranked_cells`). Ground points on a 50 mm grid (where grounds overlap in plan, the highest),
within 1000 mm of the seed in plan. Per cell, headings within 90 degrees of the seed's heading and passing the
reach test; the cell's score is $\min_\psi E$ over those, with $C$ left out (no planner here). Cells with no
allowed heading are dropped.

## 5. The descent

Nelder-Mead on three scaled variables $u$ from a start base $(x_0, y_0, \psi_0)$:

$$
x = x_0 + 50\,u_1\ \text{mm},\quad y = y_0 + 50\,u_2\ \text{mm},\quad \psi = \psi_0 + 5^\circ u_3 .
$$

The initial simplex is the start and one step of one grid cell or one heading step along each variable; at most
40 cost evaluations. Derivative-free because $C$ has kinks wherever another pair of bodies becomes the nearest,
and each evaluation costs a planner call.

Each evaluation, in order (the first that applies returns 1000 and stops):

| Rule | Cost of checking | Trace mark |
|---|---|---|
| more than 1000 mm from the seed in plan | none | none |
| within 200 mm of an earlier proposal (not for the seed's descent) | none | none |
| turned more than 90 degrees from the seed's heading | none | none |
| off the ground (the ground point is more than 1 mm away in plan) | snap to ground | none |
| a target out of reach (section 3) | closed form | none |
| collides with the arms at home | one planner call | red circle |
| otherwise: compute $J$ | planner call + clearance | green circle, long arrow |

The descent returns the cheapest base it evaluated. A descent whose start is already the cheapest returns the
start; for the seed's descent nothing is then proposed.

**Home check** (`HomeCheck`). The robot with its arms at the home configuration, on the retreat scene (the new
bar in place and let go). Two checks:

- **Once, at the first base**: the robot's links against each other (compas_fab's CC.1). This does not depend on
  the base. If the home pose collides here, every base is ruled out.
- **Per base**: everything else. The robot against its own tools and against the other robots (CC.2: the core
  mirror holds Alice and Belle as tools of this planner), its tools against the other robots (the mirror's CC.6),
  and the robot and its tools against the scene's bodies: bars, joints, ground (CC.3 to CC.5).

The search uses `HomeCheck` only to rank and propose. Every base the IK then tries, proposed or not, is checked
again with the arms at home where the way home ends (`process_planning.home_check`): the process's R_home joints in
the R_home scene with the core's check, as the execution monitor plans the way home, other robots included.

Until 30 Nov 2026 CC.2 was part of the once-only check. Because CC.2 pairs the robot with the other robots, a placed
base overlapping Alice or Belle then ruled out every base of the search ("the robot collides with itself at home,
whatever the base"): B165, B39, B47 and B48 failed with 0 proposals, although each had a working base nearby.

## 6. Reading the debug trace

`DEBUG_BASE_SEARCH_TRACE = True` draws, for the last search:

- **Short arrows** (only with `DEBUG_BASE_SEARCH_GRID = True`): the ground grid, at each cell's cheapest heading,
  shaded by $E$ (dark = cheap).
- **Long arrows**: every base whose full cost $J$ was computed, shaded on the same scale.
- **Circles**: every collision check. Green = free, red = collides.
- **Lines**: one per descent, from its start through each base that was **cheaper than every base before it** in
  that descent.
- **Big dots**: the proposals (the chain was solved there).

The circles are not one connected walk:

- Each descent is drawn as its own line; descents are not joined to each other or to the seed.
- Within a descent, Nelder-Mead also evaluates bases that turn out worse (reflections, contractions). Those get a
  circle and an arrow but no line.
- A base that collides inside a descent gets a red circle and no line.
- Grid cells checked during the walk that collide are single red circles. They start no descent.
- Bases ruled out by geometry (radius, heading, off ground, reach) get no mark at all.
