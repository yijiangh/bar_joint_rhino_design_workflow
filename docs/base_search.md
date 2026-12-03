# Base search: math and algorithm

How RSIKKeyframe and RSIKKeyframeAll choose where to try the IK chain around the picked base
(`BaseSearch = Optimised`, the default). Code: `scripts/core/base_region.py` (geometry and cost),
`scripts/core/base_search.py` (search), `scripts/core/base_search_viz.py` (debug trace).
Default values are from `scripts/core/config.py` (`IK_BASE_SEARCH_*`).

The search only proposes bases. Every proposal is accepted or rejected by the full IK chain solve
(approach, assembled, retreat), exactly as for the picked base.

## 1. Order of events

1. **Pick a start.** The picked or placed base (the **seed**) first. Then the cheapest cell of the ground grid
   (section 4), at its cheapest heading, that stands clear with the arms at home, has a straight way out, and is not
   near a base that failed.
2. **Descend** from it (section 5) in the simplified cost: arm extension, clearance, way out.
3. **Try the arms** at the base it ends at: every IK branch, the one with the most clearance.
4. **Move the base** (`docs/note.md` §37). For the best branch, up to 30 mm of overlap (`BASE_NUDGE_FROM_OVERLAP_M`), it
   moves out of the overlap and on to where the drive may miss it by more. Not clear after 3 tries
   (`BASE_NUDGE_CLEAR_WITHIN`): the base has failed.
5. **Certify it**: how far the drive may really miss it (`core.base_tolerance.certify`). 2 sigma or more: done.
   Less: the base works, but is only remembered. After 5 more bases (`IK_BASE_SEARCH_WEAK_TRIES`) the best one is taken.
6. **It failed or is weak: remember this base** and go to 1.

The arms are tried at descended bases only, not at the seed as it is. A user who wants their own base takes
`BaseSearch = Single`: that base is checked and not moved.

**Near a failed base** means within 200 mm of it (`SPACING_MM`) and turned less than 45 degrees from it: bases are
points in $(x, y, \psi)$, and turned further a base is another one for the arms. Starts and descents both keep off it,
or every start nearby would slide to the same low point: the cost does not know why the arms failed. Where a descent
started is not kept out, because the arms were never tried there. Closer than 200 mm the search circles one bad spot:
seven hard bars (B35, B39, B40, B44, B50, B52, B169) took 44 tries at 50 mm, 24 at 100 and 20 at 200, and B52 failed at
50 and 100.

When the cells are used up at their cheapest heading, they are walked once more at up to 10 of their allowed headings
(`HEADINGS_PER_CELL`), cheapest first and at least 20 degrees apart. Cells that collide keep their neighbours (75 mm,
10 degrees) from being asked too; that only saves checks.

When they are used up then too, and no base is good enough yet, they are walked a last time, now only 50 mm from the bases
tried (`IK_BASE_SEARCH_CLOSE_MM`). In a corridor 200 mm can cover every place there is: B40 took a base with 1.1 sigma,
because the good one stood 84 mm from a base without a way out. Bars solved before that point are not affected.

Nothing is random. Limits: 20 bases tried (`MAX_PROPOSALS`), 300 cells checked per walk (`MAX_CHECKS`; the descents'
own checks come on top).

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

**The way out.** The robot drives in straight, backward or forward, and back out the same way. One free side is
enough.

- **The requirement** (`drives_out`), once per base before it is proposed, and again by the solve: with the arms at
  home it is checked every 100 mm along its heading up to 1000 mm (`IK_BASE_SEARCH_DRIVE_MM`; 0 = off), backward, then
  forward. No base is moved to one without it by the solve. With `BaseSearch = Single` and in
  ResolveCollision, where the user decides, it is only a warning.
- **While searching** (`looks_out`), for every start and every step of a descent: one check 500 mm backward, and one
  forward if that hits. Neither free costs $D = 10$, more than any usable base, so a descent does not leave the bases
  with a way out. The robot's body is longer than 500 mm, so what stands in between is touched by its start or its end;
  only the stowed arms can pass something (12 of 320 ways called free, around five bars).

The check runs in the scene after the bar is placed (the way out), not in the one she arrives in. 1000 mm, not 500: of
308 ways free for 500 mm, 59 were blocked before 1000.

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
| within 200 mm (last walk: 50 mm) of a failed base and turned less than 45 degrees from it | none | none |
| turned more than 90 degrees from the seed's heading | none | none |
| off the ground (the ground point is more than 1 mm away in plan) | snap to ground | none |
| a target out of reach (section 3) | closed form | none |
| collides with the arms at home | one planner call | red circle |
| otherwise: compute $J$ | planner call + clearance | green circle, long arrow |

The descent returns the cheapest base it evaluated. A descent whose start is already the cheapest returns the
start, the seed included: it is then proposed as it is.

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

## 6. The support robots (Alice, Belle)

A hold's base is found by the same search (`core/support_base.py`, for RSIKKeyframe's support flow and RSIKKeyframeAll's
support pass), with these differences:

- **One arm, two targets**: the flange at the grasp and at the approach, so $E$ is the mean of two terms.
- **Arm at home**: the SRDF's stow pose (`SUPPORT_STOW_CONF_6`). The process has no home for these robots.
- **The scene while searching** is the moment the gripper closes: Cindy still holds the bar at its assembled pose.
- **The way out** is also asked where the robot leaves the hold, with what was built meanwhile in place.
- **The arm poses at a base** come from the code Cindy's do (tamp's `placement`, `support_base._solve_ranked`), with
  one arm and two poses, the grasp and its approach:
  1. ssik's IK branches of the grasp (up to 8), each going on at the approach with the branch nearest it: a chain;
  2. both poses of every chain measured with the core's distance check;
  3. the chain with the largest smallest distance first, followed by Newton's method from ssik's joints onto the two
     targets. It must stay on its branch and keep every pair the base can change 1 mm apart
     (`BASE_NUDGE_CLEARANCE_M`, Cindy's rule);
  4. kept when the approach is on the grasp's branch, compas_fab's full collision check passes on both poses, and
     the hold is clear where it is let go and at every pose Cindy has while it lasts
     (`process_planning.hold_collisions`; Cindy's later bars are usually solved before the hold moves). Else the next
     chain, up to 6.
- **Chains more than 10 mm clear are equals** (`support_base.RANKING_BAND_M`; Cindy's band is 68 mm). Among equals the
  one nearest the hold's saved arm pose goes first, so a hold that still works keeps its pose; with none saved, the
  one nearest the stow pose. A UR's base and upper arm are 15.2 to 15.4 mm apart at every pose, so with a wider band
  that pair would be the smallest distance of every clear chain and tenths of a millimetre would pick the branch.
- **Approach and grasp on one IK branch**: no straight move joins two branches, so a chain where a joint differs by
  more than `BASE_NUDGE_MAX_BRANCH_DEG` (45°, whole turns left out) between the two poses is passed over. It happens:
  the chain goes on with the branch nearest by plain joint distance, and ssik may give the grasp's branch on another
  whole turn at the approach (4 of the 24 chains of the six holds in `261120_tolerance_autosolve`).
- **No move of the base for a chain and no margin** here: the first base with a chain that works is taken.
- **Where that code cannot run** the two poses come from compas_fab's gradient IK, the first collision-free one, the
  approach solved from the grasp's pose: with collisions off, with tamp's IK backend not ssik, and when the ssik solver
  does not fit the robot's URDF (its first answer leaves the flange more than 0.1 mm off the grasp; one line says so).
  That IK starts again from a random pose when its first try fails and may land on another branch (B39 in
  `261120_tolerance_autosolve`: the elbow flipped, the pan 120° away); such a base does not count either.

**The grasp can be the problem.** It fixes where the gripper is. When the first base fails, the gripper is checked on its
own: at the grasp and at the approach in the scene the hold is solved in (the overlaps no base changes, the chain
table's `fixed`), then while the hold lasts (`hold_grasp_collisions`, at the joints of any chain). If it hits something,
the search ends and says so, because no base can help. In
export_autosolve_2 Alice's gripper on B47 is 8 mm inside Cindy's right wrist 1.

The picked or saved base is always tried first, as it is, and kept when it works. A missing way out is only printed for
it. The search starts when it fails. With `BaseSearch = Single` nothing else is tried.

## 7. Reading the debug trace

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
