# Rhino Toolbar Entrypoints

This is the canonical Rhino entrypoint reference for this repository.

## Toolbar source

- Toolbar file: `scaffolding_toolbar.rui`
- Rhino Search Path to add: `<repo>/scripts`

## Canonical entrypoint table

Rows follow the toolbar: per tab, buttons by name (a right-click companion sits under its
button). The toolbar keeps that order through `scripts/sort_toolbar_buttons.py`; run it with
Rhino closed after adding a button (see `docs/note.md` §8).

| Toolbar | Button | Script | Primary use | Typical users |
|---|---|---|---|---|
| RSDesign | RSAssignAndShowWalkableGround | `rs_assign_and_show_walkable_ground.py` | Pick a bar; view its assigned WalkableGround(s) + the default mobile-base placement (half-transparent ghost robot), then optionally overwrite the assignment by selecting brep(s) — loops back to re-show. Auto-assigns nearest if none. Auto-assign also runs on entry to the IK, preview and export commands; use this to inspect/correct a specific bar. | Planning/export users |
| RSDesign | RSBarBrace | `rs_bar_brace.py` | Solve and pick brace-bar candidates between two bars | Workshop participants |
| RSDesign | RSBarEdit | `rs_bar_edit.py` | **BarLength**: color bars by length and resize the selected bars about their midpoints. **FakeBar**: mark staging bars | Workshop participants |
| RSDesign | RSBarSelect | `rs_bar_select.py` | **SelectByName**: type a bar id (e.g. `B4`) to select + zoom to that bar; comma-separated ids select several. **SelectByLength**: bars are colored and tagged by length; type a length to select that group, then optionally its **BearingJoints** or **PairedJoints**. The model is never edited. | Workshop participants |
| RSDesign | RSBarSnap | `rs_bar_snap.py` | Snap a new bar to contact distance from an existing bar | Workshop participants |
| RSDesign | RSBarSubfloor | `rs_bar_subfloor.py` | Add a subfloor bar between two existing bars, with independent left/right joint pairs | Workshop participants |
| RSDesign | ~~RSClearIKKeyframe~~ | `rs_clear_ik_keyframe.py` | **No button of its own any more — RSIKMaintenance › ClearOneBar / ClearAllBars runs it; still typeable**, as is **RSClearIKKeyframeAll** (`rs_clear_ik_keyframe_all.py`). Pick ONE bar (or take EVERY bar), then choose what to erase via three toggles — Keyframe (M1-M3 IK config + legacy blob), BasePosition (mobile base), Support (the support robot's hold) — all default Erase. M4 home is a constant, left untouched. No PyBullet needed. | Planning/export users |
| RSDesign | RSCreateBar | `rs_create_bar.py` | Register selected curves as bars and create tube previews | Workshop participants |
| RSDesign | RSExportProcess | `rs_export_process.py` | Left-click: write the document as a schema 2 process folder through `scaffolding_assembly_core` (asks for the bars to export, Enter or All = every bar, or a From..Until range, then the process folder itself: pick one or make one with New folder), then print the file checks (A) and plan checks (B). Right-click, **RSCheckProcess** (`rs_check_process.py`): read an existing process folder and print A and B. See `docs/schema2_integration.md`. | Planning/export users |
| RSDesign | RSIKKeyframe | `rs_ik_keyframe.py` | The one IK keyframe button: assembly flow (dual-arm approach/assembled/retreat) by default; re-clicking a solved bar that needs holding runs the SUPPORT flow (gripper grasp pick, support robot base pick, held+approach IK, release validation) | Advanced IK users |
| RSDesign | RSIKMaintenance | `rs_ik_maintenance.py` | Asks **CheckIK** (default) / **ClearOneBar** / **ClearAllBars**. CheckIK reads the document as a process and replays every saved assembly + support keyframe against it (arms still reach the tools, no collision at any of the bar's poses on the robots' planning worlds, base on the ground, grasp on the bar), paints the bars that need recalculation amber, selects them, says why, then offers to clean their IK (all, or the ones you pick). Bars with no IK yet (no assembly keyframe, or held with no support keyframe) are painted the IK-failed pink and selected too; bars whose assembly pose brings wrist 1 closer than 1.0 mm to its own tool need recalculation too and are painted red. The planning worlds are built on first use. The two Clear modes are the old RSClearIKKeyframe / RSClearIKKeyframeAll. | Planning/export users |
| RSDesign | ~~RSIKSupportKeyframe~~ | (deleted) | Single-arm support IK — **folded into RSIKKeyframe's support flow**; the old script is deleted (reusable pickers live in `core/support_grasp_pick.py`) | Advanced IK users |
| RSDesign | RSJointEdit | `rs_joint_edit.py` | **FlipJoint**: flip a placed pair's halves, flip a Ground joint, rotate a standalone MoCap. **MoveJoint**: slide a joint along its bar, by a typed distance or by two points. **ReplaceJoint**: swap a pair's receiver Female <-> MoCap, keeping the joint | Workshop participants |
| RSDesign | RSJointPlace | `rs_joint_place.py` | **JointPairAndTool**: place a joint pair (Female or MoCap receiver + Male) on two bars, with its tool. **ToolOnly**: put a tool on an existing male/ground joint. **JointOnly**: place one Ground or standalone MoCap joint on one bar, no tool | Workshop participants |
| RSDesign | RSJointSelect | `rs_joint_select.py` | Type a joint id (e.g. `J40-53_female`, or `J40-53` for both halves) to select + zoom to that placed joint block; comma-separated ids select several; loops. Read-only. | Workshop participants |
| RSDesign | RSLoadSolvedBarAction | `rs_load_solved_bar_action.py` | Left-click: pick a bar, write its solved keyframes from a process folder's `solutions/` onto its user text, then view its keyframes or motion (prompt). Right-click, **RSLoadSolvedBarActionAll** (`rs_load_solved_bar_action_all.py`): every solved bar, then the viewer with every base frame. | Planning/export users |
| RSDesign | RSRemoveBar | `rs_remove_bar.py` | Remove selected bar(s) and clean up all associated joint and tool instances | Workshop participants |
| RSDesign | RSSequenceEdit | `rs_sequence_edit.py` | Interactive assembly sequence viewer/editor | Workshop participants |
| RSDesign | RSShowAssemblyPlan | `rs_show_assembly_plan.py` | Step through the WHOLE assembly pose by pose: every bar's poses concatenated in the process's schedule order, each the process's scene at that moment (support robots arriving/leaving per the schedule). Enter=next, Prev/Jump/GoToBar, or click a bar to jump there. | Advanced IK users |
| RSDesign | RSShowBarActionPlan | `rs_show_bar_action_plan.py` | Left-click: view a bar's timeline (approach / assembled / hold / retreat / home + base frame) as moments of the document's process, with support robots exactly where the schedule has them; the last stabilizer of a hold also plays that hold's release pose. Right-click (`rs_show_bar_action_plan_motion.py`): scrub a bar's planned trajectories from a process folder's `solutions/`. | Advanced IK users |
| RSSetup | RSBakeFrame | `rs_bake_frame.py` | Bake right-handed frame group from picked points | Joint-library authors |
| RSSetup | RSClearPreview | `rs_clear_preview.py` | Delete every baked robot preview (IK Cache layers, hidden meshes included; base markers and guides; the groups they leave empty, and no other group) so the .3dm is small again, then save. Keeps all design objects. | Advanced IK users |
| RSSetup | RSDefineJointHalf | `rs_define_joint_half.py` | Define one joint block (Female / Male / Ground / MoCap, read from its `<Type>_<Subtype>` name), its collision mesh, and a MoCap block's marker spheres | Joint-library authors |
| RSSetup | RSDefineJointMate | `rs_define_joint_mate.py` | Define the mate between an existing Female and Male half (a MoCap half needs none) | Joint-library authors |
| RSSetup | RSDefineRoboticTool | `rs_define_robotic_tool.py` | AssemblyTool mode: define a tool candidate (block + TCP points + picked collision meshes, exports `.3dm` + `.obj`). SupportGripper mode: export bar-grasp -> tool0 transform | Advanced IK users |
| RSSetup | RSExportBarTool0TF | `rs_export_bar_tool0_tf.py` | Pick a bar; export its bar-OCF -> `tool0_left` / `tool0_right` transforms to `<root>/BarTool0TF/<bar_id>.json` | Advanced IK users |
| RSSetup | RSExportPrefab | `rs_export_prefab.py` | Export bar/joint prefabrication JSON; MoCap joints also carry `paired` and their marker positions in the bar frame | Workshop participants |
| RSSetup | RSInspectRoboticTool | `rs_inspect_robotic_tool.py` | PyBullet viewer for ALL tool candidates: a slider steps through L/R pairs (L at origin, R at +0.30 m), each showing its tool0 + TCP frame (`M_tcp_from_block`); a two-step GUI confirm deletes a whole candidate pair (registry entries + `.3dm`/`.obj`). Reads/edits `robotic_tools.json` only — no Rhino geometry. | Advanced IK users |
| RSSetup | RSLamcpBridgeStart | `rs_lamcp_bridge_start.py` | Left-click: start the LAMCP bridge, a local server (`http://127.0.0.1:8765`) inside Rhino that lets Claude Code run Python in this session. Right-click, **RSLamcpBridgeStop** (`rs_lamcp_bridge_stop.py`): stop it | Developers |
| RSSetup | RSMeasureGap | `rs_measure_gap.py` | Measure closest segment between two finite lines | Workshop participants |
| RSSetup | RSRegisterAliases | `register_command_aliases.py` | Register a typeable command alias for every RS\* toolbar macro, so you can **type** `RSJointEdit` in the command line instead of hunting for its button. Run once per machine; re-run after macro changes. Aliases persist across Rhino sessions. | Workshop participants |
| RSSetup | RSReorderBarID | `rs_reorder_bar_id.py` | Renumber bars to match sequence and cascade IDs | Workshop participants |
| RSSetup | RSResetPlanning | `rs_reset_planning.py` | Close every planning world, forget the cached geometry and preview meshes, stop the ssik sidecar. Only when something looks stuck: the IK commands and viewers rebuild what they need. | Advanced IK users |
| RSSetup | RSShowPlanningWorld | `rs_show_planning_world.py` | Debugging: open the assembly robot's planning world (what IK checks collisions against) in PyBullet's window. Changes nothing in the document. | Advanced IK users |
| RSSetup | RSSwapRoboticTool | `rs_swap_robotic_tool.py` | Prints registered tool names; type either L/R member to make its pair ACTIVE (registry updated, all placed tools re-placed, block geometry refreshed) | Advanced IK users |
| RSSetup | RSUpdatePreview | `rs_update_preview.py` | Left-click: one idempotent repair pass -- rebuild stale/missing bar tube previews, reload joint blocks whose `asset/*.3dm` changed (in place), restore/re-side/re-snap robotic tools, then report unmated joint pairs and broken bar/joint/tool links. Never moves a joint. Then paints the IK + broken-link overlay and pops up a tally — there is no longer a job prompt, the overlay is always painted. Right-click, **RSClearColorPreview** (`rs_clear_color_preview.py`): clear every color preview. | Workshop participants |
| RSStability | RSExportScaffoldJSON | `rs_export_scaffold_json.py` | Export the current bars back to the same JSON schema, with node positions taken from the snapped geometry | Workshop participants |
| RSStability | RSImportScaffoldJSON | `rs_import_scaffold_json.py` | Import a `node_list`/`rod_list`/`coupler_list` layout JSON as registered bars (`bar_id` = `B<rod_id>`), sequenced by `layer_id` then `rod_id` | Workshop participants |
| RSStability | RSSetRodLayer | `rs_set_rod_layer.py` | Select bars (centerlines or tube previews) and assign their `layer_id`: `0` also sets `grounded` true, `1`/`2`/... set it false. Both fields go straight into `rod_list` on the next RSExportScaffoldJSON | Workshop participants |
| RSMoCap | RSAlignModelThreeBars | `rs_align_model_three_bars.py` | Fit model bars to mocap bars and transform managed layers | Mocap users |
| RSMoCap | RSCheckMoCapLayout | `rs_check_mocap_layout.py` | Find bars Motive could mix up (their MoCap marker spheres match by moving/turning a bar, within a typed tolerance, 5 mm default) and bars the export would refuse; colours each group, selects them, prints how they match. No PyBullet. | Mocap users |
| RSMoCap | RSReadMoCapBar | `rs_read_mocap_bar.py` | Read one rigid body from Motive and bake markers | Mocap users |
| (no button) | RSShowLog | `rs_show_log.py` | Print the path of this Rhino session's log and open it: every command run, its prompts and answers, errors with tracebacks, and where the time went. Type `RSShowLog` (after RSRegisterAliases) or run `_-ScriptEditor _R "rs_show_log.py"`. See `docs/session_log.md`. | Everyone |

## Detailed behavior by entrypoint

### RSCreateBar (`rs_create_bar.py`)

- Registers selected axis curves as managed bars.
- Creates/update bar tube previews.

### RSBarSnap (`rs_bar_snap.py`)

- Picks existing bar `Le` and new bar `Ln`.
- Moves `Ln` to target line-line contact distance for the active joint pair.

### RSBarBrace (`rs_bar_brace.py`)

- Picks two bars and two contact points.
- Shows colored candidate braces; click candidate to accept.
- `SlidePointOn1` and `SlidePointOn2` re-pick contact points.

### RSSequenceEdit (`rs_sequence_edit.py`)

- Views and edits assembly sequence indices interactively.
- **EditSupports**: pick the bars that keep the active bar unstable until they are built (saved as
  `supported_until` on the bar). After Enter, the command names the **last bar** in the list (the highest
  step) and asks when the support robot lets go of the active bar, relative to that bar:
  - **BeforeInsert**: before Cindy inserts it.
  - **AfterInsert**: after the insert, before Cindy releases it. The robot that lets go can hold the last
    bar next. Example: Cindy inserts B25, Alice lets go of B21, Alice holds B25, Cindy releases B25.
  - **AfterRelease**: after Cindy releases it. This is the default.

  Enter or Esc keeps the saved choice (`supported_release` user text). The command then prints which
  robot holds the bar, and names every held bar whose saved support keyframe is for the other robot
  now: re-solve those.
- A **`last support / B25 / step 11`** label dot sits on the last bar of the active bar's support list,
  next to the active bar's own `B21 / step 3` dot. It shows in the normal view and while picking. While
  picking, it moves on every click and the prompt reads `(3 selected, last: B25 step 11)`. There is no
  dot when every listed bar comes before the active bar (no hold needed).

### RSJointPlace (`rs_joint_place.py`)

Three modes, chosen at the first prompt (Enter = JointPairAndTool):

- **JointPairAndTool** — pick the mate and two registered bars. The bar with the
  lower sequence gets the receiving half (`Le`), the later one the male (`Ln`).
  When the mate's Type also has a MoCap block (`T20_MoCap` beside `T20_Female`),
  a **Receiving joint: Female | MoCap** prompt chooses which one (Enter = Female);
  a MoCap receiver bakes as `J40-53_mocap` on the Joint MoCap Instances layer.
  Solves the assembly variants; click the receiver or male block to flip it;
  Enter / `Accept` bakes, and the male gets its tool: the side its bar still lacks when the
  bar's other joint already holds one (so a bar ends up with one L and one R — the same rule for
  RSBarSnap / RSBarBrace / RSBarSubfloor and for a tool RSUpdatePreview restores,
  `rhino_tool_place.tool_for_missing_side`), else the pair's preferred tool, else the default.
- **ToolOnly** — pick a male or ground joint and put a tool on it (Flip swaps L/R). It starts on
  the side the joint had, else on the side its bar still lacks.
- **JointOnly** — place ONE single-sided joint on one bar: first choose
  **Ground | MoCap** on the command line (only kinds with a registered block are
  offered; a second prompt picks the Type only when a kind has several), then pick
  the bar, then a point on it. **Ground**: `Accept | Flip` — its angle about the bar is automatic
  (block +Y, the foot, faces the floor); Flip turns it end-for-end. **MoCap**:
  `Accept | Rotate` — it starts with its marker plate (block +Z) facing up, or +X
  on a bar within 15° of vertical; Rotate turns it about the bar by the angle you
  type. Bakes `G4-T20-0_ground` / `M7-T20-0_mocap`. **No tool is placed**: a
  Ground joint prints a reminder to add one with ToolOnly, and the next
  RSUpdatePreview gives it the default tool if you have not. A ground tool is
  rolled by the definition's `M_tool_from_block` (picked in RSDefineJointHalf);
  that rotation moves the **tool only**, never the ground block.

RSGroundPlace was removed: JointOnly does the same placement.

### RSJointEdit (`rs_joint_edit.py`)

Three modes, chosen at the first prompt (Enter = FlipJoint):

- **FlipJoint** — click a placed pair's receiver or male to flip that side and
  re-solve (a MoCap receiver stays MoCap); click a Ground joint to flip it
  end-for-end (its tool follows); click a standalone MoCap joint to re-aim it
  with the `Accept | Rotate` preview. Reads stored orientation state from user-text.
- **MoveJoint** — slide a paired joint along its bar (see the command's docstring).
  At the first prompt either **type a distance** in mm — positive the way the
  magenta arrow from the joint points — or pick two points to align. Single-sided
  joints are not counted among the two joints a moved bar carries.
- **ReplaceJoint** — click any half of a placed pair; its receiver swaps
  `T20_Female` ↔ `T20_MoCap`, keeping the joint id, both bars and the tool
  (`J40-53_female` ↔ `J40-53_mocap`). The pair is re-solved with the new block,
  and the collision mesh follows in the same Rhino session. A standalone MoCap has
  no male and so cannot be swapped: delete it and place a pair.
- Clicking a **tool instance** toggles it between the active pair's L/R tools. That is
  treated as a deliberate hand-pick: it stamps `config.KEY_TOOL_SIDE_MANUAL` on the joint
  block, and from then on the automatic approach-based side rule (RSUpdatePreview step 4,
  and both IK keyframe commands) leaves that joint alone rather than putting it back.
  An explicit base **Flip** in RSIKKeyframeAll clears the mark, since that is you
  re-deciding which side the robot approaches from.

### RSBarEdit (`rs_bar_edit.py`)

- **BarLength**: groups bars by rounded length, color-codes the groups and tags each bar with
  its length; **ResizeSelected** resizes the bars selected *before* the command about their
  midpoints (select a whole length group with RSBarSelect › SelectByLength); Refresh; clean exit.
- **FakeBar**: Add / Delete the fake-bar mark (see the colour reference).

### RSBarSelect (`rs_bar_select.py`)

Two modes, chosen at the first prompt: **SelectByName** (the default — press Enter) or **SelectByLength**.

- **SelectByName.** Type a bar id at the command line — `B4`, `b4`, or a bare `4` all resolve to bar `B4` — and it selects that bar's centerline curve **and** tube preview, then `ZoomSelected` frames it. Handy for finding one bar in a crowded model.
- Comma-separate ids (`B4,B7`) to select several at once. The prompt loops so you can jump from bar to bar; each entry **replaces** the selection. Enter on an empty prompt (or Esc) ends the command.
- **SelectByLength.** Every bar is colored by its length group and tagged with its length while you choose, and a summary of every length, its bar count and its bar ids is printed. Type a length in mm (`1050`) to select every bar of that length. Then, optionally, also select their joints:
  - **BearingJoints** — the tool-bearing halves on those bars (Male and Ground).
  - **PairedJoints** — both halves of every joint pair touching those bars: the Male and its Female / MoCap receiver, whichever bar each sits on.
  Type another length to switch groups; **Enter or Esc** finishes and keeps the selection. The colors and tags are removed, and every bar's previous color (IK, fake, sequence) is put back.
- The grouping is shared with RSBarEdit (`core/bar_length_groups.py`), so a length means the **same set of bars** in both commands.
- **The model is never edited** — each bar's stored `bar_id` is read as-is (nothing is healed / renumbered / moved), so it is safe to run any time. No PyBullet needed. On the RSDesign toolbar.

### RSJointSelect (`rs_joint_select.py`)

- Type a joint id at the command line — `J40-53_female`, `j40-53_male`, `J40-53_mocap`, `G4-T20-0_ground` or `M7-T20-0_mocap` (all case-insensitive) — and it selects that placed joint block instance, then `ZoomSelected` frames it. Handy for finding one joint in a crowded model.
- The role suffix is optional: `J40-53` selects **both** halves of the pair at once, and bare pair numbers (`40-53`) get the `J` prefix added automatically.
- Canonical PyBullet body keys like `joint_J25-26_male` work too — paste them straight from a collision log and the `joint_` prefix is stripped.
- Comma-separate ids (`J40-53_female,J12-7`) to select several at once. The prompt loops so you can jump from joint to joint; each entry **replaces** the selection. Enter on an empty prompt (or Esc) ends the command.
- Matches blocks by the object-name convention `<joint id>_<female|male|ground|mocap>` written at placement time, with a fallback to the `joint_id` user text + instance layer for blocks that lost their name. Tool blocks are never selected (they carry `joint_id` user text too, but live on the tool layer).
- **Read-only** — never edits the document, so it is safe to run any time. No PyBullet needed. On the RSDesign toolbar.

### RSDefineJointHalf (`rs_define_joint_half.py`)

- Defines one block. **Its kind comes from its name**, `<Type>_<Subtype>` with
  Subtype `Female`, `Male`, `Ground` or `MoCap` (`T20_MoCap`); the command shows
  what it read and asks you to confirm. A block named otherwise is refused with
  an explanation — rename the block definition first. See
  `core/joint_name_conventions.py` for every name derived from it.
- A **MoCap** block whose Type already has a registered Female can copy that
  Female's two frames (`CopyFromFemale`) instead of the bar / screw picks — right
  only when the MoCap block was modelled on the Female's origin.
- A **MoCap** block then asks for its **marker spheres**: pick the sphere objects,
  each one is selected in turn and you type its Motive label (default `M1`, `M2`,
  …). Centres (bounding-box centres) are stored in the block's own frame as
  `marker_points_mm`. Enter without a pick keeps the markers already recorded.
- Exports `asset/<block_name>.3dm` and collision `asset/<block_name>.obj`.
- Upserts the entry in `scripts/core/joint_pairs.json`; re-defining keeps the
  entry's `bar_cradle`, preferred tool and markers.
- **Ground picks two direction points, not a bar axis line.** A ground block's
  own orientation is not free — RSJointPlace › JointOnly's auto-`jr` rotates it about the
  bar until its local +Y points at the floor — so the frame the arm approaches
  on has to be chosen separately. It is picked the same way RSDefineRoboticTool
  picks a TCP frame, except the **origin is not picked**: it is the ground
  block's own insertion point, and both points are read as directions from it.
  - **+X direction point** — where the tool's +X should point. With the origin
    it also *is* the bar axis, feeding the unchanged `M_block_from_bar` math.
  - **+Y direction point** — direction only, and only to fix the roll. The frame
    is re-orthonormalized from X, so this one can be picked loosely.
  - A **ghost tool** (magenta) then appears at the resulting frame; `Accept`
    keeps it, `Repick` loops back to the +X pick. The ghost is the active pair's
    default tool; with no active pair the preview is skipped, not blocked.
  - The rotation between the picked frame and the block frame is saved as
    `M_tool_from_block` and applied by `core.rhino_tool_place.tool_attach_frame`
    at tool-placement time. Run RSUpdatePreview afterwards to re-snap tools that
    are already placed.
  - Anchoring the bar axis at the block origin gives `M_block_from_bar` a **zero
    translation**, so JointOnly lands the block origin exactly on the point
    you click on the bar. Ground joints defined with the older bar-axis-*line*
    pick carry whatever offset that line's start point happened to have
    (`T20_Ground`: 25 mm), so re-defining one shifts where a given `jp` puts it.
  - The +X *direction* also sets the sense of the bar axis, so re-defining can
    flip which way new placements face along the bar — JointOnly's `Flip`
    covers that. Already-baked instances never move either way.

### RSDefineJointMate (`rs_define_joint_mate.py`)

- Selects a Female and a Male half, computes `contact_distance_mm`, and saves the named mate.
- Requires both halves to exist first.
- Proposes the mate name from the two Types: the shared Type (`T20_Female` +
  `T20_Male` → `T20`), or the Type of the variant half (`T20SubLeft_Female` +
  `T20_Male` → `T20SubLeft`). Accept or type another.
- A MoCap half gets no mate of its own: it is placed through its Type's Female
  mate (RSJointPlace asks which receiver to use).

### RSMeasureGap (`rs_measure_gap.py`)

- Computes shortest segment between two finite line objects.
- Draws the result and stores measured distance in user text.

### RSUpdatePreview (`rs_update_preview.py`)

**Left-click** repairs the model, paints the diagnostic overlay, and pops up a
tally. **Right-click** (RSClearColorPreview) removes the overlay again. There is
no longer a job prompt: seeing what a repair pass could *not* fix is part of
running it, so the old `ShowColorsPreview` option is now always-on.

The repair pass is idempotent: running it twice in a row reports the same and
changes nothing. In order:

1. Rebuilds missing or stale tube previews for all registered bars.
3. **Reloads joint block definitions whose `asset/*.3dm` changed** since they were
   imported (`core.rhino_joint_refresh.refresh_stale_joint_blocks`). This is the
   joint-side counterpart of what RSSwapRoboticTool does for tools: every joint
   placement path uses `require_block_definition`, which skips the import when a
   definition of that name already exists, so an edited block would otherwise never
   reach an open document. Change detection is an *asset stamp* (the source file's
   mtime + size) recorded in the block definition's description by
   `core.rhino_block_import`. The reload is
   `update_block_definition_geometry`, which swaps the geometry **in place** via
   RhinoCommon's `InstanceDefinitions.ModifyGeometry` — nothing is deleted or
   re-created, so every placed instance keeps its id, world transform, object name
   and user text. A block with no stamp (document saved before stamping existed) is
   reloaded once. **After editing a joint half with RSDefineJointHalf, click
   RSUpdatePreview to pull the new geometry in.**
4. Restores robotic tools that went missing entirely, then **sets each bar's L/R tool
   layout from the robot's approach** (`core.rhino_tool_place.enforce_bar_tool_sides`).
   A bar is meant to carry one `*L` and one `*R`, and WHICH end holds which follows
   from where the mobile base stands: the robot faces the bar, so the end on its left
   (`ground_normal × heading`) takes the left tool. For every bar with an assigned
   WalkableGround the pass resolves that heading
   (`core.rhino_walkable_ground.resolve_bar_heading`) and derives both sides from it,
   so the whole document converges on one rule — the same one RSIKKeyframeAll applies
   when it places a base, including after a Flip. Bars with no walkable ground have no
   approach to derive from, and fall back to the older narrow repair: only a bar
   holding two SAME-side tools is rewritten, near joint keeps what it has, far one
   flips. **A side you cycled by hand in RSJointEdit is never overridden** — that
   stamps `config.KEY_TOOL_SIDE_MANUAL` on the joint block and this pass skips it.
   Finally, any tool that drifted off its joint is re-snapped —
   "on its joint" meaning its TCP sits on the joint's **tool-attach frame**
   (`core.rhino_tool_place.tool_attach_frame`), not necessarily on the raw block
   frame: a ground joint whose definition carries an `M_tool_from_block` is
   supposed to hold its tool rolled, and is left alone.
5. **Reports pairs whose halves no longer mate** (`report_unmated_joints`), judged
   with the creation side's own definition of a good interface: the female and male
   screw frames must coincide within `VARIANT_OK_ORIGIN_TOL_MM` /
   `VARIANT_OK_Z_AXIS_TOL_RAD`, measured by
   `core.joint_pair_solver.screw_alignment_diagnostics` — exactly the test
   `is_variant_acceptable` applies when the solver picks a variant. Measured from
   the blocks' **actual** transforms, so it says where the joints really are.
6. **Counts what cannot be repaired automatically** (`find_broken_links`): a joint
   that lost its bar **or its other half** (a female with no male is as broken as
   one with no bar — there is nothing for it to mate with; Ground and standalone
   MoCap joints are single-sided by design and exempt), a tool that lost its joint or is no longer
   on it, and a registered bar carrying no joint. Detached tools come from
   `core.rhino_tool_place.find_detached_tools`, which shares `is_tool_on_joint`
   with the re-snap pass — so "attached" means one thing everywhere. They are
   painted, selected and listed in the popup tally at the end of every run. Fix
   them with RSJointPlace, or delete the orphan.

### RSClearColorPreview (`rs_clear_color_preview.py`)

Right-click companion of RSUpdatePreview: removes every diagnostic overlay and
unselects. Bar colors (IK status and the bare-bar color) revert to by-layer on both
the centre-line and its tube, joint/tool instances revert, and the marker dots are
deleted. Appearance only — no geometry or metadata is touched.

**Fake bars keep their pink tint.** Which bars are staging is a property of the
model, not a diagnostic, so clearing the overlay must not clear it — otherwise
the one marker you want on screen permanently is the one that vanishes every
time you tidy up. That depends on the order: the reset of every bar to by-layer
runs first, then the IK-overlay clear repaints the fake bars pink.

**How the marking works**, since no single channel covers everything:

- **bars** go through `paint_bar`, which colors the centre-line *and* its tube
  preview — coloring the curve alone is invisible because the tube covers it.
  `BARE_BAR_COLOR` is a muted indigo on purpose: a green would be hard to tell
  apart from the green R-side robotic tools, and a bright purple would compete
  with the orange orphan color for attention;
- **joint blocks** take an ordinary `ObjectColor` override — color only, no dot;
- **tools cannot be recolored at all** — a block instance's color only reaches
  sub-objects whose color source is *by parent*, and the tool assets carry baked
  colors (that is what makes them read as red/green). So each flagged tool gets a
  colored **text dot** labelled with its tool id (`T<joint_id>`) on the
  `Diagnostic Marks` layer. That layer is deliberately **not** in `MANAGED_LAYERS`
  — the managed-layer enforcer would evict the markers as strays;
- everything flagged is left **selected**, ready to inspect or delete. A bare bar
  contributes **both** its centre-line curve and its tube preview
  (`_bar_curve_and_tube`), so pressing Delete removes the whole bar instead of
  leaving an orphaned tube behind. Nothing is ever deleted for you — a bare bar
  may simply be one you have not jointed yet.

**This command never moves a joint.** Re-deriving a solved placement from the
stored `(jp, jr)` is not a reliable enough authority to act on silently — earlier
attempts moved joints that were correct — so joints are only ever reported. One
consequence: editing `M_block_from_bar` in `joint_pairs.json` affects only NEWLY
placed joints; re-place an existing one with RSJointEdit / RSJointPlace to adopt a
changed transform.

### RSReorderBarID (`rs_reorder_bar_id.py`)

- **RenumberBars**: renumbers bars so `B<n>` matches sequence `n`, and cascades the new
  ids into dependent joint/ground/MoCap/tool metadata
  (`J7-9` → `J12-9`, `G7-T20-0` → `G12-T20-0`, `M7-T20-0` → `M12-T20-0`).
- **RelinkJointsAndTools**: re-derives each joint's and tool's bar from geometry (after a
  copy/paste) and prints a plan to apply. **Known issue:** when bars or joints sit close
  together it can bind to the wrong bar. The command warns, and marks the suspect rows `?`:
  a joint whose mate bar has a 3rd bar within 20 mm of it, and a tool with two joint blocks
  near its TCP. Check those rows before applying (recorded in `todos.md`).

### RSExportPrefab (`rs_export_prefab.py`)

- Exports prefabrication JSON from current bar/joint state.
- A MoCap joint's entry also carries
  `"mocap": {"paired": true|false, "markers_mm": {"M1": [x, y, z], …}}`:
  `paired` is false for a standalone MoCap (`M…` id), and `markers_mm` are its
  marker-sphere centres in the same **bar frame** `position_mm` / `rotation_deg`
  use (origin at the bar start, z along the bar). Empty until the markers are
  recorded with RSDefineJointHalf.
- Every joint exports its block's Type and Subtype: `T20_Female` → `"type": "T20",
  "subtype": "Female"`, and Ground joints the same way, `T20_Ground` → `"T20"` /
  `"Ground"` (they used to export as `"ground"` / `""`). The BOM lists them as
  `T20/Ground`.

### RSBakeFrame (`rs_bake_frame.py`)

- Prompts for origin, +X point, and +Y-side point.
- Rebuilds a right-handed orthogonal frame and bakes axis geometry.

### RSDefineRoboticTool (`rs_define_robotic_tool.py`)

Two modes, chosen at the first prompt:

- **AssemblyTool** (default): define/update one assembly-tool candidate. Pick the tool
  block instance (geometry baked at the flange -- the block-local origin IS tool0),
  then the TCP origin / +X tip / +Y tip points (the frame of the male joint while
  held), then the collision-mesh source(s), then type the tool name.
  The name MUST end in `L` (left arm) or `R` (right arm); the two sides of one
  candidate share a prefix (`AT4L`/`AT4R`).
  Collision-mesh sources: hand-modeled low-poly MESH object(s) and/or a block
  instance whose definition already IS a low-poly mesh (e.g. the tool block
  itself -- it stays visible for this pick). From an instance only actual Mesh
  objects are taken; breps are never auto-meshed. All picked sources are merged
  into one OBJ, so pick the block OR the coincident loose meshes, not both
  (overlap = duplicated triangles).
  Exports `asset/<tool-name>.3dm` + the merged meshes as `asset/<tool-name>.obj`
  (block-local frame, mm) and saves `M_tcp_from_block` + `collision_filename`
  into `scripts/core/robotic_tools.json`. Reusing an exact tool name replaces
  that entry instead of adding a duplicate. Defining does NOT activate the
  candidate -- run RSSwapRoboticTool for that.
- **SupportGripper**: pick a baked bar-grasp frame group + a baked tool0 frame
  group; writes `BAR_GRASP_TO_TOOL0[gripper_kind]` into
  `scripts/core/config_generated_ik.py` (other gripper kinds preserved).

What you prepare in Rhino per candidate pair: two block definitions (left + right,
block local frame = flange/tool0; this is the visual geometry), a hand-modeled
low-poly collision mesh per side (positioned on the tool instance; a few simple
meshes are fine -- or skip the extra meshes entirely when the block itself is
already a low-poly mesh and pick the block as the collision source), plus the
three TCP points per side. Then run AssemblyTool mode twice, once per side.

### RSSwapRoboticTool (`rs_swap_robotic_tool.py`)

- Prints all tool names in `robotic_tools.json`, then prompts for the exact name
  of either L/R member. The suffix resolves the pair partner and both sides
  activate together; no candidate block is required in the active Rhino file.
- Imports or force-refreshes both selected tool definitions from their exported
  `.3dm` files even when no tool instances are currently placed.
- Updates the registry `active` entry, re-places EVERY placed tool instance with
  the side-matching new tool (each joint keeps its arm side), force-refreshes both
  block definitions from `asset/`, warns about bars whose solved IK keyframes are
  now stale. The planning cells and previews pick the new tools up by themselves
  (the next process read carries them).
- Pre-flight: both sides must be registered with their `.3dm` + collision `.obj`
  on disk -- otherwise nothing is changed.

### RSInspectRoboticTool (`rs_inspect_robotic_tool.py`)

- Opens a **standalone PyBullet GUI window** (its own client; not the shared
  planning worlds) to visually inspect every candidate in `robotic_tools.json`.
- A `candidate index` slider steps through candidates grouped into left/right
  pairs by shared name prefix (`AT4_E3_L` + `AT4_E3_R`). For the selected pair
  the left `.obj` loads at the world origin and the right `.obj` 0.30 m along +X
  (meshes are mm, scaled to metres). An unpaired candidate shows just its one
  side.
- Each tool draws two triads: a **longer** one at the mesh base = tool0 / robot
  flange, and a **shorter** one at the TCP frame from `M_tcp_from_block`
  (`base @ M_tcp_from_block`), with `<name> tool0` / `<name> tcp` labels.
- **Delete** is a two-step, GUI-only confirm (no command-line prompt): click
  `DELETE candidate (step 1: arm)` — a red banner + printout lists exactly what
  goes — then `CONFIRM DELETE (step 2)` to remove BOTH sides' registry entries
  and their `.3dm` + `.obj` files. Moving the slider cancels a pending delete.
  A file another remaining tool still references is kept. Deleting a tool that is
  the registry `active` tool is not blocked; that `active` side is cleared —
  re-pick the active pair afterwards with RSSwapRoboticTool.
- Read-only toward the Rhino document (touches only `robotic_tools.json` + asset
  files). Close the PyBullet window to end the command. Needs PyBullet (from
  `requirements-rhino.txt`, same as RSIKKeyframe).

### RSResetPlanning (`rs_reset_planning.py`) and RSShowPlanningWorld (`rs_show_planning_world.py`)

- No command needs them: each robot's planning mirror (a PyBullet world owned by the shared core) is built on first
  use, kept for the session, and rebuilt when the document's geometry or a mesh file changes.
- RSResetPlanning closes the planning worlds, drops the cached geometry and preview meshes, and stops the ssik
  sidecar: a clean start when something looks stuck.
- RSShowPlanningWorld opens the assembly robot's world in PyBullet's own window, for debugging.
- RSRebuildRobotCell, RSPBStart and RSPBStop are gone. What RSRebuildRobotCell did besides rebuilding, linking
  each bar to its nearest WalkableGround and seeding a default base, now runs on entry to RSIKKeyframe,
  RSIKKeyframeAll, RSUpdatePreview and RSExportProcess (`rhino_walkable_ground.ensure_ground_and_base`;
  non-destructive, hand-picked grounds and bases are kept).
- RSExportBarAction, RSExportAllBarActions and RSExportRobotCell are gone: they all ran RSExportProcess.

### RSIKKeyframe (`rs_ik_keyframe.py`)

- Dual-arm IK for two selected male joints sharing one Ln bar.
- Plans on the shared core: the document is read into a process, the bar's keyframe scenes are synced into the
  robot's planning mirror and the tamp solvers borrow its planner; previews draw the same
  scene posed by the solves (visual meshes; MeshMode flips to collision). No warm-up command needed.
- Supports collision options and a base search around the picked base: with `IK_BASE_SEARCH = "optimise"`
  (`core.base_search`) bases are proposed by cost (arm extension over all flange targets + clearance at home),
  first descending from the picked base, then from the cheapest grid cells within `IK_BASE_SAMPLE_RADIUS` of it and
  `IK_BASE_SEARCH_FACING_DEG` of its heading; `"sample"` keeps the random samples around the picked base. The
  debug views `DEBUG_BASE_SEARCH_TRACE` (what the search did) and `DEBUG_BASE_REGION` (dense reach map) are in config.
- Green = the bars in the planning scene (what the solve collides with), bars placed by hand included.
- Saves the split `KEY_ASSEMBLY_*` keys on the shared Ln bar.
- **Collisions** (On / Off, at the collision-options prompt, also in RSIKKeyframeAll): one switch for every pair the
  core lists -- the robot against itself, its tools, the carried bar, the bars, obstacles and other robots. (It
  replaces IncludeSelf / IncludeEnv, which only ever acted as one switch.) Off, nothing below is refused: the solve
  only has to reach the targets (tamp's solver, no checks).
- **One clearance rule.** Every pair the base can change keeps `config.BASE_NUDGE_CLEARANCE_M` (1.0 mm as PyBullet
  measures it, about 3 mm true): the solve, ResolveCollision and CheckIK's tolerance all ask the same.
  Wrist 1 against the tool on its own arm is one of those pairs, and is also checked on its own
  (`config.OWN_TOOL_MIN_GAP_M`, `process_planning.own_tool_gaps`): the pose is free of contact, but the lab monitor
  solves it again at the robot's live base and found contact there (B35, 19 Nov 2026: 0.36 mm at the design base,
  0.09 mm live).
- **Home at every base** (collisions on). Before any IK, the robot is checked at the base with its arms at home, where
  its way home ends (`process_planning.home_check`): the process's R_home target joints (the fixed home,
  `config.HUSKY_DUAL_ARM_HOME_CONF_12`, the same 12 values the execution monitor uses) in the R_home scene, with the
  core's check -- the pose and the world the monitor plans the way home in, other robots included. A base where that
  overlaps is skipped: `base frame (seed) skipped: with the arms at home the robot would hit something there.`
  ResolveCollision and CheckIK's tolerance use the same check for every base they try. (The Optimised
  base search still ranks its proposals with its own home clearance, `docs/base_search.md`.)
- **The solve at each base looks at every IK branch** (`_solve_chain_ranked`, on tamp's `placement.solve.solve_ranked`;
  collisions on, ssik backend; also in RSIKKeyframeAll). tamp's own solve committed to the first collision-free approach pair nearest home and let
  assembled and retreat each follow it with one branch, so one bad guess declined the base, and every pair it tried
  cost a full compas_fab collision check (about 0.2 s; 6-16 s per base). Now, at each base:
  1. ssik's branches of approach, assembled and retreat (up to 8 per arm each), one chain per approach pair, each
     later pose on the branch nearest the one before (the straight insert and retreat cannot change branch);
  2. every pose of every chain measured with the core's distance check (signed, wrist 1 against its tool included):
     no compas_fab collision check (`base_nudge.chain_table`);
  3. the chain with the largest smallest distance first, followed by Newton's method from ssik's joints onto the
     targets (`base_nudge.ChainProbe`, so the saved joints are exact in PyBullet): it must stay on its branch and keep
     every pair 1 mm apart, else the next chain, up to 6;
  4. the base then moves for that chain, out of an overlap of up to `config.BASE_NUDGE_FROM_OVERLAP_M` (30 mm) when no
     chain is clear, and on to where the drive may miss it by more (up to an estimated 3.5 sigma,
     `BASE_NUDGE_MARGIN_SIGMA`): within 150 mm / 10°, on the ground, home clear, with a straight way out. A base not
     clear after 3 tries (`BASE_NUDGE_CLEAR_WITHIN`) is given up. The solve returns the moved base. With
     `BaseSearch = Single` your base is not moved;
  5. kept only when wrist 1 keeps its gap (`_own_tool_check`) and **compas_fab's full collision check** passes on the
     three poses (`placement.solve.full_check`, tamp's own check, about 0.6 s): the one check of the saved joints with the
     planner's own collision check, so a pose the core and compas_fab would judge differently is never kept.
  Printed as `chain 1 of 64: 21.4 mm apart along the chain.`, then for
  the move `base moved (2 step(s)): about 2.4 sigma (...)`. A base is declined only when nothing
  passes; an error in the solve fails that base and the search goes on. The search ends early when a tool at its target
  overlaps something, because no base changes that; the box names the pair. **Esc** stops it after the base in progress,
  with the best base so far. tamp's solver stays for the gradient backend
  and for collisions off. The arm pose may differ from tamp's: it is the clearest chain, not the one nearest home.
- **When a chain fails a check at every base:** a chain that holds with wrist 1 too close is printed
  (`RSIKKeyframe: [x] assembled: right wrist 1 is 0.36 mm from its tool (needs 1.0 mm).`), and the failure box names
  those bases. On the accept preview a pose too close carries its gap in the label (`[now: assembled (right wrist 1
  0.36 mm); ...]`), shows that wrist 1 and its tool red (`config.COLLISION_COLOR`), and **Accept is not offered**
  (`NOT ACCEPTED (...)`). With Collisions off the gap is only shown. RSIKKeyframeAll does not save such a bar (listed
  under Failed); CheckIK paints saved ones red and offers them for cleaning; RSExportProcess stops before writing and
  names them.
- **A bar with keyframes keeps its base when nothing new is saved.** The base you pick is saved on the bar at once
  (so a crash mid-solve keeps it), but if the command then ends without Accept (GiveUp, Esc, a failed solve), the
  base the bar had before is written back: its saved keyframes belong to that base, and would otherwise be stale
  (plan check B15). SaveBaseAndExit keeps the picked base, as it says.
- **Every solved base is certified** (RSIKKeyframe and RSIKKeyframeAll, collisions on, always): how far the drive may
  miss the spot before an arm pose fails, with CheckIK's measurement (`ik_check.chain_tolerance`, see CheckIK step 7
  for what it checks). A few seconds per base, after the solve has moved it. The
  command line says the margin in sigmas and what fails first, with `WARNING` under `config.BASE_TOLERANCE_WARN_SIGMA`
  (2 sigma). RSIKKeyframe also puts it in the preview's prompt, again after Optimize and after ResolveCollision.
  RSIKKeyframeAll's popup lists the bars under 2 sigma, smallest first; the JSON log has it as `margin`. **A base under 2
  sigma does not end the search**: it is remembered, up to `config.IK_BASE_SEARCH_WEAK_TRIES` (5) more bases are tried, and
  the best one is taken (`taking the best of the 3 bases that work: optimised 4, 1.5 sigma`). So a bar that solved before
  still solves. With `BaseSearch = Single` there is one base, and the margin only tells.
- **When the chain fails: InspectCandidates.** (ssik and Collisions on.) After the base search gives up, the prompt
  offers `InspectCandidates / RetrySameBase / RetryNewBase / GiveUp`. InspectCandidates shows the ranked solve's own
  table (`base_nudge.chain_table`): every chain of IK branches (one per approach pair, up to 64), clearest first, so
  what you see is what the solve declined. It does so **at every base the solve tried**: your base and each base the
  search proposed. It opens at the base whose clearest chain keeps the most; `NextBase` / `PrevBase` go through the
  others, the prompt names the base (`base 1/4: optimised 1`) and the command line says how far it is from yours.
  The solve's own tables are reused; a base it skipped (out of reach, or the arms at home hitting something, often
  your base) is measured when you open it (a few seconds). Each chain opens on its tightest pose in collision
  meshes, its overlaps red; the line under it reads `chain 1/64 -- approach 3.1 mm deep: left_ur_arm_forearm_link
  <-> bars/B12; assembled clear; retreat clear`. Enter / `Next`, `Prev`, `TogglePose` (approach, assembled,
  retreat), `ResolveCollision` (from the base on screen), `NextBase`, `PrevBase`, `Done` (or Esc).
  - At a base where Cindy's body itself overlaps something (a wheel in a bar), every chain has that same worst pair
    and the list cannot rank them: go to another base.
  - If a tool at its target already overlaps something (no IK branch or base can change that), one message box says
    so when the list opens, and ResolveCollision is not offered: move the tool or the bar. If there is no chain at all
    (an arm cannot reach a target), a message box says so.
- **ResolveCollision** (in that list) moves the base a little for the chain on screen until it is clear
  (`core.base_nudge`): x, y and a turn about the ground normal, up to `config.BASE_NUDGE_MAX_MM` (150 mm) and
  `BASE_NUDGE_MAX_DEG` (10°) from your base, until every pair the base can change keeps 1 mm. The robot must stay on
  the walkable ground with its arms at home clear (the home check above), and keeps a straight way out where your base
  has one. Each step (about 1 s) prints `step 2: about 2.1 sigma (base_link <-> right_ur_arm_wrist_2_link, retreat (M3));
  base moved 31 mm (0 left, 31 back), turned 0.2 deg left`, or `step 1: not clear yet, 4.2 mm short at the worst (...)`,
  and redraws the pose that sets it. Esc stops it after the step in progress.
  - It is the solve's own move of the base, for the chain you picked and without its early give-up: one search from the
    overlap to a base the drive may miss, up to an estimated `config.BASE_NUDGE_MARGIN_SIGMA` (3.5 sigma; one sigma is
    `BASE_TOLERANCE_SIGMA`: 10 mm forward, 10 mm sideways, 1.5°). Where 3.5 cannot be had it keeps the most it found.
    Esc keeps the base reached so far. The estimate only steers: the margin in the preview's prompt is certified. It
    does not run when the chain is already clear at your base (your base stays).
  - Cleared: the poses are the ones the search followed at the new base (Newton's method from the chain's joints,
    no second solve), kept after the wrist 1 check and compas_fab's full check. The usual preview opens, with the
    prompt `IK preview at the resolved base: moved 42 mm (40 left, 12 forward), turned 0.9 deg left from yours;
    margin 2.6 sigma. Accept saves this base and the keyframes`, a light green marker at the new base, and
    `BackToCandidates` in place of RetrySameBase (Esc does the same).
  - Not cleared: one message box says what is left (or why the base cannot be moved from here: arms at home hitting
    something, off the ground, an arm that cannot be followed; or which final check fails), and you are back on the same
    chain at your base.
  - Nothing is written before Accept. After GiveUp your own base is still the one saved on the bar.
  - The math (raising the smallest distance by linear programs, following an IK branch): `docs/note.md` §37.
- **Optimize** (on the preview after a successful solve, next to Accept; collisions on, ssik): solves again at the base on
  screen, every IK branch, and moves the base (also with `BaseSearch = Single`, where the solve does not). The preview
  opens again on the result when its certified margin is larger, with the prompt `IK preview, optimized: moved 42 mm (40
  left, 12 forward), turned 0.9 deg left from where the chain solved. Accept saves this base and the keyframes`; Accept,
  Retry and GiveUp work as before, and Optimize can be pressed again (its limits count from the base on screen).
  Otherwise the line `Optimize found nothing better` is printed and the chain on screen stays.
- **A rejected pick points at the joints, not the bar.** The bar must carry exactly two tool-bearing joints (male or ground) and be in the bar registry. If it does not, the offending **joint blocks** are painted `COLOR_FAILED` pink and named on the command line — you already know which bar you just clicked; what you cannot see is which of its joint blocks the count is complaining about. A bar with no tool-bearing joint at all is marked itself, there being nothing else to point at. The count is of *blocks*, so a duplicated block instance makes a visibly-two-joint bar report three; that case is called out by name, since it is otherwise baffling. The mark clears on the next pick and on exit, and restores whatever colour the block carried before — it never eats a sequence colour or a broken-link mark.
- **Base guide lines.** Right after the bar pick, five lines are drawn on the bar's walkable ground and stay up through the whole base pick: the line joining the two grabbed-joint centres **projected onto the ground** (teal), three copies offset *against* the assembly direction by 375 / 500 / 625 mm (`config.BASE_GUIDE_OFFSETS_MM`, light teal, each labelled with a text dot), and the **extension line** through their midpoints (yellow) — the line an auto-placed base sits on. So you can read a standoff straight off the canvas before committing. See `docs/coordinate_conventions.md` §7. The guides are real document objects on purpose — object snaps only see document objects, and the point of the guides is to snap the base pick onto them; they are baked in one pass through RhinoCommon with the redraw suspended (`rhino_helpers.preview_attributes`), so they appear at once instead of after a redraw per object. A post whose two joint centres project to one ground point gets a point instead of a zero-length line.
- **Arm reach ghost.** The translucent robot that tracks the cursor now carries two translucent spheres of `config.ARM_REACH_RADIUS_MM` (850 mm, the UR5e's nominal reach) centred on each arm's mount link, so you can see what the arms can actually touch from a candidate base. Approximate — the real reachability test is still the IK solve. Display-conduit only; nothing is baked.
- **The L/R tools are never changed here.** Wherever the base stands and whichever way it is turned, the bar keeps the tools it has; only RSUpdatePreview (from the robot's approach) and RSJointEdit (by hand) set which end holds the left tool. A base saved on the bar that faces the other way moves only the guide lines to that side. When a freshly picked base would hold the tools with crossed arms — the left tool's joint on the robot's right (`ground_normal × heading` = the robot's left) — the command line says so and the solve runs as it is; swap the tools with RSJointEdit if that is not what you meant.
- **Flip the base to the other side of the bar.** When the bar carries a saved base, the reuse prompt offers **Reuse / NewPick / Flip**. Flip does not leave the prompt: it re-derives the base on the opposite side, moves the ghost and the guide lines there, and asks again — so you can look at both sides before committing, and a second Flip puts you back. The base is re-derived from the bar each time rather than mirrored from the previous answer, so repeated flips cannot drift, and the origin is re-snapped to the ground (the two sides of a bar are rarely at the same height). The L/R tools stay as they are (unlike RSIKKeyframeAll's FlipOne, which re-places them). If the other side has no assigned, meshable WalkableGround, the base stays where it was and the reason is printed. This is the single-bar equivalent of FlipOne below.
- **Save base / repick / continue off-ramp:** right after you pick the base origin + heading (or reuse a saved base), it asks **Continue** vs **Repick** vs **SaveBaseAndExit**. Enter/Continue runs the in-Rhino solve as before; SaveBaseAndExit keeps the just-saved base frame and stops (solve later with RSIKKeyframe's Reuse or RSIKKeyframeAll). **Repick** goes back to the base prompt with the base you just placed as the candidate — the base is the one thing you cannot re-judge until you see the robot standing at it, and it is also how you reach **Flip** for a bar that had no saved base to begin with. Not shown on a RetrySameBase loop.
- The guide lines are transient: cleared on **every** exit path, including ESC at any prompt.

### RSIKKeyframeAll (`rs_ik_keyframe_all.py`) — right-click on the RSIKKeyframe button

- Multi-select bars, or take `AllBars` / `UnsolvedBars` from the prompt; places a mobile base on each and optionally solves them all in one batch. A bar with stale IK (plan check B15) is yellow on entry and is solved again without the overwrite question.
- **StartFrom: CurrentBase / NewBase.** When bars to solve already have a base saved on them (re-solving solved bars after the overwrite question, or stale or failed bars), the command line asks where their solve starts. **CurrentBase** (the default) starts from the saved base. With BaseSearch = Optimised (also the default) the base is still moved; only **Single** keeps a base you placed by hand as it is. Nothing is placed, the L/R tool sides stay as they are, and those bars skip the walk-through and the flips. **NewBase** places a new base at the standoff, as below. Bars without a saved base always get a new one. The standoff is not asked when every bar keeps its base.
- **A bar that gets no new IK keeps its old base.** When a bar fails, Esc stops the batch before it is solved, or you cancel at the placed bases or the collision options, the base it had before the run is written back, so its saved IK stays valid. One exception: when the run re-placed its tools for the new base (another side of the bar), the old IK no longer fits them; the popup lists such bars under OLD IK NO LONGER FITS. A bar that had no base keeps the new one, and SaveAndExit keeps all new ones. Previously the newly placed base stayed on the bar and the old keyframes went stale (plan check B15).
- **Standoff** is typed at the prompt, defaulting to `config.IK_BASE_STANDOFF_MM` = **625 mm** — the *outer* base-guide offset, the one every automatic base placement uses, so the auto-placed base lands exactly on the outer guide line and 375 / 500 read as the closer alternatives drawn in front of it.
- **No preview geometry.** The batch bakes no guide lines, base markers or reach circles: with thirty bars they are clutter, and baking them was what made the command slow (about a second per bar, most of it viewport redraws). RSIKKeyframe is where one bar's guides are looked at.
- **Which side of the bar.** The side comes from the bar's anchor insertion axes. When those say nothing (both anchors insert vertically, or they cancel) the document is asked, in this order: the tool sides you hand-picked in RSJointEdit (swapped tools mean the robot stands on the other side), then the base saved on the bar (a Flip of an earlier run, or a base picked there in RSIKKeyframe; this is the same rule RSIKKeyframe applies on entry, so a flip now sticks across runs), else the more open side of the bar. The summary names every bar whose side came from one of these.
- **Walk-through of the undecided bars.** Bars with nothing to go by are then visited one by one, before the Continue / Flip prompt: each is selected and the viewport zooms onto it, its base is marked in red (dot + heading line) and the other side in grey, and the command line asks **Keep / Flip / KeepRest** (Enter = Keep). Esc stops the walk-through; the bars not reached stay "undecided" in the prompt and the summary. The viewport is put back afterwards.
- **FlipAll / FlipOne** at the off-ramp prompt move bases to the other side of their bar (FlipOne asks for the bar: click its centre line or tube; only bars with a placed base are pickable). The saved base frame and the L/R tool sides follow the flip; a flip also clears any hand-picked tool side, since it is you re-deciding the approach.
- **BaseSearch** at the collision-options prompt (one answer for the whole batch, remembered for the session; RSIKKeyframe asks the same question and does the same with it) decides at which bases the arms are tried. **Optimised** (the default, `config.IK_BASE_SEARCH`): up to `IK_BASE_SEARCH_MAX_PROPOSALS` (20) bases from the base search ([base_search.md](base_search.md)), the first one optimised from the placed base; the arms are not tried at the placed base itself. **Single**: only the placed base, as it is: it is not moved. This is how you keep your own base. **Random**: the placed base, then up to `IK_BASE_SAMPLE_MAX_ITER` random bases within `IK_BASE_SAMPLE_RADIUS`, same heading. At each base the IK branch with the most clearance is taken; the base is then moved for it, out of an overlap of up to 30 mm (`BASE_NUDGE_FROM_OVERLAP_M`) and on to where the drive may miss it by more, as ResolveCollision does (not with Single). A base that is still not clear after 3 tries, or holds less than 2 sigma when certified, does not end the search. Every base must have a straight way out: Cindy, arms at home, drives `IK_BASE_SEARCH_DRIVE_MM` (1000 mm) backward or forward without hitting anything; a base without one is skipped (with Single: a warning). The summary lists every bar solved at a base other than the placed one.
- **Support holds** are solved again after the bars, for every hold whose grasp and base are saved. The saved base is tried first, as it is. When it fails, BaseSearch looks around it ([base_search.md](base_search.md) §6); with **Single** it does not, so a base you placed by hand never moves. At each base the arm poses come from the code Cindy's do (every IK branch from ssik, the clearest first, every pair 1 mm apart; `chain 1 of 4: ...` lines); the base is not moved for them. Chains more than 10 mm clear are equals, and the one nearest the saved arm pose is taken, so a hold that still works keeps its pose. A hold must also be clear of Cindy at every pose she has while it lasts. When no base works, the hold's old arm poses are checked: if they still reach and touch nothing, they are kept; if not, they are removed (grasp and base picks stay) and the hold counts as unsolved, so they cannot be exported. The summary names the bar and the reason either way. If the gripper itself collides at the grasp, no base can help and the summary says to pick another grasp. Esc or an error keeps the old pose.
- Bars whose side is still the open-ground guess after the walk-through are flagged **"Side undecided — verify the side"** in the summary popup; bars whose base could not reach its guide line because the ground ran out before the standoff are listed separately. The per-bar diagnosis is printed to the command line.
- The two preview layers (base guides, base frames) are still cleared on **every** exit path: solved, ESC at any prompt, SaveAndExit, or an exception, so leftovers of an aborted single-bar run never survive a batch. The saved base frames on the bars are untouched.

### RSShowBarActionPlan (`rs_show_bar_action_plan.py`) / …Motion (`rs_show_bar_action_plan_motion.py`)

- **Left-click** — the IK KEYFRAME viewer. Pick a bar; Enter cycles that bar's timeline — approach → assembled → *hold* (held bars only) → retreat → home, plus a *release* pose per hold whose LAST stabilizing bar is this one, where the schedule has it (after *assembled* for AfterInsert, after *home* for AfterRelease; a BeforeInsert release shows on the bar before) — each the document's process at that moment (`core.plan_steps`; keyframes from the `KEY_ASSEMBLY_*` / `KEY_SUPPORT_*` user-text); draws the active bar's **base frame** (axis triad + footprint). Support robots appear exactly where the process's schedule has them. **CheckCollision** checks every placed robot on its planning mirror and paints the offenders red; **InteractiveCollisionCheck** jogs the assembly robot's arms. Right after `RSLoadSolvedBarAction` it starts on the loaded bar(s), draws every base frame, and offers **NextBar/PrevBar**.
- **Right-click** — the MOTION viewer. Pick a process folder (RSExportProcess's; the last one is offered) and a bar, then **step through its planned trajectories** from `solutions/` (`scripts/plan_process.py`) **from the command line** (Enter/Next/Prev/Jump — a prompt, not a modal dialog, so the viewport stays free to zoom/orbit). FK-only, so the held bar follows the arm.
- **Both clicks** draw the walkable grounds from the core's scene, the active bar's light grey and the others dark grey, and print each ground's id + Rhino object id to the command line, so you can see which ground surface the robot base is allowed to stand on.
- **While a viewer is open** the document layers it stands in for (tube previews, joint and tool blocks, ground, obstacles) are hidden and restored on exit, so nothing is drawn twice. Bars and joints are coloured by sequence. Bars with stale IK are listed on open; at their steps the robot is yellow and the step line says `STALE IK`.

### RSShowAssemblyPlan (`rs_show_assembly_plan.py`)

- The whole-assembly twin of RSShowBarActionPlan: **every bar's poses concatenated in the process's schedule order** (`core.plan_steps.timeline`), so Enter walks the build end to end (`B20 approach → … → B20 home → B21 approach → … → B37 release B21 → …`).
- Each step is one movement ENDPOINT (the poses that carry a solved keyframe). The tool/manual movements between them — gripper open/close, screw driving, the operator mounting the bar — are printed rather than drawn, since they are instants at a pose already on screen.
- Bars that are **fake** or have **no solved IK keyframe** contribute no steps and are listed up front; holds with no solved support keyframe are named too, so a short timeline is never a silent one.
- Command line: **Enter/Next**, **Prev**, **Jump** (step index), **GoToBar** (bar id), click a bar to jump there, **MeshMode**, **CheckCollision**, **ShowUnbuilt/HideUnbuilt**, Esc to exit.

### RSLoadSolvedBarAction (`rs_load_solved_bar_action.py`) / …All (`rs_load_solved_bar_action_all.py`)

- Reads a process folder's `solutions/` (written by `scripts/plan_process.py`) through the shared core. Prompts what to view afterwards: keyframes or motion.
- **Left-click**: pick a bar. **Right-click**: every bar with a solved insert.
- For each bar it **writes the solved keyframe** (base: the planner's, else the process's; approach / assembled / retreat: the ends of the transfer, the insert and the retreat) onto the bar's user text — the reverse of the export, so RSIKKeyframe, the viewers and a later re-export agree with the plan. Stale solutions (the process changed since planning) are named. Then it launches RSShowBarActionPlan.

### RSIKSupportKeyframe (deleted)

- The support-robot IK is now the SUPPORT flow of the single RSIKKeyframe
  button: picking a bar that needs holding (non-empty `supported_until`) and
  already has its assembly keyframe runs the support flow instead.
- The collision-options prompt asks **BaseSearch** here too (the same remembered answer as for Cindy).
  The picked base is tried first, as it is, and kept when it works. When it fails: **Optimised** searches around it
  ([base_search.md](base_search.md) §6), **Random** tries random bases, **Single** stops (to place the robot by hand).
- The old script's reusable pickers (two-phase grasp pick with the ghost
  gripper, base pick with the ghost support robot, dual-arm ghost bake)
  moved to `core/support_grasp_pick.py`; keyframe IO lives in
  `core/keyframe_store.py` and release validation in `core/process_planning.py`
  (`release_check`, `hold_collisions`), the solve in `core/support_base.py` (the arm poses at a base from tamp's
  `placement`, as Cindy's; `core/support_ik.py`'s gradient IK only where that cannot run); the hold derivation (which robot
  holds which bar until when) is `core/hold_schedule.py`.
- Results are written to the split `KEY_SUPPORT_*` user-text keys on the
  held bar (robot name, base frame, grasp frame, approach + held configs) —
  the legacy `ik_support` blob is no longer written.

### RSExportProcess (`rs_export_process.py`) / RSCheckProcess (`rs_check_process.py`)

- **Left-click**: write the document as a schema 2 process folder through `scaffolding_assembly_core` (asks for the
  range, then the process folder itself in one folder dialog: pick an existing one or make a new folder; the files go
  straight into it), then print the file checks (A) and plan checks (B). If the folder already holds any of
  `process.json`, `actions/`, `meshes/`, `robots/`, `runs/`, `source/`, a window offers **Overwrite** (replaces all
  but `runs/` and `solutions/`, whose content stays), **Pick another folder** (Enter) or **Cancel export** (Esc);
  other files there (e.g. Google Drive's `desktop.ini`) never count. A new folder gets all six, `runs/` empty.
  `source/` gets a copy of the document **as it is open**, saved or not, without render meshes, and the two registries.
  Your own .3dm is not saved and keeps its name. A folder whose `source/` holds the document you have open is refused.
  If the copy cannot be written, the plan is still exported and the final box says so.
  **Right-click**,
  RSCheckProcess: read an existing process folder and print A and B. See `docs/schema2_integration.md`.
- MoCap markers travel in `process.json`: every MoCap half `joints/<joint id>_mocap` carries its `markers` (label ->
  position in the half's body frame, metres) and its bar (`mount`); see the README, *MoCap joints*. Before writing,
  a MoCap half without markers, or a bar the monitor could not fit (under 3 markers, or an ambiguous layout), stops the
  export ("Export stopped, nothing was written"); after it, every marker gets a dot on *MoCap Marker Labels*
  (`core.process_markers`, `core.rhino_mocap_markers`).
- **Wrist 1 against its own tool**: before writing, every saved assembly pose is checked for wrist 1 closer than
  `config.OWN_TOOL_MIN_GAP_M` (1.0 mm) to the tool on that arm (the bars CheckIK paints red). Any such pose stops the
  export ("Export stopped, nothing was written") and the command history and the message box name each one, e.g.
  `B35 assembled: right wrist 1 is 0.46 mm from its tool (needs 1.0 mm)` (the box shows the first 12). It runs on
  Cindy's planning world (built on first use); if the check cannot run, the export stops too and says why.
- **Collisions**: after writing, every pose of the plan (approach, assembled, hold, retreat, home, releases) is checked
  for collisions of any robot, as CheckIK does (`ik_check.plan_collisions`; about a minute for 34 bars). The plan checks
  (B) do not look for them. A collision does not stop the export: the final box opens with "DO NOT RUN THIS PLAN: ROBOTS
  COLLIDE" and names each pose and pair, e.g. `B47 hold: robots/alice x robots/cindy/right_ur_arm_wrist_1_link`. Poses
  that could not be checked are named too, and every hold whose support robot has no arm pose ("NO ARM POSE FOR 1
  HOLD(S)", `B47 held by alice`) or no grasp picked (`B47: no grasp picked`): from there until its next hold that robot is not in the scene, so nothing can collide
  with it. The motions between the poses are not checked here.
- **Range (From .. Until)**: the command first asks which bars to export. Enter, or `All` at any time, exports every
  bar; `FromBar` / `UntilBar` pick a range (click a bar, or type its id `B5` or step number `5`; the scene built up to
  that bar is shown for Accept / Repick; Enter then exports that range). Picker: `core/rhino_export_range.py`; the cut:
  `process_builder.cut_to_range`. A range export holds:
  - the bars up to Until and the joint halves mounted on them (a female half on an earlier bar stays); later bars,
    their halves and their mates are never read;
  - the actions of the bars From .. Until: J, H, R, and each hold release right after one of these bars, also of a
    hold that began before From. A hold still on at Until gets no release. The hold plan still comes from the whole
    sequence. A release whose hold began before From has no hold action in the folder: the plan check warns (B12,
    "no earlier bar_holding ...") and cannot check that hold's `supports_until`;
  - a first state with the bars before From built, Cindy gone, the holds still open held by their support robot at
    its hold base and joints (their actions run through the builder unrecorded);
  - the range in `producer.command` (`RSExportProcess B20..B37`).

### RSAssignAndShowWalkableGround (`rs_assign_and_show_walkable_ground.py`)

- **Single left-click**, a view↔re-assign loop:
  1. **View.** Pick a bar (first run). Its assigned WalkableGround(s) are highlighted green; the default mobile-base placement is computed — the same steps the headless solver takes in `--base sample` mode (`husky_assembly_tamp.keyframe.walkable_ground.derive_seed_base`), but at Rhino's standoff, `config.IK_BASE_STANDOFF_MM` = 625 mm, instead of tamp's 700 mm (`core.rhino_walkable_ground.default_base_frame_for_bar` takes the steps itself, because `derive_seed_base` has no standoff argument): the base stands that standoff **behind** the bar and **faces along the average anchor-joint insertion direction** (the way the bar is pushed to mate), which removes the left/right side ambiguity. That average now covers **both** male and ground joints, discards near-vertical axes, and detects the case where a bar's two anchors cancel, falling back to the open side of the bar instead of to a noise direction (`core.rhino_walkable_ground.resolve_bar_heading`; see `docs/coordinate_conventions.md` §7). It's drawn as a base-frame marker + a **half-transparent ghost robot** standing on that base. The ground ids + base position are printed. Then it asks: *change the assignment?*
  2. **Re-assign** (only if you answer Yes). Select the WalkableGround brep(s) you want (multiple allowed), Enter to confirm. That set **overwrites** the bar's assignment (saved to user-text), and it loops back to step 1 to re-visualize. Answer No / Esc at step 1 to finish.
- If a bar has no assignment yet, the nearest ground(s) are auto-assigned + saved first so step 1 always has something to show.
- The ghost robot is FK-only (no PyBullet needed): its link and tool meshes are copied once at the home pose (`core.ik_viz.robot_meshes` of the robot alone, `core.process_display.robot_scene`) and rendered translucent via `core.dynamic_preview.mesh_preview` — the same style as the IK base-sampling ghost — rigidly placed on each computed base frame. Loading the robot URDF on first use can take a moment.
- Auto-assignment also runs on entry to RSIKKeyframe, RSIKKeyframeAll, RSUpdatePreview and RSExportProcess, so this command is for inspecting/correcting a specific bar. On the RSDesign toolbar.

### RSIKMaintenance (`rs_ik_maintenance.py`)

- One button for IK upkeep. It asks first: **CheckIK** (Enter), **ClearOneBar**, **ClearAllBars**.
  The two Clear modes are RSClearIKKeyframe / RSClearIKKeyframeAll, unchanged (next section).
- **Why a check is needed.** A saved keyframe is only joint angles and a base frame; nothing
  records what it was solved against. When a joint or a bar moves, the walkable ground changes
  height, or another bar's IK changes (a support robot now standing where this robot's arm goes),
  the old keyframe silently stops fitting — and RSIKKeyframeAll skips "already solved" bars.
- **What CheckIK does** (the planning worlds are built on first use; nothing to start by hand):
  1. Reads the document as a process, fresh (`core.process_source`, the read RSExportProcess does),
     so a moved joint moves the targets the saved poses are checked against.
  2. **Reach**: the core's plan check B15 compares every saved pose — the assembly robot's and the
     support robots' — with the flange targets the tools give today, and names the worst miss
     (`core.ik_status`, the same STALE IK that RSExportProcess and RSIKKeyframeAll report).
  3. **Collision**: every pose of the bar in the process (approach, assembled, hold, retreat, home,
     and the releases after it; `core.plan_steps`) is checked on the robots' planning worlds
     (`process_planning.scene_collisions`, the viewers' CheckCollision) — with the bars built so
     far and the support robots where the schedule has them, so another bar's changed hold shows
     up here. A collision at a release step is charged to the held bar's support keyframe.
  4. **Wrist 1 against its own tool**: on the assembly robot's approach, assembled and retreat poses,
     each arm's wrist 1 should stay `config.OWN_TOOL_MIN_GAP_M` (1.0 mm, as PyBullet measures it)
     from the tool on that arm (`process_planning.bar_own_tool_gaps`). These three cover every pose of
     the bar's J and R actions: each movement starts where the one before ended. A bar under it
     needs recalculation, as a collision: the lab monitor found contact at such a pose. It is listed
     (`assembly: wrist 1 too close to its tool at assembled: right wrist 1 is 0.46 mm from its tool
     (needs 1.0 mm)`), painted red (`config.COLLISION_COLOR`, `255, 40, 40`) instead of amber, and
     offered for cleaning; re-solve it (RSIKKeyframe > InspectCandidates > ResolveCollision), or roll
     the tool on the bar.
  5. **Ground and grasp**: the saved base more than 10 mm / 3° off the walkable ground under it; a
     support keyframe whose robot is not the one today's hold plan gives the bar to, or whose grasp
     is more than 1 mm / 0.5° off the bar's centre line.
  6. **Missing**: a bar with no assembly keyframe, or one today's hold plan holds with no support
     keyframe, is listed as "no IK yet" and painted the IK-failed pink
     (`rhino_bar_registry.COLOR_FAILED`, `230, 115, 150`). The bars that need recalculation are
     painted amber. On a bar with several flags the order is pink, then amber, then red on top
     (`ik_check.flag_colours`). Every painted bar is selected.
  7. **Base tolerance** (always, a few seconds per bar; Esc skips the bars left):
     for every bar whose saved IK passed 1-6, how far Cindy's base may miss its saved spot before
     the saved approach, assembled and retreat keyframes (the bar held) come within
     `config.BASE_NUDGE_CLEARANCE_M` (1 mm, as ResolveCollision) of something or leave their IK
     branch. Keyframes only: the straight insert and retreat motions between them are not checked.
     It moves the base along the six pure directions (forward, back, left, right, turning either
     way) and 32 more spread between them, scaled by the drive's error
     (`config.BASE_TOLERANCE_SIGMA`, one sigma = 10 mm, 10 mm, 1.5°), and at each moved base follows
     the saved branch with ResolveCollision's probe (`base_nudge.ChainProbe`; the home pose is
     checked too, as the monitor sees it (`process_planning.home_check`); the walkable ground is not). The answer is the smallest radius over the
     directions, to 0.1 sigma, capped at 3 sigma (`core.base_tolerance.certify`; 39 to about 100
     bases per bar, 5 to 10 s: each pose's scene is synced once and only Cindy is moved in it; between the spread directions a flat limit can be overstated by about 10 %). Printed per bar, e.g. `B52 (step 12): 0.2 sigma (2 mm, or 0.3 deg
     turning in place); just outside it, at -3 mm forward, +1 mm left, turned +0.0 deg: assembled (M2):
     right_ur_arm_forearm_link x B52 (0.6 mm)`;
     bars under `config.BASE_TOLERANCE_WARN_SIGMA` (2 sigma) are named at the end. Nothing is
     painted or cleaned for it.
  8. Asks **Keep** (Enter) / **CleanAll** / **CleanSelected** (pick bars among the amber and red
     ones), then the usual three erase toggles. Pink-only bars are not offered.
- Rule and tolerances: `core/ik_check.py`, `config.IK_CHECK_*`, `config.OWN_TOOL_MIN_GAP_M`. The amber, red
  and pink stay until the next CheckIK (which puts back what it painted over), RSUpdatePreview or
  RSClearColorPreview.

### RSClearIKKeyframe (`rs_clear_ik_keyframe.py`) / RSClearIKKeyframeAll (`rs_clear_ik_keyframe_all.py`)

- **No button of their own any more**: RSIKMaintenance › ClearOneBar / ClearAllBars runs them.
  Both can still be typed (RSRegisterAliases).
- **Scope first**: `rs_clear_ik_keyframe.py` picks ONE bar; `rs_clear_ik_keyframe_all.py`
  targets EVERY registered bar; RSIKMaintenance's CleanAll / CleanSelected pass the bars its
  check flagged.
- **Then what to erase**: a three-toggle command-line prompt (`rs.GetBoolean`), all defaulting to **Erase**:
  - **Keyframe** — the approach/assembled/retreat per-arm configs (`KEY_ASSEMBLY_IK_APPROACH` / `IK_ASSEMBLED` / `IK_RETREAT`, the M1–M3 results).
  - **BasePosition** — the mobile base frame (`KEY_ASSEMBLY_BASE_FRAME`).
  - **Support** — the support robot's hold keyframe (robot, base, grasp, approach + held configs).
  - Untick one to keep it — e.g. keep the base to re-solve at the same spot (RSIKKeyframe's "reuse saved base" path), or keep the keyframe and drop only the base. All unticked = nothing to do.
- Every scope shares `clear_ik(all_bars, bar_ids=None)`; the underlying helpers are `rhino_bar_registry.clear_assembly_ik_keyframe(bar_oid, clear_keyframe=..., clear_base_frame=...)` and `clear_support_ik_keyframe(bar_oid)`.
- The legacy `ik_assembly` blob bundles base + configs and can't be split, so it is removed whenever **either** of the first two toggles is on; the authoritative split keys carry whatever is kept. M4's home config is a constant (`config.HOME_CONF_*`), not stored per bar, so it is left untouched.
- Only edits user-text on the bar curves — no PyBullet required.

### RSClearPreview (`rs_clear_preview.py`)

- The IK and plan previews draw the robots, tools, bars and joints as real mesh objects on the
  "MANAGED Scaffolding › IK Cache" sub-layers, and hide some of them (the mesh set not shown, and
  bars not built yet at the step shown). Until 2026-10 the preview's clean-up used Rhino's plain
  delete, which refuses hidden objects, so every clear left those meshes in the file
  (27,013 of them in `261008_2ModulesDemo.3dm`, 267 MB).
- Deletes, hidden or not: everything on IK Cache and its sub-layers, Base Frame Preview, Base
  Guide Preview, the old `IKSupportPreview` / `IKPineapplePreview` layers, and the groups the base
  markers leave empty. Ends any open preview session first and forgets the preview cache, so the
  next preview bakes once, as after opening a file.
- Keeps every design object (bars, joints, tools, walkable ground, obstacles) and the MoCap marker
  labels; colours are RSClearColorPreview's job. Collision checks are unaffected: PyBullet keeps its
  own copy of the bodies.
- Not recorded for Undo, so the removed meshes do not stay in memory. Save afterwards to shrink the file.

### RSReadMoCapBar (`rs_read_mocap_bar.py`)

- Reads one OptiTrack rigid body's marker set and bakes points in Rhino.
- **Older 4-marker bar rig only.** It requires exactly 4 markers forming two pairs 70–90 mm
  apart. A bar carrying `T20_MoCap` joints (48.3 mm pairs, usually 8 markers) is rejected.

### RSAlignModelThreeBars (`rs_align_model_three_bars.py`)

- Fits model bars to three mocap bars and applies a rigid transform to managed geometry.
- **Older 4-marker bar rig only.** It treats the line between the two pair centres as the bar
  axis. On `T20_MoCap` joints the pair centre sits 25.5 mm off the axis, so it would fit the
  bar 25.5 mm off; do not use it for MoCap-joint bars.

### RSCheckMoCapLayout (`rs_check_mocap_layout.py`)

- Motive tells tracked bars apart only by the shape their marker spheres form. This compares
  every bar carrying MoCap joints with every other one and flags the look-alikes: two bars whose
  spheres can be laid onto each other by moving and turning one bar, with every sphere within
  the tolerance asked at the prompt (`config.MOCAP_SIMILAR_TOL_MM`, 5 mm). The same placement
  turned end for end counts; a mirror image does not (a bar cannot become its mirror); bars with
  different marker counts are not compared. Rule: `core/mocap_similarity.py`, built on
  `mocap_layout_check.match`.
- Also flags, in dark red, every bar the export would refuse (its own layout fits itself in two
  poses), at the export's own 2 mm tolerance — so the problem shows up before RSExportProcess
  stops on it.
- Each group of look-alikes gets its own colour (bar centre-line, tube and MoCap joints), every
  flagged object is left selected, and the command line says how each pair matches, e.g.
  `B22 = B20 end for end, within 0.4 mm`. Fix one bar of a group by moving or turning a MoCap
  joint, then run it again.
- Marker positions come from the placed MoCap blocks and the spheres recorded on the block
  (RSDefineJointHalf), each in its own bar frame — the numbers RSExportPrefab writes. A bar with
  an unrecorded MoCap block is left out and named.
- Changes nothing but colours. The next run puts back what this one painted over (unless
  something else repainted it since); RSClearColorPreview clears them too.

### RSImportScaffoldJSON (`rs_import_scaffold_json.py`)

> **Not re-tested** since the 2026-10 joint-naming refactor; the command prints a note at
> start (recorded in `todos.md`). The same holds for RSExportScaffoldJSON.

- Reads a `node_list` / `rod_list` / `coupler_list` layout JSON (e.g. `large_scaffold.json`, produced by the upstream stability/layout generator) and bakes **one registered bar per rod** — same registration RSCreateBar does (`bar_type` / `bar_id` / `bar_guid` / `bar_seq` user text, object name, centerline layer, tube preview).
- `bar_id` is set to **`B<rod_id>`** so the Rhino id reads the same as the rod id. The rod id is *also* written to the `rod_id` user-text key, which is what the export reads — so RSReorderBarID renumbering `bar_id`, or a copy/paste making `ensure_bar_id` re-issue one, cannot break the correspondence.
- Assembly sequence (`bar_seq` 1..N) follows `layer_id` then `rod_id`, i.e. bottom-up. This is what decides joint roles later: RSJointPlace gives the earlier bar of a pair the female half.
- **Nothing in the source file is dropped.** Per-rod fields (`layer_id`, `grounded`, `end_node_ids`, the as-imported endpoint positions, and any field this schema doesn't model) go on the bar curve as user text; `coupler_list`, node-level extras and top-level extras go into **document** user text. Each bar also gets a `rod_coupled_rod_ids` list denormalised from `coupler_list`, as a design-time convenience.
- Warns if the document is not in millimetres (the JSON and every joint constant are mm).
- If the document already contains imported bars, it offers to delete them **with** their joints and robotic tools before re-importing, or to cancel and leave the document untouched.
- Prints a summary: bars created, bars per `layer_id`, grounded count, and any rod skipped as degenerate.

### RSExportScaffoldJSON (`rs_export_scaffold_json.py`)

- The inverse of RSImportScaffoldJSON: rebuilds `node_list` / `rod_list` / `coupler_list` from the **current** bar geometry and writes the same schema. With nothing moved, the output is identical to the input file.
- **Nodes follow the geometry.** In the source file rods meet exactly at shared nodes; a buildable model can't, because each joint holds its two bars apart by the pair's contact distance. So a source node whose incident bar ends have been pulled apart is split into one node per distinct position — the original `node_id` stays with the lowest-numbered rod, the others get fresh ids past the top of the original range. Rod-to-rod connectivity is unaffected: it lives in `coupler_list`, not in shared node ids.
- A curve reversed in Rhino still gets its `end_node_ids` on the right physical ends — the as-imported endpoint positions are used to detect the flip.
- `coupler_list` is the imported list **merged with** any additional pairs discovered from joint blocks placed since (`parent_bar_id` / `connected_bar_id` on the female/male instances), so joints added in Rhino appear as new couplers. Ground joints are skipped — they anchor a bar to the ground, not to another rod. Couplers whose rods no longer exist are dropped, and both changes are printed.
- Bars drawn in Rhino without imported rod data are exported too, with freshly minted rod ids, `layer_id` 0 and `grounded` false; they are listed in the summary so the defaults are visible.
- Prints a pre-export sanity report: a histogram of the actual centerline gap for every coupled pair (pairs still at < 1 mm have no joint fitted yet), and any *uncoupled* pair closer than two bar radii, whose tubes therefore overlap.
- Shared round-trip logic lives in `scripts/core/scaffold_json.py` (pure Python, covered by `tests/test_scaffold_json.py`).

### RSSetRodLayer (`rs_set_rod_layer.py`)

- Select bars — centerlines or tube previews, either works — and give them a `layer_id`.
- `layer_id 0` also sets `grounded` **true**; any other value sets it **false**. The two fields are not independent, so there is one prompt, not two.
- Both values are written as user-text and go straight into `rod_list` on the next RSExportScaffoldJSON. Bars that were never given a layer export as `layer_id` 0 / `grounded` false — see the RSExportScaffoldJSON notes above.

### RSRegisterAliases (`register_command_aliases.py`)

Makes every toolbar command **typeable at the Rhino command line**, which is usually faster than finding its button.

- Rhino macros normally only run when their button is clicked. This walks every `<macro_item>` in `scaffolding_toolbar.rui` and registers a command *alias* whose name is the macro's `<text>` (e.g. `RSJointEdit`) and whose expansion is that macro's `<script>` line.
- Aliases live in Rhino's **per-user settings**, not in the `.rui`, so this is a per-machine step. They persist across Rhino sessions.
- Run it **once per machine**, and again whenever the macros change — it is idempotent, replacing an alias of the same name.
- After running it, type the first few letters (`RSJoint…`) and let Rhino autocomplete.
- Because the alias name comes from the macro's `<text>`, **renaming a macro's `<text>` renames its alias**. Anything decorative added there (a suffix marking a right-click companion, for instance) becomes part of the typed name and breaks it.

## Manual macro pattern

If a toolbar button is missing, run the script directly in Rhino ScriptEditor:

```text
! _-ScriptEditor _R "rs_<name>.py"
```

Rhino resolves filenames through Search Paths, so `<repo>/scripts` must be added.

Every macro is also registered as a typeable command alias by **RSRegisterAliases** (above); if
typing a command name does nothing, that script has not been run on this machine yet.

## Toolbar tab icons

The little picture on each toolbar *tab* (RSDesign, RSSetup, RSMoCap,
RSStability) is not a file reference — Rhino stores icons **inside** the
`.rui` as three base64 PNG sprite sheets (16 / 24 / 32 px cells). A
`<tool_bar bitmap_id="…">` attribute points at a cell; without it the tab
renders blank.

Source icons live in [`icon/`](../icon/) as `icon_<Toolbar>.png` (e.g.
`icon/icon_RSDesign.png`), one 48×48 RGBA PNG per toolbar, matched to the
toolbar by name. To (re)pack them into the `.rui`:

```bash
python scripts/apply_toolbar_icons.py            # apply
python scripts/apply_toolbar_icons.py --check    # report only, write nothing
```

The script downsamples each icon to the three sizes (source PNGs may be any
square 8-bit RGBA size — the current set is 355×355), rebuilds the
`<bitmaps>` block, and sets `bitmap_id` on each matching toolbar; it is
idempotent (guids are derived from the toolbar name) and touches nothing
else in the file. To add an icon for a new toolbar, drop
`icon/icon_<Name>.png` and re-run it.

Because the icons live *inside* the `.rui`, a user only has to **open**
`scaffolding_toolbar.rui` in Rhino to get the tabs — there is no per-user
icon step and no Rhino "on open" hook to install; the committed `.rui`
already carries the sheets.

### Keep it packed automatically (pre-commit hook)

So no one has to remember to re-run the packer, a tracked git hook at
[`.githooks/pre-commit`](../.githooks/pre-commit) re-packs the icons and
re-stages the `.rui` whenever a commit touches `icon/*.png`,
`scaffolding_toolbar.rui`, or the packer itself. Then the workflow is just:
edit the PNG, commit. Enable it once per clone (it finds the `py` launcher
on Windows automatically, and is a no-op for unrelated commits):

```bash
git config core.hooksPath .githooks
```

It also self-heals the "Rhino stripped the `<bitmaps>` block on save" case
below: the next commit repacks the sheets before they can be lost.

**Rhino overwrites `.rui` files it has loaded.** Whenever Rhino saves the
UI layout it re-serialises the whole file from memory and drops the
`<bitmaps>` block, blanking the tabs again. If that happens, close Rhino
(or unload the toolbar) and re-run the script.

## Maintenance rule

When adding, renaming, or removing a Rhino entrypoint script:

1. Update `scaffolding_toolbar.rui`.
2. Update this file.
3. Keep install and quickstart wording in `README.md` aligned.
4. If you add or rename a *toolbar* (not just a button), add a matching
   `icon/icon_<Toolbar>.png`. With the `.githooks` pre-commit hook enabled
   (`git config core.hooksPath .githooks`) the icon is packed into the `.rui`
   on your next commit automatically; otherwise re-run
   `python scripts/apply_toolbar_icons.py` by hand.
