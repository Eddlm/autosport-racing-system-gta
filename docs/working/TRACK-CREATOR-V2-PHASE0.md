# Track Creator V2 — Phase 0 discussion record

Status: **Phase 0, in discussion. Nothing decided past what this file records; no code
exists.** V1 is canon and stays untouched. This file is the shared memory of the
discussion — settled rulings, open forks, verified facts — so nothing is lost between
sessions. Owner of all rulings: the user (he); the agent records and probes.

## The idea in one paragraph

The creator's route source of truth becomes a sparse anchor list (uniform ~10 m
anchors). One generator expands anchors into the dense ~1 m route the racers already
read. The editor drags any anchor with live, local regeneration of the flanking
segments. The track file stores anchors only — ~10x smaller XMLs. V1 (current creator,
dense files) remains canon; V2 is a strictly parallel alternative path.

## Settled rulings

1. **Anchor model = decimation (option A), not aimed points (option B).** Reason (his):
  the current workflow applies short sections in corners and enormous single sections
  on straights, so apply-point granularity would be "all over the place". Uniform
  every-10th-node anchors trade some length control for a lot of curvature control,
  with consistent rules — and shrink the files.
2. **One generator, two callers (creator preview and loader).** His words:
  "regeneration has to be the same code, to ensure this". No second expansion path
  may ever exist.
3. **Z law: raycast first.** The generator's default is per-node downward ground
  raycast (as today). Interpolated Z (3D Bézier between anchors) is deferred until the
  core proves itself — then it arrives as a *parameter of the same generator*, not a
  fork. The existing Sprint gate already is that boolean: holding Sprint skips the
  snap and the section keeps interpolated heights — he uses that deliberately on
  uneven terrain/jumps where raycasts give noisy data. The V2 generator inherits this
  gate.
4. **Widths: interpolate** between anchor widths for the generated nodes.
5. **File format: sparse anchors**, `<Data Version="2">`-style root attribute as the
  STRICT detector (no spacing heuristics). Old dense files load untouched. Each format
  has exactly one writer: V1 creator writes dense, V2 creator writes sparse.
6. **Strict quarantine.** V2 creator can only create/edit V2 tracks; V1 tracks never
  enter it (no import, no upgrade path as a feature). His words: "V2 can only touch V2
  tracks, V1 can only touch V1 tracks". Consequence: the shipped dense tracks are
  permanently V1, permanently non-editable in-game; wanting an old track in the editor
  means redrawing it in V2. Decimation machinery still gets built as a dev/test tool
  (round-trip test), never as an in-game feature.
7. **Creator setting**: one ini key picks which creator the menu entry opens. It gates
  the entry point only — the loader reads both formats regardless, and editing access
  is a property of the track's format, not of the setting.
8. **Creation workflow, start line**: the start line becomes the FIRST 10-node
  section — straight, 10 m, node 0 at the aim along camera forward, anchors at 0 and
  10. Dissolves today's 1 m direction-stub wart, aligns the global lattice from node 0,
  makes `ComputeTrackStartInfo`'s ±5-node heading read exact. (His idea, agent
  endorsed.)
9. **Creation workflow, preview**: long Bézier aiming guide as today; every 10th
  preview node painted as draggable (he picked "V1 with painted tenths" — see OPEN 1
  for the unresolved consequence).
10. **Apply = undershoot to the lattice**: the applied section ends at the lattice
    point at-or-before the aim point; the track never reaches past the crosshair.

## Settled rulings (arc reframe, 2026-12-01 — SUPERSEDES the Bézier-based workflow rulings 9–10 where they conflict)

11. **Curve family = circular arcs (biarcs), not Béziers.** One span = ONE BIARC: two
    circular arcs joined at a math-chosen interior point where their tangents match
    (G1). Span fully determined by its two anchors WITH STORED DIRECTIONS (d′). The
    biarc is the CNC toolpath standard; "arc spline" is the literature name for a
    chained-arc route.
12. **Anchor format = position + direction (d′, the Hermite shape).** A span needs
    two points and their directions; storing ONE direction PER ANCHOR (not one control
    per span) gives: drag an anchor → exactly its 2 flanking spans regenerate, no
    cascade, no kink, no derivation. Directions are V1-heuristic-synthesized at
    creation then frozen as data. Editing = two grab types per anchor (point drag,
    direction drag). Fork 5 resolved: {a kinks, b chord, c cubic, d per-span
    controls} → **d′**.
13. **Analytic fill-in**: biarc geometry is closed-form — node placement is arithmetic
    (angle steps along arcs), not iterative search. The V1 stepper (±0.001 m search,
    200-try/400-step caps) is deleted from V2. WORDING CORRECTED 2026-12-01 (scouts):
    at CREATION each span is 10 intervals × ~1.000 m because anchors are born ~10 m
    apart; under EDITING spacing is emergent (ruling 16 is the law — the LATTICE is
    exact, the metre is approximate). "Exact 1.000 m always" was never implementable
    alongside ruling 15.
14. **Open fork 1 (canonicalization) DISSOLVED by the reframe** — there is no long
    Bézier; each apply previews one biarc and commits exactly it. Drawn == saved ==
    loaded by construction. (Kept provisional until his post-reading confirmation.)
15. **One apply = one 10-interval span** (working assumption for reliability focus;
    multi-span applies are a workflow dial, NOT a correctness dial — every span obeys
    the law independently, undershoot = ragged partial span simply not laid).
16. **Lattice law inverted**: under V2 the LATTICE is the law and spacing is emergent
    — a span is exactly 10 intervals, always; spacing ≈ 1 m because anchors are born
    ~10 m apart and dragged anchors degrade it only locally (soft law; re-decimation
    "option c" deferred).
17. **Two-section biarc (joint pinned to the middle anchor) REJECTED**: a chain of
    single arcs can have free anchors, stored directions, OR smooth joints — pick
    two. Pinning the joint to the lattice sacrifices anchor freedom (his key
    requirement: dragging with the rest accommodating, no sharp corners). Intra-span
    biarc keeps all three; gentle spans degenerate to the two-section look anyway.
18. **First span (start line) is a complete biarc** — anchor 0 + synthesized
    direction (camera forward) + anchor 10, all stored, no special case after
    creation. Colinear degenerate case = straight span (radius ∞), must fall out of
    the formulas gracefully, not wobble.
19. **Minimum storage, maximum derivation** (his north-star ruling). ⚠️ UNDER
    REVISION 2026-12-01 (both scouts, verified in code): GTA streams collision around
    the player/camera, and `GenerateRouteInfo()` runs BEFORE the teleport to
    `RouteNodes[0]` (TrackLoader.cs:150 vs :157), so load-time raycasts CANNOT see
    most of a long route — "Z is never stored" is physically impossible for the load
    path. Likely revision (HIS CALL PENDING): per-anchor Z IS stored (seeding the
    biarc's height chord), node Z interpolates (the 3D biarc — the deferred mode
    becomes the load law), raycast remains the CREATION-time law and an optional
    refinement where the world is streamed. POC 1 (re-derive Z on a stripped shipped
    track) decides empirically — ⚠️ ANSWERED 2026-12-02: yes, Z must be stored; node Z
    interpolated linearly between anchors erases crests and invents lips (numbers in
    TRACK-CREATOR-V2-PLAN.md POC 1). Ruling 19's "Z is never stored" is superseded at node
    level; the pending choice is only the storage density. Original text kept below for the record:
    The file stores
    ONLY author intent: per anchor — position, direction, width. Everything else is
    derived at load by the generator: the biarc (joint rule = fixed constant IN CODE,
    so spans need no stored joint/radii; turn sign falls out of the geometry), the
    1.000 m node lattice, and every node's Z (load-time raycast, staggered — Z is
    never stored). Consequence accepted: changing the joint rule in code reshapes
    every V2 track on next load; the escape hatch for that is a format Version bump,
    not per-span cached numbers. Debug rule: load logs each span's two radii —
    derived data in the LOG, never in the file.

## Open forks (not settled)

0. **Arc reframe CONFIRMED?** He is reading up on biarcs. The joint-placement rule:
   a biarc is a one-parameter family, so "the span is determined by its anchors" means
   determined BY THE RULE — pick the rule (taste), then it is a fixed constant in code
   (ruling 19) and spans need no stored joint. The pick itself is still open
   (equal-chord split vs minimize-curvature-jump; scout 2 flags it as a physics
   parameter — every corner radius, hence every corner speed, rides on it).

1. **Canonicalization — the sharp open point (he will tackle it).** Ruling 9 commits
   the LONG single Bézier (V1-similar), but the saved anchors regenerate through
   CHAINED short Béziers — not identical to the long curve. So the first save would
   silently change the track once ("canonicalize"). Two candidate resolutions:
   - **a) Accept one-time canonicalization** at first save; every load/edit after is
     chained; measure the drift with the round-trip test and if it's tiny, live with
     it.
   - **b) Canonicalize at apply** (agent's lean): the moment Attack is hit, the
     committed nodes ARE the chained regeneration output; the long Bézier stays a
     faint on-screen aiming guide only. Drawn == saved == loaded from the first apply.
   His earlier "same code" ruling is the argument for b; a is simpler if the measured
   delta is negligible. Decision wants the round-trip NUMBER first.
2. **Edit interaction — when does dragging happen?** Live during creation (some
   modifier to grab an anchor against the crowded Attack/Aim/weapon-cycle controls)
   vs. a distinct edit step after the sketch. Last big workflow fork, unaddressed.
3. **Anchor pitch: constant 10 or a knob** (offroad might want 5). Undiscussed.
4. **Post-reload editability detail**: V2 reopen-edit is agreed for V2 tracks; the
   exact menu flow for "edit an existing V2 track" vs "create new" is undiscussed.

## Verified facts (grounding, from code reads 2026-12-01)

- Current creator = `AutosportRacingSystem.TrackCreator.cs` (414 lines), no control
  layer: `GenerateBezier` bakes ~1 m points straight into `RouteNodes`, aimed points
  are discarded. Create-only, no reopen (docs/FEATURES.md:134 says so).
- The Z-snap raycast lives INSIDE `GenerateBezier` (down 2 m→30 m probe, `Map` only,
  skipped when Sprint held). Sprint sections therefore already ARE interpolated-Z
  routes in miniature — evidence the deferred mode is drivable.
- Preview length scales with aim distance: one Bézier last-node→aim at ~1 m spacing;
  aim farther = more nodes. Spacing targets 1 m ±1 mm but the step search has 200-try
  and 400-step caps, so pitch can drift — "every 10th INDEX" (agreed) is not exactly
  "every 10 m".
- Start placement today: node 0 at aim + a second node 1 m behind (direction stub),
  chevron drawn along `FreeCamRide.ForwardVector`.
- `TrackRepository.ComputeTrackStartInfo` reads nodes ±5 assuming ~1 m spacing —
  sparse files MUST be expanded at the very front of the load pipeline, before ANY
  consumer. `TrackLoader.cs:301` (point-to-point check) is distance-based, safe.
- Consumers audit: direct index-offset `RouteNodes[...]` reads are creator
  tail-append logic + the two above; full audit of TrackLoader's 19 uses = Phase 1
  homework.
- Shipped dense XMLs: 110 KB (`Horsetrack`) to 473 KB (`Around Grapeseed 2`), nearly
  all `<Point>` elements. Sparse ≈ 10x cut → ~11–47 KB.
- Load-time raycast burst is the price of ruling 3: a ~5,000-node track pays its
  raycasts in a burst at load (today they're spread across the drawing session).
  Needs staggering (a few hundred/tick, ~half a second) inside the existing
  menu-to-grid dead time.

## Phase 1 plan (his staging, adopted 2026-12-01 — supersedes the agent's offline-first staging)

**Principle: feel kills the design before math does — the riskiest experiment goes
first.** Verification ceremony (glm-designed tests, round-trip measurement) is built
against the FROZEN law after feel-lock, not against the draft.

- **Stage A — the toggle.** The creator ini key (ruling 7): menu entry opens V1 or V2
  creator. V1 canon untouched in every stage.
- **Stage 1 — the drawing experience (no saving at all).** Draft biarc generator
  (pure math, informally checked only — no test ceremony on a draft law) wired into a
  minimal V2 creator behind the toggle: start-line span, aim preview with painted
  tenths, apply = one span, undershoot. No file format, no save, no load — sessions
  are ephemeral. Iterate on the drawing feel until easy to work with (his drives are
  the only judge). The interaction layer (what grabs vs Attack/Aim/weapon-cycle) is
  decided HERE, by hand.
- **Stage 2 — anchor editing.** Grab an anchor, point-drag, two-span reconciliation,
  apex table rebuild on release. Iterate likewise. Direction-drag handles after
  point-drag works.
- **Stage 3 — save/load against the frozen law.** Sparse format (Version="2" strict
  detection), expansion at the front of the load pipeline, staggered Z-raycast,
  round-trip dev tool, full TrackLoader consumer audit, the different-model test
  ceremony, reopen-V2-track menu flow.
- Draft-law clause: the joint-placement rule and any UX-driven shape may change
  during stages 1–2; nothing downstream may be built on the draft until feel-lock.


- **Round-trip test (the keystone)**: dense track → decimate to anchors → regenerate →
  compare node-by-node. `Offroad Hardcore` is the victim (crests for Z, tight corners
  for XY re-fit error). The XY delta answers OPEN 1; the Z delta should be ~zero
  under raycast law.
- Full TrackLoader `RouteNodes[` consumer audit (spacing assumptions).
- Whether apex/lane/brake chains assume ~1 m spacing quantitatively (node-count
  lookaheads) — expected moot since regeneration preserves the ~1 m law.
- Format-detection negative tests (dense file without attribute, sparse with).
