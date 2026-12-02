# Track Creator V2 — apex rendering (single-source apex info)

Status: **IMPLEMENTED (Items 1, 2, 3, 4, 6) — build 0.9.0.2196, commits `ac7459d`,
`636f046`, `3196d86`, `4301b7e`, `0954afe`, `1c56228`; Item 5 deferred on measured cost;
awaiting the in-game drive.**
(2026-12-02). Plan reviewed by GLM 5.3-flash (deleg_89de9929, deleg_18d8b3db, deleg_0360e409).
Build 0.9.0.2195 folds the last review: the creator signs its table from the **file's own
quantised anchors** (4-dp positions, 6-dp directions, whole-metre widths) so a MISMATCH is a real
divergence instead of 4-decimal noise through a nearly-degenerate circumradius; the table is
refreshed at save so a mid-drag save cannot compare stale numbers; sprint chevrons take the pass's
own point-to-point verdict instead of the raced route's global; the table is stored whole (no
scrub) so the proof's counts always agree.
`src/TrackLoader.cs` (2,021), `src/TrackVisuals.cs` (280), `src/DataStructures.cs`
(`CornerPoint` :381), `src/AutosportRacingSystem.cs` (4,513),
`src/AutosportRacingSystem.TrackCreator.cs` (V1 precedent).
Release context: next tag `0.9.1`; this and POC 1 (Z interpolation answer) gate it.

## The requirement, in his words

The creator must generate **the exact same apex info the live race uses** —
"that means it needs to run the exact same code for it."

Two separable halves: **same code** (one entry point, no V2 fork of the apex logic) and
**same input** — today the two sides feed the pass different Z, see §The one real divergence.

## Scope and non-goals

In scope:

1. The creator runs the **same** apex/geometry pass the race runs, on commit.
2. It renders the resulting apex markers using the **same** marker code the race uses.
3. A save-time proof that creator corners == corners of the track as loaded for racing.
4. An offline harness that proves (3) without the game.

Not in scope, each with its reason:

- **Per-racer learned values** (brake factor, corner-speed offset, crest ceiling) — these live
  on a `Racer` (`Racer.BrakeFactorForApex` :435, `CornerSpeedOffsetFor`, `CrestCeilingAt`), and
  the creator runs after `CleanRacers` (`AutosportRacingSystem.cs:1985-2000`), so no `Racer`
  exists. The overlay shows racer-independent facts only (apex index, radius).
- **Live apex during a drag** — see §Cadence; not affordable and not needed.
- **Surface-grip parity** — the creator's probe environment is not the race's. The pass runs
  `surfaceProbe:false`, and `CornerSignature` is **already grip-free** (verified: `Speed` is
  `sqrt(9.81 × DetectedRadius)`, `TrackLoader.cs:1653`; `SurfaceGrip` is set on the corner at
  :1650 but never serialised into the signature at :490-510). Do **not** extend the signature
  with grip — this plan's first draft said to, and the review was right to reverse it.
- **Fixing `Racer`'s unguarded `TrackPoints[...]` indexers** (`Racer.cs:3193-3200` `TrackTurnSign`,
  `CornerOutsideSign` region) — a real pre-existing hazard, but no `Racer` exists in creator
  mode, so it is not this feature's risk. Log it and leave it.

## The one real divergence (why "same code" alone is not enough)

Verified facts:

- The **creator** snaps every committed node to the ground by raycast
  (`SnapV2SpanToGround` `TrackCreatorV2.cs:554`, called from `CommitV2Span` :595) but stores only
  **anchor** Z.
- The **loader** raycasts nothing: node Z is linear between the stored anchor Zs
  (`ExpandAnchors` `TrackLoader.cs:1057-1112`; the "no raycast budget here" comment at
  :1047-1049 is the design record).
- X/Y are identical by construction (same `BiarcGenerator.Solve` both sides; `tools/v2roundtrip`
  proves per-span counts identical and drift ≤ 0.25 mm).
- Z is **not** used by `Angle` or any radius (the geometry windows flatten Z:
  `left.Z = 0` / `forward.Z = 0`, `TrackLoader.cs:349-351`; `Circumradius3D` reduces to 2D).
  Z **is** used by `CrestDipRadius` (:357-361), `BuildVerticalFeatures`/`AssignBumpNodes`, and
  `MoveEntrancesForFeatures` (:1028-1032) — which **moves `StartNode`/`EntranceNodes`**. So a
  Z difference can change corner *indices*, i.e. the apex info itself.

**Therefore the apex pass runs on a parity lattice**: anchors expanded with the loader's own
`ExpandAnchors`, Z interpolated — while the drawn lattice stays raycast-snapped. Drawing is
untouched; the overlay shows what racing will see.

**Parity is tolerance-based, not bit-identical** (~0.1 mm) for three verified reasons: the save
quantises anchors to 4 decimals (`TrackFile.cs:117-119`), the loader's span-end Z is a float sum
(`BiarcGenerator.cs:116`), and span-end X/Y come from arc trig re-solve rather than the pinned
anchor. `CornerSignature`'s `0.###` formatting absorbs that except at a knife-edge bump/crest —
which is exactly what the save-time proof exists to catch. Do not chase bit-identity.

⚠️ LIMIT OF THAT PROOF (measured 2026-12-02, Chi2): the creator's side of the comparison is
built through `ExpandAnchors` (`TrackCreatorV2.cs:584`), the same interpolated lattice the
loader uses, so a MATCH proves the file round-trips exactly — it says nothing about whether the
interpolated Z matches the ground. Parity passing is necessary, never sufficient; terrain
fidelity is only ever measured by the save-time Z-confidence raycasts.

⚠️ RETRACTED 2026-12-02 (POC 1, measured). The earlier reading — his save-time Z-confidence
lines at "worst 0.00 m … good" — held only for his test tracks, and those are gently sloped
(Z spread: TESTV2 0.01 m, Shortie 0.81 m, SoffShort 2.98 m). On real terrain the same chord law
errs p95 0.24–0.96 m and p99 0.5–1.7 m at his own anchor spacing, and because node Z is exactly
linear in node index (`BiarcGenerator.cs:116`) it erases every crest inside a span longer than
the ±8-node window and turns every anchor joint into a candidate lip. The offset is NOT
invisible: per-track counts (crests lost/invented, fake lips) are in the plan's POC 1 entry.

## Shared plumbing (do this first — everything else is cheap afterwards)

1. **One entry, both callers.** `TrackLoader.GenerateRouteInfo()` is already `public static`
   (`:299`) → add `bool surfaceProbe = true`; gate `AssignSurfaceGrip()` (:315) **and**
   `LogSurfaceAtApexes()` (:318 — it calls `GroundGripAt` per corner at :604) on the flag.
   Loader keeps the default; the creator passes its choice. No new pass is written anywhere.
2. **A list-based expander.** `ExpandAnchors` takes an `XmlNodeList` (`:1060`), which the creator
   cannot supply. Add a public overload over `List<Vector3>` positions/dirs/widths; the XML
   version parses then delegates. The creator calls it with `_v2Anchors`/`_v2AnchorDirs`/
   `_v2SpanWidths`.
3. **The scratch runner.** The pass reads/writes globals directly (verified), so add one helper:

   ```csharp
   // TrackLoader.cs, beside GenerateRouteInfo
   public static List<CornerPoint> RunApexPassOnCopy(List<Vector3> nodes, bool surfaceProbe)
   ```

   Stash → swap → `RefreshRouteTopology` → `DensifyRoute` → `GenerateRouteInfo(surfaceProbe)` →
   copy corners **and the parity `TrackPoints`** → restore, in `try/finally` (stash before
   entering `try`, so a throw during stashing cannot leave partial state).

   **Stash ten globals, not five** (re-verified in source): `RouteNodes` and `NodeHalfWidths`
   (`DensifyRoute` clears and refills both, :1189-1192 — restore **by content**), `TrackPoints`,
   `Corners`, `Bumps`, `IsPointToPoint`, `RouteLengthMeters`, `CrestRegions` + `DipPeaks`
   (`BuildVerticalFeatures` clears both, :1375-1376), and `CornersRevision` (:1033 — restore it,
   so a scratch run does not look like a rebuild to cache-keyed consumers).

   Asserts: after densify, `dense.Count == count` — a provable no-op at ≤1.125 m pitch against
   the 1.5 m threshold (:1043); if it ever fires, our node count has diverged from the loader's,
   so refuse loudly. Refuse (return null) under six nodes (the loader's floor, :134).
4. **Parity lattice builder in the creator.** `_v2Anchors` + `_v2AnchorDirs` + widths already
   exist; call the new `ExpandAnchors` overload, then `RunApexPassOnCopy`.

## Items

### Item 1 — shared entry, list overload, scratch runner
- **Sites**: `TrackLoader.cs:299` (flag), `:318` (gate), `:1060` (overload), new runner ~:320.
- **Guards**: as §Shared plumbing 3.
- **Acceptance test**: offline — run the pass directly and via the runner; identical
  `CornerSignature()`; all ten globals equal after the call.
- **Effort**: S–M (~110 lines, 3 sites). **Risk**: low.

### Item 2 — commit hook in the creator
- **Where**: after `CommitV2Span` (:593), `CommitV2Closure` (:608), `UndoV2Span` (:641),
  `UndoV2Closure` (:628), and the success branch of `EndV2Drag` (:503-504; `RevertV2Drag` :507
  excluded).
- **What**: build the parity lattice from anchors → `RunApexPassOnCopy` → store **both**
  `_v2Corners` **and** the parity `TrackPoints` (the overlay reads
  `trackPoints[node].Position` and `.TrackHalfWidth`, `TrackVisuals.cs:62,80,82`), plus
  `_v2CornersNodes` for staleness detection.
- **Guards**: skip under six nodes; clear `_v2Corners` on undo-to-empty and in the route-changed
  bail-out (:90-101); bump `ARS.CornersRevision` when the list is replaced.
- **Acceptance test**: after every commit, run the pass twice and compare signatures — they must
  be identical. ⚠️ Not "corner count grows": that is false — closure legitimately reshuffles
  corners, and an open route under the loader's floors legitimately yields zero corners
  (`canCompute`, :339-341).
- **Effort**: S (~70 lines). **Risk**: low.

### Item 3 — the overlay
- **What**: reuse `TrackVisuals.DrawCornerCheckpoints(Vector3 center, float radiusMeters, …)`
  (`TrackVisuals.cs:53`) — the spectate overload, the only one that does not need a `Racer` —
  and `DrawCornerRegions(center, radius, …)` (:123) for the start/apex/end crossing lines.
- **Range and readability (his spec 2026-12-02: "I don't need to see the whole track at once,
  just the nearby 300 m or so… I need to see the curvature and where the apex is")**:
  - Everything in the creator's draw is culled to **300 m around the camera**, including the
    existing whole-route spine (`DrawV2RouteSpine` currently draws every segment of the route,
    ~2,500 lines per frame). This is a range change, not just for the overlay — it is also the
    per-frame cost fix.
  - **No extra node density**: anchors already convey width; the overlay adds no spheres.
  - **Curvature is drawn as data**: the next-300 m spine segments whose
    `TrackPoints[n].SweepCurveRadius` is under `CornerCeilingMeters` — the exact value
    `BuildApexTable` thresholds on — are drawn in **magenta** instead of white. So the bends
    that will become corners read at a glance, from the same numbers the detector uses.
  - **Apex is the race marker**: yellow ring + orange chevron at race colours, plus the
    region's green/yellow/red start-apex-end crossing lines.
  - **Curvature number**: a radius label at each apex (`120 r`), the same figure the race HUD
    shows (`AutosportRacingSystem.cs:2245`) — racer-independent, so it can be shown here.
- **Where**: alongside `DrawV2Anchors()` / `DrawV2RouteSpine()` in `HandleTrackCreatorV2`
  (called at `TrackCreatorV2.cs:125-126`).
- **Positions**: parity positions, deliberately — on undulating ground a marker can sit a few cm
  off the yellow line. That is correct and intended: it shows what racing will see. Document it
  so nobody "fixes" it later.
- **Colours**: race markers are a yellow ring + orange chevron (`TrackVisuals.cs:74-77`), while
  the creator's palette is white/orange/yellow/red (`TrackCreatorV2.cs:686-729`). The overlay
  keeps the race colours so the preview matches racing exactly — a deliberate collision resolved
  by the rule "apex markers keep race colours"; magenta is added for corner-grade curvature and
  is already the race's radius-readout hue (`AutosportRacingSystem.cs:2214`). Do not recolour the
  live span.
- **Known cosmetic**: `DrawCornerApexMarker` reads the global `ARS.IsPointToPoint` for chevron
  direction (:79), which is false in creator mode — chevrons on a sprint draft point the wrong
  way. Fix by passing the parity value in, or accept and note it.
- **Guards**: skip when `_v2Corners.Count == 0`, or while `_v2DragAnchor >= 0` (stale mid-drag).
- **Acceptance test**: in-game — drive the camera back from a corner: markers, crossing lines
  and the magenta curvature all fade out at ~300 m and nothing pops; markers appear at the same
  places in the creator as in a race on the saved track.
- **Effort**: S (~70 lines, the culling included). **Risk**: low.

### Item 4 — save-time parity proof
- **What**: on V2 save (`SaveRoute` → `SaveRouteV2`, `TrackFile.cs:28-31` — this runs **inside
  creator mode**), after writing the file: rebuild parity through `RunApexPassOnCopy` and compare
  `CornerSignature()` against the creator's table. One log line, in the existing style
  (`TrackLoader.cs:485-487`).
  ⚠️ Never the raw loader path: `ExpandRouteToGameLists` clears and refills the live
  `RouteNodes`/`NodeHalfWidths` (`TrackLoader.cs:1142-1148`) and would wipe the lattice being
  drawn.
- **Wording**: `V2 apex parity: MATCH (N nodes, C corners, B bumps)` /
  `V2 APEX PARITY MISMATCH: creator |…| vs loaded |…|` — a MISMATCH is an authoring-boundary
  report, not a crash signal.
- **Guards**: skip when `ARS.DebugToggles[Options.ReverseRoute]` is on (it reverses the route
  before `GenerateRouteInfo`, `TrackLoader.cs:176-187`, so the comparison would be false); skip
  when no parity table exists.
- **Acceptance test**: the mutation test lives in the **offline harness** (Item 5). A
  hand-edited XML cannot exercise this path: loading a track replaces `RouteNodes`, and the
  lattice guard (:90-101) exits V2 editing, so `SaveRoute` would take the V1 branch.
- **Effort**: S (~25 lines). **Risk**: low-med (runs at save; must not disturb live state).

### Item 5 — offline harness (COST RE-ASSESSED 2026-12-02 — deferred, see below)
- **Measured blocker**: the plan assumed the harness could link the pass the way it links
  `BiarcGenerator.cs`. It cannot: `TrackLoader.cs` references **32 distinct `ARS.*` members**
  (`RouteNodes`, `TrackPoints`, `Corners`, `CornerCeilingMeters`, `CrestCurvature`, `Log`, …)
  and **25 `World`/`Game`/`Function.Call` sites**, against a 12-line `Vector3` shim in
  `tools/v2roundtrip`. Compiling the real pass headless therefore means stubbing the whole ARS
  static surface plus GTA — a harness larger than the feature, and one that breaks every time an
  ARS member is added.
- **Decision (deferred)**: the same parity claim is proved **stronger** by Item 4, which runs in
  the game on the real written file through the real loader path. The partial-track sweep
  (6/8/12/20/40/60/100/150/500 nodes) moves to an in-game checklist: draft a start straight, a
  short ring, a long open route and a full circuit, and confirm no exception and no overlay
  garbage at each.
- The harness stays in this plan as a sketch: worth building only if the pass ever needs
  proving without a drive (e.g. a maths change), and only by first extracting the pure-math core
  into a World-free compilation unit — which is its own refactor, not a release-week item.

### Item 6 — lifecycle
- Creator start already calls `ClearRouteInfo()` (:67) — verified; it empties
  `TrackPoints`/`Corners`/`Bumps` and resets `IsPointToPoint` (:423-431) — but it does **not**
  clear `CrestRegions`/`DipPeaks` (pre-existing leak). Clear them on start and exit.
- Exit and both bail-outs (freecam-lost :75-84, route-changed :90-101) clear `_v2Corners`,
  `_v2CornersNodes`, and call `ClearRouteInfo()`.
- **Effort**: S (~20 lines). **Risk**: low.

### Item 7 — draft-visibility hint (small, optional)
An open route under the loader's floors produces zero corners and cannot be saved
(`TrackLoader.cs:151-168`). Mirror the save refusal as a subtitle hint while drafting, so "no
markers" never reads as "apex detection is broken".

## Order and effort

| # | Item | Effort | Risk | Why this position |
|---|------|--------|------|-------------------|
| 1 | Shared entry + overload + runner | S–M (~110) | low | Everything depends on it |
| 2 | Commit hook | S (~70) | low | Produces the data |
| 3 | Overlay | S (~45) | low | His acceptance is here |
| 6 | Lifecycle | S (~20) | low | Prevents stale draws |
| 4 | Save-time proof | S (~25) | low-med | The release gate's evidence |
| 5 | Offline harness | M (~120-160) | med | Proves it without the game |
| 7 | Draft hint | S (~15) | low | Optional polish |

## The law this changes

The V2 plan's "strict quarantine: V2 NEVER calls V1's `RebuildRouteInfo`" was written to stop
V1 machinery from *mutating* V2 state. This feature needs the opposite: a shared, single-sourced
geometry/apex pass. Proposed restatement:

> **V2 owns authoring. The node-geometry and apex pipeline is shared and single-sourced; V2
> calls it through the one public entry and never re-implements it.** V2 still never calls the
> *incremental* `RebuildRouteInfo` — that path is append-only and stale for index-shifting drags
> (verified: it re-positions only list length at :438-443 and never touches `SurfaceGrip`).

**RETIRED 2026-12-02 (his order).** The old wording stays quoted in `TRACK-CREATOR-V2-PLAN.md`
as history; that file's line 181 ("No apex rebuild ever in V2") is superseded by this document.
The *track* quarantine — V2 creator only creates/edits V2 tracks (`TRACK-CREATOR-V2-PHASE0.md`
ruling 6) — is untouched.

## Cadence

Rebuild on commit only. V1's precedent verified: `HandleTrackCreator` calls `RebuildRouteInfo`
only when an edit happened (`rebuildFrom >= 0`, `TrackCreator.cs:250-252`) — not per frame (an
earlier scout claim to the contrary was wrong and is retracted). A full pass with
`surfaceProbe:false` is geometry-dominated, tens of ms; with probing it is ~0.15-0.6 s
(1,050 raycasts) — affordable once per commit, not at 4 Hz. The drag path stays exactly as fast
as today.

## Two triggers, one pass (his spec 2026-12-02)

- **Load to race**: one pass, exactly as today (`TrackLoader.cs:189`/`:265`). No change.
- **Mid-creation**: every edit triggers the same pass — span commit, closure commit, undo span,
  undo closure, and the successful end of a drag. Full recomputation each time; no incremental
  path anywhere (the incremental one is stale for index-shifting edits, see §The law this changes).
- The two triggers differ only in *what the route is*, never in *which code runs*. That is the
  whole guarantee.

### Partial-track guards (a half-drawn route must not explode)

What the pass already tolerates (verified in source, not assumed):

- `Wrap` is safe for any count > 0 (`:1902-1906`), so a 2-node route wraps rather than throwing.
- `Circumradius2D` returns **999f** on degenerate geometry instead of NaN (`:1895-1899`), and
  `ComputePointGeometry` already scrubs a NaN angle (`:352`).
- `BuildVerticalFeatures` returns under 3 nodes (`:1375-1376`); `BuildLaneField` returns when
  there are no corners (`:622-623`); `AddCornerRegion` guards its own positions and the
  minimum-nodes floor (`:1547-1555`).

What we add:

1. **Hard floor**: refuse to run under 6 nodes (`TrackLoader.cs:134`'s law). Below that the
   overlay simply has nothing, which is true — the loader would refuse the track too.
2. **Containment**: the pass runs inside `try/catch` in the creator; a throw logs and clears the
   overlay instead of killing the creator session. The runner's `try/finally` restores state
   regardless.
3. **Empty is a valid answer**: an open draft under the loader's floors has no interior geometry
   (`canCompute`, `:339-341`), so zero corners is *correct*, not a failure. Item 7's subtitle
   explains it while drafting.
4. **NaN scrub on the way out**: before storing, drop any corner whose node is out of range or
   whose `DetectedRadius` is NaN/infinite — belt and braces over the maths above.
5. **Sweep proof**: the offline harness runs the pass across node counts 6/8/12/20/40/60/100/150/
   500 and asserts no exception, no NaN, and corners either empty or in range (Item 5).

## Review record (GLM 5.3-flash, deleg_89de9929 — every load-bearing claim re-verified in source)

- **Adopted**: list-based `ExpandAnchors` overload; ten-global stash (not five); gate
  `LogSurfaceAtApexes` too; Item 4 through the runner, because the save happens inside creator
  mode; Item 2 stores parity `TrackPoints`; acceptance changed from monotonic growth to
  double-run equality; `CornerSignature` **not** extended with grip (reverses this plan's first
  draft); `ClearRouteInfo` extended with `CrestRegions`/`DipPeaks`; commit floor of six nodes;
  `ReverseRoute` skip; tolerance-based parity wording; `DensifyRoute` no-op assert; harness
  length filter; seam-grade case named.
- **Rejected / noted**: bit-identical parity (impossible for the three stated reasons);
  parameterising the pass over a route object (a rewrite of a 2,000-line file at release time);
  marker-Z snapping (would reintroduce the divergence it removes).
- **Noted, not fixed here**: anchor 0's Z is a camera raycast with `IntersectOptions.Everything`
  (`TrackCreatorV2.cs:107`) and can land on a prop; parity still holds (both sides use the saved
  Z), but a start anchor can be authored on a bin.

## Decisions

1. **The Z law — SETTLED 2026-12-02 (his yes)**: the apex pass runs on the **parity lattice**,
   anchor-interpolated Z, exactly as the loader produces it. The drawn lattice stays
   raycast-snapped.
2. **The code quarantine — RETIRED 2026-12-02 (his order)**: "no apex rebuild ever in V2" is
   withdrawn. The geometry/apex pipeline is shared and single-sourced; V2 calls it through the
   one public entry. The *track* quarantine (V2 only edits V2 tracks, `PHASE0` ruling 6) is
   untouched.
3. **Triggers — SETTLED 2026-12-02 (his spec)**: full recomputation, once on load, once per edit
   mid-creation, with the partial-track guards above.
4. **Overlay content — DECIDED 2026-12-02 (he delegated it; his constraints: nearby ~300 m,
   no per-node density, curvature + apex visible)**: cull everything to 300 m around the camera;
   apex ring + chevron in race colours; start/apex/end crossing lines; corner-grade curvature
   segments in magenta (`SweepCurveRadius` under `CornerCeilingMeters` — the detector's own
   threshold); radius label at each apex. No extra node spheres — anchors already carry width.
