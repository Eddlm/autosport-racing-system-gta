# Track Creator V2 — living implementation plan

Status: **STAGE 3 SAVE/LOAD BUILT, OFFLINE-VERIFIED, AND NOW DRIVEN IN-GAME
(2026-12-01, build 0.9.0.2186). His verdict: "EVERYTHING works as intended… not
a single direct issue."** His definition of done — create a V2 track, select it in
a race, AI races it unaware of the difference — is MET. The log backs the verdict:
two saves with `V2 Z confidence … worst 0.00 m … good` (v3 80 anchors/2,516 nodes,
F82 60 anchors/2,383 nodes), ten `Loaded track (V2 route expanded)` events across
four V2 tracks, grids formed on every start ("Grid: ranking 4 pool files, target
216" → "Initializing racers"), and 405 lap events with racers reaching lap 3; 36 of
37 racers that hit StuckRecovery went on to complete laps, i.e. ordinary race
contact, not a route fault. What exists now: Save Track
writes `<Data Version="2">` + `Route/Anchor` (position, frozen direction,
width — intent only, no lattice); `TrackLoader.ExpandAnchors` derives the dense
lattice through the SAME generator the creator commits with; the pipeline is
pinned expand → RefreshRouteTopology → DensifyRoute → GenerateRouteInfo; all
three `Route/Point` consumers handle the V2 form (loader, start-info guard,
`TrackRepository.ComputeTrackStartInfo`). OFFLINE PROOF (`tools/v2roundtrip`,
links the shipped generator): 240-node circuit round-trips with identical
per-span counts and max |dXY| 5.2e-5 m; 200-shape differential sweep has ZERO
creator/loader disagreements and bounded 0.25 mm drift (not accumulating);
1000/1000 realistic click sequences produce usable routes; lattice audit shows
uniform 0.98-1.00 m pitch, windowed chains 20 m except a 19-node band at the
closure seam that every circuit shares. Save also logs a Z-CONFIDENCE line
(`ReportV2ZConfidence`, TrackFile.cs) — creation raycast-snapped every node, load
interpolates anchor Zs, and the report names the worst node + a good/acceptable/
ROUGH verdict so a rough span announces itself at save. REMAINING: in-game smoke
tests (below), the grid is still placed by 10-NODE stride (Stage 3 item not yet
built — emergent spacing can stack it, see the grid-stride bullet), and POC 1 is
ANSWERED offline (see the POC list: linear node Z erases crests and invents lips, so Z
must be stored, not derived — his pick among the three storage options is pending). Stage 2b
rulings (pre-hook deleg_89e6e738 R1-R6 + review deleg_aead4e5c F1-F6, all
folded at 2171): phantom-anchor model (last anchor = anchor 0's twin →
lattice invariant holds with no special cases); closure zone = aim within
10 m XY of the start AND ≥ 4 anchors (two real spans — the disc cannot
swallow the second apply); closing chord floor = 2× min span (8 m — no
hairpin rings); seam node PINNED to anchor 0 after snap (under-bridge law);
closed state = explicit bool, cleared in every exit; a closed ring IS
draggable (seam grabs anchor 0 — the phantom is skipped in grab search);
dragging anchor 0 on a closed ring mirrors the phantom live and regenerates
the closing span (refused → full revert incl. seam); Aim on a closed ring
removes the closing span, Aim on an open route works everywhere including
inside the closure disc. Stage 3 next: save/load/format + ExpandRoute
(shared-file question = his call) + glm-designed test ceremony. POC 1 answered offline (2026-12-02 — see the POC list: Z must be stored, not derived). Stage-1 detail
(drive 2026-12-01, build 2164): constant-radius C-shaped arcs, no S; the
**reflection direction rule is the D4 law at creation** (new anchor dir =
arrival dir reflected about the chord; a single arc's chord bisects its
tangents, equal half-sweeps); POC 3 passed in feel; the minimal dir=chord
reading is RETIRED (it over-rotated 50%: phi1 = −1.5·a0, phi2 = +0.5·a0).
Build-line history: 2157 Stage A skeleton → 2158 review-1 fixes (deleg_1e2fe556
GO, port bit-identical to POC over 200k differential cases) → 2160 Stage 1
draft (commit 29f3646) → 2161 review-2 fixes (deleg_385a3fa7 GO: ground-snap on
commit, Sprint = interpolated mode, lattice invariant guard) → 2162
invariant-formula hotfix (off-by-a-span killed the V2 flag at start commit —
his report: "all visuals disappear"). This file is the working plan and
is KEPT CURRENT as work proceeds (his ruling 2026-12-01): every landed item
gets its status line here, nothing is claimed done before it is verified.

Companion: `TRACK-CREATOR-V2-PHASE0.md` (same dir) — the design record: settled
rulings 1–19, open forks, verified code facts. This plan implements that record.
Sources this plan was written against (2026-12-01): Phase 0 record; scout reports
`deleg_8fb23430` (dsflash low) and `deleg_cc53b84e` (dsflash max), both
GO-WITH-CHANGES, claims re-verified in code by the main agent (file:line below);
own recon of the wiring points.

## Decisions pending HIS call (block nothing before the POCs, block Stage 1 after)

- **SETTLED 2026-12-01 (his ruling): even redivision — many subpar nodes, never one
  ugly stub.** Error dilutes across ALL intervals of the span (under ruling 7's
  variable lattice: a 9.7 m span = 10 nodes ≈ 0.97 m pitch) instead of
  concentrating one remainder next to an anchor. Rationale: uniform stretch reads
  as a gently wrong ruler downstream (node-count windows); a stub is a local
  anomaly the detectors misread. ⚠️ superseded detail: this ruling predates the
  variable lattice — its original "all 10 intervals / anchor k = node 10k" wording
  described the fixed-10 lattice, which ruling 7 replaced; the EVEN-REDIVISION
  principle survives unchanged.

- **D1 — SETTLED (his ruling 2026-12-01): store per-anchor Z, interpolate node Z
  along the 3D biarc — with a vertical-sanity law.** The direction's vertical
  component NEVER comes from ground normals (unbounded near cliffs/walls); it comes
  from POINT GEOMETRY — the slope between the anchor and its neighbours (Δz over
  ~10 m = a bounded road grade). Offroad/uneven terrain cannot blow the
  interpolation up: grades are physical, normals are not.
- **D2 — SETTLED (his ruling): single-span apply FOR NOW**, for ease of testing;
  multi-span is a later dial (per-span law untouched either way).
- **D3 — SETTLED (his ruling): hold-Attack grab.** Crosshair near an anchor + hold
  Attack → the anchor teleports to the raycast ground hit and follows it live,
  arcs regenerating every few ms; release commits (apex rebuild on release).
  Disambiguation vs apply-in-draw: grab only fires within a small proximity
  radius of hit-to-nearest-anchor — radius is a Stage 1 tuning knob.
- **D4 — SETTLED VIA D1 (his unification, agent-endorsed): anchor directions are
  synthesized from POINT GEOMETRY, not camera state.** A new (or freshly dragged)
  anchor's direction = its position relative to the past points — never camera
  forward, never ground normal. Same rule at creation and at drag: direction is
  derived from neighbours, then FROZEN as stored data (d′ blast radius intact —
  derivation runs at edit time, not generation time). Vertical component obeys
  D1's slope law. GATE: POC 3 (90° corner in three applies) must still pass.

## POCs — before any Stage 1 code (scout 2's list, adopted)

2. **10k-case biarc sweep — REVISED PER REVIEW, CLEAN (2026-12-01, run 3).** The
   review's closed form (verified independently before adoption) replaced the
   scan/bisect wholesale; reversal guard dropped (closed form decides); degenerate
   centres fixed (far placeholder keeps TangentAt exact); LargeRadius 1e3; input
   unit-tangent check; Verify angTol 1e-3 + straight-branch assert; dead code
   removed; 3 new buckets (hairpin-chord-on-arc, lane-change offset, exact 180°).
   RUN 3 (10k, 25 ms — 6x faster): verify fails **0** (was 1, at a 10x tighter
   tangent tolerance), NaN 0, wobble 1.1 mm, residual 0 by construction.
   False-refusal collapse CONFIRMED: realistic/gentle/corner/tight/lane-change/
   hairpin/uturn-180 buckets pass ~100% (lane-change and real hairpins — always
   refused before — now solve; the exact-180 U-turn solves as two 90° arcs, better
   than the reviewer expected). Remaining refusals 1373 ≈ near-reversal bucket +
   hostile garbage = the genuine reflex-arc set only. 259 spans under 3 m radius
   flagged by the drivability warning counter (validity floor kept at 1 m).
   POC 2 COMPLETE pending his read; next POCs: 1 (Z, needs his drive), 3 (90°
   corner live, gates D4), 4 (RebuildRouteInfo timing).
   Fork-0 note: equal-chord curvature sensitivity (dR/da ≈ −36 m/deg at 2° splay)
   still needs the offline comparison vs min-curvature-jump before feel-lock.
   ⚠️ HIS ORDER: that comparison must be VISUAL — overlaid curves, same anchors ±
   direction wobble, radii/corner-speed shift written beside them (he must SEE it).

1. **Z re-derivation — ANSWERED OFFLINE (2026-12-02), and the answer is: this law cannot
   be derived.** The method as written ("strip Z from a shipped track; needs his drive for
   in-game raycast truth") rested on a false premise: 15 shipped tracks in
   `Dist/AutosportRacingSystem/Tracks` already store per-node `X/Y/Z` at 1.00 m pitch
   (973–4,200 nodes, up to 70 m of Z range), so the ground truth is on disk and the whole
   measurement runs without the game. Measured (python, stdlib, over those tracks, anchors
   placed every S metres on the shipped lattice):
   - **ΔZ** at the spans his own V2 files actually carry (Shortie 28 m mean, SoffShort 43,
     v3 32, F82 40; median 23–41, max 133): p95 0.24–0.96 m, p99 0.5–1.7 m, worse than 0.5 m
     on 7–16 % of nodes of the hilly tracks. Flat tracks (Airport, LSIA, Horsetrack) 0.02 m.
   - **Why the magnitude is the smaller half:** node Z is exactly linear in node index
     (`BiarcGenerator.cs:116`, `p0.Z + (p1.Z-p0.Z)·(i/NodeCount)`). Any ±8-node crest window
     (`CrestSampleNodes = 8`) that sits inside one span is straight → curvature 0 → no crest,
     while every anchor joint is a grade kink the bump detector reads as a lip
     (`BumpMinLipDrop` 0.02 m over a 3 m rung, `BumpMinDepartureGrade` 0.03).
   - **Consequence at 40 m anchors:** 40–227 real crests under 400 m radius LOST per track and
     5–58 FAKE ones invented, the fakes clustering 3–4 nodes on the joints. Grapeseed 2 node
     279 reads R = 223 m (cap 66 mph) where the truth is R = 681 m; Chianski node 570's real
     R = 88 m (cap 42 mph) disappears entirely. Lips on Grapeseed 2: truth 3, interpolated 39.
     Crest cap law `v = √(MaxCrestLift · g · R)`, `Racer.cs:2907`.
   - **In-game confirmation, his own track (Chi2, 2026-12-02, build 2207):** 69 anchors,
     33 m mean span (max 142 m), 25 m of Z spread. Rebuilding the lattice from its anchors
     reproduces the game's own crest field almost exactly (mine 2252 nodes / 415 crests /
     498 dips / tightest R 47 m; the log's 2265 / 413 / 499 / 47 m — the 13-node gap is
     chord-vs-biarc pitch). In that lattice **100 % of crest nodes and 100 % of dip nodes sit
     within 8 nodes of an anchor joint**, 58 % of the route has curvature exactly 0 by
     construction, and the tightest crest (R 47 m → a 30 mph ceiling by the cap law) is itself
     a joint kink. The field the physics reads is an artefact field, not terrain.
   - **⚠️ The save-time parity line cannot test this.** `TrackCreatorV2.cs:584` builds the
     creator's signature through `ExpandAnchors` — the same interpolated lattice the loader
     uses — so both sides of the comparison carry the same Z law. A MATCH proves the file
     round-trips exactly (geometry, counts, determinism, and the 4-dp quantisation is absorbed);
     it can never detect a terrain mismatch. Chi2 printed `MATCH (2265 nodes, 9 corners)`.
     The Z-confidence line is the only ground-truth check there: `worst 0.21 m at node 1692,
     0 of 127 sampled > 0.25 m — good`, i.e. the offset tracks ground, but an offset is not
     curvature, and 0.21 m is 2.6× the 8 cm sag that defines a 400 m crest.
   - The X/Y biarc derivation is untouched by this and stays. Z is terrain, the one quantity
     the creator cannot derive — it already raycasts every node (`SnapV2SpanToGround`,
     `TrackCreatorV2.cs:554`) and the file discards the result.
   **Options put to him (his call, nothing built):** (1) Z per node, V1-style, ~30 KB per 4 km
   — exact, and makes the drawn and raced lattices the same object so parity becomes an audit;
   (2) Z on a coarse profile every 4–8 m, ~4–8 KB — keeps curvature inside spans but still
   aliases a tight crest (the R = 88 m case); (3) one concavity scalar per span — fixes the
   joints, but a span cannot then hold a crest and a dip. All three are a format bump.
   **⚠️ RELEASE GATE (his ruling 2026-12-02):** the gate asked for the ANSWER, and it now
   exists. The parity line is still unprinted (`ReportV2ApexParity`, `TrackFile.cs:196`, landed
   at build 2193 / `4301b7e`, quantised-anchor fix at 2195): the log opens 16:17:38 today with
   only `Loaded track (V2 route expanded)` — no V2 save has happened since. One hilly V2 save
   prints both it and the Z-confidence line.
2. **10k-case biarc sweep** — offline console harness (no game, minutes): weighted
   to near-straight (θ<10⁻³° → r>10⁶ m; `centre + r·(sin,cos)` in float carries
   0.5–1 m absolute error — the wobble ruling 18 forbids) and 180° reversals.
   Gates: explicit straight branch (`|cross|<ε && dot>0`), Taylor form
   `P0 + s·T + (s²/2r)·N` for large r, radius floor ~3 m, zero chord → refuse.
   Decides day-vs-week on the generator.
3. **Three-apply 90° corner** — drawn live with the D4 direction rule. Decides
   whether the rule can express what he draws.
4. **`RebuildRouteInfo` timing** at ~4,200 nodes, LogLevel=Info (his normal): the
   rebuild ends in `BuildApexTable()` (TrackLoader.cs:354) AND a full
   `GenerateRouteInfo()` verification pass (`LogRebuildAndVerify`, :363) — a 60 Hz
   drag would be 60 full passes/sec. Read the existing "local Xms, full Yms" log
   line on his biggest track first. Decides the Stage 2 drag architecture.

## Stage A — the toggle (unchanged from record)

Ini key via `MenuSettings` wrapper (`[MENU]` section, typed getters, write-if-missing
— one line + self-repairs). Creator menu (`AutosportRacingSystem.cs:823`) entry
routes to V1 or V2 `Start…`/`Handle…`. V1 canon untouched.

## Stage 1 — the drawing experience (no save, no format, no load)

Draft biarc generator (pure math, POC-2-hardened) wired into a minimal V2 creator
behind the toggle. Reuse as-is: `FreeCamController.Update(routeEditorActive,
routeNodeCount)`, `TrackVisuals.DrawRoute(nodes, widths, editorActive)` (tick call
at :2103), `CleanEverything()` (:1973). Start-line span = first biarc (ruling 18).
His drives tune: apply rhythm (D2), controls (D3), direction rule feel (D4),
joint rule taste (fork 0).

Marker budget guard: preview draws one sphere per node (TrackCreator.cs:187) —
paint tenths by COLOUR, not extra markers; log markers/frame on the heaviest
draw path; thin the spine to every 2nd–3rd node if it shows.

## Stage 2 rulings — his go on my picks, 2026-12-01 (NOTE: revisit if the drive disagrees)

1. **Drag direction law — AMENDED BY HIS DRIVE 2026-12-01** (first pass was pure
   freeze per pre-hook deleg_c588d620; he could not line up arcs): the DRAGGED
   anchor's direction re-derives live by the creation law (reflection of the
   previous anchor's frozen direction about the new chord — the needle turns while
   dragging, the inbound span stays a constant arc). Neighbours' directions stay
   frozen (ruling 12's no-cascade holds: moving them would break G1 with the span
   behind and restart the measured ±45° tail wobble). Still exactly two flanking
   spans. Revert restores the original direction.
2. **Grab-vs-apply = click-on-sphere grabs, click-on-ground applies**, with a
   minimum-span pitch floor (`BiarcGenerator.MinSpanMetres`, currently 3.5 m — ONE
   constant read by the creator AND the loader, see the lattice-assumption audit):
   any anchor within the 3 m XY grab radius on Attack press →
   drag (release without moving = no-op, the safety valve for accidental grabs);
   otherwise ≥ 3.5 m from the last anchor → apply; shorter → refused "too short" (also
   kills the sub-3 m hook bug). Trade-off accepted: while extending the route, a click
   that lands within 3 m of an OLD anchor steals the apply into a grab — recoverable
   (release without moving = nothing happens), radius is a drive knob.
3. **No apex rebuild ever in V2** (quarantine consequence, supersedes the old "apex
   rebuild on release" wording): drag regenerates V2 geometry only; the apex/route-info
   pass enters at Stage 3, on V2's own terms, with his OK for any shared file.
   ⚠️ **SUPERSEDED 2026-12-02 (his order):** apex rendering is now a feature, and the pass
   is shared and single-sourced — see `TRACK-CREATOR-V2-APEX.md` §The law this changes.
4. Knobs (grab radius 3 m, min span 4 m) are in-code constants for the drive; ini
   KeySpecs (the SettingsRepair one-liner shape) only after values settle.
5. Edge laws from the pre-hook, all adopted: release is seen even on ray-miss frames;
   freecam-off mid-drag reverts; undo unreachable mid-drag; widths untouched on
   write-back; boundary node never rewritten (per-span write of nodes 1..10 only);
   < 1 cm move = no commit (kills float drift); snapping on commit only, drag preview
   uses interpolated Z (per-node raycast during drag would be the POC 4 wall).
6. **Verticality law (his drive 2026-12-01, build 2172): direction derivation reflects
   in the HORIZONTAL plane only; the vertical component is the road grade between the
   past anchor and this one (rise over run).** A 3D reflection mirrors the previous
   grade about the chord and oscillates up/down forever — the grade samples the
   terrain point-to-point and always stabilises. One derivation helper
   (DeriveV2Direction) serves creation and drag.
7. **LATTICE AMENDMENT (his ruling 2026-12-01, "go"): variable nodes per span —
   N = max(4, round(span arc length)), pitch = L/N ≈ 1 m ± 5%.** Supersedes the
   fixed-10 ruling: the AI consumers are node-count-based and expect ~1 m
   node-to-node (V1 semantics), and anchor spacing was already decoupled from 10 m.
   The index-stable lattice (anchor k = node 10k) DIES: RouteNodes = derived cache,
   count = 1 + Σ N_span, each N derived deterministically from its span length
   (no extra storage — the minimum-storage law survives). Costs accepted: drag
   commits become list surgery (flanking spans may change node count → the committed
   tail shifts indices; node VALUES and snapped Zs untouched; the width dict is
   REBUILT from the per-span cache, never re-keyed in place, so a width cannot
   lose its key);
   the invariant guard reads the CACHED counts only — it must never re-solve live
   geometry (a drag changes its dragged span's length every frame, and a re-solve
   would fire the guard mid-drag and wipe the draft; the cache updates at commit
   only). Even redivision holds with variable N (rounding remainder
   dilutes across N nodes). Anchors + directions stay the file format for Stage 3.

## Stage 2 — anchor editing (⚠️ original plan text, kept for the record — the
## rulings above and Stage 2b supersede its mechanics; do not edit against it)

Point-drag: grab nearest-anchor (crosshair ray, D3), regenerate exactly the two
flanking spans, apex rebuild ON RELEASE only. ⚠️ superseded by ruling 3: no apex
rebuild EVER in V2. The drag architecture depends on POC 4: if the full-rebuild
pass is expensive, split a GEOMETRY-ONLY rebuild out of `RebuildRouteInfo` —
⚠️ MOOT: V2 never calls RebuildRouteInfo (ruling 3). Circuit closure: final span
snaps onto node 0 when the aim is within one span. ⚠️ superseded by Stage 2b: the
trigger is the 10 m disc + ≥4 anchors, and a lattice span still can't be partial.
Soft-lattice gate: log per-span pitch at save; refuse or auto-split spans > ~15 m.
⚠️ DISSOLVED by ruling 7 (see below).

**Ruling 7 update for this section: the soft-lattice gate is DISSOLVED.** With N =
max(4, round(span length)) the pitch is ~1 m by construction, so long spans no longer
produce coarse nodes — a 100 m span carries 100 nodes. Nothing to gate at save beyond
the existing 200-node cap (→ ≈200 m max span; the creator refuses beyond it).

**Lattice-assumption audit (2026-12-01, done offline against the real constants).**
The route-info pipeline is windowed in NODES and only correct because the pitch is
~1 m. V2 holds 0.983–1.001 m, so the two constants that convert metres-to-nodes
were checked one by one:

- `SweepMaxNodes` (SweepEnd's scan cap) — **WAS BROKEN, FIXED (build 2179)**: the
  open boundary r=999 at 20° needs 348.7 m of arc = 348.7 nodes at exactly 1 m, so
  V1's 350 fitted by 1.3 nodes. At V2's 0.983 m pitch the same sweeper needs 354.7
  → past the cap → `SweepEnd` returns −1 → `SweptRadius` reports 999/open →
  the corner reads as dead straight and the AI does not slow. Raised to 400
  (≥12% headroom over the widest legal sweeper at the shortest legal pitch).
- `LaneFieldRampMaxNodes` (700) — **tolerable**: the ramp is `Ceiling(runIn)` and
  the shaping loop's extent is derived FROM the clamped ramp (`intoApex =
  ArcSpan(entryStart, apex)`), so a clip shortens the approach by ~1.7%, degrading
  a heuristic smoothly instead of flipping a boundary.
- `CrestSampleNodes` (8) / `GeometryWindowNodes` (10) — harmless: they are
  smoothing windows, and the chord they span moves 16.000 → 15.728 m (1.7%).
- `minimumCornerNodes` (8) — a corner needs 8 nodes = 8 m at 1 m pitch, so a very
  tight corner drawn with a ~4 m span carries only 4 nodes and would not register.
  That is the short-span floor, still open (see ruling 7's min-span knob).

**Load-path guards added from this audit (builds 2182/2183, commit 74636eb/8f8d68a):**
- **Sprint floor 151 m (was 150 — off by one).** A point-to-point route's route-info
  bands are 50 nodes each and only INTERIOR nodes get geometry at all, so the gate
  `node > 50 && node < count-50` yields exactly `count - 100` geometry nodes: at 150
  that is 49, one short of the 50 the rule promises. Under 151 the loader refuses and
  the creator refuses to save. Circuits wrap, so geometry is not their limit.
- **Circuit floor 50 m.** A closed ring does wrap, but `BuildCircuitGrid` yields only
  about `nodes - max(50, nodes/4)` grid slots and the race caps opponents at
  `slots - 3`. Simulated against the real loop: 30 nodes → 1 slot → 0 opponents,
  40 nodes → 2 slots → 1 opponent, 60 → 5 slots → 4. Under ~40 nodes the grid is
  empty and the race tears down with "the grid came back empty" AFTER the player has
  entered it — so the ring is refused at save and at load instead.
- **Sub-`MinSpanMetres` spans refused at load (3.5 m, one constant with the
  creator).** The creator's own floor makes them unrepresentable, so one in a file
  means hand-edited or corrupted data. The ORIGINAL guard (2 m) was mis-derived —
  its comment claimed it stopped "a 1 m span → 0.25 m pitch" but a 2 m span floors
  to 4 nodes = 0.5 m pitch; the real shredding threshold is the audit's 3.5 m
  (below it the N=4 floor gives pitch < 0.875 m). See the lattice-assumption audit.
- **`DensifyRoute` verified a no-op on any V2 lattice**: the threshold is 1.5 m and
  a chord is always shorter than its arc pitch (≤1.001 m), so nothing is inserted
  and no arc is ever polygonised. The pipeline pin holds. ⚠️ bounded, not absolute:
  the gap test is 3D `DistanceTo`, so a span on an extreme grade (>~100% climb
  between anchors) could exceed 1.5 m in 3D and get densified — the verticality law
  keeps real grades far below that, and the load path's 3.5 m span floor bounds it
  further, but it is the one case where the pin could flex. There is no "0 inserted"
  log to observe; DensifyRoute is silent on a no-op.

## Stage 3 — save/load against the frozen law

**HIS RULING 2026-12-01 (closes the quarantine question): expand-then-hand-over.**
`ExpandRoute` runs FIRST and hands the downstream pipeline a V1-shaped dense
`RouteNodes` + `NodeHalfWidths`; the game cannot tell V1 from V2 and computes both
identically (corner analyser, `GenerateRouteInfo`, grid, AI learners all blind to
provenance). Consequence: the expander belongs in the SHARED load path — option (A)
— one law, three callers, no V2-only fork. V2 is a creator-side concept only; the
quarantine is satisfied at the data boundary rather than by code separation. V1
stays unable to misread a V2 file because `<Data Version="2">` is refused by the
V1 parser before any node is read.

- Format: sparse anchors (`Version="2"` root attribute; REFUSE unknown Version with
  a player notification — fall-through would parse 10× fewer points as dense).
  Heading-not-vector storage candidate (~10× vs ~6× file cut, scout 2).
- **`ExpandRoute` — ONE expansion core, TWO callers as shipped** (⚠️ the original
  "THREE callers incl. creator preview" was wrong: the creator never needed one —
  it commits its own lattice directly): `ExpandRouteToGameLists` (the loader) and
  `ExpandRouteForStartInfo` (the menu's `ComputeTrackStartInfo`, which re-parsed
  `//Route/Point` itself and read positions[±5] as ±5 m — a sparse file gave a
  50 m-off join). The THIRD `Route/Point` reader is the preflight race guard
  (`AutosportRacingSystem.cs:1721`), which does NOT expand — it proxies
  `routePoints = anchors × BiarcGenerator.MinNodes`, a lower bound good enough for
  a ≥6-node check. `ExpandRoute` (the bare wrapper) currently has zero callers —
  deletion candidate. A literal grep for `Route/Point` still finds the V1 parse
  loops plus the guard; the working rule is "no NEW Route/Point reader without
  expanding through `ExpandAnchors`".
- Pipeline pin: parse → Version detect → ExpandRoute → RefreshRouteTopology →
  DensifyRoute. `DensifyRoute` (1.5 m threshold, TrackLoader.cs:924, called at
  :141) inserts straight midpoints in any gap > 1.5 m — an expansion placed after
  it turns every 10 m anchor gap into 9 chord nodes, polygonising every corner.
  Acceptance: densify log prints "0 inserted" on a V2 load.
- Staggered Z refinement (if D1 = stored-anchor-Z + interpolation, refinement only
  where streamed — the load-time raycast burst of the original design is DEAD per
  streaming).
- Width interaction: **DECIDED as shipped** — the V1 parse loop keeps its ±0.25/node
  ramp clamp, and the V2 branch bypasses it entirely (`ExpandRouteToGameLists`
  writes widths raw), because V2 widths are per-anchor authored intent, not a
  legacy smoothing artefact. Consequence: a V2 track CAN step width >0.25 m at an
  anchor where V1 never does; downstream consumers read widths per index with
  `widths[0]` as the start reference and tolerate the step (verified in
  `BuildGridSlots`).
- Grid stride: `RouteNodes[(Racers.Count+1)*10]` at AutosportRacingSystem.cs:4353
  (re-verified 2026-12-02; the earlier 4326 had drifted) places cars by 10-NODE
  stride — emergent spacing stacks the grid. V2 tracks need
  grid-by-cumulative-distance (V2-only path — shared code, quarantine-aware).
  STATUS 2026-12-02: he drove his V2 tracks and noticed no stacking; held until a
  targeted check confirms the symptom before any code is written.
- Round-trip dev tool + full TrackLoader `RouteNodes[` consumer audit — SHIPPED
  (`tools/v2roundtrip`, lattice audit). The different-model test ceremony is
  DROPPED on his call 2026-12-02: an artifact of the autonomous development phase,
  never a standing requirement — do not resurrect it.

## What is genuinely fine (⚠️ scout-era text — the "anchor k = node 10k" index law
## was superseded by ruling 7's variable lattice; the cost arguments stand)

Per-frame cost goes DOWN (10 nodes vs up to 400 in `GenerateBezier`, one raycast
each vs one per node); the math is arithmetic not search; V2 preview is cheaper
than V1's; and under ruling 7 the per-span caches keep regeneration cheap without
an index-stable lattice.

## The lattice-assumption audit — what holds at pitch, what does not (2026-12-01)

The whole V2 story rests on one claim: the dense route is ~1 m per node, so the
consumers written against V1's lattice cannot tell V2 from it. That claim was
audited against the code, and it holds — with two boundaries that needed stating.

**Every node↔metre conversion is a real walk, not an index multiply.** `NodeAhead`
and `NodeBehind` (TrackLoader.cs:1299, :1312) accumulate `HorizontalDistance` until
they reach the asked-for metres. Nothing in the codebase converts a node index to
metres by multiplying by a constant except `Racer.cs:3406`, which computes
`metresPerNode = routeLength / (nodeCount - 1)` — the TRUE mean pitch of whatever
route it was handed. That is the correct form for V2 (a 0.983 m lattice reports
0.983 m rather than being mis-scaled by 1.7%), and it is why the audit found no
slope bug: there is no hard-coded metre-per-node anywhere to be wrong.

**The one real boundary defect: the span floor was off by a factor of two.**
`BiarcGenerator.NodeCountFor` floors a short span to `MinNodes = 4`, so a short
span's pitch is `TotalLength / 4`. The loader refused spans under 2 m — 0.5 m pitch
— while its own comment claimed the guard existed to stop "a 1 m span … 0.25 m
pitch, shredding the node windows the AI reads". Code and comment disagreed. The
windows are all counted in NODES, not metres, so the pitch is a multiplier on all
of them at once: at 0.5 m, `GeometryWindowNodes` ±10 → ±5 m, `PreciseCurveRadius`
±4 → ±2 m, `CrestSampleNodes` ±8 → ±4 m, and `NodeAhead`'s hard 200-step walk falls
from 200 m to 100 m. Exactly the shredding the guard named, admitted by its own
threshold. Measured on the REAL generator (`tools/spanfloorprobe`, which links
`../../src/BiarcGenerator.cs` through the same 5-line shim as `v2roundtrip`): 2 m
→ 0.500 m, 3 m → 0.750 m, 4 m → 1.000 m, 4.5 m → 0.900 m.

Fix: the floor is now stated ONCE as `BiarcGenerator.MinSpanMetres = 3.5f`
(`MinNodes / 0.875`, the shortest span whose floor-pitch still sits inside the
generator's own N=4 ±12.5% band). `TrackLoader`'s expansion guard and
`TrackCreatorV2.V2MinSpanMeters` now both read that constant, so the creator and
the loader cannot drift apart again — one law, two readers. The probe is
mutation-verified: set the floor back to 2 m and it fails 8 checks, naming spans
2.00–2.25 m. The 4 m click floor was the stricter of the two and is unchanged in
effect; the tightening applies to hand-edited or corrupted files, which are the
only way to reach the loader with a short span.

**A pitch outlier that is benign, measured rather than assumed.** `v2roundtrip`'s
200-shape sweep reports 39 of 22,252 node pairs outside 0.9–1.1 m. Those could have
been a smaller copy of the bug above, so they were classified
(`tools/pitchclassify`, same seed and anchor generation): **0 too tight, 43 too
loose**, the loose ones at 1.103 m on tight arcs (R ≈ 4.94 m). A loose gap widens
metre reach and cannot shrink a window, so it is harmless — and it is
pre-existing, untouched by the floor change.

## Stored node heights — Version 3 (HIS CALL 2026-12-02: "Lets build it, slow")

**WHY.** Node Z is exactly linear between anchors (`BiarcGenerator.cs:116`), so the vertical
field the physics reads is the geometry of the anchor joints, not the ground: on Chi2 100 % of
crest and dip nodes sit within 8 nodes of a joint, 58 % of the route has curvature exactly 0 by
construction, and the tightest "crest" is a 47 m kink worth a 30 mph ceiling. Crests are not
representable at anchor density at *any* error magnitude — the 0.21 m interpolation error was
never the problem. The creator already raycasts every node (`SnapV2SpanToGround`); the file
discarded the result.

**WHAT.** `Version="3"` adds one element beside `<Route>`:

```xml
<Heights Pitch="1.000" Unit="cm" Count="2265">4373,4370,4369,…</Heights>
```

One plain integer centimetre per **derived** node, in node order. Text, not base64: packing
saves 5 KB on a 20 KB file and buys a silent-corruption mode (a blob has no redundancy), so the
readable form wins. Measured cost 5.0 bytes/node → 11.1 KB on Chi2's 2265 nodes (13.3 KB at
2-dp floats); the file goes 14.5 → ~26 KB, against 130–470 KB for a V1 track. One centimetre is
1/8 of the smallest sag that defines a 400 m crest (8 cm), so it sits below the resolution the
physics can use.

**WHERE THE LAW LIVES — one choke point, not three.** The XML overload of `ExpandAnchors`
(`TrackLoader.cs:1157`) is what the loader, the start-info path (`TrackRepository.cs:44`) and
the save-time parity report (`TrackFile.cs:278`) all pass through; heights are applied there,
so no caller can be handed a chord lattice that the file says otherwise.

**THE GUARD.** `Count` is a property of the GENERATOR, not of the file. The loader expands
first, then compares `Heights/@Count` with the lattice it just built: equal → apply; different
→ log an Error naming both counts and fall back to the chord (today's behaviour). A silent
index shift would put every height on the wrong node — a staircase with no warning — so the
fallback is mandatory, not defensive.

**A second guard, at the WRITE end (found in recon).** The node count does not catch a save that
lands mid-drag: one anchor has moved, the lattice is a commit behind, and the count still
matches — so the file would pin the OLD ground to the NEW shape and the loader could not tell.
`SaveRouteV2` therefore re-checks the invariant `ExpandAnchors` guarantees (anchor *a* sits on
node `sum(spanCounts[0..a-1])`, within 5 cm on X/Y) and writes **no** `<Heights>` when it fails,
which lands the track on the chord — the safe answer.

**VERSION.** Writer emits 3; the reader accepts 2 and 3 (`TrackLoader.cs:117` refuses anything
but 2 today). A Version-2 file has no `<Heights>`, derives exactly as now, and says so in one
Info line.

**CREATOR SIDE.** Two edits: `SaveRouteV2` writes the array from the drawn lattice
`RouteNodes` (the raycast-snapped list `ReportV2ZConfidence` already measures); and
`RebuildV2ApexPass` must apply the same heights to its parity lattice
(`TrackCreatorV2.cs:584`), or the save-time proof compares two different height laws and
prints MISMATCH on a healthy track.

**VERIFICATION.** (1) Build, then load a Version-2 track (Chi2): must log "no stored heights"
and behave exactly as now. (2) His save of a new track: `Count` must equal the node count the
save line reports, and `V2 Z confidence` must now read ~0.00 m — the stored heights ARE the
raycast truth, so any non-zero worst there is a round-trip defect. (3) Save-time parity must
stay MATCH. In-game behaviour stays his to judge.

**STATUS — VERIFIED AT BUILD 2209 on his track `Height`** (20 anchors, 19 spans, 732 nodes,
`Pitch 1.003`, file 8,045 bytes). Save logged `V2 heights: 732 stored node heights applied`,
and the race load the same line plus an IDENTICAL crest and bump field both times: 257 crest
nodes (tightest 35 m at node 307), 342 dips (tightest 71 m at 283), lips 517/539/553/559 with
`lipCrestR` 30.2/99.6/74.3/30.5. Z confidence reads 0.16 m — the snap-vs-raycast residual, not
interpolation (it read 0.21 m on Chi2 under the chord). Every Version-2 file logs `none stored
(Version 2)` and loads on the chord as before. Offline comparison on his file (replicated
field, validated by reproducing the log's own 257/35 m): the chord reported 113 crest nodes
where the stored ground reports 257 — the ground carries 2.3× the crest information on that
route, at max |dZ| 0.91 m.

**⚠️ The parity proof caught a real defect on that same save, and the fix is build 2210.** The
line printed MISMATCH with both sides at 732 nodes / 3 corners, differing by exactly one bump:
the creator's lattice found 4 lips, the loaded file 5 — `b553,545,0.084` present only in the
loaded table, and `b559` reading 0.053 against 0.054. Cause: the creator's parity lattice was
running on the live float Z while the file stores integer centimetres, and half a centimetre is
enough to cross `BumpMinLipDrop` (2 cm) at that node. `RebuildV2ApexPass` now quantises to the
file's centimetre grid — the same argument the 4-decimal anchors already carry, that both sides
must compute from bit-identical inputs for a MISMATCH to mean divergence. The saved FILE was
never wrong: racing loads the 5-bump table (the real one); it was the previewed overlay and the
proof that disagreed.

**DRIVEN — his verdict, 2026-12-02: no change at the wheel.** His words: «It worked fine, as if
nothing under the hood changed, which I think is a good sign.» Read it exactly rather than as
"identical": the two laws disagree hard on that same file (113 crest nodes on the chord against
257 from the stored ground, max |dZ| 0.91 m), so what he drove was not the old field — it was a
fuller field whose extra crests do not bind on `Height`. That is the wanted outcome at both ends
(correct input, unchanged racing line), but it does not yet prove the feature where it matters:
the discriminating route is one with a TIGHT, MID-SPAN crest, because that is the crest the chord
deleted and the only one the cap law acts on. Named here so a future drive is aimed rather than
lucky; nothing is owed on it.

**Companion:** the format's own question — whether V2 saves as JSON while V1 stays XML — is
written up separately in `TRACK-FORMAT-JSON-V2.md` (PARKED as a possibility on his 2026-12-02
instruction: notes only, no code, no schedule). Read it there rather than growing this file.

## The lane entry law, and the exit half on hold (2026-12-02, build 2217)

Shipped: `BuildLaneField` sizes the entry by DISTANCE, not by node count —
`runIn = clamp(1.2·R, one track width, six half widths)`, stopping at the previous apex — and
writes ONE smoothstep of that distance (`Racer.ProtoEntryShare(t, 0f)`): +1 at the apex, −1 at the
outer edge, or +1 → 0 where `ApexAllowsOutsideApproach` refuses the outside. The forward (exit)
pass and the cubic-plus-constant-arc geometry are gone, along with ~90 lines.

**Why 1.2 radii.** L/R is not merely a ratio, it is the angle the road turns during the prep, in
radians. A fixed metre gate gave a hairpin 2.4 radii (134° of road) and a sweeper 1.2 (69°), and he
reported exactly that imbalance on FigureightV2: apex 725 (R 13, L/R 2.34) "bad", apex 2126 (R 15,
2.41) "misshapen", apex 226 (R 30, 1.20) "decent". Holding L/R makes every corner one manoeuvre.

His verdict on 2217: «Works BUT remember the half we didn't care about? The end tail.» The entry
law is accepted; the exit is the open half, **on hold by his instruction.**

**The exit, designed and not built.** It is the same function run forward, but its far end must
land on whatever the NEXT entry starts at: `X = −inside_next / inside`, which yields −1 (finish
on the other side) for a same-handed pair and +1 (stay put) for an opposite-handed one — because
the inside of one corner is the outside of the next. Length is compressed to end exactly at the
next shaped start, so the two regions hand over at a matched value. The blend is one line:
`share = 1 + (X − 1)·(1 − ProtoEntryShare(t)) / 2`.

Blocked not on maths but on the reader: `Racer.cs:830` releases the held corner the instant the
car passes the **apex** (`HasPassedApex(previousLaneCorner.Node)`), and `following` requires
`SignedMetresToNode(apex) > 0`, so a written exit would be drawn and ignored — the exact state
before 2217. The fix is the documented rule (release on the shaped end, reusing `HasPassedApex`
against `LaneShapeExit`), but it moves adoption of the next corner later by the exit length, and
that is the change that can yank a line out mid-corner. That risk is why it waits.

Dead since 2217, to be deleted in a cleanup pass once the law is settled:
`LaneFieldRampMinNodes`, `LaneFieldRampMaxNodes`, `LaneShapeApexHoldNodes`, `LaneShapeMinExitNodes`,
`LaneSmoothStep`, and the development row that writes `LaneShapeAngleScale` — a knob that no longer
reaches the builder and therefore looks alive while doing nothing.

## Discipline

Every landed item updates its status line here in the same pass; every claim about
the code carries file:line re-verified this session; a phase is done when its
acceptance test holds, not when its code compiles (compile-only until he drives).
