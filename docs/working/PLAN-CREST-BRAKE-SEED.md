# PLAN — Crest before a corner penalises the seeded brake factor

Status: implemented at build 2460 (drive accepted); accept filter tightened at build 2461 on his drive. Written against tree at d0e4033 (clean, build 2459 deployed).
Sources read this turn: Racer.cs (6,122 lines), DataStructures.cs (507), TrackLoader.cs (2,002),
AutosportRacingSystem.cs (4,642), repo AGENTS.md.

## The ask (his words)

«If a corner has a crest before it (lets say 100m) I think the seeded brake factor needs to be
penalised, by -0.2. This way cars know to brake earlier - just in case they catch air.»

Ordering pre-check (verified before this plan): the crest data exists before corner contexts can be
born. Per-node `CrestDipRadius` is written by `ComputePointGeometry` at TrackLoader.cs:313 (full
pass) and :530-553 (incremental), always BEFORE `BuildApexTable` (:317 / :556). Inside
BuildApexTable, crest features build at :921 and `CornersRevision++` lands at :926 — last — so the
Racer revision gate (Racer.cs:548-549) can only birth contexts after both corners and crest data
exist. No ordering hazard.

## Why the mechanism, and what it is not

`BrakeFactor` multiplies deceleration directly in the braking law (Racer.cs:5358: `decel =
brakingAbility * surfaceGrip * Handling.Gravity * EffectiveBrakeFactor(apexNode)`); lower factor =
longer planned braking run = earlier onset. The seed is 0.8 (`CornerContext.BrakeFactorSeed`,
DataStructures.cs:451); minus 0.2 lands at 0.6, inside the learner's legal band 0.33-1.30
(Racer.cs:382-383).

This fills the one gap the existing crest machinery leaves: the crest ceiling and the mark blends
cap the SPEED a car may cross a crest at (marks via `ApplyMarkCrest`, corners via
`CornerCrestCeiling` within ±30 nodes), but a crest sitting inside the BRAKING RUN thins braking
grip while the plan still assumes full deceleration through it. Nothing models that today. The
penalty is the compensating prior; the brake learner is the verdict (falls on hot arrivals, rises
flat 0.1 a pass, clamp 0.33-1.30 — unchanged).

## Mechanics

One helper in TrackLoader.cs beside `NodeBehind` (:1323), reusing its walk primitives
(`TryResolveNode`, `HorizontalDistance` — wrap- and p2p-safe), one scan per step instead of a
second walk:

    public static bool CrestSitsWithinMetersBehind(int node, float meters, int count,
        out int crestNode, out float crestRadius)

Walk backward from `node` accumulating horizontal distance up to `meters` (the 200-step cap in
`NodeBehind`'s pattern is safe: loader pitch is ≤ 1.5 m after densify, so 100 m is ≤ 67 steps).
At each prior node, test `TrackPoints[previous].CrestDipRadius`: a hit is `0 < radius <=
ARS.CrestBlendZeroRadiusMeters` (800 — the system's own "no bite" line; also well under the
~3200 m noise floor a 1 cm height quantisation over the 16 m crest chord can produce, so
quantisation flicker cannot qualify). First hit returns its node and radius; walk end or seam
returns false.

One bench switch in the TrackSpeed block (Racer.cs:22-25 area, "every track-derived speed law
carries one" is the file's own convention, Racer.cs:15):

    public static readonly bool CrestBrakeSeed = true;

Two consts in Racer.cs beside the brake-learner consts (:382-398):

    const float CrestSeedLookbackMeters = 100f;   // his number
    const float CrestSeedBrakePenalty = 0.2f;     // his number

Birth site (Racer.cs:557, the `else` that births a net-new corner):

    float brakeSeed = TrackSpeed.CrestBrakeSeed
        && TrackLoader.CrestSitsWithinMetersBehind(corner.StartNode,
            CrestSeedLookbackMeters, ARS.TrackPoints.Count, out _, out _)
        ? Math.Max(BrakeFactorMin, CornerContext.BrakeFactorSeed - CrestSeedBrakePenalty)
        : CornerContext.BrakeFactorSeed;
    _cornerContexts[corner.Node] = new CornerContext { Point = corner, BrakeFactor = brakeSeed };

Guard: `corner.StartNode == -1` (synthesised corner points) → the helper returns false, seed stays
raw. Count is freshly `ARS.TrackPoints.Count` at call. The `Max` floor is inert today (0.60 is
in-band) and guards a future penalty above 0.47.

Log line at birth when penalised (Info), gated to one racer — `_cornerContexts` is per-racer
instance state (Racer.cs:407 area), so an ungated line is grid × net-new corners:

    if (ReferenceEquals(this, ARS.PlayerRacer))
        ARS.Log(ARS.LogImportance.Info, "Corner node <N>: crest node <Y> R=<Z> m sits <d> m before start — brake seed 0.60 (0.80 - penalty)");

## Non-goals

- No speed-side change: marks/ceiling own crossing speed; this only moves the brake prior.
- No change to the brake learner's own law, bands or steps.
- No menu row (constants in code, batch convention).
- Route-term approach braking to marks keeps its own law — the ask is the corner brake factor.
- No distance-inflation alternative (rejected: same effect, units out of the plan's currency).
- No region-membership test (rejected: the 800 m ceiling already keeps noise out, and per-node
  radius is the layer proven to exist before corners).

## Risks, stated

- Speed-blind window: a crest 130 m back can still sit inside a high-speed run (missed); a slow
  approach wastes the penalty (small lap cost). Accepted for v1 on his number; refinement (window
  scaled to the mark's approach speed) only if his drive shows either case.
- Wide reach: FigureightV2 carries 1154 crest nodes (ARS.log, build 2459, tightest 58 m), so many
  corners may sit behind a crest and take 0.60. The ceiling filters noise, not frequency.
- Learner may cancel it by design — corners that prove fine rise 0.1/pass toward the cap.
- Birth-only semantics (reviewer): a retained context (Racer.cs:554-555) never re-derives its
  seed; if a track edit migrates `StartNode` relative to a crest, the retained context keeps the
  seed it was born with. Accepted — the learner recovers the difference within a pass or two.
- Overlap intent (reviewer): a corner whose detected span reaches inside a crest run penalises —
  the first prior node is already crest-positive — which is the desired case, not a defect.
- Transient: `BrakeFactorForApex` fallback (Racer.cs:507) returns the raw seed until a context
  exists; first ticks after load only.

Effort: S (~50-60 lines, 2 changed spans in Racer.cs, 1 helper in TrackLoader.cs, plan + ledger).
Compile-only until he drives.

## Open questions for the reviewer

- Racer.cs:524-532 (`CornerContextForWrite`) births contexts too, for apex nodes without a live
  corner (no `Point`). Keeping it on the raw seed means such a birth is never crest-penalised;
  routing it through a geometry lookup would need an `ARS.Corners` search per birth. Recommend raw
  seed there — the path only fires for non-corner nodes. Agree?
- Ceiling: 800 (`CrestBlendZeroRadiusMeters`) vs the ±30-node cap's 500 (`CrestNodeRouteRadiusMaxMeters`)
  vs no ceiling. 800 aligns with where the blend law stops biting and stays above quantisation
  noise; 500 is stricter but a different line's meaning. Agree with 800?
- The log line: any volume concern with one line per penalised corner per revision bump?

## Review record (pre-hook deleg_3fa0f287, glm-5.3-flash, 2026-12-18)

All anchors verified accurate; verdict: mechanism sound, two required changes, both adopted:
- Bench switch `TrackSpeed.CrestBrakeSeed` added to the Mechanics (file convention, Racer.cs:15).
- Birth log gated to `ReferenceEquals(this, ARS.PlayerRacer)` (per-racer context map, no grid
  spam). Sign convention double-checked by the reviewer: `CrestCurvature` returns negated
  curvature (AutosportRacingSystem.cs:3235), crest reads positive — the plan's test stands.
- Open question 1 — write-path birth (:528, raw seed): agreed raw, reviewer's sharper reason
  adopted: TryGetCornerContext syncs first (:516), so that birth only fires for apexes absent
  from ARS.Corners, which the next gate wipes as stale (:560-563); a geometry lookup would serve
  contexts that die on the next bump.
- Open question 2 — ceiling 800: agreed, reviewer's asymmetry reason adopted: a false hit costs
  one early brake point the learner recovers at +0.1/pass; a miss is catch-air with no prior.
  Also the speed side still partially bites 500-800 (CrestBlendForRadius), so 500 would ignore
  crests the ceiling acts on, and the detector's own soft-read bound (~600 m, TrackLoader.cs:410)
  sits inside the band.
- Open question 3 — log volume: real concern, fixed by the single-racer gate.
- Rejected after review: the CrestRegions interval-query variant (viable; the field-level walk
  matches the field's own authorship order, TrackLoader.cs:1344-1346). Kept as the v1.

## Post-hook record (deleg_9390b427, glm-5.3-flash, 2026-12-18)

Verdict: **sound**, zero real findings. Blast radius read in source: BrakeFactor's readers are
`BrakeFactorForApex` / `EffectiveBrakeFactor` (DiveBomb bonus adds on top, pre-existing and
unclamped) into `ApexBrakingSpeed`'s ramp; a lower factor flattens the ramp at every distance so
the brake point moves earlier against the same aim node — nothing speed-side double-counts, the
crest caps are separate laws. Walk cost ≤200 steps once per net-new corner per racer per revision.

Partial findings, disposition (no code folded — all are tuning coarseness or pre-existing shape):
1. Test-before-hop boundary: a crest up to one node past the 100 m window can qualify — identical
   shape to the house walks `NodeAhead`/`NodeBehind`; harmless at loader pitch. Accepted.
2. Binary cutoff vs graded blend: a 600 m crest carries runtime blend 0.5 yet takes the full —
0.2 seed. The ask is binary; fold a graded seed only if his drive shows over-caution on gentle
   routes (the plan's flagged refinement, same family as the speed-blind window).
3. Crest peak exactly at `StartNode` not seen by the walk (starts at node−1): measure-zero, and
   the corner's own apex crest ceiling covers crest-on-corner physics. Accepted.
4. Synthesised-apex contexts birth the plain seed (the plan's open question 1, agreed): the
   write-path birth serves no live corner and dies on the next revision gate.
Line-number corrections (my own edits moved the spans, not defects): the decel law now reads at
Racer.cs:5376-5385, `TryResolveNode` at TrackLoader.cs:1518-1529. Docs synced in this pass:
`docs/DESIGN.md` §crest (no-numbers prose), ars skill `references/brake-chain-and-learner.md`
(identifier-level law block), ars `SKILL.md` crest bullet, this status line. `TEST-PLAN.md` not
touched: it is a stale-era file (header still names build 483); the live drive tracking is the
ledger's CA section.

## Post-drive adjustment (Edd, build 2461)

Drive verdict on 2460: «Tested and yeah I see the reductions. Bit aggressive too.» — the seed fires
and is visible; too many corners qualified. His call: only crests tighter than a fresh ceiling seed
— `CrestSeedRadiusMaxMeters` (200) replaces the blend zero (800) as the accept line, and the
detector now takes it as a parameter so the helper stays a question and the seed owns its own line.
Physics check behind the number: at the shipped Max Crest Lift, a 200 m crest binds the no-fly
ceiling near 89 mph and a 400 m one near 125 — 200 targets the sharp ones, and stays well inside
the detector's reliable-read band (flatter than ~600 m the read goes soft). One trade named at the
change: the walk reads nodes, so a region whose tight peak node sits just past the 100 m window
with only gentle shoulders inside now misses, where 800 could have caught a shoulder; acceptable —
the drive is again the verdict. Post-hook partial #2 (binary vs graded) now bites only inside the
≤200 band. Rebuild green: 2461, hash triple `2c47e54f94295c7b`, ledger CA appended.
