# Shared tightest-sweep window — C1 pass

Status: **IMPLEMENTED at build 2452 (`f2c97c5e0b4b0608`; 2451 was the code, 2452 the post-hook comment fold), compile-only until driven. Pre-hook reviewed (needs-change, all minors adopted as plan-text; no code shape change). Post-hook reviewed (verdict sound). Lead re-read done twice (equivalence argument; final diff).** Written 2026-12-18 against `src/AutosportRacingSystem.cs` (4649 lines), `src/TrackLoader.cs` (1976 lines), `src/Racer.cs` (6125 lines) at commit `36a9024` (build 2450). Owner's order: «As long as behavior is 1:1 or very close to 1:1 I agree to all. Now — take it slow, one full cycle per task. pre,post review, a re-read from you too, a commit, move on. I'll be doing something else, you are alone. Decide alone, note your decisions.»

## Scope and non-goals

One task, one cycle: the two bodies that compute "the tightest `SweepCurveRadius` over a node window" become one shared helper. No other task in this cycle.

- **Both bodies:**
  - Marks loop — `AutosportRacingSystem.cs:77-88`: `worst = 999f`; for `off` in `[-20, +20]`, `n = node + off`; point-to-point skips out-of-range offsets, circuits wrap `((n % count) + count) % count`; writes `GovernsRadius = worst` (`:92`).
  - `ApexWindowRadiusAt` — `TrackLoader.cs:1748-1758`: `tightest = 999f`; for `step` in `[-backNodes, +forwardNodes]`, `node = ARS.IsPointToPoint ? apexNode + step : Wrap(apexNode + step, count)`; tightest of `TrackPoints[node].SweepCurveRadius`. Callers: `:1616` (detect, window clamped to the detected region: `back = min(20, apexPosition - regionStart)`, `forward = min(20, regionEnd - apexPosition)`) and `:1745` (merge, clamped to the survivor's entrance/exit distances). Both bodies run over the same lattice with the same wrap policy; `TrackLoader.Wrap` (`:1857`) is the shared spelling inside TrackLoader, the marks loop spells it inline.
- **Non-goals (later cycles, each its own cycle):** C2 span-scan collapsee (`IsWorthAnApex` gap walk, region tightest), C3 mark surface grip, D crest scan/apply unification, wrap-spelling unification outside these two bodies. `ComputeRouteRadius` (live chord circumradius, `Racer.cs:5549`) stays — different law. `RouteRadiusWindow` (`Racer.cs:4968-5006`) is a third windowed tightest-Sweep body (seed 999f, min over a forward-only window, `WrappedNode` per offset) — same reading lattice, different law (look-ahead spanned by speed in seconds, clamped to count-1, plus steepest-descent and tightestNode side-outputs, per-frame per-racer). Not a join-now candidate: folding a per-frame path into a load-time helper couples temperatures for zero behaviour gain. (Pre-hook finding 1; verified in source.)

## Shared plumbing

- **Decision (mine): the helper lives in `TrackLoader`** as `internal static float TightestSweepWindow(int centreNode, int backNodes, int forwardNodes, int count)`, next to `ApexWindowRadiusAt`'s current home and `Wrap`. Reason: `ApexWindowRadiusAt` and its two callers are all TrackLoader; the marks loop in `AutosportRacingSystem.cs` calls `TrackLoader.TightestSweepWindow(node, SpeedPointHalfWindowNodes, SpeedPointHalfWindowNodes, count)`. `TrackLoader` is already the shared geometry owner (`Wrap`, `NodeAhead`, `ArcNode`).
- **Decision (mine): the helper owns the track-type branch.** Point-to-point: out-of-range steps are skipped (the marks loop's behaviour today; `ApexWindowRadiusAt`'s p2p branch indexes `apexNode + step` unguarded, safe only because its callers clamp back/forward to the region — the helper makes that safety structural instead of caller-dependent). Circuit: `Wrap(centre + step, count)`. On a point-to-point track with a window extending past an end, the helper therefore skips where `ApexWindowRadiusAt` today would throw — but no caller does that (both clamp), so the observable values are identical: **behaviour 1:1 on every reachable path, strictly safer off-path.** This is the one deliberate hardening inside an otherwise pure extraction.
- Empty window (`count == 0`): the guard is defensive only — unreachable at all three sites today (marks loop never runs below 20 nodes, `AutosportRacingSystem.cs:68,72`; the apex scan returns early at `TrackLoader.cs:820`). The modulo-by-zero hazard is the apex/circuit branch alone (`Wrap`, `:1859`, `index % 0`); the helper returns `999f` (the bodies' own seed) behind a named boolean and a `/* Concept title */` comment per repo style. C# 7.3 ceiling respected; named booleans; no ternary introduced. (Pre-hook finding 2 — corrects the earlier "both bodies" wording.)
- Equivalence note: the `:1616` clamp binds in node space only because on point-to-point `scanStart == 0` (`TrackLoader.cs:827`), so scan positions equal raw node indices and `apexPosition - regionStart` is a true node distance. On circuits the clamp is position-space, yet `node(apexPosition + s) = Wrap(scanStart + apexPosition + s) = Wrap(apexNode + s)` — a content-identical window, and `Wrap` makes safety trivial. A comment near the helper carries this: "p2p clamp equivalence relies on scanStart == 0 (positions == indices); re-derive if a future cycle makes the scan apex-relative." (Pre-hook finding 3.)

## The change (per item)

1. **Add `TrackLoader.TightestSweepWindow`** (`TrackLoader.cs`, beside `ApexWindowRadiusAt`):
   - signature `(int centreNode, int backNodes, int forwardNodes, int count)`;
   - `/* Tightest sweep window: ... */` concept title;
   - the loop step names the node it reads (`stepNode`), the tightest value accumulates (`tightest`);
   - point-to-point skip and circuit wrap exactly as the marks loop spells them today (the stricter of the two bodies).
2. **Marks loop calls it** (`AutosportRacingSystem.cs:77-88` replaced by one call): `GovernsRadius = TrackLoader.TightestSweepWindow(node, SpeedPointHalfWindowNodes, SpeedPointHalfWindowNodes, count)`. The 2299-defect comment (`:74-76`) survives in substance — the helper's loop never mutates its centre argument; the comment moves with the call or into the helper.
3. **Delete `ApexWindowRadiusAt`; its two callers call the helper** (`TrackLoader.cs:1616`, `:1745`): argument mapping `centre = apexNode/survivorNode`, `back/forward` unchanged. `survivor` path passes `count` already.

## Guards and edge cases

- `count == 0` → `999f` (defensive only; unreachable at all three sites — see Shared plumbing).
- `centreNode` out of range on a circuit: `Wrap` folds any centre into range — identical to both bodies today (marks centres are always in range by construction; apex centres likewise).
- Point-to-point, window past an end: skipped (marks behaviour adopted; apex callers clamp, so no reachable difference).
- `count` mismatched to `ARS.TrackPoints.Count`: callers pass the lattice count they already use (`TrackLoader.cs:1616` passes `count` from the build; marks pass `TrackPoints.Count` at `:67`).

## Acceptance

- `bash build/ars_build.sh` green; sha256 triple proves bin = dist = deployed; quote the green build.
- Value proof without a drive is asymmetric: the marks path is observable (`GovernsRadius` debug draws `AutosportRacingSystem.cs:2285-2303`; live route radius `Racer.cs:5487`), but `ApexWindowRadius` has no log or draw — its only consumer is the silent speed law (`AutosportRacingSystem.cs:3413`, fallback to `DetectedRadius`). The apex path's proof is grep + compile + the unreachable-difference argument; do not hunt for an apex value log. The corner signature line is unchanged in shape (it carries `DetectedRadius`, not the window radius) — stated so the reviewer checks the right line.
- Grep proof: `ApexWindowRadiusAt` zero hits in `src/`; the marks loop body gone (one call remains).
- This is a refactoring task under the owner's «1:1 or very close» rule: **compile-only until driven** is still the standing label — a drive is the regression check, not a requirement for the commit.

## Order and effort

Single task. Effort S (~40 lines changed across 2 files). Risk: low — two apex call sites, both clamped by construction, plus the marks loop's constant window; the only semantic choice (p2p skip) is the marks body's existing behaviour.

## Review record

- Pre-hook (glm-5.3-flash/ollama-cloud, deleg_a7579c77, verdict **needs-change**, no blockers): every behavioural claim verified against source; both apex call sites safe as claimed. Four minors adopted as plan-text fixes above: (1) third windowed body `RouteRadiusWindow` (`Racer.cs:4968-5006`) named as a later cycle; (2) count==0 wording corrected (defensive only, marks body never modulos below 20 nodes); (3) `scanStart == 0` equivalence note added; (4) "two call sites" → two apex sites + marks, and the value-proof asymmetry stated. Open Q1 answered TrackLoader (7 cross-file precedents in `AutosportRacingSystem.cs`); Q2 answered truly unreachable-different (traced `:1616` clamps and `:1745` entrance/exit distances); Q3 answered C2 correctly excluded, with the float.MaxValue-vs-999 seed tripwire recorded for C2. Lead verified findings 1–2 in source this turn. Rejected: none.
- Post-hook (glm-5.3-flash/ollama-cloud, deleg_f79942b5, verdict **sound**): the 1:1 claim survived every attack; both traced deltas are unreachable-hardening (p2p out-of-range step now skipped instead of indexed; count≤0 returns 999 instead of a Wrap divide-by-zero). Minors: the `count == TrackPoints.Count` contract pinned in the helper comment (adopted at 2452); the 2299 comment now asserts an invariant the helper guarantees structurally — accepted as the right trade, substance preserved; nits (`latticeIsEmpty` naming, `stepIsLive` dead on the circuit branch, kept ternary) left as-is and recorded here. No majors, no blockers; no other caller of the deleted body (grep-closed by the reviewer).
- Lead re-read: done before implementation (spans read in-turn), on the landed diff, and on the final diff after the comment fold — equivalence holds; no behaviour delta on any reachable path.

## Open questions for the reviewer

1. Is `TrackLoader` the right home, or does the marks' ownership of `SpeedPointHalfWindowNodes` argue for the helper living beside `EnsureSpeedPointMarks` in `AutosportRacingSystem.cs` with TrackLoader calling across? (My lean: TrackLoader owns lattice geometry; `Wrap` precedent at `TrackLoader.cs:1857`.)
2. Any reachable caller of either body where centre/back/forward can exceed what I claim — i.e. is the p2p-skip adoption truly unreachable-different for the apex path?
3. Does any other site compute a tightest-over-window that should join this helper in the same cycle (e.g. the region scan at `TrackLoader.cs:1535-1539`, the `IsWorthAnApex` gap walk `:1510-1515`)? My call: those are C2, later cycle — say if you disagree.
