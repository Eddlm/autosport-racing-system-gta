# Region tightest via the shared window — C2 pass

Status: **IMPLEMENTED at build 2453 (`9ed2632cbcb06083`), compile-only until driven. Pre-hook reviewed (needs-change, both minors adopted as plan-text; guarantee weakened to the first-node form). Post-hook reviewed (verdict sound). Lead re-read done twice (resolution argument; landed diff).** Written 2026-12-18 against `src/TrackLoader.cs` (1985 lines) at commit `f914e5e` (build 2452). Previous cycle: `docs/working/PLAN-C1-SHARED-SWEEP-WINDOW.md`. Owner's order stands (one task per full cycle; behaviour 1:1 or very close; I decide alone and note decisions).

## Scope and non-goals

One task: the corner-region tightest-radius scan in `AddCornerRegion` calls the shared `TrackLoader.TightestSweepWindow` instead of its own loop.

- **The body:** `TrackLoader.cs:1534-1539` — `tightestRadius = float.MaxValue`; for `position` in `[startPosition, endPosition]`, tightest of `TrackPoints[scanNodes[position]].SweepCurveRadius`. `scanNodes` is the detection scan's node list (`:840-847`): on point-to-point `scanNodes[i] == i`; on circuits `scanNodes[i] == Wrap(scanStart + i, count)`. So the region is a contiguous node window `[scanNodes[startPosition], scanNodes[endPosition]]` in scan order.
- **Non-goals:**
  - `IsWorthAnApex`'s gap walk (`TrackLoader.cs:1510-1515`) — **stays its own body (my decision).** It is an existence predicate ("any node between the apexes at or over `CornerCeilingMeters` → worthy"), not a tightest-value scan: early-true exit, `break` on out-of-range, forward-only from `previous.Node + 1` to `corner.Node - 1` (exclusive both ends). Folding it into a min helper would need a max-helper plus an exclusion-shaped window — a second helper for one caller. The C1 pre-hook already ruled "different laws (… and a forward-only any-node-over-ceiling existence predicate with break/early-true — not a min at all)". Untouched this cycle.
  - The apex-position first-hit loop (`:1543-1550`) and the `CornerSurfaceGrip` span scan (`:613-624`, already shared) — untouched; not this task.
  - C3 mark surface grip, D crest unification, wrap-spelling unification — later cycles.

## The change

1. **Replace `:1534-1539` with one call:** `float tightestRadius = TightestSweepWindow(scanNodes[startPosition], startPositionDistanceBack, endPositionDistanceForward, count)` where the back/forward counts are `apexPosition - startPosition` / `endPosition - apexPosition` — **but `apexPosition` is computed from `tightestRadius` (`:1541-1550`), so the window cannot be centred on the apex.** The region window is centred on `startPosition`'s node with back = 0, forward = `endPosition - startPosition`:
   `TightestSweepWindow(scanNodes[startPosition], 0, endPosition - startPosition, count)`.
   Equivalence (my trace, to be attacked):
   - Circuit: `Wrap(scanNodes[startPosition] + step, count) == scanNodes[startPosition + step]` for `step` in `[0, regionNodes]`, because `scanNodes` is exactly that wrap walk (`:843-845`). Identical node set, identical order.
   - Point-to-point: `scanNodes[i] == i` (`scanStart == 0`, `:827`), so `scanNodes[startPosition] + step == scanNodes[startPosition + step]`, all in `[0, count)` because scan positions are in range (`:846`). Identical.
2. **The seed tripwire (C1 pre-hook Q3):** the region loop seeds `float.MaxValue`; the helper seeds `999f`. Values agree whenever the region contains at least one finite radius below 999f. The guarantee (corrected by the C2 pre-hook, verified in source by the lead): the region's **first** node is always a corner-signal node — `cornerStartPosition` is set only at `cornerSignal && direction != 0` (`TrackLoader.cs:863-869`, signal = radius < 150 at `:859`) and passed unchanged at every close (`:875`, `:889`, `:898`) — so the min is set at the first iteration in both bodies and neither seed survives. (Relaxed nodes ride inside the region — `:882-885` — so "≥8 sub-150 nodes" would be a false invariant; it does not hold and is not claimed.) Reinforced: `SweepCurveRadius` itself can never be NaN/∞ (`SweptRadius`/`Circumradius2D` filter at `:439`, `:1863`; fallback 999f at `DataStructures.cs:373`, `TrackLoader.cs:453-454`), so the `:1553` NaN/∞ filter is dead in both worlds and untouched. **Decision (mine): proceed, with the first-node guarantee pinned in the call's comment.**
3. **NaN behaviour preserved:** the old loop propagates NaN (a NaN radius never wins `<`, so NaN nodes are silently skipped by the min — wait: `if (radius < tightestRadius)` with radius NaN is false, so NaN is skipped, same as the helper). `:1553`'s NaN/∞ filter on the result is unchanged. No delta.

## Guards and edge cases

- `endPosition - startPosition` ≥ 0 by the `:1521` guard (`endPosition < startPosition` returns) — forward window non-negative.
- Region nodes ≥ 8 guaranteed by the `:1523` floor check before the scan.
- `count` is the build's lattice count (same contract as the helper's other callers).

## Acceptance

- Build green, triple-hash deployed, quote the green build.
- Value proof: the tightest feeds `DetectedRadius` (`:1551`), the apex pick via `apexTolerance` (`:1542-1550`) and `EntranceStep`/`ExitStep` thresholds (`:1568-1569`); the log lines at `:1561` (start-line reject), `:1609-1611` (blur reject text — the blur DECISION at `:1607` reads Angles only, radius-independent), `:1629-1631` (corner open) and `:1636` (not-worthy) must read identically.
- Grep proof: the `:1534-1539` loop gone; `TightestSweepWindow` callers now three in TrackLoader (+ marks).
- Compile-only until driven (standing label); a drive is the regression check.

## Review record

- Pre-hook (glm-5.3-flash/ollama-cloud, deleg_6b0dad85, verdict **needs-change**, no blockers/majors): every behavioural claim survived source attack; two plan-text minors adopted — (1) the "≥8 sub-150 nodes" guarantee replaced by the weaker sufficient one (region's first node is always a corner-signal node, `TrackLoader.cs:863-869`; relaxed nodes ride inside) — lead verified in source; (2) acceptance value-proof list corrected (blur decision is radius-independent; EntranceStep/ExitStep and reject-log lines added). Nits recorded: `SweepCurveRadius` can never be NaN/∞ so `:1553` is dead in both worlds; the call comment must be a `/* Concept title */`. Open Qs answered: Q1 guarantee confirmed (weaker form); Q2 no seam case (positional identity); Q3 `IsWorthAnApex` exclusion right (existential walk; span-walk generalization is C3); Q4 nothing missed. Rejected: none.
- Post-hook (glm-5.3-flash/ollama-cloud, deleg_5e451afe, verdict **sound**): no reachable behaviour delta on any path; call arguments verified not swapped (back=0 walk = the deleted loop's positional span, seam-crossing included); first-node guarantee confirmed at BOTH setter sites (`:866` entry and `:876` direction flip), all three closes passing it unchanged; `SweepCurveRadius` proven never NaN/∞ so the `:1553` filter is dead in both worlds. Minors adopted: VERIFY-NOW header re-pinned to 2453 and a BT section added in the same pass (the ledger was stale at review time); the two-setter citation recorded here. Nit recorded, not acted on: a stale `Util/shvdn-compat` fork of TrackLoader.cs exists outside the build (pre-existing, not compiled).
- Lead re-read: done on the plan's equivalence argument, on the landed diff, and again on the final commit diff — identical node set/order both track types; seed unreachable-different via the first-node guarantee.

## Open questions for the reviewer

1. Refute or confirm the seed guarantee: is `CornerCeilingMeters` < 999f, and does the detection scan (`:854-889`) guarantee ≥8 region nodes strictly below it — making `float.MaxValue` vs `999f` unreachable-different? Quote the constant and the scan lines.
2. The circuit equivalence `Wrap(scanNodes[start] + step) == scanNodes[start + step]` — any seam case where it breaks (scanStart, region crossing the wrap boundary)?
3. Is excluding `IsWorthAnApex` right, or does a shared span-walk helper (from-node, to-node, predicate) earn its keep now that `CornerSurfaceGrip` already walks spans the same way?
4. Any other tightest-over-span body in the detection path I have not named (the `EntranceStep`/`ExitStep` walks, `RadiusOpenedOverNodes` `:1721-1733`)?
