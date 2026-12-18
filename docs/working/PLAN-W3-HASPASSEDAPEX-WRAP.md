# HasPassedApex wrap join — W3 pass

Status: **IMPLEMENTED at build 2458 (`91209d65a02df1b4`), compile-only until driven. Pre-hook reviewed (needs-change, four doc corrections adopted; no code objection). Post-hook reviewed (verdict sound). Lead re-read done twice (landed diff incl. the host-patch span; final diff).** Written 2026-12-18 against `src/Racer.cs` (6124 lines) at commit `979fcd1` (build 2457). Registered by the W2 pre-hook (deleg_d1717899) and confirmed by its post-hook's full-`%` census (54 lines classified; this is the only surviving bare-% + conditional-fix-up construction). Owner's order stands (one task per full cycle; behaviour 1:1 or very close; I decide alone and note decisions).

## Scope and non-goals

One task: the last bare-%-plus-fix-up construction in `src/` becomes a `TrackLoader.Wrap` call. After this cycle the `%`-family survivor set is closed by enumeration: Wrap's own body, the registered shape-4 bare-`%` sites (non-negativity proofs, not this construction), the unconditional pre-add `(x + count) % count` family (`Racer.cs:2892`, `AutosportRacingSystem.cs:3246`/`:3275-3276`, plus the non-negative-operand `:2418-2419` variant — named by the post-hook so the enumeration is airtight; each verified safe by range construction, none a wrap-plus-fix-up), and the difference-wrap laws (`ForwardNodeDistance`, `WrappedNodeDelta`, `ArcSpan`) that must not spell through `Wrap`.

- **The site:** `HasPassedApex` (`Racer.cs:5303-5317`), lines 5311-5313:
  ```csharp
  int delta = apexNode - startNode;
  delta %= count;
  if (delta < 0) delta += count;
  ```
  This is the identical construction W1 converted at `Racer.cs:4717` and W2 at the crest scan — `%=` plus a conditional fix-up instead of a fresh `%`. The negative path is load-bearing: across the lap seam, `apexNode - startNode` goes negative (apex node just past the raw start index) and the fix-up lands the delta in `[0, count)`, which the odometer comparison at `:5314` then relies on.
- **Guards stay exactly as they are:** the `apexNode < 0` return (`:5305`), the point-to-point early return (`:5306` — the method never wraps on a p2p track), and the `count <= 0` return (`:5309`) all precede the conversion site, so `Wrap`'s divisor is ≥ 1 exactly as the `%=` was.
- **Non-goals:** `ForwardNodeDistance` (`Racer.cs:3611-3616`, the one-subtraction lap wrap used at `:5316`) — a different law (forward distance from the car, p2p raw) and proven sufficient in H1's census; untouched. `WrappedNodeDelta` (`:4772`, signed shortest-delta) — genuinely different, untouched. `ArcSpan` (`TrackLoader.cs:801-806`, subtraction + `+= count` fix-up + `Math.Max(0, span)` clamp) — a forward-span difference law in the same class as `ForwardNodeDistance`, named in no earlier plan of the family (pre-hook census correction); untouched, registered here as a classified survivor. No other site joins.

## The change (three lines → one)

```csharp
int startNode = _lapStartNode >= 0 ? _lapStartNode : CurrentTrackPoint.Node;
int delta = TrackLoader.Wrap(apexNode - startNode, count);
```

- **Equivalence:** `Wrap(x, count)` is `x % count` with the same negative fix-up — identical for every int x and count > 0, including negative deltas and the `delta == 0` boundary (apex == start node). The `%=` form and the `%` form differ only in spelling; both truncate toward zero in C#.
- **Live blast radius (my decision to scope by):** 12 call sites (grep-verified: `:457`, `:468`, `:912`, `:1112`, `:1465`, `:2598`, `:2964`, `:3535`, `:3538` (divebomb release log), `:3572`, `:5080`, `:5114` + definition) — lane-corner release, corner-speed verdict gate, divebomb/defend card ends, apex leapfrog shift. All read the boolean, never the delta directly except `:5314`'s odometer comparison inside the method. Per-frame cost: one static call replacing two inline statements — JIT-inlinable, noise.

## Acceptance

- Build green, triple-hash deployed, quote the green build.
- Grep proof: `delta %= count` and `if (delta < 0) delta += count;` gone from `Racer.cs`; a full-`%` census over `src/` leaves zero bare-%-plus-fix-up constructions.
- Value proof without a drive: the equivalence is arithmetic (same proof as W1/W2, execution-verified there); `HasPassedApex`'s verdicts feed logs (`LogApexEvent("Lane", false, …)` at the `:912` release site) — a drive is the regression check, not a requirement (standing label).

## Review record

- Pre-hook (glm-5.3-flash/ollama-cloud, deleg_61d9003e, verdict **needs-change**, no code objection): the conversion is provably value-identical for every int and count>0. Domain traced at all 12 callers (corner-table nodes or captured ints reset to −1 on teardown; the apex queue is membership-gated against `ARS.Corners`; `startNode` writers all in `[0, count)`; `apexNode >= count` unreachable — and even if a stale node arrived, both spellings return the same boolean with `:5316` fed the same raw value). Four doc corrections adopted: (1) the 12th call site `Racer.cs:3538` (divebomb release log) added to the blast-radius list — count was right, enumeration wrong; (2) `ArcSpan` (`TrackLoader.cs:801-806`) named as a classified difference-law survivor in the non-goals so the survivor set closes by enumeration; (3) `ForwardNodeDistance` anchor corrected to `:3611-3616`; (4) change size corrected to three lines → one. Lead verified (1) and (2) in source this turn. Rejected: none.
- Post-hook (glm-5.3-flash/ollama-cloud, deleg_b326733b, verdict **sound**): execution-proven zero divergences (counts 1..199, 12345, 2³⁰, 2³¹−1 × deltas incl. ±int extremes); changed surface is the single hunk; the host-patch span verified whole-method on disk (no collateral); census over `src/` leaves zero bare-%-plus-conditional-fix-up sites, with `ForwardNodeDistance`/`WrappedNodeDelta`/`ArcSpan` byte-untouched. Minors adopted as doc fixes: VERIFY-NOW header re-pinned to 2458 with a BY section in the same pass; the unconditional pre-add `(x + count) % count` family named in the survivor enumeration above so it closes airtight.
- Lead re-read: done on the plan's equivalence argument, on the landed diff (including the host-patch span), and on the final commit diff — identical values everywhere; the delta stays method-local with its sole reader at the odometer comparison.

## Open questions for the reviewer

1. Re-trace the delta domain: `apexNode ∈ [0, count)` (guarded by callers? the method itself guards `< 0` at `:5305` but not `>= count` — check callers), `startNode` from `_lapStartNode` or `CurrentTrackPoint.Node` — can either exceed `[0, count)`? Does `Wrap` agree with the two-liner on every reachable (apexNode, startNode, count), including `apexNode >= count` if a caller ever passes one?
2. Census close-out: after this conversion, does ANY `%` + conditional-fix-up construction (if- or ternary-form) survive in `src/`? Re-run the full inventory (`% count`, `%=`, `+= count` fix-ups) and name survivors with their classification.
3. The `:5309` count guard: `Wrap` divides by count — is the guard's position (after the p2p return, before the conversion) sufficient on every path, exactly as it was for `%=`?
4. Any caller passing an apexNode from a stale table (post-rebuild retained corner) where `apexNode >= count` is reachable — and if so, does the old code's behaviour there (delta computed anyway, `ForwardNodeDistance` at `:5316` also fed) match `Wrap`'s? This is the one place semantics could differ if the old code's `%=` on an out-of-range apex produced a different delta class than `Wrap` — prove it cannot.
