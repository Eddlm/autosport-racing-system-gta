# Crest-scan wrap join — W2 pass

Status: **IMPLEMENTED at build 2457 (`d174b55fef8375f7`), compile-only until driven. Pre-hook reviewed (needs-change, census corrected — HasPassedApex registered as the W3 join; no code objection). Post-hook reviewed (verdict sound). Lead re-read done twice (landed diff; final diff).** Written 2026-12-18 against `src/AutosportRacingSystem.cs` (4642 lines) at commit `866bb43` (build 2456). Registered by the W1 post-hook as the deliberate next-cycle join its classification left inconsistent. Owner's order stands (one task per full cycle; behaviour 1:1 or very close; I decide alone and note decisions).

## Scope and non-goals

One task: the registered crest-scan hand-rolled wrap becomes a `TrackLoader.Wrap` call.

- **The site:** `CornerWorstCrestRadius` (`AutosportRacingSystem.cs:3339-3357`), lines 3348-3349:
  ```csharp
  int index = (corner.Node + offset) % count;
  if (index < 0) index += count;
  ```
  This is structurally the same construction W1 converted at `Racer.cs:4717` (`(node + offset) % count` + negative fix-up, if-form instead of ternary) — the W1 post-hook flagged that leaving it while converting its twin drew a distinction that does not hold. This cycle settles it.
- **Why it was left in W1 (recorded, now superseded):** W1's scope named the `((x % count) + count) % count` idiom family; this site is bare-`%`-plus-fix-up (shape 4), and W1's register named it a next-cycle join. H1's pre-hook additionally warned: the scan's negative-index branch is load-bearing — offsets run −30..+30 around `corner.Node`, so `(corner.Node + offset) % count` goes negative for offsets below −corner.Node, and the fix-up is what lands the index in `[0, count)`. Converting to `Wrap` preserves that exactly (`Wrap` is `%` plus the same fix-up), so the join is safe — but the conversion must not be read as "non-negative assumption": the negative path is exercised here on every corner near the seam.
- **Non-goals:** the rest of `CornerWorstCrestRadius` (the ±30 window, the Sweep≤500 gate at `:3350`, the lazy cache at `:3341`/`:3355`) — untouched; this is W1's deferred spelling join, not a scan unification (D1 recorded why the two crest scans stay separate). No other shape-4 site joins: the W1 post-hook's register (`Racer.cs:4896`, `TrackLoader.cs:493`, `AutosportRacingSystem.cs:2260`/`:2266`/`:2283`, `Racer.cs:2892`/`:5734`, ARS `:2418`/`:3246`/`:3275`) stands as registered-safe-by-construction, each leaning on a non-negativity proof this site does not have. **Census correction (pre-hook, verified by the lead): one more hand-rolled wrap of this exact construction survives — `HasPassedApex` (`Racer.cs:5312-5313`, `delta %= count; if (delta < 0) delta += count;`, circuit-gated at `:5306`, count-guarded at `:5309`). It is live (12 call sites) with a load-bearing negative path across the lap seam. It does NOT join this cycle (one task per cycle — the same discipline that spawned W2 from W1); it is registered as the W3 join.**

## The change (two lines → one)

```csharp
int index = TrackLoader.Wrap(corner.Node + offset, count);
```

- **Guard:** the loop sits inside `if (count > 0 && ...)` (`:3344`), so `Wrap`'s divisor is ≥ 1 exactly as the `%` was. No new guard.
- **Equivalence:** `Wrap(x, count) == (x % count) + (x % count < 0 ? count : 0)` by construction — identical for every int x and count > 0, including the negative-x cases this site exercises. The only delta: one fewer source line.

## Acceptance

- Build green, triple-hash deployed, quote the green build.
- Grep proof: the `if (index < 0) index += count;` line gone from `CornerWorstCrestRadius`; `TrackLoader.Wrap` callers gain exactly this one.
- Value proof without a drive: the crest logs carry the ceiling (`route crest`, `speedpoint term` — D1's BU pass condition covers them at 2454; this cycle adds the corner-side scan spelling, whose output feeds `CornerCrestCeiling` silently). Compile-only until driven (standing label).

## Review record

- Pre-hook (glm-5.3-flash/ollama-cloud, deleg_d1717899, verdict **needs-change**, no code objection): equivalence proven by execution (492,084 pairs incl. the scan's exact domain — zero divergences; boundaries x%count==0 and x==−count agree); guard audit clean (zero calls between capture and reads; `:3344` is exactly the divisor protection `Wrap` needs); blast radius one lazy 61-iteration scan per corner. One major census correction adopted: `HasPassedApex` (`Racer.cs:5312-5313`) is the same `%` + fix-up construction, live with a load-bearing negative path — lead verified in source (circuit gate `:5306`, count guard `:5309`, `delta %= count` at `:5312`). It stays out of W2 (one task per cycle) and is registered as the W3 join; the plan's "last hand-rolled wrap" wording is struck. All other register sites re-verified genuinely different. Rejected: none.
- Post-hook (glm-5.3-flash/ollama-cloud, deleg_0d8623c6, verdict **sound**): equivalence execution-proven over 326,457 pairs (the scan's exact domain, every residue class, x == −count, x%count == 0, deep negatives, int.MinValue) — zero divergences; changed surface is the single hunk; `HasPassedApex` confirmed byte-untouched and correctly parked for W3; full `%` census (54 lines) leaves it the only surviving bare-% + fix-up construction. Nits adopted as doc fixes: post-fix line anchors (gate now `:3349`, cache write `:3354`); VERIFY-NOW header re-pinned to 2457 and a BX section added in the same pass.
- Lead re-read: done on the plan's equivalence argument, on the landed diff, and on the final commit diff — identical values everywhere; the negative branch lives on inside `Wrap`, unchanged.

## Open questions for the reviewer

1. Re-trace the negative path: offsets −30..0 with `corner.Node < 30` give negative `(corner.Node + offset)` — confirm `Wrap` and the deleted two-liner agree there for every count > 0 (including count < 30, where `%` on a very negative x still lands in (−count, 0] and one fix-up suffices — the H1 pre-hook's sufficiency proof).
2. Is there any other hand-rolled wrap of this exact construction (`%` + conditional fix-up, if- or ternary-form) left in `src/` that should join now rather than register? Classify each candidate with its bound proof.
3. The `count` local at `:3342` is `TrackPoints.Count` captured before the loop — unchanged semantics under `Wrap`? (The list cannot be mutated inside this method; confirm.)
