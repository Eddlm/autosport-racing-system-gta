# Hill-grip ahead-node under-wrap fix — H1 pass

Status: **IMPLEMENTED at build 2456 (`b8cd86c6cfae6609`), compile-only until driven. Pre-hook reviewed (needs-change, all three plan-text corrections adopted; no code objection). Post-hook reviewed (verdict sound). Lead re-read done twice (landed diff; final diff).** Written 2026-12-18 against `src/AutosportRacingSystem.cs` (4643 lines) at commit `12932bf` (build 2455). Registered by the W1 pre-hook and re-confirmed by its post-hook. Owner's order stands (one task per full cycle; behaviour 1:1 or very close; I decide alone and note decisions).

## The bug (verified in source)

`GetHillGripMultiplierAtCurrentTrackPoint` (`AutosportRacingSystem.cs:3280-3303`):

- `:3285` — `node` clamped into `[0, TrackPoints.Count - 1]`.
- `:3286` — `forwardOffset` clamped to `[1, 50]` in text; effective floor is 2 (the inner `(int)(Math.Max(|v|,5f)*0.5f)` is already ≥ 2), so the 1-clamp never binds. (Pre-hook correction.)
- `:3287-3288` — `aheadNode = node + forwardOffset; if (aheadNode >= TrackPoints.Count) aheadNode -= TrackPoints.Count;` — ONE subtraction.
- `:3291` — `TrackPoints[aheadNode]` indexes the result.

`node + forwardOffset` can reach `(count - 1) + 50`. One subtraction suffices only while that sum < `2 * count`, i.e. `count > 49` (need `count - 1 + 50 < 2*count` ⟺ `count > 49`). **Reachability correction (pre-hook, verified by the lead): the throw is unreachable by construction on any loadable track** — the loader refuses circuits under 50 route nodes (`TrackLoader.cs:150-157`) and point-to-point under 151 (`:163-170`), and `TrackPoints` is built 1:1 from `RouteNodes` (`:303-308`), so `count >= 50` always and the sum can never reach `2*count`. The method has zero callers in `src/` today (grep-verified; audit 32 F14 lists the whole hill-helper family as zero-call-site dead, and git history shows this method never had a caller at any commit). The fix's justification is therefore the W1 register's: deduplication onto the one Wrap law + hardening for any future caller — not a crash that can occur today. That is also why it is a cycle of its own rather than a ride-along in W1.

## The fix (one line)

Replace `:3287-3288` with:

```csharp
int aheadNode = TrackLoader.Wrap(node + forwardOffset, TrackPoints.Count);
```

- **Behaviour:** identical wherever the old code produced a value — `Wrap` agrees with one subtraction whenever `node + forwardOffset < 2*count` (every loadable track, per the loader invariant above), and with no subtraction below count. Different only where the old code threw (unreachable today): now it wraps to the correct ahead node. **Decision (mine, on the pre-hook's delete-vs-fix evidence): fix in place, do not delete.** The sibling premise in the first draft was wrong — `HillGripMultiplierFromVelocity` (`:3305`) is also dead (audit 32 F14; zero callers) — but deletion of the F14 family is the owner's call to make and has no recorded ruling; W1's register already chose fix-over-delete when scheduling this cycle. The method is registered dead code being hardened to the one Wrap law; any family deletion rides on audit F14.
- **Guard:** `:3282` already returns early when `TrackPoints.Count < 2`, so `Wrap`'s divisor is ≥ 2 here. No new guard.
- **P2p:** preserved exactly for 1:1 — wrap to the start in both spellings, no `IsPointToPoint` branch in either. **Flagged (pre-hook Q3):** this diverges from the live ahead laws, which stop or clamp on p2p (`ResolveLookAhead` clamps at `Racer.cs:4895`; `TryResolveNode` refuses past the end at `TrackLoader.cs:1495-1499`). If the method ever gains a caller, the p2p end semantics deserve a fresh decision (clamp like the live laws), not inheritance of this wrap. Not this cycle.
- Also fix in passing? **No.** Sibling: `Racer.cs:4896` (`node % TrackPoints.Count` on a non-negative sum — safe) and the crest-scan hand-rolled wrap at `AutosportRacingSystem.cs:3349-3350` (registered next-cycle join in W1) stay untouched. One task per cycle.

## Acceptance

- Build green, triple-hash deployed, quote the green build.
- Grep proof: the `if (aheadNode >= TrackPoints.Count) aheadNode -= TrackPoints.Count;` line gone; `GetHillGripMultiplierAtCurrentTrackPoint` still has zero callers (behaviour proof is static: the method is dead code today, so there is nothing to drive-compare — the fix is proven by the arithmetic, same as W1's).
- Ledger pass in the same pass (ARS discipline): VERIFY-NOW header re-pinned to the new build with its hash, and a batch section written. `docs/DESIGN.md` does not mention the method (pre-hook grep) — no doc sync owed beyond the ledger.
- Compile-only until driven (standing label); a drive is the regression check for the batch, not a requirement for this pass.

## Review record

- Pre-hook (glm-5.3-flash/ollama-cloud, deleg_de4f2454, verdict **needs-change**, no code objection): the one-line Wrap replacement is correct as written and unblocked. Three plan-text corrections adopted — (1) reachability closed: the throw is unreachable by construction (loader refuses circuits < 50 nodes `TrackLoader.cs:150-157` and p2p < 151 `:163-170`; `TrackPoints` 1:1 with `RouteNodes` `:303-308`); justification re-based to deduplication + future-caller hardening. Lead verified both loader guards and the 1:1 build in source. (2) Delete-vs-fix settled on evidence: `HillGripMultiplierFromVelocity` is ALSO dead (audit 32 F14, `docs/audit/32-settings-docs-deadcode.md:36`; git -S shows one occurrence at every commit — this method never had a caller). Call: fix in place, do not delete this cycle (delete-unasked disfavoured; F14 has no owner ruling; W1's register already chose fix-over-delete). The plan's "sibling IS called" premise was false and is struck. (3) Acceptance gains the VERIFY-NOW ledger pass. Q3 answered: preserve the p2p wrap for 1:1, flagged as diverging from the live clamp/stop ahead laws (`Racer.cs:4895`, `TrackLoader.cs:1495-1499`) for any future caller. Q4 answered: three other single-fix wrap sites exist, ALL sufficient with bound proofs (`Racer.cs:3611-3616`, `:4771-4780`, ARS:3349-3350 already registered) — ARS:3288 is the only under-fixed wrap in `src/`. Effective offset floor is 2, not 1 (nit recorded). Rejected: none.
- Post-hook (glm-5.3-flash/ollama-cloud, deleg_024aead0, verdict **sound**): no input exists where the old code returned a different value than `Wrap` — the divergence set is exactly the old throw set, and boundaries check out (sum == count → 0 both; sum == 2·count−1 → count−1 both). Zero callers confirmed; changed surface is the single hunk. One nuance recorded, strengthening fix-over-delete: the count ≥ 50 floor binds only the track-FILE load path — creator drafts can hold `TrackPoints.Count < 50` in live memory (V1 edit path `TrackCreator.cs:252`, `RebuildRouteInfo` trim/pad `TrackLoader.cs:521-526`), so a future caller in-editor would previously have thrown and now wraps; still unreachable today because the method is uncalled. Nits recorded, not acted on: stale comment at `TrackLoader.cs:145-147` vs the `:131` assignment (pre-existing, owes a docs pass); post-fix line drift (sibling now `:3304`, crest scan `:3348-3349`) — this record cites post-fix lines. VERIFY-NOW header re-pinned to 2456 and a BW section added in the same pass (the ledger was stale at review time).
- Lead re-read: done on the plan's equivalence argument, on the landed diff, and on the final commit diff — identical values everywhere the old code produced one; divisor ≥ 2 behind the `:3282` early return.

## Open questions for the reviewer

1. Re-derive the throw condition exactly: for which (count, node, forwardOffset) does the old code leave `aheadNode >= count`? Confirm the `count > 49` boundary (offset max 50, node max count-1) and whether velocity can push the offset to its 50 clamp on a sub-50-node circuit (speed needed: 100 m/s ≈ 360 km/h — reachable?).
2. Is replacing with `TrackLoader.Wrap` the right fix, or should the method (zero callers) be deleted instead? Arguments: dead code argues delete; but it is a public hill-grip API sibling of `HillGripMultiplierFromVelocity` (`:3305`, which IS called — verify its callers before recommending), and the owner's standing direction is deduplicate-and-harden, not delete-unasked. State your call with evidence.
3. The p2p wrap-around read (ahead node wraps to the track start): preserved by `Wrap` — confirm, and say whether keeping it is right or whether this cycle should clamp instead (my call: preserve; a clamp is a law change for its own cycle).
4. Any other one-subtraction wrap in `src/` with the same under-fix shape (grep `-= .*Count` after a `>=` guard, and `+= .*Count` fix-ups)? Name each with its sufficiency proof or register it.
