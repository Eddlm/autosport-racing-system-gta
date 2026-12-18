# Wrap spelling unification — W1 pass

Status: **IMPLEMENTED at build 2455 (`4b059b306d8d8746`), compile-only until driven. Pre-hook reviewed (needs-change, census widened by six sites + WrappedNode branch + hand-rolled copy joined; latent bug at ARS:3288 registered for its own cycle). Post-hook reviewed (verdict sound). Lead re-read done twice (landed diff incl. the two host-patch spans; final diff).** Written 2026-12-18 against `src/Racer.cs` (6125 lines), `src/AutosportRacingSystem.cs` (4643 lines), `src/TrackLoader.cs` (1981 lines) at commit `4881691` (build 2454). Previous cycles: C1/C2/D1 plans. Owner's order stands (one task per full cycle; behaviour 1:1 or very close; I decide alone and note decisions).

## Scope and non-goals

One task: the `((x % count) + count) % count` idiom family becomes calls to the one wrap. Four wrap shapes exist today (verified in source this turn):

1. **`TrackLoader.Wrap(index, count)`** (`TrackLoader.cs:1862-1866`, private static): `index % count`, negative += count. Pure circuit wrap; callers guard p2p separately or are circuit-only by construction.
2. **`Racer.WrappedNode(node)`** (`Racer.cs:5052-5058`): p2p clamps to `[0, count-1]`, circuit wraps with the idiom spelling. **The method stays (clamp semantics differ — my decision stands), but its circuit branch converts to `TrackLoader.Wrap(node, count)`** (pre-hook finding: converting the branch unifies the spelling and deletes the acceptance carve-out; the clamp-vs-wrap ternary is untouched, so nothing splits).
3. **The idiom family** `((x % count) + count) % count` — sites (census corrected by the pre-hook; lead verified all six additions in source):
   - `Racer.cs:2887` (BrakeAimNode fallback), `:4114`, `:4138`, `:4170` (sample walks), `:5057` (inside WrappedNode — branch converts, see above), `:5376` (sample clamp-or-wrap ternary), `:5561-5565` (ComputeRouteRadius starts/ends/span/mid).
   - `AutosportRacingSystem.cs:3190` (draw walk). (`:3349` is shape 4 with manual fix-up — stays.)
   - `TrackVisuals.cs:46`, `:120`, `:165`, `:274` (delta/index ternaries; count guards verified at `:36`/`:160`/`:268` region).
   - `TrackLoader.cs:812` (`ArcNode` — inside Wrap's own file).
   - `TrackRepository.cs:63` (`clampOrWrap` lambda; note `count` there is the repository's lattice count — reviewer to confirm it equals `TrackPoints.Count` at that site).
4. **Bare `x % count`** — sites leaning on in-range inputs: `AutosportRacingSystem.cs:2418-2419` (currentNode + i, non-negative by construction; negative-node caveat registered below), `:3246`, `:3275-3276` (pre-shifted, diff bounded by ±count), `:3349-3350` (crest scan, one fix-up always suffices since `x % count ∈ (-count, count)`), `Racer.cs:2892` (pre-shift between verified in-range indices), `:5734` (DNF grid, slot ≥ 0). **Decision (mine): shape 4 stays — except `Racer.cs:4717-4718`, which is not shape 4 at all: it is a hand-rolled copy of `Wrap` itself (`(node+offset) % count` + fix-up ternary, verified in source) and converts to `TrackLoader.Wrap(node + offset, count)` in this cycle** (pre-hook finding: zero distinguishing semantics). Registered latent bug (NOT fixed here — its own cycle): `AutosportRacingSystem.cs:3287-3288` subtracts count only once; on a circuit shorter than ~2× the forward offset (clamped to 50) `node + offset` can reach ≥ 2·count and `TrackPoints[aheadNode]` at `:3291` throws. Fixing it changes behaviour (throw → wrapped value), so it gets its own cycle with its own review.

## The change

1. **Export the wrap:** `TrackLoader.Wrap` becomes `internal static` (one word). No body change — the arithmetic is the reference spelling the C1 pre-hook proved identical to the idiom for all `count > 0` (`((n % c) + c) % c == Wrap(n, c)`, including negative n and n divisible by c).
2. **Convert the shape-3 sites** (each verified in-range or circuit-only by its surrounding guard — the reviewer re-traces each):
   - `Racer.cs:2887` — circuit branch of BrakeAimNode's fallback ternary.
   - `Racer.cs:4114`, `:4138`, `:4170` — sample-walk else-branches.
   - `Racer.cs:5376` — the clamp-or-wrap ternary's circuit branch.
   - `Racer.cs:5561-5565` — ComputeRouteRadius's four circuit computations. **Careful:** `:5563` wraps a *span difference* (`endOffset - startOffset`), and `:5565` wraps an absolute node — both go through `Wrap(x, count)` identically; the span==0 early-return at `:5564` stays.
   - `AutosportRacingSystem.cs:3190` — draw walk ternary.
   - `TrackVisuals.cs:46`, `:120`, `:165`, `:274` — delta/index ternaries (`Wrap(node - centreNode, trackPoints.Count)` / `Wrap(node, trackPoints.Count)`).
   - `TrackLoader.cs:812` — `ArcNode`'s circuit branch.
   - `TrackRepository.cs:63` — `clampOrWrap` circuit branch.
   - `Racer.cs:5057` — `WrappedNode`'s circuit branch (ternary untouched).
   - `Racer.cs:4717-4718` — the hand-rolled copy becomes `TrackLoader.Wrap(node + offset, count)`.
3. **Guards:** `Wrap` divides by `count` — the hazard is identical to the idiom's (both divide); no new guard is added. Unreachability at the converted sites is inherited from upstream reality (a lattice exists whenever these run), not from a per-site guard — two sites (`Racer.cs:5376`, `:5561-5565`) carry no local `count == 0` check today and gain none. Behaviour 1:1 including the (unreachable) count==0 throw.

## Acceptance

- Build green, triple-hash deployed, quote the green build.
- Value proof without a drive: none of these sites logs its wrapped node directly — proof is the arithmetic identity (C1 pre-hook, proven) + grep asserting the exact expected survivor set: zero `((x % count) + count) % count` AND zero unparenthesized `(x % count + count) % count` spellings remain anywhere in `src/` (the `:2887`/`:5561` forms included); the hand-rolled fix-up at `Racer.cs:4717-4718` gone; `Wrap(` callers enumerated. (Pre-shift `(x + count) % count` shape-4 sites survive by decision and are named in Scope, not by this grep.)
- Compile-only until driven (standing label); a drive is the regression check.

## Review record

- Pre-hook (glm-5.3-flash/ollama-cloud, deleg_9bdfbebe, verdict **needs-change**, no blockers): all seven originally-listed sites re-traced circuit-branch-only with count locals equal to `TrackPoints.Count`; identity re-derived independently. Adoptions: (1) census widened by six idiom sites the plan missed (`TrackVisuals.cs:46/:120/:165/:274`, `TrackLoader.cs:812`, `TrackRepository.cs:63`) — lead verified all in source; widening accepted over scoping down, these are the same task. (2) `WrappedNode`'s branch converts (ternary untouched) — the plan's "leave it whole" rationale was inverted; decision amended. (3) `Racer.cs:4717-4718` hand-rolled Wrap copy joins the cycle. (4) count==0 wording corrected (inherited hazard, no per-site guard at `:5376`/`:5561-5565`). (5) Shape-4 register completed (`Racer.cs:2892`, `:5734` safe; `AutosportRacingSystem.cs:3288` under-subtraction registered as latent bug for its own cycle — lead verified: offset clamped to 50, one subtraction, `:3291` indexes the result). (6) Acceptance grep re-worded to assert the exact survivor set across both idiom spellings. Open Q4 answered: TrackLoader internal static (NodeAhead precedent; Wrap keeps 10+ in-file callers). Rejected: none.
- Post-hook (glm-5.3-flash/ollama-cloud, deleg_84c633dd, verdict **sound**): all 13 conversions value-identical for every int/count>0 (three residue cases + identical DivideByZero at count==0); Wrap body byte-unchanged, only visibility widened; census over `src/` empty for BOTH idiom spellings (spaced and glued nets); the two host-patch spans verified whole-method (no collateral, one intended two-line→one-line collapse; Racer.cs is 6124 lines now); shape-4 sites and the ARS:3288 latent bug confirmed byte-untouched. Minors adopted as doc fixes: (1) shape-4 register completed with four more safe sites the post-hook found (`Racer.cs:4896` look-ahead resolver; `TrackLoader.cs:493` cumulative-distance loop; `AutosportRacingSystem.cs:2260`/`:2266`/`:2283` speedpoint debug walk) — lead verified all four in source; (2) the ARS:3349-3350 crest-scan hand-rolled wrap is the same construction as the converted Racer:4717 copy — the register now names it a next-cycle join instead of drawing a distinction that does not hold; (3) TrackRepository wording corrected (`count == positions.Count` is the invariant, verified in source); (4) the one surviving idiom outside `src/` (`tools/v2roundtrip/LatticeAudit.cs:67`, standalone tool, not in the assembly) noted. VERIFY-NOW header re-pinned to 2455 and a BV section added in the same pass.
- Lead re-read: done on the plan's equivalence argument, on the landed diff (including the two spans that went through host `patch` after the bridge's dirty-buffer refusals — buffer verified byte-identical to disk first), and on the final commit diff — identical values everywhere.

## Open questions for the reviewer

1. Re-trace every converted site: is each circuit-only by construction (the idiom sits in an else-branch of an `IsPointToPoint` ternary or behind a p2p guard), so `Wrap`'s p2p-unsafety is unreachable there? Name any site where p2p could reach the idiom — today it would wrap on a p2p track too (the idiom does not branch), so check whether `Wrap` would change that site's p2p behaviour (it must not: `Wrap` wraps regardless of track type, same as the idiom).
2. `Racer.cs:5563`'s span wrap: `Wrap(endOffset - startOffset, count)` — identical for negative differences? And `:5565`'s nested form — flattening it changes nothing?
3. Is excluding shape 4 (bare `%`) right, or does one of those sites actually belong in the idiom family (e.g. `Racer.cs:4717` with fix-up, `AutosportRacingSystem.cs:3349-3350`)? Judge per site with the non-negativity proof stated.
4. `internal static` export vs moving `Wrap` onto ARS (partial class, like `CrestCeilingFor`) — which home fits the codebase's precedent better?
