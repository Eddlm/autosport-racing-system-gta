# PLAN — Nitrous refused for a same-lane rival ahead

Status: **implemented at build 2600, compile-only, drive owed.** Pre-hook and post-hook verdicts amend; mechanical folds landed at 2600, law-level holes recorded in the post-hook record below. Written against `src/Racer.cs` at HEAD `f0ac737`; counter at `build/build-number.txt` reads 2598.

## Scope and non-goals

- Scope: one new car-clean gate in the AI nitrous election. A burn must not start when a rival is ahead in our lane and close enough to be rammed during it.
- Non-goal: the slide gate. It already refuses at strictly under 1 degree absolute (`NitrousMaxSlideDegrees`, Racer.cs:633 and its reader at Racer.cs:3464) — settled with Edd, unchanged.
- Non-goal: the rival-wall signals (`_activeRivalWallCount`, `LaneReason.WallClamp`). They need current closing to exist and measure flank distance, so they miss an equal-speed rival dead ahead. Superseded as the sensor for this defect; no wall behaviour changes.
- Non-goal: the player's manual nitrous (`TryFireNitrous`) and aborting a burn already running. Election-time only.

## Shared plumbing

None. No new state, no settings keys, no menu rows: a predicate read at election time, mirroring the same-lane test the rival throttle lift already owns.

## Item 1 — the in-way gate

- **Entry point:** `CanPlayNitrous(out string reason, bool preview = false)` (Racer.cs:3449), inserted after the throttle, gear and apex gates (Racer.cs:3465) — so those refusals keep naming themselves in the rate-limited log — and still before both the `finishSpender` road exemption and the preview cut (Racer.cs:3485). Both the fire path (`TryPlayNitrousCard`, Racer.cs:3516) and the panel preview (`NitrousWouldAllow`, Racer.cs:3528) refuse together.
- **API / helpers used, as they exist:**
  - `Rival.UpdateRouteGap(this)` (DataStructures.cs:197) — signed, lap-wrapped route gap, refreshed per rival because the cached value updates on the 500 ms rival-info cadence.
  - Lateral overlap: `Math.Abs(r.NodeOffset - Brain.CurrentPerception.CurrentLaneOffsetMetres) <= halfWidthSum`, where `halfWidthSum` is computed fresh from both cars' `VehicleData.SlidingWidthMetres` — the same formula as `CombinedSize.X` (DataStructures.cs:191) without its staleness (`RivalRefreshMs` 250, Racer.cs:108). The fresh sum also tracks the yaw-dependent width (`SlidingBoundingBoxWidth`, AutosportRacingSystem.cs:3498) that a cached width understates for a sliding rival. `NodeOffset` is itself a live view of the rival's published lane offset (DataStructures.cs:162).
  - Bumper gap: `r.RouteGapAhead - halfLengthSum` over `ModelDimensions.Y` halves, as the rival lift computes it (Racer.cs:3126).
  - Closing: `AlongTrackSpeed - r.RivalRacer.AlongTrackSpeed` (Racer.cs:3128); time-to-bumper `Math.Max(gap, 0) / closing` when closing exceeds 0.001, else infinite (Racer.cs:3129) — the 4 s basis Edd confirmed is current closing, not gap over own speed.
- **Rule (Edd's thresholds, named constants beside the other nitrous constants at Racer.cs:612):** refuse when in the way — not yet bumper-clear (`RouteGapAhead > -halfLengthSum`, so the zone holds until the bodies longitudinally clear instead of releasing at centre-pass) and lateral overlap — **and** either the bumper gap is within 20 m or time-to-bumper is within 4 s. The 20 m clause is the equal-speed guard (equal speed makes the time infinite); the 4 s clause catches a slower rival beyond 20 m who is closing fast.
- **Guards and edge cases:**
  - Null / non-existent rival cars skipped, the pattern at Racer.cs:3121.
  - Side-by-side body overlap gives a negative bumper gap, which is within 20 m and refuses — intended: still in the way until the bumpers clear, not merely until the centres pass (pre-hook amendment; within Edd's body-overlap definition of in the way).
  - No finish-line exemption: the gate sits upstream of `finishSpender`, so a finish spend into a rival dead ahead still refuses. Flagged for the reviewer.
  - Several rivals triggering: report the closest bumper gap among triggers, not the first in list order, so the refusal log names the binding car.
  - NaN closing or bumper gap fails **closed**, explicitly, following the slide gate's `IsNaN` refusal (Racer.cs:3464). The lift loop is not a pass precedent: `closing <= 0.001` is false for NaN and its clamped `Remap` returns the floor lift (AutosportRacingSystem.cs:707) — copying its continue-shape into a refusal predicate would pass on NaN by De Morgan. Pre-hook correction, verified in source.
  - The preview path now writes `RouteGapAhead` via `UpdateRouteGap` despite the check's read-only contract (Racer.cs:3447); accepted — it only leaves the cached range fresher for the lift later in the same tick — and the method comment is amended to say so.
  - Known hole, recorded not fixed: `Brain.Rivals` holds 3 slots (DataStructures.cs:113) filled by nearest within `RivalSearchRangeMeters`, so a fourth car dead ahead in a pack is invisible to this gate (and to every rival law). Widening the list is its own change.
- **Caller-visible shape:** one refusal reason in the existing style, e.g. `rival ahead in lane, gap 18 m, 3.2 s to bumper`, through `RefuseNitrous` (rate-limited, Racer.cs:3437); the preview only reads the boolean.
- **Acceptance test:** `bash build/ars_build.sh` green with the sha256 triple equal; then a drive owed in the ledger — the refusal line appears when a rival sits in lane within the thresholds, chase burns on a faster rival beyond them still fire, and the THR-bar preview goes dark in the in-way window.
- **Effort and risk:** S (~25 lines, one file, no new state). Risk is tuning, not structure: 20 m / 4 s are Edd's opening values and the log line carries gap, time and both speeds so one drive re-prices them.

## Order

Single item. Build after the pre-hook amendments land; docs sync (`docs/DESIGN.md` nitrous section, the `ars` skill's `references/nitrous.md` fire-conditions list, `VERIFY-NOW.md` header + section) in the same pass as the code, per the ledger discipline.

## Review record (pre-hook, verdict amend)

Adopted, each verified in source before folding: mandate `UpdateRouteGap` per rival (the lift reads the ≤250 ms cache); correct the cadence to `RivalRefreshMs` 250; explicit NaN fail-closed; placement after throttle/gear/apex; bumper-clear zone instead of centre-pass release; closest-trigger reporting kept (3-slot scan, Racer.cs:5829); no finish exemption (the gate does not read `finishSpender`); preview-refresh accepted with the method comment amended.

Rejected as scope: widening the 3-slot rival list for packs — recorded above as a known hole.

Census confirmed: `StartNitrous` callers are only the election (Racer.cs:3519) and the player's manual fire (Racer.cs:3731); no AI bypass of `CanPlayNitrous`.

## Review record (post-hook, verdict amend)

Adopted mechanical folds (build 2600): unreadable data is a flag reported only when no readable trigger names itself, instead of an early return overriding the closest rival; NaN and infinity on route gap, lateral, widths, closing and bumper gap are explicit; lengths read through `Math.Abs`; the refusal line carries closing mph; the election comment states the 50 ms cached focus-only preview and the same-tick route-gap refresh later readers see.

Recorded, not changed — law-level, Edd's thresholds as ruled: closing is judged pre-burn, so a rival just past the gap bound at equal speed can still be reached during the burn (no mid-burn abort); the gap clause is sign-blind, so chase and defence burns remain refused while a rival is in lane inside the bounds; rival membership can be 250 ms stale and the 3-slot list can hide a fourth car dead ahead in a pack.
