# Corner apex radius — the speedpoint window, centred on the apex

Status: **IMPLEMENTED 2026-12-18, build 2444 (`704ef9486d375862`) — compile-only until his drive.** Pre-hook reviewed by Sulla; F1 (clamp the window to the detected-region bounds, not the width-padded span) and F2 (the invariant scoped: a merged corner's window can read tighter than its `DetectedRadius`) are folded in below. Written against
`src/TrackLoader.cs` (`AddCornerRegion`, `ExtendMergedCorner`), `src/DataStructures.cs` (`CornerPoint`)
and `src/AutosportRacingSystem.cs` (`CornerApexSpeedUncapped`) at commit `aa01792`.

## Before

A corner's radius is the tightest `SweepCurveRadius` over its whole detected region. `AddCornerRegion`
scans the region positions, keeps `tightestRadius`, writes it to `DetectedRadius` (and `SupposedRadius`),
and picks the apex as the first node in the region within `ApexSameRadiusShare` (5 %) of it. One number feeds
every consumer: the apex-speed path (`CornerApexSpeedUncapped`: `radius = c.DetectedRadius`), the span steps
(`EntranceStep`, `ExitStep`, `NodesToDoubleRadius`), `WidestRadius`, the merge gate (`SpanMergeRadiusGate`),
the picker gates (`CornerTightRadiusMetres`, `IdealLineMaxRadiusMeters`), `TermRadius`, `corner.Speed` and
the logs.

The speedpoint side is the same static check with a different centre: a mark (every `SpeedPointPitchNodes`
20 nodes) reports the tightest `SweepCurveRadius` over a ±`SpeedPointHalfWindowNodes` (20-node) window centred
on the mark (`EnsureSpeedPointMarks` → `GovernsRadius`), unclipped and lap-wrapped.

## After

One new field on `CornerPoint` — `ApexWindowRadius` — and one reader changed.

- **Computed in `AddCornerRegion`** after the span is fixed: the tightest `SweepCurveRadius` over the apex's
  window — offsets −`SpeedPointHalfWindowNodes` … +`SpeedPointHalfWindowNodes` from the apex **clamped to the
  detected region the tightest was taken over** (`regionStart`…`regionEnd` scan positions, not the final span:
  the span carries a width pad and the span caps, so it can leave the region), so the window never leaves the
  corner region and no neighbour bend's nodes can tighten it. Same per-node `SweepCurveRadius` the marks read.
- **Default:** the field means "not computed" at `0`; the reader falls back to `DetectedRadius`. That is what
  the synthesised corner point at `Racer.cs:5270-5275` (`original == null`, `cp.DetectedRadius = NextApexRadius`)
  carries.
- **One reader:** `CornerApexSpeedUncapped` takes `c.ApexWindowRadius > 0 ? c.ApexWindowRadius : c.DetectedRadius`.
  `ApexSpeedFor`'s corner branch and every caller of `CornerApexSpeed` follow it automatically.
- **Merged corners:** `ExtendMergedCorner` widens the survivor's span (`EntranceNodes` / `ExitNodes`) — recompute
  the window there with the same helper, clamped to `[unionStart, unionEnd]` (in hand at the call site).

Unchanged on `DetectedRadius`: span steps (`EntranceStep`, `ExitStep`, `NodesToDoubleRadius`), `WidestRadius`,
the merge gate, picker gates (`CornerTightRadiusMetres`, `IdealLineMaxRadiusMeters`), `TermRadius`,
`corner.Speed`, creator draw, logs. The apex pick stays the first node within 5 % of the region's tightest —
the window is centred on it; the apex does not move.

## What the numbers can do

- **Unmerged corner:** the apex node is inside the window, and its own `SweepCurveRadius` is ≤ 1.05 × the region's
  tightest, so the new radius sits between `DetectedRadius` and 1.05 × `DetectedRadius`: it can never get tighter,
  and it widens by at most 5 %.
- It equals `DetectedRadius` when the region's tightest node falls inside the apex's window; it is wider (up to
  the 5 % bound) only when that node sits more than 20 nodes from the apex.
- The clamp keeps a neighbour bend out, so the spill the marks carry by design is not imported.
- **Merged corner:** the recompute runs over the union span, and the merge gate allows partners up to
  `SpanMergeRadiusGate` (50 m) apart — a merged partner's node within 20 of the survivor's apex can therefore
  read *tighter* than the survivor's `DetectedRadius`. On merged corners the upper bound (≤ 1.05 × `DetectedRadius`)
  still holds, the lower bound does not: the field may sit below `DetectedRadius`, down to the partner's sweep.
- Speed is `sqrt` of the radius: at most about +2.5 % apex speed on unmerged corners whose tightest node is
  outside the window; the learned corner offset rides on top unchanged.

## Sites

| Site | Change |
|---|---|
| `src/DataStructures.cs` `CornerPoint` | new `public float ApexWindowRadius;` (0 = not computed) |
| `src/TrackLoader.cs` `AddCornerRegion` | compute the clamped window min after the span is set |
| `src/TrackLoader.cs` `ExtendMergedCorner` | recompute after the span widens |
| `src/AutosportRacingSystem.cs` `CornerApexSpeedUncapped` | read the new field, fall back to `DetectedRadius` |

## Checks

- Compile, deploy, hash triple.
- Load-time invariant, unmerged corners: `DetectedRadius ≤ ApexWindowRadius ≤ 1.05 × DetectedRadius`, and
  equality exactly when the region's tightest node lies inside the apex window. Merged corners: the upper bound
  holds, the lower bound may be undercut by the merged partner's sweep (merge gate up to 50 m).
- Drive: a corner whose apex reads wider should hold a little more speed on its apex; spans, merging and the
  picker must read as before.
