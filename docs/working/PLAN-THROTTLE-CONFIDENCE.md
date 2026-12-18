# Temporary throttle-confidence offset and the CONF bar

Status: **IMPLEMENTED 2026-12-17, build 2438 — compile-only until his drive.** Pre-hook reviewed by deepseek-v4.1-flash:1017 (`deleg_e99b97f9`); the verified findings are folded in below. Written against `src/Racer.cs` and
`src/AutosportRacingSystem.DebugPanel.cs` at HEAD `4a11905`; the tree already carries uncommitted
work in `src/Racer.cs` (the route coast rise and an avoidance tweak) and `AGENTS.md`, which this
change must not disturb.

## Scope

Give each AI car a temporary, continuously changing throttle bonus that asks for more pedal when the
car is steering and sliding but deliberately not requesting full throttle, and bleeds away naturally
when that situation ends. Show the bonus as a green CONF column beside THR in the existing pedal
panel.

## Non-goals

- No speed-term offset: the existing `_routeCoastRiseMps` stays as it is, with its own gates. Two
  offsets on one speed term would be two writers of one quantity.
- No change to the projection guard or the reason caps. The bonus asks; the caps still decide.
- No menu row, persisted setting or new debug toggle: CONF rides `ShowInputs`, which already draws
  the panel and the 3D input trail (`AutosportRacingSystem.cs:2333`).
- No player-car effect: `ConvertSpeedToPedals()` runs only for AI cars (`Racer.cs:5601`).
- No in-game verdict from this agent. A build is compile-only until Edd drives it.

## Shared plumbing

The bonus lives on `Racer` and dies with it. Its rates and thresholds are constants beside the
pedal constants (`Racer.cs:311-316`), the state field beside the other per-car rise fields
(`Racer.cs:493-495`), and a public getter beside `ThrottleWanted` (`Racer.cs:249`). `TickScale`
(`Racer.cs:2869`) is the only time base, so the rise and fall are frame-rate independent.

## Item 1 — accumulate and apply the offset

- **Entry point.** Inside `ConvertSpeedToPedals()`, after `SplitCombinedInput` produces the
  throttle-only ask (`Racer.cs:2244`) and before the countersteer cap (`Racer.cs:2247`). This is the first throttle-only ask. Three clamps have already shaped it: the unit clamp in
  `PedalFromSpeedError`, the projection clamp and the front-slip cut. None is a reason cap; every
  reason cap still runs afterwards.
- **Gate.** All of: route speed has authority (`!_cornerSpeedAuthority`); requested steer
  magnitude from `Control.SteerDegrees` (`Racer.cs:1167`) above
  `ThrottleConfidenceMinSteerDegrees`; slide magnitude above
  `ThrottleConfidenceMinSlideDegrees` from `VehicleData.SlideAngle` (`Racer.cs:4535`); the pre-cap
  ask strictly between zero and full; the car above `ProjectionMinSpeedMph` so the projection was
  actually measured; and the one-second projection inside the road (`_projectionOutsideMeters
  <= 0f`, measured at `Racer.cs:2352-2365`). The zero bound keeps a braking request from raising
  the field; the full bound is a safety bound that normally passes, because a projection lift has
  already capped the ask below full.
- **Rise and fall.** Gate open: the field climbs at `ThrottleConfidenceRisePerSecond` toward its
  ceiling. Gate closed for any reason: it falls at `ThrottleConfidenceFallPerSecond` toward zero.
  Both scaled by `TickScale` and clamped, so a frame hitch cannot overshoot.
- **Apply.** The field is added to the pre-cap ask on every tick, including while it is falling —
  that is what makes the deflation visible at the pedal. The sum is clamped at full so a partial
  ask plus a large field cannot wrap past the pedal range. The result then goes through
  countersteer and every reason cap exactly as before (`Racer.cs:2247`, `2251`). Accepted
  consequence of the owner's unconditional-add ruling: on a braking ask the residual adds throttle
  beside brake, and its largest value falls on the first braking tick.
- **Lifetime.** Zeroed on race reset with the other rise fields (`Racer.cs:811`). Deliberately not
  zeroed on corner entry or exit: the authority gate closes the rise, and the fall does the rest.
- **Acceptance.** A deterministic replay of the gate, the two rates and the clamp over a range of
  asks, including a braking ask and a saturated ask, proves no negative value, no value above the
  ceiling and a monotonic fall. A successful compile and a read-back of the edited span prove the
  code landed; the drive is Edd's.

## Item 2 — the CONF bar

- **Entry point.** `src/AutosportRacingSystem.DebugPanel.cs`, in `DrawPanelBars` (`55-75`),
  beside the THR bar (`58`).
- **Shape.** CONF becomes the second column: `PanelColumns` (`18`) grows by one and `PedalBars`
  (`17`) grows by one; `PanelLabels` (`37`) gains `CONF` after `THR`. APEX, ROUT and BRAKE are
  indexed from `PedalBars` and follow automatically; STB is hard-coded at index one
  (`DebugPanel.cs:60`) and must be moved to the next column in the same edit. The two label
  lengths and the narrower bar width are watched at the drive, not silently re-scaled.
- **Draw.** `DrawBar` (`77-82`) already clamps to the unit range and pins the fill to the bottom:
  empty at zero, full at the ceiling. Use the green already used for the applied throttle. The
  bar reads `Racer.ThrottleConfidence`, not the final pedal, so it shows the ask the field adds.
- **Acceptance.** Compile, plus a read-back showing the label array and the bar index in the same
  order as the draw calls. No new toggle is needed.

## Order and risk

1. Land Item 1 alone, read the span back, replay the arithmetic, then build.
2. Land Item 2, read the panel back, build again. This ordering keeps a panel-index mistake from
   being confused with a behaviour mistake.

Risk: the CONF column shifts the speed-margin geometry, which is derived from `PedalBars`; the
reviewer is asked to check that those derived positions still frame APEX, ROUT and BRAKE.

Effort: one coherent system — new field, its producer, its consumer and its readout.

## Review record

Adopted: STB's hard-coded column moves with CONF; the gate reads requested steer, not the
previous tick's remap; the projection gate requires a measured speed; the entry-point wording no
longer claims an uncapped ask; the unconditional residual's braking consequence is recorded above.
Rejected: an overlay on the THR column instead of a new bar (the owner asked for a bar beside
THR); reusing the kick seam in `ComposeThrottleCap` (it lands after the countersteer cap, which
this law must still obey); replacing the bar with a log line (the owner asked to see it while
driving). Kept: the arithmetic replay, now narrowed to the rates and the clamp only.

Owner's ruling after the build: the shape as shipped works and is the baseline — do not redesign it.
After the adversarial pass lands, fix what it finds, then adjust the tuning on top of this shape.

Next adjustment (2026-12-17, after that pass): park the corner-specific coast rise behind a disabled gate
rather than deleting it, and drop the route-authority gate on throttle confidence so the same field feeds both
route and corner modes. The purpose is to watch what happens with one ask in both modes. Do not start this
before the adversarial pass and its fixes have landed.

**Landed at 2432.** The first adversarial pass found no crash, index bug or NaN case. Its one finding was blast
radius, recorded as accepted for the experiment: the residual can lift `Control.Throttle` past the nitro
minimum, the DiveBomb full-throttle gate and the rocket-boost native, on the falling residual after a slide
settles rather than on the rising tick. No code change was made for it — those gates read the pedal the car is
actually feeding. Sulla's second pass landed: the parked coast rise is clean and no `_cornerSpeedAuthority` reader expected
the old gate. Its findings are behavioural — in corner mode the cap chain has no corner-plan throttle cap, so
a high field can hold pedal above the apex-held speed, and corner-entry braking gets throttle beside brake
while the route brake cap is unavailable. Verified in source, recorded as the experiment's observation target,
not pre-empted in code.

Driver's verdict on 2432: «Works nice» — the two-mode shape accepted. Knobs changed at 2433 on his word: the
slide gate is now a band, above the degree floor and below a fixed multiple of the speed-derated slip peak,
so a full slide no longer earns confidence. Sulla's pass found no inversion, no NaN leak and no stale reader;
its one finding is a silent starve on a low-lateral-curve car where the band empties. The game logs show only
KURUMA at the fallback 22°, so no fleet car was measured in that range — reported, not patched. At 2434 the
floor came down on the driver's word so a narrowing peak still leaves a band; Sulla's pass on that change is
in flight.

The separate scalar he asked about is `ARS.AdjustForTire` (`AutosportRacingSystem.cs:3381-3392`): a fixed
speed schedule that scales the route ideal speed and the apex base speed down as the tyre window narrows. It
is not part of the confidence field and does not read the car's live peak. Its floor came down to 0.75 at
build 2435; Sulla's pass found no starved threshold, but noted the crest branch of `CornerApexSpeed` takes
its ceiling without any derate, so crest-governed corners keep their unwrapped speed. The regime shrinks with
the squared floor; the gap where it still governs is wider.

## Open questions for the reviewer

- Is any other writer of `Control.Throttle` or `Control.ThrottleDemand` upstream of `2244` that
  would make this not the pre-cap ask?
- Does the falling field, still added on a braking ask, create a throttle where the plan asked for
  brake? Edd ruled that the addition is unconditional so the deflation is natural; name the
  consequence if there is one.
- Does growing `PedalBars` leave any hard-coded column index in the panel or its caller?
