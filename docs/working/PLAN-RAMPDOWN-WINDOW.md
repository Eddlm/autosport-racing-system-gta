# Apex rampdown authority — the 3 s window

Status: **IMPLEMENTED 2026-12-02, build 0.9.0.2198 — compile-only until his drive.**
Pre-hook reviewed by GLM 5.3-flash (`deleg_412f871e`): SAFE-TO-IMPLEMENT; the refused-apex
guard and the apex-anchored window are folded in below. Source state verified in
`src/Racer.cs` at build 0.9.0.2197.

## Symptom (his observation, 2026-12-02)

On V2 tracks the routing is precise, and the **speedpoints win over the braking rampdown**:
the car carries the route number into the braking zone and only slows late. He wants the
rampdown to take over reliably — **3 s before the apex**.

## Verified mechanism (why the speedpoint wins today)

- The offer is all-or-nothing: `Brain.CurrentIntention.Speed = _cornerSpeedAuthority ?
  cornerTerm : routeTerm` (`Racer.cs:2716`).
- `cornerTerm` is the rampdown, `√(apexSpeed² + 2·decel·d)` measured to `BrakeAimNode`
  (apex − `ApexSpeedBuffer`, seed 15 nodes) — `ApexBrakingSpeed`, `Racer.cs:2530-2600`;
  recomputed every tick while corner mode is engaged (`:2676-2680`).
- Authority engages only in `EnterCornerMode` (`:2706`), which requires
  `cornerArrival < GetForwardSpeed(Car)` — the car above the corner's own intended speed —
  and is released by the fell-under check (`:2683`) and the verdict window (`:2669`).
- The route term looks **one second** ahead (`SlidRadiusLeadSeconds` 1.0, skill
  `ars` `references/route-speed-state.md` §Target-speed law) and is smoothed at rate 3
  (~95 % in 1 s, `Racer.cs:2793`).

Consequence: at 2-3 s from the apex the route term has no knowledge of the corner at all,
and only the braking envelope does. Whenever the latch is not engaged, the route number is
the pedal demand — and it is systematically the higher, wrong one in the braking zone.

**Why the latch is usually not engaged on a V2 track** (review finding, verified in code):
the enter test (`:2706-2710`) can fire many seconds out on a straight. At 40 m/s toward a
15-20 m/s apex the rampdown exceeds car + 25 m/s beyond ~240 m out (~6 s). Corner mode then
engages, the fell-under exit (`:2683-2687`, `CornerDeselectMps` 25) fires immediately, and
`_cornerFallUnderRefusedNode` blocks re-entry until the apex is passed (`:2693-2694`) —
leaving the blind route term as the pedal demand precisely where braking matters. The law
below fixes that by construction: with the cap in force from 3 s out the car can no longer
fall 25 m/s under the envelope near the corner.

## The law (his number)

Inside the last `ApexRampdownWindowSeconds = 3` seconds of road before the apex —
distance to the apex ≤ current speed × 3 s — the respected speed can never exceed the
braking envelope:

```
Speed = min(Speed, rampdownSpd)
```

- It can only **lower** the request, never raise it: a route term that is lower still wins.
- It applies whether or not corner mode is engaged; corner mode keeps owning steering and
  lane exactly as today.
- Outside the window: unchanged.

**Why min and not a takeover.** A pure takeover would let the envelope — which knows only
about the corner — push the car *above* a route term that may be encoding a crest, a dip or
a lane limit. Taking the lower of the two is the only monotone-safe form of "the rampdown
takes over". If a pure takeover is what he wants, it is one line, but it can raise speed.

**The refused-apex guard: REMOVED (2026-12-02, field evidence).** The cap originally skipped
`cornerSourceNode == _cornerFallUnderRefusedNode` on the pre-hook reviewer's advice. The log
from his own track kills that: at the grid start every car enters corner mode ~523 m from
apex 524 with the envelope reading 95 m/s against a car doing 16, the fell-under exit fires on
the entry tick, and the refusal then blocks that apex until it is passed — so the cap was
disabled for the whole approach to the first apex of every race. A min against the route term
cannot raise the offer, so honouring the refusal buys nothing.

**Instead the ENTRY is bounded to the same window** (`SignedMetresToNode(apex) ≤ speed × 3 s`):
a corner cannot be entered from 500 m out, so the envelope is never enormous at entry, the
fell-under test cannot fire on the entry tick, and no refusal is armed in the first place.
3 s is still early enough for steering authority (~150 m at 115 mph).

### Field evidence — track SoffShort, 2026-12-02, build 2199

```
3:49:30 mode Minty Hummer: pre route 140.1 corner 95.2 car 16.4 apex at 523.2 m
3:49:30 mode Minty Hummer: ENTER corner #524, drinking 95.2 m/s, held 16.3 m/s
3:49:30 mode Minty Hummer: EXIT to route (car fell well under the corner)
3:49:42 Plan released apex 524 (apex passed)
3:49:42 mode Minty Hummer: pre route 23.2 corner 85.2 car 51.5 apex at 339.8 m
```

The car passes apex 524 (R 18.3 m, 12.7 m/s) at 51.5 m/s — 115 mph through a 28 mph corner.
The offer throughout the approach was `route 142.3` (R999 straight) with no `capped` marker:
the latch was refused from 523 m out and the cap was skipped with it.

**The term flip is load-bearing, not a readout trick** (post-hook finding). `ComposeBrakeCap`
keys the brake-pedal cap on the term: `Route` → 0.33, `Corner` → 1.0. The cap therefore sets
`Term = SpeedTerm.Corner`, or the car would be asked for the envelope's speed while refusing
to brake harder than a third — the exact "arrives hot" symptom this law exists to remove.
Two side effects, both acceptable: the route-speed learner's growth gate pauses while the
window holds (protective), and its wash-out penalty is skipped for those 3 s (marginal,
learner-side only).

## Distance anchor — the APEX, not the aim node

The gate measures `SignedMetresToNode(apex)`; the envelope it caps already integrates to
`BrakeAimNode` with a −4.5 m margin, so the two are independent.

- Measured to the aim node the window would survive past the apex — the aim node sits
  *behind* it, so its signed distance stays positive after the apex passes, and with
  `rawDistance → 0` the envelope collapses to apex speed. The cap would then flatten the
  route smoother's exit climb (`:2658-2659`) for buffer/v ≈ 0.4-0.75 s. Anchored to the apex
  the window switches off the instant the apex is behind.
- 3 s is provably enough: braking from any speed to a standing apex takes v/(2·decel) —
  40 m/s at 8 m/s² is 2.5 s. At the 3 s edge the envelope is still above the car (~46-50 m/s
  at 40 m/s), so the cap binds exactly where the envelope crosses the offer, never late.

## Edge cases

- `rampdownSpd ≥ 998` (no apex queued) → window off.
- Apex behind (`SignedMetresToNode(NextApexNode) < 0`) → window off.
- Standing start (v ≈ 0) → window ≈ 0 m → no effect.
- Point-to-point vs circuit: `SignedMetresToNode` already wraps; no change.
- ReverseRoute: route and corners both reverse; the window still applies to the next apex.
- If the envelope's `decel` is optimistic the car still arrives hot: that is a
  `BrakingDecel` question, not this law. The knob here is the seconds.

## Knob

`ApexRampdownWindowSeconds` (const 3f) beside the other corner constants. Promote to an ini
KeySpec only if he starts tuning it per car or per track.

## Readout

The speed debug surface must say which term produced the offer, and whether the window is
what bound it — he tunes by watching the racer, so an invisible law is untunable.

Implemented as: `bool _rampdownWindowBound` (`Racer.cs:220`), exposed as
`Racer.RampdownWindowBound`, and the per-second `thr` log line (`Racer.cs:959`) appends
`" capped"` after the corner number. When the cap binds the offer also carries
`SpeedTerm.Corner` with `TermNode` = the apex, so `ARS.SpeedSourceName` names the corner and
the debug panel's corner bar matches. Standoff may overwrite the term later; the `capped`
marker on the corner field survives that.

## Acceptance (his drive)

- Braking begins while the route term is still the straight's number, i.e. visibly earlier.
- No corner slows below its own apex speed: the envelope converges to `apexSpeed` at the aim
  node, so the window cannot undershoot the corner.
- A corner whose route term is already lower is unchanged.
