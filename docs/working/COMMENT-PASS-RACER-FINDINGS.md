# Comment pass — Racer.cs findings (proposals, not applied)

Written 2026-12-13, at the end of the read-only sweep of `Racer.cs` (87 comment blocks,
5,959 lines). Nothing in this file has been applied. `Racer.cs` and
`AutosportRacingSystem.cs` still carry the uncommitted build-2317 gravity fix, so the
comment pass ran read-only on both: the edits below land after the hill-feel drive
verdict, then ride the batch commit.

The yardstick is the user's own comment policy: a comment earns its place with a
measurement, a behaviour the code cannot state, an asymmetry and the trap it avoids, or
a pointer. It does not earn it by restating the code, carrying history the changelog
holds, or arguing a design.

## Method

Every claim below was verified against the tree in this session: identifiers grepped,
constants read at their declaration, arithmetic recomputed. Where a proposal replaces a
number, the number's source is named.

## The proposals

### 1. `:385-386` — decode the parked stepping flag

Current:

```
// The ApexSpeedBuffer stepping parks while the front-slip trim settles (2026-11-28): the ramp's aim holds its
// node, the seed-15 standby stays the only guarantee, and the -5 closes return by flipping this to true.
const bool BrakeBufferSteppingEnabled = false;
```

Three defects: a date; "the front-slip trim", a mechanism that does not exist in `src`
(nothing trims `ApexSpeedBuffer` by front slip — the only gate is
`BrakeBufferSteppingEnabled` plus the speed condition at `:2350`); and two shorthand
tokens that resolve only if you already know them (`ApexSpeedBufferSeed = 15f`,
`DataStructures.cs:448`, used as `minBack` at `:2683`; `BrakeBufferStepNodes = 5f` at
`:388`).

Proposed:

```
// ApexSpeedBuffer stepping is parked: the ramp's aim holds its node, and the seed
// (ApexSpeedBufferSeed = 15, DataStructures) is its only guarantee. Flipping this
// true restores closing toward the seed by BrakeBufferStepNodes.
```

**Open question for Edd:** was the front-slip trim still pending when this was parked
or long since settled? If settled, the parked rationale is history and the comment keeps
only what flipping the flag restores.

### 2. `:1025-1027` — call site restates the ceiling its function owns

`ClampShapedLane` was deleted by the out-in clamp work (`2b27974`); `ClampOutwardAsk`
(`:1391`) is the only implementation, and it states the ceiling in full at
`:1387-1390`. The call-site block repeats it.

Proposed:

```
// Direction-bound ceiling, at ClampOutwardAsk: caps the outward ask, leaves the
// inward one alone so the entry keeps its bite.
```

The `!apexRoad` remap note stays at the definition — it explains the function's blind
spot, not the call.

### 3. `:1552-1553` — "the old 200 m floor"

```
// A blocked open side flips at any radius — the old 200 m floor refused exactly the corner passes it wants;
// the overflow check below still refuses what cannot physically fit.
```

`LaneLeanMinRadius = 200f` still exists at `:1359`, and its one live use is the lean
remap at `:995` — so a grep for 200 finds a constant and would misread it as still
gating this flip. Say the floor that used to gate this is gone.

Proposed:

```
// A blocked open side flips at any radius: the floor that used to gate this (still
// present as LaneLeanMinRadius, now only the lean remap) no longer applies here. The
// overflow check below still refuses what cannot physically fit.
```

### 4. `:2038` — the rate is right, its description is not

```
// The UI follower's exponential rate per second: 95% after about half a second.
const float ThrottleSmoothRate = 5f;
```

At rate 5, half a second is 1 − e^(−2.5) = 91.8%; 95% lands at 0.60 s. And the constant
feeds `_thrSmooth`, which is `AppliedThrottle` — the pedal the car holds and the wire the
apply site sends (`:4567`) — with the panel bar as a second reader, not the first.

Proposed:

```
// The pedal smooth's exponential rate per second: 95% after ~0.6 s — also the value
// the panel's throttle bar draws.
```

### 5. `:2041-2042` — "half the gauges' rate" is not half

```
// The route speed chases at half the gauges' rate: section switches take about a second, and the
// target chain's 2 s anticipation carries the lag.
const float RouteSmoothRate = 2f;
```

The other rates are 5 (pedals) and 6 (tcs, stab). 2 is two-fifths and one-third — never
half. The anticipation clause is the keeper.

Proposed:

```
// The route speed chases below the pedal and cap rates (5 and 6; this is 2): section
// switches take about a second, and the target chain's 2 s anticipation carries the lag.
```

### 6. `:2916-2931` — compress, and stop naming a method as the cap

Sixteen lines to nine, no constant lost. Also: the comment says `PursuitSteerDegrees`
"holds the aim within 5 deg" — that is a method (`:1300`); the constants that hold it
are `RouteSteerAngleCapTightMph = 60f` and `RouteSteerAngleCapTightDegrees = 5f`
(`:1275-1277`).

Proposed:

```
// Engage on the APEX speed, not the braking curve. rampdownSpd = sqrt(apex^2 + 2*decel*d)
// is always >= apex, so gating on it fires exactly when braking is mandatory — which is
// also when the steering cap releases (aim held within 5 deg of the route above 60 mph,
// RouteSteerAngleCapTight*), so the car never had steering authority until too late.
// Gating on cornerArrival takes authority above the corner's intended speed, and
// rampdownSpd >= cornerArrival means the guard still certifies it; fallUnderRefusedNode
// is the hysteresis the weaker test needs. The entry is bounded to the braking window:
// entering 500 m out arms the refusal that disables the corner — huge envelope, so the
// fell-under test fires on the entry tick and outlives its cause past the apex.
```

Casualty: "3 s at 115 mph is ~150 m", a re-derivation of "early enough for steering"
already carried by the cap-release clause. Restore it if you want the figure.

### 7. `:2962-2978` — compress the envelope law; name both window constants

Seventeen lines to ten. The causal chain stays whole (blind route term → latch too far
out → fell-under exit releases it → the refused apex leaves the approach ruled by a
blind number), as do "a CAP, never a takeover" and the deliberate non-honouring of the
refusal with its 500 m / 95 m/s-against-16 evidence.

Also `:2963`'s "the route term looks one second ahead": the tree has
`RouteRadiusFarEndSeconds = 2f` (`:4893`) and `RouteRadiusSpanSeconds = 1f` (`:4894`) —
the window reaches two seconds and one second is its span. Name the constants rather
than the number.

Proposed:

```
// HIS LAW 2026-12-02 — the braking envelope owns the approach. The route term's window
// reaches RouteRadiusFarEndSeconds (2 s) with a RouteRadiusSpanSeconds (1 s) span, so two
// to three seconds from an apex it is blind to the corner while the envelope is not; on a
// precise V2 lattice the corner-mode latch fires too far out, the fell-under exit releases
// it, and the refused apex leaves the whole approach ruled by the blind route number.
// Inside the last ApexRampdownWindowSeconds of road the offer can never exceed the envelope.
//
// A CAP, never a takeover: a lower route term still wins, so a crest, dip or lane limit
// cannot be overridden by an envelope that knows only the corner. While corner mode holds
// authority this is a no-op.
//
// It deliberately does NOT honour `_cornerFallUnderRefusedNode`: a refusal armed at long
// range (the grid start enters corner mode 500 m out, envelope 95 m/s against a car doing
// 16) would disable braking for that apex for the whole approach — the "first apex is never
// respected" report. A min against the route term cannot raise the offer, so the refusal
// buys nothing; the entry gate is what stops refusals being armed.
```

### 8. `:3027-3029` — drop the duplicate algebra, keep the unique survival

`CrestSpeedCeiling` (`:3030`) finds the crest and delegates; `CrestCeilingAt` (`:3052`)
owns the algebra. Both blocks currently state `v²/(R·g) = MaxCrestLift`; only the
function should.

Proposed:

```
// The crest node's own speed, from CrestCeilingAt: an absolute ceiling, not a share of the
// route term — a share of an open radius asks far more than the crest allows, and scaling
// it would leave the straight untouched.
```

### 9. `:3050-3051` — the algebra and its single-home claim stay together

Proposed (unchanged content, ownership made explicit):

```
// The speed at which a crest of this radius unloads the car by exactly MaxCrestLift —
// v² / (R·g) = MaxCrestLift is the ONE formula for the route term and the corner apex,
// so the two cannot disagree about what a crest costs.
```

### 10. `:5313-5314` — describe the flag's real state

```
// Standard flattened rise (cap radius 100, exponent 0.125), uniformly × 1.03 since 2026-12-02 (his
// call after the raw-root drive — "about 3%") over the flat law. Flip the flag off for the raw root.
const bool FlattenedRouteSpeedRiseEnabled = false;
```

The constants are right (`FlattenedRouteSpeedRiseGain = 1.03f`,
`RouteSpeedCapRadiusM = 100f`, `RouteSpeedRiseExponent = 0.125f`); the tense is wrong.
The flag is off today, so 1.03 is inert and "flip it off" already happened.

Proposed:

```
// Flattened rise: cap radius 100, exponent 0.125, and a uniform × 1.03 while the flag is
// on (his call after the raw-root drive, "about 3%" over the flat law). Off today: the
// route term runs the raw root.
```

## Not Racer.cs, still owed to Edd

- `TrackLoader.cs:153` — the player-facing string says a circuit "needs 50 m or more to
  seat a grid"; the guard at `:150` is 50 **nodes**. At ~1 m pitch they coincide; on a
  denser pitch the message lies.
- `TrackLoader.cs:962` — the shared-expander header names two callers; `ExpandAnchors`
  has a third at `TrackCreatorV2.cs:548` (the save-time parity proof). "Every caller" is
  the tighter wording if that header is ever touched.

## State of the pass

- Clean files: closed, 21 commits (`5fe9b31` … `54f3d02`), builds 2333–2340
  triple-identical at each step.
- `Racer.cs` and `AutosportRacingSystem.cs`: read (Racer fully, 87 blocks); no edits.
  `AutosportRacingSystem.cs` (16 blocks) has not been read yet — it carries the gravity
  fix too.
- Comment-vs-code catches so far, project-wide: the swapped `max`/`min` grid formula in
  two files (`TrackLoader:141`, `TrackFile:47`), the `cornerArrival` 999-vs-998 sentinel,
  the FreeCam "empty container" claim, and the `FlattenedRouteSpeedRise` tense above.
