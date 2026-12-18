# Autosport Racing System 0.9.1.0 — what changed since 0.9.0

**Release:** 0.9.1.0 (in preparation).
**Previous release:** 0.9.0, 30 October — build 1381 (tag `v0.9.0.1381`, the last GitHub release).
**This brief covers:** 478 commits, 31 October to 16 December, builds 1382 to 2340.

It is a coalesced account, not a commit list: changes that built one behaviour share a bullet, and
comment-only work is folded into one paragraph at the end. `docs/working/VERIFY-NOW.md` remains the
authority on what has actually been driven in game; anything described here without an entry there is
only compile-verified.

A few technical words appear throughout; each is explained in plain words where it first shows up.
Where a change has a visible side and a mechanism, the visible side comes first.

---

## Steering — the wheel is limited by the tyre's own peak slip

**What you'd notice:** the car no longer lets the front tyres slide past the angle where they actually
grip the road; it eases the throttle before the front lets go.

- The steering limiter used to work from one fixed number read out of the handling file. It now uses
the **peak slip angle** — the angle at which the tyre reaches its maximum grip at the speed the car is
doing — and allows the wheel only so much of that angle before it cuts back.
- The cut is a ramp, not a switch: up to the peak nothing is taken; at 1.5× the peak the throttle is
down to half; at 2× the throttle closes.
- That allowance is set by two menu rows that combine into one number. **Peak Slip Target** is a share
of the peak (so it moves with the car and with speed); **Peak Slip Tolerance (°)** is a fixed number of
extra degrees allowed on top, which therefore matters more on a car with a small peak. At the shipped
tolerance the behaviour is the old single-share law unchanged.
- The allowance is measured at the **outer front wheel** — the loaded one in a turn — because that is
the wheel that reaches its limit while the inner one is still within it.
- Countersteer is now one rule on how much the car is sliding, instead of several. When the car is
airborne the steering limit falls to a quarter of the slide it carries, and the stability limit
returns to normal within half a second instead of snapping back.
- The overspeed penalty (the car's own speed cap) now reacts to forward acceleration for the player
and the AI alike, and it recovers faster on the AI's cars than on the player's.
- **The hill-grip law was corrected.** A loss of grip on a slope is a ratio — traction and the pull
down the slope both scale with whatever gravity the car feels — so the slope angle alone decides it.
The old code also multiplied by the car's gravity, double-counting the off-road flag's extra gravity;
that extra is gone. The front-slip guard likewise now uses the car's own gravity rather than a fixed
9.81, while converting a G back to real acceleration still uses 9.8. Two unused helper functions were
removed with it.

## Steering — the line the AI takes

**What you'd notice:** the AI's line into a corner is smoother, and it is less likely to wander wide
before turn-in.

- The AI's racing line is an **out-in**: it moves toward the outside of the road before a corner,
then cuts in to the apex (the tightest point of the corner's inside edge). That move is now its own
step — a cautious 2 m lead-out, then the shaped line into the apex.
- The lead-out's creep is timed, not recalculated every frame: it opens 0.1 m and grows to the full cap
over three seconds, so it survives a whole race.
- The corner is released at the apex, with four seconds to get into position; **coasting past the
corner's entrance spends that time early** (under 0.05 g of longitudinal G, i.e. barely slowing at
all). A stopped car is not coasting. A corner the plan skipped gets no entrance and no lean.
- Outward is never a request: the out-in can only pull in, and only the pre-positioning asks out. The
side of the move comes from the road, and the line can never ask for more room than the narrower of
the current and look-ahead road width.
- The line is stored as a **per-node field** — one lateral offset value for each point along the
track, built once at load rather than recomputed as a live mover. The aim reads that field; the car's
lane position is no longer state carried from tick to tick.
- The absolute target takes the approach and hands over at the apex; after the apex the field decays
back to zero; wide bends get their line from the radius measured at each node rather than one number
for the whole corner.
- The approach is decided once when the corner is selected instead of being re-tested every tick. A
corner picked up within five seconds of its apex skips the outside preparation; a corner with no
out-in holds the centre instead of drifting to the outer edge.
- The entry shape is one **constant-curvature arc** — a single circular arc placed geometrically,
running from the apex back to the outer edge parallel to the road there — replacing the old per-node
angle chase. An outward ask moves no further than 1.5 m outside the car's current lane and never past the road
edge; an inward ask keeps its full bite.
- If the car reaches that arc start on the **inside** half of the road, its held speed is cut by 10
mph for that corner, and the pass is voided for the speed learner so a wrong line is not read as wrong
speed.
- The pass-lane side flip dropped its 200 m radius floor: a blocked open side can now take the rival's
side in any corner, while the overflow refusal still keeps the fit.

## Corners — how they are found and measured

- A corner is now admitted on **how far it turns** (at least 10°) rather than the old blur-node gate;
the ceiling moved to 500 m.
- Radius is measured over 20° of turn instead of a fixed chord: the **sweep radius** is the circle
through the node and both ends of that arc, cut where the bend changes direction so an S-bend is not
read as one arc.
- Apex speed reads the circle **fitted to the arc**, not the tightest single sample. The least-squares
fit (a best-fit circle that measured tighter than the real arc) is gone.
- The corner-speed radius is the detected apex radius, full stop. A blend against the widest arc
existed briefly and was removed — it promised a speed the car's own line could not carry, and it
overshot on every corner driven.
- An S is where the curvature flips sign, confirmed for a track width either side. A **chicane** (a
quick left-right flick) was judged on its own span with no out-in; the chicane system itself (its
boost and its gates) was later deleted outright.
- Two bends of different sizes inside two seconds are two corners, and the tighter one governs.
- **The ground under the tyres is measured.** At load a **ray probe** — a straight-line check toward
the ground under each point of the track — samples the surface under every fourth node; each node
carries its own grip multiplier from the game's own material table, so grass, sand and kerbs read
slower than tarmac. A corner takes the worst surface in its span, the route speed term takes the worst
in its window, and both read it through `sqrt(grip)`. A corner only gets an outside approach where the
ground is genuinely road (below 0.875 of tarmac grip it does not).
- An unsampled surface inherits the one the car is on; a junk ray reads as road and the load log says
how many were junk. The load log prints every material it met, what it decided, and what share of the
route is off-road.
- **Elevation is one per-node field** — one height (and crest information) per point — with a
**region table** listing crest regions. The route speed is capped by each region's own speed; crest
peaks are marked from the field; the old grade-sign catalogue is folded away.
- Crest limits are a **ceiling** — `sqrt(MaxCrestLift · g · R)`, the speed at which that crest unloads
the car by the allowed amount, R being the crest's own radius. On the route side, crests whose node
radius exceeds 500 m are ignored: on a straight a crest costs no cornering grip, and a rail crossing
would otherwise stop the car. Bump lips store a crest radius rather than a curvature so the two
vertical catalogues use one unit.

## Speed — the corner plan and the route

- **The route term is the default and a corner is an override, never a `min()`** — the slower of the
two is not simply taken; the corner latches on the tick its speed ramp (below) drops under the car's
speed and releases when that stops being true. Corner mode engages on apex speed rather than the
braking curve, so steering is released earlier, and it lets go 15 m past the apex instead of 50.
- The braking envelope caps the speed offer in the last 3 s before an apex, so a **speedpoint** (see
below) cannot outvote a corner already asking for a lift. Corner mode may not engage 500 m before
the corner.
- **Speed targets are tyre-derated at speed**: the engine's tyre model narrows its peak slip angle as
speed rises, so the raw `sqrt(grip·g·r)` (the simple "grip × gravity × radius" cornering speed) is
held at 1.00× below 25 m/s and fades to 0.90× at 55 m/s and above (floor lowered to 0.75 at build 2435). Applied to the route output and
the apex base speed, before offsets.
- The route term is a **one-second sliding window** over the sweep radius: the tightest radius in a
band from just ahead of the car to one second ahead, with downhill damping riding the same window. A
per-section table existed earlier and was deleted because every fix only moved its phase artefact
elsewhere.
- The **speedpoint lattice** is back as a second route term (behind its own setting, off by default).
A lattice here is simply a set of evenly spaced marks: one every 20 nodes, each carrying the tightest
radius in the 41-node window centred on it, and the term reads the tightest of the marks sitting one
to two seconds ahead.
- The five-knob route **taper** — the rule that trims the speed ask on wide radii — collapsed into
one shape: nothing trimmed below a knee, a linear fall to a share at a crossover, then a power-law
tail with no floor; one strength dial is the only knob. The open-road **sentinel** (the value 999
means "no bend", not a 999 m radius) is tested before the taper is applied.
- The respected speed rides a **smoother** — a value that approaches its target exponentially rather
than jumping — whose rate was cut 6 → 3 → 2 per second: the plan layer is now the slowest in the
chain, with the pedals at 5/s capped at 4/s above it.
- The look-ahead handover was re-timed from 2 s to 1 s: the next speed point comes into trust inside
one second, so the car stops reaching for far nodes.

### The two learners

- **Corner speed learning**: each racer keeps one learned speed offset per corner in memory (rebuilt
every load; the menu's Corner Offset is its starting seed, not added a second time). A pass is judged
on how close the car's outer edge got to the white line after the apex — the road is the referee, not
the tyre.
- A clean pass raises the corner; a pass with no room pays; a pass with no measurement holds. The
verdict is tied to corner mode, one verdict per pass, locked until the car is past the apex, and the
step is capped at ±3 m/s per pass (the stored offset itself is unclamped).
- A crest-capped apex voids its verdict; an **inside cut** voids the sample (it shows a wrong line,
not too much speed); leaving the road pays the step cap flat whether or not there was a contact; a
hit off the road pays the step rather than being voided. "Off track" means the whole car is past the
edge, measured from the car's lane offset. Half of a rise goes to the corner ahead.
- **Brake-ramp learning**: the **brake factor** — the per-corner dial on how much of the tyres'
braking ability that corner is trusted with — starts from one owned default, and one pass can move it
by a small step, so a big miss cannot swing the dial half a notch. The aim stepping parks while the
front-slip trim settles; an apex missed wide is paid in lane offsets; the aim band is 1.0 m/s with a
±0.5 m/s grace band; the aim offset step is ±10, with its stored clamp removed.
- **Route speed learning** exists but is parked behind a switch: the rise needs a stable car under
its slip limit, the drop needs throttle rather than a coast, a coasting car that could carry more
teaches the route, and an open-radius reading (999) is not a measurement.

## Brakes and pedals

- Full brake now asks for a **4.5 m/s** speed error, not 3, so the floor arrives later.
- **Brake Aim Depth** moves what the brake aims at from the corner's entrance to its apex. The aim
node briefly became apex − 20 nodes and was reverted: the ramp end is the out-in arc start
(`LaneAimNode`) again, floored at 15 nodes behind the apex.
- The **projection guard** — the check on where the car will end up if it keeps its current path — is
a pedal ceiling with a floor, not a speed offset, and it is armed by the steering ask rather than by
lateral Gs. It arms on the projection alone and ramps straight to half brake, unscaled; while the
applied steer stays under 2° it is ignored (no steer context counts as steering present). The
corner-exit blind spot is documented and deliberately not built against.
- **Pedals are smoothed**: exponential followers (`SmoothFloat`) at 5/s with a 4/s ceiling reach the
car, replacing the linear 6/s slew; the per-tick clamp survives only as a hitch guard. The gates
that judge the car read the applied value. A smoothed brake never reaches exact zero, so the brake
test that needed "brake released" now uses a small epsilon (0.01).
- The lane throttle floor was rebuilt: full at the inside edge, 0.1 five metres short of the outer
edge, nothing at the edge — gated to the slide band and a ±2 m lane window, with off-road closers.

## Nitrous

- The nitrous road gate is now a **window over the speedpoints ahead**: any mark reached within the
horizon that wants less speed than the car carries blocks the burn (with a small deadband, since
"lift" means throttle). The horizon is eight seconds of travel with a 300 m floor — the floor keeps
a slow car from judging three marks and calling it clear.
- Each mark is judged on **its own road** — its own gradient, surface and crest ceiling — mirroring
the speedpoint term expression for expression, rather than the car's live window.
- The old radius and 8 s corner gates were deleted with their constants; the 500 m lonely-apex gate
went too (the solo case is simply "no rival"). Every refusal logs its gate once every two seconds,
and the finish-line case keeps its road-check bypass on purpose.
- Firing also requires full stability, full throttle, a slide under 1°, no brake, gear ≥ 2, the arm
delay, and an unspent bottle.

## Track Creator V2

- **A new in-game creator** builds tracks from sparse **anchors** (click points), one **biarc** per
span — a curve made of two circular arcs joined smoothly, solved directly from the maths rather than
searched for. An anchor carries its own direction, set by reflecting the arrival direction about each
new chord in the horizontal plane, with the vertical part taken from the road grade between anchors
(a plain 3D reflection mirrors the previous grade and oscillates; the plain chord direction
over-rotates and draws S-curves).
- Dragging an anchor re-derives its direction live while its neighbours stay frozen; circuits close
by adding a phantom anchor equal to anchor 0; undo, preview, direction needles and refusal logging
are in. The **lattice** (the full ~1 m node line) is derived from the anchors and cached in memory;
the file stores anchors and directions only.
- **Track file Version 2** stores sparse anchors; **Version 3** adds one stored integer-centimetre
height per node, so crests and dips come from the ground rather than from straight lines drawn
between anchor heights. One expansion path feeds the loader and the start-info path, and the menu's
own private copy that refused V3 is gone. The loader accepts 2 and 3.
- The creator runs the race's own apex pass on a **parity lattice** (a lattice built exactly the way
the race loader builds it), rebuilt on every edit rather than per frame, and a save-time parity check
proves the file round-trips. A height round-trip test passes 732/732; the save reports a Z confidence
(creation snap vs load interpolation).
- Offline proofs shipped with it: a headless round-trip suite (200 random shapes, 0 mismatches, drift
bounded and not accumulating), a 539-case drag/lattice property test (mutation-verified), and a
lattice audit showing a 0.98–1.00 m pitch everywhere the node windows assume it.
- Fixes the audit forced: sweep cap 350 → 400 nodes (the V2 pitch needed 355 at the open-radius
boundary and read as straight), span floor raised to 3.5 m, a 150 m sprint floor, guards for short
point-to-point routes and sub-2 m spans, the closing-span buffer aliasing fix, and V2 loading that
places the car and camera exactly as V1 does.
- The editor draws the road width as an edge ribbon, culls anchors and halves the spine spheres. The
V2 creator was driven end to end in game on 1 December.

## Race loop, grid, map, and Nearby Cars

- **You can save again.** Racing set the mission flag, which blocks saving, and the clear never
worked in the engine; the flag is no longer touched at all.
- An empty grid says which reason it is empty instead of blaming the roster, and a stale "instanced"
flag rebuilds. Nothing race-shaped draws on a track that is merely loaded. Every apex gets a yellow
map blip while the corner visual is on; blips live for the race, and clearing them says so.
- Taking a race at a track's world chevron no longer uses your menu settings: it runs its own fleet
(the full roster, six opponents, ±4 PI) and restores your menu afterwards.
- **Nearby Cars**: a new Rivals row takes the cars already standing around a loaded track as rivals,
out to 30 m. Three choices: **Ignore**, **Join As Is**, **Join And Tune** (the last also lets Auto
Styling restyle them); Ignore ships. A blue bobbing chevron marks every car that can be adopted —
empty, race-fit cars only, saying why a car was skipped — and a ghost driver on the seat is ignored.
Adopted cars join the field like any other (sorted by Grid Sorting, never pinned to the front) and
are **extra**: the pool still fills Grid Size. The marked list is captured before the pool spawns
and adoption runs after, so a menu closing mid-build does not empty it.

## Debug tools and read-outs

- A centred screen-space **debug panel**: six throttle bars, brake and TCS followers, margin meters,
the Gs floor and a stability bar. APEX and ROUT are **difference bars** around a drawn zero
(targeting minus current, saturating at ±30 mph); THR/STB/FLR/BRAKE stay level bars; columns never
grey out and the followed term turns blue. An empty corner value (the 999 sentinel) draws nothing.
- **Show Speed Points**: one label per mark (`radius r - mph`), with the binding mark — the one
setting the speed — highlighted.
- **Show Curve %**: the car's own path radius against the radius its grip allows; over 100 % now
means the car is going wider than the track.
- **Show RPMs** (wheel-derived rpm, gear and the game's own rev ratio) and the experimental
**Show TRlateral** (peak slide angle as a horn against the live slide angle).
- The session banner (build number) reaches the log whatever the level; logging is buffered;
learner notices are two lines. The load-time log carries the surface-probe material decisions, the
parity report, Z confidence and the nitrous refusal gate.

## Settings and menus

- New persisted rows: **Nearby Cars** (choice), **Corner Offset** (±10 ladder) and **Route Offset**
(±20 ladder; it seeds the learner), **Use V2 Creator**, **Corner Speed Learning**, **Slide Brake
Cap**, **Route Speed Points**, **TCS Slip Limit** and **TCS Taper Span** (ladders up to the 1250
sentinel — the top value means "no limit"), **Slip Cut Depth**, **Peak Slip Tolerance (°)**,
**Route Radius Far**, **Slid Radius Lead**.
- New developer toggles: Corner Speed Learn Notify, Lane Error Telemetry, Slip From Memory.
- The ABS row says what it does; "Oprahs" became "Oprah" in the sample names; the brake aim row, the
lane throttle floor toggle and the radius blend share round out the ladders.
- The bench flags (developer switches used while testing) are compile-time constants now, not
switches anyone restores later.

## Code health and documentation

The code got tidier: 21 comment-budget passes across the tree (one short header per file, a rare
one-line note where a number needs its measurement), a declaration sweep that grouped fields and
wrapped long lines, and a naming pass that renamed 77 identifiers so the name says what it holds
(`rampdownSpd`, `CornerOutsideSign`, `CrestDipRadius`, …).

Dead code was removed — `ChainedApex`, the geometric racing-line experiment, the least-squares radius
fit, the retired lane laws, the chicane system, the unused lookahead entries, the dead hill-Gs helpers
and the parked gates that only produced warnings — and the docs were rebuilt around one index
(`docs/README.md`, `docs/REGISTER.md`, `docs/SETTINGS.md`, `docs/audit/`, `docs/reference/`, a
glossary), with `docs/steering-and-pedals.md` rewritten to lead with **why** before any constant and
`docs/DESIGN.md` extended with the gravity model. The tracking notes (AGENTS.md, AGENTS-BACKLOG) are
untracked local working files now, and `build/ars_build.sh` (which prints commit cadence after each
build) was tracked.

---

**Caveat.** This is a list of changes, not of approvals. `docs/working/VERIFY-NOW.md` is the authority on
what has actually been driven in game; a behaviour described here that has no entry there is
compile-verified only.
