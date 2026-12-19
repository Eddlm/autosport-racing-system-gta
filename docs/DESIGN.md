# The design — what each system is for

This file states **the goal of each system and the shape that serves it**, so the idea survives a
refactor and a decision has a yardstick. Every section opens with what the thing is *for*, because a
question about a system is usually a question about its goal, and the goal is what settles a fork:
between two implementations that both look reasonable the one closer to the stated intent wins, and
when neither does, the intent is the thing that has to change.

The code owns every value, and `AGENTS/AGENTS-STEERING.md` owns the live wiring, the anchors and the measured
numbers. Where the three disagree, the code wins and this file is the intent to argue against — but a
system the code no longer serves the goal of is a **defect to file**, not a paragraph to reword.

Nothing here is a line number on purpose. If a claim needs one, it belongs in `AGENTS/AGENTS-STEERING.md`.

Coverage began on the steering side and now includes the lane, the corner table, the traction control on the
pedals, the levels the chain is balanced at, the standing limit beneath all of it, and the settings guard that
keeps a key from lying about whether it persists; the sections not yet written are named at the end.

## The shape of a section

A system gets its own section, and the section opens with its **goal in one blunt sentence** — what the
system exists to do, phrased as the reason someone would build it — and only then argues: the trade it
makes, where its goal stops, and the shapes already rejected. The goal line stays short and unhedged
because its job is to be quotable in an argument, and the meandering belongs underneath it. A section
with elaboration but no goal line is a description, and descriptions are the code's job. A **standing
limit** gets a section of the same shape but states the limit in its first line instead of a goal,
because what the design cannot know is a decision input just as much as what it is for.

## What the system is for

The AI should drive a racing line at the limit of grip without looking like it is fighting the car.
That splits into two authorities which are designed separately and meet at the pedals: **where the car
is pointed** (steering) and **how fast it is going** (the speed plan). A third, the *lane*, is a
position target handed to the steering authority — it says where the car should be, never how hard to
get there.

## The authority chain, and why the order is load-bearing

1. The **lane** decides a lateral target in metres, each later member of the chain overriding the ones
   before it: the lane the car is already in when nothing has an opinion, then the curve lean, the
   corner's line, an avoidance lane, the recovery's edge while a stuck car is off the track, and finally
   the rival walls bounding whatever came out of it.
2. The **aim point** is that lane offset applied to a lookahead point ahead of the car.
3. The **pursuit** turns the bearing to that point into a wheel angle.
4. The **assembly** adds what the pursuit cannot express: the yaw damper, the side-by-side heading
   match, the slide blend and its countersteer, the direct contact-avoidance push (switched off since 2427).
5. The **limiters** close the steering *after* the sum — the tyre's ceiling, then the slew — so no
   writer above can escape them. That ordering is the reason a new term cannot quietly exceed the
   tyre: it has to be above the limiters, and everything above them is bounded.

**The rival walls — one wall per rival, chosen by time to bumper.** `ApplyRivalWalls` takes the track's half
width (`trackWidth`; edges at ±trackWidth). A rival is a blocker interval — his lane offset `NodeOffset` padded
on each side by half his sliding width plus `Buffer` — and the room on a side is the track's half width minus
that padded flank; the car fits where the room holds `myCarWidth + Buffer`. Whether a rival is a threat is read
in the car's own heading frame (`RivalInThreatBand`): dot products against the horizontal forward and right
vectors, the model lengths and widths, and a height gate so a car on a bridge counts nothing. He is in the band
when his flank clearance is within `ThreatSideMarginMeters` — the gate is uniform, ahead, alongside or behind;
a body that overlaps ours always clears it, because overlap means a negative gap — and he is not more than
`ThreatBehindMeters` behind our tail. His **threat**
is the seconds until our nose reaches his bumper at the current closing speed (`along / closing`), zero when
his body already reaches our nose, culled past `ThreatTimeMaxSeconds` or when not closing. Each side keeps its
own top `ThreatTopCount` by time — nearest flank breaks a tie — and the fastest takes that wall. `wantLeft`
decides which wall a rival asks for (route frame: `requestedLane` against his blocker interval): a request
inside the interval, and any rival whose body overlaps ours or tailgates (the car is beside him), put the wall
on the side the car is on; otherwise the request's side. A side no rival takes stays at the road edge. The
consequence: ahead at equal speed with a gap the threat is infinite — side by side in a stalemate nothing is
held; the walls are a time cull, not a body-to-body rule, and true overlap is always threat zero.

After the winners set the targets, the consequences are fixed in order. A winner whose wanted side does not fit
has the car squeezed between him and the road limit — the switch: both walls go to a `WallSlotWidth` slot
hugging his **far** flank (the side away from our car, from the relative lane sign); every squeezed rival is
switched at once and the slot bounds fold with the same Max/Min. Then, if the targets still cross
(`targetLeftWall > targetRightWall`), there is no space: the wall to respect is the midpoint between them, a
`WallSlotWidth` window clamped inside the road so the car does not follow an exact line. The wall layer is a
no-thrash guarantee; a truly blocked seam is the rival throttle cap's to stop. Both bounds then follow their
targets through a `SmoothFloat` each — closing at the `WallClosingMps` rate, opening at `WallOpeningMps`, no
speed cap (the exponential is the shaping) — and `ClampLaneToWalls` bounds whatever the chain above produced
(the collapse fallback centres a corridor turned inside out). `LogRivalWall` writes `rival wall … no room — slot
on the rival's far (left|right) flank` when a slot is chosen. The wall debug view draws both walls as
car-length lines beside the car — aligned to the track, anchored on the car — in red.

## Corners — the future the car plans against

**Goal:** give every car a precomputed list of the bends ahead — where each one is, how tight it is, and
where its turn-in starts — so the car brakes and places itself for a corner it already knows about,
instead of reacting to the curvature under its wheels.

**The table is built from the route at load, not perceived.** A corner is cut out of the track when the
track is loaded: a stretch whose tightest radius is tight enough to be a corner rather than a bend becomes
one record — an apex node, an entrance and an exit walked out from it by geometry, with the region's own
measurements attached. Nothing in it is a sensor reading, and that is the point: a car cannot brake for
what it has not seen, and a bend arrives faster than it can be measured, so the knowledge has to exist
before the race does. The price is that the model can simply be wrong, and every wrong-number complaint
about cornering lives in that price.

**A corner is a region with an apex, not a point.** The span either side is what makes an *approach* a
real thing: the stretch where the car positions itself for the entry, the braking window in front of it,
and its own length each way. Two apexes close enough in *time* are one bend, and aiming the same way widens
that time window rather than standing as a trigger of its own — an aligned pair far apart in time stays two
corners. The survivor is the tighter of the pair, and keeping them apart would put two entries where the
driver sees one.

**Two radius readings, and only one of them is trusted.** The region yields the tightest radius any node
in it reads and the smoothest one; the tight figure is the noisy tail of a short-chord measurement, so it
is the *smoothed* radius the systems key on, and the tight one survives as the record's own reference
speed rather than as a number anything drives to. Reading the wrong rung is the kind of defect this file
exists to catch, and the audit of that whole family is filed rather than settled.

**The apex radius is read through the speedpoints' own window (build 2444).** The region's `DetectedRadius` stays
the record's radius — the span steps, the merge gate and the picker gates read it. The apex-speed
path reads `ApexWindowRadius` instead: the tightest `SweepCurveRadius` over the apex's ±`SpeedPointHalfWindowNodes`
window, clamped to the detected region — the same static check the route's speedpoint marks run, centred on the
apex rather than on a lattice mark. An unmerged corner's window value sits between `DetectedRadius` and the
apex-pick tolerance above it; a merged corner may carry a tighter value from its partner's sweep. A synthesised
corner point with no window value falls back to `DetectedRadius`.

**What hangs off one record.** The speed plan takes the apex speed, computed with the car's own downforce,
and brakes for it from a target node a fixed lead before the turn-in. The lane takes the corner's line,
and it *outranks* the ordinary lane while the corner owns the stretch — though not an avoidance lane or a
rival wall, which come later in that chain. The crossing rule's entry
exemption reads the same corner, standing down from the braking target to the apex. The shape warnings
ride along as data — a crest that unloads the car — so several systems consume one description
instead of each holding its own idea of where the corner is. The record also reserves a field for a
lifting lip before the apex, which *should* pull that braking point earlier and which nothing arms today:
a designed behaviour the code does not implement, filed as a gap rather than described as live.

**Per car, three ahead.** A car holds a queue rather than a single corner, and the slots are not
interchangeable. Slot one is always the nearest corner ahead, re-derived at every refill, because the line,
the commit lane and the chevron all aim at it. The remaining slots are not the next two by distance but the
most restrictive braking-worthy corners ahead — the ones that make the car brake earliest — since only the
braking plan reads them. *The next corner* advances once the apex before it is behind the car — or sooner, when
`CornerSpent` finds the car through that corner's entrance with no longitudinal load on the same Gs signal the
requirement pass reads, since a car already sitting at the corner's speed has spent it — and the queue
is what lets the plan see past the imminent bend. The successive-corner rule is a step of its own rather
than a consequence of that advance: the approach is judged once, at the moment a corner is promoted, and if
the car is already inside the lookahead window then there is no approach left to drive — that corner's
approach never starts and its outside line is never asked for.

**It is also the clock.** Besides the two preparations — a speed and a line — the record is the shared
answer to *where the car is in the corner*, and it is read through three windows that do not coincide: the
crossing scale's exemption runs from the braking target to the apex, the brake-ramp correction reads that same
stretch at its fixed crossing and moves that corner's factor, the
permission to start a maneuver counts the time remaining to the entrance, and the ban on nitro mid-corner
covers the entrance through to the exit. What they share is the record, not one identical span — which is
the point, because otherwise each would keep its own idea of where the corner is and they would disagree at
the edges, exactly where a car ends up doing two things at once.

**The corner is a reference, not an agent.** Nothing here acts: the car is what coordinates, and it
coordinates *from* this record — which every car in the field shares, while each keeps its own context
about it: what this car knows of the corner's braking, its positioning and whether its approach has
started. That split is the design, and it is why the AI cars behave consistently instead of each
inventing its own corner out of the road under it.

**Where the reference stops.** The tyre's authority, the other cars, the bump sweep and the grip the wheels
are actually getting all sit outside it: the limiter is its own ladder, the walls and the cards read other
cars, the bumps come from a sweep of their own that nothing but a debug draw reads, and the live grip comes
straight from the wheels rather than from the record. Covering one of those is a boundary change, not a new
field on the record.

**What is the table's and what is the car's.** The table answers *what and where*: which bends exist, where
each one starts and ends, how tight it is, and what shape or surface warnings it carries. Each car answers
*when and how hard*: which corner is next for it, what apex speed its own downforce allows, where its
braking point falls, whether the approach has started, whether it needs to brake or to position, and
whether it is inside the entry yet. Those are recomputed per tick or per approach from the car's own speed
and place, and they are what "the approach" means — the table has no opinion about a car that has not
arrived. Between the two sits a third kind: data precomputed in a shape that scales, like a crest's
severity recorded at a probe speed and rescaled by the car's own speed squared, so the expensive part is
done once and the car only applies its own factor.

## The speed plan — a commitment, not an envelope

**Goal:** hold the fastest speed the car can be *sure* of still making the corner it has decided to brake
for, rather than the fastest it might get away with — so the plan keeps a promise about the corner while the
pedals answer the moment.

**Route is the default; a corner takes over when its ramp demands a lift.** The route term answers the road under and ahead: a grip
circle read from the curvature at the follow point, then scaled by the surface under the window it is sampled
over and by any crest ahead. The speedpoint lattice lowers that base law mark by mark, and each lattice mark
now carries the lowest surface grip in the same ±20-node window as its governing radius, so a mark is judged by
the surface of its own road rather than by the grip under the car. On its own it decides the speed, and each term carries an error margin of its own
as a menu offset — which is how a driver buys caution or commitment without touching either law.

**A corner takes the car when its own ramp asks for a lift, and owns the speed only to its apex.** The corner term is worked
backwards from the apex: the braking map, for the downforce and fixed braking factor this car has. A
corner becomes the sole authority on the tick its own braking envelope — `rampdownSpd`, the ramp down to the latched
apex — drops below the car's forward speed: the moment the rampdown asks for a lift. The route term plays no
part in that entry, and since the envelope sits below the car's own speed on the takeover tick, taking over
can only slow the car. From
that tick the route term is not consulted at all: the car drinks the corner's ramp on the way in, and it still
carries the corner's apex speed at the apex itself. Build 1971 splits the one flag that used to do three jobs at
once: the speed authority ends at the apex, while the corner state stays open two seconds past it (`CornerVerdictMs`)
as the verdict window — the corner-speed learner's sampling window, and the reason the brake-plan flag stays
set — with the verdict committing on the tick the window closes. The pass is
counted in track nodes from the corner's entry, not in metres and not from the lap-aware leaderboard key: the
corner keeps its own node odometer, advanced every tick by the wrapped node delta since the last node the car
was on, and the apex counts as passed once that count reaches the forward node distance to the apex latched at
entry — clamped to zero where a point-to-point route has already left it behind. Past the
apex the corner does not keep the car: the speed hands back on the ramp described below, while the corner state
keeps the verdict window open. Before the apex the corner lets go on exactly one condition: the car falling 25 m/s
below the corner's own demand (`CornerDeselectMps` — untimed, no duration, read every tick), logged as
`EXIT to route (car fell well under the corner)` and committing no corner-speed verdict, because the corner was never
driven at its own speed. The envelope sits far above the car through most of the approach, so the gap to the
demand starts near zero at takeover and a 25 m/s gap means the car has since fallen well under what the corner
asks — something else is already keeping it slow. There is no route-side release either: the route term rising
above the corner does not lift it, and a route term above the corner's demand at the takeover tick does not
block the entry — the envelope's crossing of the car is the whole test. The takeover test is one test, with no
special case for a follower, so a following corner, a chicane or an S-bend, latches while the previous corner's
verdict window is still open, and a corner taking over cancels the ramp. There is never a
tick where neither term answers.

**The corner that holds the car is the corner that answers.** The ramp is recomputed every tick for that
corner's own apex, from its own apex speed — not from whichever corner the plan queue happens to be looking
at. Without this, a queue that flips between corners, or briefly holds none, would hand the car a number
belonging to a different bend, or no number at all, and the hold would leak.

**The corner's radius is the detected one.** The corner term reads one radius per apex: the tightest circle
the geometry finds there. The blend against the widest arc the road allows was removed — the blend promised the
car could ride an arc wider than the corner, and it overshot on every corner tested; the speed now comes from
exactly the arc the car is judged on. The widest arc is still computed at load and carries no consumer: it is
kept only as reference data, not used anywhere.

**Both terms read the surface.** The corner term always has — a loose corner asks for less. The route term's
base law still scales by the live grip under the window its radius is sampled over, and a node with no sample
inherits the surface the car is on rather than assuming tarmac. The speedpoint lattice, however, now carries
each mark's own stored window-minimum grip: a mark whose ±20-node window contains off-road surface slows for
that surface, while an all-road mark no longer inherits a loose patch under the car.

**Where the plan has no number, the queue head gets one — but never a corner past this lap's last one.**
The plan builds ramps only for the corners it decided to brake for; where it produces nothing — and there is
always a stretch where it does — the queue head is installed with a ramp toward its own apex speed, falling
back to the nearest corner ahead only when the queue is empty, because a corner that asks for no brakes still
has one, and a route term reading the same bend twice must not undercut it. The head still has to be the current
lap's: corners beyond the last corner are ignored until that apex has passed, so a stale braking flag on the
next lap's first corner cannot skip the last corner of the one being driven. Where the plan does have a number,
that number stands: it already accounts for the braking the car needs.

**Past the apex the corner hands the speed back through the smoother, not on a ramp of its own.** The route term
reads the tightest radius in a 1-2 s band ahead, so just past the apex that band still spans the corner and the
route term sits at its tightest — handing back at the apex with no preparation would step the speed down on every
exit, and the band can just as well sit above the held speed, so a bare handover would step it up instead. The
smoother that already shapes the route term (`SmoothFloat`, `RouteSmoothRate`) is given the work: on the apex tick
the corner's held speed is written into the smoother's *value* and the smoother's target stays the per-section speed
target it is already chasing, so the respected speed leaves the corner from exactly the number the car was holding
and chases the next section at the smoother's own rate. No blend, no clock, and no second term: the handover is a
step of zero in either direction, which is what the deleted one-second `ApexRampMs` blend and its
`SpeedTerm.CornerToRoute` label used to buy. The corner state outlives the speed on purpose: two seconds past the
apex (`CornerVerdictMs`) the verdict window closes and the corner's verdict commits. The flat hold it replaced —
`CornerModePostApexHoldMs`, the three quarters of a second of build 1969 — released the route in one step; fifteen
metres was the earlier rule, and it bunched the release on fast sweepers. The smoother is always running now — it
carries the route term itself — so the apex seed always has something to seed.

**The road's own shape corrects both terms.** A hill takes grip from both — the route term at the follow
point, the corner at its apex inside its braking map, where its grade enters as a deceleration change rather
than a speed factor. The roof's crest is a ceiling in both places, by two different routes: on the corner from the
crest standing on the apex itself, read straight from
the field, because that is where the tyre needs its normal load most and a braking ramp pointed at the ceiling will
brake for it; on the route through the speedpoint lattice — each crest links itself to its nearest speedpoint
mark and reduces that mark's speed, faded by how open the mark's bend is: full strength up to a 400 m radius,
fading linearly to nothing at 800 m (his ruling, 2026-12-16). A crest no longer caps the route term directly.
Corner cresting is kept exactly as it was. A corner whose apex is crest-capped teaches its learner nothing about its own limit — the pass measured
the crest, not the corner — so the clearance verdict is voided instead of crediting the corner with a clean line. A
pass that also made contact still deducts: contact is measured directly, clearance is inferred, and only the inferred
one is spoiled by the crest. The chicane exception is gone (2026-12-02): it used to be the one automatic relaxation — both terms boosted on an S-bend — but the detection misfired often enough to cost corners rather than gain them, so every corner is now planned the same way. The `IsChicane` flag, the apex relocation and the `SpeedTerm.Chicane` path are deleted.

**The brake prior also knows the road's vertical shape (2026-12-18).** A corner whose brake context is born with a crest sitting just upstream of its start seeds its brake factor lower — the braking ramp through that crest assumes less authority, so the car is already slow at the crest whether or not it flies. The crest is a birth-time prior only: the seed is where the brake learner starts, the passes are the verdict.

**Every node carries its vertical shape, the way it carries its horizontal one.** `TrackPoint.CrestDipRadius` is the
signed radius through that node's own neighbour sample (`CrestSampleNodes`), crest positive, zero where the road runs
straight, and it comes from one kernel (`CrestCurvature`) that the gate's hill-grip read shares, so the field and the
gate cannot disagree about what a crest is. It measures the whole chord, not the sharpest metre inside it: a broad
crest reads true, a short roof reads shallower than its peak, because the sample is longer than the car's wheelbase.
The route gate no longer fits the road to a two-second window: each **crest region** (below) is linked at the
lattice's build to the single speedpoint mark nearest its peak, and that mark carries the crest's vertical radius;
a mark several crests choose takes the tightest. The mark's speed is its law speed reduced toward the crest
ceiling — the speed at which the crest unloads the car by exactly `MaxCrestLift` — by the mark's blend:
`CrestBlendForRadius` is full at a 400 m governing radius and falls linearly to zero at 800 m. So how open the bend is
comes from the speedpoint's own `GovernsRadius`, not from the car's live radius, and on a straight the crest bites
nothing. The track analysis reads the crest's `LinkedBlend` for its colouring; the nitrous gate caps each mark by
the same linked crest, so the plan and the gate cannot disagree about what a crest costs. With the
`RouteSpeedPoints` toggle off, the route term applies the linked blend itself (`RouteCrestBite`, marks within
two seconds ahead, the same `ApplyMarkCrest`), because the crest bite is car physics and not behind the
lattice toggle (2026-12-16, review).

The field is then read once at load into a table of **crest regions** — contiguous stretches of crest-signed road,
each with its peak node, its first and last node, its length and the radius that peak reads. It is static, so it is
built once and logged with the track, and it is where a crest's *length* becomes visible: a short kick and a long
crest can read the same radius and do not cost the car the same time.

The same field answers the corner, and there it needs no region at all: the apex is one node, so the cap is a single
read of that node's radius against the same `MaxCrestLift`. Where that can bite was measured rather than assumed — the
share of each track whose crest ceiling falls below 60 / 80 mph runs from Figureight 0.0 / 1.2 % and By The Highway
0.6 / 2.3 % to El Burro 7.7 / 16.5 % and Offroad 8.6 / 16.8 %. So the change lands on the rally and offroad tracks and
the paved circuits are untouched by construction, which a first drive confirmed: Figureight did not move.

**Where the plan meets the moment.** The pedals are not the plan's number. They map the speed error through
one linear law — with a single deliberate exception below a walking pace, where a sub-split throttle is
rounded up to full so the car can get off the line — and then every reason cap, traction, instability,
overspeed, traffic, the track edge and the recovery, can only ever take authority away from it — the instability
cap among them, which was parked off for two builds (`TrackSpeed.StabilityCap`, 2003-2008) and is live again, so a
lifted wheel costs throttle — every wheel up adds its own bite, and the cap returns the moment all four are down,
faster than it fell, because a wheel reading zero is a fact about one tick and not a debt the car should carry.
Its floor is zero, so the cap cannot run past empty and there is no hold stored below the pedal to be paid back
after the landing. What keeps the car alive off the road, where a wheel is up much of the time, is *where* the cap
enters the composition: `StabilityThrottleFloor` holds stability's contribution at 0.66, so the cap may drain to
nothing while the pedal only ever loses the top third of its range. That ordering
is what lets the plan be conservative by construction without making the car slow: the plan promises what it
can keep, and the caps are what answer when the promise turns out to have been wrong.

**The route feathers the brake; the corner stands on it.** The route term's number is a speed to follow, not a
place to stop, so a car answering a wide bend a little fast should lift and drag, never stab. While the route
owns the speed the brake cannot pass `0.33`: the pedal is there to trim a small excess, and a large one is a
sign the plan has already lost the corner rather than a reason to bury the pedal. The cap is keyed to the term
and not to the car, so the instant the corner ramp takes over the pedal is free again — standing on the brakes
is exactly what a ramp is for, and nothing else is.

## Route speed — the lookahead window

**The route term is a measurement of the road ahead, taken fresh every tick, not a table about it.** The car slides a
window forward with itself: the tightest `SweepCurveRadius` between it and the window's far end wins — the lowest
speed wins, because `RouteIdealSpeedForRadius` is monotone in radius — and that one radius, through the law and the
surface grip, becomes `followTrackSpd`. With `Route Radius` on, an anchored window ending `RouteRadiusFarEndSeconds`
ahead is sampled as well and the tighter of the two wins; off — no longer the shipped default (set on 2026-12-16) — the slid window walks alone, one
second of road moved along by `Slid Radius Lead`, so 1.0 s sits at the car and 2.0 s looks a second ahead. The span is a second of travel; the end is `v · endSeconds`, so the horizon is in time, not in metres.

**Why no table (build 2119, his call).** The per-section chain that came before it — builds 2087-2118, every 40th
node carrying one baked speed — was right in law and wrong in phase: a corner's exit number depended on where the
seed lattice happened to fall, and every fix moved the artefact instead of removing it (a prune, then an apex
boundary clamp, then flanks pulled to half the cadence). Each one shifted the hole somewhere else. A sliding window
has no lattice, so it has no phase and no hole: the number is always about the road in front of the car. What it
gives up is the fixed per-section value — the plan moves every tick now, which is why the respected speed rides the
smoother rather than stepping between sections.

**A lattice returns, in a different job (2026-12-13, `Route Speed Points`).** The 2119 chain was deleted because a
corner's number depended on where a mark fell; today's lattice is built so that nothing about a mark is a fact of its
position. Each mark reports the tightest radius in a window centred on itself (`SpeedPointHalfWindowNodes` nodes either
side), so neighbouring marks overlap and a mark's number is the road *around* it — it does not inherit the segment
behind it and it does not own a section speed. The term takes the lowest of those radii across the marks that fall in a
moving band one to two seconds ahead, so the number still slides with the car and the marks only choose where the road
is sampled. The difference from the window is reach and kind: the window measures the road it is looking at, a mark
answers for the stretch it guards, and the term is the *lower* of the two, applied before the learner and the smoother.
The cost is stated once and is deliberate: because a mark's window straddles whatever lies inside it, its judgement is
conservative at a corner edge — that is the direction the artefact has to fail in. The lattice rebuilds on the route's
own revision, not on node count, so a same-length route replacement cannot hide behind an unchanged size.

**The instrument follows the term, not its own arithmetic (2026-12-13).** With `Show Speed Points` on, every mark draws
one line across the road with the law's speed for the focus car at the radius it holds; the mark the term is actually
reading is drawn yellow and prefixed `TERM`, and is drawn even when it falls outside the three context marks. The panel
shows the plan as difference bars around a marked zero — target minus the car's own speed, saturating at the same
margin either way — so a bar above the line means the plan wants more speed than the car carries and a bar under it
means the car is over its own plan. The ROUT bar reads the smoothed term, so its movement *is* the smoother's rate.

**Tyre derate — speed itself is the problem now (2026-12-02, build 2256).** The tyre's cornering window narrows with speed: peak slip angle = `fTractionCurveLateral / (1 + min(5, 0.1·v))` (wheel.cpp stiffness mod), so by 50 m/s peak lives at ~3.7°. Rather than flattening the radius law globally, the law now applies `AdjustForTire(v)` — 1.00 below 25 m/s, smoothstep down to the derate floor at 55 m/s and beyond (0.90 until build 2435, then 0.75) — to both the route law's output and the apex base speed. The exponent flattening stays in the code but `FlattenedRouteSpeedRiseEnabled = false`. Tunables: `TireDerateStartMps` / `TireDerateEndMps` / `TireDerateFloor`.

Why the downhill is baked and the crest is not: a descent feeds the car gravitational energy exactly where the
route asks it to turn, and a radius cannot see a hill. The bake scans the same window the radius does, takes the
**steepest descent in the direction of travel**, and damps through the same hill law the old term carried —
`√factor`, halving every 15°, floored at −29%. Uphill never raises the target, and the crest is kept out on
purpose: a crest takes grip a moment late, which is a timing problem, and belongs to the term that sees the
car's position live.

**The respected speed rides the pedal gauges' smoother toward the window's number**, so the plan tapers instead of
stepping, and the apex handover seeds that same smoother with the corner's held speed.

**The window's far edge is a cliff.** A bend leaves the window at `end` and the allowed speed steps up on that tick —
the same discontinuity the old chain had at a point switch, and for the same reason: something is in view until it
is not. The smoother is what turns it into a ramp (63% of the gap in half a second). If it still reads as a step in the car's
behaviour, the lever is a distance taper, not a wider window — the 1.5x cap that once did this job was rejected for
over-softening every corner.

The horizon readings come out of Racer's shared `LookAheads` table, and the table is deliberately generic. A
lookahead is only a horizon in seconds of travel: metres at the current speed (`v·t`), resolved against the
node chain each tick, wrap-aware, one walk per entry — so any horizon can be minted on the fly for a one-off
read, and the arithmetic is cheap. What the named members (SteerRef, OneSec) buy is repetition: readers that
want the same horizon every tick, or side by side, share a single resolution per tick instead of re-walking
the chain. The set is exactly the horizons with readers — TwoSec left it in 2106 when the speedpoint trust
joined OneSec (that trust gate is gone with the table, 2119), and in 2107 the four unread members (QuarterSec,
HalfSec, ThreeQuarterSec, OneHalfSec) went the
same way — and a horizon read again and again earns a name; a one-off stays minted.

## The lane law

**Goal:** put the car on the lane it was told to be on — as directly as the geometry allows and no
harder, so the correction is always present and never a fight.

**The idea.** A lane is a position, so the steering that serves it is pure pursuit: proportional to
the error, with no integral, and no standing error because it acts on position rather than on a
velocity. Steering is measured against the car's *velocity* direction, not its heading, which is what
makes the loop blind to a slide in exactly the way it should be.

**The gain, and its two speed terms.** The pursuit gain on a lateral error is `PursuitGain · wheelbase /
aim distance²`. The aim distance is a **slice of travel time** rather than a distance, clamped at
both ends:

- **down with speed**: while the lookahead tracks speed, the gain falls as one over speed squared.
  This is not a fudge; a preview proportional to time is what stops a fast car overshooting its aim.
- **the floor** and **the cap** are the two ends where a preview proportional to time stops being useful,
  and both are chosen rather than derived: below the floor the aim point would sit inside the car's own
  noise, and above the cap it would be far enough ahead to belong to a different bend.

**The lever.** The gain itself, and the lookahead's time. Both change how fast a lane is taken, and
neither changes what "on the lane" means.

**A ceiling stated in degrees.** How fast a lane change may happen is bounded as an **angle**, not as a metre
budget: while corner mode is not engaged and the car is quick, the ask may not point more than a cap off
the route at the aim's own node, and the cap ramps with speed — inert below twenty mph, forty-five degrees
there, five by sixty, flat above. A slow car placing itself needs the wheel it has; a fast one does not need a fifth
of it. It stands down off the track, where climbing back is the ask that matters. It is **absolute**: the limit holds whatever angle the car itself is
carrying, so a car already crossways has its aim pulled back inside the band rather than earning a wider ask. Lateral rate is then speed times the sine of the cap, so the limit is a
*time* per metre of lane rather than a fixed distance — the metre cap the outside procedure used to carry, and its
ramp up from ten centimetres, are both gone. The cap is deliberately on the aim rather than on the wheel: a capped
wheel at speed still crosses the road, which is the reason the crossing section below measures heading instead.

**Absolute targets and leaning targets, and the difference is deliberate.** A target *position* must
be absolute: stated relative to wherever the car happens to be, it holds a constant error and never
converges, so the *bearing* would have to grow as the car falls short. The corner's line is that kind
of target, because it is a function of the distance to the apex and the car has to arrive somewhere.

The lane is the other kind whenever it is a **lean into a bend**: the lean stays alive for as long as the bend
lasts, the bound is the edge rather than the answer, and nothing has to be unwound when the bend ends. The lean is stated as an **angle** — nothing at four hundred metres of radius, twenty degrees by a
hundred, flat inside that — and walked into an offset over the lookahead, so the ask grows with speed and
saturates at the lane wall instead of naming a position the car is told to reach. This is not the standing-error failure
above: there the error never closed, whereas here the bound is what ends the move.

**Three shapes were rejected on the way, each because of what the geometry actually is.** Answering
the *whole* inside edge once the bend is tight enough is a step, and a step is exactly what the
follower exists to absorb. A proportional *destination* sounds tidier and fails at the long end: a
sweeping bend never ends, so the car reaches the share and holds a lane it never gets the inside line
from. A share driven by *speed* confuses cause with effect — speed is what the curvature produces, so
a slow car would read as a tight corner and lean hardest exactly where there is least to lean for.

## The crossing rule — the second speed term

**Goal:** keep a lane change from reading as a car crossed up against its own direction — fade the ask
that would cross the car further, and never touch the ask that unwinds a crossing.

**The idea.** What makes a lane move look violent is not the wheel angle but the **heading the car
carries relative to the road**. A couple of degrees of wheel at speed is plenty to put a car across
the track, while a couple of degrees of crossing needs a fraction of one. So the quantity to shape is
the crossing angle, not the wheel.

**The currency.** The allowance is stated as the heading that carries the car sideways at a fixed
rate — a *sideways speed*, not an angle. That makes it follow one over speed by construction, and it
makes the same number mean the same thing at every speed: half the authority is spent at the
allowance, a third at twice it.

**The shape is a scale, not a boundary.** The ask that would cross the car *further* is faded by how
far the crossing is past the allowance: it keeps half its authority at the allowance, a third at
twice it, and never reaches nothing. There is no width to tune — the allowance itself is the only
knob.

**Rejected shapes, and why they are rejected for good reason.** A hard cap on the wheel was the first
attempt: wrong quantity (a capped wheel at speed still crosses the track), and a flattened top of a
proportional law runs a big correction at a constant command, which builds lateral velocity the tail
cannot shed. A step on the crossing is the same failure shape with a discontinuity added. Both were
driven; the scale was the one that read softer without going lazy.

**Where it applies, and the three exceptions that are the whole design.**

- Only the ask that crosses the car **further** is scaled. The ask that unwinds a crossing is the way
  back and is never touched. (This mirrors the damper, which also only ever corrects one way.)
- It stands down for **the entry itself** — braking target to apex — because turn-in is a crossing on
  purpose: the car has to point into the turn to rotate.
- It stands down *only* there. Keying the exemption on "the corner line owns the lane" was the first
  cut and it was wrong: the corner's positioning window opens seconds before the corner, so on any
  corner-dense track the rule was off for most of a lap.

**The open comparison.** The scale and the lane's follower answer the same question by different
shapes: this one softens the *ask* by how far the car has already crossed, while the follower softens
*when* the ask arrives. They have never been driven in that order, so whether the follower has made the
scale redundant is a question for the wiring file, which carries the switch and the drive it waits on.

## The lane's clock — three parts, three times

**Goal:** have every part of the lane look at the road on a schedule that matches what it is deciding,
so that nothing is decided once and then held past the moment it was true.

**The idea.** Where a source looks is a **time** — how far ahead the car will be on arrival — because a
fixed distance means something different at every speed while a time means the same thing everywhere.
What each part does with that time is then whatever its own question needs: the bend's tightness
decides *how much* lean the car wants, an arrival chord decides *how far ahead* to read that tightness,
and the corner's window decides *when* positioning is worth starting at all.

**The three parts.** The lean into a bend is a question about curvature, so it is asked about the road
the car will reach in a preview time and asked again every tick, which is what lets the answer grow and
shrink with the radius instead of being decided once at entry. The corner's line is armed by *time*,
because a positioning window is about when the corner will be there, and then shaped by *distance*,
because its profile is a function of how far the car still is from the apex. The delivery is a *rate*,
because a lane change that arrives instantly is a step however smooth the line it was aiming at was.

**Where the parts hand over is the design.** Three handovers, and only one of them is a reversal. On
entry the lean has the car pointing into the bend while the corner line asks for the *outside* line —
the one place two sources want opposite lanes, and because the lean is a fraction of the edge rather
than the edge, the reversal it leaves behind is small. At
the apex the corner line releases as its profile opens toward the exit and the lean resumes, inward
again and self-arresting, because the lean's own answer is bounded and the car does not have to be told
when to stop leaning. On exit the lean holds the offset the car reached while the corner line is
silent, so the car leaves on the line it chose rather than unwinding to the middle.

**An ask that would undo progress is refused.** Below its far clamp the corner line's profile is a
*position*, so a car already inside that position is asked to come back out to meet it — outward
against the corner, and then inward again as the profile sweeps on, which reads as a lurch out and
back. The blend therefore takes an ask only where it moves the car *toward* the apex. The hold at the
clamp is exempt, because prepositioning on the outer edge is what the window is for, and so is a car
off the road, for which this line is the way back. What is refused is the profile's outward half once
the blend has begun, never the line.

## The lane's inertia — a request, a follower, and why they are two things

**Goal:** carry the aim onto whatever the lane sources asked for, so that a request true for a moment
cannot step the car, and a source can change its mind as often as the geometry does without every
change being a movement.

**The idea.** The sources are recomputed every tick and are *supposed* to be jumpy: a source that
answers "the edge" and then answers nothing a tick later is telling the truth about the road, so
smoothing the source would hide the road rather than the movement. The answer is split instead — the
sources write a **request**, and a separate follower carries the **aim** onto it with lateral inertia.
The request is allowed to flicker and the aim is not.

**The follower is set against the line's own motion.** A lane offset traced through a bend moves at a
speed and an acceleration of its own, and those are what the follower has to keep up with, which is why
its numbers are derived from the line rather than chosen for feel. A follower too slow for the line
lags it through the whole traverse, and that is not a gentler lane change — it is the wrong line, held.

**The bound belongs to the lane and not to the follower.** The request is clamped by the same shared
bounds every other lane target uses, so half a car's width is respected at the edge. The follower is
*not* clamped by them: a bound laid on the aim is placed in one tick rather than carried onto, so a
corridor closing on the car teleported the lane the follower exists to keep continuous — the one
quantity it is built to make gradual was the one that jumped. The accepted cost is that while the car
is outside a corridor that has just closed, the aim sits between the car's own lane and the clamped
request, so the line may read outside the corridor until the car itself arrives. The one relaxation is
in the inertia: the snap that re-seeds the aim when the car is *placed* rather than driven — teleported
to the grid or returned to the track — skips the follower entirely, because a car put down on the road
must not then drive to the lane it held before, while the value it snaps to came through the same bound
upstream like any other request.

**The request and the aimed flag are separate facts, and the gap between them is the design.** A
consumer that needs to know whether a lane is being *held* rather than merely *asked for* must be
released with the steering and not with the request, so the flag is armed either while the request is
still an instruction or while the aim has not yet come back close to the car's own lane — one flag,
because those are the two ways the same thing is true. That is why a request already withdrawn can
still be under way.

**The aim may lag, but never past the request and never across the car.** A lag is only harmless while
the thing being chased holds still: whenever a source answers with the car's own lane, a lagged aim
becomes a target that moves with the car, and the correction turns into a delayed function of the car's
own motion — a loop with no fixed point, which is a limit cycle rather than a lag. So the aim is held
inside the interval between the car's own lane and the request, which is a point on the car when the
request *is* the car, and which leaves the ordinary trailing case untouched because the aim is already
inside it.

**Rejected shapes.** Leaving the target to step is the state that produced the symptom: a request valid
for half a second moved the car most of a lane, which reads as a lunge. Smoothing the *source* is the
same failure moved upstream and is worse, because the sources answer in fractions of a metre and change
their answer as the geometry does — a filter there throws away the road's own detail and leaves the car
on a line that was true a moment ago.

## The lane must explain itself

**Goal:** make the lane answerable per tick — why the car is being sent where it is being sent —
because every handover in this system is otherwise an inference from the car's behaviour.

**The idea.** A lane is decided by a chain of writers, each overriding the last, and each answer is a
number with no history, so reading the code tells a reader which writers *could* have fired and never
which one did. Each writer therefore records **why** it wrote what it wrote, in the same statement that
writes the lane, and the record outlives the tick only as a name. This is not bookkeeping for its own
sake: the corner's two phases, a commit card, an avoidance and a wall clamp can all produce the *same*
number, and the reason is the only thing that tells them apart in a log after the fact.

**The reason replaces the old flag rather than sitting beside it.** The writers used to keep a boolean
of their own meaning "an instruction was written here", and the reason now carries exactly that, so the
flag a consumer reads is that reason clause together with the aim clause it already had — one fact with
one home, described where the request and the aim are separated above. Keeping the boolean as well
would let the pair disagree, which is the disagreement the record exists to prevent.

**What it is and is not.** The reason describes the **request**, while the lane that gets drawn is the
**aim**, and the follower is why the two differ for a moment. The colour and the name on the debug line
are a read-out of the request, and the name is authoritative wherever two reasons alternate too often
for hue to separate them: a card ending mid-corner against the corner's own phase, or the instant the
profile passes through zero and its answer reads as no answer at all.

## The contact reaction — the last resort the lane does not own

**Goal:** when two cars are actually closing on each other sideways, steer out of it directly, without pretending it is a lane intent.

**The idea.** The lane and the side-by-side heading match both work by asking for a *place*, and a place is the wrong currency once the bodies are nearly touching: the lane layers already try to hold the pair's *combined* width of separation, so a pair still closing means those layers were not enough. The reaction is therefore not a second lane request and never moves the request. It is a steer offset added after everything else — deliberately outside the damper, the slide blend and the on-aim zeroing, because those stages exist to make a *corner* quiet and cannot be allowed to silence the one term whose whole job is an emergency. The neighbouring term is the pair's *prevention*: the heading match stops a convergence developing, and this one answers when it did not.

**The magnitude is geometric, not a fudge.** The quantity that says how much two cars are converging is the angle between their *courses* — true movement, not where the noses point, because a sliding car's nose is not its path, and the rest of the chain is built the same way. That angle is already the speed scaling: for a rival closing laterally at some rate while both travel forward, it is the arc-tangent of that rate over the forward speed, so a separate speed term would count the same thing twice. What is left to scale is the *opportunity* — the daylight between the two sides — so the term is nothing when there is room and the whole angle when the surfaces touch. Zero has to mean touching bodywork, which is why the ramp reads the gap between the sides and never the distance between the centres.

**The gate is what makes the sign honest.** The angle's sign and the side the rival is on only agree while the pair is closing, so the term is armed only then. Without that, a pair drifting apart would take the same angle the other way and push *toward* the rival — the countersteer's business, and the opposite of this term's.

**Where the goal stops.** It answers relative movement and never proximity: a stationary rival alongside gives nothing, at any distance. It is expressed in the same units as every other steering term, so the limiter still bounds it — which is the honest answer when the closing needs more than the tyres have, because no steering can fix that. And the sum over rivals is deliberately open: the limiter closes the wheel last, so an uncapped sum simply saturates, and whether anything else should bound it is its own decision.

**Rejected shapes.** A closing-rate remap onto a fixed degree ceiling, multiplied by a distance scale, was the first form, and it was speed-blind where it mattered: beside the tyre's own grant both factors read as a fudge, so the term became all-or-nothing at any racing speed and read as aggressive. A repulsion by proximity was rejected outright, because two cars passing close is racing while two cars *closing* is the thing to answer.

## The levels of the balance

The same tension — take the line properly without upsetting the car — is balanced at more than one
level, and the levels are not interchangeable: a fix at one does nothing for a complaint that
belongs to another.

**The lane level: how urgently the car takes a lane.** The law is proportional and acts every tick,
with no integral and no memory, so a car that is off its lane is always asking for a correction and
never waiting to be told twice. What bounds the ask is its own geometry rather than a softness dial:
the bearing to the aim point is capped at a right angle, so the ask saturates instead of running away,
and an aim the car is already on — inside the noise of that bearing — is dropped rather than flipped
tick to tick. The two things that set the size of the ask are the aim distance, which is a slice of travel
time and therefore a choice, and the car's own wheelbase, which is geometry rather than a dial. Too shy here
reads as late, imprecise positioning; too eager reads as a car fighting
itself. **Triage warning:** a lane complaint is usually the *target* arriving late — the lane stack's
window, the walls — and from the driver's seat the two failures look identical.

**The crossing scale is not part of that balance.** It does not exist to keep the car stable; it
exists so that a lane change does not read as a car angling itself across its own direction. It is
asymmetric and it stands down for the entry, so treating it as a stability knob misreads it.

**The steering level: never ask for more than the car can do at this speed.** The ask is clamped
after everything above it has had its say, so no lane correction, damper or maneuver can escape it.
The ceiling is a ladder rather than one number: the tyre's live peak slip at this speed, with the
grip-circle law — grip and gravity over speed squared, through the wheelbase — as the fallback, and a
slow-speed ramp that can only *raise* the ceiling so a crawling car can still place itself. Two
deliberate escapes exist, both on the answering side only: a countersteer earns authority towards the
slide it is correcting, and a damper term that is fighting the rotation is not capped. One more trim applies
with the whole car in the air: the ceiling drops to a quarter of the slide it already carries, because with no
tyre under it a full countersteer is a rotation spring, and the car lands snapped round rather than settled. One shape was tried and rejected (2026-12-17): the share of the peak the ceiling is measured against following the pedal, the driver's setting at full throttle easing up to the whole peak as the pedal came off, and then a fixed band in its place. Both drove well enough and were removed the same day, because the owner judges the static setting the better balance. The static row later became two dialled knobs: the standard target holds at light pedal and blends to a separate full-throttle target through the middle of the pedal travel, with the slow-corner allowance and the tolerance stacking on the effective value. Earlier shapes were automatic or hard-coded; this one gives the driver both ends.

**The speed level: the same law read the other way.** The grip circle also exists as a speed — the fastest
a car could take a radius with the wheel it is allowed — and that speed is blended into the plan, so a car
that cannot steer a corner slows down for it. What the two sides share is the grip and the geometry, not the
same rung of the ladder: the ceiling in force is the tyre's peak slip at this speed, and the grip-circle form
survives as its fallback for the case where that peak cannot be computed at all, while the speed side is
built from the grip circle outright. Reading them as one number is right in spirit and wrong in detail, and
this is the level easiest to forget, because the symptom of over-asking appears on the pedals.

**The damper is where stability actually lives.** Instability is a yaw problem: it is answered by the
damping term, whose gain falls with speed and is weaker on high-grip cars, with the ceiling as the
hard backstop beneath it. The lane law is not where oscillation gets solved, so a lane change that
reads nervous is a damper or a ceiling complaint far more often than a gain one.

## The route coast rise — a temporary offset that decays

**Goal:** when a car is coasting through a bend on part throttle with a little steering, the route target can
grant it a little more speed — the car is not asking for full pedal on its own. `AccumulateRouteCoastRise` grows
`_routeCoastRiseMps` while route speed has authority, the car is moving, the pedals are light, the wheel is turned
and the one-second projection is inside the road, and `ComputeTargetSpeed` adds it to the route term after the
smoother.

**Decay is the default state.** The field rises only while every gate holds and falls at
`CoastRiseFallMpsPerSecond` as soon as one closes — a closed gate is the normal, unwinding state, never a hold.
The earlier shape zeroed the field only at race reset and on corner entry/exit, so one coasted bend banked its
rise into the rest of the stretch until the next corner; the rise is temporary and its unwind is part of the law.
The corner entry/exit zeroes stay as the pass boundary.

## Temporary throttle confidence — asking for more pedal, not more speed

**Goal:** let a car sliding on part throttle ask for more of the pedal it already wants, without changing the
speed plan. The plan decides how fast to go; this decides how much of that decision the car is allowed to push
through when it is working the tyres. A steering gate was tried and removed at the driver's word — the slide
band and the projection are enough to decide the state.

**Why a pedal ask rather than a speed offset.** A speed offset joins the route term and competes with every
other speed term for authority; it would move the target the learner grades and the nitrous gate reads. The
ask sits one stage lower, on the number that becomes `Control.ThrottleDemand`. It never changes what the car
thinks is fast enough, so the corner and route learners keep measuring the same plan.

**The route-only authority was retired by the driver.** The field now feeds both
route and corner modes so one ask can be judged across the whole lap; the corner coast rise is parked in the
same pass. Under corner authority the projection guard already answers the "going off the road" question with
a brake, and the reason caps still own the pedal. The field is deliberately not zeroed on corner entry or
exit: the gate closes, the field unwinds, and the unwinding is visible at the pedal.

**Why the slide is a band.** A bare steer on a settled car is not working the tyre, and a full slide is past
the point where more pedal helps: the tyre has already given up. The floor is an absolute angle; the ceiling
is a multiple of the car's speed-derated slip peak, so it follows the same grip figure the steering side uses
and shrinks as the car goes faster.

**Why the ask is bounded on both sides.** A car already asking for everything has nothing to gain, and a car
asking for brake must not start the field climbing. The residual is still added on a braking ask — that is the
price of a field that always feeds through instead of switching off, and it is largest on the first braking
tick. The sum is clamped before the reason caps, so the field can only ask; TCS, stability, overspeed, rival
and off-track still hold their veto.

**The instrument is part of the law.** CONF shows the field itself beside THR in the pedal panel, not the
final pedal, because a bar showing the result would be indistinguishable from the throttle it is adding to.

## Traction control — the AI's throttle against the tyre's own verdict

**Goal:** get the most out of the driven wheels — hold longitudinal slip inside the band where the tyre
still produces force, so the drive is delivered and the corner keeps some grip.

**The tyre keeps the veto.** The plan keeps its number and the tyre keeps the veto: the plan holds a grip
figure, a radius and a gravity — the grip being a whole-car average of the per-wheel figure the engine
applies, so a car split across two surfaces reads as neither of them — and none of those says what the tyre
is doing with that grip at this instant, so TCS reads the slip itself and trims the *authority to execute*
rather than the plan's number. That is worth more than a tidy number, because past the peak a tyre produces
*less* force: the wheelspin a hopeful throttle creates is drive thrown away.

**Why the AI needs this at all.** A driver feels the wheel let go and lifts; the AI has no feel of its
own — its throttle is the plan's number, and the engine's own traction aids are coarse and not ARS's to
read. Reading the wheel is what stands in for that feeling. The throttle cap is this goal's
*implementation*, not the goal itself: anything else that holds the wheel at the slip it wants — a
better grip model, a different pedal law — serves the same end and would leave this system's goal
untouched.

**Why the target sits below the peak.** The tyre's maximum is a peak, not a set point: there is more
force just under it than just over it, so a controller that aims at the maximum spends half its time on
the wrong side of it. TCS holds a chosen operating point *under* the peak — that is the intent, and the
number that delivers it is in dispute: the raw slip field the car reads and the argument the engine's
traction curve is evaluated at differ by the curve's own scale constant, so the shipped target may sit a
quarter past the peak rather than under it. Filed as `slip-axis-scale` with a one-line in-game test that
settles it, which is also why nothing has been re-tuned on the strength of a reading. The trade it makes
is still the trade: a slice of force at this instant for the tyre's potential over the whole corner, and
the goal is the corner, not the instant. Nothing below the target is touched, so part-throttle, balancing
and a lift stay entirely the plan's business, and the cut has a floor because a car that lifts completely
gives up the balance it needs to drive out of the problem.

**One axis each.** What TCS attacks is longitudinal slip on the driven wheels; lateral slip belongs to
the steering side, and TCS never reads it. The lateral benefit is real but it is a consequence rather
than a target: a tyre spends one friction budget across both axes, so slip kept out of the longitudinal
one is grip left over for the corner.

**It reads the tyre, not the torque.** The wheels are read directly, and the sign matters: a wheel
locking under braking reads on the same axis with the opposite sign, so it can never trigger a throttle
cut. Off track the target is halved by a fixed ratio rather than by any surface reading — one binary state,
the same on every material — which is the same idea applied where the whole curve is lower.

**The twin on the other pedal.** The brake side shares the mechanism but not the goal: throttle-side
control *regulates* — it holds a curve point — while brake-side control *contains*, because full lock
does not sit on the curve at all but in the flat region past it. Same instrument, different question.

**What TCS is not.** It adds no grip and models no differential, it never lowers the plan's speed
target, and it is not there to be fast on its own — it is there so the lap the plan promised is actually
delivered on a tyre that is not behaving. A change that makes TCS alter the plan's speed has moved to the
speed level and left this system's goal behind.

## Gravity — one number, two meanings, and the rule that keeps them apart

**The model (his framing, 2026-12-13).** A car's grip is not one number, and the car's entity can carry more gravity
than standard — the off-road-abilities flag is modelled exactly that way: `Handling.Gravity` is 9.8, times 1.2 for a
flagged car, and it is the only place that ratio is ever created. So the flag means *this car feels more gravity*, not
*this car has stickier tyres*. 39 of the 41 fleet cars carry it, which is why every law below moves the whole grid at
once rather than a subset.

**The rule, and it is a units rule.** A G in this codebase is acceleration divided by **9.8** — every G-force readout,
every threshold stated in Gs, both downforce figures. That gives two sentences that are easy to confuse and must never
be:

- A law shaped **μ·g** (cornering, braking, the slip ratio, the front-slip guard's available grip, grade braking) takes
  the **car's** gravity, because that is the acceleration the tyre is actually being pressed with.
- A conversion **from a G back into m/s²** takes **9.8**, because that is what the G was defined against. A G figure
  measured at 9.8 does not become larger because the car feels heavier.

**What follows from the model, and what does not.** Crest lift-off is `v²/r > g` for the g the car presses back with, so
a flagged car legitimately gets a higher crest ceiling — that is the model working, not leaking. Slope handling, by
contrast, is **g-independent**: available traction is `μ·g·cosθ` and the along-slope pull is `g·sinθ`, so the ratio that
decides whether a car holds its line is `cosθ/sinθ` with g cancelled out. A 1.2g car pulls harder downhill and grips
harder doing it; charging it a steeper pitch penalty on top was a double count. `HillGripFactorFromPitchAngle` is
therefore a pure function of angle — no car, no gravity, nothing per-car about it.

**Three sites are wrong under this rule and are corrected in this pass (2026-12-13):** the corner-requirement
predictor multiplied a measured G by the car's gravity instead of 9.8, so flagged cars looked 20% stronger than they are;
the hill-grip factor scaled its pitch by the gravity ratio, costing those cars 2.4 to 4.9 points of grip at 3-8 degrees;
and two `GetHillGsLoss…` helpers had no callers at all. The G-versus-g rule above is the thing to read before adding any
law touching gravity.


## The standing limit — theory reaches a guess, not the truth

**The limit:** how hard this car can brake for this corner, today, is not derivable from the track. Every
number the plan can compute ahead of time — the grip circle, the radius, the geometry of the braking zone
— is a *model* of the tyre, and a model of a tyre is a good first approximation and nothing more: it
cannot know what the surface under the wheels is really offering at that moment, and the moment is the
only thing that decides the stop. So the design cannot answer "how hard do I brake here" from theory, and
it does not pretend to.

**What it does instead.** It uses a deliberately simple one-dimensional correction. Each corner keeps its own brake factor; fresh corners seed at `0.8` (the constant is `CornerContext.BrakeFactorSeed`, one owner for the initialiser, both construction sites and the fallback), learn against a `0.33–1.30` clamp, and the shared hard-coded `Racer.BrakeRampIdealDeltaMps` (`1.0 m/s` over target) is treated as ideal, with a flat ±`BrakeGraceBandMps` (`0.05 m/s` since 2026-12-02; was 0.5) hold band around it. At the fixed ramp-end node — the first node of the corner's out-in arc (`LaneAimNode`), floored at fifteen nodes back when the arc is shorter — the car reads its signed speed error against the corner’s commanded arrival speed. Every miss from that ideal moves the factor in the direction that closes it: hot arrivals brake earlier next pass,
by a twentieth of the error (`BrakeRampErrorDivisor`, widened from ten on 2026-12-16), clamped to a quarter of a notch per pass; slow arrivals allow a later brake point,
rising by a flat `BrakeFactorRiseStep` whatever the size of the overslow (his ruling, 2026-12-16) — the rise
only reopens a brake point that was too early. Nothing is shared between corners, and corners the plan did not ask to brake are not adjusted. It is not a model of the tyre; it is a bounded calibration of the one place the model is deliberately weakest. The same shape recurs wherever the model is the weak part: TCS reads the wheels rather than believing the plan. It was tried on the steering ceiling too — taking the lower of the model law and a measured slip allowance — and that one read slower swerves and was parked, which is why the ceiling today is the model law with a geometry fallback and the parked law is cited here as a shape rather than as a live consumer.

**The inside entry — a proof of concept (2026-12-13).** The out-in arc can only be driven from the outside
half of the road: arrive on the inside and the intended speed is a promise the line cannot keep. So the
plan takes one reading where the brake ramp ends — which half of the road the car is on, from its signed
lane offset against the corner's turn sign — and, if it is inside, subtracts a fixed ten mph from that
corner's held speed until the apex. The subtraction is transient by construction: it is keyed to the pass,
never written into the corner's learned offset, and the verdicts still run — the offset is a temporary speed
reduction only, it does not void a pass (his ruling, 2026-12-16). Edd's ruling: a flat ten mph first, as the dumb proof of
concept; scaling it by how far inside the car sits is the obvious next step if the drives want it.

**Three buckets, sorted by staleness.** Everything the car acts on sorts by whether the truth goes stale,
and by how fast. An unknown that never changes is *known* and precomputed — where the corners are, how they
bend, where each span starts — so nothing about it is ever measured; a car reads its own state every tick,
but state is not an unknown and needs no discovering. An unknown that changes over laps is *learned*: read
once, corrected, and kept per car and per corner, which is what the braking factor is. An unknown that
changes per tick is *read*: the tyre's answer to the throttle, the slide, the crossing, the slip a wheel is
already carrying.

The appropriate throttle shows why the fast bucket cannot be avoided, and it is not a number that exists
to be known: it depends on what the tyre does in response to it — the surface, the load, the slip already
there — so the answer is only defined inside the loop, and it is a measurement question even though the
*policy* behind it, holding the tyre just under its peak, is a decision. The rule that follows is a
property of the unknown rather than a preference: learn the ones that repeat, read the ones that do not.
Getting the sort wrong costs in both directions — a learner pointed at a fluctuating quantity is a filter
carrying yesterday's answer, and a live reading pointed at a repeating one throws away every lap's worth of
evidence. Put the way the codebase puts it, the slower a truth changes the further it may live from the
pedal: compute once and publish under a staleness budget, read here as a property of the world rather than
of the code.

**Where each kind may live.** The sort decides that too: a known number belongs in the shared table, a
learned one in that car's own memory, and a read one in the per-tick path, where it must not be cached at
all. It is why the corner table is common to the whole field while the braking factor is per car, and why
slip is read fresh on every tick.

**Five responses to an unknown.** Reading is the moment's answer, used once and gone: slip, the crossing,
the slide. Predicting is that answer carried forward — position, velocity and recent acceleration
extrapolated a short way, `pos + v·t + ½·a·t²`. Three things consume it: the lane preview leads the lane
error with the motion the car is already committing to, so the steering anticipates drift instead of
chasing it; the side to pass a rival on is picked from the predicted heading over the next second; and when
the projection lands beyond the track edge the combined input is capped — and this is the guard that keeps a
car from strolling off the outside while the plan still believes it: no slide required, no scaling by how far
past the edge the point lands, and nothing at all while the applied steer sits under two degrees — a car moving
across the road, or one not yet turned in, throws its projection past the edge by geometry and not by intent, so
the guard stays quiet until the wheels actually steer. What is left is a ramp at two units a second down to half
brake while the projection is off the road and back up at the same rate once it returns. That last one shows how
a prediction usually ends: as a
*bound* rather than a command, because the plan keeps asking for what it wants and the projection takes the
lower. A fourth prediction is built the same way without the projected point: whether a corner needs braking
at all is decided by carrying the car's current longitudinal acceleration forward to the entrance and
comparing the arrival speed it implies against the apex speed. The horizon is short and the law crude, so a
prediction belongs only where a false alarm is cheap, and a spurious wheel correction is far cheaper than a
spurious lift. Arbitrating is when two sources disagree and
one wins for now: take the lower of the model law and the measured one, or let the reading veto what the
plan asked for — settled and forgotten, so the next lap meets it again from the same place. Adapting is
state kept inside the loop while a condition lasts and released when it ends: an integrator rather than a
memory. Its live instance is the glide every pedal cap moves on — cutting at one rate and recovering at
half of it — which is also why a cap that snapped on and off would read as a step; the parked slip
allowance and the older live-adjusting throttle control were the same shape. Learning is the
durable meeting — state kept against an object rather than a moment, per car, per corner or per track,
corrected on clean evidence and used to change the model next time. The test between the last two is
whether the state outlives the condition that created it, and whether it is attached to something the car
will meet again. The three also work together more often than alone: a prediction decides *whether* to bound
something and is recomputed fresh each tick, a glide decides *how abruptly* that bound arrives, and the
arbitration decides which of the two — the plan's request or the bound — the car actually gets.

**What a learner can and cannot settle.** A reconciliation has a ceiling worth knowing: it settles
*magnitude*, not *form*. A learner can discover that this corner takes more braking than the model
believed, but it cannot discover that the braking-distance law has the wrong shape, because the only thing
it may move is the single number that law multiplies. When a learner keeps landing against its own limit,
the shape is what wants re-deriving, not the factor.

**What actually learns, and for how long.** Two behavioural learners exist, both per car and per corner: the
braking factor, which arrives on its seed, and the corner-speed offset, which arrives at zero and is earned from
the clearance between the car's actual outer side past the apex and that corner's outer road edge, not from how
tidy the pass looked. That balance point sits a car's width plus a metre short of the edge rather than on it, so
the rise only pays while that room is genuinely there and a pass that hugs the paint is already a deduction; and
the side is read from the corner doing the judging, never from the curvature under the car, because an S-bend
flips it between the apex and the sample. One pass may only move it so far — a step limit, not the stored
clamp — because a wide track hands a single pass enough clearance to swing the corner by a dozen metres a second
at once. Two things void what a pass measured, with one exception behind them: a hit, read as a three-g step in the horizontal acceleration inside
one sample, voids the whole pass for four quiet seconds after it and leaves the corner to the next one — except on
motorcycles and bicycles, where a hit does not void the verdict (his ruling, 2026-12-16): two-wheelers drop and scrape
on physics this law was not written for; a slide past twenty degrees voids only the
deduction, because a wide line under a spin says nothing about where the corner's limit is; and a hit that landed
off the road is the corner being too fast rather than bad data, so it pays the step limit instead of being
discarded.

**Two apparent gaps are deliberate.** A corner that never asks for a lift is never judged at all — entry needs
the corner's own speed to sit below what the car is carrying — and that is right: it means the corner's model
speed is above what the car brings, so there is nothing there to learn. A pass that produced no slide earns the
coarse rise rather than a measurement, and that stands for now: it is the honest side to err on, since the
alternative is a corner left untouched while everything around it learns.

Neither survives the race — the reset that prepares a car clears both — so the field earns its braking and its
corner speeds again over the laps that follow, and nothing carries between sessions. Two other mechanisms are
often mistaken for learning and are not: the memory layer
*discovers* the game's own offsets once and caches them, and the stability check *calibrates* a car's
at-rest ride height while the car is standing still, both of which are one-shot measurements rather than
accumulating corrections. The pedal-side glides and the parked slip allowance are not learners either: they
adapt within a tick or within a corner and forget immediately. Persisting either learner per car and per
track is therefore a real and separable feature — and it would need an invalidation rule first, because a
lesson is only worth keeping while the car and the track are still the same.

**Theory, reality, practice.** The three read as a slogan — what reasoning settles, what the moment
settles, and what experience settles — but the axis behind them is staleness and not truth: the theory is
exact about the track and only approximate about the tyre, and a live reading is true only for as long as
the tyre takes to change. Practice carries the same caveat from the other side: it counts only when the
attempt was honest, which is why a braking sample taken while the car was already sliding is thrown away
rather than learned from.

**A limit can be bounded, not measured, unless it is exceeded.** A car driving well never reveals how much
grip it has: at the apex of a corner taken inside the limit, the lateral g it produces is the *demand*, not
the tyre's maximum, so the peaks a well-behaved car records are a floor on its grip and nothing more —
learned from those alone, the model would only ever be confirmed in its own timidity. The maximum shows
itself exactly once, when the car steps over it, and the sample is contaminated by the slide that produced
it. So the usable evidence is two-sided and comes from events that happen anyway: sustaining a lateral g
without breaking away proves the model is not too high by at least that much, and breaking away at a demand
below the model's promise proves it is too high. Bracketing needs no test track and no clean room — it needs
a filter that decides when a sample was *honest*, which is the same requirement any brake analyser must
meet by refusing samples it cannot interpret. Asking for a flat, solitary corner would be
asking for a laboratory this game cannot provide; ask instead for events that can be recognised.

**Except in the braking zone, where the car is at the limit by choice.** The stop is the one manoeuvre the
AI makes at the tyre's edge deliberately: a straight, no lateral work competing for the budget, and full
pedal as the normal command. And the engine's tyre model gives both slip axes **one** friction ceiling —
`GetTractionCoefficientFromRatio` (`wheel.cpp`) returns the same curve for either axis, with the lateral
angle merely mapped into the same normalised domain through `fTractionCurveLateral`, so that value sets
*where* the peak falls and not how high it is, and a combined clamp then makes the two axes share one
budget. So the limit measured under full pedal is the coefficient the corners are planned with, which makes
a braking zone an instrument where a corner is not. The sample still needs tagging — speed, because
downforce adds normal load; grade; and the surface class — plus a cleanliness test, and the plausibility
filter has to become a bracket rather than a discard, since a reading above the model is the evidence
rather than the error.

**The baseline, and what may change it.** The plan's answer is always the baseline everything starts from,
and the baseline is itself two kinds of thing: facts measured once about the *track* — where the corners
are, how they bend, how wide they are — because a track cannot change on us, and a *model* of the car,
because a car's truth varies with the surface, the downforce and the moment. Truth then arrives on top in
four modes, and what distinguishes them is whether they move the command or the baseline: predicting shapes
the next second, adapting holds a level while a condition lasts, and arbitrating bounds the request — all
three modify the command and are released — while learning rewrites the baseline itself. That asymmetry is
the vocabulary in one line: the measurement is what it costs to be right, and learning is the only thing
that moves the floor.

**Why it is worth stating.** "Can we compute this ahead of time?" has a third answer besides yes and no:
*precompute the shape and let the car apply its own factor* — an apex speed for the downforce the car is
actually making, a crest severity rescaled by speed squared, a braking factor corrected by the car's own
last attempt. That is the pattern to reach for, and the cost is paid in laps: on a corner this car has
never braked for, the plan is running on the seed, which is a guess. It is why the first lap of a corner
is not the one to judge the AI on, and why a learner that corrects on bad evidence is worse than no
learner at all.

## Nitrous — a bottle spent only where the road cannot take it back

**Goal:** spend nitrous only when nothing ahead could conceivably force the car to slow. The cost is
asymmetric, and the asymmetry is the whole design: one bottle exists per lap, so a wrong *yes* is spent
on a panic brake into whatever comes after, while a wrong *no* simply waits for the next straight. Every
gate below therefore fails towards no.

**Why a horizon and not a radius.** The car never stores a speed for a future node — the plan collapses
the future into a speed the car should hold *now* (the lowest of the queued apexes' braking curves, the
smoothed route term and the crest ceiling). So "what will the plan want six seconds out" can only be
evaluated, never looked up. The gate evaluates it: it walks the speedpoint lattice where the car stands,
so there is no cached list and nothing to go stale.

**The three numbers of the road gate.** They are one decision in three parts, each read at the
judged speed (the car's speed plus the speed offset):
- `NitrousSpeedPointHorizonSeconds` (5 s) — **how far ahead it looks** for speedpoints to check, in
  seconds of travel at the judged speed. A lookahead, not a distance.
- `NitrousGateSpeedAllowanceMph` (30 mph) — **how much faster** the car will be going when it fires;
  every mark inside the lookahead must be takeable at that speed without lifting. A straightness test: a
  mark that cannot take it means a lift mid-burn, so the bottle waits.
- `SpeedPointHorizonMinMetres` (200 m) — **the judgement floor** for the slow car: five seconds of its
  own speed would be only ≈120 m or less, not far enough to judge the road; permission asks by metres
  when seconds would shrink under misfortune.

Combined: look five seconds down the road at the speed the burn will reach, refuse the burn unless every
speedpoint along the way could take the car at that speed without lifting, and never judge less than 200 m
of road.

**The allowance is a filter, not a guarantee.** 30 mph is deliberately looser than any measured burn gain
— the gate never promised the burn is controllable at that speed, only that the road ahead is straight
enough to demand almost no lift. The gap is tracked in the revisit row of `registers/PENDING.md` (nitrous
gate).

**The test, as ruled (2026-12-13; allowance 30 → 50 → 30 mph, floor 300 → 200 m, horizon 6 → 5 s on
2026-12-16; one gate since 2026-12-16).** Judge the road at the speed the burn is expected to reach — the car's current speed plus
`NitrousGateSpeedAllowanceMph` — not at its current speed: work out how far the car travels in five
seconds at that reference speed (floored at 200 m), and refuse the burn if anything inside that distance
wants a lower speed than the reference. **The cached ten-slot window was deleted on 2026-12-16 (his
ruling): the lattice is the only road gate.** The window's slot cap let crests crowd a corner out of the
list, its list had to be kept fresh through every learner write and race reset, and it judged a corner by
the plan's arrival speed while the lattice judged the same road by the law — two answers to one question.
Its deletion also drops the corners' learned speed offsets from the nitrous judgement: the lattice mark
carries the geometry law only (`RouteIdealSpeedForRadius`), not `CornerApexSpeed` — an accepted hole, kept
simple on his word.

**The road gate: the lattice (2026-12-13; sole gate since 2026-12-16).** Every mark within the horizon
must say the road needs no lift, and "lift" is throttle: the mark's own stretch, through the same chain
the point term uses — law, descent, surface, slope, its own crest ceiling — must not want a slower speed
than the reference (car speed plus `NitrousGateSpeedAllowanceMph`), less the `NitrousLiftDeadbandMps`
deadband. One comparison per mark, one refusal line naming the mark that binds, its distance and what it
wants. Two properties of the horizon are deliberate. It is `max(5 s at the judged speed, 200 m)` because a
horizon in seconds collapses with the car: a rival recovering from a crash at walking pace saw three
marks and passed its own test, while at 200 m it judges ten. And the floor does not make the gate
stricter *in speed* — at low speed almost every mark passes — it makes the gate honest about the road
the burn will cover, since the burn's power arrives long before 200 m is spent.

**A mark is judged on its own road, not the car's.** A mark five seconds out sits on road the car's own
window never sees; borrowing the car's live descent and surface would read one stretch's hill and ask it
about another's. The gate reads the mark's node — its gradient, its surface grip, its crest — which makes
it disagree with the live term at the same place on purpose: the term answers "what should I do now", the
gate answers "what does that road demand", and the gate is the one allowed to reach.

**The allowance: a straightness test (set to 50 mph, then back to 30 mph on 2026-12-16).** A car that can take
a corner under nitrous can still be the wrong car to fire into it — an AWD under heavy nitrous pushes wide —
so the gate asks whether the road is straight enough to demand almost no steer: open only if every mark could
be taken at current speed plus `NitrousGateSpeedAllowanceMph`. It was raised to 50 as a cheap stopgap and set
back to 30 the same day. **Filed for revisit:** the horizon is still time-shaped (5 s at the judged speed,
≈228 m at 102 mph judged) short of a corner at 440 m — the distance horizon (burn leg + per-mark braking via
`BrakingDecelBase`) is the revisit (`registers/PENDING.md`, nitrous gate).

**The car must be clean, not just the road (2026-12-13, his ruling).** The burn is also refused unless the
car is braking at nothing, holding a full stability cap, demanding full throttle, sliding under one degree,
steering inside its gate, off the kerb's far side, above first gear, and past the arm delay. The stability
and throttle gates read tolerances rather than exact ones, because both quantities converge onto their
maximums and never land on them in float.


**Known holes, kept on purpose.** **Edd's ruling (2026-12-13): a weakness found is documented and left in
— the fix waits until it actually shows on the road.** The finish-line bypass is the first of them: a
rival within eighty metres near the line skips the road check entirely, so a burn there is elected on
position rather than on road, and it is the thing to read first if a burn ever ends in a wall near the
line. One more is accepted rather than fixed: the lattice mark judges the road by the geometry law, not by
this car's learned corner speed (`CornerSpeedOffsetMps`) — corners are ignored in the nitrous gate since
2026-12-16 (his ruling), the ten-slot window that carried `CornerApexSpeed` being deleted. One more belongs to
the fire conditions rather than the road: the gates ask that the car be clean, but the burn's own force
rides the game's power multiplier, which no throttle cap scales — stability and traction control still
limit the pedal during a burn and cannot touch the boost. Scaling the multiplier by the stability cap is
the one-line fix; it has been offered and not ruled on.

**Two traps, both found in review.** `ForwardNodeDistance` wraps on a circuit — a node already behind
the car reads as roughly a lap ahead — so any decision about "passed" must use `SignedMetresToNode`,
which is signed. And the burn's length must use the mean of entry and end speed: the car does not hold
one speed while nitrous pushes it.

## The settings guard — a key that is touched but not owned

**Goal:** make it impossible for a setting to look like it persists while the next load quietly deletes it.

**The schema owns the keys, and one place declares them.** Each owned ini file has a spec list naming every key, its default, its kind, and — for a list-backed key — the exact spellings the file is allowed to hold, while an absent default means absence is a real state rather than a hole. Nothing else is entitled to an opinion about which keys exist, which is what keeps the file's shape reviewable in one sitting instead of reconstructed from its call sites.

**The store refuses what the schema does not own.** A read or a write of an undeclared key is rejected and reported rather than written, so the session behaves the way the next load will instead of pretending until then. Three read behaviours carry three meanings — a read seeds the key, a migration seeds it only when the target is absent, and a key whose absence *is* the state is probed without seeding — and mixing them up is how a sentinel ends up written into the file.

**The load passes are ordered, and the order is the contract:** create the files, then prune, then complete. Pruning before completing is what stops a default shadowing a migration; completing last is what repairs a value the domain rejects, snapping a number to the nearest offered spelling and a mis-spelled string to the canonical one.

**What the load cannot see, the checker reads.** The passes rule on the file they are handed and are blind to whether the code agrees with the schema, so a static check reads both, fails on any disagreement between them, and fails on a default the schema's own repair would reject. It states what it could not check rather than implying coverage, and it is wired as a build step rather than a report someone has to remember to consult.

**Where the goal stops, and what was rejected.** The check is literal-only: a key declared in a loop, a computed default and a computed domain are counted and reported, never verified. It can also only judge whether a value is spelled legally, never whether it is right, so a setting that persists correctly and does the wrong thing is outside it. The rejected shape is trusting the load-time passes alone, which can only rule on the file they are handed: a key the code invents looks persistent for a whole session and is deleted at the next load, which is exactly how a governor switch once appeared to persist.

## What this file does not cover yet

The damper's law, the slide blend and its countersteer, the steer limiter's ceiling and the brake side's own
caps, and the recovery state machine all have design intent worth
writing down — they live in `AGENTS/AGENTS-STEERING.md` and `AGENTS/AGENTS-TECHNOTES.md` today only as live description.
Naming them here is deliberate: this file is expected to grow, one system at a time, and nothing in it
should be read as a claim about a part that is not written up yet.