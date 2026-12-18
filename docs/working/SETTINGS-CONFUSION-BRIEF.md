# Settings confusion brief

You are rating, not fixing. Imagine a casual GTA V player: plays the story and online races, has never tuned a car,
does not know vehicle-dynamics words. They open this mod's in-game menu and see each row's label and its
description, exactly as printed below. Rate how confusing each row is to that player.

Scale (use it exactly, 1 to 9):
1 = obvious to anyone who has played a racing game (e.g. number of laps)
3 = plain words, clear what it does, even if you never touch it
5 = you understand the words but not what it changes in the car or when you would touch it
7 = technical terms a casual player does not own; the effect on the car is a guess at best
9 = meaningless without knowing how the system works inside

Judge only from the label and description as a player would. Do not read the source code, do not look up what
the setting really does. Rows are numbered; keep the numbers.

01. [Race] Select Track - "Pick the race to instance."
02. [Race] Laps - "Number of laps before the race is considered finished."
03. [Race] Target Grid Size - "Target number of AI opponents for the grid. 0 races the track alone."
04. [PI Settings] Grid PI Mode - "How the grid's performance index is chosen: Absolute uses PI Target; Relative To Mine uses your car's PI plus PI Offset."
05. [PI Settings] PI Offset - "Field PI = your car's PI plus this offset, resolved when the grid spawns."
06. [PI Settings] PI Target - "Fixed performance index the grid is selected around."
07. [PI Settings] Max PI Deviation - "How far a rival's PI may sit from the grid's target. Off takes the closest cars however far."
08. [Track Creator] V2 Track Creator - "Experimental: route from sparse anchors with biarc spans instead of node-by-node drawing. Saves a Version 2 file that expands on load."
09. [Rivals] Grid Sorting - "Sorts the rivals only; your car is added last - the back on a circuit, the front on point-to-point."
10. [Rivals] Car Roster - "Vehicles is re-read each time this menu opens, so a roster added there appears without a reload."
11. [Rivals] Repeat Cars To Fill Grid - "Off, the grid is only as long as the pool allows."
12. [Rivals] Nearby Cars - "The cars around you, taken as rivals. Join And Tune also lets Auto Styling restyle them."
13. [Rivals] Auto Styling - "Restyle the spawned cars only, skipping your own and any car that already has a mod kit. Runs during the countdown."
14. [Rivals] Menyoo Skins - "Cosmetic only, and only on the cars ARS spawns: your own car is never touched."
15. [Rival Pace] Corner Speed Offset (mph) - "Seeds the speed rivals dare to carry into every corner; each corner's learner moves it from there, at most 3 m/s per pass, with no stored range clamp. A corner takes the speed whenever its braking ramp drops below the car's own sp"
16. [Rival Pace] Road Curvature Offset (mph) - "A flat shift on the route term's own speed: the lookahead window says what the road's curvature allows, this moves it in mph. The learner that would move it is parked, so this row is the only thing that does. A corner overrides th"
17. [Rival Pace] Brake Ramp Analysis - "Adjusts each braking corner's brake factor toward   m/s over the target at the fixed ramp point: more over lowers it, less or under raises it, and a pass within 0.05 m/s of the aim holds. One pass per corner, clamped to 0.33–1.30."
18. [Rival Pace] Corner Speed Learning - "Each corner learns how much speed rivals dare to carry through it: the learned number is an offset in m/s on the corner's target, starting at the Corner Speed Offset setting. Past the apex, the pass keeps the least clearance betwe"
19. [Rival Pace] Slide Brake Cap - "From half the car's peak slip angle at that speed to 1.5x it, the brake eases from full down to a third: a sliding tyre has no grip left to brake with, and pressing harder only upsets it. Off leaves the pedal to the plan alone."
20. [Rival Pace] Max Crest Lift (g) - "The crest lift, in g, the car may feel before the no-fly gate slows it: 0.1 is very conservative, 2.0 only the sharpest features."
21. [Rival Pace] Route Radius - "Measure the two-second route radius that sets the general speed reference. Off leaves only the near radius, which is the A/B: the near one alone reacts late on a fast approach."
22. [Rival Pace] Slid Radius Lead (s) - "The lookahead window is one second long; this picks where it sits. 1.0 puts it right at the car - what it is standing on plus the next second; 2.0 puts it one to two seconds ahead, where the road is not yet under the wheels; 3.0 t"
23. [Rival Pace] Slope Loss (%) - "Share of the tuned slope speed cut: 0% ignores slopes, 100% is the tuned cut, 200% doubles it. Pitch counts both ways."
24. [Rival Pace] Overspeed Correction - "Throttle lifted per 0.1 G of surplus when the car pulls harder than its wheels explain. Arms on a settled car above 30 mph on a straight."
25. [Rival Traction] TCS - "Cap AI throttle against a wheelspin target. Off lets AI throttle go unlimited - no traction control at all."
26. [Rival Traction] TCS Wheelspin Limit (%) - "The wheelspin the AI throttles to, as a share of the peak-traction slip: 100% is the peak, 80% just under it."
27. [Rival Traction] TCS Cut Softness (%) - "How far past the limit the cut spans before the throttle floor: the ceiling is the limit plus this share of the peak slip."
28. [Rival Traction] ABS - "Caps the brake to keep the fronts off lock: full pedal until front slip passes half a lock, then tapers, and cuts the brake entirely once a wheel locks. 15 mph and above; ABS <name> in the log when it bites."
29. [Rival Steering] Steer Damping - "Yaw-rate damping in seconds. Lower is crisper; higher opposes rotation more."
30. [Rival Steering] Damper Countersteer - "How far past neutral the damper may turn against the car's rotation, in degrees. 0 cancels the command and no more."
31. [Rival Steering] Peak Slip Target - "How much of the outer front tyre's peak slip the guard lets it use before it cuts: 100 % aims at the peak, below that the car never reaches its grip, above that it slides. It is read on the outer wheel, the loaded one, while the i"
32. [Rival Steering] Peak Slip Tolerance (°) - "Extra slip the guard allows on top of the target, in absolute degrees of that same outer front wheel: 0 cuts at the target, 2 lets the tyre run two degrees past it, 6 is past the point where the tyre's force is flat, i.e. no guard"
33. [Rival Steering] Deepest Cut (%) - "How much of the wheel the guard may remove at the bottom of a slide: 60 leaves 40 %, which is where the tyre's force stops falling, so a deeper cut costs direction and buys no grip. 0 turns the cut off; 100 leaves nothing."
34. [Race Rules] Timeout (s) - "Grace period after the first racer crosses the line."
35. [Race Rules] Racer Autofix - "What the rivals' cars survive: Off takes damage like yours, Auto Repair rebuilds a body or engine below half, Invincible is proofs plus an instant repair."
36. [Race Rules] Hide DNFs - "A dead-engine car is dropped under the track, frozen and invisible, and ignored by the AI. Off parks it on the shoulder."
37. [Race Rules] Rubberbanding (%) - "Packs the field: leaders slowed and laggards boosted by distance from the middle. 0 off, 100 max (0.66x leader, 1.33x last)."
38. [Race Rules] Rubberband Mode - "Natural = leaders are slowed only. Artificial = leaders are slowed and laggards get a torque boost."
39. [Race Rules] No Collision - "The racers do not detect each other and pass through each other. World collision is untouched."
40. [Race Rules] Nitrous - "A fresh nitrous bottle each lap. Rivals fire on straights; you fire manually."
41. [Race Rules] Route Speed Points - "On: inside the corner override, the track speed is the LOWER of the route term and a speedpoint term — one mark of the route-speed lattice every 40 nodes, each governed by the tightest radius since the last mark, seeded with the s"
42. [Race Rules] AI Nitrous Power (%) - "The AI's bottle as a percentage of yours: 100 the same, 200 twice. Your own burn is unchanged."
43. [Interface] Racing Tips - "How often a tip is shown when you pass an apex. The tips themselves are in Settings\tips.txt."
44. [Race] Show Track & Grid Rows - "Load Track and Build Grid in the Race menu. Off and not changeable."
45. [Controls] Hotkeys - "Allow the configured virtual-key chord to open the ARS menu. The ars cheat remains available."
46. [Controls] Menu Modifier - "First key of the ARS menu chord (Windows virtual-key code)."
47. [Controls] Menu Key - "Second key of the ARS menu chord (Windows virtual-key code)."
