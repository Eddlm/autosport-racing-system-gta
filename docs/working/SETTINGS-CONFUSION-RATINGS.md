# Settings confusion ratings (casual-player view), two independent raters

Recorded 2026-12-17. Each player-facing menu row of ARS, rated 1 (obvious) to 9 (meaningless without knowing the
system inside) for how confusing it is to a casual GTA V player. Two raters scored the same list separately, from
the label and description only, without reading the code and without seeing each other's scores: DeepSeek (the lead)
and Sulla (independent seat). The developer and debug rows and the debug switches are not in the list. The scale
anchors: 1 obvious to anyone who has played a racing game, 3 plain words and clear, 5 words understood but not the
effect on the car, 7 technical terms a casual player does not own, 9 meaningless without the internals.

Summary by script: DeepSeek mean 4.64, Sulla mean 5.28; rank correlation 0.85.
Both rate 7 or higher: 14 rows. At least one rates 7 or higher: 19. Scores within one point: 36 of 47.
Both rate 3 or lower: 12. Scores three or more points apart: 5 (rows [8, 10, 13, 20, 28]).

Per menu (mean):

| Menu | Rows | DeepSeek | Sulla |
|---|---|---|---|
| Rival Steering | 5 | 7.2 | 8.2 |
| Rival Pace | 10 | 7.3 | 6.9 |
| PI Settings | 4 | 5.5 | 6.0 |
| Track Creator | 1 | 3.0 | 8.0 |
| Rival Traction | 4 | 4.2 | 5.5 |
| Controls | 3 | 4.7 | 5.0 |
| Rivals | 6 | 2.8 | 4.3 |
| Race Rules | 9 | 3.1 | 3.4 |
| Race | 4 | 1.8 | 2.5 |
| Interface | 1 | 1.0 | 2.0 |

Every row:

| # | Menu | Row | DeepSeek | Sulla | Gap | Mean |
|---|---|---|---|---|---|---|
| 01 | Race | Select Track | 1 | 1 | 0 | 1.0 |
| 02 | Race | Laps | 1 | 1 | 0 | 1.0 |
| 03 | Race | Target Grid Size | 1 | 3 | 2 | 2.0 |
| 04 | PI Settings | Grid PI Mode | 4 | 5 | 1 | 4.5 |
| 05 | PI Settings | PI Offset | 6 | 6 | 0 | 6.0 |
| 06 | PI Settings | PI Target | 5 | 6 | 1 | 5.5 |
| 07 | PI Settings | Max PI Deviation | 7 | 7 | 0 | 7.0 |
| 08 | Track Creator | V2 Track Creator | 3 | 8 | 5 | 5.5 |
| 09 | Rivals | Grid Sorting | 3 | 4 | 1 | 3.5 |
| 10 | Rivals | Car Roster | 2 | 5 | 3 | 3.5 |
| 11 | Rivals | Repeat Cars To Fill Grid | 2 | 4 | 2 | 3.0 |
| 12 | Rivals | Nearby Cars | 3 | 4 | 1 | 3.5 |
| 13 | Rivals | Auto Styling | 2 | 5 | 3 | 3.5 |
| 14 | Rivals | Menyoo Skins | 5 | 4 | 1 | 4.5 |
| 15 | Rival Pace | Corner Speed Offset (mph) | 6 | 8 | 2 | 7.0 |
| 16 | Rival Pace | Road Curvature Offset (mph) | 8 | 7 | 1 | 7.5 |
| 17 | Rival Pace | Brake Ramp Analysis | 8 | 8 | 0 | 8.0 |
| 18 | Rival Pace | Corner Speed Learning | 5 | 7 | 2 | 6.0 |
| 19 | Rival Pace | Slide Brake Cap | 7 | 7 | 0 | 7.0 |
| 20 | Rival Pace | Max Crest Lift (g) | 8 | 5 | 3 | 6.5 |
| 21 | Rival Pace | Route Radius | 8 | 7 | 1 | 7.5 |
| 22 | Rival Pace | Slid Radius Lead (s) | 9 | 8 | 1 | 8.5 |
| 23 | Rival Pace | Slope Loss (%) | 6 | 5 | 1 | 5.5 |
| 24 | Rival Pace | Overspeed Correction | 8 | 7 | 1 | 7.5 |
| 25 | Rival Traction | TCS | 2 | 3 | 1 | 2.5 |
| 26 | Rival Traction | TCS Wheelspin Limit (%) | 7 | 7 | 0 | 7.0 |
| 27 | Rival Traction | TCS Cut Softness (%) | 7 | 8 | 1 | 7.5 |
| 28 | Rival Traction | ABS | 1 | 4 | 3 | 2.5 |
| 29 | Rival Steering | Steer Damping | 6 | 7 | 1 | 6.5 |
| 30 | Rival Steering | Damper Countersteer | 7 | 8 | 1 | 7.5 |
| 31 | Rival Steering | Peak Slip Target | 8 | 9 | 1 | 8.5 |
| 32 | Rival Steering | Peak Slip Tolerance (°) | 8 | 9 | 1 | 8.5 |
| 33 | Rival Steering | Deepest Cut (%) | 7 | 8 | 1 | 7.5 |
| 34 | Race Rules | Timeout (s) | 1 | 3 | 2 | 2.0 |
| 35 | Race Rules | Racer Autofix | 2 | 3 | 1 | 2.5 |
| 36 | Race Rules | Hide DNFs | 4 | 4 | 0 | 4.0 |
| 37 | Race Rules | Rubberbanding (%) | 3 | 2 | 1 | 2.5 |
| 38 | Race Rules | Rubberband Mode | 5 | 3 | 2 | 4.0 |
| 39 | Race Rules | No Collision | 1 | 2 | 1 | 1.5 |
| 40 | Race Rules | Nitrous | 1 | 2 | 1 | 1.5 |
| 41 | Race Rules | Route Speed Points | 9 | 9 | 0 | 9.0 |
| 42 | Race Rules | AI Nitrous Power (%) | 2 | 3 | 1 | 2.5 |
| 43 | Interface | Racing Tips | 1 | 2 | 1 | 1.5 |
| 44 | Race | Show Track & Grid Rows | 4 | 5 | 1 | 4.5 |
| 45 | Controls | Hotkeys | 2 | 3 | 1 | 2.5 |
| 46 | Controls | Menu Modifier | 6 | 6 | 0 | 6.0 |
| 47 | Controls | Menu Key | 6 | 6 | 0 | 6.0 |

Rows both raters call confusing (7 or higher), highest mean first:

- Route Speed Points (Race Rules): 9 / 9
- Slid Radius Lead (s) (Rival Pace): 9 / 8
- Peak Slip Target (Rival Steering): 8 / 9
- Peak Slip Tolerance (°) (Rival Steering): 8 / 9
- Brake Ramp Analysis (Rival Pace): 8 / 8
- Road Curvature Offset (mph) (Rival Pace): 8 / 7
- Route Radius (Rival Pace): 8 / 7
- Overspeed Correction (Rival Pace): 8 / 7
- TCS Cut Softness (%) (Rival Traction): 7 / 8
- Damper Countersteer (Rival Steering): 7 / 8
- Deepest Cut (%) (Rival Steering): 7 / 8
- Max PI Deviation (PI Settings): 7 / 7
- Slide Brake Cap (Rival Pace): 7 / 7
- TCS Wheelspin Limit (%) (Rival Traction): 7 / 7

Sulla's one-line verdict on where a casual player should never have to go: the Rival Pace menu, because every row
in it is an AI-driving-internal dial described in the system's own vocabulary.

