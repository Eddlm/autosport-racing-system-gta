# Track Creator V2 — in-game smoke test (run this first tomorrow)

Purpose: prove the end-to-end claim — a V2 track can be created, saved, selected
in a race, and driven by AI that cannot tell it apart from a V1 track.

Offline proofs already pass (`tools/v2roundtrip`): round-trip identity, 200-shape
differential sweep, 1000/1000 usable click sequences, uniform 0.98–1.00 m pitch.
Nothing below has been run in-game yet.

Set **Settings → Log Level = Info** first: every check below has a log line, and
`ARS.log` (next to the exe) is the evidence.

---

## 1. Create and save (5 min)
1. ARS menu → **Track Creator** → tick **V2 Track Creator** → **Start Creator**.
2. Put the start line: aim at the road ahead, press **Attack**.
3. Aim far (60–150 m) and press **Attack** a few times — the yellow preview
   should be a constant arc, never an S.
4. Come back toward the start and press **Attack** inside the green closure zone
   (within ~10 m of the start line). Expect: "V2 circuit closed".
5. **Save Track** → type a name.

> **Two refusals that are by design, not bugs:** a point-to-point (unclosed) route
> under **150 m** refuses to save — the AI's route reader needs that much interior
> road to compute direction at all. Close the circuit, or extend it. And a span
> under 2 m in a hand-edited file is rejected on load.

**Pass:** "V2 track saved: <name> (<n> anchors, <n> spans, <n> nodes derived)."
in the log, and the file appears in `Scripts/AutosportRacingSystem/Tracks`.

Open the XML and confirm:
- `<Data Version="2">` on the root
- one `<Anchor>` per anchor with `X Y Z DirX DirY DirZ Wide`
- **no `<Point>` elements** (the lattice is not stored — that is the point)

## 2. Load it (2 min)

ARS menu → pick the track → load.

**Pass:** it loads with no error notify, and the log shows
"Route generated" with a node count ≈ the route length in metres.

**Fail signs:**
- "That track uses a route format this version cannot read" → Version attr missing/wrong
- "That track's route could not be expanded: span N refused (...)" → a span broke the
  geometry (should be impossible from the creator; send me the message)
- "six nodes minimum" → expansion produced nothing

## 3. Race it with AI (5 min)

Start a race on that track with rivals, a few laps.

**Pass:**
- Your car starts ON the start line, pointing along it (not sideways or in a ditch)
- Rivals leave the grid and follow the road through the corners — no cutting,
  no stopping at a corner, no driving into scenery
- The corner HUD markers (if enabled) appear at the actual corners
- Lap counting works on a circuit; a point-to-point route finishes

**Specific things to watch** (these are where a lattice problem would show):
- **The first corner after the start line** — the seam is the only place the
  lattice reads differently from open route (a 19-node band at the closure smoke
  is the windowed-chain minimum). If the AI looks confused anywhere, it should be
  there, and only briefly.
- **A tight corner drawn with a short span** — if you drew a corner with anchors
  ~5 m apart, its nodes are ~0.25–1 m apart; the corner needs 8 nodes minimum to
  register. Tell me if a tight corner is ignored by the AI (that's the span floor
  being too permissive, and it is a one-constant fix).
- **Fast sweepers with long spans** — should be smooth; the long span carries more
  nodes, not coarser ones.

## 4. Compare against V1 (optional but useful)

Race a V1 track back to back. If the AI behaves the same, the expand-then-hand-over
design has done its job: the pipeline genuinely cannot tell them apart.

---

## What to send back

Just the answers to: did it save, did it load, did the AI drive it, and where did
it look wrong. Paste any red notify text verbatim — the notify text and the
matching `ARS.log` line are enough for me to trace it.
