# V2 tracks as JSON — parked possibility, nothing built, nothing scheduled

**Status:** PARKED AS A POSSIBILITY. Notes only — no code, no branch, no schedule. His
instructions, both 2026-12-02: «lets not act on it, we discuss, we plan, we write down how it
could go», then «no code today, we only discuss and note down for the future of a possible json
implementation». Nothing on this page exists as code, and nothing here is a commitment. V3 XML is
what ships (build 2211) and it was driven and confirmed unchanged on his track `Height` the same
day — the container is a size-and-tooling question, never a behaviour one.

**Decision in one line:** V1 stays XML forever; V2 saves as JSON under the **same data model and
the same version counter**; the XML reader stays, and no existing file migrates.

**Size, settled 2026-12-02 — do not chase:** he asked what else could be gained and answered
himself, «Noted, so not worth the chase.» A 20.832 km route is 244 KB as V3 XML; JSON buys 34 % and
a better encoding buys 78 %, and neither is needed at a quarter-megabyte file. If this question
comes back, answer from the sections below and do not re-measure: *Encoding levers* holds the
per-record costs, the ladder and the two negative results.

## Why bother (measured on his own track, not estimated)

| file | XML | JSON compact |
|---|---|---|
| `Height` (V3, 20 anchors, 720 nodes) | 7,993 B | **5,202 B** (−35 %) |
| `Around Grapeseed 2` (V1, 4,200 points) | 473,485 B | 183,578 B (−61 %, *not* migrated) |

The heights array costs the same either way (3,599 B as an XML text node, 3,601 B as a JSON int
array). All of the saving is per-record tag overhead, which is why the gain scales with record
count: 35 % at 21 records, 61 % at 4,200. The second benefit is not size at all: any language,
any browser, and a JSON Schema can describe the format instead of prose in a plan doc.

### A 4 km track, measured by composing real files (2026-12-02)

His objection — «I opened the latest Height xml file and I notice its not THAT verbose as xml.
Might not be even necessary to scale down to json» — is correct, and this is the measurement that
settles it. Built from the per-record costs read off his own files (an `<Anchor>` block is
199.6 B, stable to ±0.2 B across five files; a height is 5.0 B as integer centimetres; a `<Prop>`
is 262.5 B), then composed into a 4 km, 1 m-pitch route:

All sizes below are **on-disk bytes with CRLF**, measured by composing the real writer's output —
his saved files are CRLF and one extra byte per line is 6 KB on a 20 km route, so the earlier
LF-composed figures in this section were low by a few percent and are corrected here.

| 4 km track | V3 XML | JSON compact | saving |
|---|---|---|---|
| no props, 30 m anchors (133) | **47 KB** | 31 KB | 34 % |
| 100 props | 73 KB | 42 KB | 43 % |
| 500 props (heavy custom props) | 180 KB | 83 KB | 54 % |
| same route in the V1 point format, for scale | 440 KB | — | — |

In the prop-free case the whole file is two numbers: 133 anchors × 199.6 B = 26.6 KB, and 4,000
heights × 5.0 B = 20.0 KB. **The heights array, 43 % of the file, does not shrink at all in
JSON** — it is the same digits with commas instead of newlines. Everything JSON wins is tag
overhead on anchors and props.

So the conclusion this page has to state honestly: **the size argument is dead.** V3 already cut
a 4 km route from 440 KB (V1) to 47 KB, and 47 KB is smaller than one screenshot. JSON would
take it to ~31 KB, which buys nothing anyone can feel, see, or store twice. What survives of the
case for JSON is the second paragraph above — a describable format for external tools — and that
is a tooling argument, not a storage one. If a tool never gets written, the XML is fine forever.

### The ceiling case: the Nordschleife

He asked for a real-world yardstick. The official length is 20.832 km (nuerburgring.de; 154 turns,
>300 m of elevation change), 5.2× the 4 km route above, so the file grows to:

| 20.832 km route | nodes | anchors | V3 XML | JSON |
|---|---|---|---|---|
| his habit, one anchor per ~30 m | 20,832 | 694 | **243 KB** | 158 KB |
| one anchor per corner instead (~250) | 20,832 | 250 | 153 KB | 122 KB |
| 30 m anchors, hilly route (5-digit cm) | 20,832 | 694 | 264 KB | 179 KB |
| 30 m anchors + 300 props of dressing | 20,832 | 694 | 323 KB | 189 KB |
| the same route in the V1 point format | 20,832 | — | 2.24 MB | — |

The 24-hour layout (25.378 km) lands at 297 KB. Anchors, not length, set the number: doubling
anchor spacing removes ~56 KB.

Two things worth keeping: heights need FIVE digits of centimetres the moment a track sits above
99.99 m, which 5 of his 24 existing tracks already do — so a 20 km hill route pays 6 B per node,
not 5. And 243 KB is roughly the size of his existing 2 km V1 track (`LSIA Test Track`, 224 KB):
**ten times the track for the same bytes.** At this scale nobody can call either container large.

### What actually bought the reduction — his verdict, quantified

His words: «our biggest win ever was the anchor system. <500kb of file for the longest track ever
is pretty good.» The numbers back him, but the win splits in two and the split is worth keeping
straight. Measured on the one route that exists in both formats — `Around Grapeseed 2`, 4.2 km,
4,200 points, 473 KB on disk:

| the same 4.2 km route | size on disk | vs V1 |
|---|---|---|
| V1, one `<Point>` per metre | 473 KB | 1× |
| anchors only (127 at 33 m), no stored heights | 26 KB | **18× smaller** |
| V3 as shipped (anchors + stored heights) | 47 KB | 9.9× smaller |

So the anchor system alone bought 18×, and storing the terrain deliberately bought 43 % of that
back — because chord Z was the geometry of the anchor joints, not the ground. Net ~10×, and the
ceiling case still finishes under 500 KB with a third of it to spare.

## Encoding levers — where the bytes are, measured (2026-12-02)

He asked what else could be gained, especially anything that scales. Measured per-record costs on
disk: **anchor 209.2 B, height 5.00 B, prop 273.5 B**; a prop-free 20.832 km route is 58 % anchors
and 42 % heights. The ladder below composes those shapes exactly, at 694 anchors / 20,832 nodes:

| variant | 20.832 km | vs shipped |
|---|---|---|
| current V3 XML | 244 KB | — |
| one record per line, same numbers | 150 KB | −39 % |
| + heights as delta text (`-1,0,1,…`) | 94 KB | −61 % |
| + heights as delta + base64 | 75 KB | −69 % |
| + anchors as packed integers | 54 KB | −78 % |
| 300 props, current encoding | 324 KB | +33 % |
| 300 props, lean prop records | 67 KB | −73 % |

Per record: anchor **209.2 → 70.2 → 39.2 B**, height **5.00 → 2.29 → 1.33 B**, prop **273.5 →
45 B**. An anchor block spends ~14 B of markup on every 9-byte number; that is the single largest
inefficiency in the format, and it is pure syntax.

Four findings that came out of measuring rather than guessing:

- **Delta encoding the heights is a clean 3.7× on every one of his 15 tracks** (147 KB → 39 KB of
  heights across the library, 1.33 B/node). It works because the array is a raycast walk, so
  consecutive values differ by centimetres. Uniform across flat, hilly and offroad routes.
- **Adaptive sparsity is DEAD, do not propose it again.** Storing only the nodes where the chord
  is wrong by more than 5 cm keeps **93–99 %** of nodes on real roads — the ground has centimetre
  roughness everywhere, so the array is nearly incompressible by omission. The only exceptions are
  genuinely flat routes (Airport Quick 1 keeps 16 %, Horsetrack and LSIA keep 0 %).
- **Run-length only pays on flat tracks.** On Horsetrack it takes 1.3 KB → 0.2 KB, but on El Burro
  Rally it *loses* to plain delta (2.1 → 3.0 KB). Delta-varint is the robust transform; RLE is a
  per-track coin flip.
- **Props are the real scale bomb, not length.** At 273.5 B each, 300 placed objects cost more
  than the entire 20.8 km route's geometry (80 KB vs 102 KB of heights). Lean records with the
  defaults omitted (TextureVariation 0, RotX/RotY 0, IsDynamic False) go 6× smaller.

The conclusion that matters: **syntax (JSON) buys 34 %; encoding buys 78 %.** If size ever becomes
a real constraint, the answer is a better encoding inside the current XML, never a different
container. The cheapest step — one record per line, same numbers, no binary — is a writer change
with the reader accepting both shapes, and it is worth 39 % on its own.

The last row's 39.2 B per anchor assumes `DirZ` can be dropped because it is the road grade
between neighbouring anchors. **That is not verified in the code** and it is authored data, so
treat 54 KB as the floor only if that derivation is proven bit-identical; keeping DirZ moves it to
~58 KB.

## The format (V3 model, JSON container)

```json
{
  "format": "ars.track",
  "version": 3,
  "name": "Height",
  "tags": ["East Joshua Road", "SandyShores"],
  "anchors": [
    {"x": 2216.9238, "y": 3809.9553, "z": 41.2345, "dx": -0.708356, "dy": -0.705856, "dz": 0, "w": 5}
  ],
  "heights_cm": [4112, 4110, 4111],
  "trackside": {"model": "prop_mp_cone_01", "frequency": 10, "flares": false},
  "objects": [{"model": 282940568, "x": 0, "y": 0, "z": 0, "rx": 0, "ry": 0, "rz": 0,
               "dynamic": true, "texture": 0}]
}
```

- **`version` counts the DATA MODEL, not the syntax.** 1 = implicit (V1 points), 2 = anchors,
  3 = anchors + stored heights. JSON starts at 3, so the same number means the same model in
  either container, and the existing `IsExpandableVersion` law keeps working untouched.
- **`format`** is a self-check for external tools, not a gate.
- **Heights stay integer centimetres**, now a real array: its length replaces `@Count`, and
  `@Pitch` becomes derivable (it is informational anyway).
- **Booleans and numbers are native** — `IsDynamic` stops being the string "True".
- The heights array is the one place a pretty-printer would hurt: the writer stays compact, and
  only a tool prettifies.

## The three wiring points (this is the whole blast radius)

1. **`TrackRepository.Load`** (returning `XmlDocument` today) gains a dispatch by extension:
   `.json` → parse → **build the equivalent XmlDocument in memory**. Everything downstream —
   `LoadTrack`, `SpawnStartGateFlares`, `ReadFlareColor`, `ComputeTrackStartInfo` — keeps working
   with no change at all.
2. **`SaveRouteV2`** writes JSON instead of XML. The heights array, the lattice-matches-anchors
   guard and the centimetre quantisation are already there and do not move.
3. **The folder scan** lists `*.json` beside `*.xml`.

## The honest smell, written down so it is not discovered later as an accident

The adapter means JSON is translated into a DOM the rest of the code already speaks. That is a
**syntax shim, not an architecture**. The clean alternative — parse both syntaxes into one
`TrackFileModel` and have every reader take the model — is roughly ten times the work, because
four functions read XPath today, and it is not worth doing in the same breath as 0.9.1. If the
format keeps growing (more per-anchor fields, per-object data, vehicle overrides), the model
becomes the right call and this shim becomes the thing to retire.

## What does NOT change

- No migration. V2 XML (version 2 and 3) keeps loading exactly as it does today; new saves are
  JSON. Both containers are readable indefinitely.
- The heights count guard, the chord fallback, the centimetre grid and the save-time parity
  proof are untouched by the syntax.
- The V1 XML path is untouched, forever.
- `Version="2"`-era files keep logging `V2 heights: none stored (Version 2)`.

## Costs and risks

| risk | what it would look like | mitigation |
|---|---|---|
| two parsers drift | this already happened once: `TrackRepository` carried its own `!= "2"` check and refused every V3 track until build 2211 | ONE dispatch point, ONE `IsExpandableVersion`, and the adapter guarantees downstream sees a single shape |
| duplicate names | `Height.xml` and `Height.json` both listed in the menu | prefer `.json` and log the choice; save already appends a timestamp on a name clash |
| hand-editing | JSON is stricter — a stray comma or a missing quote fails the load | the loader must fail naming file and line, never skip silently |
| serializer rigidity | `DataContractJsonSerializer` dictates the emitted shape | writer is hand-rolled (compact, byte-stable); the serializer only READS |
| folder scan | the menu lists `.json` | one listing, two extensions |

**Dependency position (settled in discussion):** no third-party DLL. .NET Framework 4.8 carries
`DataContractJsonSerializer` in the GAC — a csproj reference, no file deployed — so the payload
stays `ARS.dll` + `LemonUI.SHVDN2.dll`. Newtonsoft is rejected on the grounds that `Scripts\`
already hosts three third-party DLLs and a version clash there breaks someone else's mod.

## When it would earn its keep — and when it would not

The container buys bytes and tooling, not behaviour: the same day the drive on `Height` confirmed
the V3 contents working with no felt change, which is the useful half of the result — the format's
contents are independent of how the file is spelled.

Worth picking up when one of these becomes true:

- **An external tool must read or write tracks.** A schema beats prose; today the format is
  described in a plan doc and parsed by one C# reader. This is the only argument still standing.
- **Per-anchor or per-object fields grow** enough that tag overhead dominates the file again.

Not worth doing on its own account, and no longer for size: a 4 km V3 file is 47 KB and the
heights array does not shrink in JSON at all (see the measurement above). The change carries no
new model information, the version counter already expresses the real change (3), and the adapter
below is a shim that a future `TrackFileModel` would retire — so doing it "while we are in the
area" buys a debt, not a feature.

## Implementation order, when he says go

1. Writer + adapter + folder scan, all behind the existing version law. Build.
2. **Offline round-trip before any drive**: XML V3 → JSON → read back → identical lattice,
   identical heights, identical crest and bump field. Extend `tools/v2roundtrip` or add
   `tools/trackjson`; the assertion is the one the log already prints (nodes, crest nodes,
   tightest radius, lips).
3. His save of a new track, then reload: expect `V2 heights: N stored node heights applied` with
   N equal to the node count, `Z confidence 0.00 m`, and `apex parity: MATCH`.
4. The Schema file (`docs/schema/ars-track-v3.schema.json`, JSON Schema draft-07) for external
   tools. The game never reads it; it exists so a tool author, or a future me, reads one
   authoritative description instead of this prose.

## Open questions — unanswered, and they only need answers at pickup

None of these blocks anything today; they are recorded so the decision is not re-derived from
scratch if the work is ever picked up. My recommendation stands on each.

1. **One version counter for both containers** (recommended — version 3 means the same model
   whichever syntax carries it), or a separate JSON counter?
2. **New saves only** (recommended — zero migration), or also convert the eight existing V2 XML
   files?
3. **A name present as both `.xml` and `.json`**: prefer JSON, or list both as two tracks?
