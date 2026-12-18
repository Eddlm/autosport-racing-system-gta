# Crest ceiling unification — D1 pass

Status: **IMPLEMENTED at build 2454 (`d95d5769b80013e5`), compile-only until driven. Pre-hook reviewed (verdict sound; two plan-text minors adopted). Post-hook reviewed (verdict sound). Lead re-read done twice (landed diff; final diff).** Written 2026-12-18 against `src/AutosportRacingSystem.cs` (4637 lines), `src/Racer.cs` (6125 lines), `src/TrackLoader.cs` (1981 lines) at commit `67b0a8b` (build 2453). Previous cycles: C1/C2 plans. Owner's order stands (one task per full cycle; behaviour 1:1 or very close; I decide alone and note decisions).

## Scope and non-goals

One task: the four copies of the crest ceiling formula `sqrt(MaxCrestLift · gravity · radius)` become one helper. The two crest *scans* stay two scans.

- **The four copies (all verified in source this turn):**
  1. `CornerCrestCeiling` — `AutosportRacingSystem.cs:3365`: `sqrt(MaxCrestLift * r.Handling.Gravity * worst)`, behind the `CrestGate` gate and the `worst <= 0` guard (`:3362-3364`).
  2. `ApplyMarkCrest` — `Racer.cs:3246`: `sqrt(ARS.MaxCrestLift * Handling.Gravity * mark.CrestDipRadius)`, behind CrestGate / radius>0 / blend>0 gates (`:3245`).
  3. Route-crest log — `Racer.cs:5419`: same expression for the log line.
  4. Speedpoint-term log — `Racer.cs:5482`: same expression for the log line.
- **Decision (mine): the helper is `public static float CrestCeilingFor(float crestRadius, float gravity)` in `AutosportRacingSystem.cs`, beside `CornerCrestCeiling`** — `MaxCrestLift` is already an ARS static there (settings-backed, `AutosportRacingSystem.cs:219`; menu write `:1093-1097`, load `:3921`). It returns `(float)Math.Sqrt(MaxCrestLift * gravity * crestRadius)` — the exact expression, operand order preserved (`MaxCrestLift * gravity * radius`), so floating-point results are bit-identical. All four sites call it; gates and guards stay at the callers (the helper is a pure formula, no policy).
- **Non-goals (recorded decisions, not oversights):**
  - **The corner scan stays.** `CornerWorstCrestRadius` (`AutosportRacingSystem.cs:3340-3358`) is a lazy ±30-node window scan over per-node `TrackPoint.CrestDipRadius`, gated on `SweepCurveRadius <= 500` per node, cached on the corner (`WorstCrestRadiusM`, lazy -1 sentinel). P2p wraps too (offset modulo — on a point-to-point track the window folds past the ends; that is existing behaviour, untouched).
  - **The mark scan stays.** Marks carry the linked crest region's radius (`LinkCrestsToMarks`, tightest region radius chosen as nearest mark — build-time, over the `CrestRegions` list built by `TrackLoader.BuildVerticalFeatures`/`AddCrestRegion`, `TrackLoader.cs:1347-1439`). Different source list, different selection (nearest-mark linking vs apex-centred window), different lifetime (eager at build vs lazy per corner). Unifying the two scans would change values — that is a behaviour change, not a refactor, and belongs (if ever) in its own drive-backed semantic cycle. The C2 pre-hook already classified sibling scans this way.
  - **`AddCrestRegion`/`AddDipPeak` run walks** (`TrackLoader.cs:1404-1458`) — run-length collectors with peak/length side outputs; not tightest-value scans of the same shape. Untouched.

## The change

1. **Add `CrestCeilingFor`** in `AutosportRacingSystem.cs` immediately above `CornerCrestCeiling` (`:3360`), with a `/* Crest ceiling: ... */` concept comment naming the law (the speed at which the crest unloads the car by `MaxCrestLift` g's).
2. **`CornerCrestCeiling`** (`:3365`) returns `CrestCeilingFor(worst, r.Handling.Gravity)` — gates unchanged.
3. **`ApplyMarkCrest`** (`Racer.cs:3246`) computes `float ceiling = ARS.CrestCeilingFor(mark.CrestDipRadius, Handling.Gravity);` — gates unchanged.
4. **Both log sites** (`Racer.cs:5419`, `:5482`) call the helper with the same arguments (`bind.CrestDipRadius` / `mark.CrestDipRadius`, `Handling.Gravity`).

## Equivalence

Pure extraction: identical expression, identical operand order, identical inputs at every site. `MaxCrestLift` resolves to the same static in all four bodies today (`ARS.MaxCrestLift` from Racer, `MaxCrestLift` inside ARS). No gate moves, no seed changes, no scan changes. **Behaviour 1:1 by construction** — the only thing that can differ is a typo, which the build + grep proof covers.

## Acceptance

- Build green, triple-hash deployed, quote the green build.
- Value proof without a drive: the crest logs carry the ceiling — `route crest … ceiling … mph` (`Racer.cs:5421`) and `speedpoint term … ceiling … mph` (`:5484`) must read identically; the corner crest cap is silent (no log) — its proof is the formula identity.
- Grep proof: zero hits for `Math.Sqrt(ARS.MaxCrestLift` in `src/` (no Racer-side copy survives); exactly one hit for `Math.Sqrt(MaxCrestLift`, inside `CrestCeilingFor`'s definition; `CrestCeilingFor` = 4 callers + 1 definition.
- Compile-only until driven (standing label); a drive is the regression check.

## Review record

- Pre-hook (glm-5.3-flash/ollama-cloud, deleg_089f3eb3, verdict **sound**): every claim verified against source at HEAD 67b0a8b. All 14 `MaxCrestLift` hits classified (definition `:219`, menu `:1093-1099`, load/migrate `:3921-3929`, the four formula sites, comment, ladder spec) — no fifth copy; the lookalike `CornerPoint.Speed = sqrt(9.81f * DetectedRadius)` (`DataStructures.cs:402`) is fixed-9.81 bookkeeping, correctly excluded. All types float, left-associative grouping identical at all four sites; gates verified per site. Scan exclusion confirmed with both node sets stated (corner ±30 wrap window gated Sweep≤500 vs whole-lattice positive runs linked by nearest-mark distance) — no value-identical sharing exists. Two plan-text minors adopted above (acceptance grep re-worded; `MaxCrestLift` definition cite `:219` not `:231`). Lead verified all four sites + gates in source this turn. Rejected: none.
- Post-hook (glm-5.3-flash/ollama-cloud, deleg_ab25ef07, verdict **sound**): pure extraction confirmed bit-identical at all four sites (float operands, left-associative order preserved, gates untouched); scans and `CornerPoint.Speed` byte-identical by git; no fifth copy. One minor adopted: VERIFY-NOW header re-pinned to 2454 with a BU section in the same pass (the ledger was stale at review time). Only delta: four static calls where inline expressions stood.
- Lead re-read: done on the landed diff, on the grep proof (zero `Math.Sqrt(ARS.MaxCrestLift`, one `Math.Sqrt(MaxCrestLift`, 4 callers + 1 definition), and on the final commit diff — identical values everywhere.

## Open questions for the reviewer

1. Any fifth copy of the ceiling expression I have not named (grep `MaxCrestLift` across `src/` and classify every hit: definition, settings, formula, other)?
2. Helper home and signature: `CrestCeilingFor(radius, gravity)` in ARS vs a Racer-side instance method — and is taking gravity as a parameter (rather than reading a racer) the right shape given site 1 takes `r.Handling.Gravity`?
3. Is excluding the two scans right, or is there a value-identical way to share their underpinnings (e.g. both ultimately minimize `TrackPoint.CrestDipRadius` over a node set) that stays 1:1? Name the exact node sets and selection rules if you claim one exists.
4. `MaxCrestLift` mutability: the setting can change at runtime (menu) — does any site rely on reading it fresh per call? (All four do today; the helper preserves that — confirm no caching sneaks in.)
