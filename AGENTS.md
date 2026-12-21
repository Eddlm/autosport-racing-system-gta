# ARS — GTA V Racing Mod

Source: `D:\Projects\GTA\NewRacingSystem` · Target: C# / .NET Framework 4.8 / ScriptHookVDotNet 2

> **Canonical.** This tree is the one to work in; its HEAD is the only truth, so resolve it with `git log -1`, never from a hash stored in a doc.
>
> **Decoys.** Three loose copies with no git live on `F:` under `Archivos Seguros/Mis Archivos`: `Proyectos/ARSE/{ARSE Project,Backups,Inspiration}/NewRacingSystem`. An agent reading one quotes code that shipped months ago — verified 2026-12-13, when exactly that happened.
>
> **Archive, not decoy.** `F:/Archivos Seguros/Mis Archivos/Codigo/GTAV/NewRacingSystem` is a real clone frozen at 2026-10-17 (~700 commits behind), and `F:/Archivos Seguros/Mis Archivos/Proyectos/Repos/GitHub/autosport-racing-system-gta` is a 2021-04-03 checkout in the pre-restructure layout carrying uncommitted work (`Racer.cs`, `AssemblyInfo.cs`) that exists nowhere else — do not clean, build or delete either.

## This file is the agent's long-term memory
No memory survives between sessions; this is the durable record, so save to it aggressively. Each entry is a note — problem, constraint, anchor, stop — never a retelling. Record the **WHAT** — quirks, non-obvious decisions, invariants, override order — and the **WHY** only where it changes what a reader would do. Never the **HOW**: the code documents itself.

- **No numbers.** Documentation explains **how** and **why**; every value it would quote lives in the code. A sentence with a magnitude in it names the identifier or the method that returns it instead — `ProjectionSpeedFloorMph()`, not the mph it returns. This binds every register and concept doc in the tree. **Exceptions are identifiers, not values**: commit hashes, `file:line` anchors, build numbers, dates, node indices, and the frozen records under `docs/audit/`, `docs/working/` and `docs/reference/`, which quote code and logs and are evidence rather than documentation.
- **Two sentences per concept, maximum.**
- **Every pointer carries its filename** (`Racer.cs:391`), so it can be jumped to and machine-checked. Lines are anchors, not contracts — grep the symbol if one misses.
- **Size**: DSH truncates this file at ~65 KB and drops the tail. Pointers here, depth in a companion; a block that outgrows a few lines moves out whole.

## How this tree is sized and split
The goal: every file can be ingested whole. Size is the symptom, never the trigger — the trigger is a second question.
- **One file, one question.** The `read this when` line in a file's head *is* its definition: a branch answering two questions is the split, and kilobytes never are.
- **Depth never lives inside a register.** An entry is one line; when it outgrows that, its detail moves to a companion and the entry keeps the pointer. A ladder entry carrying its own essay is how the backlog reached 66 KB.
- **One mechanical ceiling, no second opinion.** 40 KB for anything read whole, 65 KB absolute for this file (DSH truncates it there). **Frozen records are exempt**: a log nobody ingests may weigh what it likes.
- **A split ships three things in one commit** — the index line in the parent, the child's `read this when`, and every anchor re-pointed. Miss one and the split creates the debt it was meant to pay; this tree has already carried anchors four hundred lines wrong.
- **One home per fact.** Siblings point, never duplicate. `docs/FEATURES.md` is the counterexample: a second home for facts the code owns, and it duly drifted.
- The check is `wc -c` over the registers when a session starts work on the tree: past 40 KB it is *reported*, never blocked. No cron, no hook — it is a habit, and the user carries the reminder.

## Companion memory files (NOT auto-loaded — read when the topic matches)
**Convention**: this file orients; a companion carries the depth. Each line leads with its **trigger vocabulary** — when a request, the code or the bug touches those words, open that file *before* answering.
- `AGENTS/AGENTS-DUEL.md` — **rivals, overtaking, side-by-side, cards, maneuvers, DiveBomb / DefendLane / Yield / ChillOut, nitro, time-to-apex**: the Duel model design. Status: designed, **not implemented**.
- `AGENTS/AGENTS-BACKLOG.md` — **"deferred", "later", "TODO", "open question", "did we fix X?", "already done?", open GitHub issues / triage**: every open item ranked simplest→most-complex with its state tag, the push history, and the standing notes that bind without a slug — concepts and states only, no detail.
- `AGENTS/AGENTS-SMARTTUNING.md` — **liveries, paint, colours, cosmetic mods/parts, "Smart Tuning" (menu label: Auto Styling), Menyoo appearance, brand or mod naming**: the grid auto-tuner's design, colour rules, brand evidence, open items.
- `AGENTS/AGENTS-TECHNOTES.md` — **natives, hashes, memory offsets/pointers, rendering detail, ini key lists, settings-repair internals, UI/item inventories, formulas, crashes / minidumps / "did my change crash this?" / game won't load, "why was X removed?", cross-session hindsight, grid car selection / roster, sideloaded handling**: native/settings/menu inventories and everything the size trims moved out of here — **including the Dependencies & UI block and the Debug submenu inventory**.
- `AGENTS/AGENTS-STEERING.md` — **steering controller, PID, P/I/D, pure pursuit, Stanley, aim point, lookahead, gain, feedforward, anti-windup, countersteer, opposite lock, oscillation, loop order, damping ratio, "why is it stable", yaw damper, course error, slip angle, Ackermann, steer authority, oversteer vs sliding, "how other games do it", per-frame pipeline, lane laws, speed plan, corner lifecycle**: the live chain analysed as a control loop, the external survey measured against it, **and the five system sections moved out of this file**.
- `AGENTS/AGENTS-SHVDN.md` — **SHVDN / ScriptHookVDotNet, SHVDNE / SHVDN Enhanced, install or compatibility, "the mod doesn't load", asi / API dll / version, game build, release requirements**: the asi↔API-dll matched-pair rule, the verified install matrix, `VerifyScriptBridge`'s ordering constraint, the release requirement, and the `Util\shvdn-compat\` and `Util\shvdne-lab\` labs.
- `AGENTS/AGENTS-WIP.md` — **first WIP, release, release blocker, test plan, packaging, clean install, artifact, release notes, pre-release verification**: the human acceptance and package gate, and user-facing limitations.
- `AGENTS/AGENTS-VANILLA-STEERING.md` — **vanilla / reference steering, "how does GTA steer", GTA AI bearing law, `CCarAI` / `FindMaxSteerAngle` / `CVehicleIntelligence`, `CVehControls` / `m_fSteerInput`, `SET_VEHICLE_STEER_BIAS`, driving-style flags, leaked source, "the real GTA V code does X", Franklin's special ability, per-character skills/stats, player-only assists, "does the player get more grip or damping"**: what the leaked engine + script trees do, and that their native hashes are **not** the ones to use.
- `AGENTS/AGENTS-FLAGS.md` — **vehicle flags, handling.meta flags, `strModelFlags` / `strHandlingFlags` / `strAdvancedFlags` / `strDamageFlags` / `strFlags`, `MF_` / `HF_` / `CF_` / `DF_` / `SF_` / `FLAG_` prefixes, `CAdvancedData` / `CCarHandlingData`, "what does this flag actually do", a car that behaves unlike its handling values**: every flag set the engine has, with a consumer site for each, the parse path out of `handling.meta`, the fleet's own flag profile, and the list of things ARS is blind to. Extracted from the leaked tree — a community flag list is not the authority here.
- `AGENTS/AGENTS-PERSONALITY.md` — **personality, character, archetypes, per-racer behaviour, "that car drives like it knows what it's doing", timid / reckless, aggression as identity, lane-change rate, apex commitment, braking anticipation, confidence, pressure, frustration, rivalry, giving the field intent**: the per-racer personality spec — the three constants and two variables, the elements ranked simplest-first with their cost, the archetype table, and the four rules that keep it legible. Status: **designed, not built**.
- `AGENTS/AGENTS-TEAMS.md` — **teammate, Agent Teams, Lead, shared task / task board, write scope, claim / complete, arbitration, dispatch, "discuss or plan a system", parallel writers, subagent vs teammate**: how delegation is routed here, and the write / claim / verify discipline a teammate must keep on this repo.

## Coding style
- Keep consecutive `&&` / `||` conditions on one line; do not break them across lines.
- Use `ARS.IsBetween` (`AutosportRacingSystem.cs:601`) for inclusive range checks.
- **Method names must be honest** — extra filtering/computing → refactor.
- **Do not use scripts to edit code files** — direct file tools only (scripts OK for XML/meta).
- **C# 7.3 ceiling** (no `LangVersion` override): no switch expressions, records, init-only properties, top-level statements or `??=`.
- **Comments: concept titles per step** (his rule, 2026-12-17). A `/* Concept title */` comment opens each computation step — a title for the block under it, never a restatement of the next line; `//` is left for inline side notes. `ApplyRivalWalls` in `src/Racer.cs` is the exemplar. The older "comments are a failure signal" rule is superseded for code written from this date; the only inline comments that earn their place remain an engine or leaked-source citation, a deliberate asymmetry or floor a reader would otherwise "fix", and a unit or sentinel that the name cannot carry. **Never restate the next line.**
- **Prefer the existing standard helper when it states the intent better** — `PeakSlipTargetAtThrottle` collapsed four locals, a manual ratio and a clamp into one ascending `Remap`, removing both the speed-normalisation scaffolding and the descending-bounds hazard. The earlier hand-built form survives only as the git history before it.
- **Compute once, publish, consume under an explicit staleness budget** — a car reads the value another car or subsystem published rather than re-deriving it from that car's raw pose, and a consumer that cannot tolerate the published freshness states its own deadline instead of assuming. The route-frame hit test is the shape (`DataStructures.cs:200`); where the codebase still violates this is audited in `docs/working/PLAN-RATE-PRECISION.md`.
- **FiveM reference tree hazard** (`S:\FiveM\server-data\resources\`): `[gameplay]\chat\` hides a huge `node_modules`, so any `-Recurse` walk from `resources\` times out. Target `[eddlm]\[ars-fivem]` directly.

## Workflow
- **Docs drift; the code wins** — check a claim against the source before relying on it, and fix the line you are touching rather than reconciling a file wholesale.
- **A plausible detail is the hallucination to fear, so check the specific as it is written, not in an audit afterwards.** The standing failure is a real-world factor — a cold tyre, a fuel load, tyre wear — written into a reason this engine does not model; it reads true, nothing contradicts it, and a later audit only finds it if the file is small enough to re-read whole. The pressure that produces it is wanting an *example* to make a sentence vivid, so an example may only be an instance that was verified: otherwise leave it out. **Grep before the sentence exists** whenever it names a factor the system cannot see, a mechanism, or a number recalled rather than read.
- **Scrutinize, never rubber-stamp.** When an instruction conflicts with physics, a known invariant or the code's behavior, say so *before* implementing; the user's standing rule is "call me out on these, never be a yes-man".
- **Ask when an instruction is open to interpretation** (thresholds, which rule it replaces, kept-vs-dropped) — a wrong guess costs a build cycle. **Ask in prose**; the multiple-choice ask tool is only for a decision that blocks progress, never for a design discussion.
- **Never fail silently.** A path not found, a drive unreachable, a search returning nothing — stop and tell the user immediately so they can help or redirect. Continuing blind wastes both people's time.
- **No 1.0 is scheduled** — ongoing updates, not a feature freeze; don't reflexively talk the user out of features, but keep changes modest.
- **Commit early, in coherent batches, without being asked — a commit is the only thing that survives the session.** That is the standing instruction, for code and docs alike: do not hoard work waiting for a milestone or a prompt.
- **A code change commits after a compile, and may commit before its drive if the body says so.** The verification state belongs in the message — compile-verified only, not yet driven — and the outstanding drive is tracked in `docs/working/TEST-PLAN.md`; the human is still the verification gatekeeper and a successful compile is not "verified".
- **Documentation-only changes** may be committed without in-game verification if the build passes.
- **Act → the user tests → THEN document a result.** A plan, a decision or an audit is not a result and commits freely; never write a claim up as though it had been driven.
- **Stage files explicitly — never `git add -A`.** `Dist` mirrors the live install for tracks and the roster, so a blanket add sweeps session data into unrelated commits.
- **Commit per step** and grep for a key name after repointing it instead of trusting remembered call sites (a "fixed all four readers" claim was once wrong — two were missed).
- **A rename or a symbol sweep greps case-insensitively and in three forms** — field, property, parameter — and rebuilds after every batch rather than at the end. A pass here missed three lowercase `targetLane` parameters because the grep was case-sensitive, and only the compile caught the half-rename the missed sites left (`bc2f532`).
- **Commit bodies carry no attribution of any kind** — not the driver, the author, an agent or teammate, or a third party: state what changed and why, never who found, reported, verified or asked for it. A **bibliography entry, a licence notice and a triage `@handle` are not attribution**, and evidence status ("driver-verified") is provenance of confidence, not credit. Nothing is pushed before its batch is **resolved** — driver-verified or explicitly killed — and the run of commits since the last push is the advancement gauge, read as commits per push; rewrite an unpushed message to fix what landed wrong rather than correcting it later.
- **Cutting large dead regions** (`6bce252`, −590 lines): exact-match edits are fail-safe, so drive `old_string` from a `line=length` map rather than counting blank runs by eye, and read each span first — a live method sat between two dead ones.
- **Surface the open items — session start, session end, and every push**: name what is ready for a decision (the top of `AGENTS/AGENTS-BACKLOG.md`'s ladder) instead of only filing it. Standing request from the user, who does not want to go looking for them.

## Agents: subagents and teammates
**Simple work is a `subagent`; planning a system is a teammate.** A `subagent` always runs and takes one self-contained deliverable — fetching, extraction, or a slice I do not want in context. A `spawn_teammate` teammate is durable, addressable and shares this filesystem, exists only when the user asks for one, and earns the round trip for **discussing and planning a system** (propose → argue → settle → apply) or for parallel writers on disjoint scopes; its task board, write scopes and arbitration are in `AGENTS/AGENTS-TEAMS.md`.
**The Council reviews work already done** — a commit range or the uncommitted work — as **two `subagent` calls on two different models**, and is **never dispatched automatically**; findings are summarized without applying changes. `spawn_teammate` takes no model route, so model diversity is always two `subagent` calls. Roles, pinned models and dispatch rules: the global `~\.dsh\AGENTS.md`.

## Build & deploy
- **The project auto-copies on build** (`PostBuildEvent` + `CopyArsDll`): Debug and Release both fire it, so *whichever builds last wins* — run Release last.
- **Build:** `& "C:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe" NewRacingSystem.csproj /v:minimal /nologo /p:Configuration=Release`.
- **A rebuild does NOT need a game restart: the SHVDN reload binding reloads the scripts live**, even though the in-game console is unavailable — so a test cycle is build → reload → drive. On this install the reload key is `Insert` alone, because that ini reads a combo binding as its first token only, so a `ShiftKey + Insert` value would reload on every sprint. The mechanism is in `AGENTS/AGENTS-SHVDN.md`.
**Moved to `AGENTS/AGENTS-TECHNOTES.md`** → "Build & deploy — toolchain, output, rollback": the dotnet form (never actually recorded anywhere — see the note there), the game output path and `ARS.dll`, the log truncation, the lag rule, the branch and rollback points, the dev build number.

## Dependencies and UI

**Moved whole to `AGENTS/AGENTS-TECHNOTES.md`** — the declared ini shape, the menu invariants, the ship mirror and the LemonUI/API-dll staging rules are there.

## SHVDN build compatibility (release-critical)
- **SHVDN build compatibility** — the asi and the API dll are a matched build pair with no version check, and `VerifyScriptBridge()` must run before any native call; the install matrix, the SHVDNE alternative and the live-install ini quirk are in `AGENTS/AGENTS-SHVDN.md`.

## Code map
Full per-file detail: `AGENTS/AGENTS-TECHNOTES.md` → "Code map".
- `AutosportRacingSystem.cs` — race flow, track/corner generation, grid, leaderboard, helpers, static AI math. `class ARS` is **partial**.
- `AutosportRacingSystem.TrackCreator.cs` / `.TrackFile.cs` — the partial-class splits: in-game creator; track XML writer.
- `Racer.cs` — per-car intelligence: steering/speed pipeline, pressure, maneuvers, TCS, stuck recovery.
- `DataStructures.cs` — `RacerBrain`, `Rival`, `TrackPoint`/`Corner`, `VehicleControl`/`State`, `HandlingData`, `Maneuver`.
- `VehicleMemory.cs` — the single memory layer.
- `SmartTuner.cs` — the auto-tuner.
- `SettingsRepair.cs` / `MenuSettings.cs` — the declared ini shape and its store.
- `TrackLoader.cs` / `TrackRepository.cs` / `TrackVisuals.cs` / `GridBuilder.cs` / `VehicleCatalog.cs` / `VehicleSelector.cs` — track, grid and roster helpers.
- `MenyooAppearance.cs` / `UpdateChecker.cs` / `FreeCamController.cs` / `Tips.cs` — the focused helpers.

## Track, lane, speed and corner systems

**Moved whole to `AGENTS/AGENTS-STEERING.md`** — read it before touching the per-frame pipeline, the lane laws, the steering authority chain, the speed plan or the corner lifecycle. What the code owns is there; what stays here is the order and the gotchas. **The intent behind those systems — the goal each one serves, the idea and the rejected shapes, with no line numbers — is `docs/DESIGN.md`**, which is the file to read first when the shape of a system is in question and the code is only the current instance of it.

- **Pipeline order** (`Racer.cs`): track position, then target speed, then steering, then the pedal reason caps and the pedals, then the recovery, then the **steer limits**, then the slew — the limiter closes the steering last on purpose so no writer above it escapes. `SteerLimitedSpeed` inside `ComputeTargetSpeed` therefore sees the previous core tick's post-slew steer; the overspeed arm gate inside `UpdateThrottleReasonCaps` sees instead the command `ComputeSteering` has just written — this tick's, pre-limiter and pre-slew.
- **Track convention**: node counts are treated as metres, circuit lookaheads use modulo and point-to-point clamps, and the test circuit measures about 1 m per node.

## Grid car selection (pace-matched)
- **Grid car selection** — selection is a ranking rather than a window, and the load path's threading contract (natives on the main thread only) is load-bearing; the pace score, roster and Force-Fill detail are in `AGENTS/AGENTS-TECHNOTES.md`.

## Sideloaded fleet handling
- **Sideloaded fleet handling** — ARS reads the live `CHandlingData` from memory, never the `Sideload\` resource files; the file of record and its flag-parsing path are in `AGENTS/AGENTS-TECHNOTES.md` and `AGENTS/AGENTS-FLAGS.md`.

## Per-racer state
**Moved to the companions**: the shipped cards, rivals and nitro are in `AGENTS/AGENTS-DUEL.md` → "Live per-racer state"; stability and the throttle cut in `AGENTS/AGENTS-STEERING.md` → "Stability"; the player-vs-AI engine divergence in `AGENTS/AGENTS-VANILLA-STEERING.md`. The rule of thumb stays.
- **Rule of thumb: the player and the AI follow the same rules.** When adding a mechanic, default to one code path for both; diverge only when the game engine forces it (e.g. the player's special ability, the AI's free ABS).

**Duel model (designed via Council, not implemented) — full design in `AGENTS/AGENTS-DUEL.md`.** Physics-aware card play on one shared time-to-apex primitive taken from each car's own live plan; **anything about rivals, overtaking or card play starts in `AGENTS/AGENTS-DUEL.md`.**

## Debug (LemonUI Debug submenu)

**Moved whole to `AGENTS/AGENTS-TECHNOTES.md`** — the toggle keys, what each visual owns and where the lane lines are drawn are there. The rules that hold: retiring a toggle retires its key, new toggles append, and the lane lines are drawn from `AutosportRacingSystem.cs` off the debug-focus racer, never the player.

## Leaderboard (frozen results board)
**Moved to `AGENTS/AGENTS-TECHNOTES.md`** → "Leaderboard — drawing and data detail": the freeze-on-crossing mechanism, the player's row and the finish block, plus the PI and best-lap columns.

## Durable gotchas — do not "fix" these
Full explanations: `AGENTS/AGENTS-STEERING.md` → "Durable gotchas — steering and pipeline"; `AGENTS/AGENTS-TECHNOTES.md` → "Durable gotchas — code, helpers, rendering, settings". One hazard per line.
- Pursuit steer saturates at the clamp — there is no separate "recovery law".
- A descending-output `Remap` with `clamp` is a **silent constant**: `Clamp(r, out_min, out_max)` with `out_min > out_max` pins every input to `out_min`, so the map reads like a schedule and behaves like a switch — give the bounds descending on the *input* side instead. NaN compares below everything.
- NaN discipline: `Clamp(NaN)` returns the min bound = full lock; never seed a getter with a sentinel.
- An early-continue guard is the accept filter negated — De Morgan turns its NaN case into a pass; keep the positive accept form.
- A null-check on a freshly `new`-ed object is dead code.
- Synchronous setup pauses `OnTick` and can blank per-frame debug visuals.
- `Handling.Downforce` reads `0x0014` — the code is right; don't restore the curve-fit.
- Oversteer ≠ sliding; a reference's blindness is a property of the reference, not of steering.
- The aim-error PID law was driven and ABANDONED — do not resurrect it blind.
- Offroad gravity needs its baseline reset before the multiply, or it stacks across races.
- Speed asymmetry is intentional; `SteerLimitedSpeed` is live and reads the post-slew applied steer, one core tick behind the limiter.
- `Options` enum values are positional — never persist or exchange one as an int.
- `World.DrawMarker` has a silent per-frame budget — long geometry belongs in `DRAW_LINE`.
- Prop `RightVector` and streaming ptfx — offset from the source direction; queue the entity.
- No old limiter reads the static TRlat; every limiter function has a caller.
- A POSITIVE steer command steers LEFT — a rename is a side swap, not a symbol swap.
- **Steer damping is real on the loose cars, dead on the others.** The dial closes a loop resonance (visible by raising oscillation as you lower `SteerDamping` on the Comet/Comet2 through a 130 mph swerve). **The speed axis is REMOVED (driver):** the gain used to be defined at a reference speed and fall as that speed over the car's above it; at a full dial the cars damped cleanly at every speed, so the schedule and its menu item went — the gain is the dial over the grip divisor and nothing else, and a stored `SteerDampingSpeed` is dropped by the repair pass as an undeclared key. The grip divisor in `SteerDampingFor` is `max(BaseMechanicalGrip, 1)` as a denominator, so the term is **weaker on high-grip cars** and equal to the dial on cars with `grip ≤ 1` — never amplified. **Settled by driving**: the hardest car sits at the top of the dial, and the ceiling at the tyre's peak.
- **The tyre's slip axis has three crossings — `sfTractionPeakAngle` the traction peak, 2.0 the engine's own skid test, `sfTractionMinAngle` where the curve goes flat — and the guard's allowance is THREE rows over that axis: `Peak Slip Target` (`SteerCeilingFactor`, `Rival Steering`, the ladder `SettingsRepair.OptionsFor` publishes, ships **at its default**), `Peak Slip Target (Full Throttle)` (`PeakSlipTargetFullThrottle`, same ladder, the target the first blends to under power) and `Peak Slip Tolerance (°)` (`PeakSlipToleranceDeg`, half-degree steps up its ladder, ships **at its default**).** The target is the share of the peak the limiter allows before it cuts, **read on the outer front wheel** - the loaded one, which Ackermann steers to a fixed share of the command, so it is the wheel that lands on its peak while the inner runs past by design: 1.00 aims at the peak, below it the car never reaches its grip, above it the tyre slides, 2.00 barely cuts. The tolerance is extra slip allowed on top, in absolute degrees, added after the slow-corner allowance: 0 cuts at the target, 2 lets the tyre run two degrees past it, the top of the ladder is past the `sfTractionMinAngle` flat point and is the de-facto off. Being absolute it weighs more the smaller the peak is — 4 degrees against a 2.7 degree peak is 148 % of it, so at speed the tolerance dominates the target. Both feed one denominator, `capShare = target x allowance + tolerance / peak(v)` (`AllowedSlipShare`, `Racer.cs`), which the wheel cut and the slip readout read; at the shipped `PeakSlipToleranceDeg` it is algebraically the old `Peak Slip Share x allowance`, so splitting the row changed no behaviour. The speed-derived law that used to read this number was deleted at build 2463. **Under power the aim moves again, by driver setting:** the effective target blends from the standard row to the full-throttle row across the pedal's middle band (`PeakSlipTargetAtThrottle`, `Racer.cs`), because an exit at peak slip spends the front tyre on angle it does not need and starves the acceleration; the wheel cut and the slip readout both read that effective target. The earlier hidden trim, which kept the readout on the base allowance, was deleted at build 2466; the projection's room now drives the lane throttle floor instead - `UpdateExitRoom` publishes the room as a share from the outer edge to the inside, and the floor keeps the throttle at least at that share, clamped to every throttle cap (`Rival Pace > Gs Lane Throttle Floor`, a real toggle since 1398, ships on).
- **The ceiling applied is `chasingClamp` alone** - the only state in the limiter. It closes exponentially in the gap (`gap x SlipClosePerSecond`, capped at SlipCloseMaxDegPerSec, no snap) and opens linearly at SlipOpenDegPerSec, so the drop is decisive and the release takes half a second at most. The old speed-derived model law was deleted at build 2463 after contributing nothing for its whole parked life; `Peak Slip Share` scales the live limiter instead. Depth: `docs/steering-and-pedals.md`.

## Open items and session artifacts

The list — every open item's slug with its state tag, the tag convention and the push history — is in `AGENTS/AGENTS-BACKLOG.md` → "The decision-ready top", kept there because the list was most of this file's bytes and the ladder there already indexes every slug. Name what a session start owes from the ladder's top; read the moved section for the tags.

- **Session artifacts**: `docs/DESIGN.md` (what each system is *for* — the goal, the idea and the rejected shapes, deliberately without line numbers; it began on the steering side and now spans the control chain), `docs/working/AUDIT-COMPUTE-ONCE.md` (the code-disagrees pile — fix it in the code, never annotate it), `docs/working/PLAN-RATE-PRECISION.md` (rate and precision stages, the deferred perception manager, the route-frame ranking migration), `docs/working/TEST-PLAN.md` (the outstanding drives), `docs/FEATURES.md` (the player-facing tour — what the build offers and what it feels like, sold rather than specified; every claim in it is answerable to the code, which wins wherever the two disagree); the flags reference's four unactioned items are in `AGENTS/AGENTS-FLAGS.md` and the corrections rule in `AGENTS/AGENTS-TECHNOTES.md`. **The whole set is indexed by `docs/README.md`** — the five live documents, the records folders and the rule that a number belongs to the code; the two audit reports of the 2026-11-09 session sit in `docs/audit/` with that folder's own index.

## Cross-session hindsight notes
- **Cross-session hindsight** — the culture leak, the crest behind-guard and the brake learner's threshold are in `AGENTS/AGENTS-TECHNOTES.md`.
