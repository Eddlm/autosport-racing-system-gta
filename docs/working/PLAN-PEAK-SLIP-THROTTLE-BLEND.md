# Peak Slip Target eases up as the pedal comes off

Status: **CLOSED 2026-12-17. The blend (2439) and the fixed band (2441) were both driven and then removed at build 2442 (`1dc0abf98cbc463f`) by the owner's ruling; the peak slip target is the static menu setting again and nothing is left behind a switch.** Written against `src/Racer.cs` at HEAD `4a11905`
plus the uncommitted throttle-confidence work; the tree also carries the owner's own uncommitted edits, which
this change left alone.

## Outcome (build 2442)

His ruling: «Lets revert back the hardcoding, I'll keep 0.5. Disable the blend, so we are as before.» Both laws are
deleted; `AllowedSlipShare` is the pre-2439 function again. The record of what was tried and how it drove stays in this
file. At the time of the ruling the saved row read 0.60; he keeps 0.50.

## Owner's spec (his words, 2026-12-17)

«Take that effect, and additionally, blend it from (whatever value it's defined) at full throttle, into actual
1.0 if throttle is 0.0. So I can set mine to something that keeps low steering at full throttle and closes it
in when it really needs the grip.»

«The setting I define is how much the tire can ask using steering, from peak slip. I have a setting.»

«Read the smoothed throttle … do the blend right before the setting is read or applied, so the adjusted
setting is truth.» On the listed consequences: «don't worry».

The numeric clause rules: the target is his setting at full pedal and 1.0 at zero pedal. He saw the table of
effective shares and accepted it, so «closes it in» is read as the value closing in on the peak, not as a
tightening.

## Why

The peak slip target was one static share at every pedal position. Under power the front tyre spends grip on
steering angle it does not need, and off the pedal that grip is free for steering. One number cannot serve
both, so the target becomes a line with two fixed ends: the owner's setting at full pedal, the peak setting
(1.0) off the pedal. He can then lower the setting to keep steering small under power, and the car still gets
the peak setting when it lifts. The 1.0 applies to the setting term only: the slow-corner allowance still
multiplies it (up to double at 5 mph) and the tolerance in degrees still adds after it, so off the pedal at low
speed the allowance is above the tyre's peak.

## Experiment: a fixed pedal band (build 2441)

Owner's verdict on 2439: «Tested and works as I expected, more steer when off throttle». His next word:
«Lets hardcode this temporarily, map combine throttle and brake. full brake = 0.6. full throttle = 0.4. Bypass the
settings and blend, this is an experiment. I think that band is the perfect balance.»

Law: target = band middle + band half × (applied brake − applied throttle), clamped to the band, from the
smoothed pedals the wheels get. Full throttle 0.40, full brake 0.60, neither pedal 0.50 (the straight line is my
reading of «map»). `PeakSlipTargetBandExperiment` is the gate; false returns the 2439 law below untouched. The
slow-corner allowance and the tolerance still apply. The menu row is not read while the experiment runs. A pedal
that is not a number reads as full throttle, the low end.

**Experiment review (Sulla).** No blocker, no code fix. Re-checked in source: the flip-back is verbatim; no learner or gate reads the share (the steering log's slip value and the readout do, so logs from the 0.90 builds do not compare); a pedal that is not a number reads as the low end. Her notes: the grid hold is the handbrake flag, so a parked car sits at 0.50; stuck recovery never reaches the band. Open by design: the Peak Slip Target row still saves a value it does not control while the experiment runs.

## Law (the 2439 blend, parked while the experiment runs)

effective target = setting + (1 − setting) × (1 − applied throttle)

- Linear in the smoothed pedal the wheels get (`AppliedThrottle`, `Racer.cs:218`).
- Full pedal: exactly the setting, which is the behaviour before this change.
- Zero pedal (braking included): exactly 1.0.
- A setting above 1.0 is pulled down to 1.0 off the pedal. That is the literal rule and it tightens that range
  when lifting; the owner said «don't worry», and the range is not the one the feature is for.
- Unchanged: the 0.05 floor on the setting, the slow-corner allowance and the tolerance.

## What landed (one site, `Racer.cs:1926-1943`)

`AllowedSlipShare` is the only reader of `ARS.PeakSlipTarget` in the racer and the only home of the allowance.
The blend replaces that read with a per-tick adjusted setting, so the measured-slip limiter
(`MeasureSlipFromMemory`), the theory guard (`MeasureSlipFromTheory`) and the two parked readers
(`ResolveSteerCeiling`, `AllowedSlipTrim`) all take the adjusted value as the setting. The stored setting is
never written.

```csharp
        const float PeakSlipTargetOffThrottle = 1f;

        /* The setting eases toward 1 as the pedal comes off */
        float PeakSlipTargetAtThrottle()
        {
            // A pedal that is not a number reads as full pedal: the clamp's lower bound comes first.
            float offThrottle = ARS.Clamp(1f - AppliedThrottle, 0f, 1f);
            float setting = Math.Max(0.05f, ARS.PeakSlipTarget);
            float roomToPeak = PeakSlipTargetOffThrottle - setting;
            return setting + roomToPeak * offThrottle;
        }
```

and the allowance's last line reads `PeakSlipTargetAtThrottle() * SlowCornerSlipShare(fwdSpeed) + toleranceShare`.

Timing, verified: `ConvertSpeedToPedals` advances the smoothed pedal and runs before `ApplySteerLimits`
measures the slip in the same tick, and the pedal written to the car is `AppliedThrottle`
(`VehicleMemory.SetThrottle`), so the blend reads exactly the pedal the wheels hold.

NaN form: `ARS.Clamp` compares, so a NaN pedal lands on the lower bound, which is full pedal and the plain
setting. A NaN setting poisons the allowance exactly as before this change.

## Non-goals

- No new menu row, setting, ladder step or ini key; the default stays 0.90.
- No change to the confidence field, the reason caps, the countersteer allowance (it raises the limit outside
  the clamp) or the projection guard.
- The player's car is outside this path: the limiter sits in the `!ControlledByPlayer` block.

## Accepted consequences (owner: «don't worry»)

- Braking counts as zero pedal, so on entry under braking the cut starts later. At the shipped 0.9 the base
  term grows by 1.0 / 0.9 − 1, about 11 %; the tolerance addend does not move.
- Coupling with throttle confidence: confidence adds pedal after the ask is formed and can take the pedal to
  full, so the allowance tightens as confidence climbs. The two laws may hunt against each other in a long
  part-throttle corner; the drive judges it (TEST-PLAN, section 4).
- The slip readout is relative to the allowance, so its 1.0 is a larger slip angle off the pedal.
- A freshly spawned car's smoothed pedal starts at zero and is not reset at launch, so its allowance starts at
  the peak setting and eases down as the pedal ramps.
- Stuck recovery writes a reverse throttle the wheels never get; the allowance there follows the smoothed
  pedal while steering is zeroed anyway.

## Docs synced in the landing pass

`docs/steering-and-pedals.md` (capShare row, the Peak Slip Target paragraph, the formula, the parked-band
sentences), `docs/DESIGN.md` (the steering-level paragraph), `docs/working/CHANGES-0.9.1.0.md`, root
`AGENTS.md` (the capShare bullet), `AGENTS/AGENTS-TECHNOTES.md` (the row description),
`docs/working/VERIFY-NOW.md` (header, section BM, row B8 annotated), `docs/working/TEST-PLAN.md` (new section),
and the ars skill's `references/measured-slip-steering.md`. `references/measured-slip-steering-readout.md`
and `AGENTS/AGENTS-BACKLOG.md` describe the parked state and its history and were left alone.

## Review record

**Pre-hook (read-only, `deleg_4712831e`).** Placement, timing and the NaN fallback confirmed sound. Adopted:
the above-1.0 range is filed as a consequence instead of a property; the numeric clause is named as the one
implemented; the confidence-saturation case is a drive test; the off-pedal allowance is described as the
peak setting, since the slow-corner allowance and tolerance still add to it; the extra doc homes were
checked. Noted for later: if the parked `SpeedSteerCeiling` is ever revived, its ceiling in degrees becomes
pedal-dependent at the 4/3 outer-wheel scale; the rear-slip percent shares the denominator and moves with
the pedal, which no live gate reads yet.

**Adversarial pass (Sulla).** No blocker, no code fix. Re-checked in source: the confidence gate reads the slide band and not the percentage, so there is no algebraic loop and the coupling is one-way and damped; the front slip percentage (the log line and the readout) is pedal-dependent; the rear percentage has no reader; the parked `AllowedSlipTrim` keys on the raw pedal and would count the pedal twice if it were revived; NaN and the floor hold. Adopted: the title comment said the setting eases toward the peak, which is untrue above 1.0, and was corrected at build 2440 (`3768c941f93f0d37`, behaviour identical). Still the drive's: a slow hunt between confidence and the allowance in a long part-throttle corner.

## Order

1. Pre-hook read-only review: done.
2. One edit through the VS Code bridge, read back: done.
3. `bash build/ars_build.sh`: build 2439, hash triple identical, compile-only.
4. Adversarial pass from Sulla: done, no code fix beyond the title comment (build 2440).
5. Docs sync and ledger header: done. No commit without his word.
