# Stage 2b (circuit closure) — pre-implementation spec review

Reviewer: subagent, read-only. Date 2026-12-01. Reviewed against actual code at
`src/AutosportRacingSystem.TrackCreatorV2.cs` (448 lines) and `src/BiarcGenerator.cs`
(203 lines) as of build 2167; spec = the Stage 2b brief + `TRACK-CREATOR-V2-PLAN.md`
Status header and Stage 2 rulings 1–5.

**Verdict: NO-GO as written, GO-WITH-6-AMENDMENTS.** The phantom-anchor model itself
is sound — it survives both of the specific questions asked (undo at 3 anchors/21
nodes, and the lattice guard). Three sub-clauses of the spec are wrong or
under-specified and one will silently wipe the draft. Details ranked by severity.

---

## R1 — REAL (blocker). "Append the phantom, then commit like CommitV2Span" double-adds an anchor and wipes the whole draft.

`CommitV2Span` already appends the new anchor and its direction itself —
`TrackCreatorV2.cs:374-375`. So "append a phantom anchor then commit the span onto it
like CommitV2Span does" produces `anchors = N+2` with `nodes = (N+1)*10+1`.
Next frame the invariant guard at `:74` sees `RouteNodes.Count != (anchors-1)*10+1` and
does not just reject the span — it clears anchors, dirs, drag state and exits the editor
(`:77-81`). One mis-ordered line loses the entire route.

Also `CommitV2Span:368` calls `SnapV2NodesToGround()` unconditionally, and `:374` then
stores `_v2SpanNodes[Intervals]` as the anchor — for closure that silently makes the
phantom *the snapped point*, not anchor 0 (see R8b).

Required shape: `Solve(last, lastDir, anchor0, dir0, buf)` → refuse-check → snap →
write `buf[1..10]` → append phantom(last = anchor0 exact copy, dir = dir0). i.e. split
`CommitV2Span` into a buffer writer and an anchor appender; do not call it whole.

## R2 — REAL (blocker). Dragging anchor 0 on a closed ring tears the ring, and the spec explicitly keeps that drag live.

The spec's "grab (3 m) beats closure so the start sphere stays draggable" makes this a
2b obligation, not a 2c deferral. `EndV2Drag` with `k == 0` (`:261-270`) ground-snaps
anchor 0 and writes **only** `RouteNodes[0]`. The closing span's nodes
`(M-1)*10+1 .. 10M` and the phantom anchor itself stay at the old position. Result:
a ring gap up to the drag distance, and `anchors[last] != RouteNodes[last]` — while the
lattice count invariant at `:74` still passes, so nothing detects it. Worse, every
subsequent solve from the phantom uses a stale position → the closing span drifts away
from the start straight permanently.

Fix (bounded, mirrors existing code): on release with `k == 0` and the ring closed,
run the same two-step the `k+1` branch already does at `:271-279` with the phantom as
the far anchor — re-solve `anchor0 → phantom(newpos, dir0)`, snap `1..9`, write
`(M-1)*10+1 .. (M-1)*10+9`, and leave node `10M` (the seam node) as the only node that
would need rewriting — which is *not* node 0, so the never-rewrite-boundary law at
`:298` still holds. Alternative: refuse anchor-0 drag when closed (cheaper, worse feel).

## R3 — REAL (blocker). "The 4 m floor is bypassed for closure" removes the only length guard on the span that actually gets committed.

The floor at `:137-145` measures **hit → lastAnchor**. Closure's committed chord is
**lastAnchor → anchor0**, whose length is anywhere in roughly 0–20 m while the aim sits
inside the 10 m disc. Bypassing the floor therefore leaves the real chord unguarded.
The generator's refusals do not cover it: `MinChord` is 0.01 m (`Biarc.cs:111`) and the
radius floor is 1 m (`Biarc.cs:30, :164`), so a 1–3 m closing span with near-matched
tangents solves and commits as a legal, undrivable hairpin. This is exactly how a
"degenerate ring" (question 5) gets in.

Fix: closure carries its own floor on `|lastAnchor − anchor0|` (XY), set at ≥ 2× the
min-span knob (8–10 m). Then "bypass the 4 m aim floor" is safe, because the span that
is actually built has its own, stricter gate. Keep reflex-arc and radius refusals as-is.

## R4 — REAL. Placement trap: the closure branch must precede the preview block, and the post-closure preview must be suppressed.

`lastAnchor`/`lastDir` at `:114-115` are read from the tail of the list. Once the
phantom is the tail, **every frame** the code at `:121-128` builds a "next anchor span"
that starts at anchor **0** and previews it as legal. So a closed route shows a phantom
span growing out of the start line, and `Attack` on it would (absent a guard) append
from anchor 0 — resuming the chain at the wrong point with the closed ring still
attached.

Consequences for the implementation:
- The closure test must run before `:121`, i.e. between `:112` (Aim/undo) and `:114`.
- On a closed route the new-anchor preview must be suppressed entirely and replaced by
  the "circuit closed — Aim undoes the closing span" help text (`:108-110` has no such
  branch today).
- The closure `Solve` must use `anchor0` as `p1`. Reusing the buffer already solved at
  `:124` (which targets `ray.HitCoords`) desyncs anchors from the lattice by up to 10 m
  while leaving the count invariant happy — invisible to `:74`, see R7.

## R5 — REAL. Hair-trigger right after the start line: anchor 1 sits exactly 10 m from anchor 0.

`PlaceV2Start:344` puts anchor 1 at `hit + forward*10`. The 10 m closure disc around
anchor 0 therefore contains anchor 1 on its rim, and the region a user aims into while
drawing the first turn out of the start. With 3 anchors (start + one apply), a click in
that region closes the route onto a ring the author did not ask for; combined with R3
the closing chord may be a few metres. "Never aiming near the start = point-to-point
stays possible" is true only for routes that leave the start and never come back within
10 m — which is not how a start line usually looks.

Fix: gate closure on `anchors.Count >= 4` **and** `|lastAnchor − anchor0| ≥ 8-10 m`.
Verified-safe adjacent case: with only the start span (2 anchors) closure is impossible
by geometry — the chord is always exactly `−forward` against `dir_last = forward`, so
`a0 = π` and the reflex guard at `Biarc.cs:143-144` refuses deterministically. Good, but
the user sees "reflex arc" instead of a meaningful message; worth a dedicated string.

## R6 — PARTIAL. Grab/closure preview disagree inside 3 m.

`NearestV2Anchor` is consulted only on the Attack press (`:133-134`). Inside 3 m of
anchor 0 the preview would show the closing biarc while the press actually steals into a
grab. Cheap fix: call `NearestV2Anchor` in the preview path too and draw the grab
affordance instead of the closing chord.

Related, latent: `NearestV2Anchor` (`:160-172`) is phantom-unaware. Today it is
deterministically safe — the phantom's XY is bit-identical to anchor 0's, the loop is
ascending and the comparison strict (`dist < bestDist`), so index 0 wins the tie. It
stops being safe the moment anything offsets the phantom (an XY snap, a "nudge" knob, or
anchor 0 dragged after closure). Grabbing the phantom then writes the closing-span range
and moves the ring's end anchor — a silent tear with no seam. Have the function skip
`index == Count-1` when closed; it is one condition and removes a whole class of bug.
`DrawV2Anchors:422-431` likewise draws a duplicate sphere + needle at the start — skip or
restyle the phantom.

## R7 — FALSE (verified sound). The lattice invariant guard accepts the closed route.

`:74` expects `(anchors-1)*10+1`; closure goes N→N+1 anchors and +10 nodes, which is
exactly `N*10+1`. Accepted, and no special case is introduced anywhere. **But** the
guard is count-only: it cannot tell closed from open, and cannot see position desync
(R2, R4). The "circuit closed" state must be an explicit bool — inference from
`|anchors[last] − anchors[0]|` fails the moment anchor 0 is dragged (R2), because the
phantom then legitimately differs from anchor 0 and an inferred flag flips to "open",
silently re-allowing applies from the phantom.

## R8 — FALSE (verified sound). Seam G1 holds; C0 holds; only the snapped endpoint Z is at risk.

(a) **G1.** `SolveCore` gives the equal-chord construction: joint tangent angle
`(-a0-a1)/2` (`:141,:151-153`), then `+ phi2 = (a0+3a1)/2` → exactly `a1`
(`Biarc.cs:142`). The arrival tangent therefore equals the supplied `dir1` exactly, and
`Solve` normalises only the XY of the directions (`:72-82`). `dir0` is forced horizontal
at `PlaceV2Start:337-340`, so the seam is G1 with no vertical component to reconcile.
Honest caveat: the committed route is a 10-chord polyline, so the last ~1 m segment
deviates from the true end tangent by ~`sweep2/20` (2–4° typical, ~9° on a big final
turn). The *curve* is G1; the *lattice* seam is G1 only to discretisation. That is the
same error as every other span boundary — acceptable, but do not claim exact G1 in the
plan text.

(b) **Endpoint Z (the one real Z hole).** `CommitV2Span:368` snaps *every* buffer node
by raycasting from `node.Z + 2 m` down 30 m (`SnapV2NodesToGround:322-331`), including
index 10 — the phantom. At the start line the lerped Z can sit over a different surface
than anchor 0 (underpass / bridge / overhang: the ray hits the other deck), so node `10N`
can land metres away in Z from node 0 while their XY are identical. That is a vertical
step at the seam, and it also corrupts the stored phantom Z for later solves. Fix: after
the snap, force `buf[Intervals] = _v2Anchors[0]` before writing. Two lines, and it makes
closure exact by construction.

(c) **Never-rewrite-boundary.** Not violated: the append writes `i=1..10` only
(`:369`), node 0 is never touched, and `Solve:95` gives `node10.Z = p1.Z` exactly, so
even with Sprint held (snap skipped) the seam is C0-exact. No conflict with the law.

## R9 — FALSE (verified sound). Undo already restores the open route with no special case.

Ring at minimum size = 3 anchors / 21 nodes. `UndoV2Span:381` tests `Count <= 2`; with
3 it falls into the removal branch and pops 10 nodes + the phantom anchor + its dir
(`:389-395`), leaving 2 anchors / 11 nodes — exactly the open start straight. The
full-clear branch is only reachable when the route really is just the start span. So the
spec's "Aim undoes the closing span + phantom anchor" needs **no code**. One caveat: the
pop is count-based, so it is only correct while the tail 10 nodes really are the closing
span — another reason R2 must be fixed before closure ships (a stale closing span + a
drag can leave the tail range in a different state).

## R10 — Stage 3 note, not 2b, but record it now.

A closed V2 ring stores node `10N` at the same XY as node 0 (duplicate endpoint).
`IsPointToPoint` must be false, and the non-P2P modular wrap at
`AutosportRacingSystem.cs:2282-2283` will then carry one zero-length segment between
`count-1` and `0`. Harmless for drawing and lap counting, but lap distance, width ramp
(`TrackLoader.cs:132`) and grid-by-distance need to know about it. Add it to the Stage 3
list rather than discovering it at load.

---

## Answers to the five questions, condensed

1. **Phantom model:** holds. Undo (R9) and the invariant guard (R7) both accept it with
   zero special cases — the only breakage is the *commit* plumbing (R1), not the model.
2. **Trigger overlaps:** the empty-anchor case is structurally safe (`:98-104` returns
   before any closure code could run, and with 1 anchor the state never occurs). Grab
   beats closure is already ordered correctly at `:133`. The min-span floor does **not**
   compose with the 10 m trigger (R3) and the 10 m disc is too generous right after the
   start (R5).
3. **Seam:** G1 is real and exact in the continuous biarc (R8a); the lattice seam is G1
   to discretisation only; the endpoint Z must be pinned to anchor 0 (R8b). Anchor-0 drag
   on a closed ring **is a 2b problem, not 2c** — the spec keeps that drag live (R2).
4. **Z law at the seam:** no conflict with never-rewrite (R8c). The lerp→snap order is
   consistent; only the endpoint snap needs the pin.
5. **Degenerate-ring holes:** four real ones — bypassed floor (R3), hair-trigger near the
   start (R5), phantom-grab teardown (R6), and the last-anchor-already-inside-10 m case
   which R3+R5's gates close. "Closure onto a dragged-away anchor 0" is not degenerate
   geometry, it is ring desync (R2).

## GO/NO-GO

- Phantom anchor + solve-to-anchor0 + append-nodes-1..10 + G1 seam: **GO**, model verified.
- Undo, lattice invariant, Z/never-rewrite: **GO**, no code needed.
- "Bypass the 4 m floor for closure": **NO-GO** until a closing-chord floor exists (R3).
- "Append phantom then commit like CommitV2Span": **NO-GO** as worded; draft-wiping (R1).
- Inferred closed state: **NO-GO**; explicit bool (R7).
- Anchor-0 drag on a closed ring left unaddressed: **NO-GO**; spec must state the choice
  (re-solve the ring on k==0 release, or refuse the grab) before coding.
