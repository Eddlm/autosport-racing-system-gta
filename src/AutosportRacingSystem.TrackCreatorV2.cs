// V2 track creator: biarc spans from sparse anchors (docs/working/TRACK-CREATOR-V2-PLAN.md).
// Laws: start line = first straight along camera forward (ruling 18); anchor direction
// derived from point geometry — horizontal reflection + road-grade verticality (D4,
// Stage 2 ruling 6); node Z interpolated along the biarc between raycast anchor Zs (D1);
// single-span apply (D2); LATTICE (ruling 7): N = max(4, round(span length)) nodes per
// span, ~1 m pitch — the lattice is a derived cache of the anchors, counts cached per
// span so the invariant guard never reads live drag geometry.
using GTA;
using GTA.Math;
using System;
using System.Collections.Generic;
using System.Drawing;

namespace ARS
{
    public partial class ARS
    {
        public static bool UseV2Creator = false;
        static bool _v2RouteEditorActive = false;

        // V2 author state: anchors + their frozen directions. RouteNodes is the derived
        // cache: node count = 1 + sum of per-span counts; anchor k's node sits at
        // V2Base(k) = sum of the counts of the spans before k (ruling 7).
        List<Vector3> _v2Anchors = new List<Vector3>();
        List<Vector3> _v2AnchorDirs = new List<Vector3>();
        List<int> _v2SpanCounts = new List<int>();       // nodes in span s (anchor s -> s+1)
        List<float> _v2SpanWidths = new List<float>();   // half-width the span was committed with
        Vector3[] _v2SpanNodes = new Vector3[BiarcGenerator.MaxNodes + 1];
        Vector3[] _v2SpanNodesB = new Vector3[BiarcGenerator.MaxNodes + 1];
        Vector3[] _v2SpanNodesC = new Vector3[BiarcGenerator.MaxNodes + 1];   // the closing span, always its own buffer
        List<Vector3> _v2SurgeryNodes = new List<Vector3>();   // reused insert buffer (commits only)

        // Apex overlay state (his spec 2026-12-02): the parity pass's corner table plus the
        // parity per-node points the markers are drawn at. Rebuilt on every edit.
        List<CornerPoint> _v2Corners = new List<CornerPoint>();
        List<TrackPoint> _v2CornerPoints = new List<TrackPoint>();
        int _v2CornersNodes = -1;
        string _v2ParitySignature = null;   // the table as the pass produced it, for the save-time proof
        bool _v2ParityIsPointToPoint;       // the pass's verdict on the draft, not the raced route's

        // Stage 2 knobs (drive-tuned constants; ini KeySpecs once values settle).
        const float V2GrabRadius = 3f;        // metres, XY — click within this of an anchor grabs it
        const float V2MinSpanMeters = BiarcGenerator.MinSpanMetres;    // pitch floor — applies shorter than this refuse
        const float V2DragCommitEpsilon = 0.01f; // metres — a grab released under this moves nothing

        // How far the creator draws: the spine and the apex overlay are culled to this radius
        // (his spec 2026-12-02 — nearby only, no whole-track view; curvature and apex visible).
        const float V2ViewRangeMeters = 300f;
        // The spine is a sphere per node (~1 m apart), so it is culled closer: at 300 m it
        // would be three hundred markers a frame for a line the markers already outline.
        const float V2SpineRangeMeters = 150f;

        // Drag state (D3 + Stage 2 rulings: directions FROZEN during a drag, exactly the
        // two flanking spans regenerate; the apex table is rebuilt once the drag LANDS,
        // never per frame).
        int _v2DragAnchor = -1;
        Vector3 _v2DragOriginalPos;
        Vector3 _v2DragOriginalDir;

        // Circuit closure (Stage 2b, pre-hook deleg_89e6e738 amendments folded):
        // explicit state — never inferred from geometry, so dragging anchor 0 cannot
        // silently "open" a closed ring. The phantom anchor (last = anchor 0's twin)
        // keeps the lattice invariant true with no special cases.
        bool _v2CircuitClosed = false;
        const float V2ClosureRadius = 10f;   // metres, XY — aim within this of the start to offer closure

        void StartTrackCreatorV2()
        {
            if (!CanWeUse(FreeCamRide))
            {
                Log(LogImportance.Error, "V2 track creator: the freecam ride is unavailable, so creator mode was not entered.");
                return;
            }

            CleanEverything();
            _routeSection.Clear();
            _v2Anchors.Clear();
            _v2AnchorDirs.Clear();
            _v2SpanCounts.Clear();
            _v2SpanWidths.Clear();
            _v2DragAnchor = -1;
            _v2CircuitClosed = false;
            TrackLoader.ClearRouteInfo();
            ClearV2ApexPass();
            _v2RouteEditorActive = true;
            if (!_freeCam.IsActive) _freeCam.Toggle();
        }

        void HandleTrackCreatorV2()
        {
            // freecam gone mid-drag = leaving the editor context: revert, never commit blind
            if (!_freeCam.IsActive)
            {
                if (_v2DragAnchor >= 0)
                {
                    _v2Anchors[_v2DragAnchor] = _v2DragOriginalPos;
                    _v2AnchorDirs[_v2DragAnchor] = _v2DragOriginalDir;
                    _v2DragAnchor = -1;
                }
                return;
            }

            // lattice invariant, from the CACHED counts only — live drag geometry never
            // enters it (a moved anchor changes its span length, not its cached count).
            // A race or track load that replaced RouteNodes mid-draft breaks it — leave
            // the loaded route alone and exit V2 editing instead.
            if (_v2Anchors.Count > 0 && RouteNodes.Count != V2ExpectedNodeCount())
            {
                Log(LogImportance.Error, "V2 creator: the route changed underneath the draft (loaded track or race), so V2 editing ended.");
                _v2Anchors.Clear();
                _v2AnchorDirs.Clear();
                _v2SpanCounts.Clear();
                _v2SpanWidths.Clear();
                _v2DragAnchor = -1;
                _v2CircuitClosed = false;
                _v2RouteEditorActive = false;
                ClearV2ApexPass();
                return;
            }

            if (Game.IsControlJustPressed(2, Control.NextWeapon)) _pathHalfWidthMetres--;
            if (Game.IsControlJustPressed(2, Control.PrevWeapon)) _pathHalfWidthMetres++;
            if (_pathHalfWidthMetres < 1) _pathHalfWidthMetres = 1;

            RaycastResult ray = World.Raycast(GameplayCamera.Position, GameplayCamera.Position + (GameplayCamera.Direction.Normalized * 100), IntersectOptions.Everything);
            bool rayHit = ray.DitHitAnything;

            // a drag owns the frame: release is seen even when the crosshair misses the map;
            // a stale latch (editor exited mid-drag) is dropped before it can index air
            if (_v2DragAnchor >= _v2Anchors.Count) _v2DragAnchor = -1;
            if (_v2DragAnchor >= 0) { UpdateV2Drag(rayHit ? ray.HitCoords : _v2Anchors[_v2DragAnchor]); return; }

            if (!rayHit) return;

            if (_v2Anchors.Count == 0)
            {
                DisplayHelpTextThisFrame("Place the ~b~Start Line~w~: a 10-node straight along the camera. ~n~Aim at the ground and press ~b~Attack~w~.");
                DrawV2StartPreview(ray.HitCoords);
                if (Game.IsControlJustPressed(2, Control.Attack)) PlaceV2Start(ray.HitCoords);
                return;
            }

            DrawV2Anchors();
            DrawV2RouteSpine();
            DrawV2WidthRibbon();
            DrawV2ApexOverlay();

            if (_v2CircuitClosed)
            {
                DisplayHelpTextThisFrame("V2 circuit ~g~closed~w~. Hold ~b~Attack~w~ on a sphere to drag it — dragging the start moves the seam too. ~b~Aim~w~ removes the closing span.");
                if (Game.IsControlJustPressed(2, Control.Aim)) { UndoV2Closure(); return; }
                if (Game.IsControlJustPressed(2, Control.Attack))
                {
                    int grabK = NearestV2Anchor(ray.HitCoords);
                    if (grabK >= 0) StartV2Drag(grabK);   // the phantom is skipped in NearestV2Anchor: the seam grabs anchor 0
                }
                return;
            }

            // undo works everywhere on an open route, including inside the closure disc
            if (Game.IsControlJustPressed(2, Control.Aim)) { UndoV2Span(); return; }

            // closure zone: aim within one span of the start offers the closing arc — but
            // only once two real spans exist (>= 4 anchors), so the disc cannot swallow the
            // second apply near the start line (pre-hook R4 + review F2)
            float closeX = ray.HitCoords.X - _v2Anchors[0].X;
            float closeY = ray.HitCoords.Y - _v2Anchors[0].Y;
            bool closureZone = _v2Anchors.Count >= 4
                && (closeX * closeX + closeY * closeY) < V2ClosureRadius * V2ClosureRadius;

            if (closureZone)
            {
                Vector3 closeFrom = _v2Anchors[_v2Anchors.Count - 1];
                Vector3 closeFromDir = _v2AnchorDirs[_v2AnchorDirs.Count - 1];
                BiarcSpan closing = BiarcGenerator.Solve(closeFrom, closeFromDir, _v2Anchors[0], _v2AnchorDirs[0], _v2SpanNodes);
                bool closingRefused = !V2SpanOk(closing);
                if (closingRefused)
                    DrawLine(closeFrom + new Vector3(0, 0, 0.2f), _v2Anchors[0] + new Vector3(0, 0, 0.2f), Color.Red);   // refused Solve leaves the buffer stale — draw the intent, not the leftovers
                else
                    DrawV2BufferLines(_v2SpanNodes, closing.NodeCount, Color.Green);

                DisplayHelpTextThisFrame("Close the circuit: ~g~Attack~w~ seals the ring onto the start line.");

                if (Game.IsControlJustPressed(2, Control.Attack))
                {
                    int grabK = NearestV2Anchor(ray.HitCoords);
                    if (grabK >= 0) { StartV2Drag(grabK); return; }   // near the start sphere, grabbing it wins

                    if (closingRefused)
                    {
                        UI.Notify("~r~V2 closure refused: " + closing.RefuseReason + " — drag an anchor to open the geometry up.");
                        Log(LogImportance.Info, "V2 closure refused: " + closing.RefuseReason);
                        return;
                    }
                    float chordX = closeFrom.X - _v2Anchors[0].X;
                    float chordY = closeFrom.Y - _v2Anchors[0].Y;
                    float closingChord = (float)Math.Sqrt(chordX * chordX + chordY * chordY);
                    float minRingMeters = 2f * V2MinSpanMeters;   // a closing chord must span two spans' worth, or the ring is a hairpin
                    if (closingChord < minRingMeters)
                    {
                        UI.Notify("~r~V2 closure too short: " + closingChord.ToString("0.0") + " m < " + minRingMeters + " m — drag an anchor further out first.");
                        return;
                    }
                    CommitV2Closure(closing);
                }
                return;
            }

            DisplayHelpTextThisFrame(_v2Anchors.Count == 2
                ? "V2 creator: aim where the next ~b~anchor~w~ goes, press ~b~Attack~w~ to apply one span. ~n~Hold ~b~Attack~w~ on a sphere to drag it. ~b~Aim~w~ deletes the last span."
                : "V2 creator: ~b~Attack~w~ applies the shown span. ~n~Hold ~b~Attack~w~ on a sphere to drag it. ~b~Aim~w~ deletes the last span.");

            Vector3 lastAnchor = _v2Anchors[_v2Anchors.Count - 1];
            Vector3 lastDir = _v2AnchorDirs[_v2AnchorDirs.Count - 1];
            // Constant-arc law (the S-bisector fix): a single circular arc's chord bisects
            // its tangents, so the new anchor's direction = the arrival direction reflected
            // about the chord. Both half-arcs then carry equal sweep — a constant, monotone
            // turn. Pure point geometry (D4), creation only: a DRAG freezes directions
            // (ruling 12 — the reflection is a chained recurrence and would wobble the tail).
            // VERTICALITY (his drive 2026-12-01): the reflection runs in the HORIZONTAL plane
            // only; the vertical component is the road grade from the past anchor to this
            // one (rise over run, D1 point-geometry). A 3D reflection mirrors the previous
            // grade and oscillates up/down forever instead of sampling the terrain.
            Vector3 newDir = DeriveV2Direction(lastAnchor, lastDir, ray.HitCoords);

            BiarcSpan span = BiarcGenerator.Solve(lastAnchor, lastDir, ray.HitCoords, newDir, _v2SpanNodes);
            bool refused = !V2SpanOk(span);

            DrawV2SpanPreview(span, refused, ray.HitCoords);

            if (Game.IsControlJustPressed(2, Control.Attack))
            {
                // grab-vs-apply: click on a sphere grabs it; click on ground applies
                int grabK = NearestV2Anchor(ray.HitCoords);
                if (grabK >= 0) { StartV2Drag(grabK); return; }

                // pitch floor, XY like the grab radius (a slope must not change the verdict)
                float dx = ray.HitCoords.X - lastAnchor.X;
                float dy = ray.HitCoords.Y - lastAnchor.Y;
                float spanLength = (float)Math.Sqrt(dx * dx + dy * dy);
                if (spanLength < V2MinSpanMeters)
                {
                    UI.Notify("~r~V2 span too short: " + spanLength.ToString("0.0") + " m < " + V2MinSpanMeters + " m. Aim further, or click a sphere to drag it.");
                    Log(LogImportance.Info, "V2 span refused at apply: too short (" + spanLength.ToString("0.0") + " m).");
                    return;
                }

                if (refused)
                {
                    UI.Notify("~r~V2 span refused: " + span.RefuseReason);
                    Log(LogImportance.Info, "V2 span refused at apply: " + span.RefuseReason
                        + " (aim " + ray.HitCoords.DistanceTo(lastAnchor).ToString("0.0") + " m from the last anchor).");
                    return;
                }
                CommitV2Span(newDir, span);
            }
        }

        // Nearest anchor within the grab radius, XY distance (crests must not shrink the
        // grab zone); -1 when the click is on open ground.
        int NearestV2Anchor(Vector3 hit)
        {
            int best = -1;
            float bestDist = V2GrabRadius;
            for (int k = 0; k < _v2Anchors.Count; k++)
            {
                // on a closed circuit the phantom is anchor 0's twin at the same spot —
                // skip it so the seam always grabs anchor 0 and a dragged seam can never
                // desync the twin (review F3)
                if (_v2CircuitClosed && k == _v2Anchors.Count - 1) continue;
                float dx = _v2Anchors[k].X - hit.X;
                float dy = _v2Anchors[k].Y - hit.Y;
                float dist = (float)Math.Sqrt(dx * dx + dy * dy);
                if (dist < bestDist) { bestDist = dist; best = k; }
            }
            return best;
        }

        // Direction law (D4, one derivation for creation and drag): reflect the previous
        // anchor's direction about the chord in the HORIZONTAL plane (constant-arc law —
        // it is a planar law), then set the vertical component to the road grade between
        // the past anchor and this one (rise over run). The vertical NEVER comes from the
        // reflection: mirroring the previous grade oscillates up/down without bound; the
        // grade samples the terrain point-to-point and always stabilises.
        Vector3 DeriveV2Direction(Vector3 pastAnchor, Vector3 pastDir, Vector3 here)
        {
            float chX = here.X - pastAnchor.X;
            float chY = here.Y - pastAnchor.Y;
            float run = (float)Math.Sqrt(chX * chX + chY * chY);

            Vector3 pastHoriz = new Vector3(pastDir.X, pastDir.Y, 0f);
            if (pastHoriz.LengthSquared() > 1e-12f) pastHoriz.Normalize();
            Vector3 chordHoriz = new Vector3(chX, chY, 0f);
            if (chordHoriz.LengthSquared() > 1e-12f) chordHoriz.Normalize();

            Vector3 reflected = (2f * Vector3.Dot(pastHoriz, chordHoriz) * chordHoriz) - pastHoriz;
            float grade = run > 0.01f ? (here.Z - pastAnchor.Z) / run : 0f;
            return Vector3.Normalize(new Vector3(reflected.X, reflected.Y, grade));
        }

        static bool V2Refused(BiarcSpan span)
        {
            return span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint;
        }

        // A span is usable when it solves AND its node count fits the authoring cap —
        // an over-long span would overflow every buffer, so it refuses like bad geometry.
        static bool V2SpanOk(BiarcSpan span)
        {
            return !V2Refused(span) && span.NodeCount > 0 && span.NodeCount <= BiarcGenerator.MaxNodes;
        }

        // Node index of anchor s: 0 for the start, then the running sum of span counts.
        int V2Base(int anchorIndex)
        {
            int b = 0;
            for (int s = 0; s < anchorIndex; s++) b += _v2SpanCounts[s];
            return b;
        }

        // The lattice count law: 1 + sum of per-span counts. CACHED counts only — the
        // guard must never re-solve live geometry (a drag would desync it mid-tick).
        int V2ExpectedNodeCount()
        {
            int total = 1;
            for (int s = 0; s < _v2SpanCounts.Count; s++) total += _v2SpanCounts[s];
            return total;
        }

        // Widths are a derived cache too: rebuilt from the per-span width the same way
        // the nodes derive from the anchors. Key 0 always exists (grid paths read it).
        void RebuildV2Widths()
        {
            NodeHalfWidths.Clear();
            if (_v2SpanWidths.Count == 0) return;
            NodeHalfWidths[0] = _v2SpanWidths[0];
            int idx = 0;
            for (int s = 0; s < _v2SpanCounts.Count; s++)
            {
                for (int i = 1; i <= _v2SpanCounts[s]; i++)
                {
                    idx++;
                    NodeHalfWidths[idx] = _v2SpanWidths[s];
                }
            }
        }

        void StartV2Drag(int k)
        {
            _v2DragAnchor = k;
            _v2DragOriginalPos = _v2Anchors[k];
            _v2DragOriginalDir = _v2AnchorDirs[k];
        }

        // Live drag: the anchor follows the ground hit while Attack is held; the two
        // flanking spans re-solve every frame into the preview buffers. The DRAGGED
        // anchor's direction re-derives live by the creation law (horizontal reflection +
        // grade). Neighbours' directions stay frozen. No apex pass runs mid-drag (the table is
        // stale by design and the overlay hides); preview uses interpolated Z only — snapping
        // happens once, on commit.
        void UpdateV2Drag(Vector3 target)
        {
            int k = _v2DragAnchor;
            _v2Anchors[k] = target;

            if (k >= 1)
            {
                _v2AnchorDirs[k] = DeriveV2Direction(_v2Anchors[k - 1], _v2AnchorDirs[k - 1], _v2Anchors[k]);
            }   // anchor 0 keeps its camera-forward law — no previous anchor to reflect from

            BiarcSpan spanA = new BiarcSpan(), spanB = new BiarcSpan(), spanC = new BiarcSpan();
            bool okA = true, okB = true, okC = true;
            if (k >= 1) { spanA = BiarcGenerator.Solve(_v2Anchors[k - 1], _v2AnchorDirs[k - 1], _v2Anchors[k], _v2AnchorDirs[k], _v2SpanNodes); okA = V2SpanOk(spanA); }
            if (k + 1 < _v2Anchors.Count) { spanB = BiarcGenerator.Solve(_v2Anchors[k], _v2AnchorDirs[k], _v2Anchors[k + 1], _v2AnchorDirs[k + 1], _v2SpanNodesB); okB = V2SpanOk(spanB); }

            // dragging the start anchor on a closed circuit moves the seam: the phantom
            // mirrors anchor 0 live and the closing span previews in the free inbound buffer
            if (k == 0 && _v2CircuitClosed)
            {
                int last = _v2Anchors.Count - 1;
                _v2Anchors[last] = _v2Anchors[0];
                _v2AnchorDirs[last] = _v2AnchorDirs[0];
                spanC = BiarcGenerator.Solve(_v2Anchors[last - 1], _v2AnchorDirs[last - 1], _v2Anchors[last], _v2AnchorDirs[last], _v2SpanNodesC);
                okC = V2SpanOk(spanC);
            }

            DrawV2Anchors();
            DrawV2RouteSpine();
            DrawV2WidthRibbon();
            DrawV2ApexOverlay();
            if (k >= 1) DrawV2SpanPreview2(spanA, _v2SpanNodes, _v2Anchors[k - 1], _v2Anchors[k], okA);
            if (k + 1 < _v2Anchors.Count) DrawV2SpanPreview2(spanB, _v2SpanNodesB, _v2Anchors[k], _v2Anchors[k + 1], okB);
            if (k == 0 && _v2CircuitClosed) DrawV2SpanPreview2(spanC, _v2SpanNodesC, _v2Anchors[_v2Anchors.Count - 2], _v2Anchors[0], okC);

            // release edge, with the lost-edge watchdog: if the release frame was consumed
            // (frame hitch, press-and-release in one sample) Attack reads as not pressed —
            // end the drag on that signal too, or the anchor tracks the crosshair forever
            if (Game.IsControlJustReleased(2, Control.Attack) || !Game.IsControlPressed(2, Control.Attack))
                EndV2Drag();
        }

        // Drag preview for one span: the solved buffer when usable (yellow), the red
        // intent line between its anchors when refused (a refused Solve leaves the buffer
        // stale — never draw the leftovers).
        void DrawV2SpanPreview2(BiarcSpan span, Vector3[] buffer, Vector3 fromAnchor, Vector3 toAnchor, bool ok)
        {
            if (!ok) { DrawLine(fromAnchor + new Vector3(0, 0, 0.2f), toAnchor + new Vector3(0, 0, 0.2f), Color.Red); return; }
            DrawV2BufferLines(buffer, span.NodeCount, Color.Yellow);
        }

        // Release: evaluate everything, THEN write — the lattice is never touched unless
        // every affected span solves. Surgery keeps the prefix through anchor k-1
        // INCLUSIVE, inserts the regenerated flanking spans (each minus the far boundary
        // node the untouched anchor owns), and leaves the committed tail in place;
        // counts and widths rebuild from the caches. Tail regions are surgically replaced
        // FIRST so earlier indices stay valid.
        void EndV2Drag()
        {
            int k = _v2DragAnchor;
            _v2DragAnchor = -1;
            if (k < 0) return;

            float moved = _v2Anchors[k].DistanceTo(_v2DragOriginalPos);
            if (moved < V2DragCommitEpsilon)
            {
                RevertV2Drag(k);
                return;
            }

            // solve everything from the final state; nothing is written until all checks pass
            bool hasA = k >= 1;
            bool hasB = k + 1 < _v2Anchors.Count;
            bool hasC = k == 0 && _v2CircuitClosed;   // the closing span, which starts at the seam
            BiarcSpan spanA = new BiarcSpan(), spanB = new BiarcSpan(), spanC = new BiarcSpan();
            if (hasA)
                spanA = BiarcGenerator.Solve(_v2Anchors[k - 1], _v2AnchorDirs[k - 1], _v2Anchors[k], _v2AnchorDirs[k], _v2SpanNodes);
            else
            {
                // the start anchor owns no inbound span: snap the anchor itself
                if (!Game.IsControlPressed(2, Control.Sprint))
                {
                    RaycastResult toGround = World.Raycast(_v2Anchors[0] + new Vector3(0, 0, 2f), _v2Anchors[0] + (Vector3.WorldDown * 30f), IntersectOptions.Map);
                    if (toGround.DitHitAnything) _v2Anchors[0] = new Vector3(_v2Anchors[0].X, _v2Anchors[0].Y, toGround.HitCoords.Z);
                }
                if (hasC)
                {
                    // mirror the phantom before solving the closing span
                    int last = _v2Anchors.Count - 1;
                    _v2Anchors[last] = _v2Anchors[0];
                    _v2AnchorDirs[last] = _v2AnchorDirs[0];
                }
            }

            if (hasA)
            {
                SnapV2BufferRange(_v2SpanNodes, 1, spanA.NodeCount);
                _v2Anchors[k] = _v2SpanNodes[spanA.NodeCount];   // the dragged anchor snaps with its inbound span
            }
            if (hasB)
            {
                // the outbound span re-solves from the committed (snapped) anchor so both carry exact Zs;
                // its far boundary node belongs to the untouched anchor k+1 and is never inserted
                spanB = BiarcGenerator.Solve(_v2Anchors[k], _v2AnchorDirs[k], _v2Anchors[k + 1], _v2AnchorDirs[k + 1], _v2SpanNodesB);
                SnapV2BufferRange(_v2SpanNodesB, 1, spanB.NodeCount - 1);
            }
            if (hasC)
            {
                int last = _v2Anchors.Count - 1;
                spanC = BiarcGenerator.Solve(_v2Anchors[last - 1], _v2AnchorDirs[last - 1], _v2Anchors[last], _v2AnchorDirs[last], _v2SpanNodesC);
                SnapV2BufferRange(_v2SpanNodesC, 1, spanC.NodeCount - 1);
            }

            // checks: solvable, inside the node cap, and every affected span keeps the pitch floor
            bool ok = (!hasA || V2SpanOk(spanA)) && (!hasB || V2SpanOk(spanB)) && (!hasC || V2SpanOk(spanC));
            if (ok && hasA && V2ChordXY(_v2Anchors[k - 1], _v2Anchors[k]) < V2MinSpanMeters) ok = false;
            if (ok && hasB && V2ChordXY(_v2Anchors[k], _v2Anchors[k + 1]) < V2MinSpanMeters) ok = false;
            if (ok && hasC && V2ChordXY(_v2Anchors[_v2Anchors.Count - 2], _v2Anchors[_v2Anchors.Count - 1]) < V2MinSpanMeters) ok = false;
            if (!ok)
            {
                UI.Notify("~r~V2 drag refused: the moved anchor breaks a flanking span — it snapped back.");
                Log(LogImportance.Info, "V2 drag refused at release (anchor " + k + " moved " + moved.ToString("0.0") + " m) — reverted.");
                RevertV2Drag(k);
                return;
            }

            if (hasC)
            {
                int last = _v2Anchors.Count - 1;
                _v2SurgeryNodes.Clear();
                for (int i = 1; i <= spanC.NodeCount; i++) _v2SurgeryNodes.Add(_v2SpanNodesC[i]);   // the closing span always owns buffer C — no path can alias it
                RouteNodes.RemoveRange(V2Base(last - 1) + 1, _v2SpanCounts[last - 1]);
                RouteNodes.InsertRange(V2Base(last - 1) + 1, _v2SurgeryNodes);
                _v2SpanCounts[last - 1] = spanC.NodeCount;
                RouteNodes[RouteNodes.Count - 1] = _v2Anchors[0];   // the phantom's seam node, pinned
            }
            if (hasA)
            {
                int oldCount = _v2SpanCounts[k - 1] + (hasB ? _v2SpanCounts[k] : 0);
                _v2SurgeryNodes.Clear();
                for (int i = 1; i <= spanA.NodeCount; i++) _v2SurgeryNodes.Add(_v2SpanNodes[i]);
                if (hasB)
                    for (int i = 1; i <= spanB.NodeCount; i++) _v2SurgeryNodes.Add(_v2SpanNodesB[i]);   // includes anchor k+1's node; pinned below
                RouteNodes.RemoveRange(V2Base(k - 1) + 1, oldCount);
                RouteNodes.InsertRange(V2Base(k - 1) + 1, _v2SurgeryNodes);
                _v2SpanCounts[k - 1] = spanA.NodeCount;
                if (hasB)
                {
                    _v2SpanCounts[k] = spanB.NodeCount;
                    RouteNodes[V2Base(k + 1)] = _v2Anchors[k + 1];   // the untouched anchor owns its node — never a re-solve's endpoint
                }
            }
            else
            {
                RouteNodes[0] = _v2Anchors[0];   // anchor 0 owns lattice node 0 (its Solve node 0 is a reconstruction, never written)
                if (hasB)
                {
                    _v2SurgeryNodes.Clear();
                    for (int i = 1; i <= spanB.NodeCount; i++) _v2SurgeryNodes.Add(_v2SpanNodesB[i]);
                    RouteNodes.RemoveRange(1, _v2SpanCounts[0]);
                    RouteNodes.InsertRange(1, _v2SurgeryNodes);
                    _v2SpanCounts[0] = spanB.NodeCount;
                    RouteNodes[V2Base(1)] = _v2Anchors[1];   // anchor 1's node stays the anchor, not the solved endpoint
                }
            }

            RebuildV2Widths();
            Log(LogImportance.Info, "V2 drag: anchor " + k + " moved " + moved.ToString("0.0") + " m, flanking spans regenerated.");
            RebuildV2ApexPass();   // the drag landed; a reverted drag never reaches here
        }

        // Empties the creator's parity table on start, bail-out and undo-to-empty.
        void ClearV2ApexPass()
        {
            _v2Corners.Clear();
            _v2CornerPoints.Clear();
            _v2CornersNodes = -1;
            _v2ParitySignature = null;
            _v2ParityIsPointToPoint = false;
        }

        // The apex overlay's one entry (his spec 2026-12-02): full recomputation on every edit,
        // through the loader's own expansion + the race's own pass — never a re-implementation.
        // Runs on the PARITY lattice (anchor-interpolated Z), so what is drawn is what racing
        // will compute; the drawn lattice stays raycast-snapped.
        void RebuildV2ApexPass()
        {
            int previousCorners = _v2Corners.Count;
            ClearV2ApexPass();

            if (_v2Anchors.Count < 2) return;

            // One width per ANCHOR (the phantom takes the closing span's width); the cache
            // is one per SPAN. Truncated to whole metres because the file stores <Wide> as an
            // int, and the parity lattice has to be the file's lattice.
            List<float> apexWidths = new List<float>(_v2Anchors.Count);
            for (int i = 0; i < _v2Anchors.Count; i++)
            {
                float spanWidth;
                if (i < _v2SpanWidths.Count) spanWidth = _v2SpanWidths[i];
                else if (_v2SpanWidths.Count > 0) spanWidth = _v2SpanWidths[_v2SpanWidths.Count - 1];
                else spanWidth = _pathHalfWidthMetres;
                apexWidths.Add((float)(int)spanWidth);
            }

            // PARITY LATTICE: run the pass on the numbers the FILE will hold, not on the live
            // floats. The race loads 4-decimal positions and 6-decimal directions, and a
            // sub-millimetre shift is enough to flip a 0.###-formatted radius through a
            // nearly-degenerate circumradius — signing the table from unrounded anchors would
            // make the save-time proof cry MISMATCH on healthy tracks. Quantised here, both
            // sides compute from bit-identical inputs and a MISMATCH is a real divergence.
            List<Vector3> parityAnchors = new List<Vector3>(_v2Anchors.Count);
            List<Vector3> parityDirs = new List<Vector3>(_v2Anchors.Count);
            for (int i = 0; i < _v2Anchors.Count; i++)
            {
                Vector3 anchor = _v2Anchors[i];
                parityAnchors.Add(new Vector3(QuantiseV2Number(anchor.X, 4), QuantiseV2Number(anchor.Y, 4), QuantiseV2Number(anchor.Z, 4)));
                Vector3 dir = i < _v2AnchorDirs.Count ? _v2AnchorDirs[i] : (i > 0 ? parityDirs[i - 1] : Vector3.Zero);
                parityDirs.Add(new Vector3(QuantiseV2Number(dir.X, 6), QuantiseV2Number(dir.Y, 6), QuantiseV2Number(dir.Z, 6)));
            }

            List<Vector3> nodes, directions;
            List<float> widths;
            string error;
            if (!TrackLoader.ExpandAnchors(parityAnchors, parityDirs, apexWidths, out nodes, out directions, out widths, out error))
            {
                Log(LogImportance.Info, "V2 apex pass skipped: " + error);
                return;
            }
            if (nodes.Count < 6) return;   // the loader's own floor

            // Version 3 writes one height per node FROM THIS LIST (the raycast-snapped drawing
            // lattice), and the loader applies them instead of the chord. The parity lattice must
            // do the same, or the save-time proof compares the stored law against the chord law
            // and cries MISMATCH on a healthy track. Counts agree by construction (same generator,
            // same anchors); a mismatch falls back to the chord exactly as the loader would.
            if (RouteNodes.Count == nodes.Count)
            {
                // Quantised to the FILE's grid, not the live float: the writer stores integer
                // centimetres, and the loader applies exactly centimetre/100. A half-centimetre
                // of difference is enough to flip a bump across BumpMinLipDrop — measured on
                // `Height`, where the live lattice found 4 lips and the stored file 5 (node 553).
                // Same argument as the 4-decimal anchors above: both sides must compute from
                // bit-identical inputs for a MISMATCH to mean divergence.
                for (int i = 0; i < nodes.Count; i++)
                    nodes[i] = new Vector3(nodes[i].X, nodes[i].Y,
                        (float)(int)Math.Round(RouteNodes[i].Z * 100f, MidpointRounding.AwayFromZero) / 100f);
            }
            else
            {
                Log(LogImportance.Info, "V2 apex pass: drawn lattice " + RouteNodes.Count + " nodes vs parity "
                    + nodes.Count + " — stored heights not applied, the pass runs on the chord.");
            }

            try
            {
                TrackLoader.ApexPassResult result = TrackLoader.RunApexPassOnCopy(nodes, widths, false);
                if (result.Corners == null || result.TrackPoints == null) return;

                // The table is taken WHOLE — never a filtered copy: a scrubbed list would
                // disagree with the loaded count the save-time proof reports, and the overlay
                // guards its own draws. What is previewed is exactly what racing computes.
                _v2Corners.AddRange(result.Corners);

                _v2CornerPoints = result.TrackPoints;
                _v2CornersNodes = result.NodeCount;
                _v2ParitySignature = result.Signature;
                _v2ParityIsPointToPoint = result.IsPointToPoint;
                // Log only when the table actually changes: this runs on every edit and
                // LogImportance has no debug tier (Info/Error/Fatal/None). The parity list is
                // creator-private, so ARS.CornersRevision — which describes ARS.Corners — is
                // deliberately NOT bumped here.
                if (_v2Corners.Count != previousCorners)
                    Log(LogImportance.Info, "V2 apex pass: " + _v2Corners.Count + " corner(s) on " + _v2CornersNodes + " nodes.");
            }
            catch (Exception exception)
            {
                Log(LogImportance.Error, "V2 apex pass failed: " + exception.Message);
                _v2Corners.Clear();
                _v2CornerPoints.Clear();
                _v2CornersNodes = -1;
            }
        }

        void RevertV2Drag(int k)
        {
            _v2Anchors[k] = _v2DragOriginalPos;
            _v2AnchorDirs[k] = _v2DragOriginalDir;
            if (k == 0 && _v2CircuitClosed)
            {
                // the live drag moved the phantom with anchor 0 — restore it too
                int last = _v2Anchors.Count - 1;
                _v2Anchors[last] = _v2Anchors[0];
                _v2AnchorDirs[last] = _v2AnchorDirs[0];
            }
        }

        static float V2ChordXY(Vector3 a, Vector3 b)
        {
            float dx = a.X - b.X;
            float dy = a.Y - b.Y;
            return (float)Math.Sqrt(dx * dx + dy * dy);
        }

        // Snap a range of a span buffer to the map (Sprint held = interpolated mode).
        // Boundary nodes (index 0, and 10 when the far anchor stays) are the caller's law.
        void SnapV2BufferRange(Vector3[] buffer, int from, int to)
        {
            if (Game.IsControlPressed(2, Control.Sprint)) return;
            for (int i = from; i <= to; i++)
            {
                Vector3 node = buffer[i];
                RaycastResult toGround = World.Raycast(node + new Vector3(0, 0, 2f), node + (Vector3.WorldDown * 30f), IntersectOptions.Map);
                if (toGround.DitHitAnything) buffer[i] = new Vector3(node.X, node.Y, toGround.HitCoords.Z);
            }
        }

        // WriteV2SpanNodes retired with the fixed-10 lattice: drag commits are list
        // surgery now (EndV2Drag), so there is no fixed-range writer left.

        void DrawV2BufferLines(Vector3[] buffer, int nodeCount, Color col)
        {
            for (int i = 0; i < nodeCount; i++)
            {
                DrawLine(buffer[i] + new Vector3(0, 0, 0.2f), buffer[i + 1] + new Vector3(0, 0, 0.2f), col);
            }
        }

        // Ground-snap pass (the creation-time law): each committed node raycasts to the
        // map, exactly V1's GenerateBezier snap. Holding Sprint skips it — V1's deliberate
        // interpolated mode for noisy terrain and jumps.
        void SnapV2SpanToGround(int nodeCount)
        {
            SnapV2BufferRange(_v2SpanNodes, 0, nodeCount);
        }

        // Ruling 18: the start line IS the first biarc — a straight along the camera
        // forward, dissolving V1's 1 m direction stub. Two anchors, one span.
        void PlaceV2Start(Vector3 hit)
        {
            Vector3 forward = FreeCamRide.ForwardVector;
            forward.Z = 0f;
            if (forward.Length() < 0.1f) { UI.Notify("~r~V2 creator: the camera looks too steeply down to set the start direction."); return; }
            forward.Normalize();

            _v2Anchors.Add(hit);
            _v2AnchorDirs.Add(forward);
            _v2Anchors.Add(hit + forward * 10f);
            _v2AnchorDirs.Add(forward);

            BiarcSpan span = BiarcGenerator.Solve(_v2Anchors[0], forward, _v2Anchors[1], forward, _v2SpanNodes);
            if (!V2SpanOk(span))
            {
                UI.Notify("~r~V2 start refused: " + span.RefuseReason);
                _v2Anchors.Clear(); _v2AnchorDirs.Clear();
                return;
            }

            SnapV2SpanToGround(span.NodeCount);
            _v2Anchors[1] = _v2SpanNodes[span.NodeCount];   // the far end snaps with its span

            _v2SpanCounts.Clear();
            _v2SpanWidths.Clear();
            for (int i = 0; i <= span.NodeCount; i++) RouteNodes.Add(_v2SpanNodes[i]);
            _v2SpanCounts.Add(span.NodeCount);
            _v2SpanWidths.Add(_pathHalfWidthMetres);
            RebuildV2Widths();
            RebuildV2ApexPass();
            LogV2Span(span, "start straight");
        }

        void CommitV2Span(Vector3 newDir, BiarcSpan span)
        {
            SnapV2SpanToGround(span.NodeCount);
            for (int i = 1; i <= span.NodeCount; i++) RouteNodes.Add(_v2SpanNodes[i]);   // node 0 is the last anchor, already on the lattice
            _v2Anchors.Add(_v2SpanNodes[span.NodeCount]);
            _v2AnchorDirs.Add(newDir);
            _v2SpanCounts.Add(span.NodeCount);
            _v2SpanWidths.Add(_pathHalfWidthMetres);
            RebuildV2Widths();
            RebuildV2ApexPass();
            LogV2Span(span, "apply");
        }

        // Closure commit: NOT CommitV2Span — the phantom anchor is anchor 0's twin, the
        // seam node is pinned to anchor 0 (never ground-snapped; under bridges the snap
        // could land metres off), and the closing span arrives along dir_0 for a G1 seam.
        void CommitV2Closure(BiarcSpan closing)
        {
            _v2Anchors.Add(_v2Anchors[0]);
            _v2AnchorDirs.Add(_v2AnchorDirs[0]);

            SnapV2SpanToGround(closing.NodeCount);
            _v2SpanNodes[closing.NodeCount] = _v2Anchors[0];   // pin the seam node to the start anchor

            for (int i = 1; i <= closing.NodeCount; i++) RouteNodes.Add(_v2SpanNodes[i]);
            _v2SpanCounts.Add(closing.NodeCount);
            _v2SpanWidths.Add(_pathHalfWidthMetres);
            RebuildV2Widths();
            _v2CircuitClosed = true;
            RebuildV2ApexPass();
            LogV2Span(closing, "circuit closure");
            UI.Notify("~g~V2 circuit closed~w~: the ring is sealed at the start line.");
        }

        // Aim on a closed circuit removes the closing span and the phantom anchor —
        // the route reopens exactly where it was. The count comes from the CACHE,
        // so the undo never re-solves post-mutation state.
        void UndoV2Closure()
        {
            int n = _v2SpanCounts[_v2SpanCounts.Count - 1];
            for (int i = 0; i < n; i++) RouteNodes.RemoveAt(RouteNodes.Count - 1);
            _v2Anchors.RemoveAt(_v2Anchors.Count - 1);
            _v2AnchorDirs.RemoveAt(_v2AnchorDirs.Count - 1);
            _v2SpanCounts.RemoveAt(_v2SpanCounts.Count - 1);
            _v2SpanWidths.RemoveAt(_v2SpanWidths.Count - 1);
            _v2CircuitClosed = false;
            RebuildV2Widths();
            RebuildV2ApexPass();
            Log(LogImportance.Info, "V2 circuit reopened: closing span removed.");
        }

        void UndoV2Span()
        {
            if (_v2Anchors.Count <= 2)
            {
                RouteNodes.Clear();
                NodeHalfWidths.Clear();
                _v2Anchors.Clear();
                _v2AnchorDirs.Clear();
                _v2SpanCounts.Clear();
                _v2SpanWidths.Clear();
                RebuildV2ApexPass();
                return;
            }
            int n = _v2SpanCounts[_v2SpanCounts.Count - 1];
            for (int i = 0; i < n; i++) RouteNodes.RemoveAt(RouteNodes.Count - 1);
            _v2Anchors.RemoveAt(_v2Anchors.Count - 1);
            _v2AnchorDirs.RemoveAt(_v2AnchorDirs.Count - 1);
            _v2SpanCounts.RemoveAt(_v2SpanCounts.Count - 1);
            _v2SpanWidths.RemoveAt(_v2SpanWidths.Count - 1);
            RebuildV2Widths();
            RebuildV2ApexPass();
        }

        void LogV2Span(BiarcSpan span, string context)
        {
            string r1 = float.IsInfinity(span.Radius1) ? "straight" : span.Radius1.ToString("0.0") + " m";
            string r2 = float.IsInfinity(span.Radius2) ? "straight" : span.Radius2.ToString("0.0") + " m";
            Log(LogImportance.Info, "V2 span (" + context + "): length " + span.TotalLength.ToString("0.0")
                + " m, radii " + r1 + " / " + r2 + ", sweeps " + span.Sweep1.ToString("0.00") + " / " + span.Sweep2.ToString("0.00") + " rad.");
        }

        // Previews: line segments, not per-node markers (marker-budget guard) — the
        // committed lattice keeps the visual weight, the draft stays thin.
        void DrawV2StartPreview(Vector3 hit)
        {
            Vector3 forward = FreeCamRide.ForwardVector;
            forward.Z = 0f;
            if (forward.Length() < 0.1f) return;
            forward.Normalize();
            DrawLine(hit + new Vector3(0, 0, 0.2f), hit + forward * 10f + new Vector3(0, 0, 0.2f), Color.Blue);
            Vector3 right = Vector3.Cross(forward, Vector3.WorldDown);
            DrawLine(hit + right * _pathHalfWidthMetres + new Vector3(0, 0, 0.05f), hit - right * _pathHalfWidthMetres + new Vector3(0, 0, 0.05f), Color.Blue);
        }

        // The author's handles: one marker per anchor plus a 3 m needle for its frozen
        // direction — the lattice nodes stay white, anchors are orange. Culled to the draw
        // range, the dragged anchor excepted.
        void DrawV2Anchors()
        {
            Vector3 cam = GameplayCamera.Position;
            for (int k = 0; k < _v2Anchors.Count; k++)
            {
                bool held = k == _v2DragAnchor;
                Vector3 a = _v2Anchors[k] + new Vector3(0, 0, 0.5f);
                if (!held && a.DistanceTo(cam) > V2ViewRangeMeters) continue;   // the held one is always shown
                World.DrawMarker(MarkerType.DebugSphere, a, Vector3.Zero, Vector3.Zero, new Vector3(0.4f, 0.4f, 0.4f), held ? Color.Red : Color.Orange);
                DrawLine(a, a + _v2AnchorDirs[k] * 3f, held ? Color.Red : Color.Orange);
            }
        }

        // WIDTH — the authored fact the preview never showed (his catch 2026-12-02: the apexes
        // arrived, the road's width did not). Same idiom as the V1 editor's ladder, kept because
        // it reads at a glance: two edge lines offset by the node's half width, plus a cross-bar
        // and two dots every few nodes. Cool blue, so it can never be mistaken for the white
        // spine, the yellow draft span, the orange anchors or the magenta corner grade.
        // Culled closer than the spine: this is two lines per node, and width is a close-up read.
        const float V2WidthRangeMeters = 120f;
        const int V2WidthBarStride = 10;
        static readonly Color V2WidthColor = Color.FromArgb(170, 80, 170, 255);

        void DrawV2WidthRibbon()
        {
            int count = RouteNodes.Count;
            if (count < 2) return;

            Vector3 cam = GameplayCamera.Position;
            Vector3 lift = new Vector3(0, 0, 0.15f);

            for (int i = 0; i + 1 < count; i++)
            {
                Vector3 a = RouteNodes[i];
                Vector3 b = RouteNodes[i + 1];
                if (a.DistanceTo(cam) > V2WidthRangeMeters && b.DistanceTo(cam) > V2WidthRangeMeters) continue;

                Vector3 leftA = V2LeftOf(i) * V2HalfWidthAt(i);
                Vector3 leftB = V2LeftOf(i + 1) * V2HalfWidthAt(i + 1);
                DrawLine(a + leftA + lift, b + leftB + lift, V2WidthColor);
                DrawLine(a - leftA + lift, b - leftB + lift, V2WidthColor);

                if (i % V2WidthBarStride == 0)
                {
                    Vector3 l = a + leftA + lift;
                    Vector3 r = a - leftA + lift;
                    DrawLine(l, r, V2WidthColor);
                    World.DrawMarker(MarkerType.DebugSphere, l, Vector3.Zero, Vector3.Zero, new Vector3(0.15f, 0.15f, 0.15f), V2WidthColor);
                    World.DrawMarker(MarkerType.DebugSphere, r, Vector3.Zero, Vector3.Zero, new Vector3(0.15f, 0.15f, 0.15f), V2WidthColor);
                }
            }
        }

        float V2HalfWidthAt(int node)
        {
            float width;
            return NodeHalfWidths.TryGetValue(node, out width) ? width : _pathHalfWidthMetres;
        }

        // Horizontal left of the lattice, taken from the node's neighbours: a one-sided
        // difference flips sides at a span join, which would fold the ribbon onto itself.
        Vector3 V2LeftOf(int node)
        {
            int count = RouteNodes.Count;
            if (count < 2) return Vector3.Zero;
            int before = node > 0 ? node - 1 : count - 1;
            int after = node + 1 < count ? node + 1 : 0;
            Vector3 dir = RouteNodes[after] - RouteNodes[before];
            dir.Z = 0f;
            if (dir.LengthSquared() < 0.0001f) return Vector3.Zero;
            return Vector3.Cross(Vector3.WorldUp, dir.Normalized);
        }

        // The whole-route overview: a white line through every committed node (global
        // shape at any distance), plus small spheres on the exact nodes — culled to the
        // camera range, because the per-frame marker budget cannot carry a whole route
        // of spheres. Yellow stays exclusive to the live span.
        void DrawV2RouteSpine()
        {
            Vector3 cam = GameplayCamera.Position;
            for (int i = 0; i + 1 < RouteNodes.Count; i++)
            {
                Vector3 a = RouteNodes[i];
                Vector3 b = RouteNodes[i + 1];
                if (a.DistanceTo(cam) > V2ViewRangeMeters && b.DistanceTo(cam) > V2ViewRangeMeters) continue;
                DrawLine(a + new Vector3(0, 0, 0.2f), b + new Vector3(0, 0, 0.2f), Color.White);
            }

            for (int i = 0; i < RouteNodes.Count; i += 2)   // every other node: pitch stays readable, half the markers
            {
                Vector3 n = RouteNodes[i] + new Vector3(0, 0, 0.2f);
                if (n.DistanceTo(cam) > V2SpineRangeMeters) continue;
                World.DrawMarker(MarkerType.DebugSphere, n, Vector3.Zero, Vector3.Zero, new Vector3(0.12f, 0.12f, 0.12f), Color.White);
            }
        }

        // The apex overlay (his spec 2026-12-02). Everything here is drawn from the PARITY table,
        // so it is what racing will compute; the drawn lattice stays raycast-snapped. Nearby only.
        //   magenta segments = corner-grade curvature by the detector's own threshold
        //   ring + chevron   = the race's own apex marker
        //   green/yellow/red = the corner's start, apex and end crossing lines
        //   "120 r"          = the radius the race HUD would show
        void DrawV2ApexOverlay()
        {
            if (_v2DragAnchor >= 0) return;             // the table is stale mid-drag
            if (_v2CornerPoints.Count == 0) return;

            Vector3 cam = GameplayCamera.Position;

            for (int i = 0; i + 1 < _v2CornerPoints.Count; i++)
            {
                if (_v2CornerPoints[i].SweepCurveRadius >= CornerCeilingMeters) continue;
                Vector3 a = _v2CornerPoints[i].Position + new Vector3(0, 0, 0.25f);
                Vector3 b = _v2CornerPoints[i + 1].Position + new Vector3(0, 0, 0.25f);
                if (a.DistanceTo(cam) > V2ViewRangeMeters && b.DistanceTo(cam) > V2ViewRangeMeters) continue;
                DrawLine(a, b, Color.Magenta);
            }

            if (_v2Corners.Count == 0) return;

            TrackVisuals.DrawCornerCheckpoints(cam, V2ViewRangeMeters, _v2Corners, _v2CornerPoints, _v2ParityIsPointToPoint);
            TrackVisuals.DrawCornerRegions(cam, V2ViewRangeMeters, _v2Corners, _v2CornerPoints);

            for (int i = 0; i < _v2Corners.Count; i++)
            {
                CornerPoint corner = _v2Corners[i];
                if (corner.Node < 0 || corner.Node >= _v2CornerPoints.Count) continue;
                if (float.IsNaN(corner.DetectedRadius) || float.IsInfinity(corner.DetectedRadius)) continue;
                Vector3 at = _v2CornerPoints[corner.Node].Position;
                if (at.DistanceTo(cam) > V2ViewRangeMeters) continue;
                DrawText(at + new Vector3(0, 0, 3.5f), ((int)Math.Round(corner.DetectedRadius)).ToString() + " r", Color.White, 0.5f);
            }
        }

        void DrawV2SpanPreview(BiarcSpan span, bool refused, Vector3 hit)
        {
            if (refused)
            {
                Vector3 last = _v2Anchors[_v2Anchors.Count - 1];
                DrawLine(last + new Vector3(0, 0, 0.2f), hit + new Vector3(0, 0, 0.2f), Color.Red);
                return;
            }
            Color col = span.Status == BiarcSpanStatus.Straight ? Color.LightBlue : Color.Yellow;
            DrawV2BufferLines(_v2SpanNodes, span.NodeCount, col);
        }
    }
}
