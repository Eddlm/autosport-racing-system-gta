// V2 track creator: biarc spans from sparse anchors (docs/working/TRACK-CREATOR-V2-PLAN.md).
// Stage 1 draft: place anchors, see one biarc, apply to the node lattice. No save, no
// format, no load — his drives tune the feel (apply rhythm, controls, direction rule).
// Laws: start line = first straight along camera forward (ruling 18); anchor direction
// synthesized from point geometry, frozen at apply (D4); node Z interpolated along the
// biarc between raycast anchor Zs (D1); single-span apply (D2); even 10-interval
// redivision — the lattice is the law, the metre is emergent.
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

        // V2 author state: anchors + their frozen directions. Anchor k = RouteNodes[10k]
        // (index-stable lattice); spans append nodes 10k+1..10k+10 on commit.
        List<Vector3> _v2Anchors = new List<Vector3>();
        List<Vector3> _v2AnchorDirs = new List<Vector3>();
        Vector3[] _v2SpanNodes = new Vector3[BiarcGenerator.Intervals + 1];
        Vector3[] _v2SpanNodesB = new Vector3[BiarcGenerator.Intervals + 1];

        // Stage 2 knobs (drive-tuned constants; ini KeySpecs once values settle).
        const float V2GrabRadius = 3f;        // metres, XY — click within this of an anchor grabs it
        const float V2MinSpanMeters = 4f;    // pitch floor — applies shorter than this refuse
        const float V2DragCommitEpsilon = 0.01f; // metres — a grab released under this moves nothing

        // Drag state (D3 + Stage 2 rulings: directions FROZEN during a drag, exactly the
        // two flanking spans regenerate, no apex rebuild ever).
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
            _v2DragAnchor = -1;
            _v2CircuitClosed = false;
            TrackLoader.ClearRouteInfo();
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

            // lattice invariant: anchor k = node 10k, so RouteNodes.Count = (anchors-1)*10+1.
            // A race or track load that replaced RouteNodes mid-draft breaks it — leave the
            // loaded route alone and exit V2 editing instead of appending to a foreign lattice.
            if (_v2Anchors.Count > 0 && RouteNodes.Count != (_v2Anchors.Count - 1) * BiarcGenerator.Intervals + 1)
            {
                Log(LogImportance.Error, "V2 creator: the route changed underneath the draft (loaded track or race), so V2 editing ended.");
                _v2Anchors.Clear();
                _v2AnchorDirs.Clear();
                _v2DragAnchor = -1;
                _v2CircuitClosed = false;
                _v2RouteEditorActive = false;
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

            if (_v2CircuitClosed)
            {
                DisplayHelpTextThisFrame("V2 circuit ~g~closed~w~. Hold ~b~Attack~w~ on a sphere to drag it — dragging the start moves the seam too. ~b~Aim~w~ removes the closing span.");
                if (Game.IsControlJustPressed(2, Control.Aim)) UndoV2Closure();
                return;
            }

            // closure zone: aim within one span of the start offers the closing arc —
            // but only once a real span exists (>= 3 anchors), so the disc never covers
            // the first turn's aiming area
            float closeX = ray.HitCoords.X - _v2Anchors[0].X;
            float closeY = ray.HitCoords.Y - _v2Anchors[0].Y;
            bool closureZone = _v2Anchors.Count >= 3
                && (closeX * closeX + closeY * closeY) < V2ClosureRadius * V2ClosureRadius;

            if (closureZone)
            {
                Vector3 closeFrom = _v2Anchors[_v2Anchors.Count - 1];
                Vector3 closeFromDir = _v2AnchorDirs[_v2AnchorDirs.Count - 1];
                BiarcSpan closing = BiarcGenerator.Solve(closeFrom, closeFromDir, _v2Anchors[0], _v2AnchorDirs[0], _v2SpanNodes);
                bool closingRefused = V2Refused(closing);
                DrawV2BufferLines(_v2SpanNodes, closingRefused ? Color.Red : Color.Green);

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
                    if (closingChord < V2MinSpanMeters)
                    {
                        UI.Notify("~r~V2 closure too short: " + closingChord.ToString("0.0") + " m — drag an anchor further out first.");
                        return;
                    }
                    CommitV2Closure(closing);
                }
                return;
            }

            DisplayHelpTextThisFrame(_v2Anchors.Count == 2
                ? "V2 creator: aim where the next ~b~anchor~w~ goes, press ~b~Attack~w~ to apply one span. ~n~Hold ~b~Attack~w~ on a sphere to drag it. ~b~Aim~w~ deletes the last span."
                : "V2 creator: ~b~Attack~w~ applies the shown span. ~n~Hold ~b~Attack~w~ on a sphere to drag it. ~b~Aim~w~ deletes the last span.");

            if (Game.IsControlJustPressed(2, Control.Aim)) { UndoV2Span(); return; }

            Vector3 lastAnchor = _v2Anchors[_v2Anchors.Count - 1];
            Vector3 lastDir = _v2AnchorDirs[_v2AnchorDirs.Count - 1];
            // Constant-arc law (the S-bisector fix): a single circular arc's chord bisects
            // its tangents, so the new anchor's direction = the arrival direction reflected
            // about the chord. Both half-arcs then carry equal sweep — a constant, monotone
            // turn. Pure point geometry (D4), creation only: a DRAG freezes directions
            // (ruling 12 — the reflection is a chained recurrence and would wobble the tail).
            Vector3 chordDir = (ray.HitCoords - lastAnchor).Normalized;
            Vector3 newDir = (2f * Vector3.Dot(lastDir, chordDir) * chordDir) - lastDir;

            BiarcSpan span = BiarcGenerator.Solve(lastAnchor, lastDir, ray.HitCoords, newDir, _v2SpanNodes);
            bool refused = span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint
                        || span.Status == BiarcSpanStatus.RefusedBadBuffer;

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
                float dx = _v2Anchors[k].X - hit.X;
                float dy = _v2Anchors[k].Y - hit.Y;
                float dist = (float)Math.Sqrt(dx * dx + dy * dy);
                if (dist < bestDist) { bestDist = dist; best = k; }
            }
            return best;
        }

        static bool V2Refused(BiarcSpan span)
        {
            return span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint || span.Status == BiarcSpanStatus.RefusedBadBuffer;
        }

        void StartV2Drag(int k)
        {
            _v2DragAnchor = k;
            _v2DragOriginalPos = _v2Anchors[k];
            _v2DragOriginalDir = _v2AnchorDirs[k];
        }

        // Live drag: the anchor follows the ground hit while Attack is held; the two
        // flanking spans re-solve every frame into the preview buffers. The DRAGGED
        // anchor's direction re-derives live by the creation law (reflection of the
        // previous anchor's frozen direction about the new chord) so the inbound span
        // stays a constant arc — his drive verdict 2026-12-01, amending the pure freeze.
        // Neighbours' directions stay frozen (moving them would break G1 with the span
        // behind and cascade). No apex rebuild ever; preview uses interpolated Z only —
        // snapping happens once, on commit.
        void UpdateV2Drag(Vector3 target)
        {
            int k = _v2DragAnchor;
            _v2Anchors[k] = target;

            if (k >= 1)
            {
                Vector3 chordDir = (_v2Anchors[k] - _v2Anchors[k - 1]).Normalized;
                _v2AnchorDirs[k] = (2f * Vector3.Dot(_v2AnchorDirs[k - 1], chordDir) * chordDir) - _v2AnchorDirs[k - 1];
            }   // anchor 0 keeps its camera-forward law — no previous anchor to reflect from

            bool okA = true, okB = true;
            if (k >= 1)
                okA = !V2Refused(BiarcGenerator.Solve(_v2Anchors[k - 1], _v2AnchorDirs[k - 1], _v2Anchors[k], _v2AnchorDirs[k], _v2SpanNodes));
            if (k + 1 < _v2Anchors.Count)
                okB = !V2Refused(BiarcGenerator.Solve(_v2Anchors[k], _v2AnchorDirs[k], _v2Anchors[k + 1], _v2AnchorDirs[k + 1], _v2SpanNodesB));

            // dragging the start anchor on a closed circuit moves the seam: the phantom
            // mirrors anchor 0 live and the closing span previews in the free inbound buffer
            bool okC = true;
            if (k == 0 && _v2CircuitClosed)
            {
                int last = _v2Anchors.Count - 1;
                _v2Anchors[last] = _v2Anchors[0];
                _v2AnchorDirs[last] = _v2AnchorDirs[0];
                okC = !V2Refused(BiarcGenerator.Solve(_v2Anchors[last - 1], _v2AnchorDirs[last - 1], _v2Anchors[last], _v2AnchorDirs[last], _v2SpanNodes));
            }

            DrawV2Anchors();
            DrawV2RouteSpine();
            if (k >= 1) DrawV2BufferLines(_v2SpanNodes, okA ? Color.Yellow : Color.Red);
            if (k + 1 < _v2Anchors.Count) DrawV2BufferLines(_v2SpanNodesB, okB ? Color.Yellow : Color.Red);
            if (k == 0 && _v2CircuitClosed) DrawV2BufferLines(_v2SpanNodes, okC ? Color.Yellow : Color.Red);

            // release edge, with the lost-edge watchdog: if the release frame was consumed
            // (frame hitch, press-and-release in one sample) Attack reads as not pressed —
            // end the drag on that signal too, or the anchor tracks the crosshair forever
            if (Game.IsControlJustReleased(2, Control.Attack) || !Game.IsControlPressed(2, Control.Attack))
                EndV2Drag();
        }

        // Release: evaluate everything, THEN write — a lattice node is never touched unless
        // both flanking spans solve. Boundary nodes are never rewritten (anchors own them):
        // the inbound write covers nodes 1..10 (node 10k IS the dragged anchor), the outbound
        // write stops at node 9 (node 10(k+1) belongs to the untouched anchor k+1).
        void EndV2Drag()
        {
            int k = _v2DragAnchor;
            _v2DragAnchor = -1;
            if (k < 0) return;

            float moved = _v2Anchors[k].DistanceTo(_v2DragOriginalPos);
            if (moved < V2DragCommitEpsilon)
            {
                _v2Anchors[k] = _v2DragOriginalPos;
                _v2AnchorDirs[k] = _v2DragOriginalDir;
                return;
            }

            // both flanking spans re-solved from the final state, checked before any write;
            // on a closed circuit a start-anchor drag also re-checks the closing span
            bool okA = true, okB = true;
            if (k >= 1)
                okA = !V2Refused(BiarcGenerator.Solve(_v2Anchors[k - 1], _v2AnchorDirs[k - 1], _v2Anchors[k], _v2AnchorDirs[k], _v2SpanNodes));
            if (k + 1 < _v2Anchors.Count)
                okB = !V2Refused(BiarcGenerator.Solve(_v2Anchors[k], _v2AnchorDirs[k], _v2Anchors[k + 1], _v2AnchorDirs[k + 1], _v2SpanNodesB));
            bool okC = true;
            if (k == 0 && _v2CircuitClosed)
            {
                int last = _v2Anchors.Count - 1;
                _v2Anchors[last] = _v2Anchors[0];
                _v2AnchorDirs[last] = _v2AnchorDirs[0];
                okC = !V2Refused(BiarcGenerator.Solve(_v2Anchors[last - 1], _v2AnchorDirs[last - 1], _v2Anchors[last], _v2AnchorDirs[last], _v2SpanNodesB));
            }
            if (!okA || !okB || !okC)
            {
                UI.Notify("~r~V2 drag refused: the moved anchor breaks a flanking span — it snapped back.");
                Log(LogImportance.Info, "V2 drag refused at release (anchor " + k + " moved " + moved.ToString("0.0") + " m) — reverted.");
                _v2Anchors[k] = _v2DragOriginalPos;
                _v2AnchorDirs[k] = _v2DragOriginalDir;
                if (k == 0 && _v2CircuitClosed)
                {
                    int last = _v2Anchors.Count - 1;
                    _v2Anchors[last] = _v2Anchors[0];
                    _v2AnchorDirs[last] = _v2AnchorDirs[0];
                }
                return;
            }

            if (k >= 1)
            {
                SnapV2BufferRange(_v2SpanNodes, 1, BiarcGenerator.Intervals);
                _v2Anchors[k] = _v2SpanNodes[BiarcGenerator.Intervals];   // the dragged anchor snaps with its inbound span
                WriteV2SpanNodes((k - 1) * BiarcGenerator.Intervals, _v2SpanNodes, BiarcGenerator.Intervals);
            }
            else
            {
                // the start anchor owns no inbound span: snap the anchor itself
                if (!Game.IsControlPressed(2, Control.Sprint))
                {
                    RaycastResult toGround = World.Raycast(_v2Anchors[0] + new Vector3(0, 0, 2f), _v2Anchors[0] + (Vector3.WorldDown * 30f), IntersectOptions.Map);
                    if (toGround.DitHitAnything) _v2Anchors[0] = new Vector3(_v2Anchors[0].X, _v2Anchors[0].Y, toGround.HitCoords.Z);
                }
                RouteNodes[0] = _v2Anchors[0];   // anchor 0 owns lattice node 0

                if (_v2CircuitClosed)
                {
                    // the seam moves with the start anchor: phantom mirrors it, the closing
                    // span re-solves and its nodes are rewritten (nodes 1..9; the seam node
                    // itself is pinned to the anchor, never snapped)
                    int last = _v2Anchors.Count - 1;
                    _v2Anchors[last] = _v2Anchors[0];
                    _v2AnchorDirs[last] = _v2AnchorDirs[0];
                    BiarcSpan closing = BiarcGenerator.Solve(_v2Anchors[last - 1], _v2AnchorDirs[last - 1], _v2Anchors[last], _v2AnchorDirs[last], _v2SpanNodesB);
                    SnapV2BufferRange(_v2SpanNodesB, 1, BiarcGenerator.Intervals - 1);
                    WriteV2SpanNodes((last - 1) * BiarcGenerator.Intervals, _v2SpanNodesB, BiarcGenerator.Intervals - 1);
                    RouteNodes[RouteNodes.Count - 1] = _v2Anchors[0];   // the phantom's seam node
                    LogV2Span(closing, "closure seam (start drag)");
                }
            }
            if (k + 1 < _v2Anchors.Count)
            {
                // anchor k's Z may have moved in the inbound snap — re-solve the outbound
                // span from the committed anchor so both spans carry exact Zs; node 10 is
                // anchor k+1's own boundary node and is deliberately NOT written
                BiarcSpan spanB = BiarcGenerator.Solve(_v2Anchors[k], _v2AnchorDirs[k], _v2Anchors[k + 1], _v2AnchorDirs[k + 1], _v2SpanNodesB);
                SnapV2BufferRange(_v2SpanNodesB, 1, BiarcGenerator.Intervals - 1);
                WriteV2SpanNodes(k * BiarcGenerator.Intervals, _v2SpanNodesB, BiarcGenerator.Intervals - 1);
            }
            Log(LogImportance.Info, "V2 drag: anchor " + k + " moved " + moved.ToString("0.0") + " m, flanking spans regenerated.");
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

        // Write nodes 1..lastNode of a solved span buffer into the lattice starting at base
        // (base = 10*(span start anchor)). Node 0 is the previous span's node 10 — never
        // rewritten, so anchors and their lattice nodes cannot desync by float rounding.
        // lastNode < Intervals on an outbound span: the far boundary node belongs to the
        // untouched anchor and stays put.
        void WriteV2SpanNodes(int spanBase, Vector3[] buffer, int lastNode)
        {
            for (int i = 1; i <= lastNode; i++)
            {
                int index = spanBase + i;
                if (index < 0 || index >= RouteNodes.Count) { Log(LogImportance.Error, "V2 drag: node write out of bounds (" + index + ")."); return; }
                RouteNodes[index] = buffer[i];
            }
        }

        void DrawV2BufferLines(Vector3[] buffer, Color col)
        {
            for (int i = 0; i < BiarcGenerator.Intervals; i++)
            {
                DrawLine(buffer[i] + new Vector3(0, 0, 0.2f), buffer[i + 1] + new Vector3(0, 0, 0.2f), col);
            }
        }

        // Ground-snap pass (the creation-time law): each committed node raycasts to the map,
        // exactly V1's GenerateBezier snap. Holding Sprint skips it — V1's deliberate
        // interpolated mode for noisy terrain and jumps.
        void SnapV2NodesToGround()
        {
            if (Game.IsControlPressed(2, Control.Sprint)) return;
            for (int i = 0; i <= BiarcGenerator.Intervals; i++)
            {
                Vector3 node = _v2SpanNodes[i];
                RaycastResult toGround = World.Raycast(node + new Vector3(0, 0, 2f), node + (Vector3.WorldDown * 30f), IntersectOptions.Map);
                if (toGround.DitHitAnything) _v2SpanNodes[i] = new Vector3(node.X, node.Y, toGround.HitCoords.Z);
            }
        }

        // Ruling 18: the start line IS the first biarc — a 10-node straight along the
        // camera forward, dissolving V1's 1 m direction stub. Two anchors, one span.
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
            if (span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint || span.Status == BiarcSpanStatus.RefusedBadBuffer)
            {
                UI.Notify("~r~V2 start refused: " + span.RefuseReason);
                _v2Anchors.Clear(); _v2AnchorDirs.Clear();
                return;
            }

            SnapV2NodesToGround();
            _v2Anchors[1] = _v2SpanNodes[BiarcGenerator.Intervals];   // the far end snaps with its span

            for (int i = 0; i <= BiarcGenerator.Intervals; i++)
            {
                RouteNodes.Add(_v2SpanNodes[i]);
                NodeHalfWidths[RouteNodes.Count - 1] = _pathHalfWidthMetres;
            }
            LogV2Span(span, "start straight");
        }

        void CommitV2Span(Vector3 newDir, BiarcSpan span)
        {
            SnapV2NodesToGround();
            for (int i = 1; i <= BiarcGenerator.Intervals; i++)   // node 0 is the last anchor, already on the lattice
            {
                RouteNodes.Add(_v2SpanNodes[i]);
                NodeHalfWidths[RouteNodes.Count - 1] = _pathHalfWidthMetres;
            }
            _v2Anchors.Add(_v2SpanNodes[BiarcGenerator.Intervals]);
            _v2AnchorDirs.Add(newDir);
            LogV2Span(span, "apply");
        }

        // Closure commit: NOT CommitV2Span — the phantom anchor is anchor 0's twin, the
        // seam node is pinned to anchor 0 (never ground-snapped; under bridges the snap
        // could land metres off), and the closing span arrives along dir_0 for a G1 seam.
        void CommitV2Closure(BiarcSpan closing)
        {
            _v2Anchors.Add(_v2Anchors[0]);
            _v2AnchorDirs.Add(_v2AnchorDirs[0]);

            SnapV2NodesToGround();
            _v2SpanNodes[BiarcGenerator.Intervals] = _v2Anchors[0];   // pin the seam node to the start anchor

            for (int i = 1; i <= BiarcGenerator.Intervals; i++)
            {
                RouteNodes.Add(_v2SpanNodes[i]);
                NodeHalfWidths[RouteNodes.Count - 1] = _pathHalfWidthMetres;
            }
            _v2CircuitClosed = true;
            LogV2Span(closing, "circuit closure");
            UI.Notify("~g~V2 circuit closed~w~: the ring is sealed at the start line.");
        }

        // Aim on a closed circuit removes the closing span and the phantom anchor —
        // the route reopens exactly where it was.
        void UndoV2Closure()
        {
            for (int i = 0; i < BiarcGenerator.Intervals; i++)
            {
                RouteNodes.RemoveAt(RouteNodes.Count - 1);
                NodeHalfWidths.Remove(RouteNodes.Count);
            }
            _v2Anchors.RemoveAt(_v2Anchors.Count - 1);
            _v2AnchorDirs.RemoveAt(_v2AnchorDirs.Count - 1);
            _v2CircuitClosed = false;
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
                return;
            }
            for (int i = 0; i < BiarcGenerator.Intervals; i++)
            {
                RouteNodes.RemoveAt(RouteNodes.Count - 1);
                NodeHalfWidths.Remove(RouteNodes.Count);
            }
            _v2Anchors.RemoveAt(_v2Anchors.Count - 1);
            _v2AnchorDirs.RemoveAt(_v2AnchorDirs.Count - 1);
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
        // direction — the lattice nodes stay blue, anchors are orange. Cost grows with
        // anchor count; if it ever shows, cull by camera distance (draft routes are short).
        void DrawV2Anchors()
        {
            for (int k = 0; k < _v2Anchors.Count; k++)
            {
                bool held = k == _v2DragAnchor;
                Vector3 a = _v2Anchors[k] + new Vector3(0, 0, 0.5f);
                World.DrawMarker(MarkerType.DebugSphere, a, Vector3.Zero, Vector3.Zero, new Vector3(0.4f, 0.4f, 0.4f), held ? Color.Red : Color.Orange);
                DrawLine(a, a + _v2AnchorDirs[k] * 3f, held ? Color.Red : Color.Orange);
            }
        }

        // The whole-route overview: a white line through every committed node (global
        // shape at any distance), plus small spheres on the exact nodes — culled to the
        // camera range, because the per-frame marker budget cannot carry a whole route
        // of spheres. Yellow stays exclusive to the live span.
        void DrawV2RouteSpine()
        {
            for (int i = 0; i + 1 < RouteNodes.Count; i++)
            {
                DrawLine(RouteNodes[i] + new Vector3(0, 0, 0.2f), RouteNodes[i + 1] + new Vector3(0, 0, 0.2f), Color.White);
            }

            Vector3 cam = GameplayCamera.Position;
            for (int i = 0; i < RouteNodes.Count; i++)
            {
                Vector3 n = RouteNodes[i] + new Vector3(0, 0, 0.2f);
                if (n.DistanceTo(cam) > 150f) continue;
                World.DrawMarker(MarkerType.DebugSphere, n, Vector3.Zero, Vector3.Zero, new Vector3(0.12f, 0.12f, 0.12f), Color.White);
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
            for (int i = 0; i < BiarcGenerator.Intervals; i++)
            {
                DrawLine(_v2SpanNodes[i] + new Vector3(0, 0, 0.2f), _v2SpanNodes[i + 1] + new Vector3(0, 0, 0.2f), col);
            }
        }
    }
}
