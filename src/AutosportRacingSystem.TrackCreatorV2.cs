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
            TrackLoader.ClearRouteInfo();
            _v2RouteEditorActive = true;
            if (!_freeCam.IsActive) _freeCam.Toggle();
        }

        void HandleTrackCreatorV2()
        {
            if (!_freeCam.IsActive) return;

            // lattice invariant: anchor k = node 10k, so RouteNodes.Count = (anchors-1)*10+1.
            // A race or track load that replaced RouteNodes mid-draft breaks it — leave the
            // loaded route alone and exit V2 editing instead of appending to a foreign lattice.
            if (_v2Anchors.Count > 0 && RouteNodes.Count != (_v2Anchors.Count - 1) * BiarcGenerator.Intervals + 1)
            {
                Log(LogImportance.Error, "V2 creator: the route changed underneath the draft (loaded track or race), so V2 editing ended.");
                _v2Anchors.Clear();
                _v2AnchorDirs.Clear();
                _v2RouteEditorActive = false;
                return;
            }

            if (Game.IsControlJustPressed(2, Control.NextWeapon)) _pathHalfWidthMetres--;
            if (Game.IsControlJustPressed(2, Control.PrevWeapon)) _pathHalfWidthMetres++;
            if (_pathHalfWidthMetres < 1) _pathHalfWidthMetres = 1;

            RaycastResult ray = World.Raycast(GameplayCamera.Position, GameplayCamera.Position + (GameplayCamera.Direction.Normalized * 100), IntersectOptions.Everything);
            if (!ray.DitHitAnything) return;

            if (_v2Anchors.Count == 0)
            {
                DisplayHelpTextThisFrame("Place the ~b~Start Line~w~: a 10-node straight along the camera. ~n~Aim at the ground and press ~b~Attack~w~.");
                DrawV2StartPreview(ray.HitCoords);
                if (Game.IsControlJustPressed(2, Control.Attack)) PlaceV2Start(ray.HitCoords);
                return;
            }

            DrawV2Anchors();

            DisplayHelpTextThisFrame(_v2Anchors.Count == 2
                ? "V2 creator: aim where the next ~b~anchor~w~ goes, press ~b~Attack~w~ to apply one span. ~n~~b~Aim~w~ deletes the last span."
                : "V2 creator: ~b~Attack~w~ applies the shown span. ~n~~b~Aim~w~ deletes the last span.");

            if (Game.IsControlJustPressed(2, Control.Aim)) { UndoV2Span(); return; }

            Vector3 lastAnchor = _v2Anchors[_v2Anchors.Count - 1];
            Vector3 lastDir = _v2AnchorDirs[_v2AnchorDirs.Count - 1];
            // Constant-arc law (the S-bisector fix): a single circular arc's chord bisects
            // its tangents, so the new anchor's direction = the arrival direction reflected
            // about the chord. Both half-arcs then carry equal sweep — a constant, monotone
            // turn. Still pure point geometry (D4) and drag-safe: it re-derives from
            // positions at edit time. Direction Z carries the point-geometry slope (D1).
            Vector3 chordDir = (ray.HitCoords - lastAnchor).Normalized;
            Vector3 newDir = (2f * Vector3.Dot(lastDir, chordDir) * chordDir) - lastDir;

            BiarcSpan span = BiarcGenerator.Solve(lastAnchor, lastDir, ray.HitCoords, newDir, _v2SpanNodes);
            bool refused = span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint
                        || span.Status == BiarcSpanStatus.RefusedBadBuffer;

            DrawV2SpanPreview(span, refused, ray.HitCoords);

            if (Game.IsControlJustPressed(2, Control.Attack))
            {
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
                Vector3 a = _v2Anchors[k] + new Vector3(0, 0, 0.5f);
                World.DrawMarker(MarkerType.DebugSphere, a, Vector3.Zero, Vector3.Zero, new Vector3(0.4f, 0.4f, 0.4f), Color.Orange);
                DrawLine(a, a + _v2AnchorDirs[k] * 3f, Color.Orange);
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
