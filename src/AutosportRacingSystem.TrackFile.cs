// Track file IO: reading and writing the track xml and its metadata.
using GTA;
using GTA.Math;
using GTA.Native;
using System;
using System.Collections.Generic;
using System.IO;
using System.Xml;

namespace ARS
{

    public partial class ARS
    {

        static int NearestRouteNode(Vector3 pos, out float distance)
        {
            int nearest = 0;
            distance = float.MaxValue;
            for (int i = 0; i < RouteNodes.Count; i++)
            {
                float d = pos.DistanceTo(RouteNodes[i]);
                if (d < distance) { distance = d; nearest = i; }
            }
            return nearest;
        }

        public void SaveRoute(string filename)
        {
            if (_v2RouteEditorActive) { SaveRouteV2(filename); return; }
            SaveRouteV1(filename);
        }

        // V2 save: the file stores the AUTHOR'S INTENT only — anchors with their frozen
        // directions and per-anchor width. The node lattice is never written; it derives
        // on load through ExpandRoute, the same generator the creator commits with.
        // Root attr Version="2" is the contract: an older parser refuses it instead of
        // reading anchors as dense nodes.
        void SaveRouteV2(string filename)
        {
            if (_v2Anchors.Count < 2 || _v2SpanCounts.Count == 0)
            {
                UI.Notify("~r~Nothing to save: the V2 route has no spans yet.");
                return;
            }

            // A point-to-point route's route-info end bands are 50 nodes each, so only
            // (nodes - 100) interior nodes ever get geometry — at 150 nodes that is 49,
            // one short of the 50 the comment promises. Require 151 so the promise holds.
            // A circuit wraps for geometry, but still needs 50 nodes to seat a grid
            // (BuildCircuitGrid gives slots-3 opponents; under ~40 nodes it is empty).
            if (!_v2CircuitClosed && RouteNodes.Count < 151)
            {
                UI.Notify("~r~V2 sprint too short: " + RouteNodes.Count + " m. A point-to-point route needs 151 m or more — extend it, or close the circuit.");
                Log(LogImportance.Info, "V2 save refused: point-to-point route has " + RouteNodes.Count + " nodes; the route-info end bands leave fewer than 50 geometry nodes under 151.");
                return;
            }
            if (_v2CircuitClosed && RouteNodes.Count < 50)
            {
                UI.Notify("~r~V2 circuit too short: " + RouteNodes.Count + " m. A circuit needs 50 m or more to seat a grid.");
                Log(LogImportance.Info, "V2 save refused: circuit has " + RouteNodes.Count + " nodes; under 50 the grid yields no opponents.");
                return;
            }

            // The table the save-time proof compares against must describe the anchors being
            // written. A save can land mid-drag, where _v2Anchors has already moved but the
            // last commit's table has not — refresh first, or the proof reports a MISMATCH
            // for a route that is fine.
            RebuildV2ApexPass();
            // If the QUANTISED anchors will not expand, the file about to be written will not
            // load — a span can sit a fraction of a millimetre above the length floor and fall
            // under it once rounded. Say it at save time, not at the next launch.
            if (_v2ParitySignature == null)
                Log(LogImportance.Error, "V2 save warning: the written anchors did not expand at save time, so this file may not load. Lengthen the short span or nudge an anchor.");

            if (filename == null || filename == "") filename = World.GetStreetName(_v2Anchors[0]);

            foreach (char invalid in Path.GetInvalidFileNameChars()) filename = filename.Replace(invalid, '_');
            filename = filename.Trim();
            if (filename == "") filename = "New Track";
            if (File.Exists(ScriptsFolder + @"\Tracks\" + filename + ".xml"))
            {
                DateTime today = DateTime.Now;
                filename += " (" + today.Year + today.Month + today.Day + today.Hour + today.Minute + today.Second + ")";
            }

            XmlDocument document = new XmlDocument();
            XmlElement element = document.CreateElement("Data");
            XmlAttribute version = document.CreateAttribute("Version");
            version.InnerText = "3";
            element.Attributes.Append(version);
            document.AppendChild(element);

            XmlElement name = document.CreateElement("Name");
            name.InnerText = filename;
            element.AppendChild(name);

            UI.ShowSubtitle("Write any tags you want for this track, separated by spaces. Example: rally long");
            XmlElement tags = document.CreateElement("Tags");
            XmlElement tag = document.CreateElement("Tag");
            tag.InnerText = World.GetStreetName(_v2Anchors[0]);
            tags.AppendChild(tag);
            tag = document.CreateElement("Tag");
            tag.InnerText = World.GetZoneName(_v2Anchors[0]).Replace(" ", "");
            tags.AppendChild(tag);

            string userTags = Game.GetUserInput(32);
            if (userTags != "")
            {
                foreach (string s in userTags.Split(' '))
                {
                    if (s.Trim() == "") continue;
                    tag = document.CreateElement("Tag");
                    tag.InnerText = s;
                    tags.AppendChild(tag);
                }
            }
            element.AppendChild(tags);

            XmlElement route = document.CreateElement("Route");
            XmlElement objects = document.CreateElement("Objects");

            // one Anchor per stored anchor, including the closing phantom: its position
            // equals anchor 0 and its direction equals dir 0, which is exactly the seam.
            for (int a = 0; a < _v2Anchors.Count; a++)
            {
                XmlElement p = document.CreateElement("Anchor");
                AppendV2Number(document, p, "X", _v2Anchors[a].X, 4);
                AppendV2Number(document, p, "Y", _v2Anchors[a].Y, 4);
                AppendV2Number(document, p, "Z", _v2Anchors[a].Z, 4);
                AppendV2Number(document, p, "DirX", _v2AnchorDirs[a].X, 6);
                AppendV2Number(document, p, "DirY", _v2AnchorDirs[a].Y, 6);
                AppendV2Number(document, p, "DirZ", _v2AnchorDirs[a].Z, 6);
                // width belongs to the span LEAVING this anchor; the phantom carries the
                // closing span's width, so every span has exactly one owner
                float halfWidth = a < _v2SpanWidths.Count ? _v2SpanWidths[a] : _v2SpanWidths[_v2SpanWidths.Count - 1];
                XmlElement wide = document.CreateElement("Wide");
                wide.InnerText = ((int)halfWidth).ToString();
                p.AppendChild(wide);
                route.AppendChild(p);
            }

            // custom props near the route, same law as V1
            CustomProps.Clear();
            foreach (Prop candidateProp in World.GetAllProps())
            {
                if (candidateProp.IsPersistent && !AutoGeneratedProps.Contains(candidateProp) && !StartLineFlares.Contains(candidateProp) && FreeCamRide != candidateProp)
                {
                    float d;
                    NearestRouteNode(candidateProp.Position, out d);
                    if (d < 10) CustomProps.Add(candidateProp);
                }
            }
            foreach (Prop prop in CustomProps)
            {
                XmlElement p = document.CreateElement("Prop");
                XmlElement info = document.CreateElement("Model");
                info.InnerText = prop.Model.Hash.ToString();
                p.AppendChild(info);
                info = document.CreateElement("X");
                info.InnerText = Math.Round(prop.Position.X, 2).ToString().Replace(",", ".");
                p.AppendChild(info);
                info = document.CreateElement("Y");
                info.InnerText = Math.Round(prop.Position.Y, 2).ToString().Replace(",", ".");
                p.AppendChild(info);
                info = document.CreateElement("Z");
                info.InnerText = Math.Round(prop.Position.Z, 2).ToString().Replace(",", ".");
                p.AppendChild(info);
                info = document.CreateElement("RotX");
                info.InnerText = Math.Round(prop.Rotation.X, 2).ToString().Replace(",", ".");
                p.AppendChild(info);
                info = document.CreateElement("RotY");
                info.InnerText = Math.Round(prop.Rotation.Y, 2).ToString().Replace(",", ".");
                p.AppendChild(info);
                info = document.CreateElement("RotZ");
                info.InnerText = Math.Round(prop.Rotation.Z, 2).ToString().Replace(",", ".");
                p.AppendChild(info);
                info = document.CreateElement("IsDynamic");
                info.InnerText = (!prop.FreezePosition).ToString();
                p.AppendChild(info);
                // the loader applies this on load; without it a saved custom prop comes back
                // with the default livery instead of the one the player placed
                info = document.CreateElement("TextureVariation");
                info.InnerText = Function.Call<int>((Hash)0xE84EB93729C5F36A, prop).ToString();
                p.AppendChild(info);
                objects.AppendChild(p);
            }

            element.AppendChild(route);

            // Stored node heights (Version 3, his call 2026-12-02). Node Z interpolated linearly
            // between anchors is the geometry of the joints, not the ground: on Chi2 every crest
            // and dip node sat within 8 nodes of a joint and 58 % of the route read curvature 0.
            // The drawn lattice below is raycast-snapped per node at commit, so this writes the
            // ground the author actually drew on. One centimetre integer per node is 11 KB on a
            // 2 km route and 1/8 of the smallest sag that defines a 400 m crest (8 cm).
            // The heights are only as good as the lattice they came from. A save landing mid-drag
            // leaves one anchor moved and the lattice one commit behind; the node COUNT still
            // matches, so the loader's guard cannot see it, and the file would pin the OLD ground
            // to the NEW shape. Verify the invariant ExpandAnchors guarantees — anchor a sits on
            // node sum(spanCounts[0..a-1]) — and ship no heights at all when it fails, which is
            // the safe chord.
            bool latticeMatchesAnchors = RouteNodes.Count > 1;
            int anchorNode = 0;
            for (int a = 0; latticeMatchesAnchors && a < _v2Anchors.Count; a++)
            {
                if (anchorNode >= RouteNodes.Count) { latticeMatchesAnchors = false; break; }
                float anchorDx = RouteNodes[anchorNode].X - _v2Anchors[a].X;
                float anchorDy = RouteNodes[anchorNode].Y - _v2Anchors[a].Y;
                if (Math.Sqrt(anchorDx * anchorDx + anchorDy * anchorDy) > 0.05f) latticeMatchesAnchors = false;
                if (a < _v2SpanCounts.Count) anchorNode += _v2SpanCounts[a];
            }
            if (!latticeMatchesAnchors)
                Log(LogImportance.Error, "V2 heights: the drawn lattice no longer sits on the anchors (" + RouteNodes.Count
                    + " nodes), so no heights are written — node Z falls back to the chord on load.");

            if (latticeMatchesAnchors)
            {
                XmlElement heights = document.CreateElement("Heights");

                float run = 0f;
                for (int i = 1; i < RouteNodes.Count; i++) run += RouteNodes[i - 1].DistanceTo(RouteNodes[i]);
                XmlAttribute heightPitch = document.CreateAttribute("Pitch");
                heightPitch.InnerText = (run / (RouteNodes.Count - 1)).ToString("0.000", System.Globalization.CultureInfo.InvariantCulture);
                heights.Attributes.Append(heightPitch);

                XmlAttribute heightUnit = document.CreateAttribute("Unit");
                heightUnit.InnerText = "cm";
                heights.Attributes.Append(heightUnit);

                XmlAttribute heightCount = document.CreateAttribute("Count");
                heightCount.InnerText = RouteNodes.Count.ToString(System.Globalization.CultureInfo.InvariantCulture);
                heights.Attributes.Append(heightCount);

                // Count is the loader's guard: the node count belongs to the generator, so a
                // mismatch must fall back to the chord rather than shift every height by a node.
                System.Text.StringBuilder heightsText = new System.Text.StringBuilder(RouteNodes.Count * 6);
                for (int i = 0; i < RouteNodes.Count; i++)
                {
                    if (i > 0) heightsText.Append(',');
                    heightsText.Append(((int)Math.Round(RouteNodes[i].Z * 100f, MidpointRounding.AwayFromZero))
                        .ToString(System.Globalization.CultureInfo.InvariantCulture));
                }
                heights.InnerText = heightsText.ToString();
                element.AppendChild(heights);
            }

            element.AppendChild(objects);

            document.Save(ScriptsFolder + @"\Tracks\" + filename + ".xml");
            Log(LogImportance.Info, "V2 track saved: " + filename + " (" + _v2Anchors.Count + " anchors, " + _v2SpanCounts.Count + " spans, " + RouteNodes.Count + " nodes derived).");

            ReportV2ZConfidence(filename);
            ReportV2ApexParity(ScriptsFolder + @"\Tracks\" + filename + ".xml");

            DisplayHelpTextTimed("Refreshing the track list...", 1000);
            FillKnownTracks(false);
            RefreshTrackList();
            DisplayHelpTextTimed("~g~" + filename + " ~w~saved to Tracks.", 2000);
        }

        // Load-time Z is interpolated between anchors, but creation ground-snapped every
        // node. This measures that divergence ON THE AUTHOR'S OWN ROUTE at save time, so a
        // rough span announces itself in the log instead of surfacing as a track the AI
        // drives into a hill. Reporting only — never mutates the route.
        //
        // SAMPLED, not exhaustive: one raycast per node on a 3 km route is thousands of
        // world queries inside one menu frame (a visible stall for a number that is only
        // diagnostic). A stride keeps the cost flat while still finding a rough span —
        // a bad span is many nodes wide, not one — and the anchors are always included
        // because Z is stored exactly there and interpolated between them.
        void ReportV2ZConfidence(string filename)
        {
            if (_v2Anchors.Count < 2 || RouteNodes.Count == 0) return;
            int worstNode = -1;
            float worst = 0f;
            int over25 = 0, over50 = 0, sampled = 0;

            const int maxSamples = 120;
            int stride = Math.Max(1, RouteNodes.Count / maxSamples);

            for (int i = 0; i < RouteNodes.Count; i += stride)
                SampleV2NodeZ(i, ref worst, ref worstNode, ref over25, ref over50, ref sampled);
            SampleV2NodeZ(RouteNodes.Count - 1, ref worst, ref worstNode, ref over25, ref over50, ref sampled);

            string verdict = worst <= 0.25f ? "good" : (worst <= 0.5f ? "acceptable" : "ROUGH — draw shorter spans on that terrain");
            Log(LogImportance.Info, "V2 Z confidence (" + filename + "): worst " + worst.ToString("0.00") + " m at node "
                + worstNode + " (" + over25 + " of " + sampled + " sampled >0.25 m, " + over50 + " >0.5 m) — " + verdict
                + ". Sampled every " + stride + " node(s) of " + RouteNodes.Count + ".");
        }

        void SampleV2NodeZ(int i, ref float worst, ref int worstNode, ref int over25, ref int over50, ref int sampled)
        {
            if (i < 0 || i >= RouteNodes.Count) return;
            Vector3 n = RouteNodes[i];
            RaycastResult down = World.Raycast(n + new Vector3(0, 0, 2f), n + (Vector3.WorldDown * 30f), IntersectOptions.Map);
            if (!down.DitHitAnything) return;
            sampled++;
            float delta = Math.Abs(down.HitCoords.Z - n.Z);
            if (delta > worst) { worst = delta; worstNode = i; }
            if (delta > 0.25f) over25++;
            if (delta > 0.5f) over50++;
        }

        // Save-time parity proof (the 0.9.1 gate): re-read the file that was just written, expand
        // it with the loader's own ExpandAnchors, run the race's own pass on it, and compare the
        // corner signature with the table the creator is showing. The bytes differ from the
        // in-memory anchors on purpose (4-decimal save), so this is a real check, not a replay.
        void ReportV2ApexParity(string path)
        {
            if (_v2CornersNodes < 0 || string.IsNullOrEmpty(_v2ParitySignature))
            {
                Log(LogImportance.Info, "V2 apex parity: skipped (no parity table).");
                return;
            }
            if (DebugToggles[Options.ReverseRoute])
            {
                Log(LogImportance.Info, "V2 apex parity: skipped (ReverseRoute is on, so the raced route is not the drawn one).");
                return;
            }

            try
            {
                XmlDocument saved = new XmlDocument();
                saved.Load(path);
                XmlNode root = saved.SelectSingleNode("Data");
                XmlNodeList anchors = root == null ? null : root.SelectNodes("Route/Anchor");
                if (anchors == null || anchors.Count == 0)
                {
                    Log(LogImportance.Info, "V2 apex parity: the saved file has no anchors - skipped.");
                    return;
                }

                List<Vector3> positions;
                List<float> widths;
                if (!TrackLoader.ExpandRouteForStartInfo(anchors, out positions, out widths))
                {
                    Log(LogImportance.Info, "V2 apex parity: the saved file did not expand - skipped.");
                    return;
                }

                TrackLoader.ApexPassResult loaded = TrackLoader.RunApexPassOnCopy(positions, widths, false);
                if (loaded.Corners == null)
                {
                    Log(LogImportance.Info, "V2 apex parity: the loaded pass produced no table - skipped.");
                    return;
                }

                bool match = loaded.Signature == _v2ParitySignature;
                Log(LogImportance.Info, "V2 apex parity: " + (match ? "MATCH" : "MISMATCH") + " (" + loaded.NodeCount
                    + " nodes, " + loaded.Corners.Count + " corners) - creator " + _v2CornersNodes + " nodes, "
                    + _v2Corners.Count + " corners."
                    + (match ? "" : "\n  creator " + _v2ParitySignature + "\n  loaded  " + loaded.Signature));
            }
            catch (Exception exception)
            {
                Log(LogImportance.Error, "V2 apex parity check failed: " + exception.Message);
            }
        }

        static void AppendV2Number(XmlDocument document, XmlElement parent, string elementName, float value, int decimals)
        {
            XmlElement e = document.CreateElement(elementName);
            e.InnerText = Math.Round(value, decimals).ToString(System.Globalization.CultureInfo.InvariantCulture);
            parent.AppendChild(e);
        }

        // The exact value a float gets back once the writer above and ReadV2Float have touched
        // it: round to the field's decimals, invariant text, parse back. Anything that has to
        // agree with the LOADED route (the creator's apex parity table) must run on these, not
        // on the live floats.
        static float QuantiseV2Number(float value, int decimals)
        {
            string text = Math.Round(value, decimals).ToString(System.Globalization.CultureInfo.InvariantCulture);
            float parsed;
            return float.TryParse(text, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out parsed) ? parsed : 0f;
        }

        void SaveRouteV1(string filename)
        {
            if (filename == null || filename == "")
            {
                filename = World.GetStreetName(RouteNodes[0]);
            }

            foreach (char invalid in Path.GetInvalidFileNameChars()) filename = filename.Replace(invalid, '_');
            filename = filename.Trim();
            if (filename == "") filename = "New Track";

            if (File.Exists(ScriptsFolder + @"\Tracks\" + filename + ".xml"))
            {
                DateTime today = DateTime.Now;
                filename += " (" + today.Year + today.Month + today.Day + today.Hour + today.Minute + today.Second + ")";
            }

            XmlDocument document = new XmlDocument();

            XmlElement element = document.CreateElement("Data");
            document.AppendChild(element);

            XmlComment c = document.CreateComment("comment");

            c.InnerText = " Flares='204255051' would put flares at the startline.\n The value is actually three RGB values from 000 to 255.\n 255255255 would be white.\n false switches them off. ";
            element.AppendChild(c);

            XmlElement trackside = document.CreateElement("Trackside");
            XmlElement t = document.CreateElement("Model");
            t.InnerText = "prop_wheel_tyre";
            trackside.AppendChild(t);

            t = document.CreateElement("Frecuency");
            t.InnerText = "10";
            trackside.AppendChild(t);

            XmlAttribute isFrozen = document.CreateAttribute("Frozen");
            isFrozen.InnerText = "true";
            trackside.Attributes.Append(isFrozen);

            XmlAttribute flares = document.CreateAttribute("Flares");
            flares.InnerText = "204255051";
            trackside.Attributes.Append(flares);

            element.AppendChild(trackside);

            XmlElement route = document.CreateElement("Route");

            XmlElement objects = document.CreateElement("Objects");

            XmlElement name = document.CreateElement("Name");
            name.InnerText = filename;
            element.AppendChild(name);

            UI.ShowSubtitle("Write any tags you want for this track, separated by spaces. Example: rally long");
            XmlElement tags = document.CreateElement("Tags");
            XmlElement tag = document.CreateElement("Tag");
            tag.InnerText = World.GetStreetName(RouteNodes[0]);
            tags.AppendChild(tag);
            tag = document.CreateElement("Tag");
            tag.InnerText = World.GetZoneName(RouteNodes[0]).Replace(" ", "");
            tags.AppendChild(tag);

            string userTags = Game.GetUserInput(32);
            if (userTags != "")
            {
                foreach (string s in userTags.Split(' '))
                {
                    tag = document.CreateElement("Tag");
                    tag.InnerText = s;
                    tags.AppendChild(tag);
                }
            }

            element.AppendChild(tags);

            XmlElement p = null;
            XmlElement info = null;
            int i = 0;
            int halfWidth = 5;

            foreach (Vector3 v in RouteNodes)
            {
                p = document.CreateElement("Point");

                info = document.CreateElement("X");
                info.InnerText = Math.Round(v.X, 4).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("Y");
                info.InnerText = Math.Round(v.Y, 4).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("Z");
                info.InnerText = Math.Round(v.Z, 4).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("Wide");

                halfWidth = (int)(NodeHalfWidths.ContainsKey(i) ? NodeHalfWidths[i] : halfWidth);
                info.InnerText = halfWidth.ToString();
                p.AppendChild(info);

                route.AppendChild(p);
                i++;
            }

            CustomProps.Clear();

            foreach (Prop candidateProp in World.GetAllProps())
            {

                if (candidateProp.IsPersistent && !AutoGeneratedProps.Contains(candidateProp) && !StartLineFlares.Contains(candidateProp) && FreeCamRide != candidateProp)
                {

                    float d;
                    NearestRouteNode(candidateProp.Position, out d);
                    if (d < 10) CustomProps.Add(candidateProp);
                }
            }

            foreach (Prop prop in CustomProps)
            {
                p = document.CreateElement("Prop");
                info = document.CreateElement("Model");
                info.InnerText = prop.Model.Hash.ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("TextureVariation");
                info.InnerText = Function.Call<int>((Hash)0xE84EB93729C5F36A, prop).ToString();
                ;
                p.AppendChild(info);

                info = document.CreateElement("X");
                info.InnerText = Math.Round(prop.Position.X, 2).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("Y");
                info.InnerText = Math.Round(prop.Position.Y, 2).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("Z");
                info.InnerText = Math.Round(prop.Position.Z, 2).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("RotX");
                info.InnerText = Math.Round(prop.Rotation.X, 2).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("RotY");
                info.InnerText = Math.Round(prop.Rotation.Y, 2).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("RotZ");
                info.InnerText = Math.Round(prop.Rotation.Z, 2).ToString();
                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                info = document.CreateElement("IsDynamic");
                info.InnerText = (!prop.FreezePosition).ToString();

                info.InnerText = info.InnerText.Replace(",", ".");
                p.AppendChild(info);

                objects.AppendChild(p);

            }
            document.SelectSingleNode("Data").AppendChild(route);
            document.SelectSingleNode("Data").AppendChild(objects);

            document.Save(ScriptsFolder + @"\Tracks\" + filename + ".xml");

            DisplayHelpTextTimed("Refreshing the track list...", 1000);

            FillKnownTracks(false);
            RefreshTrackList();
            DisplayHelpTextTimed("~g~" + filename + " ~w~saved to Tracks.", 2000);
        }
    }
}
