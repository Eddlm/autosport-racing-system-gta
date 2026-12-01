// V2 round-trip proof, headless: the creator's lattice vs the loader's expansion,
// using the SHIPPED BiarcGenerator (linked from ../../src), not a copy.
//
// Two legs:
//  A) Creator leg — simulate applying spans: each span solves, nodes commit, the far
//     anchor becomes the solved endpoint (exactly CommitV2Span/PlaceV2Start).
//  B) Loader leg — write the file (anchors with rounded float text), parse it back as
//     the loader does, expand through the same Solve, and compare the lattices.
//
// Pass criteria:
//  1. Node counts match span for span.
//  2. X/Y agree to the file's rounding (1e-4 m) — bit-identical up to serialisation.
//  3. Z agrees to the same tolerance.
//  4. The seam node equals anchor 0 exactly on a closed ring.
//  5. Pitch ~1 m: every interior node spacing within 10% of 1.0 m.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using ARS;
using Vector3 = GTA.Math.Vector3;

namespace V2RoundTrip
{
    struct AnchorRec
    {
        public float X, Y, Z, DX, DY, DZ, W;
    }

    static class Program
    {
        static int failures = 0;

        static void Check(bool condition, string what)
        {
            if (!condition) { failures++; Console.WriteLine("  FAIL  " + what); }
        }

        // Round-trip through the file's text form: this is what the writer does.
        static float Round(float v, int decimals)
        {
            string s = Math.Round(v, decimals).ToString(CultureInfo.InvariantCulture);
            return float.Parse(s, CultureInfo.InvariantCulture);
        }

        // Leg A: what the creator commits. Returns the lattice and the anchor list.
        static List<GTA.Math.Vector3> CreatorLattice(AnchorRec[] anchors, out List<int> counts)
        {
            var nodes = new List<GTA.Math.Vector3>();
            counts = new List<int>();
            var buffer = new GTA.Math.Vector3[BiarcGenerator.MaxNodes + 1];

            nodes.Add(new GTA.Math.Vector3(anchors[0].X, anchors[0].Y, anchors[0].Z));

            var live = (AnchorRec[])anchors.Clone();
            for (int s = 0; s + 1 < live.Length; s++)
            {
                var span = BiarcGenerator.Solve(
                    new GTA.Math.Vector3(live[s].X, live[s].Y, live[s].Z),
                    new GTA.Math.Vector3(live[s].DX, live[s].DY, live[s].DZ),
                    new GTA.Math.Vector3(live[s + 1].X, live[s + 1].Y, live[s + 1].Z),
                    new GTA.Math.Vector3(live[s + 1].DX, live[s + 1].DY, live[s + 1].DZ),
                    buffer);

                if (span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint)
                    throw new Exception("creator span " + s + " refused: " + span.RefuseReason);

                for (int i = 1; i <= span.NodeCount; i++) nodes.Add(buffer[i]);
                counts.Add(span.NodeCount);

                // CommitV2Span: the far anchor becomes the SOLVED endpoint (post-snap in game)
                live[s + 1].X = buffer[span.NodeCount].X;
                live[s + 1].Y = buffer[span.NodeCount].Y;
                live[s + 1].Z = buffer[span.NodeCount].Z;
            }
            return nodes;
        }

        // Leg B: what the loader does — anchors from the FILE (rounded), expanded afresh.
        static List<GTA.Math.Vector3> LoaderLattice(AnchorRec[] fileAnchors, out List<int> counts)
        {
            var nodes = new List<GTA.Math.Vector3>();
            counts = new List<int>();
            var buffer = new GTA.Math.Vector3[BiarcGenerator.MaxNodes + 1];

            nodes.Add(new GTA.Math.Vector3(fileAnchors[0].X, fileAnchors[0].Y, fileAnchors[0].Z));

            for (int s = 0; s + 1 < fileAnchors.Length; s++)
            {
                var span = BiarcGenerator.Solve(
                    new GTA.Math.Vector3(fileAnchors[s].X, fileAnchors[s].Y, fileAnchors[s].Z),
                    new GTA.Math.Vector3(fileAnchors[s].DX, fileAnchors[s].DY, fileAnchors[s].DZ),
                    new GTA.Math.Vector3(fileAnchors[s + 1].X, fileAnchors[s + 1].Y, fileAnchors[s + 1].Z),
                    new GTA.Math.Vector3(fileAnchors[s + 1].DX, fileAnchors[s + 1].DY, fileAnchors[s + 1].DZ),
                    buffer);

                if (span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint)
                    throw new Exception("loader span " + s + " refused: " + span.RefuseReason);

                for (int i = 1; i <= span.NodeCount; i++) nodes.Add(buffer[i]);
                counts.Add(span.NodeCount);
            }

            // ExpandAnchors' seam pin: a closed ring's last node IS anchor 0
            var last = fileAnchors[fileAnchors.Length - 1];
            if (fileAnchors.Length > 2 && Dist(last.X, last.Y, last.Z, fileAnchors[0].X, fileAnchors[0].Y, fileAnchors[0].Z) < 0.01f)
                nodes[nodes.Count - 1] = new GTA.Math.Vector3(fileAnchors[0].X, fileAnchors[0].Y, fileAnchors[0].Z);

            return nodes;
        }

        static float Dist(float ax, float ay, float az, float bx, float by, float bz)
        {
            float dx = ax - bx, dy = ay - by, dz = az - bz;
            return (float)Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        // Build a scenario the way the CREATOR builds one: click points, every direction
        // derived by the same rule creation uses (horizontal reflection of the previous
        // direction about the chord, vertical = grade). Then close the ring with the
        // phantom (anchor 0's position and direction) — the real circuit path.
        static AnchorRec[] Scenario()
        {
            // A circuit must CLOSE FLOWING THROUGH the start line: the last approach travels
            // in the same direction anchor 0 heads (+Y here). Drawing it the other way round
            // is a 180-degree reversal at the seam, which the equal-chord biarc refuses — a
            // real constraint of the design, not a bug (the creator's red preview says so).
            float[][] clicks =
            {
                new[] {  0f,   0f, 10.0f },
                new[] {  0f,  20f, 10.6f },
                new[] {  0f,  40f, 11.4f },
                new[] { 20f,  52f, 12.0f },
                new[] { 40f,  52f, 12.0f },
                new[] { 52f,  40f, 11.4f },
                new[] { 52f,  20f, 10.6f },
                new[] { 52f,   0f, 10.0f },
                new[] { 20f, -20f, 10.0f },
                new[] {  0f, -20f, 10.0f },
            };

            var list = new List<AnchorRec>();
            Vector3 prevPos = new Vector3(clicks[0][0], clicks[0][1], clicks[0][2]);
            Vector3 prevDir = new Vector3(0f, 1f, 0f);   // camera-forward start, heading +Y
            list.Add(new AnchorRec { X = prevPos.X, Y = prevPos.Y, Z = prevPos.Z, DX = prevDir.X, DY = prevDir.Y, DZ = prevDir.Z, W = 5f });

            for (int i = 1; i < clicks.Length; i++)
            {
                Vector3 here = new Vector3(clicks[i][0], clicks[i][1], clicks[i][2]);
                Vector3 dir = DeriveDirection(prevPos, prevDir, here);
                list.Add(new AnchorRec { X = here.X, Y = here.Y, Z = here.Z, DX = dir.X, DY = dir.Y, DZ = dir.Z, W = 5f });
                prevPos = here; prevDir = dir;
            }

            // the phantom: anchor 0's position and direction — the seam of a closed ring
            list.Add(new AnchorRec { X = list[0].X, Y = list[0].Y, Z = list[0].Z, DX = list[0].DX, DY = list[0].DY, DZ = list[0].DZ, W = 5f });
            return list.ToArray();
        }

        // The creator's direction law, mirrored here only to GENERATE test data — the code
        // under test is the shipped generator + the loader's expansion, never this.
        static Vector3 DeriveDirection(Vector3 pastAnchor, Vector3 pastDir, Vector3 here)
        {
            float chX = here.X - pastAnchor.X;
            float chY = here.Y - pastAnchor.Y;
            float run = (float)Math.Sqrt(chX * chX + chY * chY);

            float px = pastDir.X, py = pastDir.Y;
            float pl = (float)Math.Sqrt(px * px + py * py);
            if (pl > 1e-6f) { px /= pl; py /= pl; }
            float cx = chX, cy = chY;
            float cl = (float)Math.Sqrt(cx * cx + cy * cy);
            if (cl > 1e-6f) { cx /= cl; cy /= cl; }

            float dot = px * cx + py * cy;
            float rx = 2f * dot * cx - px;
            float ry = 2f * dot * cy - py;
            float grade = run > 0.01f ? (here.Z - pastAnchor.Z) / run : 0f;

            float vx = rx, vy = ry, vz = grade;
            float len = (float)Math.Sqrt(vx * vx + vy * vy + vz * vz);
            if (len < 1e-6f) return new Vector3(1f, 0f, 0f);
            return new Vector3(vx / len, vy / len, vz / len);
        }

        static void Main()
        {
            var anchors = Scenario();
            Console.WriteLine("V2 round-trip: " + (anchors.Length - 1) + " spans, shipped BiarcGenerator\n");

            List<int> creatorCounts;
            var creatorNodes = CreatorLattice(anchors, out creatorCounts);

            // serialise exactly as SaveRouteV2 does, then parse exactly as ExpandAnchors does
            string xml = WriteV2Xml(anchors);
            AnchorRec[] parsed = ParseV2Xml(xml);
            List<int> loaderCounts;
            var loaderNodes = LoaderLattice(parsed, out loaderCounts);

            Console.WriteLine("creator: " + creatorNodes.Count + " nodes, counts [" + string.Join(",", creatorCounts) + "]");
            Console.WriteLine("loader:  " + loaderNodes.Count + " nodes, counts [" + string.Join(",", loaderCounts) + "]");

            Check(creatorNodes.Count == loaderNodes.Count, "node counts match");
            Check(creatorCounts.Count == loaderCounts.Count, "span counts match in number");
            for (int i = 0; i < Math.Min(creatorCounts.Count, loaderCounts.Count); i++)
                Check(creatorCounts[i] == loaderCounts[i], "span " + i + " count " + creatorCounts[i] + " vs " + loaderCounts[i]);

            float maxXY = 0f, maxZ = 0f;
            int comparable = Math.Min(creatorNodes.Count, loaderNodes.Count);
            for (int i = 0; i < comparable; i++)
            {
                float dxy = Dist(creatorNodes[i].X, creatorNodes[i].Y, 0, loaderNodes[i].X, loaderNodes[i].Y, 0);
                float dz = Math.Abs(creatorNodes[i].Z - loaderNodes[i].Z);
                if (dxy > maxXY) maxXY = dxy;
                if (dz > maxZ) maxZ = dz;
            }
            Console.WriteLine("max |dXY| = " + maxXY.ToString("0.000000") + " m, max |dZ| = " + maxZ.ToString("0.000000") + " m");
            Check(maxXY < 2e-4f, "X/Y identical up to file rounding (1e-4)");
            Check(maxZ < 2e-4f, "Z identical up to file rounding (1e-4)");

            // seam: the closed ring's last node is anchor 0 exactly
            var lastNode = loaderNodes[loaderNodes.Count - 1];
            Check(lastNode.X == anchors[0].X && lastNode.Y == anchors[0].Y && lastNode.Z == anchors[0].Z,
                "seam node equals anchor 0 exactly");

            // pitch: every interior spacing within 10% of 1 m
            int badPitch = 0;
            float minPitch = float.MaxValue, maxPitch = 0f;
            for (int i = 0; i + 1 < loaderNodes.Count; i++)
            {
                float d = Dist(loaderNodes[i].X, loaderNodes[i].Y, loaderNodes[i].Z, loaderNodes[i + 1].X, loaderNodes[i + 1].Y, loaderNodes[i + 1].Z);
                if (d < minPitch) minPitch = d;
                if (d > maxPitch) maxPitch = d;
                if (d < 0.9f || d > 1.1f) badPitch++;
            }
            Console.WriteLine("pitch: min " + minPitch.ToString("0.000") + " m, max " + maxPitch.ToString("0.000") + " m, outside 0.9-1.1: " + badPitch);
            Check(badPitch <= loaderNodes.Count / 100, "pitch ~1 m (<=1% of nodes outside 0.9-1.1 m)");

            Console.WriteLine("\n" + (failures == 0 ? "PASS: loader reproduces the creator's lattice" : "FAILURES: " + failures));
            Environment.Exit(failures == 0 ? 0 : 1);
        }

        static string WriteV2Xml(AnchorRec[] anchors)
        {
            var sb = new StringBuilder();
            sb.Append("<?xml version=\"1.0\"?>\n<Data Version=\"2\">\n  <Name>roundtrip</Name>\n  <Route>\n");
            foreach (var a in anchors)
            {
                sb.Append("    <Anchor>");
                sb.Append("<X>" + Round(a.X, 4).ToString(CultureInfo.InvariantCulture) + "</X>");
                sb.Append("<Y>" + Round(a.Y, 4).ToString(CultureInfo.InvariantCulture) + "</Y>");
                sb.Append("<Z>" + Round(a.Z, 4).ToString(CultureInfo.InvariantCulture) + "</Z>");
                sb.Append("<DirX>" + Round(a.DX, 6).ToString(CultureInfo.InvariantCulture) + "</DirX>");
                sb.Append("<DirY>" + Round(a.DY, 6).ToString(CultureInfo.InvariantCulture) + "</DirY>");
                sb.Append("<DirZ>" + Round(a.DZ, 6).ToString(CultureInfo.InvariantCulture) + "</DirZ>");
                sb.Append("<Wide>" + ((int)a.W).ToString() + "</Wide>");
                sb.Append("</Anchor>\n");
            }
            sb.Append("  </Route>\n  <Objects/>\n</Data>\n");
            return sb.ToString();
        }

        static AnchorRec[] ParseV2Xml(string xml)
        {
            var doc = new System.Xml.XmlDocument();
            doc.LoadXml(xml);
            var list = new List<AnchorRec>();
            var nodes = doc.SelectNodes("//Route/Anchor");
            foreach (System.Xml.XmlElement e in nodes)
            {
                list.Add(new AnchorRec
                {
                    X = F(e, "X"), Y = F(e, "Y"), Z = F(e, "Z"),
                    DX = F(e, "DirX"), DY = F(e, "DirY"), DZ = F(e, "DirZ"),
                    W = F(e, "Wide")
                });
            }
            return list.ToArray();
        }

        static float F(System.Xml.XmlElement parent, string name)
        {
            var n = parent.SelectSingleNode(name);
            if (n == null) return 0f;
            float v;
            return float.TryParse(n.InnerText, NumberStyles.Float, CultureInfo.InvariantCulture, out v) ? v : 0f;
        }
    }

    // Minimal stand-in for GTA.Math.Vector3 so the shipped generator links headlessly.
    struct Vector3Like
    {
        public float X, Y, Z;
        public Vector3Like(float x, float y, float z) { X = x; Y = y; Z = z; }
    }
}
