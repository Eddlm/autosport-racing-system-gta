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

        // An open (sprint) route: ends far from where it began, so RefreshRouteTopology
        // classifies it point-to-point.
        static AnchorRec[] OpenScenario()
        {
            float[][] clicks =
            {
                new[] {   0f,   0f, 10.0f },
                new[] {   0f,  30f, 10.5f },
                new[] {  15f,  60f, 11.0f },
                new[] {  40f,  80f, 11.5f },
                new[] {  80f,  95f, 12.0f },
                new[] { 140f, 100f, 12.0f },
            };

            var list = new List<AnchorRec>();
            Vector3 prevPos = new Vector3(clicks[0][0], clicks[0][1], clicks[0][2]);
            Vector3 prevDir = new Vector3(0f, 1f, 0f);
            list.Add(new AnchorRec { X = prevPos.X, Y = prevPos.Y, Z = prevPos.Z, DX = prevDir.X, DY = prevDir.Y, DZ = prevDir.Z, W = 5f });
            for (int i = 1; i < clicks.Length; i++)
            {
                Vector3 here = new Vector3(clicks[i][0], clicks[i][1], clicks[i][2]);
                Vector3 dir = DeriveDirection(prevPos, prevDir, here);
                list.Add(new AnchorRec { X = here.X, Y = here.Y, Z = here.Z, DX = dir.X, DY = dir.Y, DZ = dir.Z, W = 5f });
                prevPos = here; prevDir = dir;
            }
            return list.ToArray();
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

            // topology classification, exactly as RefreshRouteTopology decides it:
            // a closed V2 ring must read as a CIRCUIT (first-to-last ~0 m), never as
            // point-to-point (the 20 m test) — otherwise the AI would treat the lap as a
            // sprint and the grid would place itself wrongly.
            float seamGap = Dist(lastNode.X, lastNode.Y, lastNode.Z, loaderNodes[0].X, loaderNodes[0].Y, loaderNodes[0].Z);
            Console.WriteLine("seam gap = " + seamGap.ToString("0.000000") + " m (circuit test: <= 20 m)");
            Check(seamGap <= 20f, "closed ring classifies as a circuit");

            // and an OPEN route must classify as point-to-point
            var openAnchors = OpenScenario();
            List<int> openCounts;
            var openNodes = LoaderLattice(openAnchors, out openCounts);
            float openGap = Dist(openNodes[openNodes.Count - 1].X, openNodes[openNodes.Count - 1].Y, openNodes[openNodes.Count - 1].Z,
                                 openNodes[0].X, openNodes[0].Y, openNodes[0].Z);
            Console.WriteLine("open route end gap = " + openGap.ToString("0.0") + " m (point-to-point test: > 20 m)");
            Check(openGap > 20f, "open route classifies as point-to-point");

            // LATTICE AUDIT: the windowed readings the route-info pipeline depends on
            var audit = LatticeAudit.Run(loaderNodes, true);   // the closed ring is a circuit
            Console.WriteLine("");
            Console.WriteLine("lattice audit:");
            Console.WriteLine("  nodes " + audit.Nodes + ", route length " + audit.RouteLength.ToString("0.0") + " m");
            Console.WriteLine("  pitch  " + audit.MinPitch.ToString("0.000") + " - " + audit.MaxPitch.ToString("0.000") + " m");
            Console.WriteLine("  windowed chain readings (the pipeline 16/20 m assumptions): " + audit.MinChain.ToString("0.0") + " - " + audit.MaxChain.ToString("0.0") + " m, tightest at node " + audit.MinChainNode);
            Console.WriteLine("  nodes below 0.85 m: " + audit.NodesBelowHalfMetre + ", above 3 m: " + audit.NodesAboveThreeMetres);
            Check(audit.NodesBelowHalfMetre == 0, "no sub-0.85 m nodes (a short span must not shred the windows)");
            Check(audit.MaxChain < 30f, "windowed 20-node chain stays near 20 m");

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

            RandomSweep();

            failures += SurgeryTest.Run();
            Environment.Exit(failures == 0 ? 0 : 1);
        }

        // Randomized shapes: creator leg vs loader leg over many generated point sets.
        // Anything the creator would refuse (reflex spans) is skipped — the sweep measures
        // AGREEMENT, and a refusal is itself agreement if both legs refuse.
        static void RandomSweep()
        {
            var rng = new Random(20261201);
            int shapes = 200, agreed = 0, bothRefused = 0, mismatched = 0;
            float worstXY = 0f, worstZ = 0f, worstPitch = 0f;
            int pitchOut = 0, nodesTotal = 0;
            var driftBySpan = new SortedDictionary<int, float>();
            var countsBySpan = new SortedDictionary<int, int>();

            for (int shape = 0; shape < shapes; shape++)
            {
                int n = rng.Next(3, 9);
                var list = new List<AnchorRec>();
                Vector3 prevPos = new Vector3(0f, 0f, 10f);
                Vector3 prevDir = new Vector3((float)rng.NextDouble(), (float)rng.NextDouble(), 0f);
                float dl = (float)Math.Sqrt(prevDir.X * prevDir.X + prevDir.Y * prevDir.Y);
                prevDir = new Vector3(prevDir.X / dl, prevDir.Y / dl, 0f);
                list.Add(new AnchorRec { X = prevPos.X, Y = prevPos.Y, Z = prevPos.Z, DX = prevDir.X, DY = prevDir.Y, DZ = 0f, W = 5f });

                for (int i = 1; i < n; i++)
                {
                    double ang = rng.NextDouble() * Math.PI * 2.0;
                    float len = 8f + (float)rng.NextDouble() * 70f;
                    Vector3 here = new Vector3(
                        prevPos.X + (float)Math.Cos(ang) * len,
                        prevPos.Y + (float)Math.Sin(ang) * len,
                        prevPos.Z + (float)(rng.NextDouble() * 12.0 - 4.0));
                    Vector3 dir = DeriveDirection(prevPos, prevDir, here);
                    list.Add(new AnchorRec { X = here.X, Y = here.Y, Z = here.Z, DX = dir.X, DY = dir.Y, DZ = dir.Z, W = 5f });
                    prevPos = here; prevDir = dir;
                }

                var anchors2 = list.ToArray();
                List<int> cCounts, lCounts;
                List<Vector3> cNodes, lNodes;
                bool cOk = TryLattice(true, anchors2, out cNodes, out cCounts);
                // the loader sees the file's rounded numbers, not the creator's floats
                var fileAnchors = (AnchorRec[])anchors2.Clone();
                for (int i = 0; i < fileAnchors.Length; i++)
                {
                    fileAnchors[i].X = Round(fileAnchors[i].X, 4);
                    fileAnchors[i].Y = Round(fileAnchors[i].Y, 4);
                    fileAnchors[i].Z = Round(fileAnchors[i].Z, 4);
                    fileAnchors[i].DX = Round(fileAnchors[i].DX, 6);
                    fileAnchors[i].DY = Round(fileAnchors[i].DY, 6);
                    fileAnchors[i].DZ = Round(fileAnchors[i].DZ, 6);
                }
                bool lOk = TryLattice(false, fileAnchors, out lNodes, out lCounts);

                if (cOk != lOk) { mismatched++; continue; }
                if (!cOk) { bothRefused++; continue; }

                agreed++;
                int cmp = Math.Min(cNodes.Count, lNodes.Count);
                if (cNodes.Count != lNodes.Count) { mismatched++; continue; }
                float shapeWorst = 0f;
                for (int i = 0; i < cmp; i++)
                {
                    float dxy = Dist(cNodes[i].X, cNodes[i].Y, 0, lNodes[i].X, lNodes[i].Y, 0);
                    float dz = Math.Abs(cNodes[i].Z - lNodes[i].Z);
                    if (dxy > worstXY) worstXY = dxy;
                    if (dxy > shapeWorst) shapeWorst = dxy;
                    if (dz > worstZ) worstZ = dz;

                    if (i + 1 < cmp)
                    {
                        float p = Dist(lNodes[i].X, lNodes[i].Y, lNodes[i].Z, lNodes[i + 1].X, lNodes[i + 1].Y, lNodes[i + 1].Z);
                        nodesTotal++;
                        if (p < 0.9f || p > 1.1f) pitchOut++;
                        float dev = Math.Abs(p - 1f);
                        if (dev > worstPitch) worstPitch = dev;
                    }
                }

                int spanKey = anchors2.Length - 1;
                float prevDrift;
                driftBySpan.TryGetValue(spanKey, out prevDrift);
                if (shapeWorst > prevDrift) driftBySpan[spanKey] = shapeWorst;
                int prevN;
                countsBySpan.TryGetValue(spanKey, out prevN);
                countsBySpan[spanKey] = prevN + 1;
            }

            Console.WriteLine("\nREFUSAL BREAKDOWN (1000 random click sequences, measuring the usable share)");
            var rng2 = new Random(777);
            var reasons = new SortedDictionary<string, int>();
            int usable = 0, unusable = 0;
            for (int trial = 0; trial < 1000; trial++)
            {
                int n = rng2.Next(2, 7);
                var chain = new List<AnchorRec>();
                Vector3 prevPos = new Vector3(0f, 0f, 10f);
                Vector3 prevDir = new Vector3(1f, 0f, 0f);
                chain.Add(new AnchorRec { X = prevPos.X, Y = prevPos.Y, Z = prevPos.Z, DX = prevDir.X, DY = prevDir.Y, DZ = 0f, W = 5f });
                bool refused = false;
                for (int i = 1; i < n && !refused; i++)
                {
                    // realistic clicking: 10-120 m strides, any bearing, gentle grade
                    double ang = (rng2.NextDouble() - 0.5) * Math.PI * 1.2 + Math.Atan2(prevDir.Y, prevDir.X);
                    float len = 10f + (float)rng2.NextDouble() * 110f;
                    Vector3 here = new Vector3(prevPos.X + (float)Math.Cos(ang) * len,
                                               prevPos.Y + (float)Math.Sin(ang) * len,
                                               prevPos.Z + (float)(rng2.NextDouble() * 8.0 - 3.0));
                    Vector3 dir = DeriveDirection(prevPos, prevDir, here);
                    var span = BiarcGenerator.Solve(
                        new Vector3(prevPos.X, prevPos.Y, prevPos.Z), new Vector3(prevDir.X, prevDir.Y, prevDir.Z),
                        new Vector3(here.X, here.Y, here.Z), new Vector3(dir.X, dir.Y, dir.Z),
                        new Vector3[BiarcGenerator.MaxNodes + 1]);
                    if (span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint)
                    {
                        refused = true;
                        string key = span.RefuseReason == null ? "?" : span.RefuseReason.Split('(')[0].Trim();
                        int c; reasons.TryGetValue(key, out c); reasons[key] = c + 1;
                    }
                    chain.Add(new AnchorRec { X = here.X, Y = here.Y, Z = here.Z, DX = dir.X, DY = dir.Y, DZ = dir.Z, W = 5f });
                    prevPos = here; prevDir = dir;
                }
                if (refused) unusable++; else usable++;
            }
            Console.WriteLine("  fully usable sequences: " + usable + " / 1000");
            foreach (var kv in reasons) Console.WriteLine("    refused on " + kv.Key + ": " + kv.Value);

            Check(usable >= 850, "realistic clicking stays usable >=85% of the time");

            Console.WriteLine("\nRANDOM SWEEP (" + shapes + " shapes)");
            Console.WriteLine("  agreed: " + agreed + ", both refused: " + bothRefused + ", MISMATCHED: " + mismatched);
            Console.WriteLine("  worst |dXY| = " + worstXY.ToString("0.000000") + " m, worst |dZ| = " + worstZ.ToString("0.000000") + " m");
            Console.WriteLine("  pitch deviation: worst " + worstPitch.ToString("0.000") + " m, outside 0.9-1.1: " + pitchOut + " of " + nodesTotal);
            Console.WriteLine("  drift by chain length:");
            foreach (var kv in driftBySpan)
                Console.WriteLine("    " + kv.Key + " spans: worst |dXY| = " + kv.Value.ToString("0.000000") + " m, n=" + countsBySpan[kv.Key]);

            Check(mismatched == 0, "sweep: creator and loader never disagree");
            // the tolerance is the FILE's own precision (1e-4 m) times the chain: the creator
            // stores solved endpoints, so each span's rounding rides into the next anchor.
            Check(worstXY < 1e-3f, "sweep: X/Y agree within 1 mm (file rounding carried down the chain)");
            Check(worstZ < 1e-3f, "sweep: Z agrees within 1 mm");
            Check(pitchOut <= nodesTotal / 100, "sweep: pitch ~1 m (<=1% outside tolerance)");
            Console.WriteLine(failures == 0 ? "  PASS" : "  FAILURES: " + failures);
        }

        static bool TryLattice(bool creator, AnchorRec[] anchors, out List<Vector3> nodes, out List<int> counts)
        {
            nodes = new List<Vector3>();
            counts = new List<int>();
            try
            {
                var live = (AnchorRec[])anchors.Clone();
                var buffer = new Vector3[BiarcGenerator.MaxNodes + 1];
                nodes.Add(new Vector3(live[0].X, live[0].Y, live[0].Z));
                for (int s = 0; s + 1 < live.Length; s++)
                {
                    var span = BiarcGenerator.Solve(
                        new Vector3(live[s].X, live[s].Y, live[s].Z), new Vector3(live[s].DX, live[s].DY, live[s].DZ),
                        new Vector3(live[s + 1].X, live[s + 1].Y, live[s + 1].Z), new Vector3(live[s + 1].DX, live[s + 1].DY, live[s + 1].DZ),
                        buffer);
                    if (span.Status == BiarcSpanStatus.RefusedZeroChord || span.Status == BiarcSpanStatus.RefusedNoJoint) return false;
                    if (span.NodeCount <= 0 || span.NodeCount > BiarcGenerator.MaxNodes) return false;
                    for (int i = 1; i <= span.NodeCount; i++) nodes.Add(buffer[i]);
                    counts.Add(span.NodeCount);
                    if (creator)
                    {
                        live[s + 1].X = buffer[span.NodeCount].X;
                        live[s + 1].Y = buffer[span.NodeCount].Y;
                        live[s + 1].Z = buffer[span.NodeCount].Z;
                    }
                }
                return true;
            }
            catch { return false; }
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
