// PitchClassify — replicates v2roundtrip's random-sweep anchor generation against
// the REAL BiarcGenerator and classifies every consecutive-node pitch that falls
// outside 0.9..1.1 m: is it TOO TIGHT (windows shrink — the bug class we just
// fixed) or TOO LOOSE (harmless gap)? Non-invasive: imports nothing from the
// existing test, changes nothing.
using System;
using System.Collections.Generic;
using ARS;
using GTA.Math;

namespace PitchClassify
{
    static class Program
    {
        struct A { public float X, Y, Z, DX, DY, DZ; }

        static Vector3 Dir(float px, float py, float hx, float hy)
        {
            float dx = hx - px, dy = hy - py;
            float l = (float)Math.Sqrt(dx * dx + dy * dy);
            if (l < 1e-6f) return new Vector3(1f, 0f, 0f);
            return new Vector3(dx / l, dy / l, 0f);
        }

        static void Main()
        {
            var rng = new Random(20261201);   // same seed as the sweep
            var buf = new Vector3[BiarcGenerator.MaxNodes + 1];

            int tooTight = 0, tooLoose = 0, total = 0;
            float minP = 9f, maxP = -9f;
            float minP_radius = 0f, maxP_radius = 0f;
            var tightSamples = new List<string>();
            var looseSamples = new List<string>();

            for (int shape = 0; shape < 200; shape++)
            {
                int n = rng.Next(3, 9);
                var list = new List<A>();
                float px = 0f, py = 0f, pz = 10f;
                float dx = (float)rng.NextDouble(), dy = (float)rng.NextDouble();
                float dl = (float)Math.Sqrt(dx * dx + dy * dy);
                dx /= dl; dy /= dl;
                list.Add(new A { X = px, Y = py, Z = pz, DX = dx, DY = dy, DZ = 0f });

                for (int i = 1; i < n; i++)
                {
                    double ang = rng.NextDouble() * Math.PI * 2.0;
                    float len = 8f + (float)rng.NextDouble() * 70f;
                    float hx = px + (float)Math.Cos(ang) * len;
                    float hy = py + (float)Math.Sin(ang) * len;
                    float hz = pz + (float)(rng.NextDouble() * 12.0 - 4.0);
                    Vector3 d = Dir(px, py, hx, hy);
                    list.Add(new A { X = hx, Y = hy, Z = hz, DX = d.X, DY = d.Y, DZ = 0f });
                    px = hx; py = hy; pz = hz;
                }

                // Walk spans, collecting each span's emitted nodes with the span radius.
                var nodes = new List<Vector3>();
                var radii = new List<float>();
                nodes.Add(new Vector3(list[0].X, list[0].Y, list[0].Z));

                for (int s = 0; s + 1 < list.Count; s++)
                {
                    var p0 = new Vector3(list[s].X, list[s].Y, list[s].Z);
                    var d0 = new Vector3(list[s].DX, list[s].DY, list[s].DZ);
                    var p1 = new Vector3(list[s + 1].X, list[s + 1].Y, list[s + 1].Z);
                    var d1 = new Vector3(list[s + 1].DX, list[s + 1].DY, list[s + 1].DZ);

                    BiarcSpan span = BiarcGenerator.Solve(p0, d0, p1, d1, buf);
                    if (span.Status == BiarcSpanStatus.RefusedZeroChord ||
                        span.Status == BiarcSpanStatus.RefusedNoJoint ||
                        span.NodeCount <= 0) { nodes.Clear(); break; }

                    // representative radius: the tighter of the two arcs
                    float r = Math.Min(Math.Abs(span.Radius1), Math.Abs(span.Radius2));

                    for (int i = 1; i <= span.NodeCount; i++)
                    {
                        nodes.Add(buf[i]);
                        radii.Add(r);
                    }
                }
                if (nodes.Count < 2) continue;

                for (int i = 0; i + 1 < nodes.Count; i++)
                {
                    float ddx = nodes[i].X - nodes[i + 1].X;
                    float ddy = nodes[i].Y - nodes[i + 1].Y;
                    float ddz = nodes[i].Z - nodes[i + 1].Z;
                    float p = (float)Math.Sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
                    total++;
                    if (p <= 0f) continue;

                    if (p < 0.9f)
                    {
                        tooTight++;
                        if (p < minP) { minP = p; minP_radius = radii[i]; }
                        if (tightSamples.Count < 8) tightSamples.Add("pitch " + p.ToString("0.000") + " m at arc radius " + radii[i].ToString("0.00") + " m");
                    }
                    else if (p > 1.1f)
                    {
                        tooLoose++;
                        if (p > maxP) { maxP = p; maxP_radius = radii[i]; }
                        if (looseSamples.Count < 8) looseSamples.Add("pitch " + p.ToString("0.000") + " m at arc radius " + radii[i].ToString("0.00") + " m");
                    }
                }
            }

            Console.WriteLine("nodes pairs: " + total);
            Console.WriteLine("outside 0.9..1.1: " + (tooTight + tooLoose) + "  (" + ((tooTight + tooLoose) * 100.0 / total).ToString("0.00") + "%)");
            Console.WriteLine();
            Console.WriteLine("TOO TIGHT (<0.9 — the bug class): " + tooTight);
            foreach (string s in tightSamples) Console.WriteLine("   " + s);
            Console.WriteLine();
            Console.WriteLine("TOO LOOSE (>1.1 — a gap, windows unaffected): " + tooLoose);
            foreach (string s in looseSamples) Console.WriteLine("   " + s);
            Console.WriteLine();
            Console.WriteLine("verdict: " + (tooTight == 0
                ? "all outliers are LOOSE gaps — no window shrink, not the bug class"
                : "TIGHT pitches exist — a smaller copy of the bug class, measure before ignoring"));
        }
    }
}
