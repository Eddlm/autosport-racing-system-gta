// SpanFloorProbe — asserts the span-floor law against the REAL BiarcGenerator.
//
// The law: every span the loader accepts must produce a node pitch inside the
// generator's own N=4 tolerance band (-12.5% .. +12.5% of 1 m). Below the floor
// the pitch decays as L / MinNodes and every downstream node window (which counts
// NODES, not metres) shrinks with it.
//
// Mutation check: lower BiarcGenerator.MinSpanMetres to 2f and this program MUST
// fail, naming the first offending span. It is not a test that always passes.
using System;
using ARS;
using GTA.Math;

namespace SpanFloorProbe
{
    static class Program
    {
        const float PitchFloor = 0.875f;   // N=4 law tolerance: -12.5%
        const float PitchCeil = 1.125f;    //                     +12.5%

        static float PitchOf(float L, Vector3[] buf)
        {
            var p0 = new Vector3(0f, 0f, 0f);
            var d0 = new Vector3(1f, 0f, 0f);
            var p1 = new Vector3(L, 0f, 0f);
            var d1 = new Vector3(1f, 0f, 0f);

            BiarcSpan span = BiarcGenerator.Solve(p0, d0, p1, d1, buf);
            if (span.Status == BiarcSpanStatus.RefusedZeroChord ||
                span.Status == BiarcSpanStatus.RefusedNoJoint ||
                span.NodeCount <= 0)
                return float.NaN;

            // measure the emitted buffer, not the law
            float walked = 0f;
            for (int i = 1; i <= span.NodeCount; i++)
            {
                float dx = buf[i].X - buf[i - 1].X;
                float dy = buf[i].Y - buf[i - 1].Y;
                walked += (float)Math.Sqrt(dx * dx + dy * dy);
            }
            return walked / span.NodeCount;
        }

        static int Main()
        {
            var buf = new Vector3[BiarcGenerator.MaxNodes + 1];
            int fails = 0;

            Console.WriteLine("MinSpanMetres = " + BiarcGenerator.MinSpanMetres.ToString("0.00"));

            // 1. Every accepted span, at fine resolution, must hold the pitch band.
            Console.WriteLine("\n[1] accepted spans (" + BiarcGenerator.MinSpanMetres.ToString("0.0") + " m .. 200 m) must sit in " + PitchFloor + " .. " + PitchCeil + " m");
            int checkedSpans = 0;
            for (float L = BiarcGenerator.MinSpanMetres; L <= 200f; L += 0.05f)
            {
                float pitch = PitchOf(L, buf);
                if (float.IsNaN(pitch)) continue;      // refused for other reasons, not this law
                checkedSpans++;
                if (pitch < PitchFloor || pitch > PitchCeil)
                {
                    Console.WriteLine("  FAIL span " + L.ToString("0.00") + " m -> pitch " + pitch.ToString("0.000") + " m");
                    fails++;
                    if (fails > 5) { Console.WriteLine("  (stopping after 6)"); break; }
                }
            }
            if (fails == 0) Console.WriteLine("  ok — " + checkedSpans + " spans checked");

            // 2. The floor must actually be tight: just below it, the pitch must break the band.
            Console.WriteLine("\n[2] just BELOW the floor the pitch must break the band (proves the floor is load-bearing)");
            float below = BiarcGenerator.MinSpanMetres - 0.5f;
            float bp = PitchOf(below, buf);
            bool breaks = !float.IsNaN(bp) && (bp < PitchFloor || bp > PitchCeil);
            Console.WriteLine("  span " + below.ToString("0.00") + " m -> pitch " + (float.IsNaN(bp) ? "refused" : bp.ToString("0.000")) + " m  " + (breaks ? "ok (breaks band)" : "FAIL (floor is not load-bearing)"));
            if (!breaks) fails++;

            // 3. Named regression anchors from the defect report.
            Console.WriteLine("\n[3] named anchors");
            foreach (float L in new[] { 2f, 3f, 3.5f, 4f, 4.5f })
            {
                float pitch = PitchOf(L, buf);
                bool accepted = L >= BiarcGenerator.MinSpanMetres;
                bool inBand = !float.IsNaN(pitch) && pitch >= PitchFloor && pitch <= PitchCeil;
                string verdict;
                if (accepted)
                {
                    verdict = inBand ? "accepted, in band" : "FAIL accepted but out of band";
                    if (!inBand) fails++;
                }
                else verdict = "refused at the floor (correct)";
                Console.WriteLine("  " + L.ToString("0.0") + " m -> pitch " + (float.IsNaN(pitch) ? "refused" : pitch.ToString("0.000")) + " m : " + verdict);
            }

            Console.WriteLine("\n" + (fails == 0 ? "PASS" : "FAIL (" + fails + ")"));
            return fails == 0 ? 0 : 1;
        }
    }
}
