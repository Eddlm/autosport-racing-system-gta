// POC 2 — biarc span generator sweep (offline, no game).
// Law under test (TRACK-CREATOR-V2-PLAN.md): one span = one biarc (two arcs joined
// G1, equal-chord-split joint rule), exactly 10 intervals, even arc-length
// redivision (the metre is emergent, the lattice is the law).
// float math throughout (target is SHVDN2/GTA.Math float precision); double is
// used ONLY as the reference to measure float error against.
using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace BiarcPoc
{
    struct V2 { public float X, Y; public V2(float x, float y) { X = x; Y = y; } }

    enum SolveStatus { Ok, Straight, RefusedReversal, RefusedZeroChord, RefusedNoJoint }

    class Biarc
    {
        public SolveStatus Status;
        // joint
        public V2 J; public V2 T; public float S1, S2;       // chord halves
        // arc 1 (P0 -> J): radius, signed sweep, centre, start angle
        public float R1, Sweep1; public V2 O1; public V2 P0, T0;
        // arc 2 (J -> P1)
        public float R2, Sweep2; public V2 O2; public V2 P1, T1;
        public float TotalLength;                            // L1 + L2
        public float JointResidual;                          // |s1 - s2| after solve
        public string RefuseReason;
    }

    static class Generator
    {
        public const float ColinearEps = 1e-4f;      // ~0.0057 deg on |cross| — handoff to Taylor is continuous here
        public const float MinChord = 0.01f;         // metres
        public const float LargeRadius = 1e3f;       // beyond: Taylor form (float emul: arc form loses to Taylor above ~1e3)
        public const int Intervals = 10;
        public const float MinRadius = 1.0f;         // metres — validity floor only (R >= L/4 always under equal chords); drivability warning is separate

        static V2 Sub(V2 a, V2 b) => new V2(a.X - b.X, a.Y - b.Y);
        static V2 Add(V2 a, V2 b) => new V2(a.X + b.X, a.Y + b.Y);
        static V2 Scale(V2 a, float s) => new V2(a.X * s, a.Y * s);
        static float Dot(V2 a, V2 b) => a.X * b.X + a.Y * b.Y;
        static float Cross(V2 a, V2 b) => a.X * b.Y - a.Y * b.X;
        static float Len(V2 a) => (float)Math.Sqrt(a.X * a.X + a.Y * a.Y);
        public static V2 Norm(V2 a) { float l = Len(a); return l < 1e-12f ? new V2(1, 0) : new V2(a.X / l, a.Y / l); }
        static V2 PerpLeft(V2 a) => new V2(-a.Y, a.X);
        static float AngleBetween(V2 a, V2 b) => (float)Math.Atan2(Cross(a, b), Dot(a, b));
        static V2 Rotate(V2 v, float rad) { double cs = Math.Cos(rad), sn = Math.Sin(rad); return new V2((float)(v.X * cs - v.Y * sn), (float)(v.X * sn + v.Y * cs)); }
        static float WrapPi(float a) { while (a > (float)Math.PI) a -= 2f * (float)Math.PI; while (a < -(float)Math.PI) a += 2f * (float)Math.PI; return a; }

        // Biarc solve: P0 (unit tangent T0) -> P1 (unit tangent T1), equal-chord-split.
        // A circular arc's chord is parallel to the sum of its unit end tangents,
        // so:  J = P0 + s1 * norm(T0+T)  and  J = P1 - s2 * norm(T+T1).
        // The joint tangent T is parameterised as norm(lerp(T0, T1, mu)); the
        // equal-chord condition s1 == s2 selects mu (bisection over the 1-param family).
        public static Biarc Solve(V2 p0, V2 t0, V2 p1, V2 t1)
        {
            Biarc b = new Biarc { P0 = p0, T0 = t0, P1 = p1, T1 = t1 };
            V2 c = Sub(p1, p0);
            float L = Len(c);

            if (L < MinChord) { b.Status = SolveStatus.RefusedZeroChord; b.RefuseReason = "chord " + L.ToString("0.###") + " < " + MinChord; return b; }

            // input sanity (finding 7): the construction requires unit tangents; a
            // stored direction that drifted or was mis-serialised must fail loudly.
            float l0 = Len(t0), l1 = Len(t1);
            if (Math.Abs(l0 - 1f) > 0.01f || Math.Abs(l1 - 1f) > 0.01f)
            { b.Status = SolveStatus.RefusedNoJoint; b.RefuseReason = "malformed tangent (|t0|=" + l0.ToString("0.000") + " |t1|=" + l1.ToString("0.000") + ")"; return b; }

            // colinear straight guard (the ruling-18 degenerate case)
            V2 u = Norm(c);
            bool c0 = Math.Abs(Cross(t0, u)) < ColinearEps && Dot(t0, u) > 0f;
            bool c1 = Math.Abs(Cross(t1, u)) < ColinearEps && Dot(t1, u) > 0f;
            if (c0 && c1)
            {
                b.Status = SolveStatus.Straight;
                b.T = u; b.S1 = L / 2f; b.S2 = L / 2f; b.J = Add(p0, Scale(u, L / 2f));
                b.R1 = float.PositiveInfinity; b.R2 = float.PositiveInfinity;
                b.Sweep1 = 0f; b.Sweep2 = 0f;
                b.TotalLength = L;
                return b;
            }

            // CLOSED-FORM equal-chord solve (review deleg_54320be3, verified by
            // re-derivation): with a0,a1 = tangent angles relative to the chord,
            //   phi1 = -(3*a0 + a1)/2      phi2 = (a0 + 3*a1)/2
            //   s = L / (2*cos((a1-a0)/4))
            // The joint tangent is the reflection of the tangent midpoint about
            // the chord — NOT inside any lerp(t0,t1) family — so no search exists
            // to do; feasibility is exactly "both arcs minor" (|phi| < pi each).
            float beta = (float)Math.Atan2(c.Y, c.X);
            float a0 = WrapPi((float)Math.Atan2(t0.Y, t0.X) - beta);
            float a1 = WrapPi((float)Math.Atan2(t1.Y, t1.X) - beta);
            float phi1 = -(3f * a0 + a1) / 2f;
            float phi2 = (a0 + 3f * a1) / 2f;
            if (Math.Abs(phi1) >= (float)Math.PI || Math.Abs(phi2) >= (float)Math.PI)
            { b.Status = SolveStatus.RefusedNoJoint; b.RefuseReason = "reflex arc (phi1=" + phi1.ToString("0.00") + " phi2=" + phi2.ToString("0.00") + ")"; return b; }
            float delta = a1 - a0;
            float cosQuarter = (float)Math.Cos(delta / 4.0);
            if (cosQuarter < 1e-6f)
            { b.Status = SolveStatus.RefusedNoJoint; b.RefuseReason = "tangents opposed (cos quarter " + cosQuarter.ToString("0.0000") + ")"; return b; }
            float s = L / (2f * cosQuarter);

            // joint: T = t0 rotated by phi1; J = P0 + s * bisector(t0, T)
            // (bisector norm is safe: |phi1| < pi excludes t0 + T == 0)
            V2 T = Rotate(t0, phi1);
            V2 w01 = Add(t0, T); float m01 = Len(w01);
            V2 chordDir1 = m01 > 1e-6f ? new V2(w01.X / m01, w01.Y / m01) : t0;
            float s1 = s, s2 = s;
            b.T = T; b.S1 = s1; b.S2 = s2; b.JointResidual = 0f;
            b.J = Add(p0, Scale(chordDir1, s1));

            // arcs from chord + signed turn (phi1/phi2 come from the closed form above)
            b.Sweep1 = phi1; b.Sweep2 = phi2;
            // chord s = 2R sin(phi/2)
            float sinHalf1 = (float)Math.Sin(Math.Abs(phi1) / 2.0);
            float sinHalf2 = (float)Math.Sin(Math.Abs(phi2) / 2.0);
            b.R1 = Math.Abs(phi1) < 1e-5f ? float.PositiveInfinity : s1 / (2f * sinHalf1);
            b.R2 = Math.Abs(phi2) < 1e-5f ? float.PositiveInfinity : s2 / (2f * sinHalf2);
            if ((!float.IsInfinity(b.R1) && b.R1 < MinRadius) || (!float.IsInfinity(b.R2) && b.R2 < MinRadius))
            { b.Status = SolveStatus.RefusedNoJoint; b.RefuseReason = "radius floor (R1=" + b.R1.ToString("0.00") + " R2=" + b.R2.ToString("0.00") + ")"; return b; }
            // centres: left of travel for positive (ccw) turn. For |phi| < 1e-5 the
            // arc is straight (R = inf) — instead of poisoning O with p0 (finding 5),
            // park a far placeholder centre that keeps TangentAt exact: radial =
            // -perpLeft(t0) => tangent evaluates back to t0.
            b.O1 = Math.Abs(phi1) < 1e-5f ? Add(p0, Scale(PerpLeft(t0), 1e6f))
                                         : Add(p0, Scale(PerpLeft(t0), Math.Sign(phi1) * b.R1));
            b.O2 = Math.Abs(phi2) < 1e-5f ? Add(b.J, Scale(PerpLeft(T), 1e6f))
                                         : Add(b.J, Scale(PerpLeft(T), Math.Sign(phi2) * b.R2));

            float L1 = Math.Abs(phi1) < 1e-5f ? s1 : Math.Abs(phi1) * b.R1;
            float L2 = Math.Abs(phi2) < 1e-5f ? s2 : Math.Abs(phi2) * b.R2;
            b.TotalLength = L1 + L2;
            b.Status = SolveStatus.Ok;
            return b;
        }

        // Position at arc-length s along the biarc. Taylor form beyond LargeRadius.
        public static V2 PointAt(Biarc b, float s)
        {
            float L1 = Math.Abs(b.Sweep1) < 1e-5f ? b.S1 : Math.Abs(b.Sweep1) * b.R1;
            if (s <= L1) return ArcPoint(b.P0, b.T0, b.O1, b.R1, b.Sweep1, s, b.S1);
            return ArcPoint(b.J, b.T, b.O2, b.R2, b.Sweep2, s - L1, b.S2);
        }

        static V2 ArcPoint(V2 start, V2 startT, V2 centre, float r, float sweep, float s, float chord)
        {
            if (float.IsInfinity(r) || Math.Abs(sweep) < 1e-5f || r > LargeRadius)
            {
                // Taylor form: P(s) = start + T*s + (k*s^2/2)*perpLeft(T), k = sign(sweep)/r
                float k = float.IsInfinity(r) ? 0f : Math.Sign(sweep) / r;
                V2 n = new V2(-startT.Y, startT.X);
                return new V2(start.X + startT.X * s + n.X * k * s * s * 0.5f,
                             start.Y + startT.Y * s + n.Y * k * s * s * 0.5f);
            }
            float a0 = (float)Math.Atan2(start.Y - centre.Y, start.X - centre.X);
            float da = Math.Sign(sweep) * s / r;
            return new V2(centre.X + r * (float)Math.Cos(a0 + da), centre.Y + r * (float)Math.Sin(a0 + da));
        }

        // 10 intervals, even arc-length redivision (the settled law).
        public static List<V2> FillNodes(Biarc b)
        {
            List<V2> nodes = new List<V2>(Intervals + 1);
            for (int i = 0; i <= Intervals; i++) nodes.Add(PointAt(b, b.TotalLength * i / (float)Intervals));
            return nodes;
        }

        // Self-check: analytic. The arcs must pass through J and P1 and honour the
        // tangents at P0, J and P1. Any failure here is a generator defect.
        static V2 TangentAt(V2 point, V2 centre, float sweep)
        {
            V2 radial = Norm(new V2(point.X - centre.X, point.Y - centre.Y));
            return Math.Sign(sweep) >= 0 ? new V2(-radial.Y, radial.X) : new V2(radial.Y, -radial.X);
        }
        public static string Verify(Biarc b)
        {
            float tol = 0.05f;            // metres, position
            float angTol = 1e-3f;         // radians, tangent (finding 11: 0.01 was a 1 cm kink at 1 m pitch)
            float dP1 = Len(Sub(PointAt(b, b.TotalLength), b.P1));
            if (dP1 > tol) return "end miss " + dP1.ToString("0.###");
            if (b.Status == SolveStatus.Straight)
            {
                // assert the straight branch honours its own law: T == u
                if (Len(Sub(b.T, Norm(new V2(b.P1.X - b.P0.X, b.P1.Y - b.P0.Y)))) > tol) return "straight T != chord";
                return null;
            }
            float dJ = Len(Sub(PointAt(b, ArcLenTo(b)), b.J));
            if (dJ > tol) return "joint miss " + dJ.ToString("0.###");
            if (Math.Abs(AngleBetween(b.T0, TangentAt(b.P0, b.O1, b.Sweep1))) > angTol) return "start tangent off";
            if (Math.Abs(AngleBetween(b.T, TangentAt(b.J, b.O1, b.Sweep1))) > angTol) return "joint tangent A off";
            if (Math.Abs(AngleBetween(b.T, TangentAt(b.J, b.O2, b.Sweep2))) > angTol) return "joint tangent B off";
            if (Math.Abs(AngleBetween(b.T1, TangentAt(b.P1, b.O2, b.Sweep2))) > angTol) return "end tangent off";
            return null;
        }

        static float AngleBetweenLocal(V2 a, V2 b) => (float)Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y);

        static float ArcLenTo(Biarc b)
        {
            // arc1 length (used for the joint self-check)
            return Math.Abs(b.Sweep1) < 1e-5f ? b.S1 : Math.Abs(b.Sweep1) * b.R1;
        }
    }

    class Program
    {
        static void Main(string[] args)
        {
            int total = args.Length > 0 ? int.Parse(args[0]) : 10000;
            var rand = new Random(20261201);
            var sw = Stopwatch.StartNew();

            int ok = 0, straight = 0, refused = 0, refusedReversal = 0, refusedZero = 0, refusedNoJoint = 0;
            int verifyFails = 0, nanNodes = 0, radiiBelowWarning = 0;
            float worstPitch = 0f, bestPitch = float.MaxValue, sumPitch = 0f; int pitchSamples = 0;
            float minRadiusSeen = float.MaxValue, maxRadiusSeen = 0f;
            float worstStraightWobble = 0f; // max node distance from the ideal straight line
            List<string> firstFails = new List<string>();
            var pitchByBucket = new Dictionary<string, List<float>>();

            V2 RandDir(Random r) { double a = r.NextDouble() * 2 * Math.PI; return new V2((float)Math.Cos(a), (float)Math.Sin(a)); }
            V2 Rot(V2 v, double rad) { double c = Math.Cos(rad), s = Math.Sin(rad); return new V2((float)(v.X * c - v.Y * s), (float)(v.X * s + v.Y * c)); }

            void RunCase(string bucket, V2 p0, V2 t0, V2 p1, V2 t1)
            {
                Biarc b = Generator.Solve(p0, t0, p1, t1);
                switch (b.Status)
                {
                    case SolveStatus.Ok: ok++; break;
                    case SolveStatus.Straight: straight++; break;
                    case SolveStatus.RefusedReversal: refusedReversal++; refused++; return;
                    case SolveStatus.RefusedZeroChord: refusedZero++; refused++; return;
                    default: refusedNoJoint++; refused++; return;
                }

                string vfail = Generator.Verify(b);
                if (vfail != null)
                {
                    verifyFails++;
                    if (firstFails.Count < 8) firstFails.Add(bucket + ": " + vfail);
                }

                List<V2> nodes = Generator.FillNodes(b);
                foreach (V2 n in nodes)
                    if (float.IsNaN(n.X) || float.IsNaN(n.Y) || float.IsInfinity(n.X) || float.IsInfinity(n.Y)) { nanNodes++; break; }

                // pitch stats (metres along the curve / 10)
                float pitch = b.TotalLength / Generator.Intervals;
                sumPitch += pitch; pitchSamples++;
                if (pitch > worstPitch) worstPitch = pitch;
                if (pitch < bestPitch) bestPitch = pitch;
                if (!pitchByBucket.TryGetValue(bucket, out var list)) pitchByBucket[bucket] = list = new List<float>();
                list.Add(pitch);

                if (b.Status == SolveStatus.Ok)
                {
                    minRadiusSeen = Math.Min(minRadiusSeen, Math.Min(b.R1, b.R2));
                    maxRadiusSeen = Math.Max(maxRadiusSeen, Math.Min(b.R1, b.R2));
                    if (Math.Min(b.R1, b.R2) < 3f) radiiBelowWarning++; // drivability warning (finding 9), not a refusal
                }

                // straight-wobble: for the colinear bucket, distance of every node from the exact line
                if (b.Status == SolveStatus.Straight)
                {
                    V2 u = Generator.Norm(new V2(p1.X - p0.X, p1.Y - p0.Y));
                    foreach (V2 n in nodes)
                    {
                        V2 rel = new V2(n.X - p0.X, n.Y - p0.Y);
                        float dist = Math.Abs(rel.X * u.Y - rel.Y * u.X);
                        if (dist > worstStraightWobble) worstStraightWobble = dist;
                    }
                }
            }

            int per = total / 11;
            for (int i = 0; i < total; i++)
            {
                bool mapEdge = rand.Next(2) == 0;
                float bx = mapEdge ? 7000f + rand.Next(1000) : rand.Next(200);
                float by = mapEdge ? -8000f + rand.Next(-500, 500) : rand.Next(200);
                V2 p0 = new V2(bx, by);
                V2 dir = RandDir(rand);
                double L = 5.0 + rand.NextDouble() * 10.0;
                int kind = i / per;
                V2 t0 = dir, t1 = dir; V2 p1 = new V2(p0.X + dir.X * (float)L, p0.Y + dir.Y * (float)L);
                switch (kind)
                {
                    case 0: // exact colinear straight
                        RunCase("straight", p0, t0, p1, t1); break;
                    case 1: // near-straight perturbation
                        double eps = rand.NextDouble() * 0.01;
                        t1 = Rot(dir, eps); t0 = Rot(dir, -eps * 0.5);
                        RunCase("near-straight", p0, t0, p1, t1); break;
                    case 2: // gentle
                        double g = (rand.NextDouble() - 0.5) * 30 * Math.PI / 180;
                        t1 = Rot(dir, g); p1 = new V2(p0.X + (float)(Math.Cos(g / 2) * L) * dir.X - (float)(Math.Sin(g / 2) * L) * dir.Y,
                                                     p0.Y + (float)(Math.Sin(g / 2) * L) * dir.X + (float)(Math.Cos(g / 2) * L) * dir.Y);
                        RunCase("gentle", p0, t0, p1, t1); break;
                    case 3: // corner
                        double a3 = (rand.NextDouble() * 90 + 30) * Math.PI / 180 * (rand.Next(2) == 0 ? 1 : -1);
                        t1 = Rot(dir, a3);
                        p1 = new V2(p0.X + (float)(Math.Cos(a3 / 2) * L) * dir.X - (float)(Math.Sin(a3 / 2) * L) * dir.Y,
                                   p0.Y + (float)(Math.Sin(a3 / 2) * L) * dir.X + (float)(Math.Cos(a3 / 2) * L) * dir.Y);
                        RunCase("corner", p0, t0, p1, t1); break;
                    case 4: // tight
                        double a4 = (120 + rand.NextDouble() * 50) * Math.PI / 180 * (rand.Next(2) == 0 ? 1 : -1);
                        t1 = Rot(dir, a4);
                        p1 = new V2(p0.X + (float)(Math.Cos(a4 / 2) * L) * dir.X - (float)(Math.Sin(a4 / 2) * L) * dir.Y,
                                   p0.Y + (float)(Math.Sin(a4 / 2) * L) * dir.X + (float)(Math.Cos(a4 / 2) * L) * dir.Y);
                        RunCase("tight", p0, t0, p1, t1); break;
                    case 5: // near-reversal (expect refusal or extreme arcs)
                        double a5 = (170 + rand.NextDouble() * 9.5) * Math.PI / 180 * (rand.Next(2) == 0 ? 1 : -1);
                        t1 = Rot(dir, a5); p1 = new V2(p0.X + dir.X * (float)L * 0.3f, p0.Y + dir.Y * (float)L * 0.3f);
                        RunCase("near-reversal", p0, t0, p1, t1); break;
                    case 6: // random hostile
                        t0 = RandDir(rand); t1 = RandDir(rand);
                        p1 = new V2(p0.X + rand.Next(-15, 15), p0.Y + rand.Next(-15, 15));
                        RunCase("hostile", p0, t0, p1, t1); break;
                    case 8: // hairpin with the chord ON the arc (real hairpin geometry, finding 13)
                        {
                            double R = 2.5 + rand.NextDouble() * 5.5;
                            double sweep = (140 + rand.NextDouble() * 36) * Math.PI / 180 * (rand.Next(2) == 0 ? 1 : -1);
                            double chord = 2 * R * Math.Sin(sweep / 2);
                            V2 mid = new V2((float)(Math.Cos(sweep / 2) * chord) * dir.X - (float)(Math.Sin(sweep / 2) * chord) * dir.Y,
                                            (float)(Math.Sin(sweep / 2) * chord) * dir.X + (float)(Math.Cos(sweep / 2) * chord) * dir.Y);
                            p1 = new V2(p0.X + mid.X, p0.Y + mid.Y);
                            t1 = Rot(dir, sweep);
                            RunCase("hairpin", p0, t0, p1, t1); break;
                        }
                    case 9: // lane change: parallel tangents, lateral offset (always refused by the old search)
                        {
                            double run = 8 + rand.NextDouble() * 4;
                            double lat = (rand.NextDouble() * 3 + 1) * (rand.Next(2) == 0 ? 1 : -1);
                            p1 = new V2(p0.X + dir.X * (float)run - dir.Y * (float)lat, p0.Y + dir.Y * (float)run + dir.X * (float)lat);
                            t1 = t0;
                            RunCase("lane-change", p0, t0, p1, t1); break;
                        }
                    case 10: // exact 180-degree U-turn (expected: refused, reflex arc)
                        {
                            double R = 3 + rand.NextDouble() * 4;
                            p1 = new V2(p0.X - dir.Y * (float)(2 * R), p0.Y + dir.X * (float)(2 * R));
                            t1 = new V2(-dir.X, -dir.Y);
                            RunCase("uturn-180", p0, t0, p1, t1); break;
                        }
                    default: // random-ish realistic: aim-relative
                        t0 = Rot(dir, (rand.NextDouble() - 0.5) * 20 * Math.PI / 180);
                        double a7 = (rand.NextDouble() - 0.5) * 100 * Math.PI / 180;
                        t1 = Rot(dir, a7);
                        p1 = new V2(p0.X + (float)(Math.Cos(a7 / 2) * L) * dir.X - (float)(Math.Sin(a7 / 2) * L) * dir.Y,
                                   p0.Y + (float)(Math.Sin(a7 / 2) * L) * dir.X + (float)(Math.Cos(a7 / 2) * L) * dir.Y);
                        RunCase("realistic", p0, t0, p1, t1); break;
                }
            }

            sw.Stop();
            Console.WriteLine("=== biarc POC sweep: " + total + " cases in " + sw.ElapsedMilliseconds + " ms ===");
            Console.WriteLine("ok=" + ok + " straight=" + straight + " refused=" + refused
                + " (reversal=" + refusedReversal + " zeroChord=" + refusedZero + " noJoint=" + refusedNoJoint + ")");
            Console.WriteLine("verify fails=" + verifyFails + "  NaN nodes=" + nanNodes + "  radii < 3 m (drivability warning): " + radiiBelowWarning);
            if (firstFails.Count > 0) { Console.WriteLine("first verify failures:"); foreach (string f in firstFails) Console.WriteLine("  " + f); }
            Console.WriteLine("pitch (m): min=" + bestPitch.ToString("0.000") + " mean=" + (sumPitch / Math.Max(1, pitchSamples)).ToString("0.000")
                + " max=" + worstPitch.ToString("0.000"));
            Console.WriteLine("radius range: min=" + (minRadiusSeen == float.MaxValue ? -1 : minRadiusSeen).ToString("0.00") + " m  max(smaller of pair)=" + maxRadiusSeen.ToString("0.00") + " m");
            Console.WriteLine("straight wobble (max node distance from exact line)=" + worstStraightWobble.ToString("0.0000") + " m");
            Console.WriteLine();
            Console.WriteLine("pitch by bucket (min / mean / max):");
            foreach (var kv in pitchByBucket)
            {
                float mn = float.MaxValue, mx = 0; double sm = 0;
                foreach (float p in kv.Value) { mn = Math.Min(mn, p); mx = Math.Max(mx, p); sm += p; }
                Console.WriteLine("  " + kv.Key.PadRight(14) + mn.ToString("0.000") + " / " + (sm / kv.Value.Count).ToString("0.000") + " / " + mx.ToString("0.000")
                    + "   (n=" + kv.Value.Count + ")");
            }
        }
    }
}
