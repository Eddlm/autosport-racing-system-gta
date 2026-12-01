// One span = one biarc: the V2 route generator (docs/working/TRACK-CREATOR-V2-PLAN.md).
// Closed-form equal-chord split, proven by the 10k-case sweep in tools/biarc-poc:
// two circular arcs joined G1, evenly divided by arc length. The metre is the law:
// N = NodeCountFor(length) ≈ 1 m per node, the lattice is the derived cache
// (ruling 7: the count per span varies with the span's length).
// Pure geometry: X/Y horizontal plane, no World calls (the creator raycasts nodes
// as its own post-pass); node Z interpolates along the arc (D1 ruling).
using GTA.Math;
using System;

namespace ARS
{
    enum BiarcSpanStatus { Ok, Straight, RefusedZeroChord, RefusedNoJoint }

    // Span summary for the caller's log — radii belong in the log, never the file.
    struct BiarcSpan
    {
        public BiarcSpanStatus Status;
        public string RefuseReason;
        public float Radius1, Radius2;   // metres; infinite on a straight half
        public float Sweep1, Sweep2;     // signed radians
        public float TotalLength;       // L1 + L2, metres
        public int NodeCount;           // N for this span (0 on refusal); nodes 0..N inclusive
    }

    static class BiarcGenerator
    {
        public const int MinNodes = 4;     // floor per span — a degenerate span still carries a lattice
        public const int MaxNodes = 200;   // authoring cap — the creator refuses longer spans

        // Pitch floor, the one statement of it. NodeCountFor floors a short span to MinNodes,
        // so a short span's pitch is L / MinNodes: the lattice gets DENSER as the span gets
        // shorter, and every consumer window downstream counts NODES, not metres — a pitch
        // under 1 m silently shrinks the ±2/±4/±8/±10-node windows and the 200-step metre
        // walk by the same factor. 3.5 m is MinNodes / 0.875: the shortest span whose
        // floor-pitch still sits inside this law's own -12.5% band for N=4. Anything below
        // it is a hand-edited or corrupted file, and the loader refuses it.
        public const float MinSpanMetres = 3.5f;
        const float ColinearEps = 1e-4f;          // ~0.0057 deg on |cross|
        const float MinChord = 0.01f;             // metres
        const float LargeRadius = 1e3f;            // beyond: Taylor form (arc form loses to Taylor above ~1e3 in float)
        const float MinRadius = 1f;               // validity floor; drivability is the caller's judgement

        // Node count law (ruling 7), ONE rounding site so every caller agrees:
        // round-half-up, so a midpoint length never splits its vote between call sites.
        // Pitch = length / N, tolerance ±0.5/N (±12.5% at N=4, ±5% from N=10 up).
        public static int NodeCountFor(float totalLengthMetres)
        {
            int n = (int)Math.Floor(totalLengthMetres + 0.5f);
            return n < MinNodes ? MinNodes : n;
        }

        struct Pt2 { public float X, Y; public Pt2(float x, float y) { X = x; Y = y; } }

        class Biarc
        {
            public BiarcSpanStatus Status;
            public string RefuseReason;
            public Pt2 J, T; public float S1, S2;          // chord halves
            public float R1, Sweep1; public Pt2 O1, P0, T0;
            public float R2, Sweep2; public Pt2 O2, P1, T1;
            public float TotalLength;
        }

        static Pt2 Sub(Pt2 a, Pt2 b) => new Pt2(a.X - b.X, a.Y - b.Y);
        static Pt2 Add(Pt2 a, Pt2 b) => new Pt2(a.X + b.X, a.Y + b.Y);
        static Pt2 Scale(Pt2 a, float s) => new Pt2(a.X * s, a.Y * s);
        static float Len(Pt2 a) => (float)Math.Sqrt(a.X * a.X + a.Y * a.Y);
        static Pt2 Norm(Pt2 a) { float l = Len(a); return l < 1e-12f ? new Pt2(1, 0) : new Pt2(a.X / l, a.Y / l); }
        static Pt2 PerpLeft(Pt2 a) => new Pt2(-a.Y, a.X);
        static Pt2 Rotate(Pt2 v, float rad)
        { double cs = Math.Cos(rad), sn = Math.Sin(rad); return new Pt2((float)(v.X * cs - v.Y * sn), (float)(v.X * sn + v.Y * cs)); }
        static float WrapPi(float a)
        { while (a > (float)Math.PI) a -= 2f * (float)Math.PI; while (a < -(float)Math.PI) a += 2f * (float)Math.PI; return a; }

        // Solve one span from anchor p0 (unit direction dir0) to anchor p1 (unit direction dir1).
        // The node count is the length law: N = NodeCountFor(TotalLength) — as many ~1 m
        // nodes as the arc fits (ruling 7). The caller-owned buffer is filled with
        // N + 1 positions evenly divided by arc length ONLY if it is large enough; a small
        // or null buffer turns the call into a pure measure (NodeCount still returned), so
        // callers never need a "re-solve to learn N" path. Only the X/Y projection of the
        // directions drives the geometry (normalised here — a 3D direction with a vertical
        // component is accepted per D1/D4); only a vertical direction refuses. Node Z
        // interpolates from p0.Z to p1.Z along the arc. On any refusal the buffer is left
        // untouched and NodeCount is 0.
        public static BiarcSpan Solve(Vector3 p0, Vector3 dir0, Vector3 p1, Vector3 dir1, Vector3[] nodes)
        {
            BiarcSpan span = new BiarcSpan();

            float h0 = (float)Math.Sqrt(dir0.X * dir0.X + dir0.Y * dir0.Y);
            float h1 = (float)Math.Sqrt(dir1.X * dir1.X + dir1.Y * dir1.Y);
            if (h0 < 1e-6f || h1 < 1e-6f)
            {
                span.Status = BiarcSpanStatus.RefusedNoJoint;
                span.RefuseReason = "no horizontal component (vertical aim or degenerate spacing)";
                return span;
            }

            Biarc b = SolveCore(new Pt2(p0.X, p0.Y), new Pt2(dir0.X / h0, dir0.Y / h0),
                                new Pt2(p1.X, p1.Y), new Pt2(dir1.X / h1, dir1.Y / h1));

            span.Status = b.Status;
            span.RefuseReason = b.RefuseReason;
            if (b.Status == BiarcSpanStatus.RefusedZeroChord || b.Status == BiarcSpanStatus.RefusedNoJoint) return span;

            span.Radius1 = b.R1; span.Radius2 = b.R2;
            span.Sweep1 = b.Sweep1; span.Sweep2 = b.Sweep2;
            span.TotalLength = b.TotalLength;
            span.NodeCount = NodeCountFor(b.TotalLength);

            if (nodes == null || nodes.Length < span.NodeCount + 1) return span;   // measure mode

            for (int i = 0; i <= span.NodeCount; i++)
            {
                Pt2 p = PointAt(b, b.TotalLength * i / (float)span.NodeCount);
                nodes[i] = new Vector3(p.X, p.Y, p0.Z + (p1.Z - p0.Z) * (i / (float)span.NodeCount));
            }
            return span;
        }

        // Closed-form equal-chord biarc: a circular arc's chord is parallel to the sum of
        // its unit end tangents. With a0, a1 = tangent angles relative to the chord,
        //   phi1 = -(3*a0 + a1)/2      phi2 = (a0 + 3*a1)/2      s = L / (2*cos((a1-a0)/4))
        // The joint tangent is the reflection of the tangent midpoint about the chord,
        // so there is no search — feasibility is exactly "both arcs minor" (|phi| < pi each).
        static Biarc SolveCore(Pt2 p0, Pt2 t0, Pt2 p1, Pt2 t1)
        {
            Biarc b = new Biarc { P0 = p0, T0 = t0, P1 = p1, T1 = t1 };
            Pt2 c = Sub(p1, p0);
            float L = Len(c);

            if (L < MinChord)
            { b.Status = BiarcSpanStatus.RefusedZeroChord; b.RefuseReason = "chord " + L.ToString("0.###") + " < " + MinChord; return b; }

            // the construction requires unit tangents; a direction that drifted or was
            // mis-serialised must fail loudly, not silently reshape the span
            float l0 = Len(t0), l1 = Len(t1);
            if (Math.Abs(l0 - 1f) > 0.01f || Math.Abs(l1 - 1f) > 0.01f)
            {
                b.Status = BiarcSpanStatus.RefusedNoJoint;
                b.RefuseReason = "malformed tangent (|t0|=" + l0.ToString("0.000") + " |t1|=" + l1.ToString("0.000") + ")";
                return b;
            }

            // colinear straight guard: the degenerate case is a straight line, not a search
            Pt2 u = Norm(c);
            bool c0 = Math.Abs(t0.X * u.Y - t0.Y * u.X) < ColinearEps && (t0.X * u.X + t0.Y * u.Y) > 0f;
            bool c1 = Math.Abs(t1.X * u.Y - t1.Y * u.X) < ColinearEps && (t1.X * u.X + t1.Y * u.Y) > 0f;
            if (c0 && c1)
            {
                b.Status = BiarcSpanStatus.Straight;
                b.T = u; b.S1 = L / 2f; b.S2 = L / 2f; b.J = Add(p0, Scale(u, L / 2f));
                b.R1 = float.PositiveInfinity; b.R2 = float.PositiveInfinity;
                b.Sweep1 = 0f; b.Sweep2 = 0f;
                b.TotalLength = L;
                return b;
            }

            float beta = (float)Math.Atan2(c.Y, c.X);
            float a0 = WrapPi((float)Math.Atan2(t0.Y, t0.X) - beta);
            float a1 = WrapPi((float)Math.Atan2(t1.Y, t1.X) - beta);
            float phi1 = -(3f * a0 + a1) / 2f;
            float phi2 = (a0 + 3f * a1) / 2f;
            if (Math.Abs(phi1) >= (float)Math.PI || Math.Abs(phi2) >= (float)Math.PI)
            { b.Status = BiarcSpanStatus.RefusedNoJoint; b.RefuseReason = "reflex arc (phi1=" + phi1.ToString("0.00") + " phi2=" + phi2.ToString("0.00") + ")"; return b; }

            float cosQuarter = (float)Math.Cos((a1 - a0) / 4.0);
            if (cosQuarter < 1e-6f)
            { b.Status = BiarcSpanStatus.RefusedNoJoint; b.RefuseReason = "tangents opposed (cos quarter " + cosQuarter.ToString("0.0000") + ")"; return b; }
            float s = L / (2f * cosQuarter);

            // joint: T = t0 rotated by phi1; J = P0 + s * bisector(t0, T)
            Pt2 T = Rotate(t0, phi1);
            Pt2 w01 = Add(t0, T); float m01 = Len(w01);
            Pt2 chordDir1 = m01 > 1e-6f ? new Pt2(w01.X / m01, w01.Y / m01) : t0;
            b.T = T; b.S1 = s; b.S2 = s;
            b.J = Add(p0, Scale(chordDir1, s));

            b.Sweep1 = phi1; b.Sweep2 = phi2;
            // chord s = 2R sin(phi/2)
            float sinHalf1 = (float)Math.Sin(Math.Abs(phi1) / 2.0);
            float sinHalf2 = (float)Math.Sin(Math.Abs(phi2) / 2.0);
            b.R1 = Math.Abs(phi1) < 1e-5f ? float.PositiveInfinity : s / (2f * sinHalf1);
            b.R2 = Math.Abs(phi2) < 1e-5f ? float.PositiveInfinity : s / (2f * sinHalf2);
            if ((!float.IsInfinity(b.R1) && b.R1 < MinRadius) || (!float.IsInfinity(b.R2) && b.R2 < MinRadius))
            { b.Status = BiarcSpanStatus.RefusedNoJoint; b.RefuseReason = "radius floor (R1=" + b.R1.ToString("0.00") + " R2=" + b.R2.ToString("0.00") + ")"; return b; }

            // centres: left of travel for positive (ccw) turn; a straight half parks a far
            // placeholder centre that keeps the tangent evaluation exact
            b.O1 = Math.Abs(phi1) < 1e-5f ? Add(p0, Scale(PerpLeft(t0), 1e6f))
                                          : Add(p0, Scale(PerpLeft(t0), Math.Sign(phi1) * b.R1));
            b.O2 = Math.Abs(phi2) < 1e-5f ? Add(b.J, Scale(PerpLeft(T), 1e6f))
                                          : Add(b.J, Scale(PerpLeft(T), Math.Sign(phi2) * b.R2));

            float L1 = Math.Abs(phi1) < 1e-5f ? s : Math.Abs(phi1) * b.R1;
            float L2 = Math.Abs(phi2) < 1e-5f ? s : Math.Abs(phi2) * b.R2;
            b.TotalLength = L1 + L2;
            b.Status = BiarcSpanStatus.Ok;
            return b;
        }

        // Position at arc length s along the biarc.
        static Pt2 PointAt(Biarc b, float s)
        {
            float L1 = Math.Abs(b.Sweep1) < 1e-5f ? b.S1 : Math.Abs(b.Sweep1) * b.R1;
            if (s <= L1) return ArcPoint(b.P0, b.T0, b.O1, b.R1, b.Sweep1, s);
            return ArcPoint(b.J, b.T, b.O2, b.R2, b.Sweep2, s - L1);
        }

        static Pt2 ArcPoint(Pt2 start, Pt2 startT, Pt2 centre, float r, float sweep, float s)
        {
            if (float.IsInfinity(r) || Math.Abs(sweep) < 1e-5f || r > LargeRadius)
            {
                // Taylor form: P(s) = start + T*s + (k*s^2/2)*perpLeft(T), k = sign(sweep)/r
                float k = float.IsInfinity(r) ? 0f : Math.Sign(sweep) / r;
                return new Pt2(start.X + startT.X * s - startT.Y * k * s * s * 0.5f,
                               start.Y + startT.Y * s + startT.X * k * s * s * 0.5f);
            }
            float a0 = (float)Math.Atan2(start.Y - centre.Y, start.X - centre.X);
            float da = Math.Sign(sweep) * s / r;
            return new Pt2(centre.X + r * (float)Math.Cos(a0 + da), centre.Y + r * (float)Math.Sin(a0 + da));
        }
    }
}
