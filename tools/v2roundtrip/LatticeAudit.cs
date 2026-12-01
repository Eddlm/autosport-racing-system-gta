// Lattice audit, headless: does an expanded V2 route respect the ~1 m assumptions the
// route-info pipeline is written against? Every window in TrackLoader is a NODE count
// (±10 for direction, ±8 for crests, ±2/±3 for slope, 8 nodes minimum per corner), and
// those counts only mean metres if the pitch is ~1 m. This measures the pitch profile of
// a whole route and flags the places where a window would read the wrong distance.
using System;
using System.Collections.Generic;
using ARS;
using Vector3 = GTA.Math.Vector3;

namespace V2RoundTrip
{
    static class LatticeAudit
    {
        public struct Report
        {
            public int Nodes;
            public float MinChain, MaxChain;      // windowed readings that assume 16/20/6 m
            public float MinPitch, MaxPitch;
            public int MinChainNode;
            public int NodesBelowHalfMetre;
            public int NodesAboveThreeMetres;
            public float RouteLength;
        }

        public static Report Run(List<Vector3> nodes, bool circuit)
        {
            var r = new Report { Nodes = nodes.Count, MinChain = float.MaxValue, MaxChain = 0f, MinPitch = float.MaxValue, MaxPitch = 0f };
            if (nodes.Count < 2) return r;

            for (int i = 0; i + 1 < nodes.Count; i++)
            {
                float d = Dist(nodes[i], nodes[i + 1]);
                r.RouteLength += d;
                if (d < r.MinPitch) r.MinPitch = d;
                if (d > r.MaxPitch) r.MaxPitch = d;
                if (d < 0.85f) r.NodesBelowHalfMetre++;
                if (d > 3f) r.NodesAboveThreeMetres++;
            }

            // the windowed readings the pipeline actually uses, as DISTANCES.
            // ComputePointGeometry WRAPS on a circuit and the pipeline only computes
            // interior nodes on a point-to-point route — mirror both, or the audit
            // reports boundary artifacts instead of real readings.
            for (int i = 0; i < nodes.Count; i++)
            {
                int a = Window(i - 10, nodes.Count, circuit), b = Window(i + 10, nodes.Count, circuit);
                if (a < 0 || b < 0) continue;
                float chain20 = Dist(nodes[a], nodes[b]);
                if (chain20 < r.MinChain) r.MinChain = chain20;
                if (chain20 > r.MaxChain) r.MaxChain = chain20;

                int c = Window(i - 8, nodes.Count, circuit), e = Window(i + 8, nodes.Count, circuit);
                if (c < 0 || e < 0) continue;
                float crest = Dist(nodes[c], nodes[e]);   // the "16 m chord" comment
                if (crest < r.MinChain) { r.MinChain = crest; r.MinChainNode = i; }
                if (crest > r.MaxChain) r.MaxChain = crest;
            }
            if (r.MinChain == float.MaxValue) r.MinChain = 0f;
            return r;
        }

        // Wrap on a circuit; on a point-to-point route the pipeline skips the end bands,
        // so out-of-range reads are "not computed" (-1), exactly like ComputePointGeometry.
        static int Window(int v, int n, bool circuit)
        {
            if (circuit) return ((v % n) + n) % n;
            return v < 0 || v >= n ? -1 : v;
        }

        
        static float Dist(Vector3 a, Vector3 b)
        {
            float dx = a.X - b.X, dy = a.Y - b.Y, dz = a.Z - b.Z;
            return (float)Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }
    }
}
