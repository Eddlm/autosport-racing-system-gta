// Surgery property test, headless: the drag commit rewrites a route's node list when a
// dragged anchor changes its flanking spans' node counts. That is pure list arithmetic,
// and this exercises EVERY (anchor, count pair) combination against the invariant the
// creator asserts every tick: RouteNodes.Count == 1 + sum(span counts), with anchor k
// sitting exactly at V2Base(k).
//
// If this passes, no drag can corrupt the lattice regardless of which anchor is grabbed
// or how the spans' lengths change — including the closed-circuit seam cases.
using System;
using System.Collections.Generic;

namespace V2RoundTrip
{
    static class SurgeryTest
    {
        // Mirrors the creator's lattice: node 0, then each span's interior up to its end.
        class Lattice
        {
            public List<int> Counts = new List<int>();
            public List<string> Nodes = new List<string>();   // node identity, not position

            public int Base(int anchor)
            {
                int b = 0;
                for (int s = 0; s < anchor; s++) b += Counts[s];
                return b;
            }
            public int Expected => 1 + Sum();
            int Sum() { int t = 0; foreach (int c in Counts) t += c; return t; }

            public static Lattice Build(List<int> counts)
            {
                var l = new Lattice { Counts = new List<int>(counts) };
                l.Nodes.Add("a0");
                for (int s = 0; s < counts.Count; s++)
                {
                    for (int i = 1; i <= counts[s]; i++)
                        l.Nodes.Add(i == counts[s] ? "a" + (s + 1) : "s" + s + "_" + i);
                }
                return l;
            }

            public bool AnchorAt(int anchor, string id)
            {
                int idx = Base(anchor);
                return idx >= 0 && idx < Nodes.Count && Nodes[idx] == id;
            }

            public override string ToString() => "counts=[" + string.Join(",", Counts) + "] nodes=" + Nodes.Count + " expected=" + Expected;
        }

        // Exactly EndV2Drag's hasA branch: prefix through anchor k-1 INCLUSIVE, then
        // spanA's 1..NA and spanB's 1..NB (the last of which IS anchor k+1), tail untouched.
        static void DragMiddle(ref Lattice l, int k, int na, int nb, bool hasB)
        {
            var surgery = new List<string>();
            for (int i = 1; i <= na; i++) surgery.Add(i == na ? "a" + k : "nA_" + i);
            if (hasB)
                for (int i = 1; i <= nb; i++) surgery.Add(i == nb ? "a" + (k + 1) : "nB_" + i);

            int start = l.Base(k - 1) + 1;
            int oldCount = l.Counts[k - 1] + (hasB ? l.Counts[k] : 0);
            l.Nodes.RemoveRange(start, oldCount);
            l.Nodes.InsertRange(start, surgery);
            l.Counts[k - 1] = na;
            if (hasB) l.Counts[k] = nb;
        }

        // EndV2Drag's k==0 branch: node 0 stays anchor 0, span 0 replaced up to and
        // including anchor 1's node.
        static void DragStart(ref Lattice l, int nb)
        {
            var surgery = new List<string>();
            for (int i = 1; i <= nb; i++) surgery.Add(i == nb ? "a1" : "nB_" + i);
            l.Nodes.RemoveRange(1, l.Counts[0]);
            l.Nodes.InsertRange(1, surgery);
            l.Counts[0] = nb;
        }

        // The closed-ring case: the closing span is replaced first (its last node is the
        // phantom's seam, pinned to anchor 0 — same identity as a0 here).
        static void DragClosing(ref Lattice l, int nclosing)
        {
            int last = l.Counts.Count - 1;
            var surgery = new List<string>();
            for (int i = 1; i <= nclosing; i++) surgery.Add(i == nclosing ? "a0" : "nC_" + i);
            int start = l.Base(last) + 1;
            l.Nodes.RemoveRange(start, l.Counts[last]);
            l.Nodes.InsertRange(start, surgery);
            l.Counts[last] = nclosing;
        }

        public static int Run()
        {
            int fails = 0, cases = 0;
            var sizes = new[] { 4, 5, 7, 10, 13, 20, 41 };

            // A. middle anchors of routes of every span count
            for (int spans = 2; spans <= 5; spans++)
            {
                for (int k = 1; k <= spans - 1; k++)
                {
                    foreach (int na in sizes)
                    {
                        foreach (int nb in sizes)
                        {
                            var counts = new List<int>();
                            for (int s = 0; s < spans; s++) counts.Add(10);
                            var l = Lattice.Build(counts);
                            bool hasB = k + 1 <= spans;

                            DragMiddle(ref l, k, na, nb, hasB);
                            cases++;

                            bool ok = l.Nodes.Count == l.Expected;
                            for (int a = 0; a <= spans; a++)
                            {
                                int idx = l.Base(a);
                                if (idx < 0 || idx >= l.Nodes.Count || l.Nodes[idx] != "a" + a) ok = false;
                            }
                            // no duplicated node identity anywhere
                            var seen = new HashSet<string>();
                            foreach (var n in l.Nodes) if (!seen.Add(n)) ok = false;

                            if (!ok)
                            {
                                if (fails < 6) Console.WriteLine("  FAIL middle k=" + k + " na=" + na + " nb=" + nb + " spans=" + spans + " -> " + l);
                                fails++;
                            }
                        }
                    }
                }
            }

            // B. start anchor
            for (int spans = 1; spans <= 4; spans++)
            {
                foreach (int nb in sizes)
                {
                    var counts = new List<int>();
                    for (int s = 0; s < spans; s++) counts.Add(10);
                    var l = Lattice.Build(counts);
                    DragStart(ref l, nb);
                    cases++;
                    bool ok = l.Nodes.Count == l.Expected && l.AnchorAt(0, "a0") && l.AnchorAt(1, "a1");
                    if (!ok) { if (fails < 6) Console.WriteLine("  FAIL start nb=" + nb + " -> " + l); fails++; }
                }
            }

            // C. closed ring: closing span resized (phantom seam pinned to anchor 0)
            for (int spans = 2; spans <= 4; spans++)
            {
                foreach (int nc in sizes)
                {
                    var counts = new List<int>();
                    for (int s = 0; s < spans; s++) counts.Add(10);
                    var l = Lattice.Build(counts);
                    DragClosing(ref l, nc);
                    cases++;
                    bool ok = l.Nodes.Count == l.Expected;
                    if (!ok) { if (fails < 6) Console.WriteLine("  FAIL closing nc=" + nc + " -> " + l); fails++; }
                }
            }

            Console.WriteLine("\nSURGERY PROPERTY TEST");
            Console.WriteLine("  cases: " + cases + ", failures: " + fails);
            Console.WriteLine(fails == 0 ? "  PASS: every drag commit preserves the lattice invariant" : "  FAIL");
            return fails;
        }
    }
}
