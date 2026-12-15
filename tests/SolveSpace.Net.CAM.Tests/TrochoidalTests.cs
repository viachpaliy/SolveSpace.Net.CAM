using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using static SolveSpace.CAM.Tests.AdaptiveTests;
using static SolveSpace.CAM.Tests.PocketTests;

namespace SolveSpace.CAM.Tests;

public class TrochoidalTests(ITestOutputHelper output)
{
    private const double D = 6, W = 10, R = W / 2 - D / 2, Advance = 0.6;

    /// <summary>Brute-force distance to a polyline.</summary>
    private static double LineDist(IReadOnlyList<Vector> line, double x, double y)
    {
        var p = new Point2d(x, y);
        double best = double.PositiveInfinity;
        for (int k = 0; k + 1 < line.Count; k++)
            best = Math.Min(best, p.DistanceToLine(line[k].ProjectXy(), (line[k + 1] - line[k]).ProjectXy(), true));
        return best;
    }

    private static TrochoidalSlot Make(IEnumerable<Vector> line, bool climb = true)
    {
        var slot = new TrochoidalSlot(line) { Width = W, Stepover = Advance, Climb = climb, Feed = 1500, PlungeFeed = 300 };
        slot.SetCutter(new CylCutter(D, 20));
        slot.Top = 0;
        slot.SetLevels([-1.0]);
        return slot;
    }

    private static Vector[] Pts(params (double x, double y)[] p) => p.Select(q => new Vector(q.x, q.y, 0)).ToArray();

    public static IEnumerable<object[]> Lines()
    {
        yield return ["straight", Pts((0, 0), (40, 0))];
        yield return ["L corner", Pts((0, 0), (30, 0), (30, 25))];
        yield return ["acute bend", Pts((0, 0), (30, 0), (5, 12))];
        yield return ["zigzag", Pts((0, 0), (10, 8), (20, 0), (30, 8), (40, 0))];
        yield return ["closed square", Pts((0, 0), (30, 0), (30, 20), (0, 20), (0, 0))];
    }

    [Theory]
    [MemberData(nameof(Lines))]
    public void StaysInTheSlot_ClearsIt_AndCutsNarrow(string name, Vector[] line)
    {
        TrochoidalSlot slot = Make(line);
        slot.Run();
        Assert.Equal(R, slot.LoopRadius, 12);
        Toolpath tp = slot.GetPath();
        List<Move> moves = CuttingMoves(tp, 0);

        // never wider than the slot: every tool position within R of the centre line
        foreach (Move m in moves)
        {
            int n = Math.Max(1, (int)Math.Ceiling((m.B - m.A).XyNorm() / 0.02));
            for (int k = 0; k <= n; k++)
            {
                Vector p = m.A + (m.B - m.A) * ((double)k / n);
                double d = LineDist(line, p.X, p.Y);
                Assert.True(d <= R + 1e-9, $"{name}: tool centre {p} is {d} from the centre line (loop radius {R})");
            }
        }

        // the whole slot is cut
        var segs = moves.Select(m => (a: m.A.ProjectXy(), d: (m.B - m.A).ProjectXy())).ToList();
        BBox bb = BBox.FromPoints(line);
        for (double x = bb.MinP.X - W / 2; x <= bb.MaxP.X + W / 2; x += 0.25)
            for (double y = bb.MinP.Y - W / 2; y <= bb.MaxP.Y + W / 2; y += 0.25)
            {
                if (LineDist(line, x, y) > W / 2 - 0.01) continue;
                var q = new Point2d(x, y);
                Assert.True(segs.Any(s => q.DistanceToLine(s.a, s.d, true) <= D / 2 + 1e-6), $"{name}: ({x}, {y}) is not cut");
            }

        // width of cut, measured on 1 mm stretches of the trochoid in solid stock. Area per
        // length of the tool centre's travel overstates it: the cutting edge runs on radius
        // R + r while the centre runs on R, so it is scaled back to the edge.
        var stock = new Stock(Region(Rect(bb.MinP.X - 10, bb.MinP.Y - 10, bb.MaxP.X + 10, bb.MaxP.Y + 10)), 0.05);
        int ringStart = moves.Count - slot.GetFinishingRings().Sum(r => r.Count + 1);
        double acc = 0, accLen = 0, maxW = 0, total = 0, over = 0;
        for (int k = 0; k < moves.Count; k++)
        {
            Move m = moves[k];
            double area = stock.Remove(m.A, m.B, D / 2);
            if (!m.Horizontal || k >= ringStart) continue;
            acc += area;
            accLen += (m.B - m.A).XyNorm();
            if (accLen < 1.0) continue;
            double w = acc / accLen * R / (R + D / 2);
            maxW = Math.Max(maxW, w);
            total += accLen;
            if (w > Advance) over += accLen;
            acc = accLen = 0;
        }
        output.WriteLine($"{name}: {moves.Count} moves, trochoid {total:F0} mm, widest cut at the edge {maxW:F3} " +
                         $"(advance {Advance}), above the advance {100 * over / total:F1} %");
        // the cut is never wider than about one advance (the moving centre adds a little)
        Assert.True(maxW <= 1.1 * Advance, $"{name}: width of cut {maxW:F3}");
    }

    [Fact]
    public void OpenSlot_RingFollowsTheWalls_AndStartsAtTheEndCap()
    {
        foreach (bool climb in new[] { true, false })
        {
            TrochoidalSlot slot = Make(Pts((0, 0), (40, 0)), climb);
            slot.Run();
            IReadOnlyList<Vector> ring = Assert.Single(slot.GetFinishingRings());
            foreach (Vector p in ring) Assert.InRange(LineDist(slot.CentreLine, p.X, p.Y), R - ChordSag(slot), R + 1e-9);
            // straight walls exactly at R, the ring starts at the apex of the end cap where the trochoid ends
            Assert.All(ring.Where(p => p.X > 1e-6 && p.X < 40 - 1e-6), p => Assert.Equal(R, Math.Abs(p.Y), 9));
            // both walls are crossed at x = 20 exactly at -R and +R
            var ys = Enumerable.Range(0, ring.Count).Select(k => (a: ring[k], b: ring[(k + 1) % ring.Count]))
                .Where(e => (e.a.X - 20) * (e.b.X - 20) < 0)
                .Select(e => e.a.Y + (20 - e.a.X) / (e.b.X - e.a.X) * (e.b.Y - e.a.Y)).OrderBy(y => y).ToList();
            Assert.Equal(2, ys.Count);
            Assert.Equal(-R, ys[0], 9);
            Assert.Equal(R, ys[1], 9);
            Assert.Equal(40 + R, ring[0].X, 6);
            Assert.Equal(0, ring[0].Y, 6);
            Assert.Equal(climb, ToolpathBuilder.IsCounterClockwise(ring.ToList()));

            Toolpath tp = slot.GetPath();
            Assert.All(tp.Commands.Where(c => c.NormalizedName is "G2" or "G3"), c => Assert.Equal(climb ? "G3" : "G2", c.NormalizedName));
            // one layer: retract, rapid over, rapid down, (helix, trochoid, ring), final retract
            Assert.Equal(4, tp.Commands.Count(c => c.NormalizedName == "G0"));
            // the loops turn the same way as the helix
            List<Vector> tr = slot.GetTrochoid().Take(20).ToList();
            Assert.Equal(climb, ToolpathBuilder.IsCounterClockwise(tr));
        }
    }

    private static double ChordSag(TrochoidalSlot s) => s.ChordTolerance + 1e-9;

    [Fact]
    public void ClosedSlot_OuterRingCcw_InnerRingCw_ForClimb()
    {
        TrochoidalSlot slot = Make(Pts((0, 0), (30, 0), (30, 20), (0, 20), (0, 0)));
        slot.Run();
        Assert.True(slot.IsClosed);
        var rings = slot.GetFinishingRings();
        Assert.Equal(2, rings.Count);
        IReadOnlyList<Vector> outer = rings.MaxBy(r => r.Max(p => p.X))!, inner = rings.MinBy(r => r.Max(p => p.X))!;
        Assert.True(ToolpathBuilder.IsCounterClockwise(outer.ToList()));
        Assert.False(ToolpathBuilder.IsCounterClockwise(inner.ToList()));
        // the inner wall has sharp corners at (R, R) ... ; the outer one is rounded
        Assert.Contains(inner, p => Math.Abs(p.X - R) < 1e-9 && Math.Abs(p.Y - R) < 1e-9);
        Assert.Same(outer, rings[0]);   // the trochoid ends outwards at the start corner
        Assert.True(VectorOps.XyDistance(slot.GetTrochoid()[^1], outer[0]) <= slot.ChordTolerance);
    }

    [Fact]
    public void Depths_HelixFromTheLevelAbove_AndCurvesInput()
    {
        var curves = new SBezierList();
        curves.L.Add(SBezier.From(new Vector(20, 0, 0), new Vector(0, 0, 0)));  // given backwards
        curves.L.Add(SBezier.From(new Vector(20, 0, 0), new Vector(20, 10, 0)));
        curves.L.AddRange(SBezier.CircleArcs(new Vector(30, 10, 0), Vector.UnitZ, new Vector(20, 10, 0), -Math.PI / 2));
        TrochoidalSlot slot = TrochoidalSlot.FromCurves(curves, chordTol: 0.01);
        Assert.Equal(new Vector(0, 0, 0), slot.CentreLine[0]);
        Assert.Equal(30.0, slot.CentreLine[^1].X, 6);
        Assert.Equal(20.0, slot.CentreLine[^1].Y, 6);
        slot.Width = 9;
        slot.SetCutter(new CylCutter(6, 20));
        slot.SetDepths(top: 0, bottom: -6, stepdown: 3);
        slot.Run();
        Toolpath tp = slot.GetPath();
        var arcs = tp.Commands.Where(c => c.NormalizedName == "G3").Select(c => c.Z!.Value).ToList();
        Assert.Contains(-3.0, arcs);
        Assert.Contains(-6.0, arcs);
        Assert.True(arcs.Where(z => z < -3).All(z => z >= -6));
        Assert.Equal([-3.0, -6.0], tp.Commands.Where(c => c.NormalizedName == "G1" && c.X.HasValue)
                                              .Select(c => c.Z!.Value).Distinct().Where(z => z < -2.9).ToList());
        foreach (Move m in CuttingMoves(tp, 0))
            Assert.True(LineDist(slot.CentreLine, m.B.X, m.B.Y) <= slot.LoopRadius + 1e-9);

        var gap = new SBezierList();
        gap.L.Add(SBezier.From(new Vector(0, 0, 0), new Vector(10, 0, 0)));
        gap.L.Add(SBezier.From(new Vector(11, 0, 0), new Vector(20, 0, 0)));
        Assert.Throws<ArgumentException>(() => TrochoidalSlot.FromCurves(gap, 0.01));
    }

    [Fact]
    public void Invalid_Settings()
    {
        var slot = new TrochoidalSlot(Pts((0, 0), (10, 0)));
        Assert.Throws<InvalidOperationException>(slot.Run);
        slot.SetCutter(new CylCutter(6, 20));
        Assert.Throws<InvalidOperationException>(slot.Run);
        slot.SetLevels([0.0]);
        slot.Width = 6;                    // as wide as the tool
        Assert.Throws<ArgumentOutOfRangeException>(slot.Run);
        slot.Width = 8;
        slot.Allowance = 1;                // no room left
        Assert.Throws<ArgumentOutOfRangeException>(slot.Run);
        slot.Allowance = 0;
        slot.Stepover = 4;                 // more than the radius
        Assert.Throws<ArgumentOutOfRangeException>(slot.Run);
        Assert.Throws<ArgumentException>(() => new TrochoidalSlot(Pts((1, 1), (1, 1))));
    }
}
