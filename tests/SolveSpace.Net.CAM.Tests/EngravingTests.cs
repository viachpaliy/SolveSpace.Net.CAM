using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class EngravingTests(ITestOutputHelper output)
{
    /// <summary>A move of the program: straight (Centre null) or a G2/G3 arc in XY.</summary>
    internal sealed record Seg(Vector A, Vector B, bool Rapid, Vector? Centre, bool Ccw)
    {
        /// <summary>Points along the move, at most <paramref name="step"/> apart.</summary>
        public IEnumerable<Vector> Sample(double step)
        {
            if (Centre is Vector c)
            {
                double r = VectorOps.XyDistance(A, c);
                double a0 = Math.Atan2(A.Y - c.Y, A.X - c.X), a1 = Math.Atan2(B.Y - c.Y, B.X - c.X);
                double sweep = Ccw ? a1 - a0 : a0 - a1;
                while (sweep <= 1e-12) sweep += 2 * Math.PI;
                int n = Math.Max(1, (int)Math.Ceiling(sweep * r / step));
                for (int i = 0; i <= n; i++)
                {
                    double a = a0 + (Ccw ? 1 : -1) * sweep * i / n;
                    yield return new Vector(c.X + r * Math.Cos(a), c.Y + r * Math.Sin(a), A.Z + (B.Z - A.Z) * i / n);
                }
            }
            else
            {
                int n = Math.Max(1, (int)Math.Ceiling((B - A).Magnitude() / step));
                for (int i = 0; i <= n; i++) yield return A + (B - A) * ((double)i / n);
            }
        }
    }

    internal static List<Seg> Moves(Toolpath tp)
    {
        var segs = new List<Seg>();
        Vector cur = new(0, 0, 100);
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (!c.IsMove) continue;
            var next = new Vector(c.X ?? cur.X, c.Y ?? cur.Y, c.Z ?? cur.Z);
            string n = c.NormalizedName;
            Vector? centre = n is "G2" or "G3" ? new Vector(cur.X + c.I!.Value, cur.Y + c.J!.Value, cur.Z) : null;
            segs.Add(new Seg(cur, next, n == "G0", centre, n == "G3"));
            cur = next;
        }
        return segs;
    }

    // distance from p (XY) to the polyline
    private static double DistToPolyline(Point2d p, IReadOnlyList<Vector> pl)
    {
        double best = double.PositiveInfinity;
        for (int i = 0; i + 1 < pl.Count; i++)
            best = Math.Min(best, p.DistanceToLine(pl[i].ProjectXy(), (pl[i + 1] - pl[i]).ProjectXy(), true));
        return best;
    }

    private static SBezierList Drawing()
    {
        var curves = new SBezierList();
        // a circle (four arcs), r = 5
        curves.L.AddRange(SBezier.CircleArcs(new Vector(10, 10, 0), Vector.UnitZ, new Vector(15, 10, 0), 2 * Math.PI));
        // an open "J": a line and a half circle, the line given backwards
        curves.L.Add(SBezier.From(new Vector(30, 4, 0), new Vector(30, 16, 0)));
        curves.L.AddRange(SBezier.CircleArcs(new Vector(27, 4, 0), Vector.UnitZ, new Vector(30, 4, 0), -Math.PI));
        // a spline
        curves.L.Add(SBezier.From(new Vector(40, 0, 0), new Vector(45, 20, 0), new Vector(50, -10, 0), new Vector(55, 10, 0)));
        return curves;
    }

    [Fact]
    public void Joins_Polylines_IntoChains()
    {
        var paths = new List<IReadOnlyList<Vector>>
        {
            new[] { new Vector(0, 0, 0), new Vector(10, 0, 0) },
            new[] { new Vector(10, 10, 0), new Vector(10, 0, 0) },        // backwards
            new[] { new Vector(0, 10, 0), new Vector(0, 0, 0) },
            new[] { new Vector(10, 10, 0), new Vector(0, 10, 0) },
            new[] { new Vector(20, 0, 0), new Vector(25, 5, 0), new Vector(30, 0, 0) },
            new[] { new Vector(35, 5, 0), new Vector(30, 0, 0) },         // joins the previous one
            new[] { new Vector(50, 0, 0), new Vector(60, 0, 0), new Vector(60, 5, 0), new Vector(50, 0, 0) },  // closed
        };
        var eng = new Engraving(paths);
        IReadOnlyList<EngravingChain> ch = eng.InputChains;
        Assert.Equal(3, ch.Count);
        Assert.Equal(2, ch.Count(c => c.Closed));
        EngravingChain sq = ch.Single(c => c.Closed && c.Moves.Count == 4);
        Assert.Equal(40, sq.Length, 9);
        EngravingChain open = ch.Single(c => !c.Closed);
        Assert.Equal(3, open.Moves.Count);
        Assert.Equal(2 * Math.Sqrt(50) + Math.Sqrt(50), open.Length, 9);
        // consecutive moves join up
        foreach (EngravingChain c in ch)
        {
            List<Vector> pts = c.Points();
            if (c.Closed) Assert.Equal(0, VectorOps.XyDistance(pts[0], pts[^1]), 12);
        }
    }

    [Fact]
    public void FollowsCurves_AtDepth_WithExactArcs()
    {
        SBezierList curves = Drawing();
        var eng = Engraving.FromCurves(curves, chordTol: 0.002);
        eng.Top = 1; eng.Depth = 0.4; eng.Feed = 300;
        eng.Run();
        Toolpath tp = eng.GetPath();
        List<Seg> moves = Moves(tp);
        Assert.Equal(3, eng.GetChains().Count);
        Assert.Single(eng.GetChains(), c => c.Closed);

        // all cutting at z = top − depth; only vertical feed moves above it
        List<Seg> cuts = moves.Where(m => !m.Rapid && Math.Abs(m.A.Z - 0.6) < 1e-12 && Math.Abs(m.B.Z - 0.6) < 1e-12).ToList();
        foreach (Seg m in moves.Where(m => !m.Rapid).Except(cuts))
            Assert.True(VectorOps.XyDistance(m.A, m.B) < 1e-12, $"sideways feed move off depth {m}");
        // no rapid below the retract height except vertical ones
        foreach (Seg m in moves.Where(m => m.Rapid && VectorOps.XyDistance(m.A, m.B) > 1e-12))
            Assert.True(Math.Min(m.A.Z, m.B.Z) >= 2 - 1e-12, $"rapid too low {m}");

        // the arcs of the circle and the J are G2/G3 with their true centre and radius
        var arcs = cuts.Where(m => m.Centre is not null).ToList();
        Assert.Equal(6, arcs.Count);
        foreach (Seg a in arcs)
        {
            bool circle = VectorOps.XyDistance(a.Centre!.Value, new Vector(10, 10, 0)) < 1e-9;
            Assert.True(circle || VectorOps.XyDistance(a.Centre!.Value, new Vector(27, 4, 0)) < 1e-9);
            double r = circle ? 5 : 3;
            Assert.Equal(r, VectorOps.XyDistance(a.A, a.Centre!.Value), 9);
            Assert.Equal(r, VectorOps.XyDistance(a.B, a.Centre!.Value), 9);
        }

        // the cut lies on the curves, and every curve is cut along its whole length
        var curvePts = curves.L.Select(b => b.MakePwl(0.0005)).ToList();
        var cutPts = cuts.SelectMany(m => m.Sample(0.05)).ToList();
        double off = cutPts.Max(p => curvePts.Min(pl => DistToPolyline(p.ProjectXy(), pl)));
        var cutPolys = cuts.Select(m => m.Sample(0.01).ToList()).ToList();
        double miss = curvePts.SelectMany(pl => pl).Max(p => cutPolys.Min(pl => DistToPolyline(p.ProjectXy(), pl)));
        output.WriteLine($"off the curves {off:G3}, curve missed by {miss:G3}");
        Assert.True(off < 0.0025, $"cut off the curves by {off}");
        Assert.True(miss < 0.0025, $"curves missed by {miss}");
        Assert.Equal(eng.CutLength, cuts.Sum(m => m.Centre is null ? (m.B - m.A).Magnitude()
            : m.Sample(1e-3).Zip(m.Sample(1e-3).Skip(1), (a, b) => (b - a).Magnitude()).Sum()), 3);
    }

    [Fact]
    public void ArcsAsLines_WhenUseArcsIsOff()
    {
        var eng = Engraving.FromCurves(Drawing());
        eng.Depth = 0.2; eng.UseArcs = false;
        eng.Run();
        Assert.DoesNotContain(eng.GetPath().Commands, c => c.NormalizedName is "G2" or "G3");
    }

    [Fact]
    public void DepthPasses_BackAndForth_WithoutLifting()
    {
        var eng = new Engraving([new[] { new Vector(0, 0, 0), new Vector(10, 0, 0), new Vector(10, 5, 0) },
                                 new[] { new Vector(20, 0, 0), new Vector(30, 0, 0), new Vector(30, 5, 0), new Vector(20, 0, 0) }])
        {
            Top = 0, Depth = 1.0, StepDown = 0.3, Feed = 200, PlungeFeed = 50,
        };
        eng.Run();
        Assert.Equal([0.3, 0.6, 0.9, 1.0], eng.GetDepths().Select(d => Math.Round(d, 12)));
        List<Seg> moves = Moves(eng.GetPath());
        // the tool goes up only after each chain and at the end
        int ups = moves.Count(m => m.B.Z > m.A.Z + 1e-12);
        Assert.Equal(3, ups);
        // open chain: cut forwards, backwards, forwards, backwards: each level starts where the last ended
        var open = moves.Where(m => !m.Rapid && m.A.X < 15 && m.B.Z < -1e-12).ToList();
        var levels = open.Where(m => VectorOps.XyDistance(m.A, m.B) < 1e-12).Select(m => m.B).ToList();
        Assert.Equal(4, levels.Count);
        Assert.Equal([-0.3, -0.6, -0.9, -1.0], levels.Select(p => Math.Round(p.Z, 12)));
        Vector a = new(0, 0, 0), b = new(10, 5, 0);
        Assert.Equal(0, VectorOps.XyDistance(levels[0], a), 12);
        Assert.Equal(0, VectorOps.XyDistance(levels[1], b), 12);
        Assert.Equal(0, VectorOps.XyDistance(levels[2], a), 12);
        Assert.Equal(0, VectorOps.XyDistance(levels[3], b), 12);
        // the closed chain is repeated from the same point
        var closedLevels = moves.Where(m => !m.Rapid && m.A.X > 15 && m.B.Z < -1e-12 && VectorOps.XyDistance(m.A, m.B) < 1e-12)
                                .Select(m => m.B).ToList();
        Assert.Equal(4, closedLevels.Count);
        Assert.All(closedLevels, p => Assert.Equal(0, VectorOps.XyDistance(p, closedLevels[0]), 12));
        // plunges use the plunge feed
        var tp = eng.GetPath();
        Assert.Contains(tp.Commands, c => c.F == 50);
    }

    [Fact]
    public void Order_NearestFirst_BeatsGivenOrder()
    {
        var rnd = new Random(5);
        var paths = new List<IReadOnlyList<Vector>>();
        for (int i = 0; i < 40; i++)
        {
            double x = rnd.NextDouble() * 100, y = rnd.NextDouble() * 100;
            paths.Add(new[] { new Vector(x, y, 0), new Vector(x + 3, y + 1, 0) });
        }
        var given = new Engraving(paths) { Depth = 0.1, OptimizeOrder = false };
        given.Run();
        var opt = new Engraving(paths) { Depth = 0.1 };
        opt.Run();
        output.WriteLine($"travel: given {given.TravelLength:F1}, ordered {opt.TravelLength:F1}");
        Assert.True(opt.TravelLength < 0.4 * given.TravelLength);
        Assert.Equal(40, opt.GetChains().Count);
        Assert.Equal(given.CutLength, opt.CutLength, 9);
    }

    private static STLSurf Plane(Func<double, double, double> z)
    {
        var s = new STLSurf();
        for (int i = 0; i < 10; i++)
            for (int j = 0; j < 10; j++)
            {
                double x0 = -20 + 10 * i, y0 = -20 + 10 * j, x1 = x0 + 10, y1 = y0 + 10;
                Vector a = new(x0, y0, z(x0, y0)), b = new(x1, y0, z(x1, y0)), c = new(x1, y1, z(x1, y1)), d = new(x0, y1, z(x0, y1));
                s.AddTriangle(a, b, c);
                s.AddTriangle(a, c, d);
            }
        return s;
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.15)]
    public void Projected_FollowsSurface(double slope)
    {
        double Zs(double x, double y) => 10 + slope * x - 0.5 * slope * y;
        var eng = Engraving.FromCurves(Drawing());
        eng.Depth = 0.3; eng.StepDown = 0.2; eng.Feed = 300; eng.SafeHeight = 30;
        eng.ProjectOnto(Plane(Zs), new ConeCutter(3, Math.PI / 4), sampling: 0.5);
        eng.Run();
        Assert.True(eng.IsProjected);
        List<Seg> moves = Moves(eng.GetPath());
        var cuts = moves.Where(m => !m.Rapid && VectorOps.XyDistance(m.A, m.B) > 1e-12).ToList();
        Assert.NotEmpty(cuts);
        foreach (Seg m in cuts)
        {
            Assert.True(VectorOps.XyDistance(m.A, m.B) <= 0.5 + 1e-9);
            foreach (Vector p in new[] { m.A, m.B })
            {
                double depth = Zs(p.X, p.Y) - p.Z;
                Assert.True(Math.Abs(depth - 0.2) < 1e-6 || Math.Abs(depth - 0.3) < 1e-6, $"depth {depth} at {p}");
            }
        }
        // the retract clears the highest point of the surface under the paths
        double top = eng.GetSurfacePoints()!.SelectMany(l => l).Max(p => p.Z);
        foreach (Seg m in moves.Where(m => m.Rapid && VectorOps.XyDistance(m.A, m.B) > 1e-12))
            Assert.True(m.A.Z >= top + 1 - 1e-9);
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var eng = Engraving.FromCurves(Drawing());
        Assert.Throws<InvalidOperationException>(() => eng.GetPath());
        Assert.Throws<InvalidOperationException>(() => eng.Run());                         // no depth
        eng.Depth = 1; eng.StepDown = -1;
        Assert.Throws<InvalidOperationException>(() => eng.Run());
        Assert.Throws<ArgumentOutOfRangeException>(() => eng.ProjectOnto(new STLSurf(), new BallCutter(2, 10), 0));
    }

    // ---- V-carving ------------------------------------------------------------------

    internal static IEnumerable<(string, SPolygon)> CarveShapes()
    {
        yield return ("rect", PocketTests.Region(PocketTests.Rect(0, 0, 12, 4)));
        yield return ("triangle", PocketTests.Region([(0, 0), (14, 0), (5, 7)]));
        yield return ("L", PocketTests.Region([(0, 0), (10, 0), (10, 3), (3, 3), (3, 9), (0, 9)]));
        yield return ("frame", PocketTests.Region(PocketTests.Rect(0, 0, 12, 10), PocketTests.Rect(3, 2.5, 9, 7.5)));
        (double, double)[] Circle(double r) =>
            Enumerable.Range(0, 96).Select(i => (7 + r * Math.Cos(i * Math.PI / 48), 5 + r * Math.Sin(i * Math.PI / 48))).ToArray();
        yield return ("annulus", PocketTests.Region(Circle(4.8), Circle(1.5)));
        yield return ("arrow", PocketTests.Region([(0, 1.5), (7, 1.5), (7, 0), (11, 3), (7, 6), (7, 4.5), (0, 4.5)]));
    }

    public static IEnumerable<object[]> CarveCases()
    {
        foreach (var (name, _) in CarveShapes())
        {
            yield return [name, 45.0, null!];
            yield return [name, 30.0, 0.8];
        }
    }

    // carved depth at x: the deepest any tool position reaches there
    private static double[] Carved(List<Vector> tips, List<Point2d> grid, double top, double tanA)
    {
        var res = new double[grid.Count];
        Parallel.For(0, grid.Count, i =>
        {
            double best = 0;
            foreach (Vector p in tips)
            {
                double d = (top - p.Z) - grid[i].DistanceTo(p.ProjectXy()) / tanA;
                if (d > best) best = d;
            }
            res[i] = best;
        });
        return res;
    }

    [Theory]
    [MemberData(nameof(CarveCases))]
    public void VCarve_NoOvercut_AndCarvesTheV(string name, double halfAngleDeg, double? maxDepth)
    {
        SPolygon region = CarveShapes().Single(s => s.Item1 == name).Item2;
        double alpha = halfAngleDeg * Math.PI / 180, tanA = Math.Tan(alpha);
        var vc = new VCarving(region) { Top = 0.5, MaxDepth = maxDepth, Feed = 500, Stepover = 0.2, Resolution = 0.05 };
        vc.SetCutter(new ConeCutter(12, alpha));
        vc.Run();
        Toolpath tp = vc.GetPath();
        List<Seg> moves = Moves(tp);
        double top = 0.5, dmax = vc.EffectiveMaxDepth;

        // every point the tip passes: the cone stays inside the outline and above the V
        var tips = moves.Where(m => !m.Rapid && m.B.Z < top + 1 - 1e-9 && m.A.Z < top + 1 - 1e-9)
                        .SelectMany(m => m.Sample(0.02)).ToList();
        double over = 0;
        foreach (Vector p in tips)
        {
            double sd = PocketTests.SignedDist(region, p.X, p.Y);
            double allowed = Math.Min(Math.Max(sd, 0) / tanA, dmax);
            over = Math.Max(over, (top - p.Z) - allowed);
        }
        // no rapid moves sideways below the retract height
        foreach (Seg m in moves.Where(m => m.Rapid && VectorOps.XyDistance(m.A, m.B) > 1e-12))
            Assert.True(Math.Min(m.A.Z, m.B.Z) >= top + 1 - 1e-9);

        // carved depth against the ideal V on a grid inside the region
        var grid = new List<Point2d>();
        var target = new List<double>();
        for (double x = 0.05; x < 14; x += 0.2)
            for (double y = 0.05; y < 10; y += 0.2)
            {
                double sd = PocketTests.SignedDist(region, x, y);
                if (sd <= 0) continue;
                grid.Add(new Point2d(x, y));
                target.Add(Math.Min(sd / tanA, dmax));
            }
        double[] carved = Carved(tips, grid, top, tanA);
        double deficit = 0, sum = 0;
        for (int i = 0; i < grid.Count; i++)
        {
            double def = target[i] - carved[i];
            deficit = Math.Max(deficit, def);
            sum += Math.Max(def, 0);
        }
        double ridge = maxDepth is null ? 0 : 0.2 / (2 * tanA);
        output.WriteLine($"{name} {halfAngleDeg}° max {dmax:F3}: overcut {over:G3}, worst deficit {deficit:F4} " +
                         $"(mean {sum / grid.Count:F5}, ridge {ridge:F3}), {vc.GetPasses().Count} passes, {tips.Count} tips");
        Assert.True(over <= vc.Tolerance + 1e-6, $"overcut {over}");
        Assert.True(deficit <= ridge + 0.05, $"uncut {deficit}");
        // ridges of a flat bottom average half their height
        Assert.True(sum / grid.Count <= ridge / 2 + 0.005, $"mean uncut {sum / grid.Count}");
    }

    [Fact]
    public void VCarve_DepthFollowsTheAngle()
    {
        // a 4 wide strip: the centre line is 2 from the walls
        SPolygon strip = PocketTests.Region(PocketTests.Rect(0, 0, 20, 4));
        foreach (double deg in new[] { 30.0, 45.0, 60.0 })
        {
            double a = deg * Math.PI / 180;
            var vc = new VCarving(strip) { Feed = 300 };
            vc.SetCutter(new ConeCutter(14, a));
            vc.Run();
            double deepest = vc.GetPasses().SelectMany(p => p.Points).Min(p => p.Z);
            Assert.Equal(-2 / Math.Tan(a), deepest, 3);
            Assert.Equal(Math.PI / 180 * deg, vc.HalfAngle, 12);
            Assert.DoesNotContain(vc.GetPasses(), p => p.Flat);
        }
    }

    [Fact]
    public void VCarve_FlatBottom_AndStepDown()
    {
        SPolygon rect = PocketTests.Region(PocketTests.Rect(0, 0, 20, 12));
        var vc = new VCarving(rect) { MaxDepth = 1.0, Stepover = 0.5, StepDown = 0.4, Feed = 300 };
        vc.SetCutter(new ConeCutter(6, Math.PI / 4));
        vc.Run();
        Assert.Contains(vc.GetPasses(), p => p.Flat);
        Assert.All(vc.GetPasses().Where(p => p.Flat), p => Assert.All(p.Points, q => Assert.Equal(-1.0, q.Z, 12)));
        Assert.Equal([0.4, 0.8, 1.0], vc.GetDepthLevels().Select(d => Math.Round(d, 12)));
        List<Seg> moves = Moves(vc.GetPath());
        var zs = moves.Where(m => !m.Rapid).Select(m => Math.Round(m.B.Z, 9)).ToHashSet();
        Assert.Contains(-0.4, zs);
        Assert.Contains(-0.8, zs);
        Assert.Contains(-1.0, zs);
        Assert.True(moves.Where(m => !m.Rapid).Min(m => m.B.Z) >= -1.0 - 1e-12);
    }

    [Fact]
    public void VCarve_FromCurves_Circle()
    {
        var curves = new SBezierList();
        curves.L.AddRange(SBezier.CircleArcs(Vector.Zero, Vector.UnitZ, new Vector(3, 0, 0), 2 * Math.PI));
        var vc = VCarving.FromCurves(curves, 0.001);
        vc.SetCutter(new ConeCutter(8, Math.PI / 4));
        vc.Run();
        // the centre is carved to the full radius
        double deepest = vc.GetPasses().SelectMany(p => p.Points).Min(p => p.Z);
        Assert.Equal(-3, deepest, 1);
    }

    [Fact]
    public void VCarve_InvalidSettings_Throw()
    {
        var vc = new VCarving(PocketTests.Region(PocketTests.Rect(0, 0, 10, 4)));
        Assert.Throws<ArgumentException>(() => vc.SetCutter(new CylCutter(3, 10)));
        Assert.Throws<InvalidOperationException>(() => vc.Run());
        vc.SetCutter(new ConeCutter(6, Math.PI / 4));   // cone height 3
        vc.MaxDepth = 4;
        Assert.Throws<InvalidOperationException>(() => vc.Run());
        vc.MaxDepth = 1; vc.Stepover = 0;
        Assert.Throws<InvalidOperationException>(() => vc.Run());
        Assert.Throws<InvalidOperationException>(() => new VCarving(PocketTests.Region(PocketTests.Rect(0, 0, 1, 1))).GetPath());
    }
}
