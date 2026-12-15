using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM.Tests;

public class PocketTests
{
    // ---- independent reference geometry ----------------------------------------------

    internal static SPolygon Region(params (double x, double y)[][] loops)
    {
        var poly = new SPolygon { Normal = Vector.UnitZ };
        foreach (var loop in loops)
        {
            SContour c = poly.AddEmptyContour();
            foreach (var (x, y) in loop) c.AddPoint(new Vector(x, y, 0));
            c.AddPoint(new Vector(loop[0].x, loop[0].y, 0));
        }
        return poly;
    }

    internal static (double, double)[] Rect(double x0, double y0, double x1, double y1) =>
        [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];

    /// <summary>Brute-force signed distance to the polygon boundary (even–odd inside).</summary>
    internal static double SignedDist(SPolygon poly, double x, double y)
    {
        double best = double.PositiveInfinity;
        bool inside = false;
        foreach (SContour c in poly.L)
        {
            var pts = c.Points.ToList();
            for (int i = 0; i + 1 < pts.Count; i++)
            {
                Vector a = pts[i], b = pts[i + 1];
                best = Math.Min(best, new Point2d(x, y).DistanceToLine(a.ProjectXy(), (b - a).ProjectXy(), true));
                if ((a.Y <= y) != (b.Y <= y) && a.X + (y - a.Y) / (b.Y - a.Y) * (b.X - a.X) < x) inside = !inside;
            }
        }
        return inside ? best : -best;
    }

    /// <summary>The horizontal cutting segments of a toolpath (moves at cutting depth).</summary>
    private static List<(Vector a, Vector b)> CutSegments(Toolpath tp, double safe)
    {
        var segs = new List<(Vector, Vector)>();
        Vector cur = Vector.Zero;
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (!c.IsMove) continue;
            var next = new Vector(c.X ?? cur.X, c.Y ?? cur.Y, c.Z ?? cur.Z);
            if (c.NormalizedName == "G1" && Math.Abs(next.Z - cur.Z) < 1e-12 && next.Z < safe - 1e-9)
                segs.Add((cur, next));
            cur = next;
        }
        return segs;
    }

    private static void AssertNoGouge(SPolygon region, List<(Vector a, Vector b)> segs, double r)
    {
        foreach (var (a, b) in segs)
        {
            int n = Math.Max(1, (int)Math.Ceiling((b - a).Magnitude() / 0.1));
            for (int k = 0; k <= n; k++)
            {
                Vector p = a + (b - a) * ((double)k / n);
                double d = SignedDist(region, p.X, p.Y);
                Assert.True(d >= r - 1e-6, $"tool centre {p} is {d} from the walls (radius {r})");
            }
        }
    }

    /// <summary>Every point at least one radius inside the region is cut.</summary>
    private static void AssertCentreZoneCleared(SPolygon region, List<(Vector a, Vector b)> segs, double r, double grid)
    {
        BBox bb = BBox.FromPoints(region.L.SelectMany(c => c.Points));
        for (double x = bb.MinP.X; x <= bb.MaxP.X; x += grid)
        {
            for (double y = bb.MinP.Y; y <= bb.MaxP.Y; y += grid)
            {
                if (SignedDist(region, x, y) < r + 0.01) continue; // arcs may lie up to 1e-3 outside the level
                var q = new Point2d(x, y);
                bool cut = segs.Any(s => q.DistanceToLine(s.a.ProjectXy(), (s.b - s.a).ProjectXy(), true) <= r + 1e-6);
                Assert.True(cut, $"({x}, {y}) is not cleared");
            }
        }
    }

    private static Toolpath RunPocket(SPolygon region, MillingCutter cutter, PocketPattern pattern, double stepover,
                                      double angle = 0, double allowance = 0)
    {
        var pocket = new Pocket(region)
        {
            Pattern = pattern, Stepover = stepover, Angle = angle, Allowance = allowance,
            SafeHeight = 10, Feed = 800, PlungeFeed = 200,
        };
        pocket.SetCutter(cutter);
        pocket.SetLevels([-1.0]);
        pocket.Run();
        return pocket.GetPath();
    }

    internal static IEnumerable<(string, SPolygon)> ShapeList()
    {
        var rect = Region(Rect(0, 0, 40, 20));
        var lshape = Region([(0, 0), (30, 0), (30, 12), (12, 12), (12, 30), (0, 30)]);
        var island = Region(Rect(0, 0, 60, 40), [(25, 15), (35, 15), (37, 20), (35, 25), (25, 25), (23, 20)]);
        var dumbbell = Region([(0, 0), (20, 0), (20, 7), (30, 7), (30, 0), (50, 0), (50, 20), (30, 20),
                               (30, 13), (20, 13), (20, 20), (0, 20)]);
        var skew = Region([(0, 0), (35, 5), (40, 30), (10, 25)]);
        return [("rect", rect), ("L", lshape), ("island", island), ("dumbbell", dumbbell), ("skew", skew)];
    }

    public static IEnumerable<object[]> Shapes()
    {
        foreach (var (name, poly) in ShapeList())
            foreach (PocketPattern pat in new[] { PocketPattern.Offset, PocketPattern.Zigzag })
                yield return [name, poly, pat];
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void NoGouge_AndCleared(string name, SPolygon region, PocketPattern pattern)
    {
        _ = name;
        var cutter = new CylCutter(6, 20);
        Toolpath tp = RunPocket(region, cutter, pattern, 2.4, angle: 30);
        var segs = CutSegments(tp, 10);
        Assert.NotEmpty(segs);
        AssertNoGouge(region, segs, 3.0);
        AssertCentreZoneCleared(region, segs, 3.0, 0.5);
    }

    [Fact]
    public void Offset_WallRingIsExact_WithSharpCorners_AndClimbIsCcw()
    {
        var region = Region(Rect(0, 0, 40, 20));
        var pocket = new Pocket(region) { Stepover = 2.4 };
        pocket.SetCutter(new CylCutter(6, 20));
        pocket.SetLevels([0.0]);
        pocket.Run();
        IReadOnlyList<PocketPass> passes = pocket.GetPasses();
        PocketPass wall = passes[^1]; // inside out: the wall ring comes last
        Assert.True(wall.Closed);
        foreach (Vector p in wall.Points) Assert.Equal(3.0, SignedDist(region, p.X, p.Y), 6);
        foreach (var (cx, cy) in new[] { (3.0, 3.0), (37.0, 3.0), (37.0, 17.0), (3.0, 17.0) })
            Assert.Contains(wall.Points, p => Math.Abs(p.X - cx) < 1e-6 && Math.Abs(p.Y - cy) < 1e-6);
        Assert.Equal(4, wall.Points.Count); // collinear points removed
        Assert.True(ToolpathBuilder.IsCounterClockwise(wall.Points.ToList()));
        // the rings get smaller towards the start
        Assert.Equal(3, passes.Count); // levels 3, 5.4 and 7.8 (the centre line is at 10)
        Assert.True(passes.Skip(1).All(p => p.DirectLink));

        pocket.Climb = false;
        pocket.Run();
        Assert.False(ToolpathBuilder.IsCounterClockwise(pocket.GetPasses()[^1].Points.ToList()));
    }

    [Fact]
    public void Island_RingIsClockwiseForClimb_AndAllowanceIsKept()
    {
        var region = Region(Rect(0, 0, 60, 40), Rect(25, 15, 35, 25));
        var pocket = new Pocket(region) { Stepover = 2.0, Allowance = 0.5 };
        pocket.SetCutter(new CylCutter(4, 20));
        pocket.SetLevels([0.0]);
        pocket.Run();
        var rings = pocket.GetPasses().Where(p => p.Closed).ToList();
        PocketPass islandRing = rings.Single(p =>
            p.Points.All(q => SignedDist(region, q.X, q.Y) < 2.5 + 2e-3 &&
                              q.X > 20 && q.X < 40 && q.Y > 10 && q.Y < 30));
        // straight parts exactly at the level, arcs (round the island's corners) at most 1e-3 outside
        foreach (Vector q in islandRing.Points) Assert.InRange(SignedDist(region, q.X, q.Y), 2.5 - 1e-6, 2.5 + 1.2e-3);
        Assert.False(ToolpathBuilder.IsCounterClockwise(islandRing.Points.ToList()));
        foreach (PocketPass p in pocket.GetPasses())
            foreach (Vector q in p.Points)
                Assert.True(SignedDist(region, q.X, q.Y) >= 2.5 - 1e-6);
    }

    [Fact]
    public void Depths_AndRetracts()
    {
        var pocket = new Pocket(Region(Rect(0, 0, 20, 20), Rect(40, 0, 60, 20))) { Stepover = 2, SafeHeight = 5 };
        pocket.SetCutter(new CylCutter(4, 20));
        pocket.SetDepths(top: 0, bottom: -5, stepdown: 2);
        Assert.Equal([-2.0, -4.0, -5.0], pocket.GetLevels());
        pocket.Run();
        Toolpath tp = pocket.GetPath();
        var zs = tp.Commands.Where(c => c.NormalizedName == "G1").Select(c => c.Z!.Value).Distinct().ToList();
        Assert.Equal([-2.0, -4.0, -5.0], zs);
        // two separate pockets: one plunge each per level
        int plunges = tp.Commands.Count(c => c.NormalizedName == "G0" && c.Z == 5);
        Assert.Equal(3 * 2 + 1, plunges); // retract before each plunge + final retract
        Assert.Contains("G1", tp.ToGCode());
    }

    [Fact]
    public void ToolTooBig_NothingToCut()
    {
        var pocket = new Pocket(Region(Rect(0, 0, 4, 30)));
        pocket.SetCutter(new CylCutter(6, 20));
        pocket.SetLevels([0.0]);
        pocket.Run();
        Assert.Empty(pocket.GetPasses());
        Assert.Equal(0, pocket.GetPath().Count);
    }

    [Fact]
    public void FromCurves_Circle()
    {
        var curves = new SBezierList();
        curves.L.AddRange(SBezier.CircleArcs(Vector.Zero, Vector.UnitZ, new Vector(10, 0, 0), 2 * Math.PI));
        Pocket pocket = Pocket.FromCurves(curves, chordTol: 0.001);
        pocket.SetCutter(new BullCutter(6, 1, 20));
        pocket.SetLevels([0.0]);
        pocket.Run();
        PocketPass wall = pocket.GetPasses()[^1];
        foreach (Vector p in wall.Points) Assert.Equal(7.0, p.Magnitude(), 2);
    }

    [Fact]
    public void Invalid_Settings()
    {
        var pocket = new Pocket(Region(Rect(0, 0, 10, 10)));
        Assert.Throws<InvalidOperationException>(pocket.Run);
        pocket.SetCutter(new CylCutter(4, 10));
        Assert.Throws<InvalidOperationException>(pocket.Run);
        pocket.SetLevels([0.0]);
        pocket.Stepover = 5;
        Assert.Throws<ArgumentOutOfRangeException>(pocket.Run);
    }
}

public class RegionDistanceFieldTests
{
    private static SPolygon Squares()
    {
        var poly = new SPolygon { Normal = Vector.UnitZ };
        foreach (var (x0, y0, x1, y1) in new[] { (0.0, 0.0, 20.0, 20.0), (8.0, 8.0, 12.0, 12.0) })
        {
            SContour c = poly.AddEmptyContour();
            c.AddPoint(new Vector(x0, y0, 0));
            c.AddPoint(new Vector(x1, y0, 0));
            c.AddPoint(new Vector(x1, y1, 0));
            c.AddPoint(new Vector(x0, y1, 0));
        }
        return poly;
    }

    [Fact]
    public void Inset_SquareWithIsland_Areas()
    {
        var field = new RegionDistanceField(Squares(), 0.05);
        // widest point: on the diagonal between a corner and the island, x = √2 (8 - x)
        double widest = 8 * Math.Sqrt(2) / (1 + Math.Sqrt(2));
        Assert.InRange(field.MaxDistance, widest - 0.05, widest + 1e-9);
        List<List<Vector>> loops = field.Contours(3.0);
        Assert.Equal(2, loops.Count);
        var areas = loops.Select(l =>
        {
            var c = new SContour();
            foreach (Vector p in l) c.AddPoint(p);
            c.AddPoint(l[0]);
            return Math.Abs(c.SignedAreaProjdToNormal(Vector.UnitZ));
        }).OrderBy(a => a).ToList();
        Assert.InRange(areas[0], 16 + 4 * 4 * 3 + Math.PI * 9 - 0.01, 16 + 4 * 4 * 3 + Math.PI * 9 + 0.05); // rounded square round the island
        Assert.Equal(14.0 * 14.0, areas[1], 6);                    // sharp corners rebuilt exactly
        Assert.Equal(2, field.OffsetPolygon(3.0).L.Count);
        Assert.Empty(field.Contours(6.5));
    }

    [Fact]
    public void Rings_SplitWhereTheRegionNarrows()
    {
        var poly = new SPolygon { Normal = Vector.UnitZ };
        SContour c = poly.AddEmptyContour();
        foreach (var (x, y) in new[] { (0.0, 0.0), (20.0, 0.0), (20.0, 7.0), (30.0, 7.0), (30.0, 0.0), (50.0, 0.0),
                                       (50.0, 20.0), (30.0, 20.0), (30.0, 13.0), (20.0, 13.0), (20.0, 20.0), (0.0, 20.0) })
            c.AddPoint(new Vector(x, y, 0));
        var field = new RegionDistanceField(poly, 0.1);
        Assert.Single(field.Contours(2.5));      // the 6 mm channel still connects
        Assert.Equal(2, field.Contours(4.0).Count);
        Assert.True(field.SignedDistance(new Point2d(25, 10)) > 0);
        Assert.True(field.SignedDistance(new Point2d(25, 18)) < 0);
        Assert.False(field.SegmentClear(new Point2d(10, 10), new Point2d(40, 10), 4.0));
        Assert.True(field.SegmentClear(new Point2d(10, 10), new Point2d(40, 10), 2.5));
    }
}
