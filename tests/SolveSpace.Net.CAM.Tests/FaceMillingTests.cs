using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using Seg = SolveSpace.CAM.Tests.EngravingTests.Seg;

namespace SolveSpace.CAM.Tests;

public class FaceMillingTests(ITestOutputHelper output)
{
    public static IEnumerable<object[]> Cases()
    {
        foreach (var (name, _) in PocketTests.ShapeList())
            foreach (FacePattern pat in Enum.GetValues<FacePattern>())
                foreach (double angle in new[] { 0.0, 30.0 })
                    yield return [name, pat, angle];
    }

    private static double DistToSeg(Point2d p, Seg m) => p.DistanceToLine(m.A.ProjectXy(), (m.B - m.A).ProjectXy(), true);

    [Theory]
    [MemberData(nameof(Cases))]
    public void FacesTheWholeRegion_EnteringInTheAir(string name, FacePattern pattern, double angle)
    {
        SPolygon region = PocketTests.ShapeList().Single(s => s.Item1 == name).Item2;
        var face = new FaceMilling(region)
        {
            Pattern = pattern, Angle = angle, Top = 3, Bottom = 1, StepDown = 0.75, FinishDepth = 0.25,
            Feed = 1000, SafeHeight = 20,
        };
        face.SetCutter(new CylCutter(10, 20));   // r = 5; stepover 7, overrun 7
        face.Run();
        List<Seg> moves = EngravingTests.Moves(face.GetPath());
        double r = 5, ov = 7, clear = 4;

        // every sideways feed move is at one of the levels; no rapid sideways below the clearance
        var levels = face.GetLevels();
        Assert.Equal(1, levels[^1], 12);
        foreach (Seg m in moves.Where(m => VectorOps.XyDistance(m.A, m.B) > 1e-12))
        {
            if (m.Rapid) Assert.True(Math.Min(m.A.Z, m.B.Z) >= clear - 1e-12);
            else
            {
                Assert.Equal(m.A.Z, m.B.Z, 12);
                Assert.Contains(levels, z => Math.Abs(z - m.A.Z) < 1e-12);
            }
        }
        Assert.True(moves.Min(m => m.B.Z) >= 1 - 1e-12);

        // the tool goes down only well outside the region
        foreach (Seg m in moves.Where(m => !m.Rapid && m.B.Z < m.A.Z - 1e-12))
            Assert.True(PocketTests.SignedDist(region, m.B.X, m.B.Y) <= -ov + 1e-6, $"plunge at {m.B}");

        // at every level the tool covers every point of the region
        var grid = new List<Point2d>();
        for (double x = -0.5; x < 61; x += 0.75)
            for (double y = -0.5; y < 41; y += 0.75)
                if (PocketTests.SignedDist(region, x, y) > 0) grid.Add(new Point2d(x, y));
        foreach (double z in levels)
        {
            var cuts = moves.Where(m => !m.Rapid && Math.Abs(m.A.Z - z) < 1e-12 && Math.Abs(m.B.Z - z) < 1e-12).ToList();
            double worst = grid.Max(p => cuts.Min(m => DistToSeg(p, m)));
            Assert.True(worst <= r - 0.1, $"{name} {pattern} {angle}°: point {worst:F3} from the tool centre at z={z}");
        }
        output.WriteLine($"{name} {pattern} {angle}°: {face.LevelLength:F0} mm per level, {levels.Count} levels");
    }

    [Fact]
    public void Levels_EqualSteps_ThenFinish()
    {
        var face = new FaceMilling(0, 0, 100, 40) { Top = 2, Bottom = 0, StepDown = 0.8, FinishDepth = 0.2, Feed = 1000, FinishFeed = 600 };
        face.SetCutter(new CylCutter(20, 30));
        face.Run();
        Assert.Equal([1.4, 0.8, 0.2, 0.0], face.GetLevels().Select(z => Math.Round(z, 12)));
        Toolpath tp = face.GetPath();
        Assert.Contains(tp.Commands, c => c.F == 600);
        face.FinishDepth = null; face.StepDown = null;
        face.Run();
        Assert.Equal([0.0], face.GetLevels());
    }

    [Fact]
    public void Lines_EvenlySpaced_AndOverrun()
    {
        var face = new FaceMilling(0, 0, 100, 40) { Pattern = FacePattern.OneWay, Top = 1 };
        face.SetCutter(new CylCutter(20, 30));   // stepover 14 → 3 lines 13.33 apart; overrun 12
        face.Run();
        var passes = face.GetPasses();
        Assert.Equal(3, passes.Count);
        // climb: all along +X, stepping over towards −Y
        double[] ys = passes.Select(p => p[0].Y).ToArray();
        Assert.Equal([40 - 20 / 3.0, 20, 20 / 3.0], ys.Select(y => Math.Round(y, 9)).ToArray(), new ToleranceComparer(1e-9));
        foreach (var p in passes)
        {
            Assert.Equal(-12, p[0].X, 9);
            Assert.Equal(112, p[^1].X, 9);
        }
        face.Climb = false;
        face.Run();
        Assert.True(face.GetPasses()[0][0].Y < face.GetPasses()[1][0].Y);
    }

    private sealed class ToleranceComparer(double tol) : IEqualityComparer<double>
    {
        public bool Equals(double a, double b) => Math.Abs(a - b) <= tol;
        public int GetHashCode(double x) => 0;
    }

    [Fact]
    public void Zigzag_StepsOverBesideThePart()
    {
        var face = new FaceMilling(0, 0, 100, 40) { Top = 1 };
        face.SetCutter(new CylCutter(20, 30));
        face.Run();
        IReadOnlyList<Vector> zz = Assert.Single(face.GetPasses());
        for (int i = 0; i + 1 < zz.Count; i++)
            if (Math.Abs(zz[i].Y - zz[i + 1].Y) > 1e-9)
                Assert.True(zz[i].X <= -12 + 1e-9 || zz[i].X >= 112 - 1e-9);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Spiral_Direction_AndLeadIn(bool climb)
    {
        var face = new FaceMilling(0, 0, 60, 40) { Pattern = FacePattern.Spiral, Climb = climb, Top = 1 };
        face.SetCutter(new CylCutter(10, 20));
        face.Run();
        IReadOnlyList<Vector> sp = Assert.Single(face.GetPasses());
        // lead-in from outside, along the first side
        Assert.True(sp[0].X < -1e-9 || sp[0].Y < -1e-9);
        // the first ring: clockwise for climb milling
        var ring = sp.Skip(1).Take(5).ToList();
        double area = 0;
        for (int i = 0; i + 1 < ring.Count; i++) area += ring[i].X * ring[i + 1].Y - ring[i + 1].X * ring[i].Y;
        Assert.Equal(climb, area < 0);
        Assert.Equal(2 * 60 * 40, Math.Abs(area), 6);
        // ends in the middle
        Assert.Equal(20, sp[^1].Y, 9);
    }

    [Fact]
    public void FromBoundingBox_AndCurves()
    {
        var bb = BBox.From(new Vector(-10, -5, -3), new Vector(30, 25, 7.5));
        FaceMilling f = FaceMilling.FromBoundingBox(bb);
        Assert.Equal(7.5, f.Top);
        var curves = new SBezierList();
        curves.L.AddRange(SBezier.CircleArcs(Vector.Zero, Vector.UnitZ, new Vector(30, 0, 0), 2 * Math.PI));
        FaceMilling c = FaceMilling.FromCurves(curves);
        c.SetCutter(new CylCutter(16, 20));
        c.Top = 1; c.Run();
        // the lines get shorter towards the edge of the circle
        var pass = c.GetPasses()[0];
        Assert.True(VectorOps.XyDistance(pass[0], pass[1]) < 60 + 2 * 10 + 1e-9);
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var f = new FaceMilling(0, 0, 10, 10) { Top = 1 };
        Assert.Throws<InvalidOperationException>(() => f.Run());
        Assert.Throws<InvalidOperationException>(() => f.GetPath());
        f.SetCutter(new CylCutter(6, 10));
        f.Stepover = 7;
        Assert.Throws<InvalidOperationException>(() => f.Run());
        f.Stepover = null; f.Bottom = 2;
        Assert.Throws<InvalidOperationException>(() => f.Run());
        f.Bottom = 0; f.FinishDepth = 1;
        Assert.Throws<InvalidOperationException>(() => f.Run());
        Assert.Throws<ArgumentException>(() => new FaceMilling(0, 0, 0, 10));
    }
}
