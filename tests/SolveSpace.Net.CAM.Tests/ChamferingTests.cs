using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using Seg = SolveSpace.CAM.Tests.EngravingTests.Seg;

namespace SolveSpace.CAM.Tests;

public class ChamferingTests(ITestOutputHelper output)
{
    private static (double, double)[] Circle(double cx, double cy, double r, int n = 72) =>
        Enumerable.Range(0, n).Select(i => (cx + r * Math.Cos(2 * Math.PI * i / n), cy + r * Math.Sin(2 * Math.PI * i / n))).ToArray();

    internal static IEnumerable<(string, SPolygon, bool)> Parts()
    {
        yield return ("plate with hole", PocketTests.Region(PocketTests.Rect(0, 0, 40, 30), Circle(20, 15, 6)), true);
        yield return ("L part", PocketTests.Region([(0, 0), (30, 0), (30, 12), (12, 12), (12, 30), (0, 30)]), true);
        yield return ("skew part", PocketTests.Region([(0, 0), (35, 5), (40, 30), (10, 25)]), true);
        yield return ("pocket", PocketTests.Region(PocketTests.Rect(5, 5, 35, 25)), false);
        yield return ("round pocket", PocketTests.Region(Circle(20, 15, 10)), false);
    }

    public static IEnumerable<object[]> Cases() =>
        Parts().SelectMany(p => new[] { new object[] { p.Item1, 45.0 }, [p.Item1, 30.0] });

    // concave corners of the material, where a cone cannot reach
    private static List<Point2d> MaterialConcaveCorners(SPolygon region, bool materialInside)
    {
        var res = new List<Point2d>();
        foreach (SContour c in region.L)
        {
            var pts = c.Points.Select(p => p.ProjectXy()).ToList();
            if (pts[0].DistanceTo(pts[^1]) < 1e-12) pts.RemoveAt(pts.Count - 1);
            for (int i = 0; i < pts.Count; i++)
            {
                Point2d a = pts[(i + pts.Count - 1) % pts.Count], b = pts[i], d = pts[(i + 1) % pts.Count];
                // a point just inside the corner's bisector: material there means a concave corner
                Point2d bis = ((a - b).WithMagnitude(1) + (d - b).WithMagnitude(1));
                if (bis.Magnitude() < 1e-9) continue;
                Point2d q = b + bis.WithMagnitude(1e-3);
                bool qMaterial = (PocketTests.SignedDist(region, q.X, q.Y) > 0) == materialInside;
                double turn = Math.Abs(Math.Atan2((a - b).X * (d - b).Y - (a - b).Y * (d - b).X, (a - b).X * (d - b).X + (a - b).Y * (d - b).Y));
                // the material's angle at the corner is more than 180° when q (in the smaller angle) is free
                if (!qMaterial && turn < Math.PI - 0.2) res.Add(b);
            }
        }
        return res;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void Chamfer_ExactSurface_NoGouge(string name, double halfAngleDeg)
    {
        var (_, region, materialInside) = Parts().Single(p => p.Item1 == name);
        double a = halfAngleDeg * Math.PI / 180, tanA = Math.Tan(a);
        var ch = new Chamfering(region) { MaterialInside = materialInside, Top = 2, Width = 1.2, Feed = 800, SafeHeight = 10 };
        ch.SetCutter(new ConeCutter(6, a));
        ch.Run();
        List<Seg> moves = EngravingTests.Moves(ch.GetPath());
        double tipZ = ch.GetTipHeights()[^1];
        Assert.Equal(2 - 1.2 / tanA - 0.5, tipZ, 12);

        var tips = moves.Where(m => !m.Rapid && Math.Abs(m.A.Z - tipZ) < 1e-12 && Math.Abs(m.B.Z - tipZ) < 1e-12)
                        .SelectMany(m => m.Sample(0.02)).Select(p => p.ProjectXy()).ToList();
        Assert.NotEmpty(tips);
        // sideways rapids stay above the part
        foreach (Seg m in moves.Where(m => m.Rapid && VectorOps.XyDistance(m.A, m.B) > 1e-12))
            Assert.True(Math.Min(m.A.Z, m.B.Z) >= 3 - 1e-12);

        // sample the material near the edges at several heights: cut exactly where the ideal
        // chamfer removes it (at depth t: closer than Width − t·tan α to the edge)
        List<Point2d> concave = MaterialConcaveCorners(region, materialInside);
        double gouge = 0, missed = 0;
        int samples = 0, cut = 0;
        var rnd = new Random(3);
        for (int k = 0; k < 6000; k++)
        {
            double x = -1 + rnd.NextDouble() * 42, y = -1 + rnd.NextDouble() * 32;
            double sd = PocketTests.SignedDist(region, x, y) * (materialInside ? 1 : -1);
            if (sd <= 0 || sd > 2) continue;          // material near an edge
            var p = new Point2d(x, y);
            double t = rnd.NextDouble() * 1.2 / tanA;  // depth below the top
            double rho = (2 - t - tipZ) * tanA;        // cone radius at that height
            double near = tips.Min(c => c.DistanceTo(p));
            double ideal = 1.2 - t * tanA;             // the chamfer reaches this far in
            samples++;
            if (near < rho) cut++;
            if (near < rho) gouge = Math.Max(gouge, sd - ideal);              // cut: must be inside the chamfer
            else if (concave.All(c => c.DistanceTo(p) > 2 * 1.2))             // not cut: must be outside it
                missed = Math.Max(missed, ideal - sd);
        }
        output.WriteLine($"{name} {halfAngleDeg}°: {ch.GetRings().Count} rings, {samples} samples ({cut} cut), " +
                         $"gouge {gouge:G3}, missed {missed:G3}");
        Assert.InRange(cut, samples / 5, samples * 4 / 5);   // the check sees both cut and uncut material
        Assert.True(gouge <= 0.003, $"cut {gouge} past the chamfer");
        Assert.True(missed <= 0.03, $"left {missed} of the chamfer");
    }

    [Fact]
    public void Plate_RingsAndDirections()
    {
        var (_, region, _) = Parts().First();
        var ch = new Chamfering(region) { Width = 1, Feed = 500 };
        ch.SetCutter(new ConeCutter(6, Math.PI / 4));
        ch.Run();
        Assert.Equal(0.5, ch.CentreOffset, 12);
        Assert.Equal(1.0, ch.ChamferDepth, 12);
        var rings = ch.GetRings();
        Assert.Equal(2, rings.Count);
        foreach (var ring in rings)
        {
            double area = 0;
            for (int i = 0; i < ring.Count; i++)
            {
                Vector p = ring[i], q = ring[(i + 1) % ring.Count];
                area += p.X * q.Y - q.X * p.Y;
            }
            area /= 2;
            bool outer = Math.Abs(area) > 500;
            // climb: material on the right: clockwise round the plate, counter-clockwise in the hole
            Assert.Equal(outer, area < 0);
            // every point at the offset from the edges
            foreach (Vector p in ring)
                Assert.Equal(-0.5, PocketTests.SignedDist(region, p.X, p.Y), 2);
        }
        // the outer ring is rounded at the corners with the offset radius
        var outerRing = rings.Single(r => r.Max(p => p.X) > 39);
        // (points on arcs lie up to the chord tolerance outwards)
        Assert.InRange(outerRing.Max(p => p.X), 40.5, 40.5 + 1e-3);
        Assert.InRange(outerRing.Min(p => p.Y), -0.5 - 1e-3, -0.5);
    }

    [Fact]
    public void Passes_DeepenTheTip()
    {
        var ch = new Chamfering(PocketTests.Region(PocketTests.Rect(0, 0, 20, 10)))
        {
            Width = 1.5, Passes = 3, TipClearance = 0.3, Top = 0, Feed = 500, PlungeFeed = 100,
        };
        ch.SetCutter(new ConeCutter(6, Math.PI / 4));
        ch.Run();
        Assert.Equal([-0.8, -1.3, -1.8], ch.GetTipHeights().Select(z => Math.Round(z, 12)));
        Toolpath tp = ch.GetPath();
        List<Seg> moves = EngravingTests.Moves(tp);
        // one retract per ring and one at the end
        Assert.Equal(2, moves.Count(m => m.B.Z > m.A.Z + 1e-12));
        Assert.Contains(tp.Commands, c => c.F == 100);
    }

    [Fact]
    public void FromCurves_RoundBoss()
    {
        var curves = new SBezierList();
        curves.L.AddRange(SBezier.CircleArcs(Vector.Zero, Vector.UnitZ, new Vector(8, 0, 0), 2 * Math.PI));
        var ch = Chamfering.FromCurves(curves, 0.001);
        ch.Width = 0.5;
        ch.SetCutter(new ConeCutter(4, Math.PI / 4));
        ch.Run();
        var ring = Assert.Single(ch.GetRings());
        Assert.All(ring, p => Assert.InRange(VectorOps.XyDistance(p, Vector.Zero), 8 + ch.CentreOffset - 1e-3, 8 + ch.CentreOffset + 2e-3));
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var ch = new Chamfering(PocketTests.Region(PocketTests.Rect(0, 0, 10, 10)));
        Assert.Throws<ArgumentException>(() => ch.SetCutter(new CylCutter(6, 10)));
        Assert.Throws<InvalidOperationException>(() => ch.Run());
        ch.SetCutter(new ConeCutter(6, Math.PI / 4));
        Assert.Throws<InvalidOperationException>(() => ch.Run());   // no width
        ch.Width = 3;                                                   // the cone is only 3 wide at the top
        Assert.Throws<InvalidOperationException>(() => ch.Run());
        ch.Width = 1; ch.TipClearance = 5;
        Assert.Throws<InvalidOperationException>(() => ch.Run());
        ch.TipClearance = null; ch.Passes = 0;
        Assert.Throws<InvalidOperationException>(() => ch.Run());
        Assert.Throws<InvalidOperationException>(() => ch.GetPath());
    }
}
