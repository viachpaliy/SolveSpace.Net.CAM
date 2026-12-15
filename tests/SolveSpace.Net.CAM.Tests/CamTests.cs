using SolveSpace.Geometry;
using SolveSpace.Shells;
using SolveSpace.Sketch;
using SolveSpace.Surfaces;
using static SolveSpace.CAM.Tests.TestModels;

namespace SolveSpace.CAM.Tests;

internal static class Helpers
{
    public static double Deg(double d) => d * Math.PI / 180.0;

    /// <summary>Reference drop-cutter: samples the triangle densely.</summary>
    public static double BruteDrop(MillingCutter cutter, double x, double y, Triangle tri, int n = 120)
    {
        Vector a = tri.P0, b = tri.P1, c = tri.P2;
        double best = -1e9;
        double r = cutter.GetRadius();
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n - i; j++)
            {
                double u = (double)i / n, v = (double)j / n;
                Vector p = a + (b - a) * u + (c - a) * v;
                double d = Math.Sqrt((p.X - x) * (p.X - x) + (p.Y - y) * (p.Y - y));
                if (d <= r)
                {
                    double z = p.Z - cutter.Height(d);
                    if (z > best) best = z;
                }
            }
        }
        return best;
    }

    public static MillingCutter[] AllCutters() =>
    [
        new CylCutter(4.0, 20),
        new BallCutter(4.0, 20),
        new BullCutter(4.0, 0.8, 20),
        new ConeCutter(4.0, Deg(45), 20),
        new ConeCutter(4.0, Deg(30), 20),
        new CylConeCutter(1.0, 4.0, Deg(45)),
        new BallConeCutter(1.0, 4.0, Deg(45)),
        new BullConeCutter(1.5, 0.3, 4.0, Deg(45)),
        new ConeConeCutter(1.0, Deg(20), 4.0, Deg(50)),
    ];

    public static double Uniform(this Random rng, double lo, double hi) => lo + (hi - lo) * rng.NextDouble();

    /// <summary>kind 0: general, 1: one horizontal edge, 2: one vertical edge, 3: vertical facet.</summary>
    public static Triangle RandomTriangle(Random rng, double size = 3.0, double zscale = 1.5, int kind = 0)
    {
        var pts = new Vector[3];
        for (int k = 0; k < 3; k++)
            pts[k] = new Vector(rng.Uniform(-size, size), rng.Uniform(-size, size), rng.Uniform(-zscale, zscale));
        if (kind == 1) pts[1] = pts[1].WithZ(pts[0].Z);
        else if (kind == 2) pts[2] = new Vector(pts[0].X, pts[0].Y, pts[0].Z + 2);
        else if (kind == 3) pts[2] = new Vector(pts[1].X, pts[1].Y, pts[1].Z + 2);
        return new Triangle(pts[0], pts[1], pts[2]);
    }
}

public class GeometryTests
{
    [Fact]
    public void Triangle_NormalBoundsAndSlice()
    {
        var t = new Triangle(new Vector(0, 0, 0), new Vector(1, 0, 0), new Vector(0, 1, 1));
        Assert.Equal(1.0, t.N.Magnitude(), 12);
        Assert.True(t.UpNormal().Z > 0);
        Assert.Equal(1.0, t.Bb.MaxP.Z);
        Assert.True(t.ZSliceVerts(0.5, out Vector a, out Vector b));
        Assert.Equal(0.5, a.Z, 12);
        Assert.Equal(0.5, b.Z, 12);
        Assert.True(new Triangle(Vector.Zero, Vector.UnitX, new Vector(2, 0, 0)).IsDegenerate());
    }

    [Fact]
    public void Surface_FromShell_FromMesh_AndStlRoundTrip()
    {
        SShell shell = BoxShell(10, 20, 30);
        STLSurf s = STLSurf.FromShell(shell);
        Assert.True(s.Count >= 12);
        Assert.Equal(30, s.Bb.MaxP.Z, 9);
        SMesh m = s.ToMesh();
        Assert.Equal(0, m.CountNakedEdges());
        Assert.Equal(6000, m.CalculateVolumeByTetrahedra(), 6);
        Assert.Equal(s.Count, STLSurf.FromMesh(m).Count);

        string file = Path.Combine(Path.GetTempPath(), $"sscam_{Guid.NewGuid():N}.stl");
        try
        {
            s.WriteStl(file);
            STLSurf r = STLSurf.FromFile(file);
            Assert.Equal(s.Count, r.Count);
            Assert.Equal(20, r.Bb.MaxP.Y, 5);
            Assert.Equal(s.Count, StlReader.Read(file).Count);
            Assert.Equal(s.Count, STLSurf.FromObject(file).Count);
        }
        finally
        {
            File.Delete(file);
        }
    }

    [Fact]
    public void Surface_FromObject_Merges()
    {
        STLSurf merged = STLSurf.FromObject(new object[] { BoxShell(1, 1, 1), Box(1, 1, 1, 5, 0, 0) });
        Assert.Equal(6, merged.Bb.MaxP.X, 9);
    }

    [Fact]
    public void ClPoint_Lift()
    {
        var cl = new CLPoint(1, 2, 3);
        Assert.True(cl.LiftZ(5, new CCPoint(new Vector(1, 2, 5), CCType.Facet)));
        Assert.False(cl.LiftZ(4));
        Assert.Equal(CCType.Facet, cl.CC.Type);
        Assert.Equal(5, cl.Z);
    }

    [Fact]
    public void BrentZero_FindsRoot()
    {
        double r = Numeric.BrentZero(0, 2, 3e-16, 1e-12, x => x * x - 2);
        Assert.Equal(Math.Sqrt(2), r, 10);
        Assert.Throws<ArgumentException>(() => Numeric.BrentZero(2, 3, 3e-16, 1e-12, x => x * x - 2));
    }

    [Fact]
    public void Cutter_ToSolid_HasProfileVolume()
    {
        var cyl = new CylCutter(4, 10);
        Solid s = cyl.ToSolid(chordTol: 0.01);
        // the mesh is inscribed in the exact surface: slightly smaller volume
        double cylVol = Math.PI * 4 * 10;
        Assert.InRange(s.Volume, 0.99 * cylVol, cylVol);
        Assert.Equal(0, s.Mesh.CountNakedEdges());
        var ball = new BallCutter(4, 10);
        Solid b = ball.ToSolid(segments: 64, chordTol: 0.01);
        // hemisphere + cylinder above it
        double expect = 2.0 / 3.0 * Math.PI * 8 + Math.PI * 4 * 8;
        Assert.InRange(b.Volume, 0.99 * expect, expect);
    }
}

public class DropCutterTests
{
    [Fact]
    public void FlatTriangle_AllCutters()
    {
        var t = new Triangle(new Vector(-10, -10, 2), new Vector(10, -10, 2), new Vector(0, 10, 2));
        foreach (MillingCutter c in Helpers.AllCutters())
        {
            var cl = new CLPoint(0, 0, -50);
            c.DropCutter(cl, t);
            Assert.True(Math.Abs(cl.Z - 2.0) < 1e-6, $"{c}: z={cl.Z}");
        }
    }

    [Fact]
    public void AgainstBruteForce()
    {
        var rng = new Random(1);
        foreach (MillingCutter c in Helpers.AllCutters())
        {
            double worstLow = 0.0, worstHigh = 0.0;
            for (int k = 0; k < 40; k++)
            {
                Triangle t = Helpers.RandomTriangle(rng, kind: k % 4);
                if (t.IsDegenerate()) continue;
                double x = rng.Uniform(-3, 3), y = rng.Uniform(-3, 3);
                double reference = Helpers.BruteDrop(c, x, y, t);
                var cl = new CLPoint(x, y, -100);
                bool hit = c.DropCutter(cl, t);
                if (reference < -1e8)
                {
                    Assert.False(hit && cl.Z > -99, $"{c} hit nothing");
                    continue;
                }
                // the exact result must be >= the sampled one and close to it
                worstLow = Math.Min(worstLow, cl.Z - reference);
                worstHigh = Math.Max(worstHigh, cl.Z - reference);
            }
            Assert.True(worstLow > -1e-6, $"{c} below reference by {worstLow}");
            Assert.True(worstHigh < 0.08, $"{c} above reference by {worstHigh}");
        }
    }

    [Fact]
    public void BatchAndPath_BallOnSphere()
    {
        STLSurf surf = Sphere(10, 0.02);
        var cutter = new BallCutter(4, 20);
        var pdc = new PathDropCutter();
        pdc.SetSTL(surf);
        pdc.SetCutter(cutter);
        pdc.SetPath([new Vector(-15, 0, 0), new Vector(15, 0, 0)]);
        pdc.SetZ(-20);
        pdc.SetSampling(0.5);
        pdc.Run();
        List<CLPoint> pts = pdc.GetCLPoints();
        Assert.True(pts.Count > 50);
        // ball on sphere: the tool tip is (R + r) from the centre, minus r
        foreach (CLPoint p in pts)
        {
            double d = Math.Sqrt(p.X * p.X + p.Y * p.Y);
            if (d < 10)
            {
                double expect = Math.Sqrt(12.0 * 12.0 - d * d) - 2.0;
                Assert.True(Math.Abs(p.Z - expect) < 0.15, $"d={d}: z={p.Z}, expected {expect}");
            }
        }
        Toolpath path = pdc.GetPath(safeHeight: 15, feed: 5);
        Assert.True(path.Count > 50);
    }

    [Fact]
    public void Parallel_EqualsSequential()
    {
        STLSurf surf = Sphere(10, 0.1);
        List<CLPoint> Run(int threads)
        {
            var pdc = new PathDropCutter { MaxDegreeOfParallelism = threads };
            pdc.SetSTL(surf);
            pdc.SetCutter(new BullCutter(5, 1, 20));
            pdc.SetPath(Patterns.ZigzagPath(surf.Bb, 2.0, angle: 30, margin: 3));
            pdc.SetZ(-20);
            pdc.SetSampling(0.4);
            pdc.Run();
            return pdc.GetCLPoints();
        }
        List<CLPoint> a = Run(1), b = Run(-1);
        Assert.Equal(a.Count, b.Count);
        for (int k = 0; k < a.Count; k++) Assert.True(a[k].Position.EqualsExactly(b[k].Position));
    }

    [Fact]
    public void Progress_CanCancel()
    {
        STLSurf surf = Sphere(10, 0.1);
        var pdc = new PathDropCutter();
        pdc.SetSTL(surf);
        pdc.SetCutter(new CylCutter(4, 20));
        pdc.SetPath(Patterns.ZigzagPath(surf.Bb, 0.5));
        pdc.SetSampling(0.1);
        pdc.SetProgressCallback((done, total) => done < 200);
        Assert.Throws<OperationCanceledException>(pdc.Run);
    }

    [Fact]
    public void Adaptive_IsOrderedAndRefined()
    {
        STLSurf surf = Sphere(10, 0.05);
        var apdc = new AdaptivePathDropCutter();
        apdc.SetSTL(surf);
        apdc.SetCutter(new CylCutter(4, 20));
        apdc.SetPath(SpanPath.FromPoints([new Vector(-15, 0, 0), new Vector(15, 0, 0)]));
        apdc.SetZ(-20);
        apdc.SetSampling(2.0);
        apdc.SetMinSampling(0.1);
        apdc.Run();
        List<CLPoint> pts = apdc.GetCLPoints();
        var xs = pts.Select(p => p.X).ToList();
        Assert.Equal(xs.OrderBy(x => x).ToList(), xs);
        Assert.True(pts.Count > 16);
    }

    [Fact]
    public void PointDropCutter_OnShellBox()
    {
        var pdc = new PointDropCutter();
        pdc.SetSTL(BoxShell(10, 10, 5)); // SShell via STLSurf.FromObject
        pdc.SetCutter(new BallCutter(4, 20));
        CLPoint cl = pdc.Run(new CLPoint(5, 5, -10));
        Assert.Equal(5.0, cl.Z, 9);
        CLPoint edge = pdc.Run(new CLPoint(11, 5, -10)); // 1 mm outside: ball touches the top edge
        Assert.Equal(5.0 - (2 - Math.Sqrt(3)), edge.Z, 9);
    }
}

public class PushCutterTests
{
    [Fact]
    public void Intervals_AgreeWithDrop()
    {
        // A point on a fiber lies in an interval iff the drop-cutter z there is above the fiber.
        var rng = new Random(7);
        foreach (MillingCutter c in Helpers.AllCutters())
        {
            for (int k = 0; k < 12; k++)
            {
                Triangle t = Helpers.RandomTriangle(rng, 3.0, 1.5, (k / 2) % 4);
                if (t.IsDegenerate()) continue;
                double zh = rng.Uniform(-2.0, 1.0);
                bool xfib = k % 2 == 0;
                double off = rng.Uniform(-2, 2);
                Fiber f = xfib
                    ? new Fiber(new Vector(-10, off, zh), new Vector(10, off, zh))
                    : new Fiber(new Vector(off, -10, zh), new Vector(off, 10, zh));
                var i = new Interval();
                c.PushCutter(f, i, t);
                f.AddInterval(i);
                for (int s = 0; s <= 200; s++)
                {
                    double tv = s / 200.0;
                    Vector p = f.Point(tv);
                    var cl = new CLPoint(p.X, p.Y, -100);
                    c.DropCutter(cl, t);
                    bool inside = f.Ints.Any(iv => iv.Lower <= tv && tv <= iv.Upper);
                    const double margin = 1e-3;
                    if (cl.Z > zh + margin)
                    {
                        Assert.True(inside, $"{c}: drop z={cl.Z} > zh={zh} at t={tv} but not in [{string.Join(", ", f.Ints)}]");
                    }
                    else if (cl.Z < zh - margin)
                    {
                        bool near = f.Ints.Any(iv => Math.Abs(tv - iv.Lower) < 0.01 || Math.Abs(tv - iv.Upper) < 0.01);
                        Assert.True(!inside || near, $"{c}: drop z={cl.Z} < zh={zh} at t={tv} but in [{string.Join(", ", f.Ints)}]");
                    }
                }
            }
        }
    }
}

public class WaterlineTests
{
    private static double DistToRect(Vector p, double x0, double x1, double y0, double y1)
    {
        double dx = Math.Max(Math.Max(x0 - p.X, 0), p.X - x1);
        double dy = Math.Max(Math.Max(y0 - p.Y, 0), p.Y - y1);
        return Math.Sqrt(dx * dx + dy * dy);
    }

    private static List<List<Vector>> CheckBox(Waterline wl, MillingCutter cutter, double sampling)
    {
        wl.SetSTL(Box(20, 10, 10, -10, -5, 0));
        wl.SetCutter(cutter);
        wl.SetZ(5.0);
        wl.SetSampling(sampling);
        if (wl is AdaptiveWaterline) wl.SetMinSampling(sampling / 8.0);
        wl.Run();
        List<List<Vector>> loops = wl.GetLoops();
        Assert.Single(loops);
        double r = cutter.GetRadius();
        foreach (Vector p in loops[0])
        {
            Assert.Equal(5.0, p.Z, 9);
            Assert.Equal(r, DistToRect(p, -10, 10, -5, 5), 6);
        }
        Assert.True(loops[0].Count > 20);
        Toolpath path = wl.GetPath(safeHeight: 20, feed: 10, climb: true);
        Assert.True(path.Count > 20);
        return loops;
    }

    [Fact] public void Box_Cyl() => CheckBox(new Waterline(), new CylCutter(4, 20), 0.5);

    [Fact] public void Box_Ball() => CheckBox(new Waterline(), new BallCutter(4, 20), 0.5);

    [Fact] public void Box_Bull() => CheckBox(new Waterline(), new BullCutter(4, 1, 20), 0.5);

    [Fact] public void Box_Adaptive() => CheckBox(new AdaptiveWaterline(), new CylCutter(4, 20), 1.0);

    [Fact]
    public void TwoIslands_FromBooleanUnion()
    {
        SShell shell = SShell.Union(BoxShell(5, 5, 5, -10, -2.5, 0), BoxShell(5, 5, 5, 5, -2.5, 0));
        Assert.False(shell.BooleanFailed);
        List<List<Vector>> loops = CamOperations.WaterlineLoops(STLSurf.FromShell(shell), new CylCutter(2, 10), 2.0, 0.3);
        Assert.Equal(2, loops.Count);
    }

    [Fact]
    public void Sphere_Ball()
    {
        List<List<Vector>> loops = CamOperations.WaterlineLoops(Sphere(10, 0.02), new BallCutter(4, 20), 3.0, 0.5);
        Assert.Single(loops);
        // the ball centre at z = 5 must be 12 from the sphere centre
        foreach (Vector p in loops[0])
        {
            double rr = Math.Sqrt(p.X * p.X + p.Y * p.Y);
            Assert.True(Math.Abs(Math.Sqrt(rr * rr + 25.0) - 12.0) < 0.1, $"{p}");
        }
    }

    [Fact]
    public void Polygon_AndClimbDirection()
    {
        var wl = new Waterline();
        wl.SetSTL(Box(20, 10, 10, -10, -5, 0));
        wl.SetCutter(new CylCutter(4, 20));
        wl.SetZ(5);
        wl.SetSampling(0.5);
        wl.Run();
        SPolygon poly = wl.GetPolygon();
        Assert.Single(poly.L);
        // offset box: 20x10 grown by r = 2 with round corners
        double area = Math.Abs(poly.SignedArea());
        double expect = 24 * 14 - (4 - Math.PI) * 4;
        Assert.True(Math.Abs(area - expect) < 1.0, $"area {area}, expected {expect}");
        Assert.True(poly.ContainsPoint(new Vector(0, 0, 5)));

        foreach (bool climb in new[] { true, false })
        {
            Toolpath tp = wl.GetPath(safeHeight: 20, climb: climb);
            List<Vector> cut = tp.Commands.Where(c => c.NormalizedName == "G1")
                                 .Select(c => new Vector(c.X!.Value, c.Y!.Value, c.Z!.Value)).ToList();
            Assert.Equal(!climb, ToolpathBuilder.IsCounterClockwise(cut));
        }
    }
}

public class PathIOTests
{
    [Fact]
    public void SpanPath_FromToolpathWithArcs()
    {
        var tp = new Toolpath(
        [
            ToolpathCommand.Rapid(0, 0, 0),
            new ToolpathCommand { Name = "G1", X = 10, Y = 0 },
            new ToolpathCommand { Name = "G3", X = 10, Y = 0, I = -5, J = 0 }, // full circle
            new ToolpathCommand { Name = "G2", X = 20, Y = 0, I = 5, J = 0 },  // half circle
        ]);
        SpanPath sp = SpanPath.FromToolpath(tp);
        Assert.Equal(3, sp.Count);
        Assert.Equal(10, sp.SpanList[0].Length2d(), 9);
        Assert.Equal(2 * Math.PI * 5, sp.SpanList[1].Length2d(), 9);
        Assert.Equal(Math.PI * 5, sp.SpanList[2].Length2d(), 9);
        Vector mid = sp.SpanList[2].GetPoint(0.5); // G2 = clockwise: goes over the top
        Assert.Equal(15, mid.X, 9);
        Assert.Equal(5, mid.Y, 9);
    }

    [Fact]
    public void GCode_RoundTrip()
    {
        string gcode = "G90 (absolute)\nG0 X0 Y0 Z0\nG1 X10 F100\nG03 X10 Y0 I-5 J0 ; full circle\nG1 X0 Y5\nX0 Y8\n";
        Toolpath tp = Toolpath.ParseGCode(gcode);
        SpanPath sp = SpanPath.FromToolpath(tp);
        Assert.Equal(4, sp.Count);
        Assert.IsType<Arc>(sp.SpanList[1]);
        Assert.IsType<Line>(sp.SpanList[2]);
        Assert.IsType<Line>(sp.SpanList[3]); // modal G1
        string again = tp.ToGCode();
        Assert.Contains("G1 X10 F100", again);
        Assert.Contains("(full circle)", again);
    }

    [Fact]
    public void SpanPath_FromSolveSpaceCurves()
    {
        var curves = new SBezierList();
        curves.L.Add(SBezier.From(new Vector(-5, 0, 0), new Vector(0, 0, 0)));
        curves.L.AddRange(SBezier.CircleArcs(new Vector(5, 0, 0), Vector.UnitZ, Vector.Zero, Math.PI));
        curves.L.Add(SBezier.From(new Vector(0, 0, 0), new Vector(1, 2, 0), new Vector(3, 0, 0), new Vector(4, 1, 0)));
        SpanPath sp = SpanPath.FromBeziers(curves);
        Assert.IsType<Line>(sp.SpanList[0]);
        Assert.IsType<Arc>(sp.SpanList[1]);
        Assert.IsType<BezierSpan>(sp.SpanList[^1]);
        double arcLen = sp.SpanList.Skip(1).Take(sp.Count - 2).Sum(s => s.Length2d());
        Assert.Equal(5 * Math.PI, arcLen, 6);
        foreach (ISpan s in sp.SpanList.Skip(1).Take(sp.Count - 2))
            for (int k = 0; k <= 10; k++)
                Assert.Equal(5, (s.GetPoint(k / 10.0) - new Vector(5, 0, 0)).Magnitude(), 9);
        var bz = (BezierSpan)sp.SpanList[^1];
        Assert.True(bz.GetPoint(0).Equals(Vector.Zero));
        Assert.True(bz.GetPoint(1).Equals(new Vector(4, 1, 0)));
    }

    [Fact]
    public void Zigzag_Rectangle()
    {
        Assert.Equal(6, Patterns.ZigzagLines((0, 10, 0, 5), 1.0).Count);
        foreach (var (a, b) in Patterns.ZigzagLines((0, 10, 0, 10), 1.0, angle: 45))
            foreach (Vector p in new[] { a, b })
                Assert.True(p.X >= -1e-9 && p.X <= 10 + 1e-9 && p.Y >= -1e-9 && p.Y <= 10 + 1e-9);
        Assert.True(Patterns.ZigzagPath((0, 10, 0, 5), 1.0).Count > 0);
    }

    [Fact]
    public void Zigzag_PolygonWithHole()
    {
        var el = new SEdgeList();
        void Loop(params (double x, double y)[] pts)
        {
            for (int i = 0; i < pts.Length; i++)
            {
                var (x0, y0) = pts[i];
                var (x1, y1) = pts[(i + 1) % pts.Length];
                el.AddEdge(new Vector(x0, y0, 0), new Vector(x1, y1, 0));
            }
        }
        Loop((0, 0), (10, 0), (10, 10), (0, 10));
        Loop((3, 3), (7, 3), (7, 7), (3, 7));
        var poly = new SPolygon();
        Assert.True(el.AssemblePolygon(poly));
        var lines = Patterns.ZigzagLines(poly, 1.0, angle: 0, z: 2);
        double covered = 0;
        foreach (var (a, b) in lines)
        {
            Vector m = (a + b) * 0.5;
            Assert.False(m.X > 3 && m.X < 7 && m.Y > 3 && m.Y < 7, "piece inside the hole");
            Assert.Equal(2, a.Z);
            covered += (b - a).Magnitude();
        }
        // 11 lines of length 10 (both boundary lines included), minus 4 mm of hole on the
        // lines y = 3..6 (the half-open rule counts the hole's bottom edge, not its top edge)
        Assert.True(Math.Abs(covered - 94) < 1e-6, $"covered {covered}");
        Assert.Contains(lines, l => Math.Abs(l.Start.Y) < 1e-6);
        Assert.Contains(lines, l => Math.Abs(l.Start.Y - 10) < 1e-6);
        Assert.Contains(lines, l => Math.Abs(l.Start.Y - 5) < 1e-9 && Math.Abs((l.End - l.Start).Magnitude() - 3) < 1e-9);
    }

    [Fact]
    public void Filter_RemovesCollinear()
    {
        var pts = Enumerable.Range(0, 101).Select(x => new Vector(x * 0.1, 0, 0))
            .Concat(Enumerable.Range(1, 50).Select(y => new Vector(10, y * 0.1, 0)));
        List<CLPoint> output = Filters.FilterCollinear(pts, 0.001);
        Assert.True(output.Count <= 5);
        Assert.Equal(5.0, output[^1].Y, 9);
    }

    [Fact]
    public void DropCutterPath_Helper()
    {
        Toolpath path = CamOperations.DropCutterPath(Sphere(10, 0.1), new BallCutter(6, 20), stepover: 3,
                                                     sampling: 1.0, feed: 10, tolerance: 0.01);
        Assert.Contains(path.Commands, c => c.Name == "G1");
        Assert.Contains("G1", path.ToGCode());
    }

    [Fact]
    public void WaterlinePath_Helper()
    {
        Toolpath path = CamOperations.WaterlinePath(Box(10, 10, 10), new CylCutter(3, 20),
                                                    CamOperations.ZLevels(10, 0, 5), sampling: 0.5, feed: 10);
        string gc = path.ToGCode();
        Assert.Contains("G1", gc);
        Assert.Equal([5.0, 0.0], CamOperations.ZLevels(10, 0, 5));
    }
}

public class CutterFactoryTests
{
    [Fact]
    public void Shapes()
    {
        Assert.IsType<CylCutter>(CutterFactory.FromTool(new ToolDefinition("Endmill", 6) { CuttingEdgeHeight = 20 }));
        Assert.IsType<BallCutter>(CutterFactory.FromTool(new ToolDefinition("Ballend", 6)));
        Assert.IsType<BullCutter>(CutterFactory.FromTool(new ToolDefinition("Bullnose", 6) { CornerRadius = 1 }));
        var v = Assert.IsType<ConeCutter>(CutterFactory.FromTool(new ToolDefinition("V-Bit", 6) { CuttingEdgeAngle = 90 }));
        Assert.Equal(Math.PI / 4, v.Angle, 12);
        Assert.IsType<CylConeCutter>(CutterFactory.FromTool(
            new ToolDefinition("chamfer", 6) { CuttingEdgeAngle = 90, TipDiameter = 1 }));
        Assert.IsType<BallCutter>(CutterFactory.FromTool(new ToolDefinition("Shape/ballend.fcstd", 6)));
        Assert.Throws<ArgumentException>(() => CutterFactory.FromTool(new ToolDefinition("thread", 6)));
    }
}
