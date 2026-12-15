using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using Seg = SolveSpace.CAM.Tests.EngravingTests.Seg;

namespace SolveSpace.CAM.Tests;

public class HelicalBoringTests(ITestOutputHelper output)
{
    [Theory]
    [InlineData(12.0, 0.0, 0.0, true)]
    [InlineData(22.0, 0.0, 0.0, true)]
    [InlineData(40.0, 0.0, 0.0, true)]
    [InlineData(40.0, 0.1, 0.3, false)]
    [InlineData(61.0, 0.0, 0.2, true)]
    public void BoresTheHole_ToSize_WithFlatFloor(double d, double allowance, double finish, bool climb)
    {
        var c = new Vector(30, 20, 0);
        var hb = new HelicalBoring([c]) { Diameter = d, Top = 0, Bottom = -12, Allowance = allowance, FinishAllowance = finish, Climb = climb, Feed = 500 };
        hb.SetCutter(new CylCutter(10, 30));   // r = 5
        hb.Run();
        List<Seg> moves = EngravingTests.Moves(hb.GetPath());
        double wall = d / 2 - allowance, r = 5;

        // no tool position below the top beyond the wall (with allowance)
        double far = 0;
        foreach (Seg m in moves.Where(m => Math.Min(m.A.Z, m.B.Z) < -1e-9))
            foreach (Vector p in m.Sample(0.05))
                far = Math.Max(far, VectorOps.XyDistance(p, c) + r);
        Assert.True(far <= wall + 1e-6, $"cut to {far}, wall at {wall}");
        Assert.Equal(wall, far, 2);   // and the wall is reached

        // the helixes: arcs round the centre, at most the pitch down per turn, the right way round
        var arcs = moves.Where(m => m.Centre is not null).ToList();
        Assert.All(arcs, a => Assert.Equal(0, VectorOps.XyDistance(a.Centre!.Value, c), 9));
        Assert.All(arcs, a => Assert.Equal(climb, a.Ccw));
        foreach (Seg a in arcs)
        {
            double rho = VectorOps.XyDistance(a.A, c);
            Assert.Equal(rho, VectorOps.XyDistance(a.B, c), 9);
            bool fin = finish > 0 && Math.Abs(rho - (d / 2 - r - allowance)) < 1e-9;
            Assert.True(a.A.Z - a.B.Z <= hb.PitchAt(rho, fin) / 2 + 1e-9);
        }
        // nothing below the bottom, and the whole floor is cut there
        Assert.Equal(-12, moves.Min(m => m.B.Z), 12);
        var bottom = moves.Where(m => !m.Rapid && Math.Abs(m.A.Z + 12) < 1e-9 && Math.Abs(m.B.Z + 12) < 1e-9)
                          .SelectMany(m => m.Sample(0.1)).Select(p => p.ProjectXy()).ToList();
        double gap = 0;
        for (double x = -wall; x <= wall; x += 0.25)
            for (double y = -wall; y <= wall; y += 0.25)
            {
                if (x * x + y * y > Numeric.Square(wall - 0.02)) continue;
                var p = new Point2d(c.X + x, c.Y + y);
                gap = Math.Max(gap, bottom.Min(q => q.DistanceTo(p)) - r);
            }
        output.WriteLine($"D{d}: radii {string.Join(", ", hb.HelixRadii(hb.Holes[0]).Select(x => x.ToString("F2")))}, uncovered {gap:F3}");
        Assert.True(gap <= 0.02, $"floor point {gap} beyond the tool");
    }

    [Fact]
    public void Radii_InsideOut_AndFinishing()
    {
        var hb = new HelicalBoring([new DrillHole(0, 0, 50)]) { FinishAllowance = 0.25, Top = 0, Bottom = -5 };
        hb.SetCutter(new CylCutter(10, 30));
        var radii = hb.HelixRadii(hb.Holes[0]);
        Assert.Equal(2.5, radii[0], 12);                  // clears the middle
        Assert.Equal(19.75, radii[^2], 12);               // roughing leaves the finish allowance
        Assert.Equal(20, radii[^1], 12);                  // the finishing helix
        for (int i = 1; i < radii.Count - 1; i++) Assert.True(radii[i] - radii[i - 1] <= 5 + 1e-12);
        // a small hole: one helix
        var small = new HelicalBoring([new DrillHole(0, 0, 14)]);
        small.SetCutter(new CylCutter(10, 30));
        Assert.Equal([2.0], small.HelixRadii(small.Holes[0]));
    }

    [Fact]
    public void PerHoleSizes_FromCurves_AndOrder()
    {
        var curves = new SBezierList();
        foreach (var (x, dia) in new[] { (0.0, 16.0), (40.0, 24.0), (80.0, 16.0), (120.0, 6.0) })
            curves.L.AddRange(SBezier.CircleArcs(new Vector(x, 0, 0), Vector.UnitZ, new Vector(x + dia / 2, 0, 0), 2 * Math.PI));
        var hb = HelicalBoring.FromCurves(curves, minDiameter: 12);
        Assert.Equal(3, hb.Holes.Count);
        hb.SetCutter(new CylCutter(8, 30));
        hb.Top = 0; hb.Bottom = -6; hb.StartPoint = new Vector(130, 0, 0);
        hb.Run();
        Assert.Equal([80.0, 40.0, 0.0], hb.GetOrderedHoles().Select(h => Math.Round(h.X, 9)));
        List<Seg> moves = EngravingTests.Moves(hb.GetPath());
        // each hole bored to its own size
        foreach (DrillHole h in hb.Holes)
        {
            var c = new Vector(h.X, h.Y, 0);
            double far = moves.Where(m => m.B.Z < -1e-9 && VectorOps.XyDistance(m.B, c) < 15).Max(m => VectorOps.XyDistance(m.B, c));
            Assert.Equal(h.Diameter / 2 - 4, far, 9);
        }
        // a hole with its own bottom
        var deep = new HelicalBoring([new DrillHole(0, 0, 20, Bottom: -20), new DrillHole(50, 0, 20)]) { Top = 0, Bottom = -5 };
        deep.SetCutter(new CylCutter(8, 30));
        deep.Run();
        var dm = EngravingTests.Moves(deep.GetPath());
        Assert.Equal(-20, dm.Where(m => m.B.X < 25).Min(m => m.B.Z), 12);
        Assert.Equal(-5, dm.Where(m => m.B.X > 25).Min(m => m.B.Z), 12);
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var hb = new HelicalBoring([new DrillHole(0, 0, 10)]) { Top = 0, Bottom = -3 };
        Assert.Throws<InvalidOperationException>(() => hb.Run());
        Assert.Throws<InvalidOperationException>(() => hb.GetPath());
        hb.SetCutter(new CylCutter(10, 30));                       // as wide as the hole
        Assert.Throws<InvalidOperationException>(() => hb.Run());
        hb.SetCutter(new CylCutter(6, 30));
        hb.Pitch = 0;
        Assert.Throws<InvalidOperationException>(() => hb.Run());
        hb.Pitch = null; hb.Bottom = 1;
        Assert.Throws<InvalidOperationException>(() => hb.Run());
        Assert.Throws<InvalidOperationException>(() => new HelicalBoring([new Vector(0, 0, 0)]) { Bottom = -1 }.Run());
    }
}
