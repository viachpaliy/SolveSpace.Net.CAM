using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class DrillingTests(ITestOutputHelper output)
{
    /// <summary>What a machine running the (expanded) program does at each hole.</summary>
    private sealed record HoleVisit(double X, double Y, double Deepest, List<double> FeedDepths, List<double> Zs);

    /// <summary>
    /// Runs the moves of an expanded program and checks the rules every drilling program must
    /// keep: no sideways move below <paramref name="r"/>, only vertical moves below the top;
    /// returns what happened at each hole.
    /// </summary>
    private static List<HoleVisit> Simulate(Toolpath tp, double top, double r, out List<double> travelHeights)
    {
        Assert.False(tp.HasCannedCycles);
        var visits = new List<HoleVisit>();
        travelHeights = new List<double>();
        double x = double.NaN, y = double.NaN, z = double.NaN;
        HoleVisit? cur = null;
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (!c.IsMove) continue;
            Assert.True(c.NormalizedName is "G0" or "G1");
            double nx = c.X ?? x, ny = c.Y ?? y, nz = c.Z ?? z;
            bool sideways = !(Math.Abs(nx - x) < 1e-12 && Math.Abs(ny - y) < 1e-12) && !double.IsNaN(x + y) || double.IsNaN(x + y) && (c.X.HasValue || c.Y.HasValue);
            if (sideways)
            {
                Assert.True(Math.Min(z, nz) >= r - 1e-12, $"sideways move at z {Math.Min(z, nz)} below the R plane {r}");
                Assert.Equal(z, nz);  // XY travel at one height
                travelHeights.Add(z);
                cur = null;
            }
            else if (nz < z)
            {
                if (nz < top)
                {
                    if (cur is null || cur.X != nx || cur.Y != ny)
                    {
                        cur = new HoleVisit(nx, ny, nz, new(), new());
                        visits.Add(cur);
                    }
                    if (c.NormalizedName == "G1") cur.FeedDepths.Add(nz);
                    else Assert.True(nz >= cur.Deepest - 1e-12, "rapid move into uncut material");
                    cur = cur with { Deepest = Math.Min(cur.Deepest, nz) };
                    visits[^1] = cur;
                }
            }
            if (cur is not null) cur.Zs.Add(nz);
            x = nx; y = ny; z = nz;
        }
        return visits;
    }

    private static Vector[] Grid(int n, double pitch, int seed)
    {
        var pts = new List<Vector>();
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                pts.Add(new Vector(i * pitch, j * pitch, 0));
        var rnd = new Random(seed);
        return pts.OrderBy(_ => rnd.Next()).ToArray();
    }

    private static Drilling Make(DrillCycle cycle, IEnumerable<Vector>? holes = null)
    {
        var d = new Drilling(holes ?? [new Vector(0, 0, 0), new Vector(30, 0, 0), new Vector(30, 20, 0), new Vector(5, 25, 0)])
        {
            Cycle = cycle, Top = 0, Bottom = -12, RetractHeight = 2, SafeHeight = 15, Feed = 120,
            PeckDepth = 4, DwellTime = 0.5, TapPitch = 1.25, SpindleSpeed = 400,
        };
        return d;
    }

    [Theory]
    [InlineData(DrillCycle.Drill, "G81")]
    [InlineData(DrillCycle.Dwell, "G82")]
    [InlineData(DrillCycle.Peck, "G83")]
    [InlineData(DrillCycle.ChipBreak, "G73")]
    [InlineData(DrillCycle.Tap, "G84")]
    [InlineData(DrillCycle.Bore, "G85")]
    [InlineData(DrillCycle.BoreDwell, "G89")]
    public void EveryCycle_DrillsEachHoleOnce_ToDepth_Safely(DrillCycle cycle, string code)
    {
        foreach (bool g98 in new[] { true, false })
        {
            Drilling d = Make(cycle);
            d.ReturnToSafeHeight = g98;
            d.Run();
            Toolpath canned = d.GetPath();
            var cycles = canned.Commands.Where(c => c.IsCannedCycle).ToList();
            Assert.Equal(4, cycles.Count);
            Assert.All(cycles, c => Assert.Equal(code, c.NormalizedName));
            Assert.Contains(canned.Commands, c => c.NormalizedName == (g98 ? "G98" : "G99"));
            Assert.Equal("G80", canned.Commands.Last(c => !c.IsMove).NormalizedName);

            // the expansion, also through G-code text
            d.UseCannedCycles = false;
            Toolpath expanded = d.GetPath();
            Toolpath reparsed = Toolpath.ParseGCode(canned.ToGCode()).ExpandCannedCycles();
            Assert.Equal(expanded.ToGCode(), reparsed.ToGCode());

            List<HoleVisit> visits = Simulate(expanded, 0, 2, out List<double> travel);
            Assert.Equal(4, visits.Count);
            Assert.Equal(d.GetOrderedHoles().Select(h => (h.X, h.Y)), visits.Select(v => (v.X, v.Y)));
            Assert.All(visits, v => Assert.Equal(-12, v.Deepest, 12));
            // travel between holes at the safe height (G98) or at the R plane (G99)
            Assert.All(travel.Skip(1), h => Assert.Equal(g98 ? 15 : 2, h, 12));
            // every material-removing move is a feed
            if (cycle is DrillCycle.Peck or DrillCycle.ChipBreak)
            {
                foreach (HoleVisit v in visits)
                {
                    // each peck goes at most Q deeper than the last: 2 -> -2 -> -6 -> -10 -> -12
                    double deepest = 2;
                    foreach (double f in v.FeedDepths)
                    {
                        Assert.InRange(deepest - f, 1e-9, 4 + 1e-12);
                        deepest = f;
                    }
                    Assert.Equal(4, v.FeedDepths.Count);
                    // G83 pulls out to R between pecks (and G99 once more at the end)
                    if (cycle == DrillCycle.Peck)
                        Assert.Equal(g98 ? 3 : 4, v.Zs.Count(z => Math.Abs(z - 2) < 1e-12));
                }
            }
            if (cycle is DrillCycle.Bore or DrillCycle.BoreDwell or DrillCycle.Tap)
            {
                // fed out: the move up from the bottom is a feed
                int ups = expanded.Commands.Count(c => c.NormalizedName == "G1" && c.Z == 2);
                Assert.Equal(4, ups);
            }
        }
    }

    [Fact]
    public void Peck_DepthSequence_AndFullRetracts()
    {
        Drilling d = Make(DrillCycle.Peck, [new Vector(0, 0, 0)]);
        d.UseCannedCycles = false;
        d.Run();
        var zs = d.GetPath().Commands.Where(c => c.IsMove && c.Z.HasValue)
                  .Select(c => (c.NormalizedName, c.Z!.Value)).ToList();
        output.WriteLine(string.Join(" ", zs.Select(p => $"{p.Item1}Z{p.Item2}")));
        Assert.Equal(
            [("G0", 2.0), ("G1", -2.0), ("G0", 2.0), ("G0", -1.75), ("G1", -6.0), ("G0", 2.0), ("G0", -5.75),
             ("G1", -10.0), ("G0", 2.0), ("G0", -9.75), ("G1", -12.0), ("G0", 15.0), ("G0", 15.0)],
            zs.Skip(1).ToList());
    }

    [Fact]
    public void ChipBreak_BacksOffALittle()
    {
        Drilling d = Make(DrillCycle.ChipBreak, [new Vector(0, 0, 0)]);
        d.UseCannedCycles = false;
        d.ChipBreakRetract = 0.5;
        d.Run();
        var zs = d.GetPath().Commands.Where(c => c.IsMove && c.Z.HasValue).Select(c => c.Z!.Value).ToList();
        Assert.Equal([2.0, -2.0, -1.5, -6.0, -5.5, -10.0, -9.5, -12.0, 15.0, 15.0], zs.Skip(1).ToList());
    }

    [Fact]
    public void CannedGCode_Words_AndParsingModalCycles()
    {
        Drilling d = Make(DrillCycle.Peck);
        d.OptimizeOrder = false;
        d.Run();
        string g = d.GetPath().ToGCode();
        Assert.Contains("G83 X0 Y0 Z-12 R2 Q4 F120", g);
        Assert.Contains("G98", g);

        // a hand-written program: modal cycle, G99, a dwell, cancel and travel on
        Toolpath tp = Toolpath.ParseGCode("G0 Z10\nG99 G81 X10 Y10 Z-5 R1 F100\nX20\nY20 Z-8\nG80\nG0 X0 Y0\nG4 P1.5\n");
        var cyc = tp.Commands.Where(c => c.IsCannedCycle).ToList();
        Assert.Equal(3, cyc.Count);
        Assert.Equal((20.0, (double?)null), (cyc[1].X!.Value, cyc[1].Y));
        Assert.Equal(-8.0, cyc[2].Z);
        Assert.Equal(1.5, tp.Commands.Single(c => c.NormalizedName == "G4").P);
        Assert.Equal("G0", tp.Commands.Last(c => c.IsMove).NormalizedName);

        Toolpath ex = tp.ExpandCannedCycles();
        List<HoleVisit> v = Simulate(ex, 0, 1, out List<double> travel);
        Assert.Equal([(10.0, 10.0, -5.0), (20.0, 10.0, -5.0), (20.0, 20.0, -8.0)], v.Select(h => (h.X, h.Y, h.Deepest)));
        Assert.Equal([10.0, 1.0, 1.0, 1.0], travel);   // G99: stays at R between holes; then G0 X0 Y0 at R
        Assert.Contains(ex.Commands, c => c.NormalizedName == "G4" && c.P == 1.5);
        Assert.Equal(-8.0, tp.Points().Min(p => p.Z));   // Points() expands the cycles
    }

    [Fact]
    public void Order_IsMuchShorterThanGiven()
    {
        Vector[] holes = Grid(8, 10, 7);
        var given = new Drilling(holes) { Bottom = -5, OptimizeOrder = false };
        given.Run();
        var opt = new Drilling(holes) { Bottom = -5, StartPoint = new Vector(-20, -20, 0) };
        opt.Run();
        output.WriteLine($"given {given.TravelLength:F0}, optimised {opt.TravelLength:F0} (best {63 * 10 + Math.Sqrt(800):F0})");
        Assert.Equal(64, opt.GetOrderedHoles().Distinct().Count());
        Assert.True(opt.TravelLength <= 1.1 * (63 * 10 + Math.Sqrt(800)));
        Assert.True(opt.TravelLength < 0.3 * given.TravelLength);
        Assert.Equal((0.0, 0.0), (opt.GetOrderedHoles()[0].X, opt.GetOrderedHoles()[0].Y));  // nearest to the start
    }

    [Fact]
    public void FromCurves_FindsFullCircles_InTheDiameterRange()
    {
        var curves = new SBezierList();
        foreach (var (cx, d) in new[] { (10.0, 5.0), (30.0, 8.0), (50.0, 20.0) })
            curves.L.AddRange(SBezier.CircleArcs(new Vector(cx, 10, 0), Vector.UnitZ, new Vector(cx + d / 2, 10, 0), 2 * Math.PI));
        curves.L.AddRange(SBezier.CircleArcs(new Vector(70, 10, 0), Vector.UnitZ, new Vector(73, 10, 0), Math.PI));  // half circle
        var p = new[] { new Vector(0, 30, 0), new Vector(20, 30, 0), new Vector(20, 40, 0), new Vector(0, 40, 0) };
        for (int k = 0; k < 4; k++) curves.L.Add(SBezier.From(p[k], p[(k + 1) % 4]));

        Drilling all = Drilling.FromCurves(curves);
        Assert.Equal(3, all.Holes.Count);
        Drilling some = Drilling.FromCurves(curves, minDiameter: 4, maxDiameter: 10);
        Assert.Equal([(10.0, 5.0), (30.0, 8.0)], some.Holes.OrderBy(h => h.X).Select(h => (Math.Round(h.X, 9), Math.Round(h.Diameter, 9))));
    }

    [Fact]
    public void TipCompensation_AndPerHoleDepth()
    {
        var d = new Drilling([new DrillHole(0, 0, 8), new DrillHole(20, 0, 8, Bottom: -4)])
        {
            Bottom = -10, TipCompensation = true, OptimizeOrder = false,
        };
        d.Run();
        double extra = 4 / Math.Tan(59 * Math.PI / 180);
        Assert.Equal(-10 - extra, d.TipDepth(d.Holes[0]), 12);
        Assert.Equal(-4 - extra, d.TipDepth(d.Holes[1]), 12);
        var zs = d.GetPath().Commands.Where(c => c.IsCannedCycle).Select(c => c.Z!.Value).ToList();
        Assert.Equal([-10 - extra, -4 - extra], zs);
    }

    [Fact]
    public void Tapping_FeedFromPitch_AndSpindleReversal()
    {
        foreach (bool left in new[] { false, true })
        {
            Drilling d = Make(DrillCycle.Tap, [new Vector(0, 0, 0)]);
            d.Feed = null;
            d.LeftHandTap = left;
            d.Run();
            ToolpathCommand c = d.GetPath().Commands.Single(x => x.IsCannedCycle);
            Assert.Equal(left ? "G74" : "G84", c.NormalizedName);
            Assert.Equal(500.0, c.F!.Value, 9);   // 1.25 mm x 400 rpm
            d.UseCannedCycles = false;
            var codes = d.GetPath().Commands.Select(x => x.NormalizedName).Where(n => n is "M3" or "M4").ToList();
            Assert.Equal(left ? ["M3", "M4"] : ["M4", "M3"], codes);
        }
    }

    [Fact]
    public void Invalid_Settings()
    {
        var d = new Drilling([new Vector(0, 0, 0)]);
        Assert.Throws<InvalidOperationException>(d.Run);            // no depth
        d.Bottom = 1;
        Assert.Throws<ArgumentOutOfRangeException>(d.Run);          // above the top
        d.Bottom = -5;
        d.Cycle = DrillCycle.Peck;
        Assert.Throws<ArgumentOutOfRangeException>(d.Run);          // no peck depth
        d.Cycle = DrillCycle.Tap;
        Assert.Throws<InvalidOperationException>(d.Run);            // no feed or pitch
        d.Cycle = DrillCycle.Drill;
        d.RetractHeight = -1;
        Assert.Throws<ArgumentOutOfRangeException>(d.Run);          // R below the top
        d.RetractHeight = 20;
        Assert.Throws<ArgumentOutOfRangeException>(d.Run);          // R above the safe height
        d.RetractHeight = null;
        d.TipCompensation = true;
        Assert.Throws<InvalidOperationException>(d.Run);            // no diameter
        Assert.Throws<InvalidOperationException>(() =>
            Toolpath.ParseGCode("G0 Z5\nG83 X0 Y0 Z-5 R1 F100\n").ExpandCannedCycles());  // peck without Q
    }
}
