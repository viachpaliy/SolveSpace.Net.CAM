using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class TappingTests(ITestOutputHelper output)
{
    private sealed record HoleLog(double X, double Y, List<(double from, double to)> Downs, double Deepest);

    /// <summary>
    /// Runs an expanded program like a machine: checks that nothing moves sideways below
    /// R, that every move below R is a feed at <paramref name="feed"/> with the spindle
    /// forward going down and reversed coming up, and that the spindle ends stopped.
    /// </summary>
    private static List<HoleLog> Simulate(Toolpath expanded, double r, double feed, bool leftHand)
    {
        var holes = new List<HoleLog>();
        Vector pos = new(0, 0, 100);
        int spindle = 0;
        double? f = null;
        int forward = leftHand ? -1 : 1;
        HoleLog? cur = null;
        foreach (ToolpathCommand c in expanded.Commands)
        {
            string n = c.NormalizedName;
            if (n == "M3") spindle = 1;
            if (n == "M4") spindle = -1;
            if (n == "M5") spindle = 0;
            Assert.False(c.IsCannedCycle || c.IsRigidTap, "not expanded");
            if (!c.IsMove) continue;
            if (c.F is double ff) f = ff;
            var next = new Vector(c.X ?? pos.X, c.Y ?? pos.Y, c.Z ?? pos.Z);
            bool sideways = VectorOps.XyDistance(pos, next) > 1e-9;
            if (sideways) Assert.True(Math.Min(pos.Z, next.Z) >= r - 1e-9, $"sideways move below R: {c}");
            if (Math.Min(pos.Z, next.Z) < r - 1e-9)
            {
                Assert.Equal("G1", n);
                Assert.Equal(feed, f!.Value, 9);
                if (next.Z < pos.Z)
                {
                    Assert.Equal(forward, spindle);
                    if (cur is null || VectorOps.XyDistance(new Vector(cur.X, cur.Y, 0), next) > 1e-9)
                        holes.Add(cur = new HoleLog(next.X, next.Y, new(), double.PositiveInfinity));
                    cur.Downs.Add((pos.Z, next.Z));
                    holes[^1] = cur = cur with { Deepest = Math.Min(cur.Deepest, next.Z) };
                }
                else Assert.Equal(-forward, spindle);
            }
            pos = next;
        }
        Assert.Equal(0, spindle);
        return holes;
    }

    public static IEnumerable<object[]> Cases()
    {
        foreach (TapMode mode in Enum.GetValues<TapMode>())
            foreach (bool lh in new[] { false, true })
                foreach (double? peck in new double?[] { null, 4.0 })
                    foreach (bool safe in new[] { true, false })
                        if (!(mode == TapMode.FloatingHolder && peck is not null))
                            yield return [mode, lh, peck!, safe];
    }

    private static Tapping Make(TapMode mode, bool lh, double? peck, bool safe)
    {
        var holes = new[] { new DrillHole(0, 0), new DrillHole(30, 0, Bottom: -8), new DrillHole(30, 20), new DrillHole(0, 20) };
        return new Tapping(holes)
        {
            Mode = mode, LeftHand = lh, PeckDepth = peck, ReturnToSafeHeight = safe,
            Pitch = 1.25, SpindleSpeed = 400, Top = 0, Bottom = -12, SafeHeight = 15,
        };
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void TapsEveryHole_InStepWithTheSpindle(TapMode mode, bool lh, double? peck, bool safe)
    {
        Tapping tap = Make(mode, lh, peck, safe);
        tap.Run();
        Toolpath tp = tap.GetPath();
        Assert.Equal(1.25 * 400, tap.Feed, 12);
        Assert.Equal(2.5, tap.R, 12);
        List<HoleLog> log = Simulate(tp.ExpandCannedCycles(), tap.R, tap.Feed, lh);
        Assert.Equal(4, log.Count);
        foreach (HoleLog h in log)
        {
            DrillHole hole = tap.Holes.Single(x => Math.Abs(x.X - h.X) < 1e-9 && Math.Abs(x.Y - h.Y) < 1e-9);
            Assert.Equal(tap.HoleBottom(hole), h.Deepest, 9);
            // every pass starts at R; pecks go at most PeckDepth deeper than the last
            double last = tap.R;
            foreach (var (from, to) in h.Downs)
            {
                Assert.Equal(tap.R, from, 9);
                if (peck is double q) Assert.True(last - to <= q + 1e-9);
                last = to;
            }
            Assert.Equal(peck is null ? 1 : tap.PeckDepths(hole).Count, h.Downs.Count);
        }
        // the same program read back from G-code text gives the same moves
        string text = tp.ToGCode();
        Assert.Equal(tp.ExpandCannedCycles().ToGCode(), Toolpath.ParseGCode(text).ExpandCannedCycles().ToGCode());
        output.WriteLine($"{mode} {(lh ? "LH" : "RH")} peck {peck?.ToString() ?? "-"} {(safe ? "G98" : "G99")}: " +
                         $"{tp.Count} lines, expanded {tp.ExpandCannedCycles().Count}");
    }

    [Fact]
    public void GCode_Words()
    {
        Tapping g331 = Make(TapMode.RigidG331, false, 4, true);
        g331.Run();
        string a = g331.GetPath().ToGCode();
        Assert.Contains("M3 S400", a);
        Assert.Contains("G33.1 Z-12 K1.25", a);
        Assert.Contains("G33.1 Z-1.5 K1.25", a);   // first peck: R 2.5 − 4
        Assert.DoesNotContain("G84", a);

        Tapping m29 = Make(TapMode.RigidM29, true, 4, false);
        m29.Run();
        string b = m29.GetPath().ToGCode();
        Assert.Contains("M4 S400", b);
        Assert.Contains("M29 S400", b);
        Assert.Contains("G99", b);
        Assert.Matches(@"G74 X\S+ Y\S+ Z-12 R2.5 Q4 F500", b);
        Assert.Contains("G80", b);

        Tapping fl = Make(TapMode.FloatingHolder, false, null, true);
        fl.DwellTime = 0.3;
        fl.Run();
        string c = fl.GetPath().ToGCode();
        Assert.Matches(@"G84 X\S+ Y\S+ Z-12 R2.5 P0.3 F500", c);
        Assert.DoesNotContain("M29", c);

        // parsing keeps the words
        Toolpath parsed = Toolpath.ParseGCode("M3 S800\nG0 X1 Y2 Z3\nG33.1 Z-5 K0.8\nS1200\n");
        Assert.Equal(800, parsed.Commands.Single(x => x.NormalizedName == "M3").S);
        ToolpathCommand rt = parsed.Commands.Single(x => x.IsRigidTap);
        Assert.Equal(-5, rt.Z);
        Assert.Equal(0.8, rt.K);
        Assert.Contains(parsed.Commands, x => x.S == 1200 && x.Name == "");
        Assert.Equal("S1200", parsed.Commands.Single(x => x.S == 1200).ToGCode());
    }

    [Fact]
    public void Comments_NeverNest()
    {
        Assert.Equal("(a [b] c)", ToolpathCommand.FromComment("a (b) c").ToGCode());
        Assert.Equal("G0 Z5 (up [safe])", (ToolpathCommand.Rapid(z: 5) with { Comment = "up (safe)" }).ToGCode());
    }

    [Fact]
    public void G331_Expansion_FeedsAtKTimesS()
    {
        Toolpath tp = Toolpath.ParseGCode("M4 S300\nG0 X5 Y5 Z2\nG33.1 Z-10 K1.5\nM5\n");
        Toolpath ex = tp.ExpandCannedCycles();
        var feeds = ex.Commands.Where(c => c.NormalizedName == "G1").ToList();
        Assert.Equal(2, feeds.Count);
        Assert.All(feeds, c => Assert.Equal(450, c.F));
        Assert.Equal(-10, feeds[0].Z);
        Assert.Equal(2, feeds[1].Z);
        // left-hand (M4): reversed to M3 at the bottom, then back to M4
        var codes = ex.Commands.Where(c => c.NormalizedName is "M3" or "M4").Select(c => c.NormalizedName).ToList();
        Assert.Equal(["M4", "M3", "M4"], codes);
        Assert.Throws<InvalidOperationException>(() => Toolpath.ParseGCode("G0 X0 Y0 Z1\nG33.1 X3 Z-2 K1\n").ExpandCannedCycles());
    }

    [Fact]
    public void FromCurves_AndOrder()
    {
        var curves = new SBezierList();
        foreach (double x in new[] { 0.0, 50.0, 25.0 })
            curves.L.AddRange(SBezier.CircleArcs(new Vector(x, 0, 0), Vector.UnitZ, new Vector(x + 3.4, 0, 0), 2 * Math.PI));
        Tapping tap = Tapping.FromCurves(curves);
        tap.Pitch = 1.25; tap.SpindleSpeed = 300; tap.Bottom = -10; tap.StartPoint = new Vector(-10, 0, 0);
        tap.Run();
        Assert.Equal([0.0, 25.0, 50.0], tap.GetOrderedHoles().Select(h => Math.Round(h.X, 9)));
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var tap = new Tapping([new DrillHole(0, 0)]) { Bottom = -5 };
        Assert.Throws<InvalidOperationException>(() => tap.Run());              // no pitch
        tap.Pitch = 1;
        Assert.Throws<InvalidOperationException>(() => tap.Run());              // no speed
        tap.SpindleSpeed = 500; tap.PeckDepth = 2;
        Assert.Throws<InvalidOperationException>(() => tap.Run());              // floating cannot peck
        tap.Mode = TapMode.RigidM29; tap.Bottom = 1;
        Assert.Throws<InvalidOperationException>(() => tap.Run());
        tap.Bottom = -5; tap.RetractHeight = -1;
        Assert.Throws<InvalidOperationException>(() => tap.Run());
        Assert.Throws<InvalidOperationException>(() => new Tapping([new DrillHole(0, 0)]).GetPath());
    }
}
