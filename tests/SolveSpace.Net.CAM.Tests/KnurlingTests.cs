using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class KnurlingTests(ITestOutputHelper output)
{
    private sealed record Move(string Name, double X0, double Z0, double X1, double Z1, double Minutes);

    private static Knurling Make(Action<Knurling>? set = null)
    {
        var k = new Knurling
        {
            Pattern = KnurlPattern.Diamond, Pitch = 1, BlankDiameter = 20,
            ZStart = 0, ZEnd = -25, WheelWidth = 10, SpindleSpeed = 300,
        };
        set?.Invoke(k);
        k.Run();
        return k;
    }

    /// <summary>Runs the program on a lathe: X diameter, Z; feed moves get their time from
    /// F per revolution (G95) or per minute (G94), with X moving at half the diameter change.
    /// Dwells are added as moves of no length.</summary>
    private static List<Move> Run(Toolpath tp, double rpm, out double minutes)
    {
        var moves = new List<Move>();
        double x = double.NaN, z = double.NaN;
        bool perRev = false;
        double? f = null;
        minutes = 0;
        foreach (ToolpathCommand c in tp.Commands)
        {
            string n = c.NormalizedName;
            if (n == "G95") perRev = true;
            if (n == "G94") perRev = false;
            if (n == "G4") { minutes += c.P!.Value / 60; moves.Add(new Move("G4", x, z, x, z, c.P.Value / 60)); continue; }
            if (!c.IsMove) continue;
            Assert.True(n is "G0" or "G1", $"unexpected {c}");
            Assert.Null(c.Y);
            if (c.F is double ff) f = ff;
            double x1 = c.X ?? x, z1 = c.Z ?? z, t = 0;
            if (n == "G1")
            {
                double perMin = perRev ? f!.Value * rpm : f!.Value;
                double dz = double.IsNaN(z) ? 0 : z1 - z, dx = double.IsNaN(x) ? 0 : (x1 - x) / 2;
                t = Math.Sqrt(dz * dz + dx * dx) / perMin;
                minutes += t;
            }
            moves.Add(new Move(n, x, z, x1, z1, t));
            (x, z) = (x1, z1);
        }
        return moves;
    }

    [Theory]
    [InlineData(KnurlMode.Form, 1, true, -25.0)]
    [InlineData(KnurlMode.Form, 3, true, -25.0)]
    [InlineData(KnurlMode.Form, 2, false, -25.0)]
    [InlineData(KnurlMode.Form, 2, true, 30.0)]
    [InlineData(KnurlMode.Form, 2, true, -8.0)]     // shorter than the wheel: plunge knurl
    [InlineData(KnurlMode.Cut, 1, true, -25.0)]
    [InlineData(KnurlMode.Cut, 3, false, -25.0)]
    [InlineData(KnurlMode.Cut, 2, true, 6.0)]
    public void Wheel_CoversTheKnurl_NeverPassesTheEnd(KnurlMode mode, int passes, bool perRev, double zEnd)
    {
        Knurling k = Make(t => { t.Mode = mode; t.Passes = passes; t.FeedPerRevolution = perRev; t.ZEnd = zEnd; });
        List<Move> moves = Run(k.GetPath(), 300, out double minutes);
        double u = Math.Sign(zEnd), w = 5, blank = 20, finalX = k.PassDiameters[^1];
        double lo = Math.Min(0, zEnd), hi = Math.Max(0, zEnd);
        var covered = new List<(double a, double b)>();   // Z covered by the wheel at full depth
        double deepest = double.MaxValue;
        foreach (Move m in moves)
        {
            if (double.IsNaN(m.X0) || double.IsNaN(m.Z0)) continue;   // from the unknown start
            double xMin = Math.Min(m.X0, m.X1);
            deepest = Math.Min(deepest, xMin);
            // rapids stay above the clearance diameter, except straight out of the work
            if (m.Name == "G0")
                Assert.True(xMin >= blank + 2 - 1e-9 || (m.Z1 == m.Z0 && m.X1 >= blank + 2 - 1e-9), $"rapid below the clearance diameter: {m}");
            if (xMin < blank - 1e-9)
            {
                Assert.True(m.Name is "G1" or "G4" || m.Z1 == m.Z0 && m.X1 > m.X0, m.Name);   // or a retract
                // the wheel's far edge never passes ZEnd (a shoulder there is safe)
                Assert.True(u * (m.Z0 + u * w) <= u * zEnd + 1e-9 && u * (m.Z1 + u * w) <= u * zEnd + 1e-9, "the wheel passes ZEnd");
                if (mode == KnurlMode.Form)
                    // a form wheel is on the work while below the blank: at least part of it over the knurl
                    Assert.True(u * (m.Z0 + u * w) >= -1e-9);
                else if (m.X1 < m.X0 - 1e-12)
                    // cut knurling sets the depth in the air, the wheel clear of the end
                    Assert.True(u * (m.Z0 + u * w) <= -1 + 1e-9, "cut infeed on the work");
                if (Math.Abs(m.X1 - finalX) < 1e-9 && Math.Abs(m.X0 - finalX) < 1e-9 || m.Name == "G4" && Math.Abs(m.X0 - finalX) < 1e-9)
                    covered.Add((Math.Min(m.Z0, m.Z1) - w, Math.Max(m.Z0, m.Z1) + w));
                if (m.Name == "G1" && Math.Abs(m.X1 - m.X0) > 1e-12 && m.X1 < m.X0 && mode == KnurlMode.Form && passes > 1 && !k.IsPlungeKnurl)
                    // deeper only at the ends of the travel
                    Assert.True(Math.Abs(m.Z0 - k.CentreTravel.from) < 1e-9 || Math.Abs(m.Z0 - k.CentreTravel.to) < 1e-9);
            }
        }
        Assert.Equal(finalX, deepest, 9);
        Assert.Equal(blank - 2 * k.InfeedDepth, finalX, 9);
        // the whole knurl length is under the wheel at full depth
        Assert.True(covered.Count > 0, "never at full depth");
        Assert.True(covered.Min(c => c.a) <= lo + 1e-9 && covered.Max(c => c.b) >= hi - 1e-9,
            $"covered {covered.Min(c => c.a)}..{covered.Max(c => c.b)} of {lo}..{hi}");
        Assert.Equal(k.CuttingTime, minutes, 9);
        output.WriteLine($"{mode} x{passes} {(perRev ? "G95" : "G94")} to Z{zEnd}: {moves.Count} moves, {minutes * 60:0.#} s");
    }

    [Fact]
    public void Form_GoesBackAndForth_Cut_OneWay()
    {
        List<Move> form = Run(Make(t => t.Passes = 3).GetPath(), 300, out _);
        var formZ = form.Where(m => m.Name == "G1" && Math.Abs(m.Z1 - m.Z0) > 1e-9).Select(m => Math.Sign(m.Z1 - m.Z0)).ToList();
        Assert.Equal([-1, 1, -1], formZ);
        // stays on the work: no retract between the passes
        Assert.Single(form, m => m.Name == "G1" && m.X1 > m.X0);
        List<Move> cut = Run(Make(t => { t.Passes = 3; t.Mode = KnurlMode.Cut; }).GetPath(), 300, out _);
        var cutZ = cut.Where(m => m.Name == "G1" && Math.Abs(m.Z1 - m.Z0) > 1e-9).Select(m => Math.Sign(m.Z1 - m.Z0)).ToList();
        Assert.Equal([-1, -1, -1], cutZ);
        var depths = cut.Where(m => m.Name == "G1" && Math.Abs(m.Z1 - m.Z0) > 1e-9).Select(m => m.X0).ToList();
        Assert.True(depths[0] > depths[1] && depths[1] > depths[2]);
    }

    [Fact]
    public void Tracking()
    {
        Knurling straight = Make(t => t.Pattern = KnurlPattern.Straight);
        Assert.Equal(1, straight.TransversePitch, 12);
        Assert.Equal(20 * Math.PI, straight.TeethCount, 9);   // 62.83
        Assert.Equal(63 / Math.PI, straight.NearestTrackingDiameter, 9);
        Assert.Equal(20 * Math.PI - 63, straight.TrackingError, 9);
        Knurling diamond = Make();
        Assert.Equal(1 / Math.Cos(Math.PI / 6), diamond.TransversePitch, 12);
        double n = 20 * Math.PI * Math.Cos(Math.PI / 6);   // 54.41
        Assert.Equal(n, diamond.TeethCount, 9);
        Assert.Equal(54 / Math.PI / Math.Cos(Math.PI / 6), diamond.NearestTrackingDiameter, 9);
        // strict: refused off tracking, accepted on a tracking blank
        Assert.Throws<InvalidOperationException>(() => Make(t => t.StrictTracking = true));
        double good = diamond.NearestTrackingDiameter;
        Knurling ok = Make(t => { t.StrictTracking = true; t.BlankDiameter = good; });
        Assert.Equal(0, ok.TrackingError, 9);
        output.WriteLine($"diamond 1 mm at 30 deg on D20: {n:0.###} teeth, tracking D {good:0.####}");
    }

    [Fact]
    public void Depths_And_Program()
    {
        Assert.Equal(0.5, Make().ToothDepth, 12);
        Assert.Equal(0.25, Make().InfeedDepth, 12);                               // form: half
        Assert.Equal(0.5, Make(t => t.Mode = KnurlMode.Cut).InfeedDepth, 12);   // cut: whole
        Assert.Equal(1 / (2 * Math.Tan(Math.PI / 6)), Make(t => t.ToothAngle = 60).ToothDepth, 12);
        Assert.Equal([19.8, 19.6, 19.4], Make(t => { t.Depth = 0.3; t.Passes = 3; }).PassDiameters.Select(d => Math.Round(d, 9)));

        string g = Make().GetPath().ToGCode();
        output.WriteLine(g);
        string[] lines = g.Split(Environment.NewLine, StringSplitOptions.RemoveEmptyEntries);
        int Line(string s) => Array.FindIndex(lines, l => l.StartsWith(s, StringComparison.Ordinal));
        Assert.True(Line("M3 S300") > 0 && Line("M3 S300") < Line("G95") && Line("G95") < Line("G1"));
        Assert.True(Line("G4 P0.6") > Line("G1 X19.5 F0.05"));   // 3 revolutions at 300 rpm
        Assert.True(Line("G94") > Line("G1 Z") && Line("G94") < Line("M5"));
        Assert.Contains("G1 Z-20 F0.2", g);
        // per minute: F = feed per rev × rpm, no G95
        string pm = Make(t => t.FeedPerRevolution = false).GetPath().ToGCode();
        Assert.Contains("G1 Z-20 F60", pm);
        Assert.Contains("G1 X19.5 F15", pm);
        Assert.DoesNotContain("G95", pm);
        Assert.Equal(g, Toolpath.ParseGCode(g).ToGCode());
    }

    [Fact]
    public void Invalid_Settings()
    {
        Assert.Throws<InvalidOperationException>(() => Make(t => t.Pitch = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.WheelWidth = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.ZEnd = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.HelixAngle = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.Depth = 10));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.SpindleSpeed = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.Overhang = 1));
        Assert.Throws<InvalidOperationException>(() => new Knurling().GetPath());
        // a straight knurl ignores the helix angle
        Make(t => { t.Pattern = KnurlPattern.Straight; t.HelixAngle = 0; });
    }
}
