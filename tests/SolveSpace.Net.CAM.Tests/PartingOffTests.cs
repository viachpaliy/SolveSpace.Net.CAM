using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class PartingOffTests(ITestOutputHelper output)
{
    /// <summary>A move with the blade's part-side corner (Z) and X diameter.</summary>
    private sealed record Move(string Name, double X0, double Z0, double X1, double Z1, double? F);

    private static PartingOff Make(Action<PartingOff>? set = null)
    {
        var p = new PartingOff
        {
            StockDiameter = 30, ZFace = -40, BladeWidth = 3,
            SurfaceSpeed = 120, MaxSpindleSpeed = 2500, FeedPerRev = 0.08,
        };
        set?.Invoke(p);
        p.Run();
        return p;
    }

    private static List<Move> Run(PartingOff p, Toolpath tp)
    {
        double u = p.PartTowardPlusZ ? 1 : -1;
        double Corner(double z) => p.ReferenceOnPartSide ? z : z + u * p.BladeWidth;
        var moves = new List<Move>();
        double x = double.NaN, z = double.NaN;
        double? f = null;
        bool perRev = false;
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (c.NormalizedName == "G95") perRev = true;
            if (c.NormalizedName == "G94") perRev = false;
            if (!c.IsMove) continue;
            Assert.True(c.NormalizedName is "G0" or "G1");
            if (c.NormalizedName == "G1") Assert.True(perRev, "feed not per revolution");
            if (c.F is double ff) f = ff;
            double x1 = c.X ?? x, z1 = c.Z is double zz ? Corner(zz) : z;
            moves.Add(new Move(c.NormalizedName, x, z, x1, z1, c.NormalizedName == "G1" ? f : null));
            (x, z) = (x1, z1);
        }
        return moves;
    }

    [Theory]
    [InlineData(0.0, 0.0, null, true, true)]
    [InlineData(0.0, 0.5, null, true, true)]
    [InlineData(0.0, 1.0, 2.0, true, false)]
    [InlineData(0.0, 0.0, 1.5, false, true)]
    [InlineData(18.0, 0.0, null, true, false)]
    [InlineData(18.0, 0.8, 1.0, false, false)]
    public void Blade_PartsThrough_NeverEntersThePart(double bore, double chamfer, double? peck, bool plusZ, bool refPart)
    {
        PartingOff p = Make(t =>
        {
            t.InnerDiameter = bore; t.ChamferSize = chamfer; t.PeckDepth = peck;
            t.PartTowardPlusZ = plusZ; t.ReferenceOnPartSide = refPart; t.ZFace = plusZ ? -40 : 15;
        });
        List<Move> moves = Run(p, p.GetPath());
        double u = plusZ ? 1 : -1, face = p.ZFace, D = 30, R = 15, c = chamfer;
        // the parted part: beyond the face, inside the stock, outside the chamfer and the bore
        bool InPart(double xd, double zc) =>
            u * (zc - face) > 1e-9 && xd / 2 < R - 1e-9 && xd / 2 > bore / 2 + 1e-9
            && xd / 2 < R - c + u * (zc - face) - 1e-9;
        double deepest = double.MaxValue, lastIn = D;
        double? dropped = null;
        foreach (Move m in moves.Where(m => !double.IsNaN(m.X0) && !double.IsNaN(m.Z0)))
        {
            for (int i = 0; i <= 10; i++)
            {
                double s = i / 10.0, xd = m.X0 + s * (m.X1 - m.X0), zc = m.Z0 + s * (m.Z1 - m.Z0);
                Assert.False(InPart(xd, zc), $"in the part: {m}");
            }
            deepest = Math.Min(deepest, m.X1);
            bool inStock = Math.Min(m.X0, m.X1) < D - 1e-9;
            if (m.Name == "G0" && inStock)
                Assert.True(m.Z1 == m.Z0 && m.X1 > m.X0, $"rapid into the stock: {m}");
            if (m.Name == "G1" && inStock)
            {
                // slow below the slow-down diameter, full feed above it
                bool slowed = Math.Min(m.X0, m.X1) < p.SlowDown - 1e-9;
                Assert.Equal(slowed ? 0.04 : 0.08, m.F!.Value, 12);
                if (m.Z1 == m.Z0 && Math.Abs(m.Z1 - face) < 1e-9)
                {
                    // a peck goes at most PeckDepth into new material
                    if (peck is double q && m.X1 < lastIn)
                        Assert.True((Math.Min(lastIn, m.X0) - m.X1) / 2 <= q + 1e-9, $"peck too deep: {m}");
                    lastIn = Math.Min(lastIn, m.X1);
                }
            }
            if (m.Name == "G0" && peck is not null && inStock && m.X1 < D)
                Assert.Equal(2 * 0.2, m.X1 - m.X0, 9);   // back-off between pecks
            if (m.Name == "G0" && m.X1 > D && dropped is null && deepest <= p.End + 1e-9) dropped = m.X1;
        }
        Assert.Equal(p.End, deepest, 9);
        Assert.Equal(bore > 0 ? bore - 1 : -0.5, p.End);
        Assert.NotNull(dropped);
        // the part's face is cut with the blade's corner on the face, all the way through
        Assert.Contains(moves, m => m.Name == "G1" && Math.Abs(m.Z0 - face) < 1e-9 && Math.Abs(m.Z1 - face) < 1e-9 && m.X1 == p.End);
        if (c > 0)
        {
            // the chamfer: a 45° move ending on the face at D − 2c, after a deeper relief groove
            Move ch = moves.Single(m => m.Name == "G1" && Math.Abs(m.Z1 - m.Z0) > 1e-9);
            Assert.Equal(D - 2 * c, ch.X1, 9);
            Assert.Equal(face, ch.Z1, 9);
            Assert.Equal((ch.X0 - ch.X1) / 2, u * (ch.Z0 - ch.Z1), 9);
            Assert.True(moves.IndexOf(moves.First(m => m.Name == "G1" && Math.Abs(m.X1 - (D - 2 * (c + 0.1))) < 1e-9)) < moves.IndexOf(ch));
        }
        output.WriteLine($"bore {bore} chamfer {c} peck {peck?.ToString() ?? "-"} {(plusZ ? "+Z" : "-Z")}: {moves.Count} moves, {p.CuttingTime * 60:0.#} s");
    }

    [Fact]
    public void Codes()
    {
        string lin = Make(t => { t.PartCatcherOnCode = "M10"; t.PartCatcherOffCode = "M11"; }).GetPath().ToGCode();
        output.WriteLine(lin);
        string[] l = lin.Split(Environment.NewLine, StringSplitOptions.RemoveEmptyEntries);
        int Line(string s) => Array.FindIndex(l, x => x.StartsWith(s, StringComparison.Ordinal));
        Assert.True(Line("G96 D2500 S120") > 0 && Line("G96") < Line("M3") && Line("M3") < Line("M8") && Line("M8") < Line("G95"));
        Assert.True(Line("G95") < Line("G1"));
        // the catcher goes out as the blade reaches the slow-down diameter (7.5)
        Assert.StartsWith("G1 X7.5 ", l[Line("M10") - 1]);
        Assert.True(Line("M11") > Line("M10") && Line("M11") < Line("M9") && Line("M9") < Line("M5") && Line("M5") < Line("G97"));
        Assert.Equal("G94", l[^1]);
        string fan = Make(t => t.CssStyle = CssStyle.Fanuc).GetPath().ToGCode();
        Assert.Contains("G50 S2500" + Environment.NewLine + "G96 S120", fan);
        string fixedS = Make(t => { t.SurfaceSpeed = null; t.SpindleSpeed = 800; t.CoolantOnCode = null; t.CoolantOffCode = null; }).GetPath().ToGCode();
        Assert.Contains("G97" + Environment.NewLine + "M3 S800", fixedS);
        Assert.DoesNotContain("G96", fixedS);
        Assert.DoesNotContain("M8", fixedS);
        // round trip, with the D word
        foreach (string g in new[] { lin, fan, fixedS })
            Assert.Equal(g, Toolpath.ParseGCode(g).ToGCode());
        ToolpathCommand css = Toolpath.ParseGCode("G96 D3000 S150\n").Commands.Single();
        Assert.Equal(("G96", 3000.0, 150.0), (css.Name, css.D!.Value, css.S!.Value));
        Assert.Equal(1500, Toolpath.ParseGCode("G50 S1500\n").Commands.Single().S);
        // still: S with the M code when there is one
        Assert.Contains(Toolpath.ParseGCode("G97 M3 S700\n").Commands, x => x.Name == "M3" && x.S == 700);
    }

    [Fact]
    public void Comments_UseInvariantNumbers()
    {
        var saved = System.Globalization.CultureInfo.CurrentCulture;
        try
        {
            System.Globalization.CultureInfo.CurrentCulture = new System.Globalization.CultureInfo("uk-UA");
            string g = Make(t => { t.ChamferSize = 0.5; t.InnerDiameter = 12.5; }).GetPath().ToGCode();
            Assert.Contains("bore 12.5", g);
            Assert.Contains("chamfer 0.5", g);
            var k = new Knurling
            {
                Pitch = 1, HelixAngle = 22.5, BlankDiameter = 20, ZStart = 0, ZEnd = -20, WheelWidth = 10, SpindleSpeed = 300,
            };
            k.Run();
            Assert.Contains("at 22.5 deg", k.GetPath().ToGCode());
            var f = new Facing { StockDiameter = 30, InnerDiameter = 12.5, StockZ = 2, FinalZ = 0, SpindleSpeed = 500 };
            f.Run();
            Assert.Contains("bore 12.5", f.GetPath().ToGCode());
        }
        finally { System.Globalization.CultureInfo.CurrentCulture = saved; }
    }

    [Fact]
    public void Time_And_Speed()
    {
        // fixed speed: radial distances over feed × rpm
        PartingOff p = Make(t => { t.SurfaceSpeed = null; t.SpindleSpeed = 1000; });
        p.GetPath();
        double expected = 1 / (0.08 * 1000) + (15 - 3.75) / (0.08 * 1000) + (3.75 + 0.25) / (0.04 * 1000);
        Assert.Equal(expected, p.CuttingTime, 9);
        // constant surface speed: slower at the rim, at the limit near the centre
        PartingOff css = Make();
        Assert.Equal(120 * 1000 / (Math.PI * 30), css.RpmAt(30), 9);
        Assert.Equal(2500, css.RpmAt(5));
        css.GetPath();
        Assert.True(css.CuttingTime > expected * 1000 / 2500 && css.CuttingTime < expected * 1000 / css.RpmAt(32));
        output.WriteLine($"fixed 1000 rpm {expected * 60:0.#} s, CSS 120 m/min max 2500 {css.CuttingTime * 60:0.#} s");
    }

    [Fact]
    public void Reference_Corner()
    {
        // the program Z is the chuck-side corner: the blade's width away from the face
        Assert.Equal(-43, Make(t => t.ReferenceOnPartSide = false).ProgramZ(-40));
        Assert.Equal(13, Make(t => { t.ReferenceOnPartSide = false; t.PartTowardPlusZ = false; t.ZFace = 10; }).ProgramZ(10));
        Assert.Contains("G0 Z-43", Make(t => t.ReferenceOnPartSide = false).GetPath().ToGCode());
    }

    [Fact]
    public void Invalid_Settings()
    {
        Assert.Throws<InvalidOperationException>(() => Make(t => t.StockDiameter = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.InnerDiameter = 30));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.BladeWidth = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.EndDiameter = 1));            // solid bar not parted
        Assert.Throws<InvalidOperationException>(() => Make(t => { t.InnerDiameter = 10; t.EndDiameter = 10; }));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.ChamferSize = 2.9));          // wider than the blade
        Assert.Throws<InvalidOperationException>(() => Make(t => { t.SurfaceSpeed = null; t.SpindleSpeed = 0; }));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.PeckDepth = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.SlowDownFactor = 0));
        Assert.Throws<InvalidOperationException>(() => new PartingOff().GetPath());
    }
}
