using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class LatheDrillingTests(ITestOutputHelper output)
{
    private sealed record Move(string Name, double Z0, double Z1, double? F);

    private static LatheDrilling Make(Action<LatheDrilling>? set = null)
    {
        var d = new LatheDrilling { DrillDiameter = 8, ZStart = 0, ZBottom = -25, SpindleSpeed = 1000 };
        set?.Invoke(d);
        d.Run();
        return d;
    }

    /// <summary>The Z moves at X0 (checking the drill is on the axis whenever it is below the R plane).</summary>
    private static List<Move> Moves(LatheDrilling d, Toolpath tp, out double dwell)
    {
        var res = new List<Move>();
        double x = double.NaN, z = double.NaN;
        double? f = null;
        dwell = 0;
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (c.NormalizedName == "G4") { dwell += c.P!.Value; Assert.Equal(d.TipZ, z, 12); }
            if (!c.IsMove) continue;
            if (c.F is double ff) f = ff;
            Assert.Null(c.Y);
            double x1 = c.X ?? x, z1 = c.Z ?? z;
            if (!double.IsNaN(z) && Math.Min(z, z1) < d.RPlane - 1e-9)
            {
                Assert.Equal(0, x1);
                Assert.Equal(x, x1);
            }
            if (!double.IsNaN(z)) res.Add(new Move(c.NormalizedName, z, z1, c.NormalizedName == "G1" ? f : null));
            (x, z) = (x1, z1);
        }
        return res;
    }

    [Theory]
    [InlineData(LathePeck.None, false, 0.0, 1.0, 0)]
    [InlineData(LathePeck.ChipBreak, false, 0.5, 1.0, 0)]
    [InlineData(LathePeck.ChipBreak, true, 0.0, 0.8, 3)]
    [InlineData(LathePeck.FullRetract, false, 0.0, 0.7, 0)]
    [InlineData(LathePeck.FullRetract, true, 0.0, 1.0, 0)]
    public void Drills_ToDepth_PecksAsSet_NoRapidIntoMaterial(LathePeck peck, bool through, double dwell, double reduction, int fullEvery)
    {
        LatheDrilling d = Make(x =>
        {
            x.Peck = peck; x.Through = through; x.Dwell = dwell; x.PeckReduction = reduction; x.FullRetractEvery = fullEvery;
            x.PeckDepth = 6;
        });
        List<Move> moves = Moves(d, d.GetPath(), out double dwelt);
        double point = 4 / Math.Tan(59 * Math.PI / 180);
        double tip = through ? -25 - point - 1 : -25 - point;
        Assert.Equal(tip, d.TipZ, 12);
        double deepest = 0;              // the bottom of the hole so far (the face before the first peck)
        int pecks = 0, fulls = 0, breaks = 0;
        double lastPeck = double.MaxValue;
        foreach (Move m in moves)
        {
            if (m.Name == "G1")
            {
                Assert.True(m.Z1 < m.Z0, $"feeds only go down: {m}");
                if (m.Z1 < deepest - 1e-9)
                {
                    // new material: from the bottom so far to the end of this move
                    double from = Math.Min(deepest, m.Z0);
                    bool continues = Math.Abs(m.Z0 - deepest) < 1e-9 && moves.IndexOf(m) > 0 && moves[moves.IndexOf(m) - 1].Name == "G1" && moves[moves.IndexOf(m) - 1].Z1 == m.Z0;
                    if (!continues) { pecks++; lastPeck = 0; }
                    lastPeck += from - m.Z1;
                    if (peck != LathePeck.None)
                    {
                        double planned = Math.Max(6 * Math.Pow(reduction, pecks - 1), 1.5);
                        Assert.True(lastPeck <= planned + planned / 5 + 1e-9, $"peck {pecks}: {lastPeck:0.###} deep, planned {planned:0.###}");
                    }
                    deepest = m.Z1;
                }
                // slower once the tip reaches the far face of a through hole
                bool slow = through && m.Z0 <= -25 + 1e-9;
                Assert.Equal(slow ? 0.05 : 0.1, m.F!.Value, 12);
                if (through && m.Z0 > -25 + 1e-9) Assert.True(m.Z1 >= -25 - 1e-9, $"full feed through the far face: {m}");
            }
            else if (m.Z1 < m.Z0)
            {
                // a rapid down: never into uncut material, and back short of the bottom
                Assert.True(m.Z1 >= deepest + 0.2 - 1e-9 || m.Z1 >= d.RPlane - 1e-9, $"rapid into the material: {m}");
            }
            else if (m.Z1 > m.Z0 && m.Z0 < 0)
            {
                if (m.Z1 >= d.RPlane - 1e-9) fulls++;
                else { breaks++; Assert.Equal(0.2, m.Z1 - m.Z0, 12); }
            }
        }
        Assert.Equal(tip, deepest, 12);
        Assert.Equal(d.PeckDepths.Count, pecks);
        Assert.Equal(through ? 0 : dwell, dwelt, 12);
        // retracts: chip breaks between pecks, a full retract every so often (and at the end)
        int between = pecks - 1;
        int expectedFull = peck switch
        {
            LathePeck.FullRetract => between,
            LathePeck.ChipBreak when fullEvery > 0 => between / fullEvery,
            _ => 0,
        };
        Assert.Equal(expectedFull + 1, fulls);
        Assert.Equal(peck == LathePeck.ChipBreak ? between - expectedFull : 0, breaks);
        output.WriteLine($"{peck}{(through ? " through" : "")} x{reduction} every {fullEvery}: pecks to {string.Join("/", d.PeckDepths.Select(z => z.ToString("0.##")))}, {d.CuttingTime * 60:0.#} s");
    }

    [Fact]
    public void Point_Speed_Codes_Time()
    {
        Assert.Equal(4 / Math.Tan(59 * Math.PI / 180), Make().PointLength, 12);   // 0.3004 D at 118°
        Assert.Equal(0, Make(x => x.PointAngle = 180).PointLength);
        Assert.Equal(-25, Make(x => x.BottomIsFullDiameter = false).TipZ);
        // 25 m/min at D8: 995 rpm
        LatheDrilling d = Make(x => { x.SurfaceSpeed = 25; x.SpindleSpeed = 0; x.Dwell = 0.5; });
        Assert.Equal(25000 / (Math.PI * 8), d.Rpm, 9);
        string g = d.GetPath().ToGCode();
        output.WriteLine(g);
        string[] l = g.Split(Environment.NewLine, StringSplitOptions.RemoveEmptyEntries);
        int Line(string s) => Array.FindIndex(l, x => x == s || x.StartsWith(s + " ", StringComparison.Ordinal));
        Assert.True(Line("G97") < Line("M3 S995") && Line("M3 S995") < Line("G95") && Line("G95") < Line("G0 X0"));
        Assert.True(Line("G0 X0") < Line("G0 Z2"));
        Assert.Contains("G4 P0.5", l);
        Assert.Equal("G94", l[^1]);
        Assert.Equal(g, Toolpath.ParseGCode(g).ToGCode());
        // time: from the R plane to the tip at feed × rpm, plus the dwell
        Assert.Equal((2 + 25 + d.PointLength) / (0.1 * 995) + 0.5 / 60, d.CuttingTime, 9);
    }

    [Fact]
    public void Pecks_GetSmaller_ButNotTooSmall()
    {
        LatheDrilling d = Make(x => { x.Peck = LathePeck.ChipBreak; x.PeckDepth = 8; x.PeckReduction = 0.5; x.MinPeckDepth = 1.5; });
        var depths = new[] { 0.0 }.Concat(d.PeckDepths).ToList();
        var steps = depths.Zip(depths.Skip(1), (a, b) => a - b).ToList();
        Assert.Equal([8.0, 4.0, 2.0, 1.5], steps.Take(4).Select(s => Math.Round(s, 9)));
        Assert.All(steps.Take(steps.Count - 1), s => Assert.True(s >= 1.5 - 1e-9));
        Assert.True(steps[^1] >= 1.5 / 5);
        Assert.Equal(d.TipZ, d.PeckDepths[^1], 12);
    }

    [Fact]
    public void Invalid_Settings()
    {
        Assert.Throws<InvalidOperationException>(() => Make(x => x.DrillDiameter = 0));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.ZBottom = 1));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.SpindleSpeed = 0));
        Assert.Throws<InvalidOperationException>(() => Make(x => { x.Peck = LathePeck.ChipBreak; x.PeckDepth = 1; x.MinPeckDepth = 0.1; }));   // back-off >= peck
        Assert.Throws<InvalidOperationException>(() => Make(x => x.PeckReduction = 1.5));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.SafeZ = 0));
        Assert.Throws<InvalidOperationException>(() => new LatheDrilling().GetPath());
    }
}
