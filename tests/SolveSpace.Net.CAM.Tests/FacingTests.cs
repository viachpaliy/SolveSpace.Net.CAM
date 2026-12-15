using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class FacingTests(ITestOutputHelper output)
{
    /// <summary>A move of the nose centre: radius r and z, start and end.</summary>
    private sealed record Move(string Name, double R0, double Z0, double R1, double Z1, double? F);

    private static Facing Make(Action<Facing>? set = null)
    {
        var f = new Facing { StockDiameter = 30, StockZ = 2.6, FinalZ = 0, NoseRadius = 0.8, SpindleSpeed = 1000 };
        set?.Invoke(f);
        f.Run();
        return f;
    }

    private static List<Move> Moves(Facing f, Toolpath tp)
    {
        double R = f.ProgramNoseCentre ? 0 : f.NoseRadius;
        var res = new List<Move>();
        double x = double.NaN, z = double.NaN;
        double? feed = null;
        bool perRev = false;
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (c.NormalizedName == "G95") perRev = true;
            if (c.NormalizedName == "G94") perRev = false;
            if (!c.IsMove) continue;
            Assert.True(c.NormalizedName is "G0" or "G1");
            if (c.NormalizedName == "G1") Assert.True(perRev);
            if (c.F is double ff) feed = ff;
            double x1 = c.X ?? x, z1 = c.Z ?? z;
            if (!double.IsNaN(x) && !double.IsNaN(z))
                // the tip is R below and R inside the nose centre
                res.Add(new Move(c.NormalizedName, x / 2 + R, z + R, x1 / 2 + R, z1 + R, c.NormalizedName == "G1" ? feed : null));
            (x, z) = (x1, z1);
        }
        return res;
    }

    [Theory]
    [InlineData(0.0, 0.2, false)]
    [InlineData(0.0, 0.0, false)]
    [InlineData(0.0, 0.2, true)]
    [InlineData(12.0, 0.2, false)]
    [InlineData(12.0, 0.0, true)]
    public void Faces_Down_NoGouge_NothingLeft(double bore, double allowance, bool centre)
    {
        Facing f = Make(x => { x.InnerDiameter = bore; x.FinishAllowance = allowance; x.ProgramNoseCentre = centre; });
        List<Move> moves = Moves(f, f.GetPath());
        double R = 0.8, stockR = 15, inner = bore / 2;
        var cuts = moves.Where(m => m.Name == "G1").ToList();
        Assert.Equal(f.Levels.Count, cuts.Count);
        double lowestCut = double.PositiveInfinity;
        foreach (Move m in moves)
        {
            // never below the finished face (nose centre R above it), roughing never into the allowance
            Assert.True(Math.Min(m.Z0, m.Z1) >= R - 1e-9, $"below the face: {m}");
            if (m.Name == "G1")
            {
                bool fin = m.F == f.FinishFeedPerRev && allowance > 0;
                if (!fin) Assert.True(m.Z0 >= allowance + R - 1e-9);
                // across the whole face: from clear outside the bar to the axis or past the bore
                Assert.Equal(m.Z0, m.Z1);
                Assert.True(m.R0 - R >= stockR - 1e-9, "starts on the bar");
                Assert.True(m.R1 <= (bore > 0 ? inner - R : 0) + 1e-9, $"stops short at r {m.R1}");
                Assert.True(m.R1 >= -1e-9, "past the centre");
                lowestCut = Math.Min(lowestCut, m.Z0 - R);
            }
            else
            {
                // rapids: along X only above what has been cut, along Z (down) only outside the bar
                if (Math.Abs(m.R1 - m.R0) > 1e-12)
                    Assert.True(Math.Min(m.R0, m.R1) - R >= stockR - 1e-9 || m.Z0 - R > lowestCut + 1e-9 && m.Z0 - R <= 2.6 + 1e-9 && m.Z1 == m.Z0 || m.Z0 - R > 2.6,
                        $"rapid across the stock: {m}");
                if (m.Z1 < m.Z0 - 1e-12) Assert.True(m.R0 - R >= stockR - 1e-9, $"rapid down onto the stock: {m}");
            }
        }
        // the face is at FinalZ, and the steps are equal and no deeper than the depth of cut
        Assert.Equal(0, lowestCut, 12);
        var levels = new[] { 2.6 }.Concat(f.Levels).ToList();
        var steps = levels.Zip(levels.Skip(1), (a, b) => a - b).ToList();
        int rough = allowance > 0 ? steps.Count - 1 : steps.Count;
        Assert.All(steps.Take(rough), s => Assert.True(s <= 1.0 + 1e-12));
        Assert.All(steps.Take(rough), s => Assert.Equal(steps[0], s, 9));
        if (allowance > 0) Assert.Equal(allowance, steps[^1], 12);
        output.WriteLine($"bore {bore} allowance {allowance}{(centre ? " centre" : "")}: levels {string.Join("/", f.Levels.Select(l => l.ToString("0.###")))}, {f.CuttingTime * 60:0.#} s");
    }

    [Fact]
    public void Program()
    {
        Facing f = Make(x => { x.SurfaceSpeed = 180; x.MaxSpindleSpeed = 3000; });
        string g = f.GetPath().ToGCode();
        output.WriteLine(g);
        string[] l = g.Split(Environment.NewLine, StringSplitOptions.RemoveEmptyEntries);
        Assert.Contains("G96 D3000 S180", l);
        // tip programmed: 2.4 to rough in three equal passes (Z1.8, 1.0, 0.2), the finish at Z0,
        // each across to X−1.6 (the nose centre on the axis)
        Assert.Equal([1.8, 1.0, 0.2, 0.0], f.Levels.Select(z => Math.Round(z, 9)));
        Assert.Contains("G0 Z0", l);
        Assert.Contains("G1 X-1.6 F0.12", l);
        Assert.Contains("G1 X-1.6 F0.25", l);
        Assert.Equal(g, Toolpath.ParseGCode(g).ToGCode());
        // fixed speed: time = radial travel / (feed × rpm) per pass
        Facing fx = Make();
        fx.GetPath();
        double travel = 15 + 1 + 0.8;   // nose centre from r 16.8 to the axis
        Assert.Equal(3 * travel / (0.25 * 1000) + travel / (0.12 * 1000), fx.CuttingTime, 9);
        // constant surface speed: faster than the limit allows only near the centre
        Assert.True(f.CuttingTime < fx.CuttingTime);
    }

    [Fact]
    public void Invalid_Settings()
    {
        Assert.Throws<InvalidOperationException>(() => Make(x => x.StockZ = 0));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.InnerDiameter = 30));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.FinishAllowance = 3));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.RetractDistance = 2));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.SpindleSpeed = 0));
        Assert.Throws<InvalidOperationException>(() => new Facing().GetPath());
    }
}
