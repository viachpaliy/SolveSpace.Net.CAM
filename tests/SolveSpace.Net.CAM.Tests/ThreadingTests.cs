using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class ThreadingTests(ITestOutputHelper output)
{
    /// <summary>One threading pass of one start as the machine runs it.</summary>
    private sealed record Pass(double X, double ZFrom, double ZTo, double Lead, (double x, double z)? PullOutTo);

    private static Threading Make(Action<Threading>? set = null)
    {
        var t = new Threading { Diameter = 20, Pitch = 2.5, ZStart = 0, ZEnd = -30, SpindleSpeed = 600 };
        set?.Invoke(t);
        t.Run();
        return t;
    }

    /// <summary>The passes, checking on the way that the tool only moves along Z at the
    /// clearance diameter and only goes in to depth before the thread starts.</summary>
    private static List<Pass> Passes(Threading t, Toolpath tp)
    {
        double sx = t.External ? -1 : 1, clear = t.Diameter - sx * 2 * t.Clearance;
        double cut = (t.RightHand ? 1 : -1) * Math.Sign(t.ZEnd - t.ZStart), from = t.RightHand ? t.ZStart : t.ZEnd;
        var res = new List<Pass>();
        double x = double.NaN, z = double.NaN;
        bool rpmSet = false;
        for (int i = 0; i < tp.Commands.Count; i++)
        {
            ToolpathCommand c = tp.Commands[i];
            if (c.NormalizedName == "G97") rpmSet = true;
            if (c.NormalizedName is "G96") Assert.Fail("threading at constant surface speed");
            if (c.IsThreading)
            {
                Assert.True(rpmSet);
                double lead = (t.Code == ThreadCode.G33 ? c.K : c.F)!.Value;
                Assert.Null(c.X);   // the main move: along Z at one diameter
                double z1 = c.Z!.Value;
                (double, double)? po = null;
                if (i + 1 < tp.Commands.Count && tp.Commands[i + 1].IsThreading)
                {
                    ToolpathCommand p = tp.Commands[++i];
                    Assert.Equal(lead, (t.Code == ThreadCode.G33 ? p.K : p.F)!.Value);
                    po = (p.X!.Value, p.Z!.Value);
                }
                res.Add(new Pass(x, z, z1, lead, po));
                if (po is var (px, pz)) (x, z) = (px, pz); else z = z1;
                continue;
            }
            if (!c.IsMove) continue;
            Assert.Equal("G0", c.NormalizedName);
            double nx = c.X ?? x, nz = c.Z ?? z;
            if (c.Z is not null && !double.IsNaN(x) && Math.Abs(nz - z) > 1e-12)
                Assert.True(sx * (nx - clear) <= 1e-9 || !t.External && false || sx * (x - clear) <= 1e-9 && sx * (nx - clear) <= 1e-9,
                    $"a move along Z below the clearance diameter: {c}");
            if (c.X is not null && sx * (nx - t.Diameter) > 1e-9)
                // going in deeper than the surface: only in the air before the thread
                Assert.True(cut * (from - nz) >= -1e-9, $"in to depth on the work: {c} at Z{nz}");
            (x, z) = (nx, nz);
        }
        return res;
    }

    private static double Wrap(double a, double lead)
    {
        double r = ((a % lead) + lead) % lead;
        return r > lead / 2 ? r - lead : r;
    }

    [Theory]
    [InlineData(true, true, 1, ThreadInfeed.Flank, ThreadCode.G33, 0.0)]
    [InlineData(true, true, 1, ThreadInfeed.Radial, ThreadCode.G32, 2.0)]
    [InlineData(true, false, 1, ThreadInfeed.Flank, ThreadCode.G33, 0.0)]
    [InlineData(true, true, 3, ThreadInfeed.AlternatingFlank, ThreadCode.G33, 2.5)]
    [InlineData(false, true, 1, ThreadInfeed.Flank, ThreadCode.G33, 0.0)]
    [InlineData(false, false, 2, ThreadInfeed.AlternatingFlank, ThreadCode.G32, 1.5)]
    public void Passes_StayInTheThreadForm(bool external, bool rh, int starts, ThreadInfeed infeed, ThreadCode code, double pullOut)
    {
        Threading t = Make(x =>
        {
            x.External = external; x.RightHand = rh; x.Starts = starts; x.Infeed = infeed; x.Code = code; x.PullOut = pullOut;
            if (!external) { x.Diameter = 17.3; x.SafePosition = 5; }
        });
        Toolpath tp = t.GetPath();
        List<Pass> passes = Passes(t, tp);
        double lead = 2.5 * starts, h = t.Depth, sx = external ? -1 : 1;
        double cut = (rh ? 1 : -1) * -1, from = rh ? 0 : -30, to = rh ? -30 : 0, runIn = 3 * lead;
        int n = t.PassDepths.Count;
        Assert.Equal(n * starts, passes.Count);
        Assert.Equal(external ? 0.61343 * 2.5 : 0.54127 * 2.5, h, 9);
        for (int i = 0; i < passes.Count; i++)
        {
            Pass p = passes[i];
            int k = i / starts;
            double d = t.PassDepths[k];
            Assert.Equal(lead, p.Lead, 12);
            Assert.Equal(t.Diameter + sx * 2 * d, p.X, 9);                          // the depth
            Assert.True(cut * (from - p.ZFrom) >= runIn - 1e-9, $"run-in too short: {p.ZFrom}");
            Assert.Equal(to, p.ZTo, 12);                                            // never past the thread's end
            if (pullOut > 0)
            {
                Assert.Equal(t.Diameter, p.PullOutTo!.Value.x, 12);
                Assert.Equal(to + cut * pullOut, p.PullOutTo.Value.z, 12);
            }
            else Assert.Null(p.PullOutTo);
        }
        // the helix: the thread follows Z = start + lead × turns, so its phase is the start Z
        // modulo the lead. Every pass of a start lies inside the final form: its point no
        // further from the final pass's than (h − d)·tan(flank angle) along Z
        double tan30 = Math.Tan(Math.PI / 6);
        for (int s = 0; s < starts; s++)
        {
            Pass fin = passes[(n - 1) * starts + s];
            var signs = new List<int>();
            for (int k = 0; k < n; k++)
            {
                Pass p = passes[k * starts + s];
                double off = Wrap(p.ZFrom - fin.ZFrom, lead), d = t.PassDepths[k];
                Assert.True(Math.Abs(off) <= (h - d) * tan30 + 1e-9, $"start {s} pass {k}: {off:0.####} off, allowed {(h - d) * tan30:0.####}");
                if (infeed == ThreadInfeed.Radial) Assert.Equal(0, off, 9);
                else if (d < h - 1e-9)
                {
                    Assert.Equal((h - d) * Math.Tan(29.5 * Math.PI / 180), Math.Abs(off), 9);
                    signs.Add(Math.Sign(off));
                }
            }
            if (infeed == ThreadInfeed.Flank) Assert.All(signs, x => Assert.Equal((int)cut, x));   // always the same flank
            if (infeed == ThreadInfeed.AlternatingFlank)
                for (int k = 1; k < signs.Count; k++) Assert.Equal(-signs[k - 1], signs[k]);
            // the starts are one pitch apart (360°/starts round the helix)
            double phase = Wrap(fin.ZFrom - passes[(n - 1) * starts].ZFrom, lead);
            Assert.Equal(Wrap(-cut * s * 2.5, lead), phase, 9);
        }
        output.WriteLine($"{(external ? "ext" : "int")} {(rh ? "RH" : "LH")} x{starts} {infeed} {code}: depths {string.Join("/", t.PassDepths.Select(d => d.ToString("0.###")))}, {t.CuttingTime * 60:0.#} s");
    }

    [Fact]
    public void Depths_ConstantChipArea()
    {
        Threading t = Make();
        double h = 0.61343 * 2.5;   // 1.534: (h / 0.3)² = 26.1 → 27 passes
        IReadOnlyList<double> d = t.PassDepths;
        Assert.Equal(h, d[^1], 12);
        Assert.Equal(h, d[^2], 12);           // one spring pass
        Assert.True(d[0] <= 0.3 + 1e-12);
        for (int i = 1; i < d.Count - 1; i++)
            Assert.True(d[i] - d[i - 1] >= 0.05 - 1e-12, $"step {d[i] - d[i - 1]:0.####} below the minimum");
        // area ∝ depth²: equal steps of depth² where no step was merged
        double step = d[0] * d[0];
        Assert.Equal(step, d[1] * d[1] - d[0] * d[0], 9);
        // fewer, deeper passes with a bigger first cut; no merging when every step is large
        Threading coarse = Make(x => { x.FirstCutDepth = 0.6; x.SpringPasses = 2; });
        Assert.Equal(7 + 2, coarse.PassDepths.Count);   // (1.534/0.6)² = 6.5 → 7
        output.WriteLine(string.Join(" ", d.Select(x => x.ToString("0.###"))));
    }

    [Fact]
    public void Codes_Time_RoundTrip()
    {
        Threading t = Make(x => { x.PullOut = 2; x.SpindleOnCode = "M3"; });
        string g = t.GetPath().ToGCode();
        output.WriteLine(g[..Math.Min(g.Length, 900)]);
        string[] lines = g.Split(Environment.NewLine, StringSplitOptions.RemoveEmptyEntries);
        Assert.Contains("G97", lines);
        Assert.Contains("M3 S600", lines);
        Assert.Contains("G33 Z-30 K2.5", lines);
        Assert.Contains("G33 X20 Z-32 K2.5", lines);
        Assert.Equal(g, Toolpath.ParseGCode(g).ToGCode());
        string fan = Make(x => x.Code = ThreadCode.G32).GetPath().ToGCode();
        Assert.Contains("G32 Z-30 F2.5", fan);
        Assert.Equal(fan, Toolpath.ParseGCode(fan).ToGCode());
        Assert.True(Toolpath.ParseGCode("G33 X10 Z-5 K1.5\n").Commands.Single().IsThreading);
        // time: every pass from its start to the end and the pull-out, at lead × rpm
        List<Pass> passes = Passes(t, t.GetPath());
        double expected = passes.Sum(p => (Math.Abs(p.ZTo - p.ZFrom) + 2) / (2.5 * 600));
        Assert.Equal(expected, t.CuttingTime, 9);
        Assert.Equal(1500, t.ThreadFeed);
    }

    [Fact]
    public void Invalid_Settings()
    {
        Assert.Throws<InvalidOperationException>(() => Make(x => x.Pitch = 0));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.ZEnd = 0));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.InfeedAngle = 31));   // past the flank
        Assert.Throws<InvalidOperationException>(() => Make(x => x.SpindleSpeed = 0));
        Assert.Throws<InvalidOperationException>(() => Make(x => { x.External = false; x.SafePosition = null; }));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.MinCutDepth = 0.5));
        Assert.Throws<InvalidOperationException>(() => Make(x => x.ThreadDepth = 11));
        Assert.Throws<InvalidOperationException>(() => new Threading().GetPath());
        // radial infeed does not use the infeed angle
        Make(x => { x.Infeed = ThreadInfeed.Radial; x.InfeedAngle = 45; });
    }
}
