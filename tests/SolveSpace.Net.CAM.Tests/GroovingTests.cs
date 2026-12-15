using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class GroovingTests(ITestOutputHelper output)
{
    /// <summary>A move in groove coordinates: the blade's low corner across (a) and its depth into the material (t).</summary>
    private sealed record Move(string Name, double A0, double T0, double A1, double T1, double? F);

    private static Grooving Make(GrooveKind kind, Action<Grooving>? set = null)
    {
        var g = new Grooving { Kind = kind, BladeWidth = 3, SpindleSpeed = 800 };
        switch (kind)
        {
            case GrooveKind.External: g.WallLow = -20; g.WallHigh = -12; g.Top = 30; g.Bottom = 24; break;
            case GrooveKind.Internal: g.WallLow = -15; g.WallHigh = -8; g.Top = 20; g.Bottom = 26; g.SafePosition = 5; break;
            case GrooveKind.Face: g.WallLow = 20; g.WallHigh = 32; g.Top = 0; g.Bottom = -4; break;
        }
        set?.Invoke(g);
        g.Run();
        return g;
    }

    /// <summary>The program's moves in groove coordinates, worked out here from X and Z.</summary>
    private static List<Move> Moves(Grooving g, Toolpath tp)
    {
        double hi = g.Reference == GrooveReference.HighCorner ? g.BladeWidth : 0;
        (double a, double t) Local(double x, double z) => g.Kind switch
        {
            GrooveKind.External => (z - hi, (g.Top - x) / 2),
            GrooveKind.Internal => (z - hi, (x - g.Top) / 2),
            _ => (x / 2 - hi, (z - g.Top) * Math.Sign(g.Bottom - g.Top)),
        };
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
            if (c.NormalizedName == "G1") Assert.True(perRev);
            if (c.F is double ff) f = ff;
            double x1 = c.X ?? x, z1 = c.Z ?? z;
            if (!double.IsNaN(x) && !double.IsNaN(z))
            {
                var (a0, t0) = Local(x, z);
                var (a1, t1) = Local(x1, z1);
                moves.Add(new Move(c.NormalizedName, a0, t0, a1, t1, c.NormalizedName == "G1" ? f : null));
            }
            (x, z) = (x1, z1);
        }
        return moves;
    }

    public static TheoryData<GrooveKind, double, double, double?, bool, double> Cases => new()
    {
        { GrooveKind.External, 0, 0, null, false, 0 },
        { GrooveKind.External, 0.1, 0.5, 1.0, false, 0 },
        { GrooveKind.External, 0.2, 0, null, true, 0 },
        { GrooveKind.External, 0, 0, null, false, 3 },        // as wide as the blade
        { GrooveKind.Internal, 0.1, 0.4, null, false, 0 },
        { GrooveKind.Internal, 0, 0, 0.7, true, 0 },
        { GrooveKind.Face, 0.1, 0.5, 1.5, false, 0 },
        { GrooveKind.Face, 0, 0, null, true, 0 },
        { GrooveKind.Face, 0.15, 0.3, null, false, 3.3 },
    };

    [Theory]
    [MemberData(nameof(Cases))]
    public void Groove_IsCleared_NothingElseIsCut(GrooveKind kind, double allowance, double chamfer, double? peck, bool highRef, double width)
    {
        Grooving g = Make(kind, t =>
        {
            t.FinishAllowance = allowance; t.ChamferSize = chamfer; t.PeckDepth = peck; t.FinishFeedPerRev = 0.05;
            t.Reference = highRef ? GrooveReference.HighCorner : GrooveReference.LowCorner;
            if (width > 0) t.WallHigh = kind == GrooveKind.Face ? t.WallLow + 2 * width : t.WallLow + width;
        });
        List<Move> moves = Moves(g, g.GetPath());
        double W = 3, H = g.Depth, c = chamfer;
        double A0 = kind == GrooveKind.Face ? g.WallLow / 2 : g.WallLow, A1 = A0 + g.Width;
        var samples = new List<(double a, double t)>();
        double lastDepth = 0;
        foreach (Move m in moves)
        {
            int n = Math.Max(1, (int)Math.Ceiling(Math.Max(Math.Abs(m.A1 - m.A0), Math.Abs(m.T1 - m.T0)) / 0.005));
            for (int i = 0; i <= n; i++)
            {
                double s = (double)i / n, a = m.A0 + s * (m.A1 - m.A0), t = m.T0 + s * (m.T1 - m.T0);
                if (t > 1e-9)
                {
                    // in the material: within the finished groove (wider by the chamfer near the top)
                    double widen = Math.Max(0, c - t);
                    Assert.True(a >= A0 - widen - 1e-9 && a + W <= A1 + widen + 1e-9 && t <= H + 1e-9,
                        $"outside the groove: a {a:0.####} t {t:0.####} in {m}");
                }
                if (m.Name == "G1") samples.Add((a, t));
            }
            if (m.Name == "G0" && Math.Max(m.T0, m.T1) > 1e-9)
                // rapids in the material only back out
                Assert.True(m.A1 == m.A0 && m.T1 < m.T0, $"rapid into the material: {m}");
            if (m.Name == "G1" && m.F == 0.08 && Math.Max(m.T0, m.T1) > 1e-9)
            {
                // roughing leaves the allowance on the walls and the bottom
                Assert.True(m.A0 >= A0 + allowance - 1e-9 && m.A0 + W <= A1 - allowance + 1e-9 && m.T1 <= H - allowance + 1e-9, $"rough into the allowance: {m}");
                if (peck is double q && m.T1 > m.T0)
                    Assert.True(m.T1 - Math.Max(m.T0, lastDepth) <= q + 1e-9 || m.T1 - lastDepth <= q + 1e-9, $"peck too deep: {m}");
            }
            if (m.Name == "G1" && m.T1 > m.T0 && m.A0 == m.A1) lastDepth = m.T1 > lastDepth ? m.T1 : lastDepth;
            if (m.Name == "G0" && m.T1 < 0) lastDepth = 0;
        }
        // everything inside the finished groove (shrunk a little for the sampling) is under the blade
        int missed = 0;
        for (double pa = A0 - c + 0.02; pa <= A1 + c - 0.02; pa += 0.05)
            for (double pt = 0.02; pt <= H - 0.02; pt += 0.05)
            {
                double widen = Math.Max(0, c - pt);
                if (pa < A0 - widen + 0.02 || pa > A1 + widen - 0.02) continue;
                if (!samples.Any(s => s.a <= pa + 1e-9 && pa <= s.a + W + 1e-9 && s.t >= pt - 1e-9)) missed++;
            }
        Assert.Equal(0, missed);
        Assert.All(g.PlungePositions.Zip(g.PlungePositions.Skip(1)), p => Assert.True(p.Second - p.First <= 2.4 + 1e-9));
        output.WriteLine($"{kind} w{g.Width:0.##} allow {allowance} chamfer {c} peck {peck?.ToString() ?? "-"} {(highRef ? "high" : "low")}: " +
                         $"{g.PlungePositions.Count} plunges, {moves.Count} moves, {g.CuttingTime * 60:0.#} s");
    }

    [Fact]
    public void Finish_FromEachWall_ToTheMiddle()
    {
        Grooving g = Make(GrooveKind.External, t => { t.FinishAllowance = 0.1; t.FinishFeedPerRev = 0.05; });
        List<Move> fin = Moves(g, g.GetPath()).Where(m => m.F == 0.05).ToList();
        // low wall down, bottom to the middle; high wall down, bottom to the middle
        double mid = (-20 - 12 - 3) / 2.0;
        Assert.Equal(6, fin.Count);
        Assert.Equal((-20.0, 0.0, -20.0, 3.0), (fin[1].A0, fin[1].T0, fin[1].A1, fin[1].T1));
        Assert.Equal((-20.0, 3.0, mid, 3.0), (fin[2].A0, fin[2].T0, fin[2].A1, fin[2].T1));
        Assert.Equal((-15.0, 0.0, -15.0, 3.0), (fin[4].A0, fin[4].T0, fin[4].A1, fin[4].T1));
        Assert.Equal((-15.0, 3.0, mid, 3.0), (fin[5].A0, fin[5].T0, fin[5].A1, fin[5].T1));
    }

    [Fact]
    public void Approach_And_Exit()
    {
        // internal: in and out along Z at the clearance diameter inside the bore
        Toolpath ip = Make(GrooveKind.Internal).GetPath();
        var im = ip.Commands.Where(c => c.IsMove).ToList();
        Assert.Equal(5, im[0].Z);
        Assert.Equal(18, im[1].X);                  // bore 20 − 2 × clearance
        Assert.Equal(-15, im[2].Z);
        Assert.Equal(5, im[^1].Z);
        Assert.Null(im[^1].X);
        // external: X safe first and last; face: Z safe first and last
        var em = Make(GrooveKind.External).GetPath().Commands.Where(c => c.IsMove).ToList();
        Assert.Equal((42.0, (double?)null), (em[0].X!.Value, em[0].Z));
        Assert.Equal(42, em[^1].X);
        var fm = Make(GrooveKind.Face).GetPath().Commands.Where(c => c.IsMove).ToList();
        Assert.Equal(11, fm[0].Z);                  // clearance 1 + 10 in front of the face
        Assert.Equal(20, fm[1].X);
        Assert.Equal(1, fm[2].Z);
        Assert.Equal(11, fm[^1].Z);
    }

    [Fact]
    public void Time_Codes_RoundTrip()
    {
        // a groove as wide as the blade: one plunge from the clearance to the bottom
        Grooving g = Make(GrooveKind.External, t => t.WallHigh = -17);
        g.GetPath();
        Assert.Equal((1 + 3) / (0.08 * 800), g.CuttingTime, 9);
        Grooving css = Make(GrooveKind.External, t => { t.SurfaceSpeed = 150; t.MaxSpindleSpeed = 2500; t.CssStyle = CssStyle.Fanuc; t.ChamferSize = 0.5; });
        string text = css.GetPath().ToGCode();
        output.WriteLine(text);
        Assert.Contains("G50 S2500" + Environment.NewLine + "G96 S150", text);
        Assert.Contains("G97" + Environment.NewLine + "G94", text);
        Assert.Equal(text, Toolpath.ParseGCode(text).ToGCode());
        // the high corner is programmed: Z is the blade's width higher
        Assert.Contains("G0 Z-17", Make(GrooveKind.External, t => t.Reference = GrooveReference.HighCorner).GetPath().ToGCode());
    }

    [Fact]
    public void Invalid_Settings()
    {
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.External, t => t.WallHigh = -18));     // narrower than the blade
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.External, t => t.Bottom = 32));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.Internal, t => t.Bottom = 18));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.Internal, t => t.SafePosition = null));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.External, t => { t.WallHigh = -17; t.FinishAllowance = 0.1; }));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.External, t => { t.FinishPass = false; t.ChamferSize = 0.5; }));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.External, t => t.ChamferSize = 3));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.External, t => t.Stepover = 4));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.Face, t => t.Bottom = 0));
        Assert.Throws<InvalidOperationException>(() => Make(GrooveKind.External, t => t.SpindleSpeed = 0));
        Assert.Throws<InvalidOperationException>(() => new Grooving().GetPath());
    }
}
