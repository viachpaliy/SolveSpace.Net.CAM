using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

public class ThreadWhirlingTests(ITestOutputHelper output)
{
    /// <summary>One move as a machine runs it: start and end X (diameter), Z, C, and its time in minutes.</summary>
    private sealed record Move(string Name, double X0, double Z0, double C0, double X1, double Z1, double C1, double? Minutes);

    private static ThreadWhirling Make(Action<ThreadWhirling>? set = null)
    {
        var tw = new ThreadWhirling
        {
            MajorDiameter = 6, Pitch = 1, ZStart = 0, ZEnd = -20,
            Inserts = 6, CutterCircleDiameter = 12, WhirlerSpeed = 3000, ChipLoad = 0.02,
        };
        set?.Invoke(tw);
        tw.Run();
        return tw;
    }

    /// <summary>Runs the program: tracks X, Z, C and the feed mode, and gives each feed move
    /// its time (linear distance with X as a radius over F per minute, or 1/F in G93).</summary>
    private static List<Move> Run(Toolpath tp, double startX)
    {
        var moves = new List<Move>();
        double x = startX, z = double.NaN, c = 0;
        bool inv = false;
        double? f = null;
        foreach (ToolpathCommand cmd in tp.Commands)
        {
            string n = cmd.NormalizedName;
            if (n == "G93") inv = true;
            if (n == "G94") inv = false;
            if (!cmd.IsMove) continue;
            Assert.True(n is "G0" or "G1", $"unexpected {cmd}");
            Assert.Null(cmd.Y);
            if (cmd.F is double ff) f = ff;
            double x1 = cmd.X ?? x, z1 = cmd.Z ?? z, c1 = cmd.C ?? c;
            double? t = null;
            if (n == "G1")
            {
                Assert.NotNull(f);
                if (inv) { Assert.NotNull(cmd.F); t = 1 / f!.Value; }
                else
                {
                    double dz = double.IsNaN(z) ? 0 : z1 - z;
                    t = Math.Sqrt(dz * dz + Math.Pow((x1 - x) / 2, 2)) / f!.Value;
                }
            }
            moves.Add(new Move(n, x, z, c, x1, z1, c1, t));
            (x, z, c) = (x1, z1, c1);
        }
        return moves;
    }

    private static double Mod360(double a) => ((a % 360) + 360) % 360;

    private static double AngleDiff(double a, double b)
    {
        double d = Mod360(a - b);
        return Math.Min(d, 360 - d);
    }

    [Theory]
    [InlineData(true, false, 1, WhirlFeedMode.UnitsPerMinute)]
    [InlineData(false, false, 1, WhirlFeedMode.UnitsPerMinute)]
    [InlineData(true, true, 1, WhirlFeedMode.InverseTime)]
    [InlineData(true, false, 2, WhirlFeedMode.InverseTime)]
    [InlineData(false, true, 3, WhirlFeedMode.UnitsPerMinute)]
    [InlineData(true, false, 3, WhirlFeedMode.InverseTime)]
    public void Cut_FollowsTheHelix_AtTheWorkpieceSpeed(bool rh, bool reverseC, int starts, WhirlFeedMode mode)
    {
        ThreadWhirling tw = Make(t => { t.RightHand = rh; t.ReverseC = reverseC; t.Starts = starts; t.Passes = 2; t.FeedMode = mode; });
        List<Move> moves = Run(tw.GetPath(), tw.SafeDiameter ?? tw.ClearanceDiameter + 10);
        double lead = starts * 1.0;
        // seen from the workpiece: a right-hand thread advances toward the chuck (−Z) while
        // C turns positive (counter-clockwise from +Z); ReverseC flips the machine's C
        double sign = (rh ? -1 : 1) * (reverseC ? -1 : 1);
        double minor = 6 - 1.226869;
        int cuts = 0;
        var phases = new List<double>();
        foreach (Move m in moves)
        {
            bool cutting = m.Name == "G1" && Math.Min(m.X0, m.X1) < 6 + 1e-9;
            // anything that moves Z or C while the tool is below the clearance diameter is on the helix
            if (m.Name == "G1" && (Math.Abs(m.Z1 - m.Z0) > 1e-12 || Math.Abs(m.C1 - m.C0) > 1e-12))
            {
                Assert.Equal(sign * 360 / lead * (m.Z1 - m.Z0), m.C1 - m.C0, 6);
                // time = turns / workpiece rpm
                Assert.Equal(Math.Abs(m.C1 - m.C0) / 360 / tw.CSpeed, m.Minutes!.Value, 6);
            }
            if (m.Name == "G1" && Math.Abs(m.X1 - m.X0) > 1e-12 && m.Z1 == m.Z0)
                // straight infeed happens only at the run-in point, in the air before the thread
                Assert.Equal(1.0, m.Z0, 9);
            if (cutting && m.Z0 > 0 && m.Z1 < 0)
            {
                cuts++;
                Assert.True(m.X0 >= minor - 1e-9 && m.X0 < 6);
                Assert.Equal(-20, m.Z1, 9);
                // C where the move crosses Z = ZStart: the start's phase
                double cAt0 = m.C0 + (m.C1 - m.C0) * (0 - m.Z0) / (m.Z1 - m.Z0);
                phases.Add(Mod360(cAt0));
            }
            if (m.Name == "G0")
                Assert.True(m.X0 >= tw.ClearanceDiameter - 1e-9 && m.X1 >= tw.ClearanceDiameter - 1e-9, "rapid below the clearance diameter");
        }
        Assert.Equal(starts * 2, cuts);
        // start s at 360·s/starts (on the machine's C), each pass of a start on the same helix
        for (int s = 0; s < starts; s++)
        {
            double expected = (reverseC ? -1 : 1) * 360.0 * s / starts;
            Assert.True(AngleDiff(phases[2 * s], expected) < 1e-6, $"start {s}: {phases[2 * s]} vs {expected}");
            Assert.True(AngleDiff(phases[2 * s + 1], expected) < 1e-6);
        }
        output.WriteLine($"{(rh ? "RH" : "LH")} {(reverseC ? "rev " : "")}x{starts} {mode}: phases {string.Join(", ", phases.Select(p => p.ToString("0.###")))}");
    }

    [Fact]
    public void Speeds_And_HelixAngle()
    {
        ThreadWhirling tw = Make();
        // n_w = fz·z·n / (π·d)
        Assert.Equal(0.02 * 6 * 3000 / (Math.PI * 6), tw.CSpeed, 9);
        Assert.Equal(tw.CSpeed * 1, tw.ZFeed, 9);
        Assert.Equal(Math.PI * 12 * 3000, tw.CuttingSpeed!.Value, 6);
        double d2 = 6 - 0.649519;
        Assert.Equal(Math.Atan(1 / (Math.PI * d2)) * 180 / Math.PI, tw.HelixAngle, 9);
        Assert.Equal(3.405, tw.HelixAngle, 3);
        // a two-start thread has twice the lead: twice the helix angle (nearly) and Z feed
        ThreadWhirling two = Make(t => { t.Starts = 2; t.WorkpieceSpeed = 10; });
        Assert.Equal(2, two.Lead);
        Assert.Equal(20, two.ZFeed, 9);
        Assert.True(two.HelixAngle > 1.9 * tw.HelixAngle);
        // time: (20 + run-in + run-out) / Z feed per pass
        Assert.Equal(2 * 22 / 20.0, two.CuttingTime, 9);
    }

    [Fact]
    public void Passes_ShareTheChipArea()
    {
        ThreadWhirling tw = Make(t => t.Passes = 4);
        IReadOnlyList<double> d = tw.PassDiameters;
        Assert.Equal(4, d.Count);
        Assert.Equal(tw.Minor, d[^1], 9);
        double prev = 0;
        for (int k = 0; k < d.Count; k++)
        {
            double depth = (6 - d[k]) / 2;
            Assert.True(depth > prev);
            // the thread groove's area grows with the depth squared: equal steps of depth²
            Assert.Equal((k + 1) * Math.Pow((6 - tw.Minor) / 2, 2) / 4, depth * depth, 9);
            prev = depth;
        }
        Assert.Equal(6 - 1.226869, Make().PassDiameters.Single(), 9);
        Assert.Equal(4.9, Make(t => t.MinorDiameter = 4.9).PassDiameters.Single(), 9);
    }

    [Fact]
    public void Program_Codes()
    {
        ThreadWhirling tw = Make(t =>
        {
            t.TiltWithB = true; t.FeedMode = WhirlFeedMode.InverseTime;
            t.CAxisOnCode = "M14"; t.CAxisOffCode = "M15"; t.WhirlerOnCode = "M23"; t.WhirlerOffCode = "M25";
        });
        string g = tw.GetPath().ToGCode();
        output.WriteLine(g);
        string[] lines = g.Split(Environment.NewLine, StringSplitOptions.RemoveEmptyEntries);
        int Line(string s) => Array.FindIndex(lines, l => l.StartsWith(s, StringComparison.Ordinal));
        Assert.True(Line("M14") >= 0 && Line("M14") < Line("G0 B"));
        Assert.Equal(tw.HelixAngle, double.Parse(lines[Line("G0 B")][4..], System.Globalization.CultureInfo.InvariantCulture), 4);
        Assert.True(Line("M23 S3000") > 0 && Line("M23 S3000") < Line("G93"));
        Assert.True(Line("G93") < Line("G1") && Line("G1") < Line("G94"));
        Assert.True(Line("G94") < Line("M25") && Line("M25") < Line("M15"));
        Assert.DoesNotContain(lines, l => l.StartsWith('(') && l.IndexOf('(', 1) >= 0);
        // left-hand: tilted the other way
        Assert.Contains("G0 B-3.40", Make(t => { t.TiltWithB = true; t.RightHand = false; }).GetPath().ToGCode());
        // nothing written for codes set to null; no tilt without TiltWithB
        string plain = Make(t => { t.WhirlerOnCode = null; t.WhirlerOffCode = null; }).GetPath().ToGCode();
        Assert.DoesNotContain("M3", plain);
        Assert.DoesNotContain("M5", plain);
        Assert.DoesNotContain(" B", plain);
        Assert.DoesNotContain("G93", plain);
    }

    [Fact]
    public void GCode_RoundTrip_WithBAndC()
    {
        ThreadWhirling tw = Make(t => { t.Starts = 2; t.Passes = 2; t.TiltWithB = true; t.FeedMode = WhirlFeedMode.InverseTime; });
        Toolpath tp = tw.GetPath();
        string text = tp.ToGCode(6);
        Toolpath back = Toolpath.ParseGCode(text);
        Assert.Equal(text, back.ToGCode(6));
        Assert.Contains(back.Commands, c => c.B is double b && Math.Abs(b - tw.HelixAngle) < 1e-6);
        Assert.Equal(tp.Commands.Count(c => c.C is not null), back.Commands.Count(c => c.C is not null));
        Assert.Equal(-90.5, Toolpath.ParseGCode("G1 Z-2 C-90.5 F3\n").Commands.Single().C);
        Assert.Equal("G0 X1 B12.5 C-3", new ToolpathCommand { Name = "G0", X = 1, B = 12.5, C = -3 }.ToGCode());
    }

    [Fact]
    public void C_DoesNotUnwindBetweenPasses()
    {
        ThreadWhirling tw = Make(t => { t.Passes = 3; t.Starts = 2; });
        List<Move> moves = Run(tw.GetPath(), 18);
        // the rapid back to the run-in point turns C by at most half a turn
        foreach (Move m in moves.Where(m => m.Name == "G0"))
            Assert.True(Math.Abs(m.C1 - m.C0) <= 180 + 1e-9, $"C unwinds {m.C1 - m.C0:0.#} deg");
        // run-out: ends at the clearance diameter one RunOut past the end, still on the helix
        Move last = moves.Last(m => m.Name == "G1");
        Assert.Equal(tw.ClearanceDiameter, last.X1, 9);
        Assert.Equal(-21, last.Z1, 9);
    }

    [Fact]
    public void ZUpward_And_NoRunOut()
    {
        // thread from Z−20 up to Z0 (cut toward the tailstock), straight out at the end
        ThreadWhirling tw = Make(t => { t.ZStart = -20; t.ZEnd = 0; t.RunOut = 0; });
        List<Move> moves = Run(tw.GetPath(), 18);
        Move cut = moves.Single(m => m.Name == "G1" && m.Z1 == 0 && m.Z0 == -21);
        Assert.Equal(-360.0 * 21, cut.C1 - cut.C0, 6);
        Move outMove = moves[moves.IndexOf(cut) + 1];
        Assert.Equal(tw.ClearanceDiameter, outMove.X1, 9);
        Assert.Equal(outMove.Z0, outMove.Z1);
        Assert.Equal(outMove.C0, outMove.C1);
    }

    [Fact]
    public void Invalid_Settings()
    {
        Assert.Throws<InvalidOperationException>(() => Make(t => t.CutterCircleDiameter = 7.5));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.ChipLoad = null));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.Pitch = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.ZEnd = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.MinorDiameter = 6.5));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.Starts = 0));
        Assert.Throws<InvalidOperationException>(() => Make(t => t.WhirlerSpeed = 0));
        Assert.Throws<InvalidOperationException>(() => new ThreadWhirling().GetPath());
        // a workpiece speed given needs no chip load
        Assert.Equal(15, Make(t => { t.ChipLoad = null; t.WorkpieceSpeed = 15; }).CSpeed);
    }
}
