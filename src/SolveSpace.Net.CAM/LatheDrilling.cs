namespace SolveSpace.CAM;

/// <summary>How <see cref="LatheDrilling"/> clears the chips.</summary>
public enum LathePeck
{
    /// <summary>One feed to the bottom.</summary>
    None,

    /// <summary>Feed a peck, back off <see cref="LatheDrilling.ChipBreakRetract"/> to break
    /// the chip, go on (like G73); with <see cref="LatheDrilling.FullRetractEvery"/> also out
    /// of the hole every so many pecks.</summary>
    ChipBreak,

    /// <summary>Feed a peck, rapid out to the R plane to clear the chips, rapid back to just
    /// above the last depth (like G83).</summary>
    FullRetract,
}

/// <summary>
/// Drilling on a lathe: a drill on the spindle axis (X0, in the turret or the tailstock)
/// feeding along Z into the end of the turning part, with chip-breaking or full-retract
/// pecks that may get smaller with depth, the drill point allowed for, a dwell at the
/// bottom of a blind hole or a slower breakthrough of a through hole.
/// </summary>
/// <remarks>
/// <para>The moves are written out (G0/G1 along Z at X0, feed per revolution, <c>G95</c>)
/// rather than as a drilling cycle, because lathe controllers differ in their axial
/// drilling cycles. The spindle turns at a fixed speed (<c>G97</c>): constant surface
/// speed makes no sense on the axis. Z is the drill's tip.</para>
/// <para>The hole starts at <see cref="ZStart"/> (the part's face; the part on its −Z side)
/// and goes to <see cref="ZBottom"/>: the depth of the full diameter by default, so the tip
/// goes the point's length deeper (<c>(D/2) / tan(point angle / 2)</c>, 0.30 D at 118°).
/// A through hole's <see cref="ZBottom"/> is the far face: the tip goes on until the full
/// diameter is through, plus <see cref="BreakthroughDistance"/>, and from where the tip
/// reaches the far face the feed is multiplied by <see cref="BreakthroughFeedFactor"/>.</para>
/// </remarks>
/// <example>
/// <code>
/// var d = new LatheDrilling
/// {
///     DrillDiameter = 8, ZStart = 0, ZBottom = -25, SurfaceSpeed = 25,
///     Peck = LathePeck.ChipBreak, PeckDepth = 4, FullRetractEvery = 3,
/// };
/// d.Run();
/// Toolpath tp = d.GetPath();
/// </code>
/// </example>
public sealed class LatheDrilling
{
    private bool _ran;
    private List<double> _pecks = new();

    public double DrillDiameter { get; set; }

    /// <summary>Included angle of the drill's point, in degrees (118 for most twist drills, 140 for carbide; 180: flat).</summary>
    public double PointAngle { get; set; } = 118;

    /// <summary>Z of the part's face where the hole starts.</summary>
    public double ZStart { get; set; }

    /// <summary>Z of the hole's bottom (see <see cref="BottomIsFullDiameter"/>), or of the far face of a through hole.</summary>
    public double ZBottom { get; set; }

    /// <summary><see cref="ZBottom"/> is where the full diameter ends (the tip goes deeper by the point's length); else where the tip ends.</summary>
    public bool BottomIsFullDiameter { get; set; } = true;

    /// <summary>A through hole: <see cref="ZBottom"/> is the part's far face.</summary>
    public bool Through { get; set; }

    /// <summary>Through holes: how far past the far face the full diameter goes.</summary>
    public double BreakthroughDistance { get; set; } = 1.0;

    /// <summary>Through holes: the feed from where the tip reaches the far face, as a fraction of <see cref="FeedPerRev"/>.</summary>
    public double BreakthroughFeedFactor { get; set; } = 0.5;

    public LathePeck Peck { get; set; } = LathePeck.None;

    /// <summary>Depth of the first peck; by default the drill's diameter.</summary>
    public double? PeckDepth { get; set; }

    /// <summary>Each peck is this fraction of the one before (1: all equal) …</summary>
    public double PeckReduction { get; set; } = 1.0;

    /// <summary>… but never less than this; by default a quarter of the first peck.</summary>
    public double? MinPeckDepth { get; set; }

    /// <summary>Chip-breaking pecks: the back-off.</summary>
    public double ChipBreakRetract { get; set; } = 0.2;

    /// <summary>Chip-breaking pecks: out of the hole to clear the chips every this many pecks (0: never).</summary>
    public int FullRetractEvery { get; set; }

    /// <summary>Full retracts: the drill rapids back in to this far above the last depth.</summary>
    public double PeckClearance { get; set; } = 0.5;

    /// <summary>Dwell at the bottom of a blind hole, in seconds (0: none).</summary>
    public double Dwell { get; set; }

    /// <summary>The R plane above the face, where feeding starts and full retracts go.</summary>
    public double Clearance { get; set; } = 2.0;

    /// <summary>Z where the drill comes to X0 and goes back to at the end; by default the R plane + 10.</summary>
    public double? SafeZ { get; set; }

    /// <summary>Spindle speed in rpm; or from <see cref="SurfaceSpeed"/>.</summary>
    public double SpindleSpeed { get; set; }

    /// <summary>Cutting speed at the drill's diameter (m/min with mm; see <see cref="SurfaceSpeedScale"/>), giving the rpm.</summary>
    public double? SurfaceSpeed { get; set; }

    public double SurfaceSpeedScale { get; set; } = 1000;

    public double FeedPerRev { get; set; } = 0.1;

    public string? SpindleOnCode { get; set; } = "M3";
    public string? SpindleOffCode { get; set; } = "M5";
    public string? CoolantOnCode { get; set; } = "M8";
    public string? CoolantOffCode { get; set; } = "M9";

    // ---- results ---------------------------------------------------------------------

    /// <summary>Length of the drill's point.</summary>
    public double PointLength => PointAngle >= 180 ? 0 : DrillDiameter / 2 / Math.Tan(PointAngle * Math.PI / 360);

    /// <summary>Z the tip goes to.</summary>
    public double TipZ => Through ? ZBottom - PointLength - BreakthroughDistance
                        : BottomIsFullDiameter ? ZBottom - PointLength : ZBottom;

    /// <summary>The R plane.</summary>
    public double RPlane => ZStart + Clearance;

    /// <summary>Spindle rpm used.</summary>
    public double Rpm => SurfaceSpeed is double v ? v * SurfaceSpeedScale / (Math.PI * DrillDiameter) : SpindleSpeed;

    /// <summary>Through holes: the Z of the tip from which the feed is reduced (the tip at the far face).</summary>
    public double BreakthroughZ => Through ? ZBottom : double.NegativeInfinity;

    /// <summary>The tip's Z at the end of each peck.</summary>
    public IReadOnlyList<double> PeckDepths => _pecks;

    /// <summary>Time of the feed moves and the dwell, in minutes.</summary>
    public double CuttingTime { get; private set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and works out the pecks.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        _ran = false;
        if (!(DrillDiameter > 0)) throw new InvalidOperationException("DrillDiameter must be > 0");
        if (!(PointAngle > 0 && PointAngle <= 180)) throw new InvalidOperationException("PointAngle must be in (0, 180]");
        if (!(ZBottom < ZStart - 1e-9)) throw new InvalidOperationException("the hole has no depth: ZBottom must be below ZStart");
        if (Through && !(ZBottom < ZStart)) throw new InvalidOperationException("a through hole's far face must be below ZStart");
        if (!(BreakthroughDistance >= 0 && BreakthroughFeedFactor > 0 && BreakthroughFeedFactor <= 1))
            throw new InvalidOperationException("BreakthroughDistance must be >= 0, BreakthroughFeedFactor in (0, 1]");
        double q = PeckDepth ?? DrillDiameter;
        if (Peck != LathePeck.None && !(q > 0)) throw new InvalidOperationException("PeckDepth must be > 0");
        if (!(PeckReduction > 0 && PeckReduction <= 1)) throw new InvalidOperationException("PeckReduction must be in (0, 1]");
        double qMin = MinPeckDepth ?? q / 4;
        if (Peck != LathePeck.None && !(qMin > 0 && qMin <= q)) throw new InvalidOperationException("MinPeckDepth must be in (0, PeckDepth]");
        if (!(ChipBreakRetract > 0 && PeckClearance > 0 && FullRetractEvery >= 0)) throw new InvalidOperationException("ChipBreakRetract and PeckClearance must be > 0, FullRetractEvery >= 0");
        if (Peck == LathePeck.ChipBreak && !(ChipBreakRetract < qMin)) throw new InvalidOperationException("ChipBreakRetract must be less than the smallest peck");
        if (Peck == LathePeck.FullRetract && !(PeckClearance < qMin)) throw new InvalidOperationException("PeckClearance must be less than the smallest peck");
        if (!(Dwell >= 0 && Clearance > 0)) throw new InvalidOperationException("Dwell must be >= 0 and Clearance > 0");
        if (SafeZ is double sz && !(sz >= RPlane)) throw new InvalidOperationException("SafeZ must be at or above the R plane");
        if (SurfaceSpeed is double v ? !(v > 0 && SurfaceSpeedScale > 0) : !(SpindleSpeed > 0))
            throw new InvalidOperationException("set SpindleSpeed or SurfaceSpeed (> 0)");
        if (!(FeedPerRev > 0)) throw new InvalidOperationException("FeedPerRev must be > 0");

        var pecks = new List<double>();
        if (Peck == LathePeck.None) pecks.Add(TipZ);
        else
        {
            double z = ZStart;
            for (int k = 0; z > TipZ + 1e-9; k++)
            {
                double step = Math.Max(qMin, q * Math.Pow(PeckReduction, k));
                z = Math.Max(TipZ, z - step);
                // a last bit smaller than a fifth of the minimum is joined to the peck before
                if (z - TipZ > 1e-9 && z - TipZ < qMin / 5) z = TipZ;
                pecks.Add(z);
            }
        }
        _pecks = pecks;
        _ran = true;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X0 and Z of the drill's tip.</summary>
    public Toolpath GetPath()
    {
        if (!_ran) throw new InvalidOperationException("Run() must be called before GetPath()");
        double rpm = Rpm, r = RPlane, safe = SafeZ ?? r + 10, f = FeedPerRev, fb = FeedPerRev * BreakthroughFeedFactor;
        double time = 0;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"lathe drilling: D{DrillDiameter:0.###} from Z{ZStart:0.###} to Z{ZBottom:0.###}{(Through ? " through" : "")}, tip to Z{TipZ:0.####}, {_pecks.Count} pecks, {Peck}")));
        tp.Add(ToolpathCommand.Rapid(z: safe));
        tp.Add(ToolpathCommand.Code("G97"));
        if (SpindleOnCode is not null) tp.Add(ToolpathCommand.Code(SpindleOnCode, Math.Round(rpm)));
        if (CoolantOnCode is not null) tp.Add(ToolpathCommand.Code(CoolantOnCode));
        tp.Add(ToolpathCommand.Code("G95"));
        tp.Add(ToolpathCommand.Rapid(x: 0));
        tp.Add(ToolpathCommand.Rapid(z: r));

        double z = r;
        // a feed down to `to`, slower past the breakthrough point
        void FeedTo(double to)
        {
            double bz = BreakthroughZ;
            if (z > bz + 1e-9 && to < bz - 1e-9)
            {
                tp.Add(new ToolpathCommand { Name = "G1", Z = bz, F = f });
                time += (z - bz) / (f * Math.Round(rpm));
                z = bz;
            }
            double ff = z <= bz + 1e-9 ? fb : f;
            tp.Add(new ToolpathCommand { Name = "G1", Z = to, F = ff });
            time += (z - to) / (ff * Math.Round(rpm));
            z = to;
        }

        double deepest = ZStart;
        for (int k = 0; k < _pecks.Count; k++)
        {
            double to = _pecks[k];
            FeedTo(to);
            deepest = to;
            if (k == _pecks.Count - 1) break;
            bool full = Peck == LathePeck.FullRetract || Peck == LathePeck.ChipBreak && FullRetractEvery > 0 && (k + 1) % FullRetractEvery == 0;
            if (full)
            {
                tp.Add(ToolpathCommand.Rapid(z: r));                              // out: clear the chips
                double back = deepest + PeckClearance;
                tp.Add(ToolpathCommand.Rapid(z: back));                           // back in, short of the bottom
                z = back;
            }
            else
            {
                double back = deepest + ChipBreakRetract;
                tp.Add(ToolpathCommand.Rapid(z: back));                           // break the chip
                z = back;
            }
        }
        if (Dwell > 0 && !Through)
        {
            tp.Add(ToolpathCommand.Dwell(Dwell));
            time += Dwell / 60;
        }
        tp.Add(ToolpathCommand.Rapid(z: r));
        tp.Add(ToolpathCommand.Rapid(z: safe));
        if (CoolantOffCode is not null) tp.Add(ToolpathCommand.Code(CoolantOffCode));
        if (SpindleOffCode is not null) tp.Add(ToolpathCommand.Code(SpindleOffCode));
        tp.Add(ToolpathCommand.Code("G94"));
        CuttingTime = time;
        return tp;
    }
}
