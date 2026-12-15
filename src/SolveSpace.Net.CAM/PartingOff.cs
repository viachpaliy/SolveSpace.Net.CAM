namespace SolveSpace.CAM;

/// <summary>How the constant-surface-speed limit is written.</summary>
public enum CssStyle
{
    /// <summary>LinuxCNC: <c>G96 D&lt;max rpm&gt; S&lt;speed&gt;</c>.</summary>
    LinuxCnc,

    /// <summary>Fanuc and others: <c>G50 S&lt;max rpm&gt;</c>, then <c>G96 S&lt;speed&gt;</c>.</summary>
    Fanuc,
}

/// <summary>
/// Parting off (cut-off) on a lathe: a parting blade feeds straight in at one Z position,
/// through solid bar or a tube, with the feed reduced near the centre, optional pecks to
/// break the chips, an optional chamfer on the parted part's edge, and an optional part
/// catcher.
/// </summary>
/// <remarks>
/// <para>The program is in diameter programming (X diameter, Z), with the feed per
/// revolution (<c>G95</c>, restored to <c>G94</c> at the end), at constant surface speed
/// (<c>G96</c> with a spindle speed limit, back to <c>G97</c> at the end) or at a fixed
/// <see cref="SpindleSpeed"/>.</para>
/// <para><see cref="ZFace"/> is where the parted part's face will be. The part lies on the
/// +Z side of it unless <see cref="PartTowardPlusZ"/> is false; the blade is on the other
/// side, so its whole width cuts the stock that stays in the chuck. Z in the program is the
/// blade's corner on the part side, or the other corner when
/// <see cref="ReferenceOnPartSide"/> is false.</para>
/// <para>With a <see cref="ChamferSize"/>, the blade first grooves a little deeper than the
/// chamfer, comes out, moves toward the part by the chamfer size and cuts the 45° chamfer
/// on the part's edge with its corner, ending at <see cref="ZFace"/>; then it parts off.</para>
/// </remarks>
/// <example>
/// <code>
/// var po = new PartingOff
/// {
///     StockDiameter = 30, ZFace = -40, BladeWidth = 3,
///     SurfaceSpeed = 120, MaxSpindleSpeed = 2500, FeedPerRev = 0.08, ChamferSize = 0.5,
/// };
/// po.Run();
/// Toolpath tp = po.GetPath();
/// </code>
/// </example>
public sealed class PartingOff
{
    private bool _ran;

    /// <summary>The 45° chamfer cut starts this far (radially) outside the stock.</summary>
    public const double ChamferApproach = 0.2;

    // ---- geometry --------------------------------------------------------------------

    /// <summary>Outside diameter of the stock.</summary>
    public double StockDiameter { get; set; }

    /// <summary>Bore of a tube; 0 for solid bar.</summary>
    public double InnerDiameter { get; set; }

    /// <summary>Z of the parted part's face.</summary>
    public double ZFace { get; set; }

    /// <summary>The part to cut off lies at greater Z than <see cref="ZFace"/> (the usual
    /// set-up, with the chuck at −Z).</summary>
    public bool PartTowardPlusZ { get; set; } = true;

    /// <summary>Width of the parting blade's cutting edge.</summary>
    public double BladeWidth { get; set; }

    /// <summary>The programmed Z is the blade's corner on the part side (else the corner on the chuck side).</summary>
    public bool ReferenceOnPartSide { get; set; } = true;

    /// <summary>X where the cut ends; by default a little past the centre for solid bar
    /// (−0.5) and 1 below the bore for a tube.</summary>
    public double? EndDiameter { get; set; }

    /// <summary>Size of the 45° chamfer on the parted part's edge (0: none); less than the blade's width.</summary>
    public double ChamferSize { get; set; }

    /// <summary>The chamfer's relief groove goes this much (radially) deeper than the chamfer.</summary>
    public double ChamferMargin { get; set; } = 0.1;

    /// <summary>Radial clearance above the stock for the approach and moves out.</summary>
    public double RadialClearance { get; set; } = 1.0;

    /// <summary>Safe X diameter at the start and end; by default the clearance diameter + 10.</summary>
    public double? SafeDiameter { get; set; }

    // ---- cutting data ----------------------------------------------------------------

    /// <summary>Constant surface speed (m/min with millimetres, ft/min with inches; see
    /// <see cref="SurfaceSpeedScale"/>); null: a fixed <see cref="SpindleSpeed"/>.</summary>
    public double? SurfaceSpeed { get; set; }

    /// <summary>Spindle speed limit at constant surface speed (rpm).</summary>
    public double MaxSpindleSpeed { get; set; } = 2000;

    /// <summary>Program units in a surface-speed unit: 1000 for mm (m/min), 12 for inches (ft/min).</summary>
    public double SurfaceSpeedScale { get; set; } = 1000;

    public CssStyle CssStyle { get; set; } = CssStyle.LinuxCnc;

    /// <summary>Fixed spindle speed in rpm, used when <see cref="SurfaceSpeed"/> is null.</summary>
    public double SpindleSpeed { get; set; }

    /// <summary>Radial feed per revolution.</summary>
    public double FeedPerRev { get; set; } = 0.08;

    /// <summary>Below this diameter the feed is multiplied by <see cref="SlowDownFactor"/>
    /// (the part is about to break off; the spindle is at its limit near the centre); by
    /// default a quarter of the stock diameter, or a quarter of the wall above the bore of a tube.</summary>
    public double? SlowDownDiameter { get; set; }

    public double SlowDownFactor { get; set; } = 0.5;

    /// <summary>Radial depth of each peck (null: no pecks); the blade backs off
    /// <see cref="PeckRetract"/> after each to break the chip.</summary>
    public double? PeckDepth { get; set; }

    /// <summary>Radial back-off between pecks.</summary>
    public double PeckRetract { get; set; } = 0.2;

    /// <summary>Codes; null: not written. The spindle-on code carries S with a fixed speed.</summary>
    public string? SpindleOnCode { get; set; } = "M3";
    public string? SpindleOffCode { get; set; } = "M5";
    public string? CoolantOnCode { get; set; } = "M8";
    public string? CoolantOffCode { get; set; } = "M9";

    /// <summary>Part catcher out, written as the blade reaches <see cref="SlowDownDiameter"/>; null: none.</summary>
    public string? PartCatcherOnCode { get; set; }

    /// <summary>Part catcher back, after the blade is out.</summary>
    public string? PartCatcherOffCode { get; set; }

    // ---- results ---------------------------------------------------------------------

    private double U => PartTowardPlusZ ? 1 : -1;

    public double End => EndDiameter ?? (InnerDiameter > 0 ? InnerDiameter - 1 : -0.5);

    public double SlowDown => SlowDownDiameter ?? (InnerDiameter > 0
        ? InnerDiameter + (StockDiameter - InnerDiameter) / 4
        : StockDiameter / 4);

    public double ClearanceDiameter => StockDiameter + 2 * RadialClearance;

    /// <summary>The programmed Z that puts the blade's part-side corner at <paramref name="corner"/>.</summary>
    public double ProgramZ(double corner) => ReferenceOnPartSide ? corner : corner - U * BladeWidth;

    /// <summary>Spindle rpm at diameter <paramref name="d"/>.</summary>
    public double RpmAt(double d) => LatheSpindle.RpmAt(d, SurfaceSpeed, MaxSpindleSpeed, SurfaceSpeedScale, SpindleSpeed);

    /// <summary>Time of the feed moves in minutes (rpm following the diameter at constant surface speed).</summary>
    public double CuttingTime { get; private set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        _ran = false;
        if (!(StockDiameter > 0)) throw new InvalidOperationException("StockDiameter must be > 0");
        if (!(InnerDiameter >= 0 && InnerDiameter < StockDiameter)) throw new InvalidOperationException("InnerDiameter must be in [0, StockDiameter)");
        if (!(BladeWidth > 0)) throw new InvalidOperationException("BladeWidth must be > 0");
        if (!(End < StockDiameter)) throw new InvalidOperationException("EndDiameter must be below the stock diameter");
        if (InnerDiameter > 0 ? !(End < InnerDiameter) : !(End <= 0))
            throw new InvalidOperationException("EndDiameter must reach through: below the bore, or to the centre of solid bar");
        if (!(ChamferSize >= 0 && ChamferMargin >= 0)) throw new InvalidOperationException("ChamferSize and ChamferMargin must be >= 0");
        if (ChamferSize > 0 && !(ChamferSize + ChamferApproach < BladeWidth))
            throw new InvalidOperationException("ChamferSize + 0.2 must be less than the blade's width");
        if (ChamferSize > 0 && !(StockDiameter - 2 * (ChamferSize + ChamferMargin) > Math.Max(InnerDiameter, 0)))
            throw new InvalidOperationException("the chamfer is deeper than the wall");
        if (!(RadialClearance > 0)) throw new InvalidOperationException("RadialClearance must be > 0");
        if (SurfaceSpeed is double v ? !(v > 0 && MaxSpindleSpeed > 0 && SurfaceSpeedScale > 0) : !(SpindleSpeed > 0))
            throw new InvalidOperationException("set SurfaceSpeed (> 0) with MaxSpindleSpeed, or SpindleSpeed");
        if (!(FeedPerRev > 0)) throw new InvalidOperationException("FeedPerRev must be > 0");
        if (!(SlowDownFactor > 0 && SlowDownFactor <= 1)) throw new InvalidOperationException("SlowDownFactor must be in (0, 1]");
        if (PeckDepth is double q && !(q > 0)) throw new InvalidOperationException("PeckDepth must be > 0");
        if (!(PeckRetract > 0)) throw new InvalidOperationException("PeckRetract must be > 0");
        _ran = true;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X diameters, Z.</summary>
    public Toolpath GetPath()
    {
        if (!_ran) throw new InvalidOperationException("Run() must be called before GetPath()");
        double u = U, D = StockDiameter, clear = ClearanceDiameter, safe = SafeDiameter ?? clear + 10;
        double end = End, slow = SlowDown, c = ChamferSize;
        double time = 0;
        bool catcherOut = false;

        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"parting off: D{D:0.###}{(InnerDiameter > 0 ? FormattableString.Invariant($" bore {InnerDiameter:0.###}") : "")} at Z{ZFace:0.###}, blade {BladeWidth:0.###}, to X{end:0.###}{(c > 0 ? FormattableString.Invariant($", chamfer {c:0.###}") : "")}")));
        tp.Add(ToolpathCommand.Rapid(x: safe));
        LatheSpindle.Start(tp, SurfaceSpeed, MaxSpindleSpeed, CssStyle, SpindleSpeed, SpindleOnCode, CoolantOnCode);
        tp.Add(ToolpathCommand.Rapid(z: ProgramZ(ZFace)));
        tp.Add(ToolpathCommand.Rapid(x: clear));

        double x = clear;
        // time of a radial feed from x0 to x1 at f per rev, the rpm following the diameter
        double Minutes(double x0, double x1, double f)
        {
            const int n = 64;
            double t = 0, h = (x1 - x0) / n;
            for (int i = 0; i < n; i++)
                t += Math.Abs(h) / 2 / (f * RpmAt(x0 + (i + 0.5) * h));
            return t;
        }
        void Feed(double toX, double? toZ = null, double? cornerFrom = null)
        {
            bool slowed = Math.Min(x, toX) < slow - 1e-9 && toX < x;
            double f = FeedPerRev * (slowed ? SlowDownFactor : 1);
            tp.Add(new ToolpathCommand { Name = "G1", X = toX, Z = toZ is double z ? ProgramZ(z) : null, F = f });
            double t = Minutes(x, toX, f);
            if (toZ is double z1 && cornerFrom is double z0)
            {
                // the 45° chamfer: as long as its radial part, rpm from the diameter
                t = Math.Max(t, Math.Abs(z1 - z0) / (f * RpmAt((x + toX) / 2)));
            }
            time += t;
            x = toX;
        }
        // straight in from x to target: pecks, the slow-down point (with the catcher)
        void Plunge(double target, double materialFrom)
        {
            // in the air down to the stock
            if (x > materialFrom + 1e-9) Feed(Math.Max(materialFrom, target));
            var stops = new List<double>();
            if (PeckDepth is double q)
                for (double s = materialFrom - 2 * q; s > target + 1e-9; s -= 2 * q) stops.Add(s);
            var points = new SortedSet<double>(stops) { target };
            if (slow < x - 1e-9 && slow > target + 1e-9) points.Add(slow);
            foreach (double p in points.Reverse())
            {
                if (p >= x - 1e-12) continue;
                if (PartCatcherOnCode is not null && !catcherOut && p < slow - 1e-9 && x <= slow + 1e-9)
                {
                    tp.Add(ToolpathCommand.Code(PartCatcherOnCode));
                    catcherOut = true;
                }
                Feed(p);
                if (stops.Contains(p))
                {
                    double back = p + 2 * PeckRetract;
                    tp.Add(ToolpathCommand.Rapid(x: back));
                    x = back;
                }
            }
        }

        double materialFrom = D;
        if (c > 0)
        {
            tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant($"chamfer {c:0.###} x 45 deg")));
            Plunge(D - 2 * (c + ChamferMargin), D);
            tp.Add(ToolpathCommand.Rapid(x: clear));
            x = clear;
            double e = ChamferApproach;
            tp.Add(ToolpathCommand.Rapid(z: ProgramZ(ZFace + u * (c + e))));
            tp.Add(ToolpathCommand.Rapid(x: D + 2 * e));
            x = D + 2 * e;
            Feed(D - 2 * c, ZFace, ZFace + u * (c + e));
            materialFrom = D - 2 * (c + ChamferMargin);
        }
        Plunge(end, materialFrom);
        tp.Add(ToolpathCommand.Rapid(x: safe));
        if (PartCatcherOffCode is not null) tp.Add(ToolpathCommand.Code(PartCatcherOffCode));
        LatheSpindle.End(tp, SurfaceSpeed is not null, SpindleOffCode, CoolantOffCode);
        CuttingTime = time;
        return tp;
    }
}
