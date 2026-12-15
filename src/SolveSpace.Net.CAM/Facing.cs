namespace SolveSpace.CAM;

/// <summary>
/// Facing on a lathe: the end of a bar or tube faced from <see cref="StockZ"/> down to
/// <see cref="FinalZ"/> in passes from the outside in, then a finishing pass.
/// </summary>
/// <remarks>
/// <para>The program is in diameter programming (X diameter, Z), feed per revolution
/// (<c>G95</c>), at constant surface speed with a spindle speed limit (which the spindle
/// reaches near the centre) or a fixed speed, like the other lathe operations. The part is
/// on the −Z side of its face.</para>
/// <para>Each pass goes in to its depth outside the bar, feeds in along X to the centre
/// (the nose centre on the axis, so no pip is left) or past the bore of a tube, pulls back
/// off the face by <see cref="RetractDistance"/> and rapids out over what it has just cut.
/// The roughing depths are equal and no more than <see cref="DepthOfCut"/>; they leave
/// <see cref="FinishAllowance"/> for the finishing pass at <see cref="FinalZ"/>.</para>
/// <para>The program positions the imaginary tool tip (the face comes out at the programmed
/// Z), or the nose centre with <see cref="ProgramNoseCentre"/>.</para>
/// </remarks>
/// <example>
/// <code>
/// var f = new Facing { StockDiameter = 30, StockZ = 2, FinalZ = 0, SurfaceSpeed = 180, MaxSpindleSpeed = 3000 };
/// f.Run();
/// Toolpath tp = f.GetPath();
/// </code>
/// </example>
public sealed class Facing
{
    private bool _ran;
    private List<double> _levels = new();

    /// <summary>Outside diameter of the bar or tube.</summary>
    public double StockDiameter { get; set; }

    /// <summary>Bore of a tube; 0 for solid bar.</summary>
    public double InnerDiameter { get; set; }

    /// <summary>Z of the end of the stock as it is.</summary>
    public double StockZ { get; set; }

    /// <summary>Z of the finished face.</summary>
    public double FinalZ { get; set; }

    public double NoseRadius { get; set; } = 0.4;

    public bool ProgramNoseCentre { get; set; }

    /// <summary>Most material along Z per roughing pass.</summary>
    public double DepthOfCut { get; set; } = 1.0;

    /// <summary>Left along Z for the finishing pass (0: no finishing pass; the last roughing pass is at <see cref="FinalZ"/>).</summary>
    public double FinishAllowance { get; set; } = 0.2;

    /// <summary>The tool backs off the face this much along Z before rapiding out; at most the depth of cut.</summary>
    public double RetractDistance { get; set; } = 0.5;

    /// <summary>A tube: how far past the bore (radially) the nose goes.</summary>
    public double Overtravel { get; set; } = 0.5;

    /// <summary>Radial clearance outside the bar and axial clearance in front of the stock.</summary>
    public double Clearance { get; set; } = 1.0;

    /// <summary>X diameter where the tool starts and ends; by default the clearance diameter + 10.</summary>
    public double? SafePosition { get; set; }

    public double? SurfaceSpeed { get; set; }
    public double MaxSpindleSpeed { get; set; } = 2000;
    public double SurfaceSpeedScale { get; set; } = 1000;
    public CssStyle CssStyle { get; set; } = CssStyle.LinuxCnc;
    public double SpindleSpeed { get; set; }

    public double RoughFeedPerRev { get; set; } = 0.25;
    public double FinishFeedPerRev { get; set; } = 0.12;

    public string? SpindleOnCode { get; set; } = "M3";
    public string? SpindleOffCode { get; set; } = "M5";
    public string? CoolantOnCode { get; set; } = "M8";
    public string? CoolantOffCode { get; set; } = "M9";

    // ---- results ---------------------------------------------------------------------

    /// <summary>Z of each pass's face (the tool's tip), the finishing pass last.</summary>
    public IReadOnlyList<double> Levels => _levels;

    /// <summary>Where the nose centre ends each pass (a radius): the axis, or past the bore.</summary>
    public double EndRadius => InnerDiameter > 0 ? InnerDiameter / 2 - NoseRadius - Overtravel : 0;

    public double RpmAt(double d) => LatheSpindle.RpmAt(d, SurfaceSpeed, MaxSpindleSpeed, SurfaceSpeedScale, SpindleSpeed);

    /// <summary>Time of the feed moves in minutes.</summary>
    public double CuttingTime { get; private set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and works out the passes.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        _ran = false;
        if (!(StockDiameter > 0)) throw new InvalidOperationException("StockDiameter must be > 0");
        if (!(InnerDiameter >= 0 && InnerDiameter < StockDiameter)) throw new InvalidOperationException("InnerDiameter must be in [0, StockDiameter)");
        if (!(StockZ > FinalZ)) throw new InvalidOperationException("StockZ must be above FinalZ");
        if (!(NoseRadius > 0)) throw new InvalidOperationException("NoseRadius must be > 0");
        if (!(DepthOfCut > 0 && FinishAllowance >= 0 && Clearance > 0 && Overtravel >= 0))
            throw new InvalidOperationException("DepthOfCut and Clearance must be > 0, FinishAllowance and Overtravel >= 0");
        if (!(RetractDistance > 0 && RetractDistance <= DepthOfCut)) throw new InvalidOperationException("RetractDistance must be in (0, DepthOfCut]");
        if (!(FinishAllowance < StockZ - FinalZ)) throw new InvalidOperationException("FinishAllowance must be less than the stock to face");
        if (SurfaceSpeed is double v ? !(v > 0 && MaxSpindleSpeed > 0 && SurfaceSpeedScale > 0) : !(SpindleSpeed > 0))
            throw new InvalidOperationException("set SurfaceSpeed (> 0) with MaxSpindleSpeed, or SpindleSpeed");
        if (!(RoughFeedPerRev > 0 && FinishFeedPerRev > 0)) throw new InvalidOperationException("feeds must be > 0");

        double roughTo = FinalZ + FinishAllowance, total = StockZ - roughTo;
        int n = Math.Max(1, (int)Math.Ceiling(total / DepthOfCut - 1e-9));
        _levels = Enumerable.Range(1, n).Select(k => StockZ - total * k / n).ToList();
        if (FinishAllowance > 0) _levels.Add(FinalZ);
        _ran = true;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X diameters, Z.</summary>
    public Toolpath GetPath()
    {
        if (!_ran) throw new InvalidOperationException("Run() must be called before GetPath()");
        double R = NoseRadius, tip = ProgramNoseCentre ? 0 : 1;
        // the nose centre starts clear outside the bar and ends on the axis or past the bore
        double startR = StockDiameter / 2 + Clearance + R, endR = EndRadius;
        double X(double rc) => 2 * (rc - R * tip);      // programmed X of a nose centre radius
        double Zp(double faceZ) => faceZ;                 // the tip is on the face; the centre is R above
        double startX = X(startR), endX = X(endR);
        double safe = SafePosition ?? StockDiameter + 2 * Clearance + 10;
        double time = 0;

        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"facing: D{StockDiameter:0.###}{(InnerDiameter > 0 ? FormattableString.Invariant($" bore {InnerDiameter:0.###}") : "")} from Z{StockZ:0.###} to Z{FinalZ:0.###}, {_levels.Count} passes")));
        tp.Add(ToolpathCommand.Rapid(x: safe));
        LatheSpindle.Start(tp, SurfaceSpeed, MaxSpindleSpeed, CssStyle, SpindleSpeed, SpindleOnCode, CoolantOnCode);
        tp.Add(ToolpathCommand.Rapid(z: StockZ + Clearance + R * (1 - tip)));
        tp.Add(ToolpathCommand.Rapid(x: startX));
        for (int k = 0; k < _levels.Count; k++)
        {
            bool finish = FinishAllowance > 0 && k == _levels.Count - 1;
            double f = finish ? FinishFeedPerRev : RoughFeedPerRev;
            double z = Zp(_levels[k]) + R * (1 - tip);
            if (finish) tp.Add(ToolpathCommand.FromComment("finish"));
            tp.Add(ToolpathCommand.Rapid(z: z));                                  // outside the bar
            tp.Add(new ToolpathCommand { Name = "G1", X = endX, F = f });       // across the face
            // time: radial feed with the rpm following the diameter (64 steps)
            const int m = 64;
            for (int i = 0; i < m; i++)
            {
                double rc = startR + (endR - startR) * (i + 0.5) / m;
                time += Math.Abs(startR - endR) / m / (f * RpmAt(2 * Math.Max(rc, 0)));
            }
            tp.Add(ToolpathCommand.Rapid(z: z + RetractDistance));              // off the face
            tp.Add(ToolpathCommand.Rapid(x: startX));                            // out over the cut face
        }
        tp.Add(ToolpathCommand.Rapid(x: safe));
        LatheSpindle.End(tp, SurfaceSpeed is not null, SpindleOffCode, CoolantOffCode);
        CuttingTime = time;
        return tp;
    }
}
