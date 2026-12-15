namespace SolveSpace.CAM;

/// <summary>How the threading tool goes deeper from pass to pass.</summary>
public enum ThreadInfeed
{
    /// <summary>Straight in: both edges cut (fine pitches, hard materials).</summary>
    Radial,

    /// <summary>Along the flank at <see cref="Threading.InfeedAngle"/> (like G76's compound
    /// angle): one edge cuts, the other only clears (most steels, coarser pitches).</summary>
    Flank,

    /// <summary>Along the two flanks in turn: even wear on both edges (large pitches).</summary>
    AlternatingFlank,
}

/// <summary>How the synchronised threading moves are written.</summary>
public enum ThreadCode
{
    /// <summary>LinuxCNC: <c>G33 X… Z… K&lt;lead&gt;</c>.</summary>
    G33,

    /// <summary>Fanuc and others: <c>G32 X… Z… F&lt;lead&gt;</c>.</summary>
    G32,
}

/// <summary>
/// Single-point threading on a lathe: external and internal, right- and left-hand,
/// multi-start threads, in passes of constant chip area with radial, flank or alternating
/// flank infeed, spring passes, a run-in in the air and an optional 45° pull-out.
/// </summary>
/// <remarks>
/// <para>The program is in diameter programming (X diameter, Z) at a fixed spindle speed
/// (G97; a thread needs one), with every pass written out as spindle-synchronised moves:
/// <c>G33 … K</c> or <c>G32 … F</c> with the lead. X and Z are the tool's point.</para>
/// <para>A right-hand thread is cut from <see cref="ZStart"/> (the free end) toward
/// <see cref="ZEnd"/> with the spindle forward (M3); a left-hand thread is cut the other way,
/// from <see cref="ZEnd"/> back toward <see cref="ZStart"/>, so the usual tool and M3 make
/// it. Each pass starts <see cref="RunIn"/> before the thread so the slide is up to speed.</para>
/// <para>The depth of pass k of n is <c>h·√(k/n)</c>, so every pass removes about the same
/// area. n is chosen so the first pass is no deeper than <see cref="FirstCutDepth"/>; steps
/// smaller than <see cref="MinCutDepth"/> are merged. With flank infeed the tool's point on
/// pass k starts <c>(h − d)·tan(infeed angle)</c> along Z from the final position (the helix
/// shifted, the pass still ending at the thread's end), so every pass stays inside the final
/// thread form. Multi-start threads are cut start by start within
/// each pass, the starts one pitch apart along Z.</para>
/// </remarks>
/// <example>
/// <code>
/// var t = new Threading { Diameter = 20, Pitch = 2.5, ZStart = 0, ZEnd = -30, SpindleSpeed = 600 };
/// t.Run();   // M20 x 2.5: depth 1.534, 8 passes + 1 spring pass
/// Toolpath tp = t.GetPath();
/// </code>
/// </example>
public sealed class Threading
{
    private bool _ran;
    private List<double> _depths = new();

    /// <summary>External (true) or internal thread.</summary>
    public bool External { get; set; } = true;

    /// <summary>Where the tool starts cutting: the major diameter outside, the bore (minor diameter) inside.</summary>
    public double Diameter { get; set; }

    public double Pitch { get; set; }

    public int Starts { get; set; } = 1;

    public bool RightHand { get; set; } = true;

    /// <summary>Z of the thread's end at the free end of the part.</summary>
    public double ZStart { get; set; }

    /// <summary>Z of the thread's other end (toward the chuck).</summary>
    public double ZEnd { get; set; }

    /// <summary>Radial thread depth; by default ISO metric: 0.61343 P outside, 0.54127 P inside.</summary>
    public double? ThreadDepth { get; set; }

    /// <summary>Half the thread's included angle in degrees (30 for metric and unified threads).</summary>
    public double FlankAngle { get; set; } = 30;

    public ThreadInfeed Infeed { get; set; } = ThreadInfeed.Flank;

    /// <summary>Angle of flank infeed in degrees, at most <see cref="FlankAngle"/>; a little less
    /// (29.5 for 60° threads) so the trailing edge does not rub.</summary>
    public double InfeedAngle { get; set; } = 29.5;

    /// <summary>Radial depth of the first pass, at most.</summary>
    public double FirstCutDepth { get; set; } = 0.3;

    /// <summary>Smallest radial step between passes.</summary>
    public double MinCutDepth { get; set; } = 0.05;

    /// <summary>Extra passes at full depth.</summary>
    public int SpringPasses { get; set; } = 1;

    /// <summary>Distance before the thread where each pass starts, for the slide to reach
    /// its speed; by default 3 leads.</summary>
    public double? RunIn { get; set; }

    /// <summary>Length of the 45°-ish pull-out at the thread's end (X back to <see cref="Diameter"/>
    /// over this Z); 0: straight out at the end, which needs a groove or an undercut there.</summary>
    public double PullOut { get; set; }

    /// <summary>Radial clearance from <see cref="Diameter"/> for the moves back.</summary>
    public double Clearance { get; set; } = 1.0;

    /// <summary>Where the tool starts and ends: X outside (by default the clearance diameter + 10),
    /// a Z clear of the part inside (required).</summary>
    public double? SafePosition { get; set; }

    public double SpindleSpeed { get; set; }

    public ThreadCode Code { get; set; } = ThreadCode.G33;

    public string? SpindleOnCode { get; set; } = "M3";
    public string? SpindleOffCode { get; set; } = "M5";
    public string? CoolantOnCode { get; set; } = "M8";
    public string? CoolantOffCode { get; set; } = "M9";

    // ---- results ---------------------------------------------------------------------

    public double Lead => Pitch * Starts;

    public double Depth => ThreadDepth ?? (External ? 0.61343 : 0.54127) * Pitch;

    /// <summary>Radial depth of each pass, spring passes included.</summary>
    public IReadOnlyList<double> PassDepths => _depths;

    /// <summary>The Z feed while threading (units per minute): lead × rpm.</summary>
    public double ThreadFeed => Lead * SpindleSpeed;

    /// <summary>Time of the threading moves in minutes.</summary>
    public double CuttingTime { get; private set; }

    private double Sx => External ? -1 : 1;               // X goes deeper this way
    private double Cut => RightHand ? Math.Sign(ZEnd - ZStart) : Math.Sign(ZStart - ZEnd);
    private double From => RightHand ? ZStart : ZEnd;     // the cut starts at this end
    private double To => RightHand ? ZEnd : ZStart;

    /// <summary>The Z offset of the tool's point on a pass at depth <paramref name="d"/> from its final position.</summary>
    public double FlankOffset(int pass, double d)
    {
        double t = Math.Tan(InfeedAngle * Math.PI / 180), h = Depth;
        return Infeed switch
        {
            ThreadInfeed.Flank => Cut * (h - d) * t,
            ThreadInfeed.AlternatingFlank => Cut * ((_depths.Count - 1 - pass) % 2 == 0 ? 1 : -1) * (h - d) * t,
            _ => 0,
        };
    }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and works out the passes.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        _ran = false;
        if (!(Diameter > 0)) throw new InvalidOperationException("Diameter must be > 0");
        if (!(Pitch > 0)) throw new InvalidOperationException("Pitch must be > 0");
        if (Starts < 1) throw new InvalidOperationException("Starts must be >= 1");
        if (Math.Abs(ZEnd - ZStart) < 1e-9) throw new InvalidOperationException("ZEnd must differ from ZStart");
        if (!(Depth > 0)) throw new InvalidOperationException("ThreadDepth must be > 0");
        if (External && !(Diameter - 2 * Depth > 0)) throw new InvalidOperationException("the thread is deeper than the radius");
        if (!(FlankAngle > 0 && FlankAngle < 90)) throw new InvalidOperationException("FlankAngle must be in (0, 90)");
        if (Infeed != ThreadInfeed.Radial && !(InfeedAngle > 0 && InfeedAngle <= FlankAngle))
            throw new InvalidOperationException("InfeedAngle must be in (0, FlankAngle]: a steeper infeed would cut past the flank");
        if (!(FirstCutDepth > 0 && MinCutDepth > 0 && MinCutDepth <= FirstCutDepth))
            throw new InvalidOperationException("FirstCutDepth and MinCutDepth must be > 0, MinCutDepth <= FirstCutDepth");
        if (SpringPasses < 0) throw new InvalidOperationException("SpringPasses must be >= 0");
        if (RunIn is double ri && !(ri > 0)) throw new InvalidOperationException("RunIn must be > 0");
        if (!(PullOut >= 0 && Clearance > 0)) throw new InvalidOperationException("PullOut must be >= 0 and Clearance > 0");
        if (!(SpindleSpeed > 0)) throw new InvalidOperationException("SpindleSpeed must be > 0 (threading needs a fixed speed)");
        if (!External && SafePosition is null) throw new InvalidOperationException("an internal thread needs SafePosition: a Z clear of the part");
        if (!External && !(Diameter - 2 * Clearance > 0)) throw new InvalidOperationException("Clearance is larger than the bore's radius");

        double h = Depth;
        int n = Math.Max(1, (int)Math.Ceiling(h * h / (FirstCutDepth * FirstCutDepth) - 1e-9));
        var depths = new List<double>();
        for (int k = 1; k <= n; k++)
        {
            double d = h * Math.Sqrt((double)k / n);
            // merge steps below the minimum: drop this depth unless it is the last
            if (depths.Count > 0 && d - depths[^1] < MinCutDepth - 1e-12 && k < n) continue;
            if (depths.Count > 0 && k == n && d - depths[^1] < MinCutDepth - 1e-12 && depths.Count > 1) depths.RemoveAt(depths.Count - 1);
            depths.Add(d);
        }
        for (int i = 0; i < SpringPasses; i++) depths.Add(h);
        _depths = depths;
        _ran = true;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X diameters, Z.</summary>
    public Toolpath GetPath()
    {
        if (!_ran) throw new InvalidOperationException("Run() must be called before GetPath()");
        double c = Cut, lead = Lead, runIn = RunIn ?? 3 * lead;
        double clear = Diameter - Sx * 2 * Clearance;
        double safe = External ? SafePosition ?? clear + 10 : SafePosition!.Value;
        double time = 0;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"threading, {(External ? "external" : "internal")} {(RightHand ? "RH" : "LH")}: D{Diameter:0.###} P{Pitch:0.###}{(Starts > 1 ? $" x{Starts} starts" : "")}, depth {Depth:0.####}, {_depths.Count} passes, {Infeed}")));
        tp.Add(External ? ToolpathCommand.Rapid(x: safe) : ToolpathCommand.Rapid(z: safe));
        tp.Add(ToolpathCommand.Code("G97"));
        if (SpindleOnCode is not null) tp.Add(ToolpathCommand.Code(SpindleOnCode, SpindleSpeed));
        if (CoolantOnCode is not null) tp.Add(ToolpathCommand.Code(CoolantOnCode));
        // flank infeed moves the start of the helix (never the end of the pass): the run-in
        // is longer by the largest offset so it never gets shorter than RunIn
        double maxOff = Infeed == ThreadInfeed.Radial ? 0 : Depth * Math.Tan(InfeedAngle * Math.PI / 180);
        double z0 = From - c * (runIn + maxOff);
        if (External) { tp.Add(ToolpathCommand.Rapid(z: z0)); tp.Add(ToolpathCommand.Rapid(x: clear)); }
        else { tp.Add(ToolpathCommand.Rapid(x: clear)); tp.Add(ToolpathCommand.Rapid(z: z0)); }

        ToolpathCommand Sync(double? x, double z) => Code == ThreadCode.G33
            ? new ToolpathCommand { Name = "G33", X = x, Z = z, K = lead }
            : new ToolpathCommand { Name = "G32", X = x, Z = z, F = lead };

        for (int k = 0; k < _depths.Count; k++)
        {
            double d = _depths[k], dz = FlankOffset(k, d), x = Diameter + Sx * 2 * d;
            tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant($"pass {k + 1}: depth {d:0.####}{(k >= _depths.Count - SpringPasses ? " (spring)" : "")}")));
            for (int s = 0; s < Starts; s++)
            {
                // start s one pitch further back: the helix turned by 360°·s/starts
                double zs = From - c * (runIn + maxOff + s * Pitch) + dz, ze = To;
                tp.Add(ToolpathCommand.Rapid(z: zs));
                tp.Add(ToolpathCommand.Rapid(x: x));
                tp.Add(Sync(null, ze));
                time += Math.Abs(ze - zs) / ThreadFeed;
                if (PullOut > 0)
                {
                    tp.Add(Sync(Diameter, ze + c * PullOut));
                    time += PullOut / ThreadFeed;
                }
                tp.Add(ToolpathCommand.Rapid(x: clear));
            }
        }
        tp.Add(ToolpathCommand.Rapid(z: z0));
        tp.Add(External ? ToolpathCommand.Rapid(x: safe) : ToolpathCommand.Rapid(z: safe));
        if (CoolantOffCode is not null) tp.Add(ToolpathCommand.Code(CoolantOffCode));
        if (SpindleOffCode is not null) tp.Add(ToolpathCommand.Code(SpindleOffCode));
        CuttingTime = time;
        return tp;
    }
}
