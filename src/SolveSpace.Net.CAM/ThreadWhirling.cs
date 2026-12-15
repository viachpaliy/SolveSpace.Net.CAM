using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>How a <see cref="ThreadWhirling"/> program gives the feed of moves that turn the C axis.</summary>
public enum WhirlFeedMode
{
    /// <summary>G94, F in units per minute of the linear axes (as LinuxCNC applies it to a
    /// move with linear and rotary axes): the time of each move comes out right.</summary>
    UnitsPerMinute,

    /// <summary>G93 inverse time: F = 1 / minutes for each move, whatever the controller
    /// does with rotary axes; G94 is restored at the end.</summary>
    InverseTime,
}

/// <summary>
/// Thread whirling: external threads (bone screws, ball-screw spindles, worms) cut by a
/// whirling ring of inserts, tilted to the helix angle and running fast round the workpiece,
/// while the workpiece turns slowly on the C axis and the slide feeds along Z, one lead per
/// revolution, usually in a single pass to full depth.
/// </summary>
/// <remarks>
/// <para>The program is for a lathe (typically Swiss-type) in diameter programming: X is
/// the diameter the inserts' cutting edge reaches, Z the axis, C the workpiece angle in
/// degrees. For a right-hand thread the workpiece turns positive C (counter-clockwise seen
/// from +Z, as in ISO 841) while Z decreases; set <see cref="ReverseC"/> if the machine's C
/// turns the other way.</para>
/// <para>Each pass: X to the clearance diameter, to the run-in point (Z and C on the helix,
/// <see cref="RunIn"/> before the thread start, normally in the air past the end of the
/// part), X feeds in to the pass diameter, Z and C move together along the thread, and in
/// the run-out X rises back to the clearance diameter while Z and C go on along the helix
/// over <see cref="RunOut"/>. Multi-start threads repeat this with the workpiece turned by
/// 360° / <see cref="Starts"/>; several <see cref="Passes"/> share the depth for a constant
/// chip area.</para>
/// <para>The whirling head's tilt (the helix angle) can be written as a B move
/// (<see cref="TiltWithB"/>) or is given in the program's comment. Machine codes for the
/// whirling spindle and the C-axis mode differ between controllers; set
/// <see cref="WhirlerOnCode"/>, <see cref="WhirlerOffCode"/>, <see cref="CAxisOnCode"/> and
/// <see cref="CAxisOffCode"/> for yours.</para>
/// </remarks>
/// <example>
/// <code>
/// var tw = new ThreadWhirling
/// {
///     MajorDiameter = 6, Pitch = 1, ZStart = 0, ZEnd = -20,
///     Inserts = 6, CutterCircleDiameter = 12, WhirlerSpeed = 3000, ChipLoad = 0.02,
/// };
/// tw.Run();
/// Toolpath tp = tw.GetPath();
/// </code>
/// </example>
public sealed class ThreadWhirling
{
    private readonly List<(int start, int pass, double dia)> _plan = new();

    // ---- thread ----------------------------------------------------------------------

    /// <summary>Major (outside) diameter of the thread.</summary>
    public double MajorDiameter { get; set; }

    /// <summary>Minor (root) diameter; by default ISO metric external, <c>d − 1.226869 P</c>.</summary>
    public double? MinorDiameter { get; set; }

    /// <summary>Pitch diameter for the helix angle; by default ISO metric, <c>d − 0.649519 P</c>.</summary>
    public double? PitchDiameter { get; set; }

    /// <summary>Distance between neighbouring thread flanks.</summary>
    public double Pitch { get; set; }

    /// <summary>Number of starts; the lead is <c>Starts × Pitch</c>.</summary>
    public int Starts { get; set; } = 1;

    public bool RightHand { get; set; } = true;

    /// <summary>Z where the full thread starts.</summary>
    public double ZStart { get; set; }

    /// <summary>Z where the full thread ends (either side of <see cref="ZStart"/>).</summary>
    public double ZEnd { get; set; }

    /// <summary>Z length before the thread start over which the tool comes in on the helix;
    /// the infeed happens there, so it should be in the air.</summary>
    public double RunIn { get; set; } = 1.0;

    /// <summary>Z length after the thread end over which X rises to the clearance diameter
    /// (a tapered thread run-out); 0: straight out.</summary>
    public double RunOut { get; set; } = 1.0;

    /// <summary>Radial clearance above the major diameter for moves between passes.</summary>
    public double RadialClearance { get; set; } = 1.0;

    /// <summary>Number of passes; the radial depth of pass k of n is <c>H·√(k/n)</c> (constant chip area).</summary>
    public int Passes { get; set; } = 1;

    // ---- whirling unit ---------------------------------------------------------------

    /// <summary>Number of inserts on the ring.</summary>
    public int Inserts { get; set; } = 6;

    /// <summary>Diameter of the circle of the inserts' cutting edges (checked against the thread).</summary>
    public double? CutterCircleDiameter { get; set; }

    /// <summary>Whirling ring speed in rpm.</summary>
    public double WhirlerSpeed { get; set; }

    /// <summary>Material per insert, measured along the workpiece circumference at the major
    /// diameter; sets <see cref="WorkpieceSpeed"/> unless that is given.</summary>
    public double? ChipLoad { get; set; }

    /// <summary>Workpiece (C axis) speed in rpm; by default from <see cref="ChipLoad"/>.</summary>
    public double? WorkpieceSpeed { get; set; }

    /// <summary>C turns the other way on this machine.</summary>
    public bool ReverseC { get; set; }

    /// <summary>Write the head tilt (the helix angle; negative for left-hand) as a B move.</summary>
    public bool TiltWithB { get; set; }

    public WhirlFeedMode FeedMode { get; set; } = WhirlFeedMode.UnitsPerMinute;

    /// <summary>Radial infeed speed (diameter change per minute); by default the thread's Z feed.</summary>
    public double? InfeedRate { get; set; }

    /// <summary>Codes at the start and end; null: not written.</summary>
    public string? WhirlerOnCode { get; set; } = "M3";
    public string? WhirlerOffCode { get; set; } = "M5";
    public string? CAxisOnCode { get; set; }
    public string? CAxisOffCode { get; set; }

    /// <summary>Safe X diameter at the start and end; by default the clearance diameter + 10.</summary>
    public double? SafeDiameter { get; set; }

    // ---- results ---------------------------------------------------------------------

    public double Lead => Pitch * Starts;

    public double Minor => MinorDiameter ?? MajorDiameter - 1.226869 * Pitch;

    public double PitchDia => PitchDiameter ?? MajorDiameter - 0.649519 * Pitch;

    /// <summary>The helix angle at the pitch diameter, in degrees: the head's tilt.</summary>
    public double HelixAngle => Math.Atan(Lead / (Math.PI * PitchDia)) * 180 / Math.PI;

    /// <summary>Workpiece rpm used.</summary>
    public double CSpeed => WorkpieceSpeed ?? (ChipLoad ?? 0) * Inserts * WhirlerSpeed / (Math.PI * MajorDiameter);

    /// <summary>Z feed while threading (units per minute).</summary>
    public double ZFeed => Lead * CSpeed;

    /// <summary>Cutting speed of the inserts (units per minute), from <see cref="CutterCircleDiameter"/>.</summary>
    public double? CuttingSpeed => CutterCircleDiameter is double d ? Math.PI * d * WhirlerSpeed : null;

    public double ClearanceDiameter => MajorDiameter + 2 * RadialClearance;

    /// <summary>Degrees of C per unit of Z along the thread (with <see cref="ReverseC"/> applied).</summary>
    public double DegreesPerZ => (RightHand ? -360.0 : 360.0) / Lead * (ReverseC ? -1 : 1);

    /// <summary>The pass diameters, from the first to the minor diameter.</summary>
    public IReadOnlyList<double> PassDiameters
    {
        get
        {
            double h = (MajorDiameter - Minor) / 2;
            return Enumerable.Range(1, Passes).Select(k => MajorDiameter - 2 * h * Math.Sqrt((double)k / Passes)).ToList();
        }
    }

    /// <summary>Total cutting time in minutes (threading, run-in and run-out moves, all passes).</summary>
    public double CuttingTime => _plan.Count * (Math.Abs(ZEnd - ZStart) + RunIn + RunOut) / ZFeed;

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (!(MajorDiameter > 0)) throw new InvalidOperationException("MajorDiameter must be > 0");
        if (!(Pitch > 0)) throw new InvalidOperationException("Pitch must be > 0");
        if (Starts < 1) throw new InvalidOperationException("Starts must be >= 1");
        if (!(Minor > 0 && Minor < MajorDiameter)) throw new InvalidOperationException("MinorDiameter must be in (0, MajorDiameter)");
        if (!(PitchDia > Minor - 1e-9 && PitchDia < MajorDiameter + 1e-9)) throw new InvalidOperationException("PitchDiameter must be between the minor and major diameters");
        if (Math.Abs(ZEnd - ZStart) < 1e-9) throw new InvalidOperationException("ZEnd must differ from ZStart");
        if (!(RunIn >= 0 && RunOut >= 0 && RadialClearance > 0)) throw new InvalidOperationException("RunIn, RunOut >= 0 and RadialClearance > 0");
        if (Passes < 1) throw new InvalidOperationException("Passes must be >= 1");
        if (Inserts < 1) throw new InvalidOperationException("Inserts must be >= 1");
        if (!(WhirlerSpeed > 0)) throw new InvalidOperationException("WhirlerSpeed must be > 0");
        if (WorkpieceSpeed is null && !(ChipLoad > 0)) throw new InvalidOperationException("set ChipLoad or WorkpieceSpeed");
        if (!(CSpeed > 0)) throw new InvalidOperationException("the workpiece speed must be > 0");
        if (CutterCircleDiameter is double cd && !(cd > ClearanceDiameter))
            throw new InvalidOperationException($"the workpiece (with clearance, {ClearanceDiameter:G6}) does not pass through the cutter circle {cd:G6}");
        _plan.Clear();
        IReadOnlyList<double> dias = PassDiameters;
        for (int s = 0; s < Starts; s++)
            for (int p = 0; p < Passes; p++) _plan.Add((s, p, dias[p]));
    }

    /// <summary>C (degrees, before adding whole turns) on start <paramref name="start"/>'s helix at <paramref name="z"/>.</summary>
    public double CAt(int start, double z) => (ReverseC ? -1 : 1) * 360.0 * start / Starts + (z - ZStart) * DegreesPerZ;

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X diameters, Z, C in degrees.</summary>
    public Toolpath GetPath()
    {
        if (_plan.Count == 0) throw new InvalidOperationException("Run() must be called before GetPath()");
        double u = Math.Sign(ZEnd - ZStart);
        double clear = ClearanceDiameter, safe = SafeDiameter ?? clear + 10;
        double zIn = ZStart - u * RunIn, zOut = ZEnd + u * RunOut;
        double feed = ZFeed, infeed = InfeedRate ?? feed;
        bool inv = FeedMode == WhirlFeedMode.InverseTime;

        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"thread whirling: d{MajorDiameter:0.###} P{Pitch:0.####} x{Starts} {(RightHand ? "RH" : "LH")}, minor {Minor:0.###}, helix angle {HelixAngle:0.###} deg")));
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"whirler {WhirlerSpeed:0} rpm, {Inserts} inserts, workpiece {CSpeed:0.###} rpm, Z feed {feed:0.###}/min")));
        tp.Add(ToolpathCommand.Rapid(x: safe));
        if (CAxisOnCode is not null) tp.Add(ToolpathCommand.Code(CAxisOnCode));
        if (TiltWithB) tp.Add(new ToolpathCommand { Name = "G0", B = RightHand ? HelixAngle : -HelixAngle });
        if (WhirlerOnCode is not null) tp.Add(ToolpathCommand.Code(WhirlerOnCode, WhirlerSpeed));
        if (inv) tp.Add(ToolpathCommand.Code("G93"));

        double cNow = 0;
        // a feed move: units per minute, or 1 / minutes
        ToolpathCommand Feed(double? x, double? z, double? c, double minutes, double perMinute) =>
            new() { Name = "G1", X = x, Z = z, C = c, F = inv ? 1 / Math.Max(minutes, 1e-9) : perMinute };

        foreach (var (s, p, dia) in _plan)
        {
            // C at the run-in point: on the helix, as near as possible to where C is
            double c0 = CAt(s, zIn);
            double cIn = c0 + 360 * Math.Round((cNow - c0) / 360);
            double turnsOffset = cIn - c0;
            double C(double z) => CAt(s, z) + turnsOffset;

            tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant($"start {s + 1}, pass {p + 1}: diameter {dia:0.###}")));
            tp.Add(ToolpathCommand.Rapid(x: clear));
            tp.Add(new ToolpathCommand { Name = "G0", Z = zIn, C = cIn });
            double dx = clear - dia;
            tp.Add(Feed(dia, null, null, dx / infeed, infeed));
            double zLen = Math.Abs(ZEnd - zIn);
            tp.Add(Feed(null, ZEnd, C(ZEnd), zLen / feed, feed));
            if (RunOut > 0)
            {
                double t = RunOut / feed;
                // per minute: the linear distance (X as a radius) over the time
                double lin = Math.Sqrt(RunOut * RunOut + Math.Pow(dx / 2, 2));
                tp.Add(Feed(clear, zOut, C(zOut), t, lin / t));
                cNow = C(zOut);
            }
            else
            {
                tp.Add(Feed(clear, null, null, dx / infeed, infeed));
                cNow = C(ZEnd);
            }
        }
        if (inv) tp.Add(ToolpathCommand.Code("G94"));
        tp.Add(ToolpathCommand.Rapid(x: safe));
        if (WhirlerOffCode is not null) tp.Add(ToolpathCommand.Code(WhirlerOffCode));
        if (CAxisOffCode is not null) tp.Add(ToolpathCommand.Code(CAxisOffCode));
        return tp;
    }
}
