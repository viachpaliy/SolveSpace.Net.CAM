using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>How a <see cref="Tapping"/> program cuts the threads.</summary>
public enum TapMode
{
    /// <summary>G84 (G74 left-hand) with a floating (compensating) tap holder: the feed
    /// <c>pitch × rpm</c> only approximately follows the spindle, the holder takes up the difference.</summary>
    FloatingHolder,

    /// <summary>Rigid tapping, LinuxCNC style: <c>G33.1 Z… K…</c>, a move synchronised with
    /// the spindle that reverses it at the bottom and comes back out to the start height.</summary>
    RigidG331,

    /// <summary>Rigid tapping, Fanuc style (also Haas, Mazak in EIA, and many others):
    /// <c>M29 S…</c> then G84 / G74, synchronised by the controller; pecks with Q.</summary>
    RigidM29,
}

/// <summary>
/// Tapping: threads cut with a tap in pre-drilled holes, as canned cycles for a floating tap
/// holder (G84 / G74) or rigid tapping (G33.1, or M29 + G84 / G74), optionally in pecks.
/// </summary>
/// <remarks>
/// <para>The tap goes down at <see cref="Pitch"/> per spindle revolution (the feed is
/// <c>Pitch × SpindleSpeed</c> per minute), stops at the hole's bottom, reverses the spindle
/// and comes back out the same way. A right-hand tap cuts with the spindle turning M3, a
/// left-hand one (<see cref="LeftHand"/>) M4.</para>
/// <para>Rigid tapping can peck (<see cref="PeckDepth"/>): the tap goes in deeper each
/// time and comes all the way back out to the R plane, which clears the chips; the
/// controller keeps the passes in the same thread. A floating holder cannot peck.</para>
/// <para>Heights: the tap goes down from <see cref="RetractHeight"/> (the R plane, above
/// the top so that it is turning in step before it touches) to the bottom, which is the
/// tap's tip: the last full thread is a chamfer length higher.</para>
/// <para>The program can be expanded into plain moves (<see cref="Toolpath.ExpandCannedCycles"/>)
/// for simulation; the expansion of G33.1 feeds at <c>K × S</c>.</para>
/// </remarks>
/// <example>
/// <code>
/// var tap = Tapping.FromHoles(drill.GetOrderedHoles());   // or new Tapping(centres)
/// tap.Mode = TapMode.RigidG331;
/// tap.Pitch = 1.25; tap.SpindleSpeed = 400;            // M8
/// tap.Top = 0; tap.Bottom = -12; tap.PeckDepth = 4;
/// tap.Run();
/// Toolpath tp = tap.GetPath();
/// </code>
/// </example>
public sealed class Tapping
{
    private readonly List<DrillHole> _holes;
    private List<DrillHole> _ordered = new();

    /// <param name="holes">The holes; a hole's <see cref="DrillHole.Bottom"/> overrides <see cref="Bottom"/>.</param>
    public Tapping(IEnumerable<DrillHole> holes) { _holes = holes.ToList(); }

    /// <summary>Holes at the given centres (z is ignored).</summary>
    public Tapping(IEnumerable<Vector> centres) : this(centres.Select(c => new DrillHole(c.X, c.Y))) { }

    /// <summary>Taps the holes of a drilling or a <see cref="ThreadMilling"/> layout.</summary>
    public static Tapping FromHoles(IEnumerable<DrillHole> holes) => new(holes);

    /// <summary>The full circles among SolveSpace curves with a diameter in the range (see
    /// <see cref="Drilling.FromCurves"/>), e.g. the tap-drill circles of a sketch.</summary>
    public static Tapping FromCurves(SBezierList curves, double minDiameter = 0, double maxDiameter = double.PositiveInfinity) =>
        new(Drilling.FromCurves(curves, minDiameter, maxDiameter).Holes);

    // ---- settings --------------------------------------------------------------------

    public IReadOnlyList<DrillHole> Holes => _holes;

    public TapMode Mode { get; set; } = TapMode.FloatingHolder;

    /// <summary>Thread pitch (distance per revolution).</summary>
    public double Pitch { get; set; }

    /// <summary>Spindle speed in rpm.</summary>
    public double SpindleSpeed { get; set; }

    /// <summary>A left-hand thread: cut turning M4 (G74).</summary>
    public bool LeftHand { get; set; }

    /// <summary>Top of the material.</summary>
    public double Top { get; set; }

    /// <summary>Depth of the tap's tip, for holes that do not give their own.</summary>
    public double Bottom { get; set; }

    /// <summary>The R plane: the tap starts (and ends) each hole here; by default
    /// <see cref="Top"/> + max(1, 2 × <see cref="Pitch"/>).</summary>
    public double? RetractHeight { get; set; }

    /// <summary>Height at the start and end, and between holes with <see cref="ReturnToSafeHeight"/>.</summary>
    public double SafeHeight { get; set; } = 10.0;

    /// <summary>Between holes return to <see cref="SafeHeight"/> (G98); otherwise to the R plane (G99).</summary>
    public bool ReturnToSafeHeight { get; set; } = true;

    /// <summary>Rigid tapping only: tap in pecks of this depth (null: in one go).</summary>
    public double? PeckDepth { get; set; }

    /// <summary>Floating holder: dwell at the bottom in seconds (P); 0: none.</summary>
    public double DwellTime { get; set; }

    /// <summary>Start the spindle (M3 or M4 with S) at the beginning and stop it (M5) at the end.</summary>
    public bool SpindleCommands { get; set; } = true;

    /// <summary>Order the holes to shorten the travel (as in <see cref="Drilling"/>).</summary>
    public bool OptimizeOrder { get; set; } = true;

    public Vector? StartPoint { get; set; }

    // ---- results ---------------------------------------------------------------------

    /// <summary>The feed per minute: <see cref="Pitch"/> × <see cref="SpindleSpeed"/>.</summary>
    public double Feed => Pitch * SpindleSpeed;

    public double R => RetractHeight ?? Top + Math.Max(1.0, 2 * Pitch);

    public double HoleBottom(DrillHole h) => h.Bottom ?? Bottom;

    /// <summary>The holes in cutting order (after <see cref="Run"/>).</summary>
    public IReadOnlyList<DrillHole> GetOrderedHoles() => _ordered;

    /// <summary>The depths the tap goes to in turn for <paramref name="h"/> (one, or the pecks).</summary>
    public IReadOnlyList<double> PeckDepths(DrillHole h)
    {
        double bottom = HoleBottom(h);
        if (PeckDepth is not double q) return [bottom];
        var d = new List<double>();
        for (double z = R - q; z > bottom + 1e-9; z -= q) d.Add(z);
        d.Add(bottom);
        return d;
    }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and orders the holes.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_holes.Count == 0) throw new InvalidOperationException("no holes");
        if (!(Pitch > 0)) throw new InvalidOperationException("Pitch must be > 0");
        if (!(SpindleSpeed > 0)) throw new InvalidOperationException("SpindleSpeed must be > 0");
        if (!(R > Top)) throw new InvalidOperationException("RetractHeight must be above Top");
        if (!(SafeHeight >= R)) throw new InvalidOperationException("SafeHeight must not be below RetractHeight");
        if (PeckDepth is double q)
        {
            if (!(q > 0)) throw new InvalidOperationException("PeckDepth must be > 0");
            if (Mode == TapMode.FloatingHolder) throw new InvalidOperationException("a floating tap holder cannot peck: use rigid tapping");
        }
        if (!(DwellTime >= 0)) throw new InvalidOperationException("DwellTime must be >= 0");
        foreach (DrillHole h in _holes)
            if (!(HoleBottom(h) < Top)) throw new InvalidOperationException($"hole at ({h.X}, {h.Y}): the bottom must be below Top");
        _ordered = OptimizeOrder ? Drilling.Order(_holes, StartPoint) : _holes.ToList();
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program, with canned cycles (G84 / G74) or G33.1.</summary>
    public Toolpath GetPath()
    {
        if (_ordered.Count == 0) throw new InvalidOperationException("Run() must be called before GetPath()");
        string cycle = LeftHand ? "G74" : "G84";
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"tapping, {Mode}: {_ordered.Count} holes, pitch {Pitch:0.####} {(LeftHand ? "LH" : "RH")}, S{SpindleSpeed:0.#}, F{Feed:0.###}")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        if (SpindleCommands) tp.Add(ToolpathCommand.Code(LeftHand ? "M4" : "M3", SpindleSpeed));

        if (Mode == TapMode.RigidG331)
        {
            bool first = true;
            foreach (DrillHole h in _ordered)
            {
                tp.Add(ToolpathCommand.Rapid(h.X, h.Y));
                if (first || ReturnToSafeHeight) tp.Add(ToolpathCommand.Rapid(z: R));
                first = false;
                foreach (double d in PeckDepths(h)) tp.Add(ToolpathCommand.RigidTap(d, Pitch));
                if (ReturnToSafeHeight) tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
            }
        }
        else
        {
            tp.Add(ToolpathCommand.Code(ReturnToSafeHeight ? "G98" : "G99"));
            if (Mode == TapMode.RigidM29) tp.Add(ToolpathCommand.Code("M29", SpindleSpeed));
            foreach (DrillHole h in _ordered)
            {
                double? q = Mode == TapMode.RigidM29 ? PeckDepth : null;
                double? p = Mode == TapMode.FloatingHolder && DwellTime > 0 ? DwellTime : null;
                tp.Add(ToolpathCommand.Cycle(cycle, h.X, h.Y, HoleBottom(h), R, q, p, Feed));
            }
            tp.Add(ToolpathCommand.Code("G80"));
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        if (SpindleCommands) tp.Add(ToolpathCommand.Code("M5"));
        return tp;
    }
}
