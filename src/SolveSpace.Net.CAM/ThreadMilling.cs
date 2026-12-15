using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// Thread milling: internal or external threads cut with a thread mill on helical
/// interpolation (G2/G3 with Z), with tangential arc lead-in and lead-out, radial passes,
/// and single-profile or multi-tooth tools.
/// </summary>
/// <remarks>
/// <para>Per turn round the axis the tool advances one <see cref="Pitch"/> along it: up
/// while turning counter-clockwise for a right-hand thread. Climb milling (material on the
/// right of the cutting edge) turns counter-clockwise inside a hole and clockwise round a
/// stud, so a right-hand internal thread is climb-milled bottom up and a right-hand external
/// one top down; the other cases follow from <see cref="RightHand"/> and <see cref="Climb"/>.</para>
/// <para>Heights are of the (lowest) tooth's profile centre: the thread is formed from
/// <see cref="Bottom"/> up to <see cref="Top"/>. The toolpath gives the tool tip, which is
/// <see cref="ToothOffset"/> lower.</para>
/// <para>Internal threads need a hole of the minor diameter (pre-drilled at least to the
/// bottom); the tool moves to the hole's axis and down inside it, then arcs out onto the
/// thread. External threads need room round the stud: the tool comes down beside it, at
/// least one thread depth outside the major diameter.</para>
/// </remarks>
/// <example>
/// <code>
/// var tm = new ThreadMilling([new Vector(20, 10, 0)]) { MajorDiameter = 10, Pitch = 1.5 };  // M10
/// tm.SetCutter(new CylCutter(6, 20));
/// tm.Top = 0; tm.Bottom = -12;
/// tm.Feed = 300;
/// tm.Run();
/// Toolpath tp = tm.GetPath();
/// </code>
/// </example>
public sealed class ThreadMilling
{
    private readonly List<Vector> _centres;
    private MillingCutter? _cutter;
    private List<double> _radii = new();
    private List<(double z0, double turns)> _segments = new();
    private double _r;

    /// <param name="centres">Axes of the threads (z is ignored); all get the same thread.</param>
    public ThreadMilling(IEnumerable<Vector> centres) { _centres = centres.Select(c => c.WithZ(0)).ToList(); }

    /// <summary>Threads in the holes found by <see cref="Drilling.FromCurves"/> or given as <see cref="DrillHole"/>s.</summary>
    public static ThreadMilling FromHoles(IEnumerable<DrillHole> holes) =>
        new(holes.Select(h => new Vector(h.X, h.Y, 0)));

    // ---- settings --------------------------------------------------------------------

    /// <summary>The thread axes.</summary>
    public IReadOnlyList<Vector> Centres => _centres;

    /// <summary>An internal thread (in a hole); otherwise external (on a stud).</summary>
    public bool Internal { get; set; } = true;

    /// <summary>Nominal (major) diameter, e.g. 10 for M10.</summary>
    public double MajorDiameter { get; set; }

    /// <summary>Thread pitch.</summary>
    public double Pitch { get; set; }

    /// <summary>Minor diameter; by default the ISO metric one: <c>D - 1.082532 P</c> for
    /// internal threads (the drill size), <c>d - 1.226869 P</c> for external ones.</summary>
    public double? MinorDiameter { get; set; }

    public bool RightHand { get; set; } = true;

    /// <summary>Climb milling for a clockwise spindle.</summary>
    public bool Climb { get; set; } = true;

    /// <summary>Top of the thread (z of the tooth profile centre).</summary>
    public double Top { get; set; }

    /// <summary>Bottom of the thread.</summary>
    public double? Bottom { get; set; }

    /// <summary>Height of the (lowest) tooth's profile centre above the tool tip.</summary>
    public double ToothOffset { get; set; }

    /// <summary>Number of thread teeth on the tool, one pitch apart (1: single profile).
    /// A multi-tooth tool cuts that many pitches per turn.</summary>
    public int Teeth { get; set; } = 1;

    /// <summary>Number of radial passes from the minor to the major diameter (internal)
    /// or from the major to the minor one (external).</summary>
    public int RadialPasses { get; set; } = 1;

    /// <summary>A last pass at the final diameter again (spring pass).</summary>
    public bool SpringPass { get; set; }

    /// <summary>Retract height.</summary>
    public double SafeHeight { get; set; } = 10.0;

    /// <summary>Rapid moves bring the tool tip down to this height above <see cref="Top"/>
    /// (taken as the stock top); below it the tool moves at <see cref="PlungeFeed"/>.</summary>
    public double RapidClearance { get; set; } = 1.0;

    /// <summary>Feed; at the cutting edge if <see cref="FeedAtCuttingEdge"/>.</summary>
    public double? Feed { get; set; }

    /// <summary>Feed for moving down inside the hole or beside the stud; by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    /// <summary><see cref="Feed"/> is the speed of the cutting edge: the tool centre runs
    /// on a smaller (internal) or larger (external) circle, so its feed is scaled.</summary>
    public bool FeedAtCuttingEdge { get; set; } = true;

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    // ---- results ---------------------------------------------------------------------

    /// <summary>Radius of the tool centre's circle in each radial pass (the last is the full depth).</summary>
    public IReadOnlyList<double> GetPassRadii() => _radii;

    /// <summary>The helixes of one radial pass: start height of the lowest tooth and turns.</summary>
    public IReadOnlyList<(double Z0, double Turns)> GetHelixes() => _segments;

    /// <summary>The minor diameter used.</summary>
    public double Minor => MinorDiameter ?? (Internal ? MajorDiameter - 1.082532 * Pitch : MajorDiameter - 1.226869 * Pitch);

    /// <summary>Turning counter-clockwise (G3) seen from +Z.</summary>
    public bool CounterClockwise => Internal == Climb;

    /// <summary>The tool moves up along the thread (bottom up).</summary>
    public bool BottomUp => CounterClockwise == RightHand;

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and plans the passes.</summary>
    /// <exception cref="InvalidOperationException">No cutter or no bottom.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An invalid setting.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        double bottom = Bottom ?? throw new InvalidOperationException("Bottom must be set");
        if (!(Pitch > 0)) throw new ArgumentOutOfRangeException(nameof(Pitch), "pitch must be > 0");
        if (!(MajorDiameter > 0)) throw new ArgumentOutOfRangeException(nameof(MajorDiameter), "major diameter must be > 0");
        double minor = Minor;
        if (!(minor > 0 && minor < MajorDiameter))
            throw new ArgumentOutOfRangeException(nameof(MinorDiameter), "the minor diameter must be between 0 and the major diameter");
        if (!(bottom < Top)) throw new ArgumentOutOfRangeException(nameof(Bottom), "bottom must be below top");
        if (Teeth < 1) throw new ArgumentOutOfRangeException(nameof(Teeth), "teeth must be >= 1");
        if (RadialPasses < 1) throw new ArgumentOutOfRangeException(nameof(RadialPasses), "radial passes must be >= 1");
        _r = _cutter.GetRadius();
        if (Internal && !(2 * _r < minor))
            throw new ArgumentOutOfRangeException(nameof(MinorDiameter), "the tool must be smaller than the minor diameter (the pre-drilled hole)");
        if (SafeHeight < Top + RapidClearance)
            throw new ArgumentOutOfRangeException(nameof(SafeHeight), "the safe height must be above the top plus the clearance");

        // tool centre radii: the cutting edge goes from the minor to the major diameter
        // (internal) or from the major to the minor one (external)
        double start = Internal ? minor / 2 - _r : MajorDiameter / 2 + _r;
        double final = Internal ? MajorDiameter / 2 - _r : minor / 2 + _r;
        _radii = new List<double>();
        for (int k = 1; k <= RadialPasses; k++) _radii.Add(start + (final - start) * k / RadialPasses);
        if (SpringPass) _radii.Add(final);

        // helixes: one over the whole length for a single profile; one turn per tooth
        // length for a multi-tooth tool
        double length = Top - bottom;
        _segments = new List<(double, double)>();
        if (Teeth == 1)
        {
            _segments.Add((bottom, length / Pitch));
        }
        else
        {
            double span = Teeth * Pitch;
            int steps = Math.Max(1, (int)Math.Ceiling(length / span - 1e-9));
            for (int k = 0; k < steps; k++) _segments.Add((bottom + k * span, 1.0));
        }
        if (!BottomUp) _segments.Reverse();
    }

    // ---- toolpath ----------------------------------------------------------------------

    /// <summary>The toolpath: every radial pass of every helix at every thread.</summary>
    public Toolpath GetPath()
    {
        var tp = new Toolpath();
        if (_radii.Count == 0) return tp;
        double? plunge = PlungeFeed ?? Feed;
        double approach = Top + RapidClearance;   // tool tip above the stock top
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"{(Internal ? "internal" : "external")} thread D{MajorDiameter} P{Pitch} {(RightHand ? "RH" : "LH")}, ") +
            $"{(CounterClockwise ? "G3" : "G2")} {(BottomUp ? "bottom up" : "top down")}"));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        foreach (Vector c in _centres)
        {
            foreach (double rc in _radii)
                foreach (var (z0, turns) in _segments)
                    Helix(tp, c, rc, z0, turns, approach, plunge);
            tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        }
        return tp;
    }

    /// <summary>The feed on the tool centre's circle of radius <paramref name="rc"/>.</summary>
    public double? CentreFeed(double rc)
    {
        if (Feed is not double f || !FeedAtCuttingEdge) return Feed;
        double edge = Internal ? rc + _r : rc - _r;
        return edge > 1e-12 ? f * rc / edge : f;
    }

    private void Helix(Toolpath tp, Vector c, double rc, double z0, double turns, double approach, double? plunge)
    {
        bool ccw = CounterClockwise;
        double sense = ccw ? 1 : -1;
        double up = BottomUp ? 1 : -1;
        // the lowest tooth runs from zs to ze; the toolpath gives the tool tip
        double zs = (BottomUp ? z0 : z0 + turns * Pitch) - ToothOffset;
        double ze = zs + up * turns * Pitch;
        double? feed = CentreFeed(rc);
        double a0 = 0;                                     // the helix starts on +X
        Vector P(double ang, double radius, double z) => new(c.X + radius * Math.Cos(ang), c.Y + radius * Math.Sin(ang), z);

        Vector p0 = P(a0, rc, zs);
        Vector u0 = new(Math.Cos(a0), Math.Sin(a0), 0);
        Vector t0 = new(-sense * Math.Sin(a0), sense * Math.Cos(a0), 0);   // direction of travel at p0

        if (Internal)
        {
            // down the axis, then a half circle from the axis out onto the thread circle
            tp.Add(ToolpathCommand.Rapid(c.X, c.Y));
            tp.Add(ToolpathCommand.Rapid(z: approach));
            tp.Add(ToolpathCommand.Linear(c.WithZ(zs), plunge));
            tp.Add(ToolpathCommand.Arc(c.WithZ(zs), p0, c + u0 * (rc / 2), ccw, feed));
        }
        else
        {
            // down beside the stud, then a quarter circle (the other way round) onto the thread
            double rl = _r + Math.Abs(MajorDiameter - Minor) / 2 + 0.1 * _r;
            Vector q = p0 + u0 * rl;
            Vector s = q - t0 * rl;
            tp.Add(ToolpathCommand.Rapid(s.X, s.Y));
            tp.Add(ToolpathCommand.Rapid(z: approach));
            tp.Add(ToolpathCommand.Linear(s.WithZ(zs), plunge));
            tp.Add(ToolpathCommand.Arc(s.WithZ(zs), p0, q, !ccw, feed));
        }

        // the helix, in half turns (and a remainder)
        double total = turns * 2 * Math.PI;
        int halves = Math.Max(1, (int)Math.Ceiling(turns * 2 - 1e-9));
        Vector cur = p0;
        for (int k = 1; k <= halves; k++)
        {
            double f = Math.Min(1.0, k * Math.PI / total);
            Vector next = P(a0 + sense * total * f, rc, zs + (ze - zs) * f);
            tp.Add(ToolpathCommand.Arc(cur, next, c, ccw, feed));
            cur = next;
        }

        // lead out, mirrored
        double ae = a0 + sense * total;
        Vector ue = new(Math.Cos(ae), Math.Sin(ae), 0);
        Vector te = new(-sense * Math.Sin(ae), sense * Math.Cos(ae), 0);
        if (Internal)
        {
            tp.Add(ToolpathCommand.Arc(cur, c.WithZ(ze), c + ue * (rc / 2), ccw, feed));
            tp.Add(ToolpathCommand.Rapid(z: approach));
        }
        else
        {
            double rl = _r + Math.Abs(MajorDiameter - Minor) / 2 + 0.1 * _r;
            Vector q = cur.WithZ(0) + ue * rl;
            Vector e = q + te * rl;
            tp.Add(ToolpathCommand.Arc(cur, e.WithZ(ze), q, !ccw, feed));
            tp.Add(ToolpathCommand.Rapid(z: approach));
        }
    }
}
