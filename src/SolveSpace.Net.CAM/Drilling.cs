using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>A drilling cycle and the G-code canned cycle it is written as.</summary>
public enum DrillCycle
{
    /// <summary>G81: feed to depth, rapid out.</summary>
    Drill,

    /// <summary>G82: feed to depth, dwell (<see cref="Drilling.DwellTime"/>), rapid out (spot drilling, counterbores).</summary>
    Dwell,

    /// <summary>G83: deep-hole peck drilling, retracting to the R plane after every
    /// <see cref="Drilling.PeckDepth"/> to clear the chips.</summary>
    Peck,

    /// <summary>G73: high-speed peck drilling, backing off a little after every
    /// <see cref="Drilling.PeckDepth"/> to break the chip.</summary>
    ChipBreak,

    /// <summary>G84 (G74 for <see cref="Drilling.LeftHandTap"/>): tapping, feed
    /// <see cref="Drilling.TapPitch"/> × <see cref="Drilling.SpindleSpeed"/>.</summary>
    Tap,

    /// <summary>G85: boring or reaming, feed in and out.</summary>
    Bore,

    /// <summary>G89: boring with a dwell at the bottom, feed out.</summary>
    BoreDwell,
}

/// <summary>A hole to drill.</summary>
/// <param name="X">Centre X.</param>
/// <param name="Y">Centre Y.</param>
/// <param name="Diameter">Hole diameter (0: unknown); used for drill-tip compensation.</param>
/// <param name="Bottom">Depth of this hole (z); <see langword="null"/>: <see cref="Drilling.Bottom"/>.</param>
public sealed record DrillHole(double X, double Y, double Diameter = 0, double? Bottom = null);

/// <summary>
/// Drilling: canned cycles (G81, G82, G83, G73, G84/G74, G85, G89) at a set of holes,
/// visited in a short order, written as canned cycles or expanded into plain moves.
/// </summary>
/// <remarks>
/// <para>Heights: the tool travels between holes at <see cref="SafeHeight"/> (G98,
/// <see cref="ReturnToSafeHeight"/>) or at the retract plane <see cref="RetractHeight"/> (G99,
/// faster, for a flat stock top with nothing in the way), and starts every hole from the
/// retract plane. <see cref="Top"/> is the stock top, <see cref="Bottom"/> the hole depth
/// (z of the drill tip, or of the full diameter with <see cref="TipCompensation"/>).</para>
/// <para>With <see cref="UseCannedCycles"/> off, the cycles are expanded by
/// <see cref="CannedCycles.Expand"/> into G0/G1/G4 moves (and M3/M4/M5 for tapping and G86).</para>
/// </remarks>
/// <example>
/// <code>
/// var drill = Drilling.FromCurves(sketch.ToBeziers(), maxDiameter: 10);
/// drill.Cycle = DrillCycle.Peck;
/// drill.PeckDepth = 3;
/// drill.Top = 0; drill.Bottom = -15;
/// drill.Feed = 150;
/// drill.Run();
/// Toolpath tp = drill.GetPath();
/// </code>
/// </example>
public sealed class Drilling
{
    private readonly List<DrillHole> _holes;
    private List<DrillHole> _ordered = new();

    /// <param name="holes">The holes.</param>
    public Drilling(IEnumerable<DrillHole> holes) { _holes = holes.ToList(); }

    /// <param name="positions">Hole centres (z is ignored).</param>
    public Drilling(IEnumerable<Vector> positions) : this(positions.Select(p => new DrillHole(p.X, p.Y))) { }

    /// <summary>
    /// Holes at the full circles among SolveSpace curves (a circle may be split into arcs,
    /// as <see cref="SBezier.CircleArcs"/> makes it), with diameters in
    /// [<paramref name="minDiameter"/>, <paramref name="maxDiameter"/>]. Other curves are
    /// ignored; circles with the same centre count once (the largest in range).
    /// </summary>
    public static Drilling FromCurves(SBezierList curves, double minDiameter = 0, double maxDiameter = double.PositiveInfinity)
    {
        const double tol = 1e-6;
        // group circular arcs by centre and radius, adding up their angles
        var groups = new List<(Vector c, double r, double sweep)>();
        foreach (SBezier b in curves.L)
        {
            if (!b.IsCircle(Vector.UnitZ, out Vector c, out double r)) continue;
            // a rational quadratic arc spans at most half a circle
            Vector s = b.Start() - c, e = b.Finish() - c;
            double sweep = Math.Abs(Math.Atan2(s.X * e.Y - s.Y * e.X, s.X * e.X + s.Y * e.Y));
            int k = groups.FindIndex(g => (g.c - c).ProjectXy().Magnitude() < tol && Math.Abs(g.r - r) < tol);
            if (k < 0) groups.Add((c, r, sweep));
            else groups[k] = (groups[k].c, groups[k].r, groups[k].sweep + sweep);
        }
        var holes = new List<DrillHole>();
        foreach (var g in groups.Where(g => Math.Abs(g.sweep - 2 * Math.PI) < 1e-6)
                                .Where(g => 2 * g.r >= minDiameter - tol && 2 * g.r <= maxDiameter + tol)
                                .OrderByDescending(g => g.r))
        {
            if (holes.Any(h => Math.Abs(h.X - g.c.X) < tol && Math.Abs(h.Y - g.c.Y) < tol)) continue;
            holes.Add(new DrillHole(g.c.X, g.c.Y, 2 * g.r));
        }
        return new Drilling(holes);
    }

    // ---- settings --------------------------------------------------------------------

    /// <summary>The holes, as given.</summary>
    public IReadOnlyList<DrillHole> Holes => _holes;

    public DrillCycle Cycle { get; set; } = DrillCycle.Drill;

    /// <summary>Top of the stock.</summary>
    public double Top { get; set; }

    /// <summary>Depth (z) of the holes that do not set their own.</summary>
    public double? Bottom { get; set; }

    /// <summary>The R plane: every hole starts and (G99) ends here; by default 1 above <see cref="Top"/>.</summary>
    public double? RetractHeight { get; set; }

    /// <summary>Height for travel between holes with G98, and at the start and end.</summary>
    public double SafeHeight { get; set; } = 10.0;

    /// <summary>G98 (return to <see cref="SafeHeight"/> after every hole, the safe default) or
    /// G99 (stay at the R plane between holes).</summary>
    public bool ReturnToSafeHeight { get; set; } = true;

    /// <summary>Peck increment (Q) of <see cref="DrillCycle.Peck"/> and <see cref="DrillCycle.ChipBreak"/>.</summary>
    public double? PeckDepth { get; set; }

    /// <summary>Dwell at the bottom (P) of <see cref="DrillCycle.Dwell"/> and
    /// <see cref="DrillCycle.BoreDwell"/>; written as given (seconds on LinuxCNC and grbl,
    /// often milliseconds on Fanuc-style controllers).</summary>
    public double DwellTime { get; set; } = 0.5;

    /// <summary>Feed; for tapping by default <see cref="TapPitch"/> × <see cref="SpindleSpeed"/>.</summary>
    public double? Feed { get; set; }

    /// <summary>Thread pitch of <see cref="DrillCycle.Tap"/>.</summary>
    public double? TapPitch { get; set; }

    /// <summary>Spindle speed (rpm), for the tapping feed.</summary>
    public double? SpindleSpeed { get; set; }

    /// <summary>Left-hand thread: G74 instead of G84.</summary>
    public bool LeftHandTap { get; set; }

    /// <summary>The depth is where the full diameter ends: the drill goes deeper by the
    /// length of its point, <c>(D / 2) / tan(TipAngle / 2)</c>.</summary>
    public bool TipCompensation { get; set; }

    /// <summary>Point angle of the drill in degrees (118° for HSS twist drills).</summary>
    public double TipAngle { get; set; } = 118.0;

    /// <summary>Drill diameter for <see cref="TipCompensation"/>; by default each hole's diameter.</summary>
    public double? ToolDiameter { get; set; }

    /// <summary>Visit the holes in a short order (nearest neighbour, then 2-opt), starting
    /// near <see cref="StartPoint"/>; otherwise in the order given.</summary>
    public bool OptimizeOrder { get; set; } = true;

    /// <summary>Where the tool is before the first hole (for the order); by default the first hole.</summary>
    public Vector? StartPoint { get; set; }

    /// <summary>Canned cycles (G81 …) or expanded moves.</summary>
    public bool UseCannedCycles { get; set; } = true;

    /// <summary>Expanded G83: how far above the last depth the drill rapids back down.</summary>
    public double PeckClearance { get; set; } = 0.25;

    /// <summary>Expanded G73: how far the drill backs off after each peck.</summary>
    public double ChipBreakRetract { get; set; } = 0.25;

    // ---- results ---------------------------------------------------------------------

    /// <summary>The holes in machining order (after <see cref="Run"/>).</summary>
    public IReadOnlyList<DrillHole> GetOrderedHoles() => _ordered;

    /// <summary>Length of the XY travel from hole to hole (from <see cref="StartPoint"/>, if set).</summary>
    public double TravelLength => TourLength(_ordered, StartPoint);

    /// <summary>The G-code name of the cycle ("G83", …).</summary>
    public string CycleCode => Cycle switch
    {
        DrillCycle.Drill => "G81",
        DrillCycle.Dwell => "G82",
        DrillCycle.Peck => "G83",
        DrillCycle.ChipBreak => "G73",
        DrillCycle.Tap => LeftHandTap ? "G74" : "G84",
        DrillCycle.Bore => "G85",
        DrillCycle.BoreDwell => "G89",
        _ => throw new ArgumentOutOfRangeException(nameof(Cycle)),
    };

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and orders the holes.</summary>
    /// <exception cref="InvalidOperationException">No depth, or a hole without one.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An invalid setting.</exception>
    public void Run()
    {
        double r = RetractHeight ?? Top + 1;
        if (r < Top) throw new ArgumentOutOfRangeException(nameof(RetractHeight), "the R plane must not be below the stock top");
        if (SafeHeight < r) throw new ArgumentOutOfRangeException(nameof(SafeHeight), "the safe height must not be below the R plane");
        foreach (DrillHole h in _holes)
        {
            double b = h.Bottom ?? Bottom ?? throw new InvalidOperationException("Bottom must be set (or every hole's own)");
            if (b >= Top) throw new ArgumentOutOfRangeException(nameof(Bottom), $"hole at ({h.X}, {h.Y}): bottom {b} is not below the top {Top}");
            if (TipCompensation && !((ToolDiameter ?? h.Diameter) > 0))
                throw new InvalidOperationException("tip compensation needs ToolDiameter or the hole diameters");
        }
        if (Cycle is DrillCycle.Peck or DrillCycle.ChipBreak && !(PeckDepth > 0))
            throw new ArgumentOutOfRangeException(nameof(PeckDepth), "peck cycles need PeckDepth > 0");
        if (Cycle is DrillCycle.Dwell or DrillCycle.BoreDwell && DwellTime < 0)
            throw new ArgumentOutOfRangeException(nameof(DwellTime), "dwell must be >= 0");
        if (Cycle == DrillCycle.Tap && Feed is null && !(TapPitch > 0 && SpindleSpeed > 0))
            throw new InvalidOperationException("tapping needs Feed, or TapPitch and SpindleSpeed");
        if (TipCompensation && !(TipAngle > 0 && TipAngle < 180))
            throw new ArgumentOutOfRangeException(nameof(TipAngle), "tip angle must be between 0 and 180 degrees");

        _ordered = OptimizeOrder ? Order(_holes, StartPoint) : _holes.ToList();
    }

    /// <summary>The depth the tool tip goes to at <paramref name="h"/>.</summary>
    public double TipDepth(DrillHole h)
    {
        double b = h.Bottom ?? Bottom ?? throw new InvalidOperationException("Bottom is not set");
        if (!TipCompensation) return b;
        double d = ToolDiameter ?? h.Diameter;
        return b - d / 2 / Math.Tan(TipAngle * Math.PI / 360);
    }

    /// <summary>The toolpath.</summary>
    public Toolpath GetPath()
    {
        var tp = new Toolpath();
        if (_ordered.Count == 0) return tp;
        double r = RetractHeight ?? Top + 1;
        double? feed = Feed ?? (Cycle == DrillCycle.Tap ? TapPitch * SpindleSpeed : null);
        double? q = Cycle is DrillCycle.Peck or DrillCycle.ChipBreak ? PeckDepth : null;
        double? p = Cycle is DrillCycle.Dwell or DrillCycle.BoreDwell ? DwellTime : null;
        string code = CycleCode;

        tp.Add(ToolpathCommand.FromComment($"{Cycle} {code}, {_ordered.Count} holes"));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        tp.Add(ToolpathCommand.Code(ReturnToSafeHeight ? "G98" : "G99"));
        foreach (DrillHole h in _ordered)
            tp.Add(ToolpathCommand.Cycle(code, h.X, h.Y, TipDepth(h), r, q, p, feed));
        tp.Add(ToolpathCommand.Code("G80"));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return UseCannedCycles ? tp : CannedCycles.Expand(tp, PeckClearance, ChipBreakRetract);
    }

    // ---- order -----------------------------------------------------------------------

    private static double TourLength(IReadOnlyList<DrillHole> holes, Vector? start)
    {
        double len = 0;
        for (int k = 1; k < holes.Count; k++) len += Dist(holes[k - 1], holes[k]);
        if (start is Vector s && holes.Count > 0) len += Math.Sqrt(Sq(holes[0].X - s.X) + Sq(holes[0].Y - s.Y));
        return len;
    }

    private static double Sq(double v) => v * v;
    private static double Dist(DrillHole a, DrillHole b) => Math.Sqrt(Sq(a.X - b.X) + Sq(a.Y - b.Y));

    /// <summary>Nearest neighbour from the start, then 2-opt (an open path from a fixed start).</summary>
    internal static List<DrillHole> Order(List<DrillHole> holes, Vector? start)
    {
        int n = holes.Count;
        if (n < 3 && start is null) return holes.ToList();
        var left = new List<DrillHole>(holes);
        var tour = new List<DrillHole>(n);
        double cx = start?.X ?? holes[0].X, cy = start?.Y ?? holes[0].Y;
        while (left.Count > 0)
        {
            int bi = 0;
            double bd = double.PositiveInfinity;
            for (int k = 0; k < left.Count; k++)
            {
                double d = Sq(left[k].X - cx) + Sq(left[k].Y - cy);
                if (d < bd) { bd = d; bi = k; }
            }
            tour.Add(left[bi]);
            cx = left[bi].X; cy = left[bi].Y;
            left.RemoveAt(bi);
        }
        if (n > 3000) return tour;  // 2-opt is O(n^2) per sweep

        // 2-opt on the open path; with a start point it is node -1, fixed
        var sx = start?.X ?? tour[0].X;
        var sy = start?.Y ?? tour[0].Y;
        double P(int k, out double y) { if (k < 0) { y = sy; return sx; } y = tour[k].Y; return tour[k].X; }
        double D(int a, int b)
        {
            double ax = P(a, out double ay), bx = P(b, out double by);
            return Math.Sqrt(Sq(ax - bx) + Sq(ay - by));
        }
        int first = start is null ? 0 : -1;
        bool improved = true;
        for (int sweep = 0; improved && sweep < 100; sweep++)
        {
            improved = false;
            for (int i = first; i < n - 2; i++)
            {
                for (int j = i + 2; j < n; j++)
                {
                    // reverse tour[i+1 .. j]: edges (i, i+1) and (j, j+1) become (i, j) and (i+1, j+1)
                    double before = D(i, i + 1) + (j + 1 < n ? D(j, j + 1) : 0);
                    double after = D(i, j) + (j + 1 < n ? D(i + 1, j + 1) : 0);
                    if (after < before - 1e-12)
                    {
                        tour.Reverse(i + 1, j - i);
                        improved = true;
                    }
                }
            }
        }
        return tour;
    }
}
