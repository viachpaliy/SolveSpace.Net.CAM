using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>
/// Trochoidal slotting: a slot wider than the cutter along a centre line, cut with loops
/// round a centre that advances along the line (a trochoid), so the cutter takes a narrow
/// cut on part of each loop instead of a full-width slot.
/// </summary>
/// <remarks>
/// <para>The slot is the centre line widened by <c>Width / 2</c> on both sides, with round
/// ends (sharp inside corners, round outside corners). The tool centre circles at the loop
/// radius <c>R = Width / 2 - radius - allowance</c> while the circle's centre moves along
/// the line by <see cref="Stepover"/> per turn; the loops turn counter-clockwise for climb
/// milling. Every tool position, and every chord between them, stays within R of the
/// centre line (corners of the line are sampled), so the walls are never cut into.</para>
/// <para>The slot starts with a helix of radius R at the start of the line. An open slot
/// ends with a full turn at its end. A finishing ring along the walls (from
/// <see cref="RegionDistanceField.AroundPaths"/>) removes the scallops between loops.
/// All depths use the same XY path.</para>
/// </remarks>
/// <example>
/// <code>
/// var slot = new TrochoidalSlot([new Vector(0, 0, 0), new Vector(60, 0, 0), new Vector(60, 30, 0)]);
/// slot.SetCutter(new CylCutter(6, 20));
/// slot.Width = 10;          // loop radius 10 / 2 - 3 = 2
/// slot.Stepover = 0.6;      // advance per loop
/// slot.SetDepths(top: 0, bottom: -10, stepdown: 5);
/// slot.Run();
/// Toolpath tp = slot.GetPath();
/// </code>
/// </example>
public sealed class TrochoidalSlot
{
    private readonly List<Point2d> _line;
    private readonly double[] _cum;   // length along the line up to each point
    private MillingCutter? _cutter;
    private List<double> _levels = new();
    private List<Vector> _trochoid = new();
    private List<List<Vector>> _rings = new();
    private RegionDistanceField? _field;
    private double _loopRadius;

    /// <param name="centreLine">The centre line in the XY plane (z is ignored); closed if
    /// its last point repeats the first.</param>
    /// <exception cref="ArgumentException">Fewer than two distinct points.</exception>
    public TrochoidalSlot(IEnumerable<Vector> centreLine)
    {
        _line = new List<Point2d>();
        foreach (Vector v in centreLine)
        {
            Point2d p = v.ProjectXy();
            if (_line.Count == 0 || _line[^1].DistanceTo(p) > 1e-9) _line.Add(p);
        }
        if (_line.Count < 2) throw new ArgumentException("the centre line needs two distinct points", nameof(centreLine));
        _cum = new double[_line.Count];
        for (int k = 1; k < _line.Count; k++) _cum[k] = _cum[k - 1] + _line[k - 1].DistanceTo(_line[k]);
        IsClosed = _line.Count > 2 && _line[0].DistanceTo(_line[^1]) <= 1e-9;
        if (IsClosed) _line[^1] = _line[0];
    }

    /// <summary>A slot along SolveSpace curves joined end to end (in order, either
    /// direction), made piecewise linear with <paramref name="chordTol"/> (0: the global
    /// <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not join up.</exception>
    public static TrochoidalSlot FromCurves(SBezierList curves, double chordTol = 0)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        const double tol = 1e-6;
        var pts = new List<Vector>();
        for (int i = 0; i < curves.L.Count; i++)
        {
            List<Vector> pw = curves.L[i].MakePwl(chordTol);
            if (i == 0) { pts.AddRange(pw); continue; }
            bool Near(Vector u, Vector v) => (u - v).Magnitude() <= tol;
            // the first curve may run the other way
            if (i == 1 && !Near(pts[^1], pw[0]) && !Near(pts[^1], pw[^1]) && (Near(pts[0], pw[0]) || Near(pts[0], pw[^1])))
                pts.Reverse();
            if (Near(pts[^1], pw[^1]) && !Near(pts[^1], pw[0])) pw.Reverse();
            if (!Near(pts[^1], pw[0])) throw new ArgumentException($"the curves do not join up at {pts[^1]}", nameof(curves));
            pts.AddRange(pw.Skip(1));
        }
        return new TrochoidalSlot(pts);
    }

    // ---- settings --------------------------------------------------------------------

    /// <summary>The centre line (z = 0).</summary>
    public IReadOnlyList<Vector> CentreLine => _line.Select(p => p.ToVector(0)).ToList();

    /// <summary>The centre line is a closed loop (a ring-shaped slot).</summary>
    public bool IsClosed { get; }

    /// <summary>Length of the centre line.</summary>
    public double Length => _cum[^1];

    public MillingCutter? Cutter => _cutter;

    /// <summary>Width of the slot; more than the cutter diameter plus twice the allowance
    /// (typically 1.3 to 2 diameters).</summary>
    public double Width { get; set; }

    /// <summary>Advance along the centre line per loop; by default 10 % of the cutter
    /// diameter. At most the cutter radius.</summary>
    public double? Stepover { get; set; }

    /// <summary>Material left on the walls.</summary>
    public double Allowance { get; set; }

    /// <summary>Climb milling for a clockwise spindle: loops and helix counter-clockwise,
    /// walls on the right of the finishing ring.</summary>
    public bool Climb { get; set; } = true;

    /// <summary>A final ring along the walls at every depth.</summary>
    public bool FinishingPass { get; set; } = true;

    /// <summary>Largest deviation of the loops' chords from true circles.</summary>
    public double ChordTolerance { get; set; } = 0.005;

    /// <summary>Ramp angle of the entry helix in degrees.</summary>
    public double HelixRampAngle { get; set; } = 3.0;

    /// <summary>Top of the stock: the first helix starts here. Set by <see cref="SetDepths"/>.</summary>
    public double Top { get; set; }

    /// <summary>Retract height.</summary>
    public double SafeHeight { get; set; } = 10.0;

    /// <summary>Rapid moves go down to this height above the previous depth.</summary>
    public double RapidClearance { get; set; } = 1.0;

    /// <summary>Horizontal feed; <see langword="null"/> writes no F word.</summary>
    public double? Feed { get; set; }

    /// <summary>Plunge and ramp feed, by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    /// <summary>The depths (z of the tool tip) to cut, in order.</summary>
    public void SetLevels(IEnumerable<double> levels) => _levels = levels.ToList();

    /// <summary>Depths from just below <paramref name="top"/> down to
    /// <paramref name="bottom"/> every <paramref name="stepdown"/>; also sets <see cref="Top"/>.</summary>
    public void SetDepths(double top, double bottom, double stepdown)
    {
        _levels = CamOperations.ZLevels(top, bottom, stepdown);
        Top = top;
    }

    public IReadOnlyList<double> GetLevels() => _levels;

    // ---- results ---------------------------------------------------------------------

    /// <summary>The loop radius R of the last run: how far the tool centre goes from the
    /// centre line.</summary>
    public double LoopRadius => _loopRadius;

    /// <summary>The trochoid of one layer (z = 0), starting where the entry helix ends.</summary>
    public IReadOnlyList<Vector> GetTrochoid() => _trochoid;

    /// <summary>The finishing rings (closed, first point not repeated; z = 0): one for an
    /// open slot, the outer and the inner wall for a closed one.</summary>
    public IReadOnlyList<IReadOnlyList<Vector>> GetFinishingRings() => _rings;

    /// <summary>The distance field around the centre line used for the finishing rings.</summary>
    public RegionDistanceField? GetField() => _field;

    // ---- run -------------------------------------------------------------------------

    /// <summary>Computes the trochoid and the finishing rings.</summary>
    /// <exception cref="InvalidOperationException">No cutter or no depths.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An invalid setting.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        if (_levels.Count == 0) throw new InvalidOperationException("SetDepths() or SetLevels() must be called before Run()");
        double r = _cutter.GetRadius();
        if (Allowance < 0) throw new ArgumentOutOfRangeException(nameof(Allowance), "allowance must be >= 0");
        double rl = Width / 2 - r - Allowance;
        if (!(rl > 1e-6))
            throw new ArgumentOutOfRangeException(nameof(Width), "the slot must be wider than the cutter diameter plus twice the allowance");
        double advance = Stepover ?? 0.2 * r;
        if (!(advance > 0) || advance > r + 1e-12)
            throw new ArgumentOutOfRangeException(nameof(Stepover), "stepover must be > 0 and at most the cutter radius");
        if (!(ChordTolerance > 0)) throw new ArgumentOutOfRangeException(nameof(ChordTolerance), "chord tolerance must be > 0");
        if (!(HelixRampAngle > 0 && HelixRampAngle < 90))
            throw new ArgumentOutOfRangeException(nameof(HelixRampAngle), "ramp angle must be between 0 and 90 degrees");
        _loopRadius = rl;

        _trochoid = Trochoid(rl, advance);
        _rings = new List<List<Vector>>();
        _field = RegionDistanceField.AroundPaths([CentreLine], rl, Math.Clamp(Math.Min(rl, r) / 6, 1e-3, 0.5));
        if (FinishingPass) _rings = Rings(rl);
    }

    /// <summary>The point at length <paramref name="s"/> along the centre line, and the
    /// direction there.</summary>
    private Point2d At(double s, out Point2d tangent)
    {
        int k = Array.BinarySearch(_cum, s);
        if (k < 0) k = ~k - 1;
        k = Math.Clamp(k, 0, _line.Count - 2);
        Point2d a = _line[k], d = _line[k + 1] - a;
        double len = _cum[k + 1] - _cum[k];
        tangent = d * (1 / len);
        return a + d * Math.Clamp((s - _cum[k]) / len, 0, 1);
    }

    private List<Vector> Trochoid(double rl, double advance)
    {
        double total = Length;
        int loops = Math.Max(1, (int)Math.Ceiling(total / advance - 1e-9));
        double a = total / loops;                 // advance actually used
        double dir = Climb ? 1 : -1;              // counter-clockwise for climb
        double dTheta = ChordTolerance >= rl ? Math.PI / 12 : Math.Min(Math.PI / 12, 2 * Math.Acos(1 - ChordTolerance / rl));
        At(0, out Point2d t0);
        double theta0 = Math.Atan2(-t0.Y, -t0.X); // start at the back of the first circle

        // loop angles: uniform, plus the corners of the centre line (so that the centre of
        // the circle never cuts a corner between two samples)
        double span = 2 * Math.PI * loops;
        int m = (int)Math.Ceiling(span / dTheta);
        var phis = new List<double>(m + _line.Count);
        for (int k = 0; k <= m; k++) phis.Add(span * k / m);
        for (int k = 1; k + 1 < _line.Count; k++) phis.Add(2 * Math.PI * _cum[k] / a);
        phis.Sort();

        var pts = new List<Vector>(phis.Count + 64);
        double last = double.NegativeInfinity;
        foreach (double phi in phis)
        {
            if (phi - last < 1e-12) continue;
            last = phi;
            Point2d c = At(Math.Min(total, a * phi / (2 * Math.PI)), out _);
            double ang = theta0 + dir * phi;
            pts.Add(new Vector(c.X + rl * Math.Cos(ang), c.Y + rl * Math.Sin(ang), 0));
        }

        // closing turn at the end: at least one full turn round the end point, ending where
        // the finishing ring passes (open: the apex of the end cap; closed: outwards at the
        // start corner)
        Point2d ce = At(total, out Point2d t1);
        double target = IsClosed ? OutwardAtStart() : Math.Atan2(t1.Y, t1.X);
        double now = theta0 + dir * span;
        double extra = 2 * Math.PI + Mod(dir * (target - now), 2 * Math.PI);
        int n = Math.Max(1, (int)Math.Ceiling(extra / dTheta));
        for (int k = 1; k <= n; k++)
        {
            double ang = now + dir * extra * k / n;
            pts.Add(new Vector(ce.X + rl * Math.Cos(ang), ce.Y + rl * Math.Sin(ang), 0));
        }
        return pts;
    }

    private static double Mod(double x, double m) => ((x % m) + m) % m;

    /// <summary>Closed centre line: the direction away from the enclosed area at the first
    /// point (bisector of the corner, or the normal on a straight run).</summary>
    private double OutwardAtStart()
    {
        double area = 0;
        for (int k = 0; k + 1 < _line.Count; k++) area += _line[k].X * _line[k + 1].Y - _line[k + 1].X * _line[k].Y;
        Point2d tin = (_line[0] - _line[^2]).WithMagnitude(1), tout = (_line[1] - _line[0]).WithMagnitude(1);
        // right-hand normals point outwards for a counter-clockwise loop
        double sign = area > 0 ? 1 : -1;
        var nin = new Point2d(tin.Y * sign, -tin.X * sign);
        var nout = new Point2d(tout.Y * sign, -tout.X * sign);
        Point2d bis = nin + nout;
        if (bis.MagSquared() < 1e-18) bis = nout;
        return Math.Atan2(bis.Y, bis.X);
    }

    private List<List<Vector>> Rings(double rl)
    {
        RegionDistanceField f = _field!;
        var rings = new List<List<Vector>>();
        foreach (List<Vector> loop in f.Contours(rl, 0.0, simplifyTolerance: 1e-9, chordTolerance: ChordTolerance))
        {
            // climb: the walls (outside) on the right, i.e. the slot on the left
            if (SlotOnLeft(f, loop) != Climb) loop.Reverse();
            rings.Add(loop);
        }
        // from the end of the trochoid: the nearest ring first, each started at its point
        // nearest to the tool
        Vector pos = _trochoid[^1];
        var ordered = new List<List<Vector>>();
        while (rings.Count > 0)
        {
            int bi = Enumerable.Range(0, rings.Count).MinBy(k => rings[k].Min(q => VectorOps.XyDistance(q, pos)));
            List<Vector> ring = StartNearest(rings[bi], pos);
            rings.RemoveAt(bi);
            ordered.Add(ring);
            pos = ring[0];
        }
        return ordered;
    }

    /// <summary>The closed ring started at its point nearest to <paramref name="p"/>
    /// (inserted if it lies inside a segment).</summary>
    internal static List<Vector> StartNearest(List<Vector> ring, Vector p)
    {
        int best = 0;
        double bd = double.PositiveInfinity, bt = 0;
        for (int k = 0; k < ring.Count; k++)
        {
            Vector a = ring[k], d = ring[(k + 1) % ring.Count] - a;
            double dd = d.X * d.X + d.Y * d.Y;
            double t = dd > 0 ? Math.Clamp(((p.X - a.X) * d.X + (p.Y - a.Y) * d.Y) / dd, 0, 1) : 0;
            double dist = VectorOps.XyDistance(a + d * t, p);
            if (dist < bd) { bd = dist; best = k; bt = t; }
        }
        var output = new List<Vector>(ring.Count + 1);
        Vector q = ring[best] + (ring[(best + 1) % ring.Count] - ring[best]) * bt;
        int first = best + 1;
        if (bt <= 1e-12) first = best;
        else if (bt < 1 - 1e-12) output.Add(q);
        for (int k = 0; k < ring.Count; k++) output.Add(ring[(first + k) % ring.Count]);
        return output;
    }

    internal static bool SlotOnLeft(RegionDistanceField f, List<Vector> loop)
    {
        int best = 0;
        double bestLen = -1;
        for (int k = 0; k < loop.Count; k++)
        {
            double len = VectorOps.XyDistance(loop[k], loop[(k + 1) % loop.Count]);
            if (len > bestLen) { bestLen = len; best = k; }
        }
        Point2d a = loop[best].ProjectXy(), b = loop[(best + 1) % loop.Count].ProjectXy();
        Point2d m = (a + b) * 0.5;
        Point2d left = new Point2d(-(b - a).Y, (b - a).X).WithMagnitude(1);
        double delta = Math.Min(f.Resolution * 0.25, bestLen * 0.25);
        return f.Distance(m + left * delta) < f.Distance(m - left * delta);
    }

    // ---- toolpath ----------------------------------------------------------------------

    /// <summary>The toolpath: at every depth the helix, the trochoid and the finishing rings.</summary>
    public Toolpath GetPath()
    {
        var tp = new Toolpath();
        if (_trochoid.Count == 0) return tp;
        double? plunge = PlungeFeed ?? Feed;
        Vector centre = _line[0].ToVector(0);
        Vector start = _trochoid[0];
        double above = Top;
        foreach (double z in _levels)
        {
            double approach = Math.Min(SafeHeight, above + RapidClearance);
            tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
            tp.Add(ToolpathCommand.Rapid(start.X, start.Y));
            tp.Add(ToolpathCommand.Rapid(z: approach));
            Ramps.Helix(tp, centre, start, above, z, Climb, HelixRampAngle, plunge, Feed);
            foreach (Vector p in _trochoid.Skip(1)) tp.Add(ToolpathCommand.Linear(p.WithZ(z), Feed));
            Vector pos = _trochoid[^1];
            foreach (List<Vector> ring in _rings)
            {
                Vector s = ring[0].WithZ(z);
                // straight on where the ring starts at the tool (within the chord tolerance:
                // the move stays inside the slot); otherwise lift and plunge into the cut slot
                if (VectorOps.XyDistance(pos, s) <= ChordTolerance)
                {
                    tp.Add(ToolpathCommand.Linear(s, Feed));
                }
                else
                {
                    tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
                    tp.Add(ToolpathCommand.Rapid(s.X, s.Y));
                    tp.Add(ToolpathCommand.Rapid(z: approach));
                    tp.Add(ToolpathCommand.Linear(s, plunge));
                }
                foreach (Vector p in ring.Skip(1).Append(ring[0])) tp.Add(ToolpathCommand.Linear(p.WithZ(z), Feed));
                pos = ring[0];
            }
            above = z;
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}
