using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>One cutting move sequence of a <see cref="RestMachining"/>.</summary>
/// <param name="Points">The points (z = 0).</param>
/// <param name="Closed">A whole ring: the tool returns to the first point.</param>
/// <param name="Offset">Distance of the tool centre from the walls (the ring it lies on).</param>
/// <param name="Area">Index of the area of rest material it clears.</param>
/// <param name="ClearStart">The tool can go straight down at the first point (it touches no
/// rest material there); otherwise it ramps in.</param>
public sealed record RestPass(IReadOnlyList<Vector> Points, bool Closed, double Offset, int Area, bool ClearStart);

/// <summary>
/// Rest machining of a 2.5D pocket: clears with a smaller tool only the material that a
/// larger one left, in inside corners and in channels too narrow for it.
/// </summary>
/// <remarks>
/// <para>The previous tool is taken to have cleared everything it could reach: its centre
/// could go wherever it is at least its radius plus <see cref="PreviousAllowance"/> from the
/// walls, and it cut everything within its radius of there (to the same depths). Both are
/// worked out exactly from distance fields, not on a grid.</para>
/// <para>The new tool follows its own offset rings (at its radius plus
/// <see cref="Allowance"/> from the walls, and every <see cref="Stepover"/> further in),
/// but only where its disc reaches rest material, extended by <see cref="LeadLength"/> into
/// cleared space at both ends. Each area of rest material is finished before the next, from
/// the inside out; the tool goes down in cleared space where it can, and otherwise ramps
/// in along the pass.</para>
/// </remarks>
/// <example>
/// <code>
/// var rest = new RestMachining(pocketRegion) { PreviousToolDiameter = 10 };
/// rest.SetCutter(new CylCutter(3, 15));
/// rest.Top = 0; rest.Bottom = -8; rest.StepDown = 2;
/// rest.Feed = 600;
/// rest.Run();
/// Toolpath tp = rest.GetPath();
/// </code>
/// </example>
public sealed class RestMachining
{
    private readonly SPolygon _region;
    private MillingCutter? _cutter;
    private RegionDistanceField? _field;
    private RegionDistanceField? _prev;   // the previous tool's centre area
    private double _prevR;
    private List<RestPass> _passes = new();
    private List<double> _levels = new();

    /// <param name="region">The pocket (outer contours and islands, even–odd), in the XY plane.</param>
    public RestMachining(SPolygon region) { _region = region; }

    /// <summary>Rest machining of the pocket bounded by closed SolveSpace curves, made
    /// piecewise linear with <paramref name="chordTol"/> (0: <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not form closed loops.</exception>
    public static RestMachining FromCurves(SBezierList curves, double chordTol = 0)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        var sbl = new SBezierList(curves.L.Select(c => c.Clone()));
        SBezierLoopSet sbls = SBezierLoopSet.From(sbl, new SPolygon(), chordTol, out bool allClosed, out SEdge? errorAt);
        if (!allClosed) throw new ArgumentException($"Curves do not form closed loops; open at {errorAt}.");
        return new RestMachining(sbls.MakePwl(chordTol));
    }

    // ---- settings --------------------------------------------------------------------

    public SPolygon Region => _region;

    /// <summary>The new (smaller) tool.</summary>
    public MillingCutter? Cutter => _cutter;

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    /// <summary>Diameter of the tool that machined the pocket before.</summary>
    public double PreviousToolDiameter { get; set; }

    /// <summary>Material the previous operation left on the walls.</summary>
    public double PreviousAllowance { get; set; }

    /// <summary>Material this operation leaves on the walls.</summary>
    public double Allowance { get; set; }

    /// <summary>Distance between the rings; by default 40 % of the diameter. At most the radius.</summary>
    public double? Stepover { get; set; }

    /// <summary>Rest material thinner than this is ignored.</summary>
    public double MinRestThickness { get; set; } = 0.01;

    /// <summary>How far each pass runs on through cleared space before and after the rest
    /// material; by default the cutter radius.</summary>
    public double? LeadLength { get; set; }

    /// <summary>Angle in degrees of the ramp where a pass starts in material.</summary>
    public double RampAngle { get; set; } = 3.0;

    /// <summary>Climb milling for a clockwise spindle (walls on the right).</summary>
    public bool Climb { get; set; } = true;

    public double Top { get; set; }

    public double Bottom { get; set; }

    /// <summary>Largest depth per level; null: the full depth at once.</summary>
    public double? StepDown { get; set; }

    /// <summary>Largest deviation of the rings' chords from the true offsets.</summary>
    public double ChordTolerance { get; set; } = 0.002;

    /// <summary>Grid spacing of the distance fields; by default from the cutter and the size.</summary>
    public double? Resolution { get; set; }

    public double SafeHeight { get; set; } = 10.0;

    /// <summary>The tool rapids down to this much above <see cref="Top"/> before feeding down.</summary>
    public double RapidClearance { get; set; } = 1.0;

    public double? Feed { get; set; }

    public double? PlungeFeed { get; set; }

    // ---- results ---------------------------------------------------------------------

    /// <summary>The passes in cutting order (after <see cref="Run"/>).</summary>
    public IReadOnlyList<RestPass> GetPasses() => _passes;

    /// <summary>The depth levels, from the top down.</summary>
    public IReadOnlyList<double> GetLevels() => _levels;

    /// <summary>Number of separate areas of rest material that the new tool reaches.</summary>
    public int AreaCount { get; private set; }

    /// <summary>Total length of the passes (one level).</summary>
    public double PassLength => _passes.Sum(p => Len(p.Points, p.Closed));

    /// <summary>True if the previous tool, ideally, cut the point (at least to the walls'
    /// allowance) (after <see cref="Run"/>).</summary>
    public bool CutBefore(Point2d p)
    {
        if (_prev is null) return false;
        double d = _prev.Distance(p);
        if (d <= _prevR) return true;
        return _prev.SignedDistance(p) > 0;
    }

    private static double Len(IReadOnlyList<Vector> p, bool closed)
    {
        double l = 0;
        for (int i = 0; i + 1 < p.Count; i++) l += VectorOps.XyDistance(p[i], p[i + 1]);
        if (closed && p.Count > 1) l += VectorOps.XyDistance(p[^1], p[0]);
        return l;
    }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Finds the rest material and the passes.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        double r = _cutter.Radius;
        _prevR = PreviousToolDiameter / 2;
        if (!(_prevR > r)) throw new InvalidOperationException("PreviousToolDiameter must be larger than the cutter diameter");
        if (!(Top > Bottom)) throw new InvalidOperationException("Top must be above Bottom");
        if (StepDown is double sd && !(sd > 0)) throw new InvalidOperationException("StepDown must be > 0");
        double s = Stepover ?? 0.8 * r;
        if (!(s > 0 && s <= r + 1e-12)) throw new InvalidOperationException("Stepover must be in (0, cutter radius]");
        if (!(Allowance >= 0 && PreviousAllowance >= 0)) throw new InvalidOperationException("allowances must be >= 0");
        if (!(MinRestThickness > 0)) throw new InvalidOperationException("MinRestThickness must be > 0");
        if (!(RampAngle > 0 && RampAngle <= 90)) throw new InvalidOperationException("RampAngle must be in (0, 90]");
        double lead = LeadLength ?? r;

        int nl = StepDown is double step ? Math.Max(1, (int)Math.Ceiling((Top - Bottom) / step - 1e-9)) : 1;
        _levels = Enumerable.Range(1, nl).Select(k => k == nl ? Bottom : Top - (Top - Bottom) * k / nl).ToList();

        double xmin = double.PositiveInfinity, ymin = double.PositiveInfinity, xmax = double.NegativeInfinity, ymax = double.NegativeInfinity;
        foreach (SContour c in _region.L)
            foreach (Vector p in c.Points)
            {
                xmin = Math.Min(xmin, p.X); xmax = Math.Max(xmax, p.X);
                ymin = Math.Min(ymin, p.Y); ymax = Math.Max(ymax, p.Y);
            }
        if (double.IsInfinity(xmin)) throw new InvalidOperationException("the region is empty");
        double size = Math.Max(xmax - xmin, ymax - ymin);
        double h = Resolution ?? Math.Max(Math.Min(r / 6, size / 400), size / 4000);
        _field = new RegionDistanceField(_region, h);

        // the previous tool's centre area, as a polygon with its own distance field
        double prevLevel = _prevR + PreviousAllowance;
        _prev = null;
        if (prevLevel < _field.MaxDistance)
        {
            var prevPoly = new SPolygon { Normal = Vector.UnitZ };
            foreach (List<Vector> loop in _field.Contours(prevLevel, 0, 1e-5, ChordTolerance))
            {
                SContour c = prevPoly.AddEmptyContour();
                foreach (Vector p in loop) c.AddPoint(p);
                c.AddPoint(loop[0]);
            }
            if (prevPoly.L.Count > 0) _prev = new RegionDistanceField(prevPoly, h);
        }

        // rest material within reach of the tool at c: a point of its disc the previous tool missed
        const int dirs = 48;
        bool Useful(Point2d c)
        {
            for (int k = 0; k < dirs; k++)
            {
                double a = 2 * Math.PI * k / dirs;
                var q = new Point2d(c.X + r * Math.Cos(a), c.Y + r * Math.Sin(a));
                if (_prev is null || _prev.Distance(q) > _prevR + MinRestThickness && _prev.SignedDistance(q) <= 0)
                    return true;
            }
            return false;
        }

        // ring levels, as in offset pocketing
        double d0 = r + Allowance, max = _field.MaxDistance;
        var levels = new List<double>();
        for (double d = d0; d < max - 1e-9; d += s) levels.Add(d);
        if (levels.Count > 0 && max - levels[^1] > r * 0.9) levels.Add(Math.Max(levels[^1] + 1e-6, max - 0.5 * r));

        var pieces = new List<(List<Vector> pts, bool closed, double level, bool clear)>();
        double sample = Math.Min(r / 4, Math.Max(h, 1e-3));
        foreach (double level in levels)
        {
            foreach ((List<Vector> ring0, _) in OffsetRings.Oriented(_field, level, Climb, 1e-5))
            {
                if (ring0.Count < 3) continue;
                // dense points along the ring, with their arc lengths
                var pts = new List<Vector>();
                for (int i = 0; i < ring0.Count; i++)
                {
                    Vector a = ring0[i], b = ring0[(i + 1) % ring0.Count];
                    int n = Math.Max(1, (int)Math.Ceiling(VectorOps.XyDistance(a, b) / sample));
                    for (int j = 0; j < n; j++) pts.Add(a + (b - a) * ((double)j / n));
                }
                int m = pts.Count;
                var cum = new double[m + 1];
                for (int i = 0; i < m; i++) cum[i + 1] = cum[i] + VectorOps.XyDistance(pts[i], pts[(i + 1) % m]);
                double L = cum[m];
                bool[] useful = new bool[m];
                Parallel.For(0, m, i => useful[i] = Useful(pts[i].ProjectXy()));
                if (!useful.Any(u => u)) continue;
                bool[] keep = new bool[m];
                if (useful.All(u => u) || 2 * lead >= L) keep = Enumerable.Repeat(true, m).ToArray();
                else
                {
                    // grow each useful point by the lead length both ways round the ring
                    var on = Enumerable.Range(0, m).Where(i => useful[i]).ToList();
                    for (int i = 0; i < m; i++)
                    {
                        foreach (int j in on)
                        {
                            double dd = Math.Abs(cum[i] - cum[j]);
                            if (Math.Min(dd, L - dd) <= lead + 1e-12) { keep[i] = true; break; }
                        }
                    }
                }
                if (keep.All(k => k))
                {
                    // a whole ring: start where it is clear, if anywhere
                    int start = Array.FindIndex(useful, u => !u);
                    if (start < 0) start = 0;
                    var ring = pts.Skip(start).Concat(pts.Take(start)).ToList();
                    pieces.Add((ring, true, level, !useful[start]));
                    continue;
                }
                // the runs of kept points, as open passes
                int first = Array.FindIndex(keep, k => !k);
                for (int o = 1; o <= m; o++)
                {
                    int i = (first + o) % m;
                    if (!keep[i] || keep[(i - 1 + m) % m]) continue;
                    var run = new List<Vector>();
                    int j = i;
                    while (keep[j]) { run.Add(pts[j]); j = (j + 1) % m; }
                    run.Add(pts[j]);   // through to the first point not kept
                    if (run.Count >= 2) pieces.Add((run, false, level, !Useful(run[0].ProjectXy())));
                }
            }
        }

        // areas of rest material: pieces that overlap (their tool discs touch) share an area
        int np = pieces.Count;
        var parent = Enumerable.Range(0, np).ToArray();
        int Find(int x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
        var boxes = pieces.Select(p => (x0: p.pts.Min(q => q.X) - r, y0: p.pts.Min(q => q.Y) - r,
                                         x1: p.pts.Max(q => q.X) + r, y1: p.pts.Max(q => q.Y) + r)).ToList();
        for (int a = 0; a < np; a++)
            for (int b = a + 1; b < np; b++)
            {
                if (boxes[a].x0 > boxes[b].x1 || boxes[b].x0 > boxes[a].x1 || boxes[a].y0 > boxes[b].y1 || boxes[b].y0 > boxes[a].y1) continue;
                if (Find(a) == Find(b)) continue;
                if (Near(pieces[a].pts, pieces[b].pts, s + 1e-6)) parent[Find(a)] = Find(b);
            }
        var groups = Enumerable.Range(0, np).GroupBy(Find).Select(g => g.ToList()).ToList();
        AreaCount = groups.Count;

        // areas nearest first; in each, from the inside out, nearest first
        var result = new List<RestPass>();
        Point2d pos = new(0, 0);
        var left = groups.Select((g, i) => (g, i)).ToList();
        int areaIndex = 0;
        while (left.Count > 0)
        {
            int bi = 0;
            double bd = double.PositiveInfinity;
            for (int i = 0; i < left.Count; i++)
                foreach (int p in left[i].g)
                {
                    double d = pos.DistanceTo(pieces[p].pts[0].ProjectXy());
                    if (d < bd) { bd = d; bi = i; }
                }
            List<int> g = left[bi].g;
            left.RemoveAt(bi);
            foreach (var lvl in g.GroupBy(p => pieces[p].level).OrderByDescending(x => x.Key))
            {
                var rem = lvl.ToList();
                while (rem.Count > 0)
                {
                    int k = rem.OrderBy(p => pos.DistanceTo(pieces[p].pts[0].ProjectXy())).First();
                    rem.Remove(k);
                    var pc = pieces[k];
                    result.Add(new RestPass(pc.pts, pc.closed, pc.level, areaIndex, pc.clear));
                    pos = (pc.closed ? pc.pts[0] : pc.pts[^1]).ProjectXy();
                }
            }
            areaIndex++;
        }
        _passes = result;
    }

    private static bool Near(List<Vector> a, List<Vector> b, double dist)
    {
        double d2 = dist * dist;
        foreach (Vector p in a)
            foreach (Vector q in b)
                if (Numeric.Square(p.X - q.X) + Numeric.Square(p.Y - q.Y) <= d2) return true;
        return false;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    public Toolpath GetPath()
    {
        if (_field is null) throw new InvalidOperationException("Run() must be called before GetPath()");
        double clear = Top + RapidClearance;
        double? plunge = PlungeFeed ?? Feed;
        double slope = Math.Tan(RampAngle * Math.PI / 180);
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"rest machining after a {PreviousToolDiameter:0.###} tool: {_passes.Count} passes in {AreaCount} areas, {_levels.Count} levels")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;
        foreach (RestPass pass in _passes)
        {
            var pts = pass.Closed ? pass.Points.Append(pass.Points[0]).ToList() : pass.Points.ToList();
            for (int k = 0; k < _levels.Count; k++)
            {
                double z = _levels[k], zFrom = k == 0 ? Top : _levels[k - 1];
                tp.Add(ToolpathCommand.Rapid(pts[0].X, pts[0].Y));
                if (first) tp.Add(ToolpathCommand.Rapid(z: clear));
                first = false;
                if (pass.ClearStart) tp.Add(ToolpathCommand.Linear(pts[0].WithZ(z), plunge));
                else
                {
                    tp.Add(ToolpathCommand.Linear(pts[0].WithZ(zFrom), plunge));
                    bool f = true;
                    foreach (Vector p in Ramp(pts, zFrom, z, slope))
                    {
                        tp.Add(ToolpathCommand.Linear(p, f ? Feed : null));
                        f = false;
                    }
                }
                for (int i = 1; i < pts.Count; i++) tp.Add(ToolpathCommand.Linear(pts[i].WithZ(z), i == 1 ? Feed : null));
                tp.Add(ToolpathCommand.Rapid(z: clear));
            }
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }

    // down from zFrom to z, back and forth along the start of the pass, ending at its start
    internal static IEnumerable<Vector> Ramp(List<Vector> pts, double zFrom, double z, double slope)
    {
        double need = (zFrom - z) / slope;
        // the stretch used: half the ramp, or the whole pass if shorter
        var cum = new List<double> { 0 };
        for (int i = 1; i < pts.Count; i++) cum.Add(cum[^1] + VectorOps.XyDistance(pts[i - 1], pts[i]));
        double span = Math.Min(need / 2, cum[^1]);
        if (span <= 1e-9) { yield return pts[0].WithZ(z); yield break; }
        int trips = Math.Max(1, (int)Math.Ceiling(need / (2 * span) - 1e-9));
        double total = 2 * span * trips, done = 0;
        Vector At(double sArc)
        {
            int i = cum.BinarySearch(sArc);
            if (i < 0) i = ~i - 1;
            i = Math.Clamp(i, 0, pts.Count - 2);
            double t = cum[i + 1] > cum[i] ? (sArc - cum[i]) / (cum[i + 1] - cum[i]) : 0;
            return pts[i] + (pts[i + 1] - pts[i]) * t;
        }
        var stops = cum.Where(c => c > 1e-12 && c < span - 1e-12).Append(span).ToList();
        for (int t = 0; t < trips; t++)
        {
            foreach (double sArc in stops)
            {
                yield return At(sArc).WithZ(zFrom - (zFrom - z) * (done + sArc) / total);
            }
            done += span;
            foreach (double sArc in stops.Take(stops.Count - 1).Reverse().Append(0.0))
                yield return At(sArc).WithZ(zFrom - (zFrom - z) * (done + span - sArc) / total);
            done += span;
        }
    }
}
