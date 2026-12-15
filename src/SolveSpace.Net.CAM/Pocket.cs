using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>Clearing pattern of a <see cref="Pocket"/>.</summary>
public enum PocketPattern
{
    /// <summary>Contour-parallel rings, machined from the inside out; the last ring of every
    /// area follows the walls.</summary>
    Offset,

    /// <summary>Parallel lines (see <see cref="Pocket.Angle"/>), followed by a finishing ring
    /// along the walls if <see cref="Pocket.FinishingPass"/> is set.</summary>
    Zigzag,
}

/// <summary>One cutting move sequence of a pocket layer.</summary>
/// <param name="Points">The points (z = 0; the layer height is applied in the toolpath).</param>
/// <param name="Closed">A closed ring: the tool returns to the first point.</param>
/// <param name="DirectLink">The tool moves straight (G1) from the end of the previous pass
/// to the start of this one, at cutting depth, without cutting into a wall; otherwise it
/// retracts and plunges again.</param>
public sealed record PocketPass(IReadOnlyList<Vector> Points, bool Closed, bool DirectLink);

/// <summary>
/// 2.5D pocketing: clears the area inside a planar region (outer contours and islands,
/// even–odd rule) down to one or more depths with a flat-bottom cutter.
/// </summary>
/// <remarks>
/// The tool centre stays at least <c>radius + allowance</c> from every wall and island. Inward
/// offsets come from a <see cref="RegionDistanceField"/>, so rings that split, merge around
/// islands or vanish are handled. All depths use the same XY passes.
/// </remarks>
/// <example>
/// <code>
/// var pocket = new Pocket(region);          // SPolygon: outer contour(s) + islands
/// pocket.SetCutter(new CylCutter(6, 20));
/// pocket.Stepover = 2.5;
/// pocket.SetDepths(top: 0, bottom: -8, stepdown: 2);
/// pocket.Run();
/// Toolpath tp = pocket.GetPath();
/// </code>
/// </example>
public sealed class Pocket
{
    private readonly SPolygon _region;
    private MillingCutter? _cutter;
    private List<double> _levels = new();
    private RegionDistanceField? _field;
    private List<PocketPass> _passes = new();

    /// <param name="region">The area to clear, in the XY plane. Contours may run in any
    /// direction and need not repeat their first point.</param>
    public Pocket(SPolygon region) { _region = region; }

    /// <summary>A pocket bounded by closed SolveSpace curves (outer loops and islands), made
    /// piecewise linear with <paramref name="chordTol"/> (0: the global
    /// <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not form closed loops.</exception>
    public static Pocket FromCurves(SBezierList curves, double chordTol = 0)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        var sbl = new SBezierList(curves.L.Select(c => c.Clone()));
        SBezierLoopSet sbls = SBezierLoopSet.From(sbl, new SPolygon(), chordTol, out bool allClosed, out SEdge? errorAt);
        if (!allClosed) throw new ArgumentException($"Curves do not form closed loops; open at {errorAt}.");
        return new Pocket(sbls.MakePwl(chordTol));
    }

    // ---- settings --------------------------------------------------------------------

    /// <summary>The region.</summary>
    public SPolygon Region => _region;

    /// <summary>The cutter; its radius keeps the tool off the walls.</summary>
    public MillingCutter? Cutter => _cutter;

    /// <summary>Distance between passes; by default 40 % of the cutter diameter. At most
    /// the cutter diameter.</summary>
    public double? Stepover { get; set; }

    public PocketPattern Pattern { get; set; } = PocketPattern.Offset;

    /// <summary>Direction of the zigzag lines in degrees from the X axis.</summary>
    public double Angle { get; set; }

    /// <summary>Material left on the walls and islands (radial stock to leave).</summary>
    public double Allowance { get; set; }

    /// <summary>Climb milling for a clockwise (right-hand) spindle: walls on the right of
    /// the direction of travel. <see langword="false"/>: conventional milling.</summary>
    public bool Climb { get; set; } = true;

    /// <summary>Zigzag only: a final ring along the walls (and islands).</summary>
    public bool FinishingPass { get; set; } = true;

    /// <summary>Grid spacing of the offset computation; by default stepover / 8 (at most
    /// 0.5). Smaller values resolve narrower features.</summary>
    public double? Resolution { get; set; }

    /// <summary>Tolerance for removing nearly collinear points from rings.</summary>
    public double SimplifyTolerance { get; set; } = 1e-4;

    /// <summary>Longest link made at cutting depth; by default twice the cutter diameter.
    /// Longer links (and any link that would cut into a wall) retract instead.</summary>
    public double? MaxLinkDistance { get; set; }

    /// <summary>Retract height.</summary>
    public double SafeHeight { get; set; } = 10.0;

    /// <summary>Horizontal feed; <see langword="null"/> writes no F word.</summary>
    public double? Feed { get; set; }

    /// <summary>Plunge feed, by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    /// <summary>The depths (z of the tool tip) to clear, in order.</summary>
    public void SetLevels(IEnumerable<double> levels) => _levels = levels.ToList();

    /// <summary>Depths from just below <paramref name="top"/> down to
    /// <paramref name="bottom"/> every <paramref name="stepdown"/> (see
    /// <see cref="CamOperations.ZLevels"/>).</summary>
    public void SetDepths(double top, double bottom, double stepdown) =>
        _levels = CamOperations.ZLevels(top, bottom, stepdown);

    public IReadOnlyList<double> GetLevels() => _levels;

    // ---- run -------------------------------------------------------------------------

    /// <summary>Computes the passes.</summary>
    /// <exception cref="InvalidOperationException">No cutter or no depths.</exception>
    /// <exception cref="ArgumentOutOfRangeException">Invalid stepover or allowance.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        if (_levels.Count == 0) throw new InvalidOperationException("SetDepths() or SetLevels() must be called before Run()");
        double r = _cutter.GetRadius();
        double step = Stepover ?? 0.4 * _cutter.GetDiameter();
        if (!(step > 0) || step > 2 * r + 1e-12)
            throw new ArgumentOutOfRangeException(nameof(Stepover), "stepover must be > 0 and at most the cutter diameter");
        if (Allowance < 0) throw new ArgumentOutOfRangeException(nameof(Allowance), "allowance must be >= 0");
        double res = Resolution ?? Math.Clamp(step / 8.0, 1e-3, 0.5);
        _field = new RegionDistanceField(_region, res);
        double d0 = r + Allowance;
        _passes = Pattern == PocketPattern.Offset ? OffsetPasses(d0, step, r) : ZigzagPasses(d0, step);
    }

    /// <summary>The passes of one layer, in machining order (z = 0).</summary>
    public IReadOnlyList<PocketPass> GetPasses() => _passes;

    /// <summary>The distance field of the last run.</summary>
    public RegionDistanceField? GetField() => _field;

    /// <summary>The toolpath: every pass at every depth.</summary>
    public Toolpath GetPath()
    {
        var tp = new Toolpath();
        double? plunge = PlungeFeed ?? Feed;
        foreach (double z in _levels)
        {
            bool first = true;
            foreach (PocketPass pass in _passes)
            {
                Vector s = pass.Points[0].WithZ(z);
                if (first || !pass.DirectLink)
                {
                    tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
                    tp.Add(ToolpathCommand.Rapid(s.X, s.Y));
                    tp.Add(ToolpathCommand.Linear(s, plunge));
                }
                else
                {
                    tp.Add(ToolpathCommand.Linear(s, Feed));
                }
                first = false;
                IEnumerable<Vector> seq = pass.Points.Skip(1);
                if (pass.Closed) seq = seq.Append(pass.Points[0]);
                foreach (Vector p in seq) tp.Add(ToolpathCommand.Linear(p.WithZ(z), Feed));
            }
        }
        if (tp.Count > 0) tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }

    // ---- offset pattern --------------------------------------------------------------

    private sealed class Ring
    {
        public List<Vector> Points = new();
        public bool Outer;        // the free (machinable) side is inside the ring
        public double Area;       // |area|
        public SContour Contour = new();
    }

    private sealed class Component
    {
        public Ring Outer = null!;
        public List<Ring> Holes = new();
        public List<Component> Children = new();
    }

    private List<Ring> RingsAt(double level)
    {
        var rings = new List<Ring>();
        foreach (var (pts, outer) in OffsetRings.Oriented(_field!, level, Climb, SimplifyTolerance))
        {
            var ring = new Ring { Points = pts, Outer = outer };
            foreach (Vector p in ring.Points) ring.Contour.AddPoint(p);
            ring.Contour.AddPoint(ring.Points[0]);
            ring.Area = Math.Abs(ring.Contour.SignedAreaProjdToNormal(Vector.UnitZ));
            rings.Add(ring);
        }
        return rings;
    }

    private static bool Contains(Ring outer, Vector p) =>
        outer.Contour.ContainsPointProjdToNormal(Vector.UnitZ, p);

    private List<Component> Components(List<Ring> rings)
    {
        var comps = rings.Where(r => r.Outer).OrderBy(r => r.Area).Select(r => new Component { Outer = r }).ToList();
        foreach (Ring hole in rings.Where(r => !r.Outer))
        {
            Component? owner = comps.FirstOrDefault(c => c.Outer.Area > hole.Area && Contains(c.Outer, hole.Points[0]));
            owner?.Holes.Add(hole);
        }
        return comps;
    }

    private List<PocketPass> OffsetPasses(double d0, double step, double r)
    {
        // levels: the wall ring at d0, then every stepover inwards; if the centre of the
        // widest area is more than one radius inside the last ring, one more ring there
        var levels = new List<double>();
        double max = _field!.MaxDistance;
        for (double d = d0; d < max - 1e-9; d += step) levels.Add(d);
        if (levels.Count > 0 && max - levels[^1] > r * 0.9)
            levels.Add(Math.Max(levels[^1] + 1e-6, max - 0.5 * r));

        // components per level, each linked to the component of the previous level containing it
        List<Component>? prev = null;
        List<Component> roots = new();
        foreach (double level in levels)
        {
            List<Component> comps = Components(RingsAt(level));
            if (comps.Count == 0) break;
            if (prev is null)
            {
                roots = comps;
            }
            else
            {
                foreach (Component c in comps)
                {
                    Component? parent = prev.FirstOrDefault(p => p.Outer.Area >= c.Outer.Area &&
                                                                 Contains(p.Outer, c.Outer.Points[0]));
                    parent?.Children.Add(c);
                }
            }
            prev = comps;
        }

        // inside out: the children of a component first, then its own rings
        var passes = new List<PocketPass>();
        Vector? pos = null;
        void Machine(Component c)
        {
            foreach (Component child in Greedy(c.Children, x => x.Outer.Points, () => pos)) Machine(child);
            var rings = new List<Ring> { c.Outer };
            rings.AddRange(c.Holes);
            foreach (Ring ring in Greedy(rings, x => x.Points, () => pos)) AddRing(ring.Points);
        }
        void AddRing(List<Vector> pts)
        {
            List<Vector> rotated = pos is Vector p0 ? RotateToNearest(pts, p0) : pts;
            bool direct = pos is Vector p1 && LinkOk(p1, rotated[0], d0);
            passes.Add(new PocketPass(rotated, true, direct));
            pos = rotated[0];
        }
        foreach (Component root in Greedy(roots, x => x.Outer.Points, () => pos)) Machine(root);
        return passes;
    }

    /// <summary>Orders items by their nearest point to the current tool position, which
    /// is read again for every item (it moves while the items are machined).</summary>
    private static IEnumerable<T> Greedy<T>(List<T> items, Func<T, List<Vector>> points, Func<Vector?> current)
    {
        var left = new List<T>(items);
        while (left.Count > 0)
        {
            int best = 0;
            if (current() is Vector p)
            {
                double bd = double.PositiveInfinity;
                for (int k = 0; k < left.Count; k++)
                {
                    double d = points(left[k]).Min(q => VectorOps.XyDistance(q, p));
                    if (d < bd) { bd = d; best = k; }
                }
            }
            T item = left[best];
            left.RemoveAt(best);
            yield return item;
        }
    }

    private static List<Vector> RotateToNearest(List<Vector> pts, Vector p) => OffsetRings.RotateToNearest(pts, p);

    private bool LinkOk(Vector a, Vector b, double d0)
    {
        double maxLink = MaxLinkDistance ?? 2.0 * _cutter!.GetDiameter();
        if (VectorOps.XyDistance(a, b) > maxLink) return false;
        return _field!.SegmentClear(a.ProjectXy(), b.ProjectXy(), d0 - 1e-6);
    }

    // ---- zigzag pattern --------------------------------------------------------------

    private List<PocketPass> ZigzagPasses(double d0, double step)
    {
        var passes = new List<PocketPass>();
        if (d0 >= _field!.MaxDistance) return passes;
        SPolygon inner = _field.OffsetPolygon(d0, 0.0, SimplifyTolerance);
        var lines = Patterns.ZigzagLines(inner, step, Angle).Select(l => new List<Vector> { l.Start, l.End }).ToList();

        Vector? pos = null;
        // greedy: the nearest end of the remaining lines, reversing a line if needed
        while (lines.Count > 0)
        {
            int best = 0;
            bool reverse = false;
            if (pos is Vector p)
            {
                double bd = double.PositiveInfinity;
                for (int k = 0; k < lines.Count; k++)
                {
                    double ds = VectorOps.XyDistance(lines[k][0], p), de = VectorOps.XyDistance(lines[k][1], p);
                    if (ds < bd) { bd = ds; best = k; reverse = false; }
                    if (de < bd) { bd = de; best = k; reverse = true; }
                }
            }
            List<Vector> line = lines[best];
            lines.RemoveAt(best);
            if (reverse) line.Reverse();
            bool direct = pos is Vector p1 && LinkOk(p1, line[0], d0);
            passes.Add(new PocketPass(line, false, direct));
            pos = line[1];
        }

        if (FinishingPass)
        {
            List<Ring> rings = RingsAt(d0);
            foreach (Ring ring in Greedy(rings, x => x.Points, () => pos))
            {
                List<Vector> rotated = pos is Vector p0 ? RotateToNearest(ring.Points, p0) : ring.Points;
                bool direct = pos is Vector p1 && LinkOk(p1, rotated[0], d0);
                passes.Add(new PocketPass(rotated, true, direct));
                pos = rotated[0];
            }
        }
        return passes;
    }
}

/// <summary>Offset rings of a <see cref="RegionDistanceField"/>, oriented for milling.</summary>
internal static class OffsetRings
{
    /// <summary>The rings at <paramref name="level"/>. Each runs with the walls on its right
    /// for climb milling (on its left otherwise); <c>Outer</c>: the free (machinable) side
    /// is inside the ring.</summary>
    public static List<(List<Vector> Points, bool Outer)> Oriented(RegionDistanceField field, double level,
                                                                  bool climb, double simplifyTolerance)
    {
        var rings = new List<(List<Vector>, bool)>();
        foreach (List<Vector> loop in field.Contours(level, 0.0, simplifyTolerance))
        {
            bool freeLeft = FreeOnLeft(field, loop);
            bool ccw = ToolpathBuilder.IsCounterClockwise(loop);
            // climb: walls (material) on the right, i.e. the free side on the left
            if (freeLeft != climb) loop.Reverse();
            rings.Add((loop, freeLeft == ccw));
        }
        return rings;
    }

    /// <summary>Is the side where the distance grows on the left of the loop's direction?
    /// Tested at the middle of the longest segment.</summary>
    private static bool FreeOnLeft(RegionDistanceField field, List<Vector> loop)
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
        double delta = Math.Min(field.Resolution * 0.25, bestLen * 0.25);
        return field.Distance(m + left * delta) > field.Distance(m - left * delta);
    }

    /// <summary>The closed loop <paramref name="pts"/> started at its point nearest to
    /// <paramref name="p"/>.</summary>
    public static List<Vector> RotateToNearest(List<Vector> pts, Vector p)
    {
        int best = 0;
        double bd = double.PositiveInfinity;
        for (int k = 0; k < pts.Count; k++)
        {
            double d = VectorOps.XyDistance(pts[k], p);
            if (d < bd) { bd = d; best = k; }
        }
        return pts.Skip(best).Concat(pts.Take(best)).ToList();
    }
}
