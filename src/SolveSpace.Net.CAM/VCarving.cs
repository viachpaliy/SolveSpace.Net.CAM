using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>One cutting pass of a <see cref="VCarving"/>.</summary>
/// <param name="Points">Tool tip positions at full depth (absolute z).</param>
/// <param name="Closed">A closed ring: the tool returns to the first point.</param>
/// <param name="Flat">A ring of the flat bottom at <see cref="VCarving.MaxDepth"/>; otherwise
/// a pass along the medial axis.</param>
public sealed record VCarvePass(IReadOnlyList<Vector> Points, bool Closed, bool Flat);

/// <summary>
/// V-carving: a V-bit (<see cref="ConeCutter"/>) carves a filled region (letters, logos)
/// with sloped walls that rise to the outline, and sharp inside corners.
/// </summary>
/// <remarks>
/// <para>At a point at distance <c>d</c> from the outline the tool tip goes down to
/// <c>d / tan α</c> (α the half angle): the cone then touches the outline exactly at the top
/// and never cuts outside it. Run along the medial axis (the centre lines, with branches into
/// the corners) this carves the whole region to its V-shape; the axis is traced from a
/// <see cref="RegionDistanceField"/>, and straight moves between its points are split where
/// they would cut deeper than allowed by more than <see cref="Tolerance"/>.</para>
/// <para>Where the region is wider than <c>2·MaxDepth·tan α</c> the carving is limited to
/// <see cref="MaxDepth"/>: the walls are cut by a ring at distance <c>MaxDepth·tan α</c>
/// and the flat bottom by rings every <see cref="Stepover"/>, leaving ridges of
/// <c>Stepover / (2·tan α)</c>.</para>
/// <para>Branches of the medial axis to convex corners whose sides turn by less than
/// <see cref="MinCornerAngle"/> are left out (they would cut little); near a corner such
/// as of a flattened curve this leaves at most <c>(1 − cos(angle/2))</c> times the branch
/// length uncut.</para>
/// </remarks>
/// <example>
/// <code>
/// var vc = VCarving.FromCurves(letters);            // closed outlines (holes: even–odd)
/// vc.SetCutter(new ConeCutter(6, Math.PI / 4));     // 90° V-bit
/// vc.Top = 0; vc.MaxDepth = 2;
/// vc.Feed = 600;
/// vc.Run();
/// Toolpath tp = vc.GetPath();
/// </code>
/// </example>
public sealed class VCarving
{
    private readonly SPolygon _region;
    private ConeCutter? _cutter;
    private RegionDistanceField? _field;
    private List<VCarvePass> _passes = new();
    private List<double> _levels = new();

    /// <param name="region">The area to carve, in the XY plane (outer contours and holes, even–odd).</param>
    public VCarving(SPolygon region) { _region = region; }

    /// <summary>V-carving of the area bounded by closed SolveSpace curves, made piecewise
    /// linear with <paramref name="chordTol"/> (0: <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not form closed loops.</exception>
    public static VCarving FromCurves(SBezierList curves, double chordTol = 0)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        var sbl = new SBezierList(curves.L.Select(c => c.Clone()));
        SBezierLoopSet sbls = SBezierLoopSet.From(sbl, new SPolygon(), chordTol, out bool allClosed, out SEdge? errorAt);
        if (!allClosed) throw new ArgumentException($"Curves do not form closed loops; open at {errorAt}.");
        return new VCarving(sbls.MakePwl(chordTol));
    }

    // ---- settings --------------------------------------------------------------------

    public SPolygon Region => _region;

    /// <summary>The V-bit.</summary>
    public ConeCutter? Cutter => _cutter;

    /// <exception cref="ArgumentException">The cutter is not a <see cref="ConeCutter"/>.</exception>
    public void SetCutter(MillingCutter cutter) =>
        _cutter = cutter as ConeCutter ?? throw new ArgumentException("V-carving needs a ConeCutter (V-bit)", nameof(cutter));

    /// <summary>Half angle of the V-bit in radians.</summary>
    public double HalfAngle => _cutter?.Angle ?? throw new InvalidOperationException("no cutter");

    /// <summary>Top of the material.</summary>
    public double Top { get; set; }

    /// <summary>Deepest cut below <see cref="Top"/>; by default the height of the cone
    /// (where the bit reaches its full diameter). At most that height.</summary>
    public double? MaxDepth { get; set; }

    /// <summary>Distance between the rings of a flat bottom; by default a quarter of the
    /// cutter radius.</summary>
    public double? Stepover { get; set; }

    /// <summary>Largest depth per pass; null: the full depth in one pass.</summary>
    public double? StepDown { get; set; }

    /// <summary>Grid spacing of the distance field; by default the smaller of 1/20 of the
    /// cutter radius and 1/1000 of the size of the region.</summary>
    public double? Resolution { get; set; }

    /// <summary>Corners whose sides turn by less than this (degrees) get no branch of the
    /// medial axis.</summary>
    public double MinCornerAngle { get; set; } = 20.0;

    /// <summary>How much deeper than the ideal V a straight move may cut between two points.</summary>
    public double Tolerance { get; set; } = 0.002;

    /// <summary>Climb milling for the flat-bottom rings (walls on the right).</summary>
    public bool Climb { get; set; } = true;

    /// <summary>Order the passes nearest first; otherwise flat rings (from the walls inwards)
    /// and then the axis.</summary>
    public bool OptimizeOrder { get; set; } = true;

    public Vector StartPoint { get; set; } = Vector.Zero;

    /// <summary>Height for moves between passes; by default 1 above <see cref="Top"/>.</summary>
    public double? RetractHeight { get; set; }

    public double SafeHeight { get; set; } = 10.0;

    public double? Feed { get; set; }

    /// <summary>Feed for going down into the material; by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>The depth actually used: <see cref="MaxDepth"/> or the cone height.</summary>
    public double EffectiveMaxDepth => MaxDepth ?? (_cutter is null ? 0 : ConeHeight(_cutter));

    private static double ConeHeight(ConeCutter c) => c.Radius / Math.Tan(c.Angle);

    /// <summary>The distance field of the region (after <see cref="Run"/>).</summary>
    public RegionDistanceField? Field => _field;

    /// <summary>Depth (below <see cref="Top"/>, ≥ 0) of the ideal V-carving at <paramref name="p"/>.</summary>
    public double TargetDepth(Point2d p)
    {
        if (_field is null) throw new InvalidOperationException("Run() must be called first");
        double d = _field.Distance(p);
        if (d < 4 * _field.Resolution) d = Math.Max(0, _field.SignedDistance(p));
        return Math.Min(d / Math.Tan(HalfAngle), EffectiveMaxDepth);
    }

    /// <summary>Traces the medial axis and the flat rings.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        double tanA = Math.Tan(_cutter.Angle);
        double maxDepth = EffectiveMaxDepth;
        if (!(maxDepth > 0)) throw new InvalidOperationException("MaxDepth must be > 0");
        if (maxDepth > ConeHeight(_cutter) + 1e-9)
            throw new InvalidOperationException($"MaxDepth is more than the cone height {ConeHeight(_cutter):G6}");
        double s = Stepover ?? _cutter.Radius / 4;
        if (!(s > 0)) throw new InvalidOperationException("Stepover must be > 0");
        if (StepDown is double sd && !(sd > 0)) throw new InvalidOperationException("StepDown must be > 0");
        if (!(Tolerance > 0)) throw new InvalidOperationException("Tolerance must be > 0");
        if (!(MinCornerAngle > 0 && MinCornerAngle < 180)) throw new InvalidOperationException("MinCornerAngle must be in (0, 180)");

        double xmin = double.PositiveInfinity, ymin = double.PositiveInfinity, xmax = double.NegativeInfinity, ymax = double.NegativeInfinity;
        foreach (SContour c in _region.L)
            foreach (Vector p in c.Points)
            {
                xmin = Math.Min(xmin, p.X); xmax = Math.Max(xmax, p.X);
                ymin = Math.Min(ymin, p.Y); ymax = Math.Max(ymax, p.Y);
            }
        if (double.IsInfinity(xmin)) throw new InvalidOperationException("the region is empty");
        double size = Math.Max(xmax - xmin, ymax - ymin);
        double h = Resolution ?? Math.Min(_cutter.Radius / 20, size / 1000);
        _field = new RegionDistanceField(_region, h, 8_000_000);

        double wMax = maxDepth * tanA;
        double floorZ = Top - maxDepth;
        var passes = new List<VCarvePass>();

        // flat bottom: rings from the wall ring inwards
        if (wMax < _field.MaxDistance - 1e-9)
        {
            for (double w = wMax; w < _field.MaxDistance; w += s)
                foreach ((List<Vector> ring, _) in OffsetRings.Oriented(_field, w, Climb, 1e-4))
                    if (ring.Count >= 3)
                        passes.Add(new VCarvePass(ring.Select(p => p.WithZ(floorZ)).ToList(), true, true));
        }

        // medial axis
        foreach (List<Point2d> line in _field.MedialAxis(MinCornerAngle * Math.PI / 180))
        {
            var clean = new List<Point2d>();
            foreach (Point2d p in line)
                if (clean.Count == 0 || clean[^1].DistanceTo(p) > 1e-6) clean.Add(p);
            if (clean.Count < 2) continue;
            var pts = new List<Vector> { At(clean[0]) };
            for (int i = 1; i < clean.Count; i++)
            {
                Refine(pts[^1], At(clean[i]), pts, 0);
            }
            // a pass that stays at the top cuts nothing
            if (pts.All(p => p.Z > Top - 1e-9)) continue;
            passes.Add(new VCarvePass(pts, false, false));
        }

        if (OptimizeOrder)
        {
            var verts = passes.Select(p => p.Points.Select(v => v.ProjectXy()).ToList()).ToList();
            List<(int item, int vertex)> order = PathOrdering.Greedy(verts, passes.Select(p => p.Closed).ToList(),
                                                                     StartPoint.ProjectXy());
            var ordered = new List<VCarvePass>();
            foreach ((int item, int vertex) in order)
            {
                VCarvePass p = passes[item];
                if (p.Closed)
                {
                    List<Vector> q = p.Points.ToList();
                    ordered.Add(p with { Points = q.Skip(vertex).Concat(q.Take(vertex)).ToList() });
                }
                else ordered.Add(vertex == 0 ? p : p with { Points = p.Points.Reverse().ToList() });
            }
            passes = ordered;
        }
        _passes = passes;

        double deepest = passes.SelectMany(p => p.Points).Select(p => Top - p.Z).DefaultIfEmpty(0).Max();
        _levels = new List<double>();
        double step = StepDown ?? deepest;
        if (deepest > 0)
            for (int k = 1; ; k++)
            {
                double d = Math.Min(k * step, deepest);
                _levels.Add(d);
                if (d >= deepest - 1e-12) break;
            }

        Vector At(Point2d p) => p.ToVector(Top - TargetDepth(p));

        // adds the points between a (already in pts) and b, then b
        void Refine(Vector a, Vector b, List<Vector> pts, int depth)
        {
            if (depth < 14 && VectorOps.XyDistance(a, b) > 1e-6)
            {
                Point2d m = ((a + b) * 0.5).ProjectXy();
                double allowed = Top - TargetDepth(m);
                if ((a.Z + b.Z) * 0.5 < allowed - Tolerance)
                {
                    Vector mv = m.ToVector(allowed);
                    Refine(a, mv, pts, depth + 1);
                    Refine(mv, b, pts, depth + 1);
                    return;
                }
            }
            pts.Add(b);
        }
    }

    /// <summary>The passes in cutting order (after <see cref="Run"/>).</summary>
    public IReadOnlyList<VCarvePass> GetPasses() => _passes;

    /// <summary>The depth levels of the passes (below <see cref="Top"/>), the last being the deepest point.</summary>
    public IReadOnlyList<double> GetDepthLevels() => _levels;

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    public Toolpath GetPath()
    {
        if (_field is null) throw new InvalidOperationException("Run() must be called before GetPath()");
        double retract = RetractHeight ?? Top + 1.0;
        double? plunge = PlungeFeed ?? Feed;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"v-carving: {_passes.Count} passes, half angle {HalfAngle * 180 / Math.PI:0.##} deg, max depth {EffectiveMaxDepth:0.###}")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;
        foreach (VCarvePass pass in _passes)
        {
            tp.Add(ToolpathCommand.Rapid(pass.Points[0].X, pass.Points[0].Y));
            if (first) tp.Add(ToolpathCommand.Rapid(z: retract));
            first = false;
            double passDeepest = pass.Points.Min(p => p.Z);
            bool forward = true;
            double prevLevel = Top;
            foreach (double d in _levels)
            {
                double floor = Top - d;
                if (prevLevel <= passDeepest + 1e-12) break;   // already at full depth
                prevLevel = floor;
                IEnumerable<Vector> seq = pass.Closed ? pass.Points.Append(pass.Points[0])
                                        : forward ? pass.Points : pass.Points.Reverse();
                int i = 0;
                foreach (Vector p in seq)
                {
                    tp.Add(ToolpathCommand.Linear(p.WithZ(Math.Max(p.Z, floor)), i == 0 ? plunge : i == 1 ? Feed : null));
                    i++;
                }
                if (!pass.Closed) forward = !forward;
            }
            tp.Add(ToolpathCommand.Rapid(z: retract));
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}
