using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>One move of an <see cref="EngravingChain"/>: a straight line or a circular arc
/// in the XY plane to <see cref="End"/>.</summary>
/// <param name="End">End point (z = 0).</param>
/// <param name="Centre">Centre of an arc; null for a straight line.</param>
/// <param name="Ccw">The arc turns counter-clockwise (G3); otherwise clockwise (G2).</param>
public sealed record EngravingMove(Vector End, Vector? Centre = null, bool Ccw = false)
{
    public bool IsArc => Centre is not null;
}

/// <summary>A connected run of lines and arcs followed without lifting the tool.</summary>
public sealed class EngravingChain
{
    internal EngravingChain(Vector start, List<EngravingMove> moves, bool closed)
    {
        Start = start;
        Moves = moves;
        Closed = closed;
    }

    /// <summary>First point (z = 0).</summary>
    public Vector Start { get; }

    /// <summary>The moves, from <see cref="Start"/> on.</summary>
    public IReadOnlyList<EngravingMove> Moves { get; }

    /// <summary>The chain ends where it starts.</summary>
    public bool Closed { get; }

    /// <summary>Last point.</summary>
    public Vector End => Moves.Count == 0 ? Start : Moves[^1].End;

    /// <summary>Length in XY.</summary>
    public double Length
    {
        get
        {
            double len = 0;
            Vector p = Start;
            foreach (EngravingMove m in Moves)
            {
                len += m.Centre is Vector c ? Sweep(p, m) * VectorOps.XyDistance(p, c) : VectorOps.XyDistance(p, m.End);
                p = m.End;
            }
            return len;
        }
    }

    /// <summary>The chain as a polyline (z = 0); arcs are split into chords that deviate by at
    /// most <paramref name="chordTol"/>.</summary>
    public List<Vector> Points(double chordTol = 0.005)
    {
        var pts = new List<Vector> { Start };
        Vector p = Start;
        foreach (EngravingMove m in Moves)
        {
            if (m.Centre is Vector c) pts.AddRange(ArcPoints(p, m, c, chordTol).Skip(1));
            else pts.Add(m.End);
            p = m.End;
        }
        return pts;
    }

    /// <summary>The chain run the other way.</summary>
    public EngravingChain Reversed()
    {
        var moves = new List<EngravingMove>();
        for (int k = Moves.Count - 1; k >= 0; k--)
        {
            Vector end = k == 0 ? Start : Moves[k - 1].End;
            moves.Add(Moves[k] with { End = end, Ccw = !Moves[k].Ccw });
        }
        return new EngravingChain(End, moves, Closed);
    }

    /// <summary>A closed chain started at the end of move <paramref name="k"/> − 1 (the
    /// start of move <paramref name="k"/>).</summary>
    internal EngravingChain RotatedTo(int k)
    {
        if (!Closed || k == 0 || Moves.Count == 0) return this;
        var moves = Moves.Skip(k).Concat(Moves.Take(k)).ToList();
        return new EngravingChain(Moves[k - 1].End, moves, true);
    }

    /// <summary>The points where the chain may be entered: its ends, or every vertex of a closed chain.</summary>
    internal List<Point2d> Vertices()
    {
        var v = new List<Point2d> { Start.ProjectXy() };
        int n = Closed ? Moves.Count - 1 : Moves.Count;
        for (int k = 0; k < n; k++) v.Add(Moves[k].End.ProjectXy());
        return v;
    }

    internal static double Sweep(Vector from, EngravingMove m)
    {
        Vector c = m.Centre!.Value;
        double a0 = Math.Atan2(from.Y - c.Y, from.X - c.X), a1 = Math.Atan2(m.End.Y - c.Y, m.End.X - c.X);
        double s = m.Ccw ? a1 - a0 : a0 - a1;
        while (s <= 1e-12) s += 2 * Math.PI;
        return s;
    }

    internal static List<Vector> ArcPoints(Vector from, EngravingMove m, Vector c, double chordTol)
    {
        double r = VectorOps.XyDistance(from, c);
        double sweep = Sweep(from, m);
        double step = r > chordTol ? 2 * Math.Acos(1 - chordTol / r) : Math.PI / 2;
        int n = Math.Max(1, (int)Math.Ceiling(sweep / Math.Min(step, Math.PI / 4)));
        double a0 = Math.Atan2(from.Y - c.Y, from.X - c.X), dir = m.Ccw ? 1 : -1;
        var pts = new List<Vector> { from };
        for (int i = 1; i < n; i++)
        {
            double a = a0 + dir * sweep * i / n;
            pts.Add(new Vector(c.X + r * Math.Cos(a), c.Y + r * Math.Sin(a), 0));
        }
        pts.Add(m.End);
        return pts;
    }

    public override string ToString() =>
        $"EngravingChain({Moves.Count} moves, {(Closed ? "closed" : "open")}, length {Length:G6})";
}

/// <summary>
/// Follow-path engraving: the tool tip runs along lines and curves (text, outlines,
/// scribed marks) at a fixed depth below the top, in one or more depth passes.
/// </summary>
/// <remarks>
/// <para>The curves are joined end to end into chains; a chain that comes back to its start
/// is closed. Circular arcs stay arcs (G2/G3); other curves become polylines within
/// <see cref="ChordTolerance"/>. Chains are cut in nearest-first order, starting from
/// <see cref="StartPoint"/>; open chains may be run backwards and closed ones are entered
/// at their vertex nearest the tool.</para>
/// <para>With a <see cref="StepDown"/> the tool cuts each chain at every depth before moving
/// on: a closed chain is repeated, an open one is run back and forth, without lifting.
/// Between chains the tool rises to <see cref="RetractHeight"/>.</para>
/// <para><see cref="ProjectOnto"/> engraves a curved part: the chains are flattened, sampled
/// and dropped onto the surface with the cutter, and the cut follows it at the depth.</para>
/// </remarks>
/// <example>
/// <code>
/// var eng = Engraving.FromCurves(curves);  // SBezierList: lines, arcs, splines, text
/// eng.Top = 0; eng.Depth = 0.3;
/// eng.Feed = 400;
/// eng.Run();
/// Toolpath tp = eng.GetPath();
/// </code>
/// </example>
public sealed class Engraving
{
    private readonly List<EngravingChain> _input;
    private List<EngravingChain> _chains = new();
    private List<double> _depths = new();
    private List<List<Vector>>? _projected;
    private STLSurf? _surf;
    private MillingCutter? _surfCutter;
    private double _sampling;
    private double _surfaceTop;

    /// <param name="paths">Polylines in the XY plane (z is ignored); one that repeats its
    /// first point is closed. Polylines that meet end to end are joined.</param>
    /// <param name="joinTolerance">Ends closer than this are joined.</param>
    public Engraving(IEnumerable<IReadOnlyList<Vector>> paths, double joinTolerance = 1e-6)
    {
        var pieces = new List<EngravingChain>();
        foreach (IReadOnlyList<Vector> path in paths)
        {
            var pts = path.Select(p => p.WithZ(0)).ToList();
            var moves = new List<EngravingMove>();
            for (int i = 1; i < pts.Count; i++)
                if (VectorOps.XyDistance(pts[i], (moves.Count == 0 ? pts[0] : moves[^1].End)) > joinTolerance)
                    moves.Add(new EngravingMove(pts[i]));
            if (moves.Count > 0) pieces.Add(new EngravingChain(pts[0], moves, false));
        }
        JoinTolerance = joinTolerance;
        _input = Join(pieces, joinTolerance);
    }

    private Engraving(List<EngravingChain> pieces, double joinTolerance)
    {
        JoinTolerance = joinTolerance;
        _input = Join(pieces, joinTolerance);
    }

    /// <summary>Engraving along SolveSpace curves (lines, arcs, splines; in the XY plane).
    /// Circular arcs become G2/G3 arcs, other curves polylines within
    /// <paramref name="chordTol"/> (0: <see cref="Tolerances.ChordTolMm"/>).</summary>
    public static Engraving FromCurves(SBezierList curves, double chordTol = 0, double joinTolerance = 1e-6)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        var pieces = new List<EngravingChain>();
        foreach (SBezier b in curves.L)
        {
            Vector s = b.Start().WithZ(0), e = b.Finish().WithZ(0);
            if (b.Deg >= 2 && b.IsCircle(Vector.UnitZ, out Vector c, out double r) && r > joinTolerance)
            {
                c = c.WithZ(0);
                Vector m = b.PointAt(0.5).WithZ(0);
                // turning from s to m: counter-clockwise if (s−c)×(m−c) > 0
                bool ccw = (s.X - c.X) * (m.Y - c.Y) - (s.Y - c.Y) * (m.X - c.X) > 0;
                pieces.Add(new EngravingChain(s, [new EngravingMove(e, c, ccw)], false));
                continue;
            }
            List<Vector> pw = b.MakePwl(chordTol);
            var moves = new List<EngravingMove>();
            for (int i = 1; i < pw.Count; i++)
                if (VectorOps.XyDistance(pw[i], moves.Count == 0 ? s : moves[^1].End) > joinTolerance)
                    moves.Add(new EngravingMove(pw[i].WithZ(0)));
            if (moves.Count > 0) pieces.Add(new EngravingChain(s, moves, false));
        }
        return new Engraving(pieces, joinTolerance) { ChordTolerance = chordTol };
    }

    // joins pieces end to end (either way round) into chains
    private static List<EngravingChain> Join(List<EngravingChain> pieces, double tol)
    {
        var left = new List<EngravingChain>(pieces);
        var result = new List<EngravingChain>();
        bool Near(Vector a, Vector b) => VectorOps.XyDistance(a, b) <= tol;
        while (left.Count > 0)
        {
            EngravingChain cur = left[0];
            left.RemoveAt(0);
            var moves = cur.Moves.ToList();
            Vector start = cur.Start;
            bool grown = true;
            while (grown && !(moves.Count > 0 && Near(start, moves[^1].End)))
            {
                grown = false;
                Vector end = moves[^1].End;
                for (int k = 0; k < left.Count; k++)
                {
                    EngravingChain p = left[k];
                    EngravingChain? add = Near(end, p.Start) ? p : Near(end, p.End) ? p.Reversed() : null;
                    if (add is not null)
                    {
                        moves.AddRange(add.Moves);
                        left.RemoveAt(k);
                        grown = true;
                        break;
                    }
                    EngravingChain? pre = Near(start, p.End) ? p : Near(start, p.Start) ? p.Reversed() : null;
                    if (pre is not null)
                    {
                        moves.InsertRange(0, pre.Moves);
                        start = pre.Start;
                        left.RemoveAt(k);
                        grown = true;
                        break;
                    }
                }
            }
            bool closed = moves.Count > 1 && Near(start, moves[^1].End);
            if (closed) moves[^1] = moves[^1] with { End = start };
            result.Add(new EngravingChain(start, moves, closed));
        }
        return result;
    }

    // ---- settings --------------------------------------------------------------------

    /// <summary>The chains as given (joined, before ordering).</summary>
    public IReadOnlyList<EngravingChain> InputChains => _input;

    /// <summary>Ends closer than this were joined.</summary>
    public double JoinTolerance { get; }

    /// <summary>Top of the material (ignored when projecting onto a surface).</summary>
    public double Top { get; set; }

    /// <summary>Depth of the cut below <see cref="Top"/> (or below the surface).</summary>
    public double Depth { get; set; }

    /// <summary>Largest depth per pass; null: the full depth in one pass.</summary>
    public double? StepDown { get; set; }

    /// <summary>Height for moves between chains; by default 1 above the top (or the highest
    /// point of the surface under the paths).</summary>
    public double? RetractHeight { get; set; }

    /// <summary>Height at the start and the end of the program.</summary>
    public double SafeHeight { get; set; } = 10.0;

    public double? Feed { get; set; }

    /// <summary>Feed for going down into the material; by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    /// <summary>Order the chains nearest first (and choose their direction and start);
    /// otherwise they are cut as given.</summary>
    public bool OptimizeOrder { get; set; } = true;

    /// <summary>Where the tool is before the first chain.</summary>
    public Vector StartPoint { get; set; } = Vector.Zero;

    /// <summary>Chord deviation for curves that are not arcs, and for arcs on a surface.</summary>
    public double ChordTolerance { get; set; } = 0.005;

    /// <summary>Write arcs as G2/G3; otherwise as straight moves.</summary>
    public bool UseArcs { get; set; } = true;

    // ---- projection ------------------------------------------------------------------

    /// <summary>Engrave on the surface <paramref name="surf"/>: the tool tip follows it at
    /// <see cref="Depth"/> below the height where <paramref name="cutter"/> touches it.
    /// Points are dropped at least every <paramref name="sampling"/>.</summary>
    public void ProjectOnto(STLSurf surf, MillingCutter cutter, double sampling)
    {
        if (!(sampling > 0)) throw new ArgumentOutOfRangeException(nameof(sampling));
        _surf = surf;
        _surfCutter = cutter;
        _sampling = sampling;
    }

    /// <summary>Engraving on a surface (see <see cref="ProjectOnto"/>).</summary>
    public bool IsProjected => _surf is not null;

    // ---- run -------------------------------------------------------------------------

    /// <summary>Orders the chains and computes the depths (and the projection).</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (!(Depth > 0)) throw new InvalidOperationException("Depth must be > 0");
        if (StepDown is double sd && !(sd > 0)) throw new InvalidOperationException("StepDown must be > 0");
        if (!(ChordTolerance > 0)) throw new InvalidOperationException("ChordTolerance must be > 0");

        _depths = new List<double>();
        double step = StepDown ?? Depth;
        for (int k = 1; ; k++)
        {
            double d = Math.Min(k * step, Depth);
            _depths.Add(d);
            if (d >= Depth - 1e-12) break;
        }

        _chains = OptimizeOrder ? Order(_input, StartPoint.ProjectXy(), _depths.Count % 2 == 0) : _input.ToList();

        _projected = null;
        if (_surf is not null)
        {
            var bdc = new BatchDropCutter();
            bdc.SetSTL(_surf);
            bdc.SetCutter(_surfCutter!);
            double zmin = _surf.Bb.MinP.Z - _surfCutter!.Length;
            var lines = new List<List<Vector>>();
            foreach (EngravingChain ch in _chains)
            {
                List<Vector> flat = ch.Points(ChordTolerance);
                var line = new List<Vector> { flat[0] };
                for (int i = 1; i < flat.Count; i++)
                {
                    int n = Math.Max(1, (int)Math.Ceiling(VectorOps.XyDistance(flat[i - 1], flat[i]) / _sampling));
                    for (int j = 1; j <= n; j++) line.Add(flat[i - 1] + (flat[i] - flat[i - 1]) * ((double)j / n));
                }
                foreach (Vector p in line) bdc.AppendPoint(p.WithZ(zmin));
                lines.Add(line);
            }
            bdc.Run();
            List<CLPoint> cl = bdc.GetCLPoints();
            int idx = 0;
            _projected = lines.Select(l => l.Select(_ => cl[idx++].Position).ToList()).ToList();
            _surfaceTop = _projected.SelectMany(l => l).Select(p => p.Z).DefaultIfEmpty(Top).Max();
        }
    }

    // nearest first; open chains from either end, closed ones from the nearest vertex
    internal static List<EngravingChain> Order(IReadOnlyList<EngravingChain> chains, Point2d from, bool backToStart)
    {
        List<List<Point2d>> verts = chains.Select(c => c.Vertices()).ToList();
        List<(int item, int vertex)> order = PathOrdering.Greedy(verts, chains.Select(c => c.Closed).ToList(), from, backToStart);
        var result = new List<EngravingChain>();
        foreach ((int item, int vertex) in order)
        {
            EngravingChain c = chains[item];
            result.Add(c.Closed ? c.RotatedTo(vertex) : vertex == 0 ? c : c.Reversed());
        }
        return result;
    }

    /// <summary>The chains in cutting order, with their direction and start (after <see cref="Run"/>).</summary>
    public IReadOnlyList<EngravingChain> GetChains() => _chains;

    /// <summary>The pass depths below the top or surface, the last being <see cref="Depth"/>.</summary>
    public IReadOnlyList<double> GetDepths() => _depths;

    /// <summary>For a projected engraving: the surface points under each chain (tool tip
    /// touching the surface; the cuts are <see cref="Depth"/> lower).</summary>
    public IReadOnlyList<IReadOnlyList<Vector>>? GetSurfacePoints() => _projected;

    /// <summary>Total length of the chains (one pass).</summary>
    public double CutLength => _chains.Sum(c => c.Length);

    /// <summary>Total XY length of the moves between chains.</summary>
    public double TravelLength
    {
        get
        {
            double len = 0;
            Vector p = StartPoint;
            foreach (EngravingChain c in _chains)
            {
                len += VectorOps.XyDistance(p, c.Start);
                p = c.Closed || _depths.Count % 2 == 0 ? c.Start : c.End;
            }
            return len;
        }
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    /// <exception cref="InvalidOperationException"><see cref="Run"/> has not been called.</exception>
    public Toolpath GetPath()
    {
        if (_depths.Count == 0) throw new InvalidOperationException("Run() must be called before GetPath()");
        double retract = RetractHeight ?? ((_projected is null ? Top : Math.Max(Top, _surfaceTop)) + 1.0);
        double? plunge = PlungeFeed ?? Feed;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"engraving: {_chains.Count} chains, depth {Depth:0.###}, {_depths.Count} passes")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;
        for (int ci = 0; ci < _chains.Count; ci++)
        {
            EngravingChain chain = _chains[ci];
            tp.Add(ToolpathCommand.Rapid(chain.Start.X, chain.Start.Y));
            if (first) tp.Add(ToolpathCommand.Rapid(z: retract));
            first = false;
            if (_projected is not null)
            {
                List<Vector> surf = _projected[ci];
                List<Vector> fwd = surf, back = Enumerable.Reverse(surf).ToList();
                for (int k = 0; k < _depths.Count; k++)
                {
                    List<Vector> pts = chain.Closed || k % 2 == 0 ? fwd : back;
                    double d = _depths[k];
                    tp.Add(ToolpathCommand.Linear(pts[0] - Vector.UnitZ * d, plunge));
                    for (int i = 1; i < pts.Count; i++)
                        tp.Add(ToolpathCommand.Linear(pts[i] - Vector.UnitZ * d, i == 1 ? Feed : null));
                }
            }
            else
            {
                EngravingChain back = chain.Reversed();
                for (int k = 0; k < _depths.Count; k++)
                {
                    EngravingChain c = chain.Closed || k % 2 == 0 ? chain : back;
                    double z = Top - _depths[k];
                    tp.Add(ToolpathCommand.Linear(c.Start.WithZ(z), plunge));
                    Vector p = c.Start.WithZ(z);
                    bool firstMove = true;
                    foreach (EngravingMove m in c.Moves)
                    {
                        double? f = firstMove ? Feed : null;
                        firstMove = false;
                        if (m.Centre is Vector cc)
                        {
                            if (UseArcs) tp.Add(ToolpathCommand.Arc(p, m.End.WithZ(z), cc.WithZ(z), m.Ccw, f));
                            else
                            {
                                List<Vector> arc = EngravingChain.ArcPoints(p.WithZ(0), m, cc, ChordTolerance);
                                for (int i = 1; i < arc.Count; i++) { tp.Add(ToolpathCommand.Linear(arc[i].WithZ(z), f)); f = null; }
                            }
                        }
                        else tp.Add(ToolpathCommand.Linear(m.End.WithZ(z), f));
                        p = m.End.WithZ(z);
                    }
                }
            }
            tp.Add(ToolpathCommand.Rapid(z: retract));
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}

/// <summary>Nearest-first ordering of paths that may be entered at several points.</summary>
internal static class PathOrdering
{
    /// <summary>Visits every item once, nearest first. An open item is entered at its first
    /// (vertex 0) or last vertex and left at the other end; a closed one at any vertex and
    /// left there. With <paramref name="openBackToStart"/>, open items are left where they
    /// are entered too (cut back and forth an even number of times).</summary>
    /// <returns>For each visit, the item and the vertex it is entered at.</returns>
    public static List<(int item, int vertex)> Greedy(IReadOnlyList<List<Point2d>> vertices,
                                                     IReadOnlyList<bool> closed, Point2d from,
                                                     bool openBackToStart = false)
    {
        int n = vertices.Count;
        var lo = new Point2d[n];
        var hi = new Point2d[n];
        for (int i = 0; i < n; i++)
        {
            double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, x1 = double.NegativeInfinity, y1 = double.NegativeInfinity;
            foreach (Point2d p in vertices[i])
            {
                x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y);
            }
            lo[i] = new Point2d(x0, y0);
            hi[i] = new Point2d(x1, y1);
        }
        var done = new bool[n];
        var order = new List<(int, int)>();
        Point2d pos = from;
        for (int step = 0; step < n; step++)
        {
            int bi = -1, bv = 0;
            double bd = double.PositiveInfinity;
            for (int i = 0; i < n; i++)
            {
                if (done[i] || vertices[i].Count == 0) continue;
                double dx = Math.Max(0, Math.Max(lo[i].X - pos.X, pos.X - hi[i].X));
                double dy = Math.Max(0, Math.Max(lo[i].Y - pos.Y, pos.Y - hi[i].Y));
                if (dx * dx + dy * dy >= bd) continue;
                List<Point2d> v = vertices[i];
                if (closed[i])
                {
                    for (int k = 0; k < v.Count; k++)
                    {
                        double d = (v[k] - pos).MagSquared();
                        if (d < bd) { bd = d; bi = i; bv = k; }
                    }
                }
                else
                {
                    double d0 = (v[0] - pos).MagSquared(), d1 = (v[^1] - pos).MagSquared();
                    if (d0 < bd) { bd = d0; bi = i; bv = 0; }
                    if (d1 < bd) { bd = d1; bi = i; bv = v.Count - 1; }
                }
            }
            if (bi < 0)
            {
                for (int i = 0; i < n; i++) if (!done[i]) { done[i] = true; order.Add((i, 0)); }
                break;
            }
            done[bi] = true;
            order.Add((bi, bv));
            List<Point2d> vv = vertices[bi];
            pos = closed[bi] || openBackToStart ? vv[bv] : bv == 0 ? vv[^1] : vv[0];
        }
        return order;
    }
}
