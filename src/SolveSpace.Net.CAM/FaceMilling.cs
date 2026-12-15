using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>Pass pattern of a <see cref="FaceMilling"/>.</summary>
public enum FacePattern
{
    /// <summary>Parallel passes cut both ways; the tool steps over beside the part.</summary>
    Zigzag,

    /// <summary>Parallel passes all cut the same way (climb or conventional); the tool lifts
    /// and comes back between them.</summary>
    OneWay,

    /// <summary>Rectangular rings round the bounding box (in the pass direction), from the
    /// outside in, joined into one spiral.</summary>
    Spiral,
}

/// <summary>
/// Face milling: machines the top of the stock flat, down to <see cref="Bottom"/>, with the
/// tool overhanging the edges.
/// </summary>
/// <remarks>
/// <para>The area to face is a rectangle or any region (the tool may go anywhere outside it:
/// there are no walls). Parallel passes are spaced evenly at most <see cref="Stepover"/>
/// apart; each one runs over the region's extent within its band and on to
/// <see cref="Overrun"/> beyond it, so with an overrun of at least the cutter radius every
/// pass starts and ends clear of the part and the tool goes down in the air.</para>
/// <para>Depths: from <see cref="Top"/> to <see cref="Bottom"/> in equal steps of at most
/// <see cref="StepDown"/>, the last one <see cref="FinishDepth"/> deep if set.</para>
/// <para>Climb milling (a clockwise spindle): the uncut material is on the right of the
/// travel. One-way passes step over to the right; the spiral turns clockwise from the
/// outside in.</para>
/// </remarks>
/// <example>
/// <code>
/// var face = new FaceMilling(0, 0, 120, 80);   // or new FaceMilling(region) / FromBoundingBox(bb)
/// face.SetCutter(new CylCutter(50, 40));       // face mill
/// face.Top = 1.5; face.Bottom = 0; face.StepDown = 1; face.FinishDepth = 0.2;
/// face.Feed = 1200;
/// face.Run();
/// Toolpath tp = face.GetPath();
/// </code>
/// </example>
public sealed class FaceMilling
{
    private readonly SPolygon _region;
    private readonly List<(Point2d a, Point2d b)> _edges;
    private MillingCutter? _cutter;
    private List<double> _levels = new();
    private List<List<Vector>> _passes = new();   // z = 0; one list per pass (spiral: one)

    /// <param name="region">The area to face, in the XY plane (even–odd).</param>
    public FaceMilling(SPolygon region)
    {
        _region = region;
        _edges = new List<(Point2d, Point2d)>();
        foreach (SContour c in region.L)
        {
            var pts = c.Points.Select(p => p.ProjectXy()).ToList();
            if (pts.Count < 2) continue;
            if (!pts[0].Equals(pts[^1], 1e-12)) pts.Add(pts[0]);
            for (int i = 0; i + 1 < pts.Count; i++)
                if (pts[i].DistanceTo(pts[i + 1]) > 1e-12) _edges.Add((pts[i], pts[i + 1]));
        }
        if (_edges.Count == 0) throw new ArgumentException("the region has no edges", nameof(region));
    }

    /// <summary>Facing of the rectangle [<paramref name="xmin"/>, <paramref name="xmax"/>] ×
    /// [<paramref name="ymin"/>, <paramref name="ymax"/>].</summary>
    public FaceMilling(double xmin, double ymin, double xmax, double ymax) : this(Rectangle(xmin, ymin, xmax, ymax)) { }

    /// <summary>Facing of the XY extent of a box (e.g. a model's <see cref="STLSurf.Bb"/>),
    /// with <see cref="Top"/> at its top.</summary>
    public static FaceMilling FromBoundingBox(BBox bb) =>
        new(bb.MinP.X, bb.MinP.Y, bb.MaxP.X, bb.MaxP.Y) { Top = bb.MaxP.Z };

    /// <summary>Facing of the area bounded by closed SolveSpace curves, made piecewise linear
    /// with <paramref name="chordTol"/> (0: <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not form closed loops.</exception>
    public static FaceMilling FromCurves(SBezierList curves, double chordTol = 0)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        var sbl = new SBezierList(curves.L.Select(c => c.Clone()));
        SBezierLoopSet sbls = SBezierLoopSet.From(sbl, new SPolygon(), chordTol, out bool allClosed, out SEdge? errorAt);
        if (!allClosed) throw new ArgumentException($"Curves do not form closed loops; open at {errorAt}.");
        return new FaceMilling(sbls.MakePwl(chordTol));
    }

    private static SPolygon Rectangle(double x0, double y0, double x1, double y1)
    {
        if (!(x1 > x0 && y1 > y0)) throw new ArgumentException("empty rectangle");
        var poly = new SPolygon { Normal = Vector.UnitZ };
        SContour c = poly.AddEmptyContour();
        foreach (var (x, y) in new[] { (x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0) }) c.AddPoint(new Vector(x, y, 0));
        return poly;
    }

    // ---- settings --------------------------------------------------------------------

    public SPolygon Region => _region;

    public MillingCutter? Cutter => _cutter;

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    public FacePattern Pattern { get; set; } = FacePattern.Zigzag;

    /// <summary>Direction of the passes in degrees from the X axis.</summary>
    public double Angle { get; set; }

    /// <summary>Largest distance between passes; by default 70 % of the cutter diameter.
    /// At most the diameter.</summary>
    public double? Stepover { get; set; }

    /// <summary>How far the tool centre goes beyond the region at the ends of the passes;
    /// by default the cutter radius + 2 (clear of the part).</summary>
    public double? Overrun { get; set; }

    /// <summary>Climb milling for a clockwise spindle (see the remarks).</summary>
    public bool Climb { get; set; } = true;

    /// <summary>Top of the stock.</summary>
    public double Top { get; set; }

    /// <summary>The finished face height.</summary>
    public double Bottom { get; set; }

    /// <summary>Largest depth per level; null: all in one level (plus the finishing one).</summary>
    public double? StepDown { get; set; }

    /// <summary>Depth of a last, finishing level; null or 0: none.</summary>
    public double? FinishDepth { get; set; }

    /// <summary>Feed of the finishing level; by default <see cref="Feed"/>.</summary>
    public double? FinishFeed { get; set; }

    public double SafeHeight { get; set; } = 10.0;

    /// <summary>The tool rapids down to this much above <see cref="Top"/> before feeding down.</summary>
    public double RapidClearance { get; set; } = 1.0;

    public double? Feed { get; set; }

    /// <summary>Feed for going down; by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Computes the levels and the passes.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        double r = _cutter.Radius;
        double s = Stepover ?? 1.4 * r;
        if (!(s > 0 && s <= 2 * r + 1e-12)) throw new InvalidOperationException("Stepover must be in (0, cutter diameter]");
        double ov = Overrun ?? r + 2.0;
        if (!(ov >= 0)) throw new InvalidOperationException("Overrun must be >= 0");
        if (!(Top > Bottom)) throw new InvalidOperationException("Top must be above Bottom");
        if (StepDown is double sd && !(sd > 0)) throw new InvalidOperationException("StepDown must be > 0");
        double fin = FinishDepth ?? 0;
        if (!(fin >= 0 && fin < Top - Bottom)) throw new InvalidOperationException("FinishDepth must be in [0, Top - Bottom)");

        // levels: equal steps down to Bottom + finish, then Bottom
        _levels = new List<double>();
        double roughTo = Bottom + fin, rough = Top - roughTo;
        int n = StepDown is double step ? Math.Max(1, (int)Math.Ceiling(rough / step - 1e-9)) : 1;
        for (int k = 1; k <= n; k++) _levels.Add(k == n ? roughTo : Top - rough * k / n);
        if (fin > 0) _levels.Add(Bottom);

        // frame: u along the passes, v across
        double ang = Angle * Math.PI / 180;
        var du = new Point2d(Math.Cos(ang), Math.Sin(ang));
        var dv = new Point2d(-du.Y, du.X);
        Point2d ToFrame(Point2d p) => new(p.X * du.X + p.Y * du.Y, p.X * dv.X + p.Y * dv.Y);
        Vector ToWorld(double u, double v) => new(u * du.X + v * dv.X, u * du.Y + v * dv.Y, 0);
        var fe = _edges.Select(e => (a: ToFrame(e.a), b: ToFrame(e.b))).ToList();
        double u0 = fe.Min(e => Math.Min(e.a.X, e.b.X)), u1 = fe.Max(e => Math.Max(e.a.X, e.b.X));
        double v0 = fe.Min(e => Math.Min(e.a.Y, e.b.Y)), v1 = fe.Max(e => Math.Max(e.a.Y, e.b.Y));

        _passes = new List<List<Vector>>();
        if (Pattern == FacePattern.Spiral)
        {
            _passes.Add(Spiral(u0, u1, v0, v1, s, ov).Select(p => ToWorld(p.X, p.Y)).ToList());
            return;
        }

        // the lines, from the side climb milling starts on
        int lines = Math.Max(1, (int)Math.Ceiling((v1 - v0) / s - 1e-9));
        double sp = (v1 - v0) / lines;
        var segs = new List<(double ua, double ub, double v)>();
        for (int k = 0; k < lines; k++)
        {
            double v = v0 + sp * (k + 0.5);
            if (StripExtent(fe, v - sp / 2, v + sp / 2) is not (double lo, double hi)) continue;
            double ua = PushOut(lo - ov, v, -1, ov), ub = PushOut(hi + ov, v, 1, ov);
            segs.Add((ua, ub, v));
        }
        // climb: cutting along +u the material is on the right, so step over towards −v
        if (Climb) segs.Reverse();

        if (Pattern == FacePattern.OneWay)
        {
            foreach (var (ua, ub, v) in segs) _passes.Add([ToWorld(ua, v), ToWorld(ub, v)]);
        }
        else
        {
            // zigzag: ends on each side lined up for the step-over between them
            var pts = new List<Vector>();
            for (int k = 0; k < segs.Count; k++)
            {
                var (ua, ub, v) = segs[k];
                bool fwd = k % 2 == 0;
                double a = fwd ? ua : ub, b = fwd ? ub : ua;
                if (k > 0)
                {
                    var prev = segs[k - 1];
                    a = fwd ? Math.Min(a, prev.ua) : Math.Max(a, prev.ub);
                }
                if (k + 1 < segs.Count)
                {
                    var next = segs[k + 1];
                    b = fwd ? Math.Max(b, next.ub) : Math.Min(b, next.ua);
                }
                pts.Add(ToWorld(a, v));
                pts.Add(ToWorld(b, v));
            }
            if (pts.Count > 0) _passes.Add(pts);
        }

        // moves the end of a line outwards until it is ov from the region
        double PushOut(double u, double v, int dir, double need)
        {
            for (int it = 0; it < 1000; it++)
            {
                double d = Dist(fe, new Point2d(u, v));
                if (d >= need - 1e-9) break;
                u += dir * (need - d + 1e-9);
            }
            return u;
        }
    }

    private static double Dist(List<(Point2d a, Point2d b)> edges, Point2d p) =>
        edges.Min(e => p.DistanceToLine(e.a, e.b - e.a, true));

    // smallest and largest u of the region (its edges) within lo <= v <= hi
    private static (double, double)? StripExtent(List<(Point2d a, Point2d b)> edges, double lo, double hi)
    {
        double min = double.PositiveInfinity, max = double.NegativeInfinity;
        foreach (var (a, b) in edges)
        {
            double ta = 0, tb = 1, dy = b.Y - a.Y;
            if (Math.Abs(dy) < 1e-15)
            {
                if (a.Y < lo || a.Y > hi) continue;
            }
            else
            {
                double t1 = (lo - a.Y) / dy, t2 = (hi - a.Y) / dy;
                ta = Math.Max(0, Math.Min(t1, t2));
                tb = Math.Min(1, Math.Max(t1, t2));
                if (ta > tb) continue;
            }
            foreach (double t in new[] { ta, tb })
            {
                double x = a.X + (b.X - a.X) * t;
                min = Math.Min(min, x); max = Math.Max(max, x);
            }
        }
        return min <= max ? (min, max) : null;
    }

    // rings round the box, inset by 0, s', 2s', ... down to the middle, joined by steps
    // inwards; starts with a lead-in from ov outside
    private List<Point2d> Spiral(double u0, double u1, double v0, double v1, double s, double ov)
    {
        double half = Math.Min(u1 - u0, v1 - v0) / 2;
        int rings = Math.Max(1, (int)Math.Ceiling(half / s - 1e-9));
        double sp = half / rings;
        var pts = new List<Point2d>();
        for (int k = 0; k <= rings; k++)
        {
            double a = k == rings ? half : sp * k;
            double ua = u0 + a, ub = u1 - a, va = v0 + a, vb = v1 - a;
            Point2d[] ring = Climb
                // clockwise: up the left side first
                ? [new(ua, va), new(ua, vb), new(ub, vb), new(ub, va), new(ua, va)]
                : [new(ua, va), new(ub, va), new(ub, vb), new(ua, vb), new(ua, va)];
            if (k == 0) pts.Add(Climb ? new Point2d(ua, va - ov) : new Point2d(ua - ov, va));
            foreach (Point2d p in ring)
                if (pts.Count == 0 || pts[^1].DistanceTo(p) > 1e-9) pts.Add(p);
        }
        return pts;
    }

    /// <summary>The heights of the levels, from the top down; the last is <see cref="Bottom"/>.</summary>
    public IReadOnlyList<double> GetLevels() => _levels;

    /// <summary>The cutting passes of each level (z = 0): one polyline per one-way pass, one
    /// zigzag or one spiral.</summary>
    public IReadOnlyList<IReadOnlyList<Vector>> GetPasses() => _passes;

    /// <summary>Length of the feed moves of one level.</summary>
    public double LevelLength => _passes.Sum(p => p.Zip(p.Skip(1), (a, b) => VectorOps.XyDistance(a, b)).Sum());

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    public Toolpath GetPath()
    {
        if (_levels.Count == 0) throw new InvalidOperationException("Run() must be called before GetPath()");
        double clear = Top + RapidClearance;
        double? plunge = PlungeFeed ?? Feed;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"face milling: {Pattern}, {_levels.Count} levels from {Top:0.###} to {Bottom:0.###}")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;
        for (int li = 0; li < _levels.Count; li++)
        {
            double z = _levels[li];
            double? feed = li == _levels.Count - 1 && (FinishDepth ?? 0) > 0 ? FinishFeed ?? Feed : Feed;
            foreach (List<Vector> pass in _passes)
            {
                tp.Add(ToolpathCommand.Rapid(pass[0].X, pass[0].Y));
                if (first) tp.Add(ToolpathCommand.Rapid(z: clear));
                first = false;
                tp.Add(ToolpathCommand.Linear(pass[0].WithZ(z), plunge));
                for (int i = 1; i < pass.Count; i++) tp.Add(ToolpathCommand.Linear(pass[i].WithZ(z), i == 1 ? feed : null));
                tp.Add(ToolpathCommand.Rapid(z: clear));
            }
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}
