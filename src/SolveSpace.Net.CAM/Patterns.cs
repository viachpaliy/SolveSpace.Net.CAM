using SolveSpace.Geometry;
using SolveSpace.Sketch;
using SolveSpace.Surfaces;

namespace SolveSpace.CAM;

/// <summary>An XY rectangle.</summary>
public readonly record struct XyBounds(double XMin, double XMax, double YMin, double YMax)
{
    public XyBounds Grown(double margin) => new(XMin - margin, XMax + margin, YMin - margin, YMax + margin);

    public static implicit operator XyBounds((double xmin, double xmax, double ymin, double ymax) t) =>
        new(t.xmin, t.xmax, t.ymin, t.ymax);
}

/// <summary>XY patterns to feed into <see cref="PathDropCutter"/>.</summary>
public static class Patterns
{
    // ---- bounds ----------------------------------------------------------------------

    public static XyBounds BoundsOf(BBox bb, double margin = 0.0) =>
        new XyBounds(bb.MinP.X, bb.MaxP.X, bb.MinP.Y, bb.MaxP.Y).Grown(margin);

    public static XyBounds BoundsOf(STLSurf surf, double margin = 0.0) => BoundsOf(surf.Bb, margin);

    public static XyBounds BoundsOf(SMesh mesh, double margin = 0.0)
    {
        mesh.GetBounding(out Vector vmax, out Vector vmin);
        return new XyBounds(vmin.X, vmax.X, vmin.Y, vmax.Y).Grown(margin);
    }

    // ---- rectangle -------------------------------------------------------------------

    /// <summary>Liang–Barsky clip of segment p0-p1 against a rectangle.</summary>
    private static bool Clip(ref double x0, ref double y0, ref double x1, ref double y1, XyBounds b)
    {
        double t0 = 0.0, t1 = 1.0;
        double dx = x1 - x0, dy = y1 - y0;
        ReadOnlySpan<(double p, double q)> tests =
            [(-dx, x0 - b.XMin), (dx, b.XMax - x0), (-dy, y0 - b.YMin), (dy, b.YMax - y0)];
        foreach (var (p, q) in tests)
        {
            if (p == 0.0)
            {
                if (q < 0.0) return false;
                continue;
            }
            double r = q / p;
            if (p < 0)
            {
                if (r > t1) return false;
                t0 = Math.Max(t0, r);
            }
            else
            {
                if (r < t0) return false;
                t1 = Math.Min(t1, r);
            }
        }
        double nx0 = x0 + t0 * dx, ny0 = y0 + t0 * dy, nx1 = x0 + t1 * dx, ny1 = y0 + t1 * dy;
        x0 = nx0; y0 = ny0; x1 = nx1; y1 = ny1;
        return true;
    }

    /// <summary>
    /// Parallel lines covering <paramref name="bounds"/>. <paramref name="angle"/> (degrees)
    /// is the direction of the lines from the X axis. Every other line is reversed, so
    /// joining them gives a zigzag.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="stepover"/> is not positive.</exception>
    public static List<(Vector Start, Vector End)> ZigzagLines(XyBounds bounds, double stepover, double angle = 0.0,
                                                               double z = 0.0, double margin = 0.0)
    {
        if (!(stepover > 0)) throw new ArgumentOutOfRangeException(nameof(stepover), "stepover must be > 0");
        XyBounds b = bounds.Grown(margin);
        var frame = Frame(angle, (b.XMin + b.XMax) / 2.0, (b.YMin + b.YMax) / 2.0);
        Vector[] corners =
        [
            new(b.XMin, b.YMin, 0), new(b.XMax, b.YMin, 0), new(b.XMax, b.YMax, 0), new(b.XMin, b.YMax, 0),
        ];
        var (smin, smax, lmin, lmax) = Extent(corners, frame);
        lmin -= 1.0;
        lmax += 1.0;
        var lines = new List<(Vector, Vector)>();
        foreach (double s in Steps(smin, smax, stepover))
        {
            double x0 = frame.cx + frame.nx * s + frame.dx * lmin, y0 = frame.cy + frame.ny * s + frame.dy * lmin;
            double x1 = frame.cx + frame.nx * s + frame.dx * lmax, y1 = frame.cy + frame.ny * s + frame.dy * lmax;
            if (!Clip(ref x0, ref y0, ref x1, ref y1, b)) continue;
            var a0 = new Vector(x0, y0, z);
            var a1 = new Vector(x1, y1, z);
            lines.Add(lines.Count % 2 == 1 ? (a1, a0) : (a0, a1));
        }
        return lines;
    }

    /// <summary>
    /// A continuous zigzag as a toolpath of G1 moves: a <i>pattern</i>, to be projected
    /// onto the model with <see cref="PathDropCutter"/>.
    /// </summary>
    public static Toolpath ZigzagPath(XyBounds bounds, double stepover, double angle = 0.0, double z = 0.0,
                                      double margin = 0.0) =>
        LinesToPath(ZigzagLines(bounds, stepover, angle, z, margin));

    /// <inheritdoc cref="ZigzagPath(XyBounds, double, double, double, double)"/>
    public static Toolpath ZigzagPath(BBox bounds, double stepover, double angle = 0.0, double z = 0.0,
                                      double margin = 0.0) =>
        ZigzagPath(BoundsOf(bounds), stepover, angle, z, margin);

    // ---- polygon region --------------------------------------------------------------

    /// <summary>
    /// Parallel lines covering a region given as a SolveSpace polygon (outer contours and
    /// holes, even-odd rule, in the XY plane). Each line is cut into the pieces that lie
    /// inside the region; every other line runs backwards.
    /// </summary>
    /// <param name="region">The region, e.g. from <c>SEdgeList.AssemblePolygon</c>,
    /// <c>SBezierLoopSet.MakePwl</c> or <see cref="Waterline.GetPolygon"/>.</param>
    /// <param name="stepover">Distance between lines.</param>
    /// <param name="angle">Direction of the lines in degrees from the X axis.</param>
    /// <param name="z">z of the points.</param>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="stepover"/> is not positive.</exception>
    public static List<(Vector Start, Vector End)> ZigzagLines(SPolygon region, double stepover, double angle = 0.0,
                                                               double z = 0.0)
    {
        if (!(stepover > 0)) throw new ArgumentOutOfRangeException(nameof(stepover), "stepover must be > 0");
        var edges = new List<(Vector a, Vector b)>();
        foreach (SContour c in region.L)
        {
            var pts = c.Points.ToList();
            if (pts.Count < 2) continue;
            for (int i = 0; i + 1 < pts.Count; i++) edges.Add((pts[i], pts[i + 1]));
            if (!pts[0].Equals(pts[^1])) edges.Add((pts[^1], pts[0]));
        }
        var lines = new List<(Vector, Vector)>();
        if (edges.Count == 0) return lines;

        BBox bb = BBox.FromPoints(edges.Select(e => e.a));
        var frame = Frame(angle, (bb.MinP.X + bb.MaxP.X) / 2.0, (bb.MinP.Y + bb.MaxP.Y) / 2.0);
        var (smin, smax, _, _) = Extent(edges.Select(e => e.a).ToArray(), frame);
        // the first and last lines lie on the region's boundary; nudge them inwards so the
        // half-open crossing rule keeps both of them
        double nudge = 1e-9 * Math.Max(1.0, smax - smin);
        int row = 0;
        foreach (double s0 in Steps(smin, smax, stepover))
        {
            double s = Math.Clamp(s0, smin + nudge, smax - nudge);
            // crossings of the line {n·p = s} with the contour edges, half-open in s
            var ls = new List<double>();
            foreach (var (a, b) in edges)
            {
                var (sa, la) = ToFrame(a, frame);
                var (sb, lb) = ToFrame(b, frame);
                if ((sa <= s) == (sb <= s)) continue;
                ls.Add(la + (s - sa) / (sb - sa) * (lb - la));
            }
            ls.Sort();
            var pieces = new List<(Vector, Vector)>();
            for (int k = 0; k + 1 < ls.Count; k += 2)
            {
                if (ls[k + 1] - ls[k] < 1e-9) continue;
                pieces.Add((FromFrame(s, ls[k], z, frame), FromFrame(s, ls[k + 1], z, frame)));
            }
            if (pieces.Count == 0) continue;
            if (row % 2 == 1)
            {
                pieces.Reverse();
                pieces = pieces.Select(p => (p.Item2, p.Item1)).ToList();
            }
            lines.AddRange(pieces);
            row++;
        }
        return lines;
    }

    /// <summary>
    /// The zigzag over a polygon region as one continuous G1 pattern. The links between
    /// pieces are straight lines and may cross holes; to keep the tool out of them, run
    /// <see cref="PathDropCutter"/> on each piece of <see cref="ZigzagLines(SPolygon, double, double, double)"/>
    /// separately, or split the result with <c>maxStep</c> in
    /// <see cref="ToolpathBuilder.FromCLPoints"/>.
    /// </summary>
    public static Toolpath ZigzagPath(SPolygon region, double stepover, double angle = 0.0, double z = 0.0) =>
        LinesToPath(ZigzagLines(region, stepover, angle, z));

    /// <summary>Joins lines into one G1 pattern; the first point is reached with G0.</summary>
    public static Toolpath LinesToPath(IEnumerable<(Vector Start, Vector End)> lines)
    {
        var tp = new Toolpath();
        int k = 0;
        foreach (var (a, b) in lines)
        {
            tp.Add(k++ == 0 ? ToolpathCommand.Rapid(a) : ToolpathCommand.Linear(a));
            tp.Add(ToolpathCommand.Linear(b));
        }
        return tp;
    }

    // ---- helpers ---------------------------------------------------------------------

    private readonly record struct LineFrame(double cx, double cy, double dx, double dy, double nx, double ny);

    /// <summary>d = line direction, n = step direction, centred at (cx, cy).</summary>
    private static LineFrame Frame(double angleDeg, double cx, double cy)
    {
        double a = angleDeg * Math.PI / 180.0;
        double dx = Math.Cos(a), dy = Math.Sin(a);
        return new LineFrame(cx, cy, dx, dy, -dy, dx);
    }

    private static (double s, double l) ToFrame(Vector p, LineFrame f)
    {
        double x = p.X - f.cx, y = p.Y - f.cy;
        return (x * f.nx + y * f.ny, x * f.dx + y * f.dy);
    }

    private static Vector FromFrame(double s, double l, double z, LineFrame f) =>
        new(f.cx + f.nx * s + f.dx * l, f.cy + f.ny * s + f.dy * l, z);

    private static (double smin, double smax, double lmin, double lmax) Extent(Vector[] pts, LineFrame f)
    {
        double smin = double.PositiveInfinity, smax = double.NegativeInfinity;
        double lmin = double.PositiveInfinity, lmax = double.NegativeInfinity;
        foreach (Vector p in pts)
        {
            var (s, l) = ToFrame(p, f);
            smin = Math.Min(smin, s);
            smax = Math.Max(smax, s);
            lmin = Math.Min(lmin, l);
            lmax = Math.Max(lmax, l);
        }
        return (smin, smax, lmin, lmax);
    }

    /// <summary>count+1 evenly spaced values from smin to smax, at most <paramref name="stepover"/> apart.</summary>
    private static IEnumerable<double> Steps(double smin, double smax, double stepover)
    {
        int count = Math.Max(1, (int)Math.Ceiling((smax - smin) / stepover - 1e-9));
        double step = (smax - smin) / count;
        for (int k = 0; k <= count; k++) yield return smin + k * step;
    }
}
