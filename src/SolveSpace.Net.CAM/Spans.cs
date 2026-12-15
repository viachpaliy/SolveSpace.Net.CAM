using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>A piece of an input path: sampled by <see cref="PathDropCutter"/>.</summary>
public interface ISpan
{
    /// <summary>Length of the XY projection.</summary>
    double Length2d();

    /// <summary>The point at parameter <paramref name="t"/> in [0, 1], uniform in length.</summary>
    Vector GetPoint(double t);
}

/// <summary>A straight line span (port of opencamlib <c>Line</c>).</summary>
public sealed class Line : ISpan
{
    public readonly Vector P1, P2;

    public Line(Vector p1, Vector p2)
    {
        P1 = p1;
        P2 = p2;
    }

    public double Length2d() => (P2 - P1).XyNorm();

    public Vector GetPoint(double t) => P1 + (P2 - P1) * t;

    public override string ToString() => $"Line({P1} -> {P2})";
}

/// <summary>
/// An arc in the XY plane from <see cref="P1"/> to <see cref="P2"/> around <see cref="C"/>
/// (port of opencamlib <c>Arc</c>); z is interpolated linearly, so helical arcs work.
/// Equal start and end points make a full circle.
/// </summary>
public sealed class Arc : ISpan
{
    public readonly Vector P1, P2, C;

    /// <summary>True for counter-clockwise (G3).</summary>
    public readonly bool Ccw;

    public readonly double Radius;

    /// <summary>The swept angle in radians, ≥ 0.</summary>
    public readonly double Angle;

    public readonly double Length;

    public Arc(Vector p1, Vector p2, Vector c, bool ccw = true)
    {
        P1 = p1;
        P2 = p2;
        C = c;
        Ccw = ccw;
        Vector vs = (p1 - c).XyPerp().WithZ(0.0);
        Vector ve = (p2 - c).XyPerp().WithZ(0.0);
        Radius = vs.XyNorm();
        if ((p2 - p1).XyNorm() < 1e-9)
            Angle = 2 * Math.PI; // full circle
        else
            Angle = Math.Abs(XyIncludedAngle(vs.Normalized(), ve.Normalized(), ccw));
        Length = Angle * Radius;
    }

    private static double XyIncludedAngle(Vector v1, Vector v2, bool ccw)
    {
        double d = ccw ? 1 : -1;
        double inc = v1.Dot(v2);
        if (inc > 1.0 - 1e-10) return 0.0;
        if (inc < -1.0 + 1e-10)
        {
            inc = Math.PI;
        }
        else
        {
            inc = Math.Acos(Math.Min(1.0, inc));
            double x = v1.X * v2.Y - v1.Y * v2.X;
            if (d * x < 0) inc = 2 * Math.PI - inc;
        }
        return d * inc;
    }

    public double Length2d() => Length;

    public Vector GetPoint(double t)
    {
        if (Math.Abs(t) < 1e-14) return P1;
        if (Math.Abs(t - 1.0) < 1e-14) return P2;
        double ang = t * Angle;
        if (!Ccw) ang = -ang;
        Vector p = (P1 - C).XyRotated(ang) + C;
        return p.WithZ(P1.Z + (P2.Z - P1.Z) * t); // helical arcs
    }

    public override string ToString() => $"Arc({P1} -> {P2}, c={C}, {(Ccw ? "CCW" : "CW")})";
}

/// <summary>
/// A span along a SolveSpace rational Bézier curve (<see cref="SBezier"/>), sampled
/// uniformly by length (the counterpart of freecamlib's <c>EdgeSpan</c> for Part edges).
/// </summary>
public sealed class BezierSpan : ISpan
{
    public SBezier Curve { get; }

    private readonly double[] _u;    // curve parameter of each sample
    private readonly double[] _len;  // cumulative 3D length at each sample
    private readonly double _len2d;

    /// <param name="curve">The curve.</param>
    /// <param name="samples">Samples used for the length tables.</param>
    public BezierSpan(SBezier curve, int samples = 200)
    {
        Curve = curve;
        samples = Math.Max(2, samples);
        _u = new double[samples + 1];
        _len = new double[samples + 1];
        Vector prev = curve.PointAt(0);
        double l3 = 0, l2 = 0;
        for (int k = 0; k <= samples; k++)
        {
            double u = (double)k / samples;
            Vector p = curve.PointAt(u);
            if (k > 0)
            {
                l3 += (p - prev).Magnitude();
                l2 += (p - prev).XyNorm();
            }
            _u[k] = u;
            _len[k] = l3;
            prev = p;
        }
        _len2d = l2;
    }

    public double Length2d() => _len2d;

    public Vector GetPoint(double t)
    {
        t = Math.Clamp(t, 0.0, 1.0);
        if (t == 0.0) return Curve.Start();
        if (t == 1.0) return Curve.Finish();
        double target = t * _len[^1];
        int idx = Array.BinarySearch(_len, target);
        if (idx < 0) idx = ~idx;
        idx = Math.Clamp(idx, 1, _len.Length - 1);
        double l0 = _len[idx - 1], l1 = _len[idx];
        double f = l1 > l0 ? (target - l0) / (l1 - l0) : 0.0;
        return Curve.PointAt(_u[idx - 1] + f * (_u[idx] - _u[idx - 1]));
    }
}

/// <summary>
/// A list of spans: the XY pattern for <see cref="PathDropCutter"/> (port of opencamlib
/// <c>Path</c>). Built from point lists, toolpaths/G-code, SolveSpace curves
/// (<see cref="SBezier"/>, <see cref="SBezierList"/>) or contours (<see cref="SContour"/>,
/// <see cref="SPolygon"/>).
/// </summary>
public sealed class SpanPath
{
    public List<ISpan> SpanList { get; } = new();

    public int Count => SpanList.Count;

    public void Append(ISpan span) => SpanList.Add(span);

    /// <summary>Appends a SolveSpace curve: a straight one as a <see cref="Line"/>, a
    /// circular arc in a horizontal plane as an exact <see cref="Arc"/>, any other as a
    /// <see cref="BezierSpan"/>.</summary>
    public void Append(SBezier curve)
    {
        Vector s = curve.Start(), e = curve.Finish();
        if (curve.Deg == 1)
        {
            if ((e - s).Magnitude() > 0) SpanList.Add(new Line(s, e));
            return;
        }
        if (Math.Abs(s.Z - e.Z) < Eps.Length && curve.IsInPlane(Vector.UnitZ, s.Z) &&
            curve.IsCircle(Vector.UnitZ, out Vector center, out _))
        {
            Vector tangent = curve.TangentAt(0);
            bool ccw = (s - center).Cross(tangent).Z > 0;
            SpanList.Add(new Arc(s, e, center.WithZ(s.Z), ccw));
            return;
        }
        SpanList.Add(new BezierSpan(curve));
    }

    // ---- factories -------------------------------------------------------------------

    /// <summary>Polyline through <paramref name="points"/>.</summary>
    public static SpanPath FromPoints(IEnumerable<Vector> points)
    {
        var sp = new SpanPath();
        Vector? prev = null;
        foreach (Vector p in points)
        {
            if (prev is Vector a && (p - a).Magnitude() > 0) sp.Append(new Line(a, p));
            prev = p;
        }
        return sp;
    }

    /// <summary>
    /// From a toolpath: G0/G1/G2/G3 moves become spans; arc centres use the relative
    /// I/J offsets; canned drilling cycles are expanded into moves. Other commands are ignored.
    /// </summary>
    /// <param name="path">The toolpath.</param>
    /// <param name="includeRapids">Whether G0 moves become spans.</param>
    /// <param name="start">Start position; by default the first move only sets the position.</param>
    public static SpanPath FromToolpath(Toolpath path, bool includeRapids = true, Vector? start = null)
    {
        var sp = new SpanPath();
        Vector? cur = start;
        if (path.HasCannedCycles) path = path.ExpandCannedCycles();
        foreach (ToolpathCommand cmd in path.Commands)
        {
            if (!cmd.IsMove) continue;
            string name = cmd.NormalizedName;
            Vector bas = cur ?? Vector.Zero;
            var nxt = new Vector(cmd.X ?? bas.X, cmd.Y ?? bas.Y, cmd.Z ?? bas.Z);
            if (cur is not Vector c0)
            {
                cur = nxt;
                continue;
            }
            if (name == "G0" && !includeRapids)
            {
                cur = nxt;
                continue;
            }
            if (name is "G2" or "G3")
            {
                var c = new Vector(c0.X + (cmd.I ?? 0.0), c0.Y + (cmd.J ?? 0.0), c0.Z);
                sp.Append(new Arc(c0, nxt, c, name == "G3"));
            }
            else if ((nxt - c0).XyNorm() > 0)
            {
                sp.Append(new Line(c0, nxt));
            }
            cur = nxt;
        }
        return sp;
    }

    /// <summary>From G-code text (see <see cref="Toolpath.ParseGCode"/>).</summary>
    public static SpanPath FromGCode(string gcode, bool includeRapids = true) =>
        FromToolpath(Toolpath.ParseGCode(gcode), includeRapids);

    /// <summary>From SolveSpace curves, in the given order.</summary>
    public static SpanPath FromBeziers(IEnumerable<SBezier> curves)
    {
        var sp = new SpanPath();
        foreach (SBezier c in curves) sp.Append(c);
        return sp;
    }

    /// <summary>From a SolveSpace curve list (e.g. <c>Sketch2D.ToBeziers()</c>).</summary>
    public static SpanPath FromBeziers(SBezierList curves) => FromBeziers(curves.L);

    /// <summary>From the loops of a SolveSpace loop set.</summary>
    public static SpanPath FromLoops(SBezierLoopSet loops) => FromBeziers(loops.L.SelectMany(l => l.L));

    /// <summary>A closed contour as a polyline (closed if its points do not already
    /// repeat the first one).</summary>
    public static SpanPath FromContour(SContour contour)
    {
        var pts = contour.Points.ToList();
        if (pts.Count > 1 && !pts[0].Equals(pts[^1])) pts.Add(pts[0]);
        return FromPoints(pts);
    }

    /// <summary>All contours of a polygon, one after another.</summary>
    public static SpanPath FromPolygon(SPolygon polygon)
    {
        var sp = new SpanPath();
        foreach (SContour c in polygon.L) sp.SpanList.AddRange(FromContour(c).SpanList);
        return sp;
    }

    public override string ToString() => $"SpanPath({SpanList.Count} spans)";
}
