using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>
/// Converts computed points and loops into a <see cref="Toolpath"/> (port of freecamlib's
/// <c>toolpath</c> module). Feed rates are written as given (G-code expects units per
/// minute).
/// </summary>
public static class ToolpathBuilder
{
    private const double Eps = 1e-9;

    /// <summary><c>G1</c> commands through <paramref name="points"/>.</summary>
    public static List<ToolpathCommand> PointsToCommands(IEnumerable<Vector> points, double? feed = null,
                                                         bool skipDuplicates = true)
    {
        var cmds = new List<ToolpathCommand>();
        Vector? last = null;
        foreach (Vector v in points)
        {
            if (skipDuplicates && last is Vector l && (v - l).Magnitude() < Eps) continue;
            cmds.Add(ToolpathCommand.Linear(v, feed));
            last = v;
        }
        return cmds;
    }

    /// <summary><c>G1</c> commands through <paramref name="points"/>.</summary>
    public static List<ToolpathCommand> PointsToCommands(IEnumerable<CLPoint> points, double? feed = null,
                                                         bool skipDuplicates = true) =>
        PointsToCommands(points.Select(p => p.Position), feed, skipDuplicates);

    private static Vector? PolylineCommands(List<ToolpathCommand> cmds, IReadOnlyList<Vector> pts, double safeHeight,
                                            double? feed, double? plungeFeed, bool close, Vector? lastPos)
    {
        if (pts.Count == 0) return lastPos;
        Vector first = pts[0];
        if (lastPos is not Vector lp || VectorOps.XyDistance(first, lp) > Eps || Math.Abs(first.Z - lp.Z) > Eps)
        {
            cmds.Add(ToolpathCommand.Rapid(z: safeHeight));
            cmds.Add(ToolpathCommand.Rapid(first.X, first.Y));
            cmds.Add(ToolpathCommand.Linear(first, plungeFeed ?? feed));
        }
        Vector last = first;
        IEnumerable<Vector> seq = pts.Skip(1);
        if (close) seq = seq.Append(first);
        foreach (Vector v in seq)
        {
            if ((v - last).Magnitude() < Eps) continue;
            cmds.Add(ToolpathCommand.Linear(v, feed));
            last = v;
        }
        return last;
    }

    /// <summary>
    /// A toolpath from a list of polylines. Between polylines the tool retracts to
    /// <paramref name="safeHeight"/> (G0), moves above the next start point and plunges with
    /// <paramref name="plungeFeed"/>.
    /// </summary>
    /// <param name="polylines">Point lists.</param>
    /// <param name="safeHeight">Retract height.</param>
    /// <param name="feed">Horizontal feed; <see langword="null"/> writes no F word.</param>
    /// <param name="plungeFeed">Vertical feed, by default <paramref name="feed"/>.</param>
    /// <param name="close">Add the first point at the end of every polyline.</param>
    /// <param name="retract">Retract to <paramref name="safeHeight"/> at the end.</param>
    /// <param name="header">Commands put first (e.g. a comment).</param>
    public static Toolpath FromPolylines(IEnumerable<IReadOnlyList<Vector>> polylines, double safeHeight = 10.0,
                                         double? feed = null, double? plungeFeed = null, bool close = false,
                                         bool retract = true, IEnumerable<ToolpathCommand>? header = null)
    {
        var cmds = header is null ? new List<ToolpathCommand>() : header.ToList();
        Vector? last = null;
        foreach (IReadOnlyList<Vector> pl in polylines)
            last = PolylineCommands(cmds, pl, safeHeight, feed, plungeFeed, close, last);
        if (retract && cmds.Count > 0) cmds.Add(ToolpathCommand.Rapid(z: safeHeight));
        return new Toolpath(cmds);
    }

    /// <summary>
    /// A toolpath for one continuous point sequence (e.g. drop-cutter output). With
    /// <paramref name="maxStep"/>, the sequence is split (retract and re-plunge) wherever
    /// consecutive points are farther apart in XY than that.
    /// </summary>
    public static Toolpath FromCLPoints(IEnumerable<CLPoint> points, double safeHeight = 10.0, double? feed = null,
                                        double? plungeFeed = null, bool retract = true, double? maxStep = null) =>
        FromPoints(points.Select(p => p.Position), safeHeight, feed, plungeFeed, retract, maxStep);

    /// <inheritdoc cref="FromCLPoints"/>
    public static Toolpath FromPoints(IEnumerable<Vector> points, double safeHeight = 10.0, double? feed = null,
                                      double? plungeFeed = null, bool retract = true, double? maxStep = null)
    {
        var pts = points.ToList();
        var polylines = new List<IReadOnlyList<Vector>>();
        if (maxStep is double ms && pts.Count > 0)
        {
            var cur = new List<Vector> { pts[0] };
            for (int k = 1; k < pts.Count; k++)
            {
                if (VectorOps.XyDistance(pts[k - 1], pts[k]) > ms)
                {
                    polylines.Add(cur);
                    cur = new List<Vector>();
                }
                cur.Add(pts[k]);
            }
            polylines.Add(cur);
        }
        else
        {
            polylines.Add(pts);
        }
        return FromPolylines(polylines, safeHeight, feed, plungeFeed, false, retract);
    }

    /// <summary>
    /// True if the closed loop runs counter-clockwise seen from +Z. Uses SolveSpace's
    /// <see cref="SContour.SignedAreaProjdToNormal"/>, which is <i>negative</i> for a
    /// counter-clockwise contour about the normal.
    /// </summary>
    public static bool IsCounterClockwise(IReadOnlyList<Vector> loop)
    {
        var c = new SContour();
        foreach (Vector p in loop) c.AddPoint(p);
        if (loop.Count > 0 && !loop[0].Equals(loop[^1])) c.AddPoint(loop[0]);
        return c.SignedAreaProjdToNormal(Vector.UnitZ) < 0;
    }

    /// <summary>
    /// A toolpath for closed loops (waterline output).
    /// </summary>
    /// <param name="loops">The loops (first point not repeated at the end).</param>
    /// <param name="safeHeight">Retract height.</param>
    /// <param name="feed">Horizontal feed.</param>
    /// <param name="plungeFeed">Vertical feed.</param>
    /// <param name="retract">Retract at the end.</param>
    /// <param name="climb"><see langword="null"/> keeps the computed direction,
    /// <see langword="true"/> makes all loops clockwise (climb milling outside a part with
    /// a right-hand spindle), <see langword="false"/> counter-clockwise.</param>
    public static Toolpath FromLoops(IEnumerable<IReadOnlyList<Vector>> loops, double safeHeight = 10.0,
                                     double? feed = null, double? plungeFeed = null, bool retract = true,
                                     bool? climb = null)
    {
        var output = new List<IReadOnlyList<Vector>>();
        foreach (IReadOnlyList<Vector> loop in loops)
        {
            var pts = loop.ToList();
            if (climb is bool cl && pts.Count > 2 && IsCounterClockwise(pts) == cl) pts.Reverse();
            output.Add(pts);
        }
        return FromPolylines(output, safeHeight, feed, plungeFeed, true, retract);
    }

    /// <inheritdoc cref="FromLoops(IEnumerable{IReadOnlyList{Vector}}, double, double?, double?, bool, bool?)"/>
    public static Toolpath FromLoops(IEnumerable<List<Vector>> loops, double safeHeight = 10.0,
                                     double? feed = null, double? plungeFeed = null, bool retract = true,
                                     bool? climb = null) =>
        FromLoops(loops.Cast<IReadOnlyList<Vector>>(), safeHeight, feed, plungeFeed, retract, climb);

    /// <summary>A toolpath along the contours of a SolveSpace polygon (closing points are
    /// dropped).</summary>
    public static Toolpath FromPolygon(SPolygon polygon, double safeHeight = 10.0, double? feed = null,
                                       double? plungeFeed = null, bool retract = true, bool? climb = null) =>
        FromLoops(polygon.L.Select(c =>
        {
            var pts = c.Points.ToList();
            if (pts.Count > 1 && pts[0].Equals(pts[^1])) pts.RemoveAt(pts.Count - 1);
            return (IReadOnlyList<Vector>)pts;
        }), safeHeight, feed, plungeFeed, retract, climb);
}
