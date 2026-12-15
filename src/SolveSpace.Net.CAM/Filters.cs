using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// Removes points that lie (within the tolerance) on the line between their neighbours,
/// so that long straight runs become single moves (port of opencamlib <c>LineCLFilter</c>).
/// </summary>
public sealed class LineCLFilter
{
    private List<CLPoint> _clpoints = new();
    private double _tol;

    public LineCLFilter(double tolerance = 0.01) { _tol = tolerance; }

    public void AddCLPoint(CLPoint p) => _clpoints.Add(p);

    public void AddCLPoint(Vector p) => _clpoints.Add(new CLPoint(p));

    public void SetTolerance(double tolerance) => _tol = tolerance;

    public List<CLPoint> GetCLPoints() => _clpoints;

    public void Run()
    {
        List<CLPoint> pts = _clpoints;
        if (pts.Count < 3) return;
        var result = new List<CLPoint> { pts[0] };
        int i0 = 0, i1 = 1, i2 = 2, lastGood = 1;
        bool even = true;
        while (i2 < pts.Count)
        {
            Vector p = VectorOps.ClosestPoint(pts[i1].Position, pts[i0].Position, pts[i2].Position);
            if ((p - pts[i1].Position).Magnitude() < _tol)
            {
                lastGood = i2;
                i2++;
                if (even) i1++;
                even = !even;
            }
            else
            {
                result.Add(pts[lastGood]);
                i0 = lastGood;
                i1 = i2;
                lastGood = i1;
                i2++;
            }
        }
        result.Add(pts[^1]);
        _clpoints = result;
    }
}

/// <summary>Convenience wrappers for the filters.</summary>
public static class Filters
{
    /// <summary>Removes collinear points (see <see cref="LineCLFilter"/>).</summary>
    public static List<CLPoint> FilterCollinear(IEnumerable<CLPoint> points, double tolerance = 0.01)
    {
        var f = new LineCLFilter(tolerance);
        foreach (CLPoint p in points) f.AddCLPoint(p);
        f.Run();
        return f.GetCLPoints();
    }

    /// <summary>Removes collinear points (see <see cref="LineCLFilter"/>).</summary>
    public static List<CLPoint> FilterCollinear(IEnumerable<Vector> points, double tolerance = 0.01) =>
        FilterCollinear(points.Select(p => new CLPoint(p)), tolerance);
}
