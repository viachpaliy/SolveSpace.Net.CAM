using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// Operations on <see cref="Vector"/> that opencamlib's <c>Point</c> offers and
/// SolveSpace's <see cref="Vector"/> lacks (XY-plane norms, projections, ...).
/// <see cref="Vector"/> is immutable, so all of these return new values.
/// </summary>
public static class VectorOps
{
    /// <summary>A copy with the z component replaced.</summary>
    public static Vector WithZ(this Vector v, double z) => new(v.X, v.Y, z);

    /// <summary><c>v / |v|</c>; a null vector stays null.</summary>
    public static Vector Normalized(this Vector v)
    {
        double n = v.Magnitude();
        return n == 0.0 ? v : new Vector(v.X / n, v.Y / n, v.Z / n);
    }

    /// <summary>Length of the XY projection.</summary>
    public static double XyNorm(this Vector v) => Math.Sqrt(v.X * v.X + v.Y * v.Y);

    /// <summary>Scales <paramref name="v"/> so that its XY projection has unit length
    /// (z is scaled too, as opencamlib's <c>Point::xyNormalize</c> does).</summary>
    public static Vector XyNormalized(this Vector v)
    {
        double n = v.XyNorm();
        return n == 0.0 ? v : new Vector(v.X / n, v.Y / n, v.Z / n);
    }

    /// <summary>The XY part rotated by +90°, z kept.</summary>
    public static Vector XyPerp(this Vector v) => new(-v.Y, v.X, v.Z);

    /// <summary>The XY part rotated by <paramref name="angle"/> radians, z kept.</summary>
    public static Vector XyRotated(this Vector v, double angle)
    {
        double c = Math.Cos(angle), s = Math.Sin(angle);
        return new Vector(v.X * c - v.Y * s, v.X * s + v.Y * c, v.Z);
    }

    /// <summary>Distance between the XY projections of two points.</summary>
    public static double XyDistance(Vector a, Vector b)
    {
        double dx = a.X - b.X, dy = a.Y - b.Y;
        return Math.Sqrt(dx * dx + dy * dy);
    }

    /// <summary>XY distance from <paramref name="p"/> to the infinite line through
    /// <paramref name="p1"/>, <paramref name="p2"/>; -1 when those coincide in XY.</summary>
    public static double XyDistanceToLine(Vector p, Vector p1, Vector p2)
    {
        double dx = p2.X - p1.X, dy = p2.Y - p1.Y;
        double ln = Math.Sqrt(dx * dx + dy * dy);
        if (ln == 0.0) return -1.0;
        return Math.Abs((dy * (p1.X - p.X) - dx * (p1.Y - p.Y)) / ln);
    }

    /// <summary>Point on the 3D line p1-p2 closest to <paramref name="p"/>.</summary>
    public static Vector ClosestPoint(Vector p, Vector p1, Vector p2)
    {
        Vector v = p2 - p1;
        double vv = v.Dot(v);
        if (vv == 0.0) return p1;
        double u = (p - p1).Dot(v) / vv;
        return p1 + v * u;
    }

    /// <summary>Point (with z = 0) on the line p1-p2 closest to <paramref name="p"/> in XY.</summary>
    public static Vector XyClosestPoint(Vector p, Vector p1, Vector p2)
    {
        double vx = p2.X - p1.X, vy = p2.Y - p1.Y;
        double vv = vx * vx + vy * vy;
        if (Numeric.IsZeroTol(Math.Sqrt(vv))) return new Vector(p1.X, p1.Y, 0.0);
        double u = ((p.X - p1.X) * vx + (p.Y - p1.Y) * vy) / vv;
        return new Vector(p1.X + u * vx, p1.Y + u * vy, 0.0);
    }

    /// <summary>True if <paramref name="p"/> is right of the directed XY line p1 → p2.</summary>
    public static bool IsRight(Vector p, Vector p1, Vector p2)
    {
        double t = (p2.Y - p1.Y) * (p.X - p1.X) - (p2.X - p1.X) * (p.Y - p1.Y);
        return t > 1e-14;
    }

    /// <summary>True if <paramref name="p"/> lies strictly inside triangle
    /// <paramref name="t"/> in the XY projection.</summary>
    public static bool IsInsideTriangle(Vector p, Triangle t)
    {
        Vector a = t.P0, b = t.P1, c = t.P2;
        double denU = a.Y * c.X - a.X * c.Y + (c.Y - a.Y) * b.X + (a.X - c.X) * b.Y;
        double denV = a.X * b.Y - a.Y * b.X + (a.Y - b.Y) * c.X + (b.X - a.X) * c.Y;
        if (denU == 0.0 || denV == 0.0) return false;
        double u = (a.Y * c.X - a.X * c.Y + (c.Y - a.Y) * p.X + (a.X - c.X) * p.Y) / denU;
        double v = (a.X * b.Y - a.Y * b.X + (a.Y - b.Y) * p.X + (b.X - a.X) * p.Y) / denV;
        return u > 0.0 && v > 0.0 && u + v < 1.0;
    }

    /// <summary>True if the projection of <paramref name="p"/> onto the segment p1-p2
    /// lies within the segment.</summary>
    public static bool IsInsideEdge(Vector p, Vector p1, Vector p2)
    {
        Vector d = p2 - p1;
        double dd = d.Dot(d);
        if (dd == 0.0) return false;
        double t = (p - p1).Dot(d) / dd;
        return t >= 0.0 && t <= 1.0;
    }

    /// <summary>z of the point on edge p1-p2 that has the x (or y) of <paramref name="p"/>.</summary>
    public static double ZProjectOntoEdge(Vector p, Vector p1, Vector p2)
    {
        double dx = p2.X - p1.X, dy = p2.Y - p1.Y;
        double t;
        if (Math.Abs(dx) > Math.Abs(dy)) t = (p.X - p1.X) / dx;
        else if (dy != 0.0) t = (p.Y - p1.Y) / dy;
        else return p1.Z;
        return p1.Z + t * (p2.Z - p1.Z);
    }

    /// <summary>Parallel to the X axis (within <see cref="Numeric.Tolerance"/>).</summary>
    public static bool IsXParallel(this Vector v) => Numeric.IsZeroTol(v.Y) && Numeric.IsZeroTol(v.Z);

    /// <summary>Parallel to the Y axis (within <see cref="Numeric.Tolerance"/>).</summary>
    public static bool IsYParallel(this Vector v) => Numeric.IsZeroTol(v.X) && Numeric.IsZeroTol(v.Z);

    /// <summary>Exactly parallel to the Z axis.</summary>
    public static bool IsZParallel(this Vector v) => v.X == 0.0 && v.Y == 0.0;
}
