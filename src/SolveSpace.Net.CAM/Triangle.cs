using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// A triangle of the model, with its unit normal and bounding box cached for the CAM
/// algorithms (port of opencamlib <c>Triangle</c>). Converts to and from SolveSpace's
/// <see cref="STriangle"/>.
/// </summary>
public sealed class Triangle
{
    /// <summary>The vertices.</summary>
    public readonly Vector P0, P1, P2;

    /// <summary>Unit normal; null for degenerate triangles.</summary>
    public readonly Vector N;

    /// <summary>Bounding box.</summary>
    public readonly BBox Bb;

    /// <summary>Bounding box limits.</summary>
    public readonly double XMin, XMax, YMin, YMax, ZMin, ZMax;

    /// <summary>The bounding box as <c>(minx, maxx, miny, maxy, minz, maxz)</c>, the
    /// indexing of opencamlib's <c>Bbox</c> that <see cref="KDTree"/> uses.</summary>
    internal readonly double[] Bbt;

    /// <summary>The unit triangle (1,0,0), (0,1,0), (0,0,1), as in opencamlib.</summary>
    public Triangle() : this(Vector.UnitX, Vector.UnitY, Vector.UnitZ) { }

    public Triangle(Vector p0, Vector p1, Vector p2)
    {
        P0 = p0;
        P1 = p1;
        P2 = p2;
        N = (p0 - p1).Cross(p0 - p2).Normalized();
        XMin = Math.Min(p0.X, Math.Min(p1.X, p2.X));
        XMax = Math.Max(p0.X, Math.Max(p1.X, p2.X));
        YMin = Math.Min(p0.Y, Math.Min(p1.Y, p2.Y));
        YMax = Math.Max(p0.Y, Math.Max(p1.Y, p2.Y));
        ZMin = Math.Min(p0.Z, Math.Min(p1.Z, p2.Z));
        ZMax = Math.Max(p0.Z, Math.Max(p1.Z, p2.Z));
        Bbt = [XMin, XMax, YMin, YMax, ZMin, ZMax];
        Bb = new BBox { MinP = new Vector(XMin, YMin, ZMin), MaxP = new Vector(XMax, YMax, ZMax) };
    }

    /// <summary>From a SolveSpace mesh triangle.</summary>
    public Triangle(STriangle t) : this(t.A, t.B, t.C) { }

    /// <summary>Vertex <paramref name="i"/> (0, 1 or 2).</summary>
    public Vector this[int i] => i switch
    {
        0 => P0,
        1 => P1,
        2 => P2,
        _ => throw new ArgumentOutOfRangeException(nameof(i)),
    };

    /// <summary>The three vertices.</summary>
    public Vector[] Points => [P0, P1, P2];

    /// <summary>True for a zero-area triangle (null normal).</summary>
    public bool IsDegenerate() => N.Magnitude() == 0.0;

    /// <summary>The normal, flipped if needed so that it points upwards (z ≥ 0).</summary>
    public Vector UpNormal() => N.Z < 0 ? N.Negated() : N;

    /// <summary>
    /// Intersects the triangle with the plane z = <paramref name="zcut"/>. Returns
    /// <see langword="false"/> if the plane does not cut the triangle.
    /// </summary>
    public bool ZSliceVerts(double zcut, out Vector a, out Vector b)
    {
        a = b = Vector.Zero;
        if (zcut <= ZMin || zcut >= ZMax) return false;
        Span<Vector> below = stackalloc Vector[3];
        Span<Vector> above = stackalloc Vector[3];
        int nb = 0, na = 0;
        foreach (Vector q in (ReadOnlySpan<Vector>)[P0, P1, P2])
        {
            if (q.Z <= zcut) below[nb++] = q;
            else above[na++] = q;
        }
        if (nb == 2)
        {
            Vector top = above[0];
            double t1 = (zcut - top.Z) / (below[0].Z - top.Z);
            double t2 = (zcut - top.Z) / (below[1].Z - top.Z);
            a = top + (below[0] - top) * t1;
            b = top + (below[1] - top) * t2;
            return true;
        }
        if (nb == 1)
        {
            Vector bot = below[0];
            double t1 = (zcut - above[0].Z) / (bot.Z - above[0].Z);
            double t2 = (zcut - above[1].Z) / (bot.Z - above[1].Z);
            a = above[0] + (bot - above[0]) * t1;
            b = above[1] + (bot - above[1]) * t2;
            return true;
        }
        return false;
    }

    /// <summary>A copy with every vertex mapped by <paramref name="map"/>.</summary>
    public Triangle Transformed(Func<Vector, Vector> map) => new(map(P0), map(P1), map(P2));

    /// <summary>A copy scaled, rotated by <paramref name="q"/> and then translated by
    /// <paramref name="trans"/> (as <c>SMesh.MakeFromTransformationOf</c>).</summary>
    public Triangle Transformed(Vector trans, Quaternion q, double scale = 1.0) =>
        Transformed(p => q.Rotate(p.ScaledBy(scale)).Plus(trans));

    /// <summary>As a SolveSpace mesh triangle.</summary>
    public STriangle ToSTriangle() => new(P0, P1, P2);

    public override string ToString() => $"T: {P0} {P1} {P2} n={N}";
}
