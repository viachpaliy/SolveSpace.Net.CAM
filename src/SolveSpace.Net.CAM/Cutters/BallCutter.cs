using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>Spherical (ball nose) cutter (port of opencamlib <c>BallCutter</c>).</summary>
public sealed class BallCutter : MillingCutter
{
    /// <param name="diameter">Cutter diameter.</param>
    /// <param name="length">Cutting length.</param>
    /// <exception cref="ArgumentException">A size is not positive.</exception>
    public BallCutter(double diameter, double length = 10.0)
    {
        if (diameter <= 0.0 || length <= 0.0)
            throw new ArgumentException("BallCutter: diameter and length must be > 0");
        Diameter = diameter;
        Radius = diameter / 2.0;
        Length = length;
        NormalLength = Radius;
        XyNormalLength = 0.0;
        CenterHeight = Radius;
    }

    public override double Height(double r) => Radius - Math.Sqrt(Math.Max(0.0, Radius * Radius - r * r));

    public override double Width(double h) =>
        h >= Radius ? Radius : Math.Sqrt(Math.Max(0.0, Radius * Radius - (Radius - h) * (Radius - h)));

    public override MillingCutter OffsetCutter(double d) => new BallCutter(Diameter + 2 * d, Length + d);

    protected override (double ccU, double clZ) SingleEdgeDropCanonical(Vector u1, Vector u2)
    {
        double s = Math.Sqrt(Math.Max(0.0, Radius * Radius - u1.Y * u1.Y));
        Vector normal = new Vector(u2.Z - u1.Z, -(u2.X - u1.X), 0.0).XyNormalized();
        if (normal.Y < 0) normal = new Vector(-normal.X, -normal.Y, 0.0);
        var cc = new Vector(-s * normal.X, u1.Y, 0.0);
        cc = cc.WithZ(VectorOps.ZProjectOntoEdge(cc, u1, u2));
        double clZ = cc.Z + s * normal.Y - Radius;
        return (cc.X, clZ);
    }

    /// <summary>Intersects the fiber, raised by the radius, with a cylinder around the edge.</summary>
    protected override bool GeneralEdgePush(Fiber f, Interval i, Vector p1, Vector p2)
    {
        if (Numeric.IsZeroTol((p2 - p1).XyNorm())) return false; // vertical edge
        var up = new Vector(0, 0, Radius);
        Vector ufp1 = f.P1 + up;
        Vector ufp2 = f.P2 + up;
        Vector ab = p2 - p1;
        Vector ao = ufp1 - p1;
        Vector aoXab = ao.Cross(ab);
        Vector vXab = (ufp2 - ufp1).Cross(ab);
        double ab2 = ab.Dot(ab);
        double a = vXab.Dot(vXab);
        double b = 2.0 * vXab.Dot(aoXab);
        double c = aoXab.Dot(aoXab) - Radius * Radius * ab2;
        if (a == 0.0) return false; // fiber parallel to the edge
        double discr = b * b - 4 * a * c;
        bool result = false;
        if (Numeric.IsZeroTol(discr))
        {
            if (BallCC(-b / (2 * a), p1, p2, f, i)) result = true;
        }
        else if (discr > 0.0)
        {
            double sq = Math.Sqrt(discr);
            if (BallCC((-b + sq) / (2 * a), p1, p2, f, i)) result = true;
            if (BallCC((-b - sq) / (2 * a), p1, p2, f, i)) result = true;
        }
        return result;
    }

    private bool BallCC(double t, Vector p1, Vector p2, Fiber f, Interval i)
    {
        Vector clCenter = f.Point(t) + new Vector(0, 0, Radius);
        Vector ccp = VectorOps.ClosestPoint(clCenter, p1, p2);
        return i.UpdateIfCCInEdgeAndTrue(t, new CCPoint(ccp, CCType.EdgeBall), p1, p2, clCenter.Z - ccp.Z >= 0);
    }

    public override string ToString() => $"BallCutter(d={Diameter:G6}, r={Radius:G6}, L={Length:G6})";
}
