using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>Cylindrical (flat end) cutter (port of opencamlib <c>CylCutter</c>).</summary>
public sealed class CylCutter : MillingCutter
{
    /// <param name="diameter">Cutter diameter.</param>
    /// <param name="length">Cutting length (height of the cutter).</param>
    /// <exception cref="ArgumentException">A size is not positive.</exception>
    public CylCutter(double diameter, double length = 10.0)
    {
        if (diameter <= 0.0 || length <= 0.0)
            throw new ArgumentException("CylCutter: diameter and length must be > 0");
        Diameter = diameter;
        Radius = diameter / 2.0;
        Length = length;
        XyNormalLength = Radius;
        NormalLength = 0.0;
        CenterHeight = 0.0;
    }

    public override double Height(double r) => r <= Radius ? 0.0 : -1.0;

    public override double Width(double h) => Radius;

    public override MillingCutter OffsetCutter(double d) => new BullCutter(Diameter + 2 * d, d, Length + d);

    protected override (double ccU, double clZ) SingleEdgeDropCanonical(Vector u1, Vector u2)
    {
        double s = Math.Sqrt(Math.Max(0.0, Radius * Radius - u1.Y * u1.Y));
        var cc1 = new Vector(s, u1.Y, 0.0);
        var cc2 = new Vector(-s, u1.Y, 0.0);
        double z1 = VectorOps.ZProjectOntoEdge(cc1, u1, u2);
        double z2 = VectorOps.ZProjectOntoEdge(cc2, u1, u2);
        return z1 > z2 ? (cc1.X, z1) : (cc2.X, z2);
    }

    public override bool VertexPush(Fiber f, Interval i, Triangle t)
    {
        bool result = base.VertexPush(f, i, t);
        // the flat bottom also hits the points where the triangle crosses the fiber plane
        if (t.ZSliceVerts(f.P1.Z, out Vector a, out Vector b))
        {
            if (SingleVertexPush(f, i, a.WithZ(f.P1.Z), CCType.VertexCyl)) result = true;
            if (SingleVertexPush(f, i, b.WithZ(f.P1.Z), CCType.VertexCyl)) result = true;
        }
        return result;
    }

    public override string ToString() => $"CylCutter(d={Diameter:G6}, L={Length:G6})";
}
