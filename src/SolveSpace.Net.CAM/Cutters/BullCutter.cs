using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// Toroidal (bull-nose) cutter: flat bottom of radius <c>d/2 - r</c> and corner radius
/// <c>r</c> (port of opencamlib <c>BullCutter</c>).
/// </summary>
public sealed class BullCutter : MillingCutter
{
    /// <summary>Radius of the flat part.</summary>
    public double Radius1 { get; }

    /// <summary>Corner (torus tube) radius.</summary>
    public double Radius2 { get; }

    /// <param name="diameter">Cutter diameter.</param>
    /// <param name="cornerRadius">Corner radius, <c>0 &lt; r &lt; diameter/2</c>.</param>
    /// <param name="length">Cutting length.</param>
    /// <exception cref="ArgumentException">Invalid sizes.</exception>
    public BullCutter(double diameter, double cornerRadius, double length = 10.0)
    {
        Diameter = diameter;
        Radius = diameter / 2.0;
        Radius1 = diameter / 2.0 - cornerRadius;
        Radius2 = cornerRadius;
        if (Diameter <= 0.0 || Radius1 <= 0.0 || Radius2 <= 0.0 || length <= 0.0)
            throw new ArgumentException("BullCutter: need diameter > 0, 0 < cornerRadius < diameter/2, length > 0");
        Length = length;
        XyNormalLength = Radius1;
        NormalLength = Radius2;
        CenterHeight = Radius2;
    }

    public override double Height(double r)
    {
        if (r <= Radius1) return 0.0;
        if (r <= Radius) return Radius2 - Math.Sqrt(Math.Max(0.0, Radius2 * Radius2 - Numeric.Square(r - Radius1)));
        return -1.0;
    }

    public override double Width(double h) =>
        h >= Radius2 ? Radius : Radius1 + Math.Sqrt(Math.Max(0.0, Radius2 * Radius2 - Numeric.Square(Radius2 - h)));

    public override MillingCutter OffsetCutter(double d) => new BullCutter(Diameter + 2 * d, Radius2 + d, Length + d);

    protected override (double ccU, double clZ) SingleEdgeDropCanonical(Vector u1, Vector u2)
    {
        if (Numeric.IsZeroTol(u1.Z - u2.Z))
            return (0.0, u1.Z - Height(u1.Y)); // horizontal edge
        // general case: the torus touches a sloped edge -> offset ellipse
        double bAxis = Radius2;
        double theta = Math.Atan((u2.Z - u1.Z) / (u2.X - u1.X));
        double aAxis = Math.Abs(Radius2 / Math.Sin(theta));
        var e = new Ellipse(new Vector(0, u1.Y, 0), aAxis, bAxis, Radius1);
        e.SolverBrent();
        e.SetEllipsePositionHi(u1, u2);
        Vector ellCcp = e.EPointHi();
        Vector ccU = VectorOps.ClosestPoint(ellCcp, u1, u2);
        return (ccU.X, e.GetCenterZ() - Radius2);
    }

    protected override bool GeneralEdgePush(Fiber f, Interval i, Vector p1, Vector p2)
    {
        if (Numeric.IsZeroTol((p2 - p1).XyNorm())) return false; // vertical edge
        if (Numeric.IsZeroTol(p2.Z - p1.Z)) return false;        // horizontal edge (HorizEdgePush)
        double tplane = (f.P1.Z + Radius2 - p1.Z) / (p2.Z - p1.Z);
        Vector ellCenter = p1 + (p2 - p1) * tplane;
        Vector majorDir = new Vector(p2.X - p1.X, p2.Y - p1.Y, 0.0).XyNormalized();
        Vector minorDir = majorDir.XyPerp();
        double theta = Math.Atan((p2.Z - p1.Z) / (p2 - p1).XyNorm());
        double majorLength = Math.Abs(Radius2 / Math.Sin(theta));
        double minorLength = Radius2;
        var e = new AlignedEllipse(ellCenter, majorLength, minorLength, Radius1, majorDir, minorDir);
        if (!e.AlignedSolver(f)) return false;
        bool result = false;
        var down = new Vector(0, 0, CenterHeight);
        foreach (var (epnt, oepnt) in new[] { (e.EPoint1(), e.OePoint1()), (e.EPoint2(), e.OePoint2()) })
        {
            var cc = new CCPoint(VectorOps.ClosestPoint(epnt, p1, p2), CCType.EdgePos);
            Vector cl = oepnt - down;
            if (i.UpdateIfCCInEdgeAndTrue(f.TVal(cl), cc, p1, p2, true)) result = true;
        }
        return result;
    }

    public override string ToString() =>
        $"BullCutter(d={Diameter:G6}, r1={Radius1:G6}, r2={Radius2:G6}, L={Length:G6})";
}
