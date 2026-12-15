using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>Conical cutter with a sharp tip, a V-bit (port of opencamlib <c>ConeCutter</c>).</summary>
public sealed class ConeCutter : MillingCutter
{
    /// <summary>Half cone angle in radians.</summary>
    public double Angle { get; }

    /// <param name="diameter">Diameter at the top of the cone.</param>
    /// <param name="angle"><b>Half</b> cone angle in radians (a 90° V-bit has angle = π/4).</param>
    /// <param name="length">Length of the cylindrical part above the cone.</param>
    /// <exception cref="ArgumentException">Invalid sizes.</exception>
    public ConeCutter(double diameter, double angle, double length = 10.0)
    {
        if (diameter <= 0.0 || !(angle > 0.0 && angle < Math.PI / 2))
            throw new ArgumentException("ConeCutter: need diameter > 0 and 0 < angle < pi/2");
        Diameter = diameter;
        Radius = diameter / 2.0;
        Angle = angle;
        CenterHeight = Radius / Math.Tan(angle);
        Length = CenterHeight + length;
        XyNormalLength = Radius;
        NormalLength = 0.0;
    }

    public override double Height(double r) => r / Math.Tan(Angle);

    public override double Width(double h) => h < CenterHeight ? h * Math.Tan(Angle) : Radius;

    public override MillingCutter OffsetCutter(double d) => new BallConeCutter(2 * d, Diameter + 2 * d, Angle);

    // ---------------------------------------------------------- drop-cutter

    public override bool FacetContact(CLPoint cl, Triangle t, out double tipZ, out CCPoint cc)
    {
        Vector normal = t.UpNormal();
        if (Numeric.IsZeroTol(normal.Z))
        {
            tipZ = 0;
            cc = default;
            return false;
        }
        if (Numeric.IsZeroTol(normal.X) && Numeric.IsZeroTol(normal.Y))
        {
            tipZ = t.P0.Z;
            cc = new CCPoint(new Vector(cl.X, cl.Y, t.P0.Z), CCType.FacetTip);
            return true;
        }
        double a = normal.X, b = normal.Y, c = normal.Z;
        double d = -normal.Dot(t.P0);
        Vector xyn = new Vector(normal.X, normal.Y, 0.0).XyNormalized();
        // contact with the rim of the cone base
        Vector cyl = cl.Position - xyn * Radius;
        cyl = cyl.WithZ((1.0 / c) * (-d - a * cyl.X - b * cyl.Y));
        double cylClZ = cyl.Z - CenterHeight;
        // contact with the tip
        var tip = new Vector(cl.X, cl.Y, (1.0 / c) * (-d - a * cl.X - b * cl.Y));
        // On an infinite plane only the higher of the two is the real contact. (opencamlib
        // tests both; a tip contact inside the facet then hides a higher rim contact outside
        // it, and the edge tests are skipped -> gouge.)
        if (tip.Z >= cylClZ)
        {
            tipZ = tip.Z;
            cc = new CCPoint(tip, CCType.FacetTip);
        }
        else
        {
            tipZ = cylClZ;
            cc = new CCPoint(cyl, CCType.FacetCyl);
        }
        return true;
    }

    protected override (double ccU, double clZ) SingleEdgeDropCanonical(Vector u1, Vector u2)
    {
        double d = u1.Y;
        double m = (u2.Z - u1.Z) / (u2.X - u1.X);
        double r = Radius;
        double l = CenterHeight;
        double xu = Math.Sqrt(Math.Max(0.0, r * r - d * d));
        double den = Math.Sqrt(xu * xu + d * d);
        double mu = den > 0 ? (l / r) * xu / den : 0.0;
        bool hyperbolaCase = Math.Abs(m) <= Math.Abs(mu);
        double ccu = hyperbolaCase
            ? Numeric.Sign(m) * Math.Sqrt(r * r * m * m * d * d / (l * l - r * r * m * m))
            : Numeric.Sign(m) * xu;
        var cc = new Vector(ccu, d, 0.0);
        cc = cc.WithZ(VectorOps.ZProjectOntoEdge(cc, u1, u2));
        double clZ = hyperbolaCase
            ? cc.Z - l + (r - Math.Sqrt(ccu * ccu + d * d)) / Math.Tan(Angle)
            : cc.Z - l;
        return (ccu, clZ);
    }

    // ---------------------------------------------------------- push-cutter

    public override bool FacetPush(Fiber f, Interval i, Triangle t)
    {
        bool result = false;
        if (GeneralFacetPush(0, 0, 0, f, i, t)) result = true;                          // tip
        if (GeneralFacetPush(0, CenterHeight, XyNormalLength, f, i, t)) result = true;  // base
        return result;
    }

    protected override bool GeneralEdgePush(Fiber f, Interval i, Vector p1, Vector p2)
    {
        if (Numeric.IsZeroTol(p2.Z - p1.Z)) return false;
        bool result = false;
        double tTip = (f.P1.Z - p1.Z) / (p2.Z - p1.Z);
        Vector pTip = p1 + (p2 - p1) * tTip;
        double tBase = (f.P1.Z + CenterHeight - p1.Z) / (p2.Z - p1.Z);
        Vector pBase = (p1 + (p2 - p1) * tBase).WithZ(f.P1.Z);
        double l = (pBase - pTip).XyNorm();
        double r = Radius;

        // circle (cone base) / fiber intersection
        double dbase = VectorOps.XyDistanceToLine(pBase, f.P1, f.P2);
        if (dbase >= 0.0 && dbase <= r)
        {
            double dx = f.P2.X - f.P1.X;
            double dy = f.P2.Y - f.P1.Y;
            double dr2 = dx * dx + dy * dy;
            double det = (f.P1.X - pBase.X) * (f.P2.Y - pBase.Y) - (f.P2.X - pBase.X) * (f.P1.Y - pBase.Y);
            double discr = r * r * dr2 - det * det;
            if (discr >= 0.0)
            {
                if (discr == 0.0)
                {
                    var pt = new Vector(det * dy / dr2 + pBase.X, -det * dx / dr2 + pBase.Y, 0.0);
                    if (CircleCC(f.TVal(pt), p1, p2, f, i)) result = true;
                }
                else
                {
                    double sq = Math.Sqrt(discr);
                    var pos = new Vector((det * dy + Numeric.Sign(dy) * dx * sq) / dr2 + pBase.X,
                                         (-det * dx + Math.Abs(dy) * sq) / dr2 + pBase.Y, 0.0);
                    var neg = new Vector((det * dy - Numeric.Sign(dy) * dx * sq) / dr2 + pBase.X,
                                         (-det * dx - Math.Abs(dy) * sq) / dr2 + pBase.Y, 0.0);
                    if (CircleCC(f.TVal(pos), p1, p2, f, i)) result = true;
                    if (CircleCC(f.TVal(neg), p1, p2, f, i)) result = true;
                }
            }
        }

        // cone surface: tangent lines from the tip to the base circle
        if (l > r)
        {
            Vector pMid = ((pBase + pTip) * 0.5).WithZ(f.P1.Z);
            double rTang = l / 2.0;
            Vector pd = (pMid - pBase).WithZ(0.0);
            double dist = pd.XyNorm();
            bool case1 = Numeric.IsZeroTol(dist) && Numeric.IsZeroTol(Math.Abs(r - rTang));
            bool case2 = dist > r + rTang;
            bool case3 = dist < Math.Abs(r - rTang);
            bool case4 = Numeric.IsZeroTol(dist - (r + rTang));
            if (!(case1 || case2 || case3 || case4))
            {
                double a = (-rTang * rTang + r * r + dist * dist) / (2.0 * dist);
                Vector v2 = pBase + pd * (a / dist);
                double h = Math.Sqrt(Math.Max(0.0, r * r - a * a));
                var ofs = new Vector(-pd.Y * (h / dist), pd.X * (h / dist), 0.0);
                if (ConeCC(v2 + ofs, pTip, pBase, p1, p2, f, i)) result = true;
                if (ConeCC(v2 - ofs, pTip, pBase, p1, p2, f, i)) result = true;
            }
        }
        return result;
    }

    private static bool ConeCC(Vector tang, Vector tip, Vector bas, Vector p1, Vector p2, Fiber f, Interval i)
    {
        if (!Numeric.XyLineLineIntersection(f.P1, f.P2, tang, tip, out double u, out double t)) return false;
        if (t >= 0.0 && t <= 1.0)
        {
            Vector ccp = bas + (tip - bas) * t;
            ccp = ccp.WithZ(VectorOps.ZProjectOntoEdge(ccp, p1, p2));
            return i.UpdateIfCCInEdgeAndTrue(u, new CCPoint(ccp, CCType.EdgeCone), p1, p2, true);
        }
        return false;
    }

    private bool CircleCC(double t, Vector p1, Vector p2, Fiber f, Interval i)
    {
        double tCc = (f.P1.Z + CenterHeight - p1.Z) / (p2.Z - p1.Z);
        Vector ccp = p1 + (p2 - p1) * tCc;
        return i.UpdateIfCCInEdgeAndTrue(t, new CCPoint(ccp, CCType.EdgeConeBase), p1, p2, true);
    }

    public override string ToString() => $"ConeCutter(d={Diameter:G6}, angle={Angle:G6}, L={Length:G6})";
}
