using SolveSpace.Geometry;
using SolveSpace.Sketch;
using SolveSpace.Surfaces;

namespace SolveSpace.CAM;

/// <summary>
/// Base class of all cutters (port of opencamlib <c>MillingCutter</c>).
/// </summary>
/// <remarks>
/// A cutter is described by its profile: <see cref="Height"/>(r) is the height of the
/// cutter surface above the tip at radius r, <see cref="Width"/>(h) the radius of the cutter
/// at height h above the tip. Two families of algorithms are implemented here:
/// <list type="bullet">
/// <item><b>drop-cutter</b>: <see cref="DropCutter"/> lowers the tool along Z at a fixed
/// (x, y) until it touches a triangle (vertex, facet and edge tests);</item>
/// <item><b>push-cutter</b>: <see cref="PushCutter"/> pushes the tool along a horizontal
/// <see cref="Fiber"/> and records where it collides.</item>
/// </list>
/// Cutters are immutable after construction, so one cutter may be used from several
/// threads at once.
/// </remarks>
public abstract class MillingCutter
{
    public double Diameter { get; protected set; }
    public double Radius { get; protected set; }
    public double Length { get; protected set; }

    /// <summary>Horizontal offset from the cutter axis to the centre of the profile arc
    /// (e.g. <c>r1</c> of a bull-nose cutter).</summary>
    protected double XyNormalLength;

    /// <summary>Radius of the profile arc (e.g. the ball radius).</summary>
    protected double NormalLength;

    /// <summary>Height of the centre of the profile arc above the tip.</summary>
    protected double CenterHeight;

    public double GetDiameter() => Diameter;
    public double GetRadius() => Radius;
    public double GetLength() => Length;

    /// <summary>Height of the cutter surface above the tip at radius <paramref name="r"/>;
    /// negative outside the cutter.</summary>
    public abstract double Height(double r);

    /// <summary>Radius of the cutter at height <paramref name="h"/> above the tip.</summary>
    public abstract double Width(double h);

    /// <summary>A cutter that is <paramref name="d"/> larger in every direction.</summary>
    public virtual MillingCutter OffsetCutter(double d) =>
        throw new NotSupportedException($"OffsetCutter() is not available for {GetType().Name}");

    // ---------------------------------------------------------------- shape

    /// <summary>
    /// The cutter as a solid of revolution (tip at the origin, axis +Z), built with
    /// SolveSpace's <see cref="SolidBuilder.Revolve(SBezierList, Vector, Vector, double, double, RgbaColor?)"/>;
    /// useful for display and simulation.
    /// </summary>
    /// <param name="segments">Number of profile segments between the axis and the radius.</param>
    /// <param name="chordTol">Chord tolerance of the mesh; 0 for the global default.</param>
    public Solid ToSolid(int segments = 24, double chordTol = 0)
    {
        var pts = new List<Vector> { Vector.Zero };
        for (int k = 1; k <= segments; k++)
        {
            double r = Radius * k / segments;
            pts.Add(new Vector(r, 0, Height(Math.Min(r, Radius))));
        }
        double top = Math.Max(Length, pts[^1].Z + 1e-3);
        pts.Add(new Vector(Radius, 0, top));
        pts.Add(new Vector(0, 0, top));
        var clean = new List<Vector> { pts[0] };
        foreach (Vector p in pts.Skip(1))
        {
            if ((p - clean[^1]).Magnitude() > 1e-9) clean.Add(p);
        }
        var profile = new SBezierList();
        for (int i = 0; i < clean.Count; i++)
            profile.L.Add(SBezier.From(clean[i], clean[(i + 1) % clean.Count]));
        return SolidBuilder.Revolve(profile, Vector.Zero, Vector.UnitZ, 2 * Math.PI, chordTol);
    }

    // ---------------------------------------------------------------- overlap

    /// <summary>True if the cutter's XY square at <paramref name="cl"/> overlaps the
    /// triangle's bounding box.</summary>
    public bool Overlaps(CLPoint cl, Triangle t)
    {
        double r = Radius;
        return !(t.XMax < cl.X - r || t.XMin > cl.X + r || t.YMax < cl.Y - r || t.YMin > cl.Y + r);
    }

    // ============================================================ DROP-CUTTER

    /// <summary>
    /// Drops the cutter at <paramref name="cl"/> onto triangle <paramref name="t"/>;
    /// <c>cl.Z</c> is raised if the triangle is hit.
    /// </summary>
    /// <returns><see langword="true"/> on contact.</returns>
    public virtual bool DropCutter(CLPoint cl, Triangle t)
    {
        bool facet = false, vertex = false, edge = false;
        if (cl.Below(t))
        {
            facet = FacetDrop(cl, t);
            if (!facet)
            {
                vertex = VertexDrop(cl, t);
                if (cl.Below(t)) edge = EdgeDrop(cl, t);
            }
        }
        return facet || vertex || edge;
    }

    /// <summary>Drops against every triangle of <paramref name="surf"/> (brute force).</summary>
    public bool DropCutterSTL(CLPoint cl, STLSurf surf)
    {
        bool result = false;
        foreach (Triangle t in surf)
        {
            if (DropCutter(cl, t)) result = true;
        }
        return result;
    }

    public virtual bool VertexDrop(CLPoint cl, Triangle t)
    {
        bool result = false;
        foreach (Vector p in t.Points)
        {
            double q = VectorOps.XyDistance(cl.Position, p);
            if (q <= Radius && cl.LiftZ(p.Z - Height(q), new CCPoint(p, CCType.Vertex)))
                result = true;
        }
        return result;
    }

    public virtual bool FacetDrop(CLPoint cl, Triangle t)
    {
        if (!FacetContact(cl, t, out double z, out CCPoint cc)) return false;
        return cl.LiftZIfInFacet(z, cc, t);
    }

    /// <summary>
    /// Contact of the cutter at (cl.X, cl.Y) with the <i>infinite plane</i> of
    /// <paramref name="t"/>: the tip height and the contact point. Whether the contact lies
    /// inside the triangle is not checked.
    /// </summary>
    /// <returns><see langword="false"/> for a vertical plane.</returns>
    public virtual bool FacetContact(CLPoint cl, Triangle t, out double tipZ, out CCPoint cc)
    {
        Vector normal = t.UpNormal();
        if (Numeric.IsZeroTol(normal.Z))
        {
            tipZ = 0;
            cc = default;
            return false; // vertical facet
        }
        if (Numeric.IsZeroTol(normal.X) && Numeric.IsZeroTol(normal.Y))
        {
            // horizontal facet
            tipZ = t.P0.Z;
            cc = new CCPoint(new Vector(cl.X, cl.Y, t.P0.Z), CCType.Facet);
            return true;
        }
        double d = -normal.Dot(t.P0);
        normal = normal.Normalized();
        Vector xyNormal = new Vector(normal.X, normal.Y, 0.0).XyNormalized();
        Vector radiusVector = xyNormal * XyNormalLength + normal * NormalLength;
        Vector c = cl.Position - radiusVector;
        c = c.WithZ((1.0 / normal.Z) * (-d - normal.X * c.X - normal.Y * c.Y));
        tipZ = c.Z + radiusVector.Z - CenterHeight;
        cc = new CCPoint(c, CCType.Facet);
        return true;
    }

    public virtual bool EdgeDrop(CLPoint cl, Triangle t)
    {
        bool result = false;
        for (int n = 0; n < 3; n++)
        {
            Vector p1 = t[n], p2 = t[(n + 1) % 3];
            if (!Numeric.IsZeroTol(p1.X - p2.X) || !Numeric.IsZeroTol(p1.Y - p2.Y))
            {
                double d = VectorOps.XyDistanceToLine(cl.Position, p1, p2);
                if (d <= Radius && SingleEdgeDrop(cl, p1, p2, d)) result = true;
            }
        }
        return result;
    }

    protected bool SingleEdgeDrop(CLPoint cl, Vector p1, Vector p2, double d)
    {
        Vector v = p2 - p1;
        Vector vxy = new Vector(v.X, v.Y, 0.0).XyNormalized();
        Vector sc = VectorOps.XyClosestPoint(cl.Position, p1, p2);
        // canonical coordinates: edge along X at y = d
        var u1 = new Vector((p1 - sc).Dot(vxy), d, p1.Z);
        var u2 = new Vector((p2 - sc).Dot(vxy), d, p2.Z);
        var (ccU, clZ) = SingleEdgeDropCanonical(u1, u2);
        Vector ccp = sc + vxy * ccU;
        ccp = ccp.WithZ(VectorOps.ZProjectOntoEdge(ccp, p1, p2));
        return cl.LiftZIfInsidePoints(clZ, new CCPoint(ccp, CCType.Edge), p1, p2);
    }

    /// <summary>
    /// Edge drop in canonical coordinates: the edge u1-u2 runs along X at y = u1.Y and the
    /// cutter is at the origin. Returns the x of the contact point and the tip height.
    /// </summary>
    protected abstract (double ccU, double clZ) SingleEdgeDropCanonical(Vector u1, Vector u2);

    // ============================================================ PUSH-CUTTER

    /// <summary>Pushes the cutter along fiber <paramref name="f"/> against triangle
    /// <paramref name="t"/> and updates <paramref name="i"/>.</summary>
    public virtual bool PushCutter(Fiber f, Interval i, Triangle t)
    {
        bool v = VertexPush(f, i, t);
        bool fa = FacetPush(f, i, t);
        bool e = EdgePush(f, i, t);
        return v || fa || e;
    }

    public virtual bool VertexPush(Fiber f, Interval i, Triangle t)
    {
        bool result = false;
        foreach (Vector p in t.Points)
        {
            if (SingleVertexPush(f, i, p, CCType.Vertex)) result = true;
        }
        return result;
    }

    protected bool SingleVertexPush(Fiber f, Interval i, Vector p, CCType ccType)
    {
        if (f.P1.Z <= p.Z && p.Z <= f.P1.Z + GetLength())
        {
            Vector pq = VectorOps.XyClosestPoint(p, f.P1, f.P2);
            double q = VectorOps.XyDistance(p, pq);
            double h = p.Z - f.P1.Z;
            double cwidth = Width(h);
            if (q <= cwidth)
            {
                double ofs = Math.Sqrt(cwidth * cwidth - q * q);
                Vector start = pq - f.Dir * ofs;
                Vector stop = pq + f.Dir * ofs;
                var cc = new CCPoint(p, ccType);
                i.UpdateUpper(f.TVal(stop), cc);
                i.UpdateLower(f.TVal(start), cc);
                return true;
            }
        }
        return false;
    }

    public virtual bool FacetPush(Fiber f, Interval i, Triangle t) =>
        GeneralFacetPush(NormalLength, CenterHeight, XyNormalLength, f, i, t);

    /// <summary>
    /// cc = p0 + u·(p1 - p0) + v·(p2 - p0) lies inside the triangle. opencamlib tests the
    /// cc-point in the XY projection instead, which is undefined for vertical facets and
    /// gives spurious push-cutter contacts.
    /// </summary>
    private static bool InBarycentric(double u, double v) => u > 0.0 && v > 0.0 && u + v < 1.0;

    protected bool GeneralFacetPush(double normalLength, double centerHeight, double xyNormalLength,
                                    Fiber fib, Interval i, Triangle t)
    {
        Vector normal = t.UpNormal();
        if (normal.IsZParallel()) return false; // horizontal facet: cannot push against it
        normal = normal.Normalized();
        Vector xyNormal = new Vector(normal.X, normal.Y, 0.0).XyNormalized();
        Vector p0 = t.P0, p1 = t.P1, p2 = t.P2;
        double c = p1.Z - p0.Z;
        double d = p2.Z - p0.Z;
        double ff = -p0.Z - normalLength * normal.Z + fib.P1.Z + centerHeight;
        double u, v, tval;
        if (fib.P1.Y == fib.P2.Y)
        {
            // X-fiber
            double a = p1.Y - p0.Y;
            double b = p2.Y - p0.Y;
            double e = -p0.Y - normalLength * normal.Y - xyNormalLength * xyNormal.Y + fib.P1.Y;
            if (!Numeric.TwoByTwoSolver(a, b, c, d, e, ff, out u, out v)) return false;
            if (!InBarycentric(u, v)) return false;
            tval = (1.0 / (fib.P2.X - fib.P1.X)) * (p0.X + normalLength * normal.X +
                   xyNormalLength * xyNormal.X - fib.P1.X + u * (p1.X - p0.X) + v * (p2.X - p0.X));
        }
        else if (fib.P1.X == fib.P2.X)
        {
            // Y-fiber
            double a = p1.X - p0.X;
            double b = p2.X - p0.X;
            double e = -p0.X - normalLength * normal.X - xyNormalLength * xyNormal.X + fib.P1.X;
            if (!Numeric.TwoByTwoSolver(a, b, c, d, e, ff, out u, out v)) return false;
            if (!InBarycentric(u, v)) return false;
            tval = (1.0 / (fib.P2.Y - fib.P1.Y)) * (p0.Y + normalLength * normal.Y +
                   xyNormalLength * xyNormal.Y - fib.P1.Y + u * (p1.Y - p0.Y) + v * (p2.Y - p0.Y));
        }
        else
        {
            throw new ArgumentException("fiber must be parallel to X or Y");
        }
        Vector ccp = p0 + (p1 - p0) * u + (p2 - p0) * v;
        i.Update(tval, new CCPoint(ccp, CCType.Facet));
        return true;
    }

    public virtual bool EdgePush(Fiber f, Interval i, Triangle t)
    {
        bool result = false;
        double zlo = f.P1.Z;
        double zhi = zlo + GetLength();
        double r = Radius;
        bool xfiber = f.P1.Y == f.P2.Y;
        for (int n = 0; n < 3; n++)
        {
            Vector p1 = t[n], p2 = t[(n + 1) % 3];
            // quick rejection: edge entirely below/above the cutter or out of reach in XY
            if ((p1.Z < zlo && p2.Z < zlo) || (p1.Z > zhi && p2.Z > zhi)) continue;
            if (xfiber)
            {
                double fy = f.P1.Y;
                if ((p1.Y > fy + r && p2.Y > fy + r) || (p1.Y < fy - r && p2.Y < fy - r)) continue;
            }
            else
            {
                double fx = f.P1.X;
                if ((p1.X > fx + r && p2.X > fx + r) || (p1.X < fx - r && p2.X < fx - r)) continue;
            }
            if (SingleEdgePush(f, i, p1, p2)) result = true;
        }
        return result;
    }

    protected bool SingleEdgePush(Fiber f, Interval i, Vector p1, Vector p2)
    {
        if (HorizEdgePush(f, i, p1, p2)) return true;
        bool result = false;
        if (ShaftEdgePush(f, i, p1, p2)) result = true;
        if (GeneralEdgePush(f, i, p1, p2)) result = true;
        return result;
    }

    /// <summary>Push against the cutter-specific part of the profile (subclasses).</summary>
    protected virtual bool GeneralEdgePush(Fiber f, Interval i, Vector p1, Vector p2) => false;

    /// <summary>Contact between the edge and the cylindrical shaft of the cutter.</summary>
    protected bool ShaftEdgePush(Fiber f, Interval i, Vector p1, Vector p2)
    {
        if (!Numeric.XyLineLineIntersection(p1, p2, f.P1, f.P2, out double u, out double v)) return false;
        Vector q = p1 + (p2 - p1) * u;
        Vector xyTang = new Vector(p2.X - p1.X, p2.Y - p1.Y, 0.0).XyNormalized();
        Vector xyNormal = xyTang.XyPerp();
        Vector q1 = q + xyNormal * Radius;
        Vector q2 = q1 + (p2 - p1);
        if (!Numeric.XyLineLineIntersection(q1, q2, f.P1, f.P2, out double uCc, out double tCl)) return false;
        double tCl1 = tCl;
        double tCl2 = v + (v - tCl);
        double h = f.P1.Z + CenterHeight;
        bool result = false;
        if (CalcCCAndUpdateInterval(tCl1, uCc, q, p1, p2, f, i, h, CCType.EdgeShaft)) result = true;
        if (CalcCCAndUpdateInterval(tCl2, -uCc, q, p1, p2, f, i, h, CCType.EdgeShaft)) result = true;
        return result;
    }

    /// <summary>Horizontal edges: the cutter acts as a cylinder of radius Width(h).</summary>
    protected bool HorizEdgePush(Fiber f, Interval i, Vector p1, Vector p2)
    {
        double h = p1.Z - f.P1.Z;
        if (h > 0.0 && Numeric.IsZeroTol(p2.Z - p1.Z))
        {
            double effRadius = Width(h);
            if (!Numeric.XyLineLineIntersection(p1, p2, f.P1, f.P2, out double qv, out double qt)) return false;
            Vector q = p1 + (p2 - p1) * qv;
            Vector xyTang = new Vector(p2.X - p1.X, p2.Y - p1.Y, 0.0).XyNormalized();
            Vector xyNormal = xyTang.XyPerp();
            Vector q1 = q + xyNormal * effRadius;
            Vector q2 = q1 + (p2 - p1);
            if (!Numeric.XyLineLineIntersection(q1, q2, f.P1, f.P2, out double ccv, out double clt)) return false;
            double tCl1 = clt;
            double tCl2 = qt + (qt - clt);
            bool result = false;
            if (CalcCCAndUpdateInterval(tCl1, ccv, q, p1, p2, f, i, f.P1.Z, CCType.EdgeHoriz)) result = true;
            if (CalcCCAndUpdateInterval(tCl2, -ccv, q, p1, p2, f, i, f.P1.Z, CCType.EdgeHoriz)) result = true;
            return result;
        }
        return false;
    }

    private static bool CalcCCAndUpdateInterval(double t, double u, Vector q, Vector p1, Vector p2,
                                                Fiber f, Interval i, double height, CCType ccType)
    {
        Vector ccp = q + (p2 - p1) * u;
        if (ccp.Z < height) return false;
        return i.UpdateIfCCInEdgeAndTrue(t, new CCPoint(ccp, ccType), p1, p2, true);
    }

    public override string ToString() => $"{GetType().Name}(d={Diameter:G6}, L={Length:G6})";
}
