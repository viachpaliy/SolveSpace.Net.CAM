using System.Text;
using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// A cutter composed of several simple cutters (port of opencamlib <c>CompositeCutter</c>).
/// Sub-cutter n is valid for radii <c>radius[n-1] .. radius[n]</c> and heights
/// <c>height[n-1] .. height[n]</c> and is shifted up by <c>zoffset[n]</c>.
/// </summary>
public class CompositeCutter : MillingCutter
{
    private const double Eps = 1e-6;

    private readonly List<double> _radiusVec = new();
    private readonly List<double> _heightVec = new();
    private readonly List<double> _zOffset = new();
    private readonly List<MillingCutter> _cutters = new();

    /// <summary>The sub-cutters.</summary>
    public IReadOnlyList<MillingCutter> Cutters => _cutters;

    /// <summary>Adds sub-cutter <paramref name="c"/>, valid up to radius <paramref name="r"/>
    /// and height <paramref name="h"/>, shifted up by <paramref name="zoff"/>.</summary>
    public void AddCutter(MillingCutter c, double r, double h, double zoff)
    {
        _radiusVec.Add(r);
        _heightVec.Add(h);
        _cutters.Add(c);
        _zOffset.Add(zoff);
        if (r > Radius)
        {
            Radius = r;
            Diameter = 2.0 * r;
        }
    }

    /// <summary>Sets the total length (used by the subclasses).</summary>
    protected void SetLength(double length) => Length = length;

    // ---- profile ---------------------------------------------------------------------

    public override double Height(double r)
    {
        int idx = RadiusToIndex(r);
        return _cutters[idx].Height(r) + _zOffset[idx];
    }

    public override double Width(double h)
    {
        int idx = HeightToIndex(h);
        return _cutters[idx].Width(h - _zOffset[idx]);
    }

    private int HeightToIndex(double h)
    {
        for (int n = 0; n < _cutters.Count; n++)
        {
            if (ValidHeight(n, h)) return n;
        }
        return _cutters.Count - 1;
    }

    private int RadiusToIndex(double r)
    {
        for (int n = 0; n < _cutters.Count; n++)
        {
            if (ValidRadius(n, r)) return n;
        }
        return _cutters.Count - 1;
    }

    private bool ValidRadius(int n, double r)
    {
        double lo = n == 0 ? -Eps : _radiusVec[n - 1] - Eps;
        return lo <= r && r <= _radiusVec[n] + Eps;
    }

    private bool ValidHeight(int n, double h)
    {
        double lo = n == 0 ? -Eps : _heightVec[n - 1] - Eps;
        return lo <= h && h <= _heightVec[n] + Eps;
    }

    private bool CCValidRadius(int n, CLPoint cl) =>
        cl.CC.Type != CCType.None && ValidRadius(n, VectorOps.XyDistance(cl.Position, cl.CC.Position));

    private bool CCValidHeight(int n, CCPoint cc, Fiber f) => n == HeightToIndex(cc.Z - f.P1.Z);

    // ---- drop-cutter -----------------------------------------------------------------

    /// <summary>
    /// A composite cutter need not be convex (e.g. <see cref="ConeConeCutter"/>), so a facet
    /// contact does not rule out a higher vertex/edge contact: unlike
    /// <see cref="MillingCutter.DropCutter"/>, all three tests always run.
    /// </summary>
    public override bool DropCutter(CLPoint cl, Triangle t)
    {
        if (!cl.Below(t)) return false;
        bool f = FacetDrop(cl, t);
        bool v = VertexDrop(cl, t);
        bool e = EdgeDrop(cl, t);
        return f || v || e;
    }

    /// <summary>Lifts to every sub-cutter plane contact that lies in that sub-cutter's
    /// radius band and inside the facet.</summary>
    public override bool FacetDrop(CLPoint cl, Triangle t)
    {
        bool result = false;
        for (int n = 0; n < _cutters.Count; n++)
        {
            var clTmp = new CLPoint(cl.X, cl.Y, cl.Z + _zOffset[n]);
            if (!_cutters[n].FacetContact(clTmp, t, out double z, out CCPoint cc)) continue;
            if (!ValidRadius(n, VectorOps.XyDistance(cl.Position, cc.Position))) continue;
            if (cl.LiftZIfInFacet(z - _zOffset[n], cc.WithType(CCType.Facet), t)) result = true;
        }
        return result;
    }

    /// <summary>Highest sub-cutter contact with the infinite plane of <paramref name="t"/>
    /// that lies in that sub-cutter's radius band.</summary>
    public override bool FacetContact(CLPoint cl, Triangle t, out double tipZ, out CCPoint cc)
    {
        bool found = false;
        tipZ = 0;
        cc = default;
        for (int n = 0; n < _cutters.Count; n++)
        {
            var clTmp = new CLPoint(cl.X, cl.Y, cl.Z + _zOffset[n]);
            if (!_cutters[n].FacetContact(clTmp, t, out double z, out CCPoint c)) continue;
            if (!ValidRadius(n, VectorOps.XyDistance(cl.Position, c.Position))) continue;
            z -= _zOffset[n];
            if (!found || z > tipZ)
            {
                found = true;
                tipZ = z;
                cc = c.WithType(CCType.Facet);
            }
        }
        return found;
    }

    public override bool EdgeDrop(CLPoint cl, Triangle t)
    {
        bool result = false;
        for (int n = 0; n < _cutters.Count; n++)
        {
            var clTmp = new CLPoint(cl.X, cl.Y, cl.Z + _zOffset[n]);
            if (_cutters[n].EdgeDrop(clTmp, t) && CCValidRadius(n, clTmp))
            {
                if (cl.LiftZ(clTmp.Z - _zOffset[n], clTmp.CC.WithType(CCType.Edge))) result = true;
            }
        }
        return result;
    }

    protected override (double ccU, double clZ) SingleEdgeDropCanonical(Vector u1, Vector u2) =>
        throw new NotSupportedException("CompositeCutter drops edges through its sub-cutters");

    // ---- push-cutter -----------------------------------------------------------------

    private bool SubPush(Fiber f, Interval i, Triangle t, Func<MillingCutter, Fiber, Interval, Triangle, bool> method)
    {
        var contacts = new List<(double t, CCPoint cc)>();
        for (int n = 0; n < _cutters.Count; n++)
        {
            var ci = new Interval();
            var dz = new Vector(0, 0, _zOffset[n]);
            var cf = new Fiber(f.P1 + dz, f.P2 + dz);
            if (method(_cutters[n], cf, ci, t))
            {
                if (CCValidHeight(n, ci.UpperCC, f)) contacts.Add((ci.Upper, ci.UpperCC));
                if (CCValidHeight(n, ci.LowerCC, f)) contacts.Add((ci.Lower, ci.LowerCC));
            }
        }
        foreach (var (tval, cc) in contacts) i.Update(tval, cc);
        return contacts.Count > 0;
    }

    public override bool VertexPush(Fiber f, Interval i, Triangle t) =>
        SubPush(f, i, t, static (c, cf, ci, tr) => c.VertexPush(cf, ci, tr));

    public override bool FacetPush(Fiber f, Interval i, Triangle t) =>
        SubPush(f, i, t, static (c, cf, ci, tr) => c.FacetPush(cf, ci, tr));

    public override bool EdgePush(Fiber f, Interval i, Triangle t) =>
        SubPush(f, i, t, static (c, cf, ci, tr) => c.EdgePush(cf, ci, tr));

    public override string ToString()
    {
        var sb = new StringBuilder($"{GetType().Name} with {_cutters.Count} cutters:");
        for (int n = 0; n < _cutters.Count; n++)
            sb.Append($"\n {n}: {_cutters[n]} radius={_radiusVec[n]:G6} height={_heightVec[n]:G6} zoffset={_zOffset[n]:G6}");
        return sb.ToString();
    }
}

/// <summary>A <see cref="CylCutter"/> as a one-part composite cutter.</summary>
public sealed class CompCylCutter : CompositeCutter
{
    public CompCylCutter(double diameter, double length)
    {
        AddCutter(new CylCutter(diameter, length), diameter / 2.0, length, 0.0);
        SetLength(length);
    }
}

/// <summary>A <see cref="BallCutter"/> as a one-part composite cutter.</summary>
public sealed class CompBallCutter : CompositeCutter
{
    public CompBallCutter(double diameter, double length)
    {
        AddCutter(new BallCutter(diameter, length), diameter / 2.0, length, 0.0);
        SetLength(length);
    }
}

/// <summary>Flat bottom of <c>diam1</c> with a cone (half angle <c>angle</c>) up to <c>diam2</c>.</summary>
public sealed class CylConeCutter : CompositeCutter
{
    public CylConeCutter(double diam1, double diam2, double angle, double shaftLength = 20.0)
    {
        double coneOffset = -(diam1 / 2.0) / Math.Tan(angle);
        double cylHeight = 0.0;
        double coneHeight = (diam2 / 2.0) / Math.Tan(angle) + coneOffset;
        double full = coneHeight + shaftLength;
        AddCutter(new CylCutter(diam1, full), diam1 / 2.0, cylHeight, 0.0);
        AddCutter(new ConeCutter(diam2, angle), diam2 / 2.0, coneHeight, coneOffset);
        AddCutter(new CylCutter(diam2, shaftLength), diam2 / 2.0,
                  (diam2 / 2.0) / Math.Tan(angle) + shaftLength, coneHeight);
        SetLength(cylHeight + coneHeight + shaftLength);
    }
}

/// <summary>Ball tip of <c>diam1</c> with a tangent cone (half angle <c>angle</c>) up to <c>diam2</c>.</summary>
public sealed class BallConeCutter : CompositeCutter
{
    public BallConeCutter(double diam1, double diam2, double angle, double shaftLength = 20.0)
    {
        double radius1 = diam1 / 2.0;
        double radius2 = diam2 / 2.0;
        double rcontact = radius1 * Math.Cos(angle);
        double height1 = radius1 - Math.Sqrt(radius1 * radius1 - rcontact * rcontact);
        double coneOffset = -(rcontact / Math.Tan(angle) - height1);
        double height2 = radius2 / Math.Tan(angle) + coneOffset;
        AddCutter(new BallCutter(diam1, height2 + shaftLength), rcontact, height1, 0.0);
        AddCutter(new ConeCutter(diam2, angle), radius2, height2, coneOffset);
        AddCutter(new CylCutter(diam2, shaftLength), radius2, height2 + shaftLength, height2);
        SetLength(height2 + shaftLength);
    }
}

/// <summary>Bull-nose tip (<c>diam1</c>, corner <c>radius1</c>) with a cone up to <c>diam2</c>.</summary>
public sealed class BullConeCutter : CompositeCutter
{
    public BullConeCutter(double diam1, double radius1, double diam2, double angle, double shaftLength = 20.0)
    {
        double h1 = radius1 * Math.Sin(angle);
        double rad = Math.Sqrt(radius1 * radius1 - h1 * h1);
        double rcontact = diam1 / 2.0 - radius1 + rad;
        double coneOffset = -(rcontact / Math.Tan(angle) - (radius1 - h1));
        double height1 = radius1 - h1;
        double height2 = (diam2 / 2.0) / Math.Tan(angle) + coneOffset;
        AddCutter(new BullCutter(diam1, radius1, height2 + shaftLength), rcontact, height1, 0.0);
        AddCutter(new ConeCutter(diam2, angle), diam2 / 2.0, height2, coneOffset);
        AddCutter(new CylCutter(diam2, shaftLength), diam2 / 2.0, height2 + shaftLength, height2);
        SetLength(height2 + shaftLength);
    }
}

/// <summary>Cone <c>diam1</c>/<c>angle1</c> followed by a second cone <c>diam2</c>/<c>angle2</c>.</summary>
public sealed class ConeConeCutter : CompositeCutter
{
    public ConeConeCutter(double diam1, double angle1, double diam2, double angle2, double shaftLength = 20.0)
    {
        double height1 = (diam1 / 2.0) / Math.Tan(angle1);
        double tmp = (diam1 / 2.0) / Math.Tan(angle2);
        double coneOffset = -(tmp - height1);
        double height2 = (diam2 / 2.0) / Math.Tan(angle2) + coneOffset;
        AddCutter(new ConeCutter(diam1, angle1), diam1 / 2.0, height1, 0.0);
        AddCutter(new ConeCutter(diam2, angle2), diam2 / 2.0, height2, coneOffset);
        AddCutter(new CylCutter(diam2, shaftLength), diam2 / 2.0, height2 + shaftLength, height2);
        SetLength(height2 + shaftLength);
    }
}
