using SolveSpace.Geometry;
using SolveSpace.Shells;
using SolveSpace.Sketch;
using SolveSpace.Surfaces;

namespace SolveSpace.CAM.Tests;

/// <summary>Test models built with SolveSpace.Net.</summary>
internal static class TestModels
{
    private static readonly RgbaColor Grey = RgbaColor.From(100, 100, 100);

    public static SBezierList Rect(double x0, double y0, double x1, double y1, double z = 0)
    {
        var p = new[] { new Vector(x0, y0, z), new Vector(x1, y0, z), new Vector(x1, y1, z), new Vector(x0, y1, z) };
        var l = new SBezierList();
        for (int i = 0; i < 4; i++) l.L.Add(SBezier.From(p[i], p[(i + 1) % 4]));
        return l;
    }

    /// <summary>An exact box shell, like FreeCAD's Part.makeBox(dx, dy, dz, origin).</summary>
    public static SShell BoxShell(double dx, double dy, double dz, double ox = 0, double oy = 0, double oz = 0)
    {
        var box = new SShell();
        box.MakeFromExtrusionOf(SShell.LoopSetFrom(Rect(ox, oy, ox + dx, oy + dy, oz)),
                                Vector.Zero, new Vector(0, 0, dz), Grey);
        return box;
    }

    public static STLSurf Box(double dx, double dy, double dz, double ox = 0, double oy = 0, double oz = 0) =>
        STLSurf.FromShell(BoxShell(dx, dy, dz, ox, oy, oz));

    /// <summary>A sphere of radius r about the origin, as a solid of revolution.</summary>
    public static Solid SphereSolid(double r, double chordTol = 0.05)
    {
        var profile = new SBezierList();
        // half circle from the south pole through +X to the north pole, closed along the axis
        profile.L.AddRange(SBezier.CircleArcs(Vector.Zero, Vector.UnitY.Negated(), new Vector(0, 0, -r), Math.PI));
        profile.L.Add(SBezier.From(new Vector(0, 0, r), new Vector(0, 0, -r)));
        return SolidBuilder.Revolve(profile, Vector.Zero, Vector.UnitZ, 2 * Math.PI, chordTol);
    }

    public static STLSurf Sphere(double r, double chordTol = 0.05) => STLSurf.FromSolid(SphereSolid(r, chordTol));
}
