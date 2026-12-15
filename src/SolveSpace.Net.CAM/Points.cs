using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>Type of a cutter-contact point (same values as opencamlib).</summary>
public enum CCType
{
    None = 0,
    Vertex = 1,
    VertexCyl = 2,
    Edge = 3,
    EdgeHoriz = 4,
    EdgeShaft = 5,
    EdgeHorizCyl = 6,
    EdgeHorizTor = 7,
    EdgeBall = 8,
    EdgePos = 9,
    EdgeNeg = 10,
    EdgeCyl = 11,
    EdgeCone = 12,
    EdgeConeBase = 13,
    Facet = 14,
    FacetTip = 15,
    FacetCyl = 16,
    Error = 17,
}

/// <summary>Cutter-contact point: a position on the surface plus a <see cref="CCType"/>.
/// An immutable value, so copies never share state.</summary>
/// <param name="Position">The contact point.</param>
/// <param name="Type">What part of the cutter touched what part of the triangle.</param>
public readonly record struct CCPoint(Vector Position, CCType Type)
{
    public double X => Position.X;
    public double Y => Position.Y;
    public double Z => Position.Z;

    /// <summary>A copy with another type.</summary>
    public CCPoint WithType(CCType type) => new(Position, type);

    public override string ToString() => $"CC({Position.X:G6}, {Position.Y:G6}, {Position.Z:G6}, {Type})";
}

/// <summary>
/// Cutter-location point: the position of the tool tip and the <see cref="CCPoint"/> that
/// limited the tool.
/// </summary>
public sealed class CLPoint
{
    /// <summary>Tool tip position.</summary>
    public Vector Position;

    /// <summary>The contact that limited the tool (type <see cref="CCType.None"/> if none).</summary>
    public CCPoint CC;

    public CLPoint() { }

    public CLPoint(double x, double y, double z) { Position = new Vector(x, y, z); }

    public CLPoint(Vector position) { Position = position; }

    public CLPoint(Vector position, CCPoint cc) { Position = position; CC = cc; }

    public double X => Position.X;
    public double Y => Position.Y;

    public double Z
    {
        get => Position.Z;
        set => Position = Position.WithZ(value);
    }

    public CCPoint GetCC() => CC;

    public CLPoint Copy() => new(Position, CC);

    /// <summary>True if the point is below the top of triangle <paramref name="t"/>.</summary>
    public bool Below(Triangle t) => Position.Z < t.ZMax;

    /// <summary>Raises the point to <paramref name="zin"/> if that is higher.</summary>
    public bool LiftZ(double zin)
    {
        if (zin > Position.Z)
        {
            Position = Position.WithZ(zin);
            return true;
        }
        return false;
    }

    /// <summary>Raises the point to <paramref name="zin"/> if that is higher and records
    /// <paramref name="cc"/>.</summary>
    public bool LiftZ(double zin, CCPoint cc)
    {
        if (zin > Position.Z)
        {
            Position = Position.WithZ(zin);
            CC = cc;
            return true;
        }
        return false;
    }

    /// <summary><see cref="LiftZ(double, CCPoint)"/> if <paramref name="cc"/> lies within edge p1-p2.</summary>
    public bool LiftZIfInsidePoints(double zin, CCPoint cc, Vector p1, Vector p2) =>
        VectorOps.IsInsideEdge(cc.Position, p1, p2) && LiftZ(zin, cc);

    /// <summary><see cref="LiftZ(double, CCPoint)"/> if <paramref name="cc"/> lies inside
    /// the facet (XY projection).</summary>
    public bool LiftZIfInFacet(double zin, CCPoint cc, Triangle t) =>
        VectorOps.IsInsideTriangle(cc.Position, t) && LiftZ(zin, cc);

    public override string ToString() => $"CL({Position.X:G6}, {Position.Y:G6}, {Position.Z:G6}) cc={CC}";
}
