using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// A position on an ellipse given by <c>(S, T)</c> with <c>S² + T² = 1</c>, parametrised
/// by the diamond angle in [0, 4) (port of opencamlib <c>EllipsePosition</c>).
/// </summary>
public readonly struct EllipsePosition
{
    public readonly double S, T, Diangle;

    public EllipsePosition(double diangle)
    {
        Diangle = diangle;
        double d = diangle;
        while (d > 4.0) d -= 4.0;
        while (d < 0.0) d += 4.0;
        double x = d < 2 ? 1.0 - d : d - 3.0;
        double y = d < 3 ? (d > 1 ? 2.0 - d : d) : d - 4.0;
        double n = Math.Sqrt(x * x + y * y);
        S = x / n;
        T = y / n;
    }

    /// <summary>A position given directly by (s, t).</summary>
    public EllipsePosition(double s, double t)
    {
        S = s;
        T = t;
        Diangle = Numeric.XyVectorToDiangle(s, t);
    }

    public override string ToString() => $"({S:G6}, {T:G6})";
}

/// <summary>
/// Axis-aligned ellipse (<c>A</c> along X, <c>B</c> along Y) with an offset, used by
/// <see cref="BullCutter"/> (port of opencamlib <c>Ellipse</c>).
/// </summary>
public class Ellipse
{
    /// <summary>Tolerance of the offset-ellipse solvers.</summary>
    public const double OeErrorTolerance = 1e-10;

    public Vector Center;
    public readonly double A, B, Offset;
    public EllipsePosition EllipsePosition1, EllipsePosition2, EllipsePositionHi;

    /// <exception cref="ArgumentException"><paramref name="b"/> is not positive.</exception>
    public Ellipse(Vector center, double a, double b, double offset)
    {
        if (b <= 0.0) throw new ArgumentException("ellipse minor axis must be > 0");
        Center = center;
        A = a;
        B = b;
        Offset = offset;
    }

    // ---- points ------------------------------------------------------------------

    public virtual Vector EPoint(EllipsePosition pos) => new(Center.X + A * pos.S, Center.Y + B * pos.T, Center.Z);

    public virtual Vector Normal(EllipsePosition pos) => new Vector(B * pos.S, A * pos.T, 0.0).Normalized();

    public Vector OePoint(EllipsePosition pos) => EPoint(pos) + Normal(pos) * Offset;

    public Vector EPoint1() => EPoint(EllipsePosition1);
    public Vector EPoint2() => EPoint(EllipsePosition2);
    public Vector OePoint1() => OePoint(EllipsePosition1);
    public Vector OePoint2() => OePoint(EllipsePosition2);
    public Vector EPointHi() => EPoint(EllipsePositionHi);
    public double GetCenterZ() => Center.Z;

    // ---- solver ------------------------------------------------------------------

    private double ErrorPos(EllipsePosition pos) => OePoint(pos).Y;

    public virtual double Error(double diangle) => ErrorPos(new EllipsePosition(diangle));

    private bool FindEllipsePosition2()
    {
        EllipsePosition p1 = EllipsePosition1;
        double err1 = Math.Abs(ErrorPos(p1));
        foreach (var (ss, tt) in new[] { (p1.S, -p1.T), (-p1.S, p1.T), (-p1.S, -p1.T) })
        {
            var cand = new EllipsePosition(ss, tt);
            if (Math.Abs(ErrorPos(cand)) < err1 + OeErrorTolerance &&
                (Math.Abs(ss - p1.S) > 1e-8 || Math.Abs(tt - p1.T) > 1e-8))
            {
                EllipsePosition2 = cand;
                return true;
            }
        }
        EllipsePosition2 = p1;
        return true;
    }

    /// <summary>Finds the ellipse position whose offset point has y == 0.</summary>
    public int SolverBrent()
    {
        var apos = new EllipsePosition(0.0);
        var bpos = new EllipsePosition(3.0);
        if (Math.Abs(ErrorPos(apos)) < OeErrorTolerance)
        {
            EllipsePosition1 = apos;
            FindEllipsePosition2();
            return 1;
        }
        if (Math.Abs(ErrorPos(bpos)) < OeErrorTolerance)
        {
            EllipsePosition1 = bpos;
            FindEllipsePosition2();
            return 1;
        }
        double dia = Numeric.BrentZero(apos.Diangle, bpos.Diangle, 3e-16, OeErrorTolerance, Error);
        EllipsePosition1 = new EllipsePosition(dia);
        FindEllipsePosition2();
        return 1;
    }

    private Vector CalcEcenter(Vector up1, Vector up2, int sln)
    {
        Vector cle = sln == 1 ? OePoint1() : OePoint2();
        double xoffset = -cle.X;
        double t = (Center.X + xoffset - up1.X) / (up2.X - up1.X);
        return up1 + (up2 - up1) * t;
    }

    public void SetEllipsePositionHi(Vector u1, Vector u2)
    {
        Vector ecen1 = CalcEcenter(u1, u2, 1);
        Vector ecen2 = CalcEcenter(u1, u2, 2);
        if (ecen1.Z >= ecen2.Z)
        {
            EllipsePositionHi = EllipsePosition1;
            Center = ecen1;
        }
        else
        {
            EllipsePositionHi = EllipsePosition2;
            Center = ecen2;
        }
    }
}

/// <summary>Ellipse whose axes run along <see cref="MajorDir"/> and <see cref="MinorDir"/>
/// (port of opencamlib <c>AlignedEllipse</c>).</summary>
public sealed class AlignedEllipse : Ellipse
{
    public readonly Vector MajorDir, MinorDir;
    private Vector _target;
    private Vector _errorDir;

    public AlignedEllipse(Vector center, double a, double b, double offset, Vector majorDir, Vector minorDir)
        : base(center, a, b, offset)
    {
        MajorDir = majorDir;
        MinorDir = minorDir;
    }

    public override Vector EPoint(EllipsePosition pos) => Center + MajorDir * (A * pos.S) + MinorDir * (B * pos.T);

    public override Vector Normal(EllipsePosition pos) =>
        (MajorDir * (pos.S * B) + MinorDir * (pos.T * A)).Normalized();

    public override double Error(double diangle)
    {
        Vector p = OePoint(new EllipsePosition(diangle));
        return (_target - p).Dot(_errorDir);
    }

    /// <summary>Finds the two positions whose offset points lie on fiber <paramref name="f"/>.</summary>
    public bool AlignedSolver(Fiber f)
    {
        _errorDir = f.Dir.XyPerp();
        _target = f.P1;
        double a = A, b = B;
        Vector mj = MajorDir, mn = MinorDir;
        double t1;
        if (f.P1.Y == f.P2.Y)
        {
            double den = Numeric.Square(a * mj.Y) + Numeric.Square(b * mn.Y);
            t1 = den > 0 ? Math.Sqrt(Numeric.Square(b * mn.Y) / den) : 0.0;
        }
        else if (f.P1.X == f.P2.X)
        {
            double den = Numeric.Square(a * mj.X) + Numeric.Square(b * mn.X);
            t1 = den > 0 ? Math.Sqrt(Numeric.Square(b * mn.X) / den) : 0.0;
        }
        else
        {
            throw new ArgumentException("fiber must be parallel to X or Y");
        }
        double s1 = Math.Sqrt(Math.Max(0.0, 1.0 - t1 * t1));
        double? apos = null, bpos = null;
        foreach (var (ss, tt) in new[] { (s1, t1), (s1, -t1), (-s1, t1), (-s1, -t1) })
        {
            if (ss == 0.0 && tt == 0.0) continue;
            double dia = Numeric.XyVectorToDiangle(ss, tt);
            double err = Error(dia);
            if (err > 0) apos = dia;
            else if (err < 0) bpos = dia;
        }
        if (apos is null || bpos is null) return false;
        double lolim = Math.Min(apos.Value, bpos.Value), hilim = Math.Max(apos.Value, bpos.Value);
        double sln1, sln2;
        try
        {
            sln1 = Numeric.BrentZero(lolim, hilim, 3e-16, OeErrorTolerance, Error);
            sln2 = Numeric.BrentZero(hilim - 4.0, lolim, 3e-16, OeErrorTolerance, Error);
        }
        catch (ArgumentException)
        {
            return false;
        }
        EllipsePosition1 = new EllipsePosition(sln1);
        EllipsePosition2 = new EllipsePosition(sln2);
        return true;
    }
}
