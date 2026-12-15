using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// Numeric helpers (port of opencamlib <c>common/numeric</c> and <c>brent_zero</c>).
/// </summary>
public static class Numeric
{
    /// <summary>Tolerance used for "is zero" tests throughout the library.</summary>
    public const double Tolerance = 1e-7;

    /// <summary>x².</summary>
    public static double Square(double x) => x * x;

    /// <summary>-1 for negative numbers, +1 otherwise (also for zero).</summary>
    public static double Sign(double x) => x < 0.0 ? -1.0 : 1.0;

    /// <summary>|x| &lt; <see cref="Tolerance"/>.</summary>
    public static bool IsZeroTol(double x) => Math.Abs(x) < Tolerance;

    /// <summary>
    /// Solves <c>[a b; c d] [u v]ᵀ = [e f]ᵀ</c>. Returns <see langword="false"/> when the
    /// determinant is (nearly) zero.
    /// </summary>
    public static bool TwoByTwoSolver(double a, double b, double c, double d, double e, double f,
                                      out double u, out double v)
    {
        double det = a * d - c * b;
        if (IsZeroTol(det))
        {
            u = v = 0.0;
            return false;
        }
        double inv = 1.0 / det;
        u = inv * (d * e - b * f);
        v = inv * (-c * e + a * f);
        return true;
    }

    /// <summary>
    /// Intersects, in the XY plane, the line <c>p1 + v·(p2 - p1)</c> with the line
    /// <c>p3 + t·(p4 - p3)</c>. Returns <see langword="false"/> when the lines are parallel.
    /// </summary>
    public static bool XyLineLineIntersection(Vector p1, Vector p2, Vector p3, Vector p4,
                                              out double v, out double t) =>
        TwoByTwoSolver(p2.X - p1.X, -(p4.X - p3.X),
                       p2.Y - p1.Y, -(p4.Y - p3.Y),
                       p3.X - p1.X, p3.Y - p1.Y, out v, out t);

    /// <summary>Maps a direction (x, y) to a "diamond angle" in [0, 4).</summary>
    public static double XyVectorToDiangle(double x, double y)
    {
        if (y >= 0)
            return x >= 0 ? y / (x + y) : 1.0 - x / (-x + y);
        return x < 0 ? 2.0 - y / (-x - y) : 3.0 + x / (x - y);
    }

    /// <summary>
    /// Brent's root finder on the bracketing interval [a, b].
    /// </summary>
    /// <param name="a">Start of the interval.</param>
    /// <param name="b">End of the interval.</param>
    /// <param name="eps">Relative machine precision.</param>
    /// <param name="t">Absolute tolerance.</param>
    /// <param name="f">The function.</param>
    /// <exception cref="ArgumentException">f(a) and f(b) have the same sign.</exception>
    public static double BrentZero(double a, double b, double eps, double t, Func<double, double> f)
    {
        double fa = f(a), fb = f(b);
        if (fa * fb >= 0.0)
            throw new ArgumentException("BrentZero() called with an interval that does not bracket a root");
        double c = a, fc = fa;
        double e = b - a, d = e;
        while (true)
        {
            if (Math.Abs(fc) < Math.Abs(fb))
            {
                a = b; b = c; c = a;
                fa = fb; fb = fc; fc = fa;
            }
            double tol = 2.0 * eps * Math.Abs(b) + t;
            double m = 0.5 * (c - b);
            if (Math.Abs(m) <= tol || fb == 0.0) break;
            if (Math.Abs(e) < tol || Math.Abs(fa) <= Math.Abs(fb))
            {
                e = m;
                d = e;
            }
            else
            {
                double s = fb / fa, p, q;
                if (a == c)
                {
                    p = 2.0 * m * s;
                    q = 1.0 - s;
                }
                else
                {
                    q = fa / fc;
                    double r = fb / fc;
                    p = s * (2.0 * m * a * (q - r) - (b - a) * (r - 1.0));
                    q = (q - 1.0) * (r - 1.0) * (s - 1.0);
                }
                if (p > 0.0) q = -q;
                else p = -p;
                s = e;
                e = d;
                if (2.0 * p < (3.0 * m * q - Math.Abs(tol * q)) && p < Math.Abs(0.5 * s * q))
                {
                    d = p / q;
                }
                else
                {
                    e = m;
                    d = e;
                }
            }
            a = b;
            fa = fb;
            if (Math.Abs(d) > tol) b += d;
            else if (m > 0.0) b += tol;
            else b -= tol;
            fb = f(b);
            if (Math.CopySign(1.0, fb) == Math.CopySign(1.0, fc))
            {
                c = a;
                fc = fa;
                e = b - a;
                d = e;
            }
        }
        return b;
    }
}
