using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>Entry moves shared by the clearing operations.</summary>
internal static class Ramps
{
    /// <summary>
    /// Ramps down from <paramref name="zFrom"/> to <paramref name="z"/> on a helix round
    /// <paramref name="centre"/> through <paramref name="start"/> (half turns, at most
    /// <paramref name="rampAngle"/> degrees), then makes a full turn at depth and ends at
    /// <paramref name="start"/>. Counter-clockwise (G3) if <paramref name="ccw"/>.
    /// </summary>
    public static void Helix(Toolpath tp, Vector centre, Vector start, double zFrom, double z, bool ccw,
                             double rampAngle, double? plungeFeed, double? feed)
    {
        double rh = VectorOps.XyDistance(centre, start);
        double a0 = Math.Atan2(start.Y - centre.Y, start.X - centre.X);
        double pitch = 2 * Math.PI * rh * Math.Tan(rampAngle * Math.PI / 180);
        Vector At(double turns, double zz)
        {
            double a = a0 + (ccw ? 1 : -1) * turns * 2 * Math.PI;
            return new Vector(centre.X + rh * Math.Cos(a), centre.Y + rh * Math.Sin(a), zz);
        }
        tp.Add(ToolpathCommand.Linear(start.WithZ(zFrom), plungeFeed));
        int halves = Math.Max(1, (int)Math.Ceiling((zFrom - z) / (pitch / 2)));
        Vector cur = start.WithZ(zFrom);
        Vector c3 = centre.WithZ(0);
        for (int k = 1; k <= halves; k++)
        {
            Vector next = At(0.5 * k, zFrom + (z - zFrom) * k / halves);
            tp.Add(ToolpathCommand.Arc(cur, next, c3, ccw, plungeFeed));
            cur = next;
        }
        // a full turn at depth, then back to the start point
        int end = halves + 2 + (halves % 2);
        for (int k = halves + 1; k <= end; k++)
        {
            Vector next = At(0.5 * k, z);
            tp.Add(ToolpathCommand.Arc(cur, next, c3, ccw, feed));
            cur = next;
        }
    }
}
