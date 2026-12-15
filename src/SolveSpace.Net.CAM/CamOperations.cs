using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>High-level one-call helpers that return a finished <see cref="Toolpath"/>
/// (port of freecamlib's <c>operations</c> module).</summary>
public static class CamOperations
{
    /// <summary>Depths from just below <paramref name="top"/> down to
    /// <paramref name="bottom"/> (inclusive), every <paramref name="stepdown"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="stepdown"/> is not positive.</exception>
    public static List<double> ZLevels(double top, double bottom, double stepdown)
    {
        if (!(stepdown > 0)) throw new ArgumentOutOfRangeException(nameof(stepdown), "stepdown must be > 0");
        var levels = new List<double>();
        double z = top - stepdown;
        while (z > bottom + 1e-9)
        {
            levels.Add(z);
            z -= stepdown;
        }
        levels.Add(bottom);
        return levels;
    }

    /// <summary>
    /// 3D surface finishing or roughing by drop-cutter.
    /// </summary>
    /// <param name="surf">The model (see <see cref="STLSurf.FromObject"/> for other inputs).</param>
    /// <param name="cutter">The cutter.</param>
    /// <param name="pattern">XY pattern; by default a zigzag over the model bounds with
    /// <paramref name="stepover"/> and <paramref name="angle"/>.</param>
    /// <param name="stepover">Zigzag spacing, by default 40 % of the cutter diameter.</param>
    /// <param name="angle">Zigzag direction in degrees.</param>
    /// <param name="sampling">Sampling distance along the pattern.</param>
    /// <param name="minZ">Lowest allowed tool tip z, by default the model bottom.</param>
    /// <param name="safeHeight">Retract height, by default the model top + 5.</param>
    /// <param name="feed">Horizontal feed.</param>
    /// <param name="plungeFeed">Vertical feed.</param>
    /// <param name="adaptive">Use <see cref="AdaptivePathDropCutter"/>.</param>
    /// <param name="minSampling">Minimum sampling of the adaptive variant.</param>
    /// <param name="tolerance">If given, remove collinear points (<see cref="LineCLFilter"/>).</param>
    /// <param name="margin">Zigzag margin around the model, by default the cutter radius.</param>
    public static Toolpath DropCutterPath(STLSurf surf, MillingCutter cutter, SpanPath? pattern = null,
                                          double? stepover = null, double angle = 0.0, double sampling = 0.5,
                                          double? minZ = null, double? safeHeight = null, double? feed = null,
                                          double? plungeFeed = null, bool adaptive = false,
                                          double? minSampling = null, double? tolerance = null,
                                          double? margin = null)
    {
        BBox bb = surf.Bb;
        pattern ??= SpanPath.FromToolpath(Patterns.ZigzagPath(
            Patterns.BoundsOf(bb), stepover ?? 0.4 * cutter.GetDiameter(), angle,
            margin: margin ?? cutter.GetRadius()));
        PathDropCutter op = adaptive ? new AdaptivePathDropCutter() : new PathDropCutter();
        op.SetSTL(surf);
        op.SetCutter(cutter);
        op.SetPath(pattern);
        op.SetZ(minZ ?? bb.MinP.Z);
        op.SetSampling(sampling);
        if (adaptive && minSampling is double ms) op.SetMinSampling(ms);
        op.Run();
        List<CLPoint> pts = op.GetCLPoints();
        if (tolerance is double tol && tol > 0) pts = Filters.FilterCollinear(pts, tol);
        return ToolpathBuilder.FromCLPoints(pts, safeHeight ?? bb.MaxP.Z + 5.0, feed, plungeFeed);
    }

    /// <summary>Waterline loops at height <paramref name="z"/>.</summary>
    public static List<List<Vector>> WaterlineLoops(STLSurf surf, MillingCutter cutter, double z,
                                                    double sampling = 0.5, bool adaptive = false,
                                                    double? minSampling = null)
    {
        Waterline wl = adaptive ? new AdaptiveWaterline() : new Waterline();
        wl.SetSTL(surf);
        wl.SetCutter(cutter);
        wl.SetZ(z);
        wl.SetSampling(sampling);
        if (adaptive && minSampling is double ms) wl.SetMinSampling(ms);
        wl.Run();
        return wl.GetLoops();
    }

    /// <summary>
    /// Waterline (z-level) toolpath for the z <paramref name="levels"/> (top to bottom).
    /// <paramref name="progress"/>(levelIndex, levelCount) is called after each level;
    /// returning <see langword="false"/> cancels.
    /// </summary>
    public static Toolpath WaterlinePath(STLSurf surf, MillingCutter cutter, IEnumerable<double> levels,
                                         double sampling = 0.5, double? safeHeight = null, double? feed = null,
                                         double? plungeFeed = null, bool adaptive = false,
                                         double? minSampling = null, bool? climb = null,
                                         ProgressCallback? progress = null)
    {
        double safe = safeHeight ?? surf.Bb.MaxP.Z + 5.0;
        var result = new Toolpath();
        var zs = levels.ToList();
        for (int k = 0; k < zs.Count; k++)
        {
            List<List<Vector>> loops = WaterlineLoops(surf, cutter, zs[k], sampling, adaptive, minSampling);
            result.AddRange(ToolpathBuilder.FromLoops(loops, safe, feed, plungeFeed, true, climb).Commands);
            if (progress is not null && !progress(k + 1, zs.Count))
                throw new OperationCanceledException("operation cancelled");
        }
        return result;
    }
}
