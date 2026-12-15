namespace SolveSpace.CAM;

/// <summary>
/// A tool description in the terms CAM tool libraries use (FreeCAD ToolBit, LinuxCNC tool
/// tables, ...). Sizes in model units; angles are <b>full</b> angles in degrees.
/// </summary>
/// <param name="Shape">Shape name: endmill, ballend, bullnose, vbit, chamfer, engraver,
/// drill, ... (case, spaces, '-' and '_' ignored).</param>
/// <param name="Diameter">Tool diameter.</param>
public sealed record ToolDefinition(string Shape, double Diameter)
{
    /// <summary>Length of the cutting part.</summary>
    public double? CuttingEdgeHeight { get; init; }

    /// <summary>Overall length, used when <see cref="CuttingEdgeHeight"/> is not given.</summary>
    public double? Length { get; init; }

    /// <summary>Added to the length.</summary>
    public double LengthOffset { get; init; }

    /// <summary>Corner radius of a bull-nose tool.</summary>
    public double? CornerRadius { get; init; }

    /// <summary>Radius of the flat part (bull-nose without <see cref="CornerRadius"/>;
    /// tip of a chamfer tool).</summary>
    public double? FlatRadius { get; init; }

    /// <summary>Full angle of the cutting edge in degrees (V-bits, chamfer tools).</summary>
    public double? CuttingEdgeAngle { get; init; }

    /// <summary>Tip diameter of a V-bit/chamfer tool with a flat tip.</summary>
    public double? TipDiameter { get; init; }
}

/// <summary>Creates a <see cref="MillingCutter"/> from a tool description (port of
/// freecamlib's <c>cutterFromTool</c>).</summary>
public static class CutterFactory
{
    /// <summary>
    /// The cutter for <paramref name="tool"/>. Supported shapes: endmill, flycutter,
    /// slotcutter, ballend, tapered ball nose (approximated by a ball), bullnose/torus,
    /// vbit, engraver, drill, chamfer, countersink.
    /// </summary>
    /// <param name="tool">The tool.</param>
    /// <param name="length">Overrides the cutting length.</param>
    /// <exception cref="ArgumentException">Unusable diameter or unsupported shape.</exception>
    public static MillingCutter FromTool(ToolDefinition tool, double? length = null)
    {
        string shape = Normalize(tool.Shape);
        double d = tool.Diameter;
        if (!(d > 0)) throw new ArgumentException("tool has no usable Diameter");
        double l = length ?? ((tool.CuttingEdgeHeight ?? tool.Length ?? 2.0 * d) + tool.LengthOffset);
        l = Math.Max(l, 1e-3);

        switch (shape)
        {
            case "endmill" or "flycutter" or "slotcutter" or "flat" or "flatend":
                return new CylCutter(d, l);
            case "ballend" or "ballendmill" or "taperedballnose" or "ball":
                return new BallCutter(d, l);
            case "bullnose" or "torus" or "cornerradius" or "bull":
                {
                    double cr = tool.CornerRadius
                                ?? (tool.FlatRadius is double fr ? d / 2.0 - fr : d / 4.0);
                    if (cr <= 0) return new CylCutter(d, l);
                    if (cr >= d / 2.0) return new BallCutter(d, l);
                    return new BullCutter(d, cr, l);
                }
            case "vbit" or "engraver" or "drill" or "chamfer" or "chamfermill" or "countersink" or "cone":
                {
                    double angle = tool.CuttingEdgeAngle ?? 90.0;
                    double half = angle * Math.PI / 180.0 / 2.0;
                    double tip = tool.TipDiameter ?? 2.0 * (tool.FlatRadius ?? 0.0);
                    if (tip > 0.0 && tip < d) return new CylConeCutter(tip, d, half);
                    return new ConeCutter(d, half, l);
                }
            default:
                throw new ArgumentException($"unsupported tool shape '{tool.Shape}'");
        }
    }

    /// <summary>Lower case without '_', '-', ' '; a file name such as FreeCAD's
    /// <c>BitShape</c> "Shape/ballend.fcstd" is reduced to "ballend".</summary>
    private static string Normalize(string s)
    {
        if (s.Contains('/') || s.Contains('\\') || s.EndsWith(".fcstd", StringComparison.OrdinalIgnoreCase))
            s = Path.GetFileNameWithoutExtension(s.Replace('\\', '/').Split('/')[^1]);
        return new string(s.ToLowerInvariant().Where(ch => ch is not ('_' or '-' or ' ')).ToArray());
    }
}
