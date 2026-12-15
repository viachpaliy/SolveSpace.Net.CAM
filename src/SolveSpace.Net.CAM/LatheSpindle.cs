namespace SolveSpace.CAM;

/// <summary>Spindle and feed-mode codes shared by the lathe operations.</summary>
internal static class LatheSpindle
{
    /// <summary>Spindle speed limit and constant surface speed (or a fixed speed), spindle
    /// on, coolant on, feed per revolution.</summary>
    public static void Start(Toolpath tp, double? surfaceSpeed, double maxRpm, CssStyle style, double rpm,
                             string? spindleOn, string? coolantOn)
    {
        if (surfaceSpeed is double v)
        {
            if (style == CssStyle.Fanuc)
            {
                tp.Add(ToolpathCommand.Code("G50", maxRpm));
                tp.Add(ToolpathCommand.Code("G96", v));
            }
            else tp.Add(new ToolpathCommand { Name = "G96", D = maxRpm, S = v });
            if (spindleOn is not null) tp.Add(ToolpathCommand.Code(spindleOn));
        }
        else
        {
            tp.Add(ToolpathCommand.Code("G97"));
            if (spindleOn is not null) tp.Add(ToolpathCommand.Code(spindleOn, rpm));
        }
        if (coolantOn is not null) tp.Add(ToolpathCommand.Code(coolantOn));
        tp.Add(ToolpathCommand.Code("G95"));
    }

    /// <summary>Coolant off, spindle off, back to fixed speed and feed per minute.</summary>
    public static void End(Toolpath tp, bool css, string? spindleOff, string? coolantOff)
    {
        if (coolantOff is not null) tp.Add(ToolpathCommand.Code(coolantOff));
        if (spindleOff is not null) tp.Add(ToolpathCommand.Code(spindleOff));
        if (css) tp.Add(ToolpathCommand.Code("G97"));
        tp.Add(ToolpathCommand.Code("G94"));
    }

    /// <summary>Spindle rpm at diameter <paramref name="d"/>.</summary>
    public static double RpmAt(double d, double? surfaceSpeed, double maxRpm, double scale, double rpm) =>
        surfaceSpeed is double v ? Math.Min(maxRpm, v * scale / (Math.PI * Math.Max(Math.Abs(d), 1e-9))) : rpm;
}
