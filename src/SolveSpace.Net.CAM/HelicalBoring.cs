using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>
/// Helical boring (helix milling): holes larger than the end mill are cut by helical
/// interpolation (G2/G3 with Z) down to the bottom, with a full circle there for a flat
/// floor and an optional finishing helix on the wall.
/// </summary>
/// <remarks>
/// <para>The tool centre runs on a circle of radius <c>hole radius − cutter radius −
/// Allowance</c>, descending <see cref="Pitch"/> per turn. A helix of radius ρ cuts the ring
/// from ρ − r to ρ + r, so holes wider than twice the cutter diameter would leave a core:
/// then the hole is cut by several helixes, each from the top to the bottom, from a small
/// radius (which clears the middle) out to the final one, at most <see cref="Stepover"/>
/// apart. Between them the tool rises in the bore and moves out above the part.</para>
/// <para>With a <see cref="FinishAllowance"/> the roughing helixes stay that much inside and
/// a last helix at the final radius (at <see cref="FinishPitch"/>) finishes the wall. Each
/// helix ends with a full circle at the bottom. Climb milling turns counter-clockwise (G3)
/// inside a hole.</para>
/// </remarks>
/// <example>
/// <code>
/// var hb = new HelicalBoring([new DrillHole(20, 10, Diameter: 22)]);
/// hb.SetCutter(new CylCutter(10, 30));
/// hb.Top = 0; hb.Bottom = -15; hb.Pitch = 1.5;
/// hb.FinishAllowance = 0.2;
/// hb.Feed = 600;
/// hb.Run();
/// Toolpath tp = hb.GetPath();
/// </code>
/// </example>
public sealed class HelicalBoring
{
    private readonly List<DrillHole> _holes;
    private MillingCutter? _cutter;
    private List<DrillHole> _ordered = new();

    /// <param name="holes">The holes; a hole's <see cref="DrillHole.Diameter"/> of 0 means
    /// <see cref="Diameter"/>, and its <see cref="DrillHole.Bottom"/> overrides <see cref="Bottom"/>.</param>
    public HelicalBoring(IEnumerable<DrillHole> holes) { _holes = holes.ToList(); }

    /// <summary>Holes of <see cref="Diameter"/> at the given centres (z is ignored).</summary>
    public HelicalBoring(IEnumerable<Vector> centres) : this(centres.Select(c => new DrillHole(c.X, c.Y))) { }

    /// <summary>The full circles among SolveSpace curves with a diameter in the range (see
    /// <see cref="Drilling.FromCurves"/>).</summary>
    public static HelicalBoring FromCurves(SBezierList curves, double minDiameter = 0, double maxDiameter = double.PositiveInfinity) =>
        new(Drilling.FromCurves(curves, minDiameter, maxDiameter).Holes);

    // ---- settings --------------------------------------------------------------------

    public IReadOnlyList<DrillHole> Holes => _holes;

    public MillingCutter? Cutter => _cutter;

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    /// <summary>Diameter of holes that do not give their own.</summary>
    public double Diameter { get; set; }

    public double Top { get; set; }

    /// <summary>Bottom of holes that do not give their own.</summary>
    public double Bottom { get; set; }

    /// <summary>Depth per turn of the helix; by default a 2° ramp on each helix's circle.</summary>
    public double? Pitch { get; set; }

    /// <summary>Depth per turn of the finishing helix; by default twice <see cref="Pitch"/>.</summary>
    public double? FinishPitch { get; set; }

    /// <summary>Material left on the wall.</summary>
    public double Allowance { get; set; }

    /// <summary>Radial material the roughing helixes leave for a finishing helix (0: no finishing helix).</summary>
    public double FinishAllowance { get; set; }

    /// <summary>Largest radial step between roughing helixes; by default the cutter radius.
    /// At most the cutter diameter.</summary>
    public double? Stepover { get; set; }

    /// <summary>Climb milling for a clockwise spindle: counter-clockwise (G3).</summary>
    public bool Climb { get; set; } = true;

    /// <summary>Order the holes to shorten the travel (as in <see cref="Drilling"/>).</summary>
    public bool OptimizeOrder { get; set; } = true;

    public Vector? StartPoint { get; set; }

    public double SafeHeight { get; set; } = 10.0;

    /// <summary>The tool rapids down to this much above <see cref="Top"/>.</summary>
    public double RapidClearance { get; set; } = 1.0;

    public double? Feed { get; set; }

    /// <summary>Feed on the helix (going down); by default <see cref="Feed"/>.</summary>
    public double? HelixFeed { get; set; }

    // ---- results ---------------------------------------------------------------------

    /// <summary>The holes in cutting order (after <see cref="Run"/>).</summary>
    public IReadOnlyList<DrillHole> GetOrderedHoles() => _ordered;

    public double HoleDiameter(DrillHole h) => h.Diameter > 0 ? h.Diameter : Diameter;

    public double HoleBottom(DrillHole h) => h.Bottom ?? Bottom;

    /// <summary>The helix radii for <paramref name="h"/>: the roughing ones from the inside
    /// out, then the finishing one if any.</summary>
    public IReadOnlyList<double> HelixRadii(DrillHole h)
    {
        if (_cutter is null) throw new InvalidOperationException("no cutter");
        double r = _cutter.Radius;
        double final = HoleDiameter(h) / 2 - r - Allowance;
        double rough = final - FinishAllowance;
        double s = Stepover ?? r;
        var radii = new List<double>();
        if (rough <= r) radii.Add(rough);
        else
        {
            // innermost at r/2 (it clears the middle), then evenly out to the roughing radius
            double inner = r / 2;
            int n = (int)Math.Ceiling((rough - inner) / s - 1e-9);
            for (int k = 0; k <= n; k++) radii.Add(inner + (rough - inner) * k / n);
        }
        if (FinishAllowance > 0) radii.Add(final);
        return radii;
    }

    /// <summary>Depth per turn of a helix of radius <paramref name="rho"/>.</summary>
    public double PitchAt(double rho, bool finish)
    {
        double p = Pitch ?? 2 * Math.PI * rho * Math.Tan(2 * Math.PI / 180);
        return finish ? FinishPitch ?? 2 * p : p;
    }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and orders the holes.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        if (_holes.Count == 0) throw new InvalidOperationException("no holes");
        double r = _cutter.Radius;
        if (Pitch is double p && !(p > 0)) throw new InvalidOperationException("Pitch must be > 0");
        if (FinishPitch is double fp && !(fp > 0)) throw new InvalidOperationException("FinishPitch must be > 0");
        if (Stepover is double s && !(s > 0 && s <= 2 * r)) throw new InvalidOperationException("Stepover must be in (0, cutter diameter]");
        if (!(Allowance >= 0 && FinishAllowance >= 0)) throw new InvalidOperationException("allowances must be >= 0");
        foreach (DrillHole h in _holes)
        {
            double d = HoleDiameter(h);
            if (!(d > 0)) throw new InvalidOperationException($"hole at ({h.X}, {h.Y}) has no diameter");
            double rough = d / 2 - r - Allowance - FinishAllowance;
            if (!(rough > 1e-3))
                throw new InvalidOperationException($"hole of diameter {d:G6} at ({h.X}, {h.Y}) is too small for the cutter and allowances");
            if (!(HoleBottom(h) < Top)) throw new InvalidOperationException("the bottom must be below Top");
        }
        _ordered = OptimizeOrder ? Drilling.Order(_holes, StartPoint) : _holes.ToList();
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    public Toolpath GetPath()
    {
        if (_ordered.Count == 0) throw new InvalidOperationException("Run() must be called before GetPath()");
        double clear = Top + RapidClearance;
        double? helixFeed = HelixFeed ?? Feed;
        bool ccw = Climb;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant($"helical boring: {_ordered.Count} holes")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;
        foreach (DrillHole h in _ordered)
        {
            var c = new Vector(h.X, h.Y, 0);
            double bottom = HoleBottom(h);
            IReadOnlyList<double> radii = HelixRadii(h);
            for (int k = 0; k < radii.Count; k++)
            {
                bool finish = FinishAllowance > 0 && k == radii.Count - 1;
                double rho = radii[k], pitch = PitchAt(rho, finish);
                // start on the +X side; with several helixes each starts further out on the same line
                Vector start = c + new Vector(rho, 0, 0);
                tp.Add(ToolpathCommand.Rapid(start.X, start.Y));
                if (first) tp.Add(ToolpathCommand.Rapid(z: clear));
                first = false;
                tp.Add(ToolpathCommand.Linear(start.WithZ(Top), helixFeed));
                int halves = Math.Max(1, (int)Math.Ceiling((Top - bottom) / (pitch / 2) - 1e-9));
                Vector cur = start.WithZ(Top);
                Vector At(int half, double z)
                {
                    double a = (ccw ? 1 : -1) * half * Math.PI;
                    return new Vector(c.X + rho * Math.Cos(a), c.Y + rho * Math.Sin(a), z);
                }
                for (int i = 1; i <= halves; i++)
                {
                    Vector next = At(i, Top + (bottom - Top) * i / halves);
                    tp.Add(ToolpathCommand.Arc(cur, next, c, ccw, i == 1 ? helixFeed : null));
                    cur = next;
                }
                // a full circle at the bottom
                for (int i = halves + 1; i <= halves + 2; i++)
                {
                    Vector next = At(i, bottom);
                    tp.Add(ToolpathCommand.Arc(cur, next, c, ccw, i == halves + 1 ? Feed : null));
                    cur = next;
                }
                // off the wall towards the axis, then up out of the bore
                Vector off = c + (cur - c).WithZ(0) * (Math.Max(0, rho - Math.Min(rho, _cutter!.Radius * 0.5)) / rho);
                tp.Add(ToolpathCommand.Linear(off.WithZ(bottom), Feed));
                tp.Add(ToolpathCommand.Rapid(z: clear));
            }
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}
