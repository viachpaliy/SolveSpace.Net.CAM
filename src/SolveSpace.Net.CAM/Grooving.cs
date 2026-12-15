namespace SolveSpace.CAM;

/// <summary>Where the groove is.</summary>
public enum GrooveKind
{
    /// <summary>On the outside diameter: the walls are at Z, the depth goes to a smaller diameter.</summary>
    External,

    /// <summary>In a bore: the walls are at Z, the depth goes to a larger diameter.</summary>
    Internal,

    /// <summary>On an end face: the walls are diameters, the depth goes along Z.</summary>
    Face,
}

/// <summary>Which corner of the grooving blade the program positions.</summary>
public enum GrooveReference
{
    /// <summary>The corner at the smaller across coordinate (lower Z; for a face groove, the smaller diameter).</summary>
    LowCorner,

    /// <summary>The corner at the larger across coordinate.</summary>
    HighCorner,
}

/// <summary>
/// Grooving on a lathe: external, internal and face grooves as wide as the blade or wider,
/// with plunge roughing (optionally pecked), a finishing pass down each wall and along the
/// bottom, and optional 45° chamfers on the groove's top edges.
/// </summary>
/// <remarks>
/// <para>The program is in diameter programming (X diameter, Z), feed per revolution
/// (<c>G95</c>), at constant surface speed or a fixed spindle speed, like
/// <see cref="PartingOff"/>.</para>
/// <para>The groove lies between the walls <see cref="WallLow"/> and <see cref="WallHigh"/>
/// (Z for external and internal grooves, diameters for a face groove), from
/// <see cref="Top"/> (the surface: a diameter, or the face's Z) to <see cref="Bottom"/>.
/// Allowances, pecks, chamfers and clearances are lengths: radial for external and internal
/// grooves, so they count twice in X.</para>
/// <para>Roughing plunges side by side, at most <see cref="Stepover"/> apart, leaving
/// <see cref="FinishAllowance"/> on the walls and the bottom. The finishing pass goes down
/// the low wall (cutting its chamfer on the way), along the bottom to the middle, out; then
/// down the high wall and along the bottom to the middle, so each side is finished by the
/// corner that faces it.</para>
/// </remarks>
/// <example>
/// <code>
/// var g = new Grooving
/// {
///     Kind = GrooveKind.External, WallLow = -20, WallHigh = -12, Top = 30, Bottom = 24,
///     BladeWidth = 3, SurfaceSpeed = 150, MaxSpindleSpeed = 2500,
///     FinishAllowance = 0.1, ChamferSize = 0.5,
/// };
/// g.Run();
/// Toolpath tp = g.GetPath();
/// </code>
/// </example>
public sealed class Grooving
{
    private bool _ran;

    /// <summary>The 45° chamfer cut starts this far outside the edge.</summary>
    public const double ChamferApproach = 0.2;

    // ---- geometry --------------------------------------------------------------------

    public GrooveKind Kind { get; set; } = GrooveKind.External;

    /// <summary>The groove's wall at the smaller across coordinate (Z, or a diameter for a face groove).</summary>
    public double WallLow { get; set; }

    /// <summary>The groove's wall at the larger across coordinate.</summary>
    public double WallHigh { get; set; }

    /// <summary>The surface the groove is cut into: a diameter (external, internal) or the face's Z.</summary>
    public double Top { get; set; }

    /// <summary>The groove's bottom: a diameter (external: smaller than <see cref="Top"/>;
    /// internal: larger) or a Z (face: either side of <see cref="Top"/>).</summary>
    public double Bottom { get; set; }

    /// <summary>Width of the blade's cutting edge.</summary>
    public double BladeWidth { get; set; }

    public GrooveReference Reference { get; set; } = GrooveReference.LowCorner;

    /// <summary>Roughing: the most the blade moves across between plunges; by default 0.8 × the blade's width.</summary>
    public double? Stepover { get; set; }

    /// <summary>Left on each wall and the bottom by roughing for the finishing pass.</summary>
    public double FinishAllowance { get; set; }

    /// <summary>Finish the walls and the bottom in one pass per side after roughing. It is
    /// left out when there is nothing for it to cut (no allowance and no chamfer): roughing
    /// then reaches the walls and leaves a flat bottom.</summary>
    public bool FinishPass { get; set; } = true;

    /// <summary>The program has a finishing pass.</summary>
    public bool Finishes => FinishPass && (FinishAllowance > 0 || ChamferSize > 0);

    /// <summary>Size of the 45° chamfers on both top edges (0: none); needs <see cref="FinishPass"/>.</summary>
    public double ChamferSize { get; set; }

    /// <summary>Roughing pecks (depth of each; null: none), backing off <see cref="PeckRetract"/>.</summary>
    public double? PeckDepth { get; set; }

    public double PeckRetract { get; set; } = 0.2;

    /// <summary>Clearance above the surface for moves across.</summary>
    public double Clearance { get; set; } = 1.0;

    /// <summary>Where the tool starts and ends: X for external grooves (by default the
    /// clearance diameter + 10), Z clear of the part for internal grooves (required) and
    /// face grooves (by default the clearance level + 10).</summary>
    public double? SafePosition { get; set; }

    // ---- cutting data ----------------------------------------------------------------

    public double? SurfaceSpeed { get; set; }
    public double MaxSpindleSpeed { get; set; } = 2000;
    public double SurfaceSpeedScale { get; set; } = 1000;
    public CssStyle CssStyle { get; set; } = CssStyle.LinuxCnc;
    public double SpindleSpeed { get; set; }

    /// <summary>Roughing feed per revolution.</summary>
    public double FeedPerRev { get; set; } = 0.08;

    /// <summary>Finishing feed per revolution; by default the roughing feed.</summary>
    public double? FinishFeedPerRev { get; set; }

    public string? SpindleOnCode { get; set; } = "M3";
    public string? SpindleOffCode { get; set; } = "M5";
    public string? CoolantOnCode { get; set; } = "M8";
    public string? CoolantOffCode { get; set; } = "M9";

    // ---- groove-local coordinates ----------------------------------------------------
    // a: across the groove, a length (Z, or the radius for a face groove);
    // t: depth into the material from the surface, a length (radial or along Z).

    private double K => Kind == GrooveKind.Face ? 1 : 2;          // machine depth units per length
    private double S => Math.Sign(Bottom - Top);                   // machine depth direction
    private double A0 => Kind == GrooveKind.Face ? WallLow / 2 : WallLow;
    private double A1 => Kind == GrooveKind.Face ? WallHigh / 2 : WallHigh;

    /// <summary>The groove's depth (a length).</summary>
    public double Depth => Math.Abs(Bottom - Top) / K;

    /// <summary>The groove's width (a length).</summary>
    public double Width => A1 - A0;

    /// <summary>The machine (X, Z) of the programmed corner when the blade's low corner is
    /// at across <paramref name="a"/> and depth <paramref name="t"/>.</summary>
    public (double x, double z) Machine(double a, double t)
    {
        double across = a + (Reference == GrooveReference.HighCorner ? BladeWidth : 0);
        double d = Top + S * K * t;
        return Kind == GrooveKind.Face ? (2 * across, d) : (d, across);
    }

    /// <summary>The low corner's across position of each roughing plunge.</summary>
    public IReadOnlyList<double> PlungePositions
    {
        get
        {
            double aw = FinishPass ? FinishAllowance : 0;
            double first = A0 + aw, last = A1 - aw - BladeWidth;
            double step = Stepover ?? 0.8 * BladeWidth;
            int n = last - first < 1e-9 ? 1 : (int)Math.Ceiling((last - first) / step - 1e-9) + 1;
            return n == 1 ? [first] : Enumerable.Range(0, n).Select(i => first + (last - first) * i / (n - 1)).ToList();
        }
    }

    /// <summary>The roughing depth (a length).</summary>
    public double RoughDepth => Depth - (FinishPass ? FinishAllowance : 0);

    public double RpmAt(double d) => LatheSpindle.RpmAt(d, SurfaceSpeed, MaxSpindleSpeed, SurfaceSpeedScale, SpindleSpeed);

    /// <summary>Time of the feed moves in minutes.</summary>
    public double CuttingTime { get; private set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        _ran = false;
        if (!(BladeWidth > 0)) throw new InvalidOperationException("BladeWidth must be > 0");
        if (!(Width >= BladeWidth - 1e-9)) throw new InvalidOperationException("the groove is narrower than the blade");
        switch (Kind)
        {
            case GrooveKind.External when !(Bottom < Top && Bottom > 0):
                throw new InvalidOperationException("an external groove's Bottom must be a diameter below Top");
            case GrooveKind.Internal when !(Bottom > Top && Top > 0):
                throw new InvalidOperationException("an internal groove's Bottom must be a diameter above Top (the bore)");
            case GrooveKind.Face when !(Bottom != Top && WallLow >= 0):
                throw new InvalidOperationException("a face groove needs Bottom != Top and WallLow >= 0");
            case GrooveKind.Internal when SafePosition is null:
                throw new InvalidOperationException("an internal groove needs SafePosition: a Z clear of the part");
            case GrooveKind.Internal when !(Top - 2 * Clearance > 0):
                throw new InvalidOperationException("Clearance is larger than the bore's radius");
        }
        if (!(FinishAllowance >= 0 && ChamferSize >= 0 && Clearance > 0 && PeckRetract > 0))
            throw new InvalidOperationException("FinishAllowance and ChamferSize must be >= 0, Clearance and PeckRetract > 0");
        if (!FinishPass && (FinishAllowance > 0 || ChamferSize > 0))
            throw new InvalidOperationException("FinishAllowance and ChamferSize need FinishPass");
        if (FinishPass && !(Width - 2 * FinishAllowance >= BladeWidth - 1e-9))
            throw new InvalidOperationException("the groove is too narrow for the blade with the finish allowance");
        if (!(FinishAllowance < Depth)) throw new InvalidOperationException("FinishAllowance must be less than the depth");
        if (!(ChamferSize < Depth)) throw new InvalidOperationException("ChamferSize must be less than the depth");
        if (Stepover is double so && !(so > 0 && so <= BladeWidth)) throw new InvalidOperationException("Stepover must be in (0, BladeWidth]");
        if (PeckDepth is double q && !(q > 0)) throw new InvalidOperationException("PeckDepth must be > 0");
        if (SurfaceSpeed is double v ? !(v > 0 && MaxSpindleSpeed > 0 && SurfaceSpeedScale > 0) : !(SpindleSpeed > 0))
            throw new InvalidOperationException("set SurfaceSpeed (> 0) with MaxSpindleSpeed, or SpindleSpeed");
        if (!(FeedPerRev > 0) || FinishFeedPerRev is double ff && !(ff > 0)) throw new InvalidOperationException("feeds must be > 0");
        _ran = true;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X diameters, Z.</summary>
    public Toolpath GetPath()
    {
        if (!_ran) throw new InvalidOperationException("Run() must be called before GetPath()");
        double W = BladeWidth, H = Depth, c = ChamferSize, e = ChamferApproach, clear = -Clearance;
        double fr = FeedPerRev, ff = FinishFeedPerRev ?? FeedPerRev;
        double time = 0;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"grooving, {Kind}: walls {WallLow:0.###} to {WallHigh:0.###}, {Top:0.###} to {Bottom:0.###}, blade {W:0.###}, {PlungePositions.Count} plunges")));

        double a = double.NaN, t = double.NaN;
        void Rapid(double? na, double? nt)
        {
            var (x, z) = Machine(na ?? a, nt ?? t);
            bool across = na is not null, depth = nt is not null;
            // X and Z of the move: across is Z (external, internal) or X (face)
            bool face = Kind == GrooveKind.Face;
            tp.Add(ToolpathCommand.Rapid(x: (face ? across : depth) ? x : null, z: (face ? depth : across) ? z : null));
            a = na ?? a; t = nt ?? t;
        }
        void Feed(double na, double nt, double f)
        {
            var (x, z) = Machine(na, nt);
            var (x0, z0) = Machine(a, t);
            tp.Add(new ToolpathCommand { Name = "G1", X = Math.Abs(x - x0) > 1e-12 ? x : null, Z = Math.Abs(z - z0) > 1e-12 ? z : null, F = f });
            // time: length over feed × rpm (the rpm at the middle diameter of the move)
            double len = Math.Sqrt((na - a) * (na - a) + (nt - t) * (nt - t));
            double mid = Kind == GrooveKind.Face ? 2 * ((a + na) / 2 + W / 2) : Top + S * K * (t + nt) / 2;
            time += len / (f * RpmAt(mid));
            a = na; t = nt;
        }

        // approach: external: X to the safe diameter, then Z, then X to the clearance level;
        // internal: Z clear of the part, X to the clearance diameter inside the bore, Z to
        // the groove; face: Z clear of the face, X, Z to the clearance level
        double first = PlungePositions[0];
        var (cx, cz) = Machine(first, clear);
        double safe = Kind switch
        {
            GrooveKind.External => SafePosition ?? cx + 10,
            GrooveKind.Internal => SafePosition!.Value,
            _ => SafePosition ?? cz - S * 10,
        };
        tp.Add(Kind == GrooveKind.External ? ToolpathCommand.Rapid(x: safe) : ToolpathCommand.Rapid(z: safe));
        LatheSpindle.Start(tp, SurfaceSpeed, MaxSpindleSpeed, CssStyle, SpindleSpeed, SpindleOnCode, CoolantOnCode);
        if (Kind == GrooveKind.External)
        {
            tp.Add(ToolpathCommand.Rapid(z: cz));
            tp.Add(ToolpathCommand.Rapid(x: cx));
        }
        else
        {
            tp.Add(ToolpathCommand.Rapid(x: cx));
            tp.Add(ToolpathCommand.Rapid(z: cz));
        }
        a = first;
        t = clear;

        // roughing plunges
        foreach (double p in PlungePositions)
        {
            if (Math.Abs(p - a) > 1e-12) Rapid(p, null);
            Feed(p, 0, fr);                       // in the air to the surface
            var stops = new List<double>();
            if (PeckDepth is double q)
                for (double s = q; s < RoughDepth - 1e-9; s += q) stops.Add(s);
            stops.Add(RoughDepth);
            foreach (double s in stops)
            {
                Feed(p, s, fr);
                if (s < RoughDepth - 1e-12) Rapid(null, s - PeckRetract);
            }
            Rapid(null, clear);
        }

        // finishing: each wall down from its top edge, then along the bottom to the middle
        if (Finishes)
        {
            tp.Add(ToolpathCommand.FromComment("finish"));
            double mid = (A0 + A1 - W) / 2;
            foreach (bool low in new[] { true, false })
            {
                double p = low ? A0 : A1 - W, outward = low ? -1 : 1;
                if (c > 0)
                {
                    Rapid(p + outward * (c + e), null);
                    Rapid(null, -e);
                    Feed(p, c, ff);               // the chamfer, with the corner facing it
                }
                else
                {
                    Rapid(p, null);
                    Feed(p, 0, ff);
                }
                Feed(p, H, ff);                   // the wall
                if (Math.Abs(mid - p) > 1e-12) Feed(mid, H, ff);   // the bottom
                Rapid(null, clear);
            }
        }

        // out, the way it came in
        tp.Add(Kind == GrooveKind.External ? ToolpathCommand.Rapid(x: safe) : ToolpathCommand.Rapid(z: safe));
        LatheSpindle.End(tp, SurfaceSpeed is not null, SpindleOffCode, CoolantOffCode);
        CuttingTime = time;
        return tp;
    }
}
