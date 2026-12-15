using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>Outside or inside turning.</summary>
public enum TurnKind
{
    /// <summary>On the outside: the stock is a bar, the profile is the part's outside.</summary>
    External,

    /// <summary>Boring: the stock is a pre-drilled bore, the profile is the part's inside.</summary>
    Internal,
}

/// <summary>One element of a <see cref="TurnProfile"/>: a line, or an arc (with its centre),
/// to (<see cref="Z"/>, <see cref="Radius"/>).</summary>
/// <param name="Z">Z of the end point.</param>
/// <param name="Radius">Radius of the end point.</param>
/// <param name="CentreZ">For an arc: Z of its centre.</param>
/// <param name="CentreRadius">For an arc: radius of its centre.</param>
/// <param name="Ccw">For an arc: counter-clockwise as drawn with Z to the right and the radius up.</param>
public sealed record TurnSegment(double Z, double Radius, double? CentreZ = null, double? CentreRadius = null, bool Ccw = false)
{
    public bool IsArc => CentreZ is not null && CentreRadius is not null;
}

/// <summary>
/// The finished part's profile for <see cref="Turning"/>: a chain of lines and arcs in the
/// (Z, radius) half-section, from the free end of the part toward the chuck (Z never increasing).
/// </summary>
public sealed class TurnProfile
{
    public double StartZ { get; }
    public double StartRadius { get; }
    public List<TurnSegment> Segments { get; } = new();

    public TurnProfile(double startZ, double startRadius) { StartZ = startZ; StartRadius = startRadius; }

    public static TurnProfile Start(double z, double radius) => new(z, radius);

    public TurnProfile LineTo(double z, double radius)
    {
        Segments.Add(new TurnSegment(z, radius));
        return this;
    }

    /// <summary>An arc to (z, radius) around (centreZ, centreRadius), counter-clockwise as
    /// drawn with Z to the right and the radius up (a convex corner of an outside profile).</summary>
    public TurnProfile ArcTo(double z, double radius, double centreZ, double centreRadius, bool ccw)
    {
        Segments.Add(new TurnSegment(z, radius, centreZ, centreRadius, ccw));
        return this;
    }

    /// <summary>
    /// The profile from sketch curves of the half-section: sketch X is Z and sketch Y the
    /// radius. The curves must join into one open chain; it is turned round to start at the
    /// free end (the larger Z). Circular arcs stay arcs; other curves become lines within
    /// <paramref name="chordTol"/>.
    /// </summary>
    public static TurnProfile FromCurves(SBezierList curves, double chordTol = 0, double joinTolerance = 1e-6)
    {
        Engraving e = Engraving.FromCurves(curves, chordTol, joinTolerance);
        IReadOnlyList<EngravingChain> chains = e.InputChains;
        if (chains.Count != 1 || chains[0].Closed)
            throw new ArgumentException($"the curves must form one open chain (found {chains.Count}{(chains.Count == 1 ? ", closed" : "")})");
        EngravingChain ch = chains[0];
        if (ch.End.X > ch.Start.X) ch = ch.Reversed();
        var p = new TurnProfile(ch.Start.X, ch.Start.Y);
        foreach (EngravingMove m in ch.Moves)
        {
            if (m.Centre is Vector c) p.ArcTo(m.End.X, m.End.Y, c.X, c.Y, m.Ccw);
            else p.LineTo(m.End.X, m.End.Y);
        }
        return p;
    }
}

/// <summary>
/// Turning on a lathe: roughing in axial passes (like G71) down to an allowance, a contour
/// pass that takes off the steps, and a finishing pass along the profile, outside or inside,
/// with the tool nose radius compensated in the program and arcs written as arcs.
/// </summary>
/// <remarks>
/// <para>The program is in diameter programming (X diameter, Z), plane G18, feed per
/// revolution (<c>G95</c>), at constant surface speed or a fixed spindle speed like the
/// other lathe operations. The tool cuts toward −Z, from the free end of the part.</para>
/// <para>The nose path is the profile offset by the nose radius (plus the allowance when
/// roughing): offset lines, arcs round convex corners and arcs of the profile, lines meeting
/// in concave corners. The program positions the imaginary tool tip (where the tool's
/// edges touch a face and a diameter; the usual point to set the tool on) unless
/// <see cref="ProgramNoseCentre"/> is set. Turn the controller's own compensation off (G40).</para>
/// <para>A profile may dip toward the chuck (an undercut) only as steeply as
/// <see cref="TrailingEdgeAngle"/>, the angle of the insert's trailing edge to the axis
/// (about 52° for a 35° insert in a 93° holder, 32° for a 55° insert; 0, the default,
/// allows no dips). Roughing reaches into the dips from above.</para>
/// </remarks>
/// <example>
/// <code>
/// var profile = TurnProfile.Start(0, 0).LineTo(0, 8).LineTo(-1, 9).LineTo(-15, 9)
///     .ArcTo(-17, 11, -17, 9, false).LineTo(-30, 11).LineTo(-30, 15);
/// var t = new Turning(profile) { StockDiameter = 30, NoseRadius = 0.8, SurfaceSpeed = 200, MaxSpindleSpeed = 3000 };
/// t.Run();
/// Toolpath tp = t.GetPath();
/// </code>
/// </example>
public sealed class Turning
{
    private bool _ran;

    public Turning(TurnProfile profile) { Profile = profile ?? throw new ArgumentNullException(nameof(profile)); }

    public TurnProfile Profile { get; }

    public TurnKind Kind { get; set; } = TurnKind.External;

    /// <summary>The stock: the bar's diameter (external) or the pre-drilled bore (internal).</summary>
    public double StockDiameter { get; set; }

    /// <summary>The insert's nose radius.</summary>
    public double NoseRadius { get; set; } = 0.4;

    /// <summary>Program the nose centre instead of the imaginary tool tip.</summary>
    public bool ProgramNoseCentre { get; set; }

    /// <summary>Angle of the insert's trailing edge to the axis, in degrees: the steepest
    /// dip toward the chuck the profile may have (0: none).</summary>
    public double TrailingEdgeAngle { get; set; }

    public bool Rough { get; set; } = true;
    public bool Finish { get; set; } = true;

    /// <summary>Radial depth of each roughing pass.</summary>
    public double DepthOfCut { get; set; } = 2.0;

    /// <summary>Left for finishing, measured square to the profile (with both roughing and finishing).</summary>
    public double Allowance { get; set; } = 0.2;

    /// <summary>Roughing: the tool pulls off at 45° by this much (radial) at the end of a pass; at most <see cref="DepthOfCut"/>.</summary>
    public double RetractDistance { get; set; } = 0.5;

    /// <summary>Clearance in front of the part's free end and above the stock.</summary>
    public double Clearance { get; set; } = 1.0;

    /// <summary>Where the tool starts and ends: X for external turning (by default the
    /// clearance diameter + 10), a Z clear of the part for internal turning (required).</summary>
    public double? SafePosition { get; set; }

    public double? SurfaceSpeed { get; set; }
    public double MaxSpindleSpeed { get; set; } = 2000;
    public double SurfaceSpeedScale { get; set; } = 1000;
    public CssStyle CssStyle { get; set; } = CssStyle.LinuxCnc;
    public double SpindleSpeed { get; set; }

    public double RoughFeedPerRev { get; set; } = 0.25;
    public double FinishFeedPerRev { get; set; } = 0.1;

    public string? SpindleOnCode { get; set; } = "M3";
    public string? SpindleOffCode { get; set; } = "M5";
    public string? CoolantOnCode { get; set; } = "M8";
    public string? CoolantOffCode { get; set; } = "M9";

    // ---- results ---------------------------------------------------------------------

    /// <summary>The diameters the roughing passes cut to (the tool's edge, not its nose centre).</summary>
    public IReadOnlyList<double> RoughDiameters { get; private set; } = [];

    /// <summary>Time of the feed moves in minutes.</summary>
    public double CuttingTime { get; private set; }

    // ---- geometry in the (z, y) plane: y = radius outside, −radius inside, so the stock
    // ---- to remove is always above the profile and the tool comes from above

    private double Sg => Kind == TurnKind.External ? 1 : -1;

    private sealed record Elem(double Az, double Ay, double Bz, double By, double Cz, double Cy, double R, bool Arc, bool Ccw);

    private List<Elem> Elements()
    {
        double s = Sg;
        var list = new List<Elem>();
        double z = Profile.StartZ, y = s * Profile.StartRadius;
        foreach (TurnSegment g in Profile.Segments)
        {
            double bz = g.Z, by = s * g.Radius;
            if (g.IsArc)
            {
                double cz = g.CentreZ!.Value, cy = s * g.CentreRadius!.Value;
                list.Add(new Elem(z, y, bz, by, cz, cy, Math.Sqrt((z - cz) * (z - cz) + (y - cy) * (y - cy)), true, s > 0 ? g.Ccw : !g.Ccw));
            }
            else list.Add(new Elem(z, y, bz, by, 0, 0, 0, false, false));
            (z, y) = (bz, by);
        }
        return list;
    }

    private enum CandKind { Line, Upper, Lower, Floor, Wall }

    /// <summary>A function y(z) on [Lo, Hi] (Floor: on (Lo, Hi]).</summary>
    private sealed record Cand(CandKind Kind, double Lo, double Hi, double Z0 = 0, double Y0 = 0, double Z1 = 0, double Y1 = 0, double Cz = 0, double Cy = 0, double R = 0)
    {
        public bool Covers(double z) => Kind == CandKind.Floor ? z > Lo + 1e-12 && z <= Hi + 1e-12 : z >= Lo - 1e-12 && z <= Hi + 1e-12;

        public double Eval(double z) => Kind switch
        {
            CandKind.Line => Math.Abs(Z1 - Z0) < 1e-15 ? Math.Max(Y0, Y1) : Y0 + (Y1 - Y0) * (z - Z0) / (Z1 - Z0),
            CandKind.Upper => Cy + Math.Sqrt(Math.Max(0, R * R - (z - Cz) * (z - Cz))),
            CandKind.Lower => Cy - Math.Sqrt(Math.Max(0, R * R - (z - Cz) * (z - Cz))),
            CandKind.Floor => Y0,
            _ => double.PositiveInfinity,
        };
    }

    /// <summary>A piece of the nose path between Hi and Lo (z decreasing); Cand null: nothing there (−∞).</summary>
    private sealed record Piece(double Hi, double Lo, Cand? Cand)
    {
        public double At(double z) => Cand?.Eval(z) ?? double.NegativeInfinity;
    }

    /// <summary>The upper envelope of the profile offset by <paramref name="rho"/>, from
    /// <paramref name="zHigh"/> down to the end wall; a floor at <paramref name="floor"/> in
    /// front of the part if given.</summary>
    private List<Piece> Envelope(List<Elem> els, double rho, double zHigh, double? floor)
    {
        var cands = new List<Cand>();
        var verts = new List<(double z, double y)> { (els[0].Az, els[0].Ay) };
        verts.AddRange(els.Select(e => (e.Bz, e.By)));
        foreach (var (vz, vy) in verts) cands.Add(new Cand(CandKind.Upper, vz - rho, vz + rho, Cz: vz, Cy: vy, R: rho));
        foreach (Elem e in els)
        {
            if (!e.Arc)
            {
                double dz = e.Bz - e.Az, dy = e.By - e.Ay, len = Math.Sqrt(dz * dz + dy * dy);
                if (Math.Abs(dz) < 1e-12 || len < 1e-12) continue;     // vertical: its upper end's disk covers it
                double nz = -dy / len, ny = dz / len;
                if (ny < 0) { nz = -nz; ny = -ny; }
                double z0 = e.Az + rho * nz, y0 = e.Ay + rho * ny, z1 = e.Bz + rho * nz, y1 = e.By + rho * ny;
                cands.Add(new Cand(CandKind.Line, Math.Min(z0, z1), Math.Max(z0, z1), z0, y0, z1, y1));
            }
            else
            {
                double r = e.Ccw ? e.R + rho : e.R - rho;   // convex (centre on the part side) or concave
                if (r <= 1e-9) continue;
                double za = e.Cz + r * (e.Az - e.Cz) / e.R, zb = e.Cz + r * (e.Bz - e.Cz) / e.R;
                cands.Add(new Cand(e.Ccw ? CandKind.Upper : CandKind.Lower, Math.Min(za, zb), Math.Max(za, zb), Cz: e.Cz, Cy: e.Cy, R: r));
            }
        }
        double first = els[0].Az, last = els[^1].Bz, zWall = last + rho;
        cands.Add(new Cand(CandKind.Wall, double.NegativeInfinity, zWall));
        if (floor is double fy) cands.Add(new Cand(CandKind.Floor, first, double.PositiveInfinity, Y0: fy));

        // critical points: domain ends and crossings of every pair
        var crit = new List<double> { zHigh, zWall, first };
        foreach (Cand c in cands) { crit.Add(c.Lo); crit.Add(c.Hi); }
        var finite = cands.Where(c => c.Kind != CandKind.Wall).ToList();
        for (int i = 0; i < finite.Count; i++)
            for (int j = i + 1; j < finite.Count; j++)
            {
                Cand a = finite[i], b = finite[j];
                double lo = Math.Max(Math.Max(a.Lo, b.Lo), zWall), hi = Math.Min(Math.Min(a.Hi, b.Hi), zHigh);
                if (hi - lo < 1e-12) continue;
                const int n = 48;
                double prevZ = lo, prevH = a.Eval(lo) - b.Eval(lo);
                for (int k = 1; k <= n; k++)
                {
                    double z = lo + (hi - lo) * k / n, h = a.Eval(z) - b.Eval(z);
                    if (prevH * h < 0)
                    {
                        double l = prevZ, r2 = z, hl = prevH;
                        for (int it = 0; it < 60; it++)
                        {
                            double m = (l + r2) / 2, hm = a.Eval(m) - b.Eval(m);
                            if (hm * hl <= 0) r2 = m; else { l = m; hl = hm; }
                        }
                        crit.Add((l + r2) / 2);
                    }
                    prevZ = z; prevH = h;
                }
            }
        var zs = crit.Where(z => z >= zWall - 1e-12 && z <= zHigh + 1e-12 && !double.IsInfinity(z))
                     .Select(z => Math.Clamp(z, zWall, zHigh)).OrderByDescending(z => z).ToList();
        var pts = new List<double>();
        foreach (double z in zs) if (pts.Count == 0 || pts[^1] - z > 1e-9) pts.Add(z);

        var pieces = new List<Piece>();
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            double hi = pts[i], lo = pts[i + 1], mid = (hi + lo) / 2;
            Cand? best = null;
            double bestV = double.NegativeInfinity;
            foreach (Cand c in cands)
                if (c.Covers(mid) && c.Kind != CandKind.Wall)
                {
                    double v = c.Eval(mid);
                    if (v > bestV + 1e-12) { bestV = v; best = c; }
                }
            if (pieces.Count > 0 && ReferenceEquals(pieces[^1].Cand, best)) pieces[^1] = pieces[^1] with { Lo = lo };
            else pieces.Add(new Piece(hi, lo, best));
        }
        return pieces;
    }

    /// <summary>Where along z the envelope is below <paramref name="y"/>: intervals (high z, low z), from the free end.</summary>
    private static List<(double hi, double lo)> Below(List<Piece> env, double y)
    {
        var res = new List<(double hi, double lo)>();
        void Add(double hi, double lo)
        {
            if (hi - lo < 1e-9) return;
            if (res.Count > 0 && res[^1].lo - hi < 1e-9) res[^1] = (res[^1].hi, lo);
            else res.Add((hi, lo));
        }
        foreach (Piece p in env)
        {
            const int n = 32;
            double z0 = p.Hi;
            bool b0 = p.At(z0) < y - 1e-9;
            double start = b0 ? z0 : double.NaN;
            for (int k = 1; k <= n; k++)
            {
                double z1 = p.Hi + (p.Lo - p.Hi) * k / n;
                bool b1 = p.At(z1) < y - 1e-9;
                if (b1 != b0)
                {
                    double l = z0, r = z1;
                    for (int it = 0; it < 60; it++)
                    {
                        double m = (l + r) / 2;
                        if ((p.At(m) < y - 1e-9) == b0) l = m; else r = m;
                    }
                    double zc = (l + r) / 2;
                    if (b0) Add(start, zc); else start = zc;
                    b0 = b1;
                }
                z0 = z1;
            }
            if (b0) Add(start, p.Lo);
        }
        return res;
    }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings and the profile.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings or profile.</exception>
    public void Run()
    {
        _ran = false;
        if (Profile.Segments.Count == 0) throw new InvalidOperationException("the profile has no segments");
        if (!(StockDiameter > 0)) throw new InvalidOperationException("StockDiameter must be > 0");
        if (!(NoseRadius > 0)) throw new InvalidOperationException("NoseRadius must be > 0");
        if (!Rough && !Finish) throw new InvalidOperationException("nothing to do: Rough and Finish are both off");
        if (!(DepthOfCut > 0 && Allowance >= 0 && Clearance > 0 && RetractDistance > 0 && RetractDistance <= DepthOfCut))
            throw new InvalidOperationException("DepthOfCut and Clearance must be > 0, Allowance >= 0, RetractDistance in (0, DepthOfCut]");
        if (!(TrailingEdgeAngle >= 0 && TrailingEdgeAngle < 90)) throw new InvalidOperationException("TrailingEdgeAngle must be in [0, 90)");
        if (SurfaceSpeed is double v ? !(v > 0 && MaxSpindleSpeed > 0 && SurfaceSpeedScale > 0) : !(SpindleSpeed > 0))
            throw new InvalidOperationException("set SurfaceSpeed (> 0) with MaxSpindleSpeed, or SpindleSpeed");
        if (!(RoughFeedPerRev > 0 && FinishFeedPerRev > 0)) throw new InvalidOperationException("feeds must be > 0");
        if (Kind == TurnKind.Internal && SafePosition is null) throw new InvalidOperationException("internal turning needs SafePosition: a Z clear of the part");
        if (Kind == TurnKind.Internal && !(StockDiameter / 2 - NoseRadius - Clearance >= 0))
            throw new InvalidOperationException("the bore is too small for the nose radius and the clearance");

        double stockY = Sg * StockDiameter / 2, maxDip = TrailingEdgeAngle * Math.PI / 180;
        if (Profile.StartRadius < 0 || Profile.Segments.Any(g => g.Radius < 0))
            throw new InvalidOperationException("radii must be >= 0");
        double z = Profile.StartZ;
        foreach (Elem e in Elements())
        {
            if (e.Ay > stockY + 1e-9 || e.By > stockY + 1e-9)
                throw new InvalidOperationException(Kind == TurnKind.External ? "the profile is outside the bar" : "the profile is inside the pre-drilled bore");
            if (e.Bz > e.Az + 1e-12) throw new InvalidOperationException($"the profile goes back toward the free end at Z{e.Bz:G6}: Z must not increase");
            if (!e.Arc)
            {
                double dz = e.Az - e.Bz, dy = e.Ay - e.By;       // dy > 0: a dip toward the chuck
                if (dy > 1e-12 && (dz < 1e-12 || Math.Atan2(dy, dz) > maxDip + 1e-9))
                    throw new InvalidOperationException($"the profile dips toward the chuck at Z{e.Az:G6} more steeply than TrailingEdgeAngle ({TrailingEdgeAngle} deg)");
            }
            else
            {
                double rb = Math.Sqrt((e.Bz - e.Cz) * (e.Bz - e.Cz) + (e.By - e.Cy) * (e.By - e.Cy));
                if (Math.Abs(rb - e.R) > 1e-6 * Math.Max(1, e.R)) throw new InvalidOperationException($"the arc ending at Z{e.Bz:G6} is not round about its centre");
                // angles in the (z, y) plane; to keep z from increasing a convex arc (ccw)
                // runs over the upper half from right to left, a concave one (cw) under the
                // lower half from right to left
                double ta = Math.Atan2(e.Ay - e.Cy, e.Az - e.Cz), tb = Math.Atan2(e.By - e.Cy, e.Bz - e.Cz);
                bool ok;
                if (e.Ccw)
                {
                    static double Up(double t) => t < -1e-9 ? t + 2 * Math.PI : Math.Max(t, 0);
                    (ta, tb) = (Up(ta), Up(tb));
                    ok = e.Ay >= e.Cy - 1e-9 && e.By >= e.Cy - 1e-9 && tb >= ta - 1e-12;
                    // falls toward the chuck past the top: steepest at its end
                    if (ok && tb - Math.PI / 2 > maxDip + 1e-9)
                        throw new InvalidOperationException($"the arc ending at Z{e.Bz:G6} dips toward the chuck more steeply than TrailingEdgeAngle");
                }
                else
                {
                    static double Down(double t) => t > 1e-9 ? t - 2 * Math.PI : Math.Min(t, 0);
                    (ta, tb) = (Down(ta), Down(tb));
                    ok = e.Ay <= e.Cy + 1e-9 && e.By <= e.Cy + 1e-9 && tb <= ta + 1e-12;
                    // falls toward the chuck before the bottom: steepest at its start
                    if (ok && ta > -Math.PI / 2 && ta + Math.PI / 2 > maxDip + 1e-9)
                        throw new InvalidOperationException($"the arc starting at Z{e.Az:G6} dips toward the chuck more steeply than TrailingEdgeAngle");
                }
                if (!ok) throw new InvalidOperationException($"the arc ending at Z{e.Bz:G6} turns back toward the free end");
            }
            z = e.Bz;
        }
        if (Profile.StartZ - z < 1e-9) throw new InvalidOperationException("the profile has no length along Z");
        _ran = true;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X diameters, Z.</summary>
    public Toolpath GetPath()
    {
        if (!_ran) throw new InvalidOperationException("Run() must be called before GetPath()");
        List<Elem> els = Elements();
        double s = Sg, R = NoseRadius, tip = ProgramNoseCentre ? 0 : 1;
        double allow = Rough && Finish ? Allowance : 0;
        double first = els[0].Az, stockY = s * StockDiameter / 2;
        double zAir = first + R + allow + Clearance, yTop = stockY + R + Clearance;
        double yFirst = els[0].Ay;
        double time = 0;
        var tp = new Toolpath();

        (double x, double z) M(double z, double y) => (s * 2 * (y - R * tip), z - R * tip);
        double Dia(double y) => Math.Abs(2 * y);     // the diameter at the nose centre, for the rpm
        double RpmAt(double y) => LatheSpindle.RpmAt(Dia(y), SurfaceSpeed, MaxSpindleSpeed, SurfaceSpeedScale, SpindleSpeed);

        double cz = double.NaN, cy = double.NaN;
        void Rapid(double z, double y)
        {
            var (mx, mz) = M(z, y);
            var (px, pz) = double.IsNaN(cz) ? (double.NaN, double.NaN) : M(cz, cy);
            bool dx = double.IsNaN(px) || Math.Abs(mx - px) > 1e-12, dz = double.IsNaN(pz) || Math.Abs(mz - pz) > 1e-12;
            if (dx || dz) tp.Add(ToolpathCommand.Rapid(x: dx ? mx : null, z: dz ? mz : null));
            (cz, cy) = (z, y);
        }
        void Line(double z, double y, double f)
        {
            var (mx, mz) = M(z, y);
            var (px, pz) = M(cz, cy);
            bool dx = Math.Abs(mx - px) > 1e-6, dz = Math.Abs(mz - pz) > 1e-6;
            if (!dx && !dz) { (cz, cy) = (z, y); return; }   // nothing (rounding where pieces meet)
            tp.Add(new ToolpathCommand { Name = "G1", X = dx ? mx : null, Z = dz ? mz : null, F = f });
            time += Math.Sqrt((z - cz) * (z - cz) + (y - cy) * (y - cy)) / (f * RpmAt((y + cy) / 2));
            (cz, cy) = (z, y);
        }
        void Arc(double z, double y, Cand c, double f)
        {
            var (mx, mz) = M(z, y);
            var (px, pz) = M(cz, cy);
            if (Math.Abs(mx - px) < 1e-6 && Math.Abs(mz - pz) < 1e-6) { (cz, cy) = (z, y); return; }
            // on the top of a circle going −z: counter-clockwise in (z, y); y = −radius inside mirrors it
            bool ccw = (c.Kind == CandKind.Upper) == (s > 0);
            tp.Add(new ToolpathCommand { Name = ccw ? "G3" : "G2", X = mx, Z = mz, R = c.R, F = f });
            double a0 = Math.Atan2(cy - c.Cy, cz - c.Cz), a1 = Math.Atan2(y - c.Cy, z - c.Cz);
            double sweep = Math.Abs(a1 - a0);
            if (sweep > Math.PI + 1e-9) sweep = 2 * Math.PI - sweep;
            time += c.R * sweep / (f * RpmAt((y + cy) / 2));
            (cz, cy) = (z, y);
        }
        // follows an envelope from zAir to its end wall, then up to the top, at feed f
        void Follow(List<Piece> env, double f)
        {
            foreach (Piece p in env)
            {
                double y0 = p.At(p.Hi), y1 = p.At(p.Lo);
                if (Math.Abs(y0 - cy) > 1e-9) Line(p.Hi, y0, f);              // a step (a face)
                if (p.Cand is { Kind: CandKind.Upper or CandKind.Lower } c) Arc(p.Lo, y1, c, f);
                else Line(p.Lo, y1, f);
            }
            Line(cz, yTop, f);                                                   // up the last face, out
        }

        string what = Rough && Finish ? "rough and finish" : Rough ? "rough" : "finish";
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"turning, {Kind} {what}: stock D{StockDiameter:0.###}, nose R{R:0.###}{(ProgramNoseCentre ? " centre" : " tip")}, depth of cut {DepthOfCut:0.###}, allowance {allow:0.###}")));
        double safe = Kind == TurnKind.External ? SafePosition ?? StockDiameter + 2 * Clearance + 10 : SafePosition!.Value;
        tp.Add(Kind == TurnKind.External ? ToolpathCommand.Rapid(x: safe) : ToolpathCommand.Rapid(z: safe));
        LatheSpindle.Start(tp, SurfaceSpeed, MaxSpindleSpeed, CssStyle, SpindleSpeed, SpindleOnCode, CoolantOnCode);
        tp.Add(ToolpathCommand.Code("G18"));
        tp.Add(ToolpathCommand.Code("G40"));
        var (ax, az) = M(zAir, yTop);
        if (Kind == TurnKind.External) { tp.Add(ToolpathCommand.Rapid(z: az)); tp.Add(ToolpathCommand.Rapid(x: ax)); }
        else { tp.Add(ToolpathCommand.Rapid(x: ax)); tp.Add(ToolpathCommand.Rapid(z: az)); }
        (cz, cy) = (zAir, yTop);

        var levels = new List<double>();
        if (Rough)
        {
            double rho = R + allow;
            List<Piece> rough = Envelope(els, rho, zAir, null);
            double minEnv = rough.Where(p => p.Cand is not null)
                                 .SelectMany(p => Enumerable.Range(0, 33).Select(k => p.At(p.Hi + (p.Lo - p.Hi) * k / 32.0)))
                                 .Min();
            for (int k = 1; ; k++)
            {
                double y = stockY + R - k * DepthOfCut;
                if (!(y > minEnv + 1e-6)) break;
                levels.Add(y);
            }
            double rr = RetractDistance;
            // the passes of each level (in front of the part there is nothing to cut)
            var passes = levels.Select(y => (y, Below(rough, y).Where(iv => iv.lo < first + R - 1e-9).ToList()))
                               .Where(l => l.Item2.Count > 0).ToList();
            levels = passes.Select(l => l.y).ToList();
            tp.Add(ToolpathCommand.FromComment($"roughing: {levels.Count} levels"));
            foreach (var (y, intervals) in passes)
            {
                double yPrev = y + DepthOfCut;
                foreach (var (hi, lo) in intervals)
                {
                    bool fromFront = hi >= zAir - 1e-9;
                    if (fromFront)
                    {
                        Rapid(zAir, y);
                    }
                    else
                    {
                        Rapid(zAir, yTop);
                        Rapid(hi, yTop);
                        Rapid(hi, yPrev);
                        Line(hi, y, RoughFeedPerRev);            // down into the dip
                    }
                    Line(lo, y, RoughFeedPerRev);
                    double pz = Math.Min(lo + rr, hi);
                    Rapid(pz, y + rr);                          // pull off at 45°
                    if (fromFront) Rapid(zAir, y + rr);
                    else { Rapid(pz, yTop); Rapid(zAir, yTop); }
                }
            }
            tp.Add(ToolpathCommand.FromComment("roughing contour"));
            List<Piece> contour = Envelope(els, rho, zAir, yFirst + allow);
            Rapid(zAir, contour[0].At(zAir));
            Follow(contour, RoughFeedPerRev);
            Rapid(zAir, yTop);
        }
        if (Finish)
        {
            tp.Add(ToolpathCommand.FromComment("finishing"));
            List<Piece> fin = Envelope(els, R, zAir, yFirst);
            Rapid(zAir, fin[0].At(zAir));
            Follow(fin, FinishFeedPerRev);
            Rapid(zAir, yTop);
        }
        tp.Add(Kind == TurnKind.External ? ToolpathCommand.Rapid(x: safe) : ToolpathCommand.Rapid(z: safe));
        LatheSpindle.End(tp, SurfaceSpeed is not null, SpindleOffCode, CoolantOffCode);
        RoughDiameters = levels.Select(y => Math.Abs(2 * (y - R))).ToList();
        CuttingTime = time;
        return tp;
    }
}
