using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;

namespace SolveSpace.CAM.Tests;

internal static class TurningTestExtensions
{
    public static TR Let<T, TR>(this T x, Func<T, TR> f) => f(x);
}

public class TurningTests(ITestOutputHelper output)
{
    // ---- the test profiles (Z, radius) -----------------------------------------------

    /// <summary>A shaft: face to the centre, chamfer, D18, concave fillet R2 into a taper, D26, shoulder to the bar.</summary>
    private static TurnProfile Shaft() => TurnProfile.Start(0, 0).LineTo(0, 8).LineTo(-1, 9).LineTo(-15, 9)
        .ArcTo(-17, 11, -15, 11, false).LineTo(-25, 13).LineTo(-32, 13).LineTo(-32, 15);

    /// <summary>A ball end R6, D12, a shoulder to D20 that ends below the bar (the rest stays stock).</summary>
    private static TurnProfile Ball() => TurnProfile.Start(0, 0).ArcTo(-6, 6, -6, 0, true).LineTo(-20, 6).LineTo(-20, 10).LineTo(-30, 10);

    /// <summary>A dip of 26.6° toward the chuck and back up.</summary>
    private static TurnProfile Dip() => TurnProfile.Start(0, 0).LineTo(0, 12).LineTo(-10, 12).LineTo(-14, 10).LineTo(-20, 10)
        .LineTo(-24, 12).LineTo(-30, 12).LineTo(-30, 15);

    /// <summary>A bore: entry chamfer, D20, concave fillet R2 down to D16.</summary>
    private static TurnProfile Bore() => TurnProfile.Start(0, 11).LineTo(-1, 10).LineTo(-12, 10).ArcTo(-14, 8, -12, 8, true).LineTo(-25, 8);

    private static Turning Make(string name, Action<Turning>? set = null)
    {
        Turning t = name switch
        {
            "shaft" => new Turning(Shaft()) { StockDiameter = 30 },
            "ball" => new Turning(Ball()) { StockDiameter = 25 },
            "dip" => new Turning(Dip()) { StockDiameter = 30, TrailingEdgeAngle = 30 },
            _ => new Turning(Bore()) { Kind = TurnKind.Internal, StockDiameter = 12, SafePosition = 5 },
        };
        t.NoseRadius = 0.8; t.DepthOfCut = 1.5; t.Allowance = 0.2; t.SpindleSpeed = 1000;
        set?.Invoke(t);
        t.Run();
        return t;
    }

    // ---- the profile in (z, y): y = radius outside, −radius inside ----------------------

    private sealed record El(double Az, double Ay, double Bz, double By, double Cz, double Cy, double R, bool Arc, bool Ccw);

    private static List<El> Elements(TurnProfile p, double s)
    {
        var res = new List<El>();
        double z = p.StartZ, y = s * p.StartRadius;
        foreach (TurnSegment g in p.Segments)
        {
            double by = s * g.Radius;
            if (g.IsArc)
            {
                double cy = s * g.CentreRadius!.Value;
                res.Add(new El(z, y, g.Z, by, g.CentreZ!.Value, cy, Math.Sqrt((z - g.CentreZ.Value) * (z - g.CentreZ.Value) + (y - cy) * (y - cy)), true, s > 0 ? g.Ccw : !g.Ccw));
            }
            else res.Add(new El(z, y, g.Z, by, 0, 0, 0, false, false));
            (z, y) = (g.Z, by);
        }
        return res;
    }

    private static double Dist(List<El> els, double z, double y)
    {
        double best = double.MaxValue;
        foreach (El e in els)
        {
            if (!e.Arc)
            {
                double dz = e.Bz - e.Az, dy = e.By - e.Ay, l2 = dz * dz + dy * dy;
                double t = l2 < 1e-18 ? 0 : Math.Clamp(((z - e.Az) * dz + (y - e.Ay) * dy) / l2, 0, 1);
                double qz = e.Az + t * dz - z, qy = e.Ay + t * dy - y;
                best = Math.Min(best, Math.Sqrt(qz * qz + qy * qy));
            }
            else
            {
                // on the arc if the direction from the centre is within its sweep
                double a = Math.Atan2(y - e.Cy, z - e.Cz), a0 = Math.Atan2(e.Ay - e.Cy, e.Az - e.Cz), a1 = Math.Atan2(e.By - e.Cy, e.Bz - e.Cz);
                double sw = Norm(e.Ccw ? a1 - a0 : a0 - a1), at = Norm(e.Ccw ? a - a0 : a0 - a);
                double d = at <= sw + 1e-12
                    ? Math.Abs(Math.Sqrt((z - e.Cz) * (z - e.Cz) + (y - e.Cy) * (y - e.Cy)) - e.R)
                    : Math.Min(Math.Sqrt((z - e.Az) * (z - e.Az) + (y - e.Ay) * (y - e.Ay)), Math.Sqrt((z - e.Bz) * (z - e.Bz) + (y - e.By) * (y - e.By)));
                best = Math.Min(best, d);
            }
        }
        return best;
    }

    private static double Norm(double a) => ((a % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);

    /// <summary>The profile's height at z (the highest element there); NaN outside it.</summary>
    private static double ProfileY(List<El> els, double z)
    {
        double best = double.NaN;
        foreach (El e in els)
        {
            double lo = Math.Min(e.Az, e.Bz), hi = Math.Max(e.Az, e.Bz);
            if (z < lo - 1e-12 || z > hi + 1e-12) continue;
            double y;
            if (!e.Arc) y = hi - lo < 1e-12 ? Math.Max(e.Ay, e.By) : e.Ay + (e.By - e.Ay) * (z - e.Az) / (e.Bz - e.Az);
            else
            {
                double h = Math.Sqrt(Math.Max(0, e.R * e.R - (z - e.Cz) * (z - e.Cz)));
                y = e.Ccw ? e.Cy + h : e.Cy - h;
            }
            best = double.IsNaN(best) ? y : Math.Max(best, y);
        }
        return best;
    }

    /// <summary>Concave corners (toward the stock), where the nose cannot reach.</summary>
    private static List<(double z, double y)> ConcaveVertices(List<El> els)
    {
        (double z, double y) TanIn(El e) => e.Arc ? Tan(e, e.Bz, e.By) : (e.Bz - e.Az, e.By - e.Ay);
        (double z, double y) TanOut(El e) => e.Arc ? Tan(e, e.Az, e.Ay) : (e.Bz - e.Az, e.By - e.Ay);
        (double z, double y) Tan(El e, double pz, double py) => e.Ccw ? (-(py - e.Cy), pz - e.Cz) : (py - e.Cy, -(pz - e.Cz));
        var res = new List<(double z, double y)>();
        for (int i = 0; i + 1 < els.Count; i++)
        {
            var a = TanIn(els[i]);
            var b = TanOut(els[i + 1]);
            double la = Math.Sqrt(a.z * a.z + a.y * a.y), lb = Math.Sqrt(b.z * b.z + b.y * b.y);
            if ((a.z * b.y - a.y * b.z) / (la * lb) < -1e-6) res.Add((els[i].Bz, els[i].By));
        }
        res.Add((els[^1].Bz, els[^1].By));     // the end wall
        return res;
    }

    // ---- the machine -----------------------------------------------------------------

    private sealed record Sample(double Z, double Y, bool Rapid, double? F);

    /// <summary>Runs the program; returns nose centre samples in (z, y), every <paramref name="step"/>.</summary>
    private static List<Sample> Run(Turning t, Toolpath tp, double step)
    {
        double s = t.Kind == TurnKind.External ? 1 : -1, R = t.ProgramNoseCentre ? 0 : t.NoseRadius;
        (double z, double y) Centre(double x, double zz) => (zz + R, s * (x / 2) + R);   // tip → nose centre
        var res = new List<Sample>();
        double X = double.NaN, Z = double.NaN;
        double? f = null;
        foreach (ToolpathCommand c in tp.Commands)
        {
            string n = c.NormalizedName;
            if (!c.IsMove) continue;
            if (c.F is double ff) f = ff;
            double x1 = c.X ?? X, z1 = c.Z ?? Z;
            if (double.IsNaN(X) || double.IsNaN(Z)) { (X, Z) = (x1, z1); continue; }
            var (pz, py) = Centre(X, Z);
            var (qz, qy) = Centre(x1, z1);
            if (n is "G0" or "G1")
            {
                int k = Math.Max(1, (int)Math.Ceiling(Math.Sqrt((qz - pz) * (qz - pz) + (qy - py) * (qy - py)) / (n == "G0" ? 5 * step : step)));
                for (int i = 0; i <= k; i++)
                    res.Add(new Sample(pz + (qz - pz) * i / k, py + (qy - py) * i / k, n == "G0", n == "G1" ? f : null));
            }
            else
            {
                // G2/G3 with R in the drawing plane (Z right, radius up): the shorter arc
                double r = c.R!.Value;
                double az = Z, ar = X / 2, bz = z1, br = x1 / 2;
                double mz = (az + bz) / 2, mr = (ar + br) / 2, dz = bz - az, dr = br - ar, d = Math.Sqrt(dz * dz + dr * dr);
                double h = Math.Sqrt(Math.Max(0, r * r - d * d / 4));
                bool ccw = n == "G3";
                // the centre of a counter-clockwise short arc is to the left of the chord
                double side = ccw ? 1 : -1;
                double ocz = mz + side * (-dr / d) * h, ocr = mr + side * (dz / d) * h;
                double a0 = Math.Atan2(ar - ocr, az - ocz), a1 = Math.Atan2(br - ocr, bz - ocz);
                double sw = ccw ? Norm(a1 - a0) : -Norm(a0 - a1);
                Assert.True(Math.Abs(sw) <= Math.PI + 1e-6, $"arc longer than half a turn: {c}");
                int k = Math.Max(2, (int)Math.Ceiling(Math.Abs(sw) * r / step));
                for (int i = 0; i <= k; i++)
                {
                    double a = a0 + sw * i / k;
                    var (cz, cy) = Centre(2 * (ocr + r * Math.Sin(a)), ocz + r * Math.Cos(a));
                    res.Add(new Sample(cz, cy, false, f));
                }
            }
            (X, Z) = (x1, z1);
        }
        return res;
    }

    private sealed class Grid(double cell)
    {
        private readonly Dictionary<(int, int), List<(double z, double y)>> _cells = new();
        // the lowest nose centre in each 0.01 bin of z, for the insert above the nose
        private readonly Dictionary<int, double> _low = new();
        private const double Bin = 0.01;
        private (int, int) Key(double z, double y) => ((int)Math.Floor(z / cell), (int)Math.Floor(y / cell));
        public void Add(double z, double y)
        {
            var k = Key(z, y);
            if (!_cells.TryGetValue(k, out var l)) _cells[k] = l = new();
            l.Add((z, y));
            int b = (int)Math.Floor(z / Bin);
            if (!_low.TryGetValue(b, out double m) || y < m) _low[b] = y;
        }
        public bool Within(double z, double y, double r)
        {
            var (kz, ky) = Key(z, y);
            for (int i = -1; i <= 1; i++)
                for (int j = -1; j <= 1; j++)
                    if (_cells.TryGetValue((kz + i, ky + j), out var l))
                        foreach (var p in l)
                            if ((p.z - z) * (p.z - z) + (p.y - y) * (p.y - y) <= r * r) return true;
            return false;
        }

        /// <summary>Cut by the tool: within the nose of a sample, or in the insert above it
        /// (as wide as the nose: the leading edge cuts the full depth of a pass).</summary>
        public bool UnderTool(double z, double y, double r)
        {
            if (Within(z, y, r)) return true;
            // bins wholly within r of z (a bin's samples may be anywhere in it)
            int b0 = (int)Math.Ceiling((z - r) / Bin), b1 = (int)Math.Floor((z + r) / Bin) - 1;
            for (int b = b0; b <= b1; b++)
                if (_low.TryGetValue(b, out double m) && m <= y) return true;
            return false;
        }
    }

    [Theory]
    [InlineData("shaft", true, true, false)]
    [InlineData("shaft", false, true, true)]
    [InlineData("shaft", true, false, false)]
    [InlineData("ball", true, true, false)]
    [InlineData("dip", true, true, false)]
    [InlineData("bore", true, true, false)]
    [InlineData("bore", true, true, true)]
    public void Turns_ThePart_NoGouge_NothingLeft(string name, bool rough, bool finish, bool centre)
    {
        Turning t = Make(name, x => { x.Rough = rough; x.Finish = finish; x.ProgramNoseCentre = centre; });
        Toolpath tp = t.GetPath();
        double s = t.Kind == TurnKind.External ? 1 : -1, R = 0.8, allow = rough && finish ? 0.2 : 0;
        List<El> els = Elements(t.Profile, s);
        double first = els[0].Az, last = els[^1].Bz, stockY = s * t.StockDiameter / 2;
        List<Sample> samples = Run(t, tp, 0.01);
        bool InMaterial(double z, double y) =>
            z <= first && z >= last && y < stockY && !(y <= ProfileY(els, z));
        var concave = ConcaveVertices(els);
        bool NearConcave(double z, double y) => concave.Any(v => Math.Sqrt((v.z - z) * (v.z - z) + (v.y - v.y + v.y - y) * (v.y - y)) < R + 0.05);

        var cut = new Grid(1.0);
        double worstGouge = double.MaxValue;
        int rapidHits = 0;
        foreach (Sample p in samples)
        {
            double d = Dist(els, p.Z, p.Y);
            worstGouge = Math.Min(worstGouge, d);
            Assert.True(d >= R - 1e-6, $"gouge: nose centre {d:0.######} from the profile at Z{p.Z:0.###} Y{p.Y:0.###}");
            double py = ProfileY(els, p.Z);
            Assert.False(p.Z < first && p.Z > last && p.Y < py, $"nose centre inside the part at Z{p.Z:0.###}");
            if (p.F == t.RoughFeedPerRev && rough && finish)
                Assert.True(d >= R + allow - 1e-6, $"roughing into the allowance: {d:0.######} at Z{p.Z:0.###}");
            if (p.Rapid)
            {
                // a rapid never touches stock that is still there: the nose, and the insert above it
                var probe = new List<(double z, double y)>();
                for (int k = 0; k < 16; k++) probe.Add((p.Z + 0.999 * R * Math.Cos(k * Math.PI / 8), p.Y + 0.999 * R * Math.Sin(k * Math.PI / 8)));
                foreach (double h in new[] { 0, 0.1, 0.3, 0.7, 1.5, 3, 6, 12 })
                    foreach (double side in new[] { -0.97, 0, 0.97 }) probe.Add((p.Z + side * R, p.Y + h));
                foreach (var (qz, qy) in probe)
                {
                    if (InMaterial(qz, qy) && !cut.UnderTool(qz, qy, R + 1e-6))
                    {
                        if (rapidHits++ < 5) output.WriteLine($"rapid hits stock at Z{qz:0.###} Y{qy:0.###} (nose Z{p.Z:0.###} Y{p.Y:0.###})");
                    }
                }
            }
            else cut.Add(p.Z, p.Y);
        }
        Assert.Equal(0, rapidHits);

        // all the stock is gone, apart from the allowance (roughing only) and the corners the nose cannot reach
        // (finishing alone expects roughed stock: not checked)
        int left = 0;
        double leaveDepth = 0;   // rough only: no allowance (nothing to finish)
        for (double z = last + 0.02; rough && z < first; z += 0.1)
            for (double y = ProfileY(els, z) + 0.02; y < stockY; y += 0.1)
            {
                if (double.IsNaN(y) || !InMaterial(z, y) || NearConcave(z, y) || Dist(els, z, y) < 0.015 + leaveDepth) continue;
                if (!cut.UnderTool(z, y, R + 1e-6) && left++ < 5) output.WriteLine($"left at Z{z:0.###} Y{y:0.###}, {Dist(els, z, y):0.###} from the profile");
            }
        Assert.Equal(0, left);

        // the finished surface: every point of the profile the nose can reach is touched
        if (finish || rough)
        {
            var finCut = new Grid(1.0);
            double ff = finish ? t.FinishFeedPerRev : t.RoughFeedPerRev;
            foreach (Sample p in samples.Where(p => p.F == ff)) finCut.Add(p.Z, p.Y);
            double target = finish ? R : R + 0;   // rough only: the contour pass is the finish
            int missed = 0;
            foreach (El e in els)
            {
                int n = 200;
                for (int i = 0; i <= n; i++)
                {
                    double z, y;
                    if (!e.Arc) { z = e.Az + (e.Bz - e.Az) * i / n; y = e.Ay + (e.By - e.Ay) * i / n; }
                    else
                    {
                        double a0 = Math.Atan2(e.Ay - e.Cy, e.Az - e.Cz), a1 = Math.Atan2(e.By - e.Cy, e.Bz - e.Cz);
                        double sw = e.Ccw ? Norm(a1 - a0) : -Norm(a0 - a1), a = a0 + sw * i / n;
                        z = e.Cz + e.R * Math.Cos(a); y = e.Cy + e.R * Math.Sin(a);
                    }
                    if (y >= stockY - 1e-9 || NearConcave(z, y)) continue;
                    if (!finCut.Within(z, y, target + 0.002)) missed++;
                }
            }
            Assert.Equal(0, missed);
        }
        output.WriteLine($"{name} {(rough ? "R" : "")}{(finish ? "F" : "")}{(centre ? " centre" : "")}: rough D {string.Join("/", t.RoughDiameters.Select(d => d.ToString("0.##")))}, " +
                         $"{tp.Count} lines, {t.CuttingTime * 60:0.#} s, closest nose centre {worstGouge:0.####}");
    }

    [Fact]
    public void Arcs_AreArcs()
    {
        // shaft: the R2 fillet (concave) is an R1.2 arc of the nose centre when finishing
        string g = Make("shaft").GetPath().ToGCode();
        Assert.Contains(g.Split(Environment.NewLine), l => l.StartsWith("G2 ") && l.Contains(" R1.2 "));
        // ball: the R6 ball (convex) is R6.8 counter-clockwise; the nose disks of convex corners R0.8
        string b = Make("ball").GetPath().ToGCode();
        Assert.Contains(b.Split(Environment.NewLine), l => l.StartsWith("G3 ") && l.Contains(" R6.8 "));
        Assert.Contains(b.Split(Environment.NewLine), l => l.StartsWith("G3 ") && l.Contains(" R0.8 "));
        // bore: mirrored, the concave fillet is G3 inside
        string i = Make("bore").GetPath().ToGCode();
        Assert.Contains(i.Split(Environment.NewLine), l => l.StartsWith("G3 ") && l.Contains(" R1.2 "));
        foreach (string text in new[] { g, b, i }) Assert.Equal(text, Toolpath.ParseGCode(text).ToGCode());
        output.WriteLine(b);
    }

    [Fact]
    public void Levels_And_Diameters()
    {
        Turning t = Make("shaft");
        t.GetPath();
        // passes 1.5 deep from D30 down to D18, the last one only through the chamfer (D18 + 2 × 0.2 allowance is finished by the contour pass)
        Assert.Equal([27.0, 24, 21, 18], t.RoughDiameters.Select(d => Math.Round(d, 9)));
        // ball to the centre: D1 would only take a sliver inside the allowance at the tip, left to the contour pass
        Assert.Equal([22.0, 19, 16, 13, 10, 7, 4], Make("ball").Let(b => { b.GetPath(); return b.RoughDiameters.Select(d => Math.Round(d, 9)); }));
        // the finish pass (imaginary tip): faces Z0 to the centre, turns D18 and D26 exactly, the shoulder at Z−32
        string g = t.GetPath().ToGCode();
        string fin = g[g.IndexOf("(finishing)", StringComparison.Ordinal)..];
        Assert.Contains("G1 Z0 F0.1", fin);
        Assert.Contains("G1 X14.4 F0.1", fin);                 // the face up to the chamfer's corner
        Assert.Contains("G3 X18 Z-1.8 R0.8 F0.1", fin);        // round the corner onto D18
        Assert.Contains("G1 Z-15.8 F0.1", fin);                // along D18 to the fillet
        Assert.Contains("G2 X20.4 Z-17 R1.2 F0.1", fin);       // the R2 fillet
        Assert.Contains("G3 X26 Z-25.8 R0.8 F0.1", fin);
        Assert.Contains("G1 Z-32 F0.1", fin);                  // along D26 to the shoulder
        // internal: the bore is turned to D20 and D16 (tip X at the diameter)
        Toolpath ip = Make("bore").GetPath();
        string ig = ip.ToGCode();
        string ifin = ig[ig.IndexOf("(finishing)", StringComparison.Ordinal)..];
        Toolpath ifp = Toolpath.ParseGCode(ifin);
        Assert.Contains(ifp.Commands, c => c.NormalizedName == "G1" && c.X is null && ifp.Commands.TakeWhile(d => d != c).LastOrDefault(d => d.X is not null)?.X is double x && Math.Abs(x - 20) < 1e-9);
        Assert.Contains(ifp.Commands, c => c.X is double x && Math.Abs(x - 16) < 1e-9);
        output.WriteLine(ifin);
    }

    [Fact]
    public void FromCurves()
    {
        // the shaft drawn as sketch curves (X = Z, Y = radius), in a muddled order and direction
        var curves = new SBezierList();
        curves.L.Add(SBezier.From(new Vector(-25, 13, 0), new Vector(-32, 13, 0)));
        curves.L.Add(SBezier.From(new Vector(0, 8, 0), new Vector(0, 0, 0)));
        curves.L.Add(SBezier.From(new Vector(-1, 9, 0), new Vector(0, 8, 0)));
        curves.L.AddRange(SBezier.CircleArcs(new Vector(-15, 11, 0), new Vector(0, 0, -1), new Vector(-15, 9, 0), Math.PI / 2));
        curves.L.Add(SBezier.From(new Vector(-1, 9, 0), new Vector(-15, 9, 0)));
        curves.L.Add(SBezier.From(new Vector(-17, 11, 0), new Vector(-25, 13, 0)));
        curves.L.Add(SBezier.From(new Vector(-32, 13, 0), new Vector(-32, 15, 0)));
        TurnProfile p = TurnProfile.FromCurves(curves);
        Assert.Equal((0.0, 0.0), (p.StartZ, p.StartRadius));
        TurnSegment arc = Assert.Single(p.Segments, x => x.IsArc);
        Assert.Equal((-17, 11, -15, 11, false), (Math.Round(arc.Z, 9), Math.Round(arc.Radius, 9), Math.Round(arc.CentreZ!.Value, 9), Math.Round(arc.CentreRadius!.Value, 9), arc.Ccw));
        var t = new Turning(p) { StockDiameter = 30, NoseRadius = 0.8, SpindleSpeed = 1000 };
        t.Run();
        var u = new Turning(Shaft()) { StockDiameter = 30, NoseRadius = 0.8, SpindleSpeed = 1000 };
        u.Run();
        Assert.Equal(u.GetPath().ToGCode(), t.GetPath().ToGCode());
    }

    [Fact]
    public void Invalid_Profiles_And_Settings()
    {
        // dips need the trailing edge angle
        Assert.Throws<InvalidOperationException>(() => Make("dip", t => t.TrailingEdgeAngle = 0));
        Assert.Throws<InvalidOperationException>(() => Make("dip", t => t.TrailingEdgeAngle = 20));
        // back toward the free end; outside the bar; a face falling toward the chuck
        Assert.Throws<InvalidOperationException>(() => new Turning(TurnProfile.Start(0, 5).LineTo(-5, 5).LineTo(-3, 8)) { StockDiameter = 20, SpindleSpeed = 500 }.Run());
        Assert.Throws<InvalidOperationException>(() => new Turning(TurnProfile.Start(0, 5).LineTo(-5, 12)) { StockDiameter = 20, SpindleSpeed = 500 }.Run());
        Assert.Throws<InvalidOperationException>(() => new Turning(TurnProfile.Start(0, 8).LineTo(-5, 8).LineTo(-5, 5).LineTo(-9, 5)) { StockDiameter = 20, SpindleSpeed = 500, TrailingEdgeAngle = 60 }.Run());
        // an arc that turns back (the wrong way round)
        Assert.Throws<InvalidOperationException>(() => new Turning(TurnProfile.Start(0, 0).ArcTo(-6, 6, -6, 0, false)) { StockDiameter = 20, SpindleSpeed = 500 }.Run());
        Assert.Throws<InvalidOperationException>(() => Make("bore", t => t.SafePosition = null));
        Assert.Throws<InvalidOperationException>(() => Make("shaft", t => { t.Rough = false; t.Finish = false; }));
        Assert.Throws<InvalidOperationException>(() => Make("shaft", t => t.RetractDistance = 2));
        Assert.Throws<InvalidOperationException>(() => new Turning(Shaft()).GetPath());
    }
}
