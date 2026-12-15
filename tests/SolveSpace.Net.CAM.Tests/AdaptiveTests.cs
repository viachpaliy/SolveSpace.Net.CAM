using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using static SolveSpace.CAM.Tests.PocketTests;

namespace SolveSpace.CAM.Tests;

public class AdaptiveTests(ITestOutputHelper output)
{
    /// <summary>A cutting move at depth: a G1 (Horizontal) or a piece of a G2/G3 arc.</summary>
    internal sealed record Move(Vector A, Vector B, bool Horizontal, int Pass);

    /// <summary>The moves of a toolpath below <paramref name="top"/>, arcs split into short chords.</summary>
    internal static List<Move> CuttingMoves(Toolpath tp, double top)
    {
        var moves = new List<Move>();
        Vector cur = Vector.Zero;
        int pass = 0;
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (!c.IsMove) continue;
            var next = new Vector(c.X ?? cur.X, c.Y ?? cur.Y, c.Z ?? cur.Z);
            string name = c.NormalizedName;
            if (name == "G0") pass++;
            if (name is "G2" or "G3")
            {
                var centre = new Vector(cur.X + c.I!.Value, cur.Y + c.J!.Value, 0);
                double rad = VectorOps.XyDistance(cur, centre);
                double a0 = Math.Atan2(cur.Y - centre.Y, cur.X - centre.X);
                double a1 = Math.Atan2(next.Y - centre.Y, next.X - centre.X);
                double sweep = name == "G3" ? a1 - a0 : a0 - a1;
                while (sweep <= 1e-12) sweep += 2 * Math.PI;
                int n = Math.Max(4, (int)Math.Ceiling(sweep * rad / 0.05));
                Vector prev = cur;
                for (int k = 1; k <= n; k++)
                {
                    double a = a0 + (name == "G3" ? 1 : -1) * sweep * k / n;
                    var p = new Vector(centre.X + rad * Math.Cos(a), centre.Y + rad * Math.Sin(a),
                                       cur.Z + (next.Z - cur.Z) * k / n);
                    if (Math.Min(prev.Z, p.Z) < top) moves.Add(new Move(prev, p, false, pass));
                    prev = p;
                }
            }
            else if (name == "G1" && Math.Min(cur.Z, next.Z) < top)
            {
                moves.Add(new Move(cur, next, Math.Abs(next.Z - cur.Z) < 1e-12 && (next - cur).XyNorm() > 0, pass));
            }
            cur = next;
        }
        return moves;
    }

    /// <summary>Independent material model: cells of <paramref name="h"/> inside the region,
    /// removed by a tool of radius <paramref name="r"/> swept along the moves.</summary>
    internal sealed class Stock
    {
        private readonly double _h, _x0, _y0;
        private readonly int _nx, _ny;
        private readonly bool[] _mat;

        public Stock(SPolygon region, double h)
        {
            _h = h;
            BBox bb = BBox.FromPoints(region.L.SelectMany(c => c.Points));
            _x0 = bb.MinP.X; _y0 = bb.MinP.Y;
            _nx = (int)Math.Ceiling((bb.MaxP.X - _x0) / h);
            _ny = (int)Math.Ceiling((bb.MaxP.Y - _y0) / h);
            _mat = new bool[_nx * _ny];
            var edges = region.L.SelectMany(c =>
            {
                var p = c.Points.ToList();
                return Enumerable.Range(0, p.Count).Select(k => (p[k], p[(k + 1) % p.Count]));
            }).ToList();
            for (int j = 0; j < _ny; j++)
            {
                double y = _y0 + (j + 0.5) * h;
                for (int i = 0; i < _nx; i++)
                {
                    double x = _x0 + (i + 0.5) * h;
                    bool inside = false;
                    foreach (var (a, b) in edges)
                        if ((a.Y <= y) != (b.Y <= y) && a.X + (y - a.Y) / (b.Y - a.Y) * (b.X - a.X) < x) inside = !inside;
                    _mat[j * _nx + i] = inside;
                }
            }
        }

        /// <summary>Removes the material within <paramref name="r"/> of the segment; returns its area.</summary>
        public double Remove(Vector a, Vector b, double r)
        {
            int i0 = Math.Max(0, (int)((Math.Min(a.X, b.X) - r - _x0) / _h) - 1);
            int i1 = Math.Min(_nx - 1, (int)((Math.Max(a.X, b.X) + r - _x0) / _h) + 1);
            int j0 = Math.Max(0, (int)((Math.Min(a.Y, b.Y) - r - _y0) / _h) - 1);
            int j1 = Math.Min(_ny - 1, (int)((Math.Max(a.Y, b.Y) + r - _y0) / _h) + 1);
            int n = 0;
            for (int j = j0; j <= j1; j++)
                for (int i = i0; i <= i1; i++)
                {
                    int k = j * _nx + i;
                    if (!_mat[k]) continue;
                    var q = new Point2d(_x0 + (i + 0.5) * _h, _y0 + (j + 0.5) * _h);
                    if (q.DistanceToLine(a.ProjectXy(), (b - a).ProjectXy(), true) > r) continue;
                    _mat[k] = false;
                    n++;
                }
            return n * _h * _h;
        }
    }

    private static AdaptiveClearing Make(SPolygon region, double d = 6, double stepover = 1.2, bool climb = true)
    {
        var ac = new AdaptiveClearing(region) { Stepover = stepover, Climb = climb, Feed = 1000, PlungeFeed = 300 };
        ac.SetCutter(new CylCutter(d, 20));
        ac.Top = 0;
        ac.SetLevels([-1.0]);
        return ac;
    }

    public static IEnumerable<object[]> Shapes() => ShapeList().Select(s => new object[] { s.Item1, s.Item2 });

    [Theory]
    [MemberData(nameof(Shapes))]
    public void NoGouge_Cleared_AndEngagementBounded(string name, SPolygon region)
    {
        const double r = 3, stepover = 1.2;
        AdaptiveClearing ac = Make(region, 2 * r, stepover);
        ac.Run();
        Toolpath tp = ac.GetPath();
        List<Move> moves = CuttingMoves(tp, 0);
        Assert.NotEmpty(moves);

        // never closer to a wall than the radius
        foreach (Move m in moves)
        {
            int n = Math.Max(1, (int)Math.Ceiling((m.B - m.A).XyNorm() / 0.05));
            for (int k = 0; k <= n; k++)
            {
                Vector p = m.A + (m.B - m.A) * ((double)k / n);
                double d = SignedDist(region, p.X, p.Y);
                Assert.True(d >= r - 1e-6, $"{name}: tool centre {p} is {d} from the walls (move {m.A} -> {m.B}, pass {m.Pass}, horizontal {m.Horizontal})");
            }
        }

        // width of cut of every horizontal move, from an independent material model
        var stock = new Stock(region, 0.05);
        double len = 0, over15 = 0, over2 = 0, slot = 0, maxW = 0, removed = 0;
        foreach (Move m in moves)
        {
            double area = stock.Remove(m.A, m.B, r);
            removed += area;
            if (!m.Horizontal) continue;
            double l = (m.B - m.A).XyNorm();
            double w = area / l;
            len += l;
            if (l < 0.2) continue;  // too short to measure a width
            // channels too narrow for one stepover beside the tool must be slotted: walls
            // within radius + stepover on both sides of the move
            Vector mid = (m.A + m.B) * 0.5, nrm = (m.B - m.A).XyPerp().XyNormalized() * (r + stepover);
            if (SignedDist(region, mid.X + nrm.X, mid.Y + nrm.Y) < 0 && SignedDist(region, mid.X - nrm.X, mid.Y - nrm.Y) < 0)
                continue;
            maxW = Math.Max(maxW, w);
            if (w > 1.5 * stepover) over15 += l;
            if (w > 2.0 * stepover) over2 += l;
            if (w > 1.6 * r) slot += l;
        }
        output.WriteLine($"{name}: {moves.Count} moves, path {len:F0}, width >1.5x stepover {100 * over15 / len:F1} %, " +
                         $">2x {100 * over2 / len:F1} %, near-slot {slot:F1} (max {maxW:F2}), " +
                         $"passes {ac.GetPasses().Count} (plunge {ac.GetPasses().Count(p => p.Link == AdaptiveLink.Plunge)}), left {ac.RemainingArea:F2}");
        // constant engagement: almost all of the path cuts at most 1.5x the stepover
        Assert.True(over15 / len < 0.03, $"{name}: {100 * over15 / len:F1} % of the path above 1.5x stepover");
        Assert.True(over2 / len < 0.01, $"{name}: {100 * over2 / len:F1} % of the path above 2x stepover");

        // every point the tool centre can reach is cleared
        var segs = moves.Select(m => (a: m.A.ProjectXy(), d: (m.B - m.A).ProjectXy())).ToList();
        BBox bb = BBox.FromPoints(region.L.SelectMany(c => c.Points));
        for (double x = bb.MinP.X; x <= bb.MaxP.X; x += 0.5)
            for (double y = bb.MinP.Y; y <= bb.MaxP.Y; y += 0.5)
            {
                if (SignedDist(region, x, y) < r + 0.01) continue;
                var q = new Point2d(x, y);
                Assert.True(segs.Any(s => q.DistanceToLine(s.a, s.d, true) <= r + 1e-6), $"{name}: ({x}, {y}) is not cleared");
            }
    }

    [Fact]
    public void Helix_RampsFromTop_InsideTheArea_InTheMillingDirection()
    {
        var region = Region(Rect(0, 0, 40, 30));
        foreach (bool climb in new[] { true, false })
        {
            AdaptiveClearing ac = Make(region, climb: climb);
            ac.HelixRampAngle = 2;
            ac.Run();
            AdaptivePass first = ac.GetPasses()[0];
            Assert.Equal(AdaptiveLink.Helix, first.Link);
            Assert.Equal(1.5, first.HelixRadius, 9);  // half the cutter radius
            // the widest point of the rectangle
            Assert.Equal(15.0, SignedDist(region, first.HelixCentre.X, first.HelixCentre.Y), 0);

            Toolpath tp = ac.GetPath();
            var arcs = tp.Commands.Where(c => c.NormalizedName is "G2" or "G3").ToList();
            Assert.All(arcs, a => Assert.Equal(climb ? "G3" : "G2", a.NormalizedName));
            // the ramp starts at the top, goes down steadily, and ends with a full turn at depth
            var zs = arcs.Select(a => a.Z!.Value).ToList();
            Assert.True(zs.Zip(zs.Skip(1)).All(p => p.Second <= p.First + 1e-12));
            Assert.Equal(-1.0, zs[^1], 9);
            Assert.True(zs.Count(z => Math.Abs(z + 1) < 1e-9) >= 2);
            double pitch = 2 * Math.PI * 1.5 * Math.Tan(2 * Math.PI / 180);
            // never steeper than the ramp angle: at most half a pitch per half turn
            Assert.True(0 - zs[0] <= pitch / 2 + 1e-9);
            Assert.True(zs.Zip(zs.Skip(1)).All(p => p.First - p.Second <= pitch / 2 + 1e-9));
            Assert.Equal(0.0, tp.Commands.First(c => c.NormalizedName == "G1").Z!.Value, 9);
        }
    }

    [Fact]
    public void SeparateAreas_GetOneEntryEach_OnEveryLevel()
    {
        var region = Region(Rect(0, 0, 20, 20), Rect(30, 0, 50, 20));
        var ac = new AdaptiveClearing(region) { Stepover = 1, SafeHeight = 5 };
        ac.SetCutter(new CylCutter(6, 20));
        ac.SetDepths(top: 0, bottom: -4, stepdown: 2);
        ac.Run();
        Assert.Equal(2, ac.GetPasses().Count(p => p.Link == AdaptiveLink.Helix));
        Toolpath tp = ac.GetPath();
        var zs = tp.Commands.Where(c => c.NormalizedName == "G1").Select(c => c.Z!.Value).Distinct().ToList();
        Assert.Contains(-2.0, zs);
        Assert.Contains(-4.0, zs);
        // the second layer ramps down from the first
        var arcs = tp.Commands.Where(c => c.NormalizedName == "G3").ToList();
        Assert.True(arcs.Min(a => a.Z!.Value) == -4.0 && arcs.Max(a => a.Z!.Value) < 0);
        Assert.True(ac.RemainingArea < 1.0);
    }

    [Fact]
    public void Island_IsKeptAndAllowanceLeft()
    {
        var region = Region(Rect(0, 0, 50, 40), Rect(20, 15, 30, 25));
        AdaptiveClearing ac = Make(region, 6, 1.0);
        ac.Allowance = 0.5;
        ac.Run();
        foreach (Move m in CuttingMoves(ac.GetPath(), 0))
            Assert.True(SignedDist(region, m.B.X, m.B.Y) >= 3.5 - 1e-6);
        // the finishing ring follows the island at radius + allowance
        AdaptivePass islandRing = ac.GetPasses().Where(p => p.Closed)
            .Single(p => p.Points.All(q => q.X > 15 && q.X < 35 && q.Y > 10 && q.Y < 30));
        Assert.All(islandRing.Points, q => Assert.InRange(SignedDist(region, q.X, q.Y), 3.5 - 1e-6, 3.5 + 1.2e-3));
        Assert.False(ToolpathBuilder.IsCounterClockwise(islandRing.Points.ToList()));  // climb round an island
    }

    [Fact]
    public void Progress_And_Cancel()
    {
        var region = Region(Rect(0, 0, 40, 30));
        AdaptiveClearing ac = Make(region);
        int last = -1, total = 0;
        ac.SetProgressCallback((done, all) => { Assert.True(done >= last); last = done; total = all; return true; });
        ac.Run();
        Assert.True(total > 0 && last > 0.98 * total);

        ac.SetProgressCallback((done, all) => done < all / 4);
        Assert.Throws<OperationCanceledException>(ac.Run);
    }

    [Fact]
    public void ToolTooBig_And_InvalidSettings()
    {
        AdaptiveClearing small = Make(Region(Rect(0, 0, 4, 30)));
        small.Run();
        Assert.Empty(small.GetPasses());
        Assert.Equal(0, small.GetPath().Count);

        var ac = new AdaptiveClearing(Region(Rect(0, 0, 10, 10)));
        Assert.Throws<InvalidOperationException>(ac.Run);
        ac.SetCutter(new CylCutter(4, 10));
        Assert.Throws<InvalidOperationException>(ac.Run);
        ac.SetLevels([0.0]);
        ac.Stepover = 5;
        Assert.Throws<ArgumentOutOfRangeException>(ac.Run);
        ac.Stepover = 1;
        ac.Resolution = 1;
        Assert.Throws<ArgumentOutOfRangeException>(ac.Run);
    }
}
