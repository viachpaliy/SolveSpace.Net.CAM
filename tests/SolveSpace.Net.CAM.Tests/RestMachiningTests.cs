using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using Seg = SolveSpace.CAM.Tests.EngravingTests.Seg;

namespace SolveSpace.CAM.Tests;

public class RestMachiningTests(ITestOutputHelper output)
{
    /// <summary>The floor of a pocket on a grid, with brute-force distances to the walls.</summary>
    private sealed class Floor
    {
        public readonly double X0, Y0, G;
        public readonly int Nx, Ny;
        public readonly double[] D;   // signed distance (inside > 0)

        public Floor(SPolygon region, double g)
        {
            G = g;
            var pts = region.L.SelectMany(c => c.Points).ToList();
            X0 = pts.Min(p => p.X) - 1; Y0 = pts.Min(p => p.Y) - 1;
            Nx = (int)((pts.Max(p => p.X) + 1 - X0) / g) + 1;
            Ny = (int)((pts.Max(p => p.Y) + 1 - Y0) / g) + 1;
            D = new double[Nx * Ny];
            Parallel.For(0, Ny, j =>
            {
                for (int i = 0; i < Nx; i++) D[j * Nx + i] = PocketTests.SignedDist(region, X0 + i * g, Y0 + j * g);
            });
        }

        public Point2d P(int k) => new(X0 + (k % Nx) * G, Y0 + (k / Nx) * G);

        /// <summary>Marks the cells within <paramref name="radius"/> of a point.</summary>
        public void Disc(bool[] mark, Point2d c, double radius)
        {
            int i0 = (int)Math.Floor((c.X - radius - X0) / G), i1 = (int)Math.Ceiling((c.X + radius - X0) / G);
            int j0 = (int)Math.Floor((c.Y - radius - Y0) / G), j1 = (int)Math.Ceiling((c.Y + radius - Y0) / G);
            double r2 = radius * radius;
            for (int j = Math.Max(0, j0); j <= Math.Min(Ny - 1, j1); j++)
                for (int i = Math.Max(0, i0); i <= Math.Min(Nx - 1, i1); i++)
                {
                    double dx = X0 + i * G - c.X, dy = Y0 + j * G - c.Y;
                    if (dx * dx + dy * dy <= r2) mark[j * Nx + i] = true;
                }
        }

        /// <summary>Cells within <paramref name="radius"/> of the cells where the distance is at least <paramref name="level"/>.</summary>
        public bool[] Reach(double level, double radius)
        {
            var mark = new bool[D.Length];
            for (int j = 0; j < Ny; j++)
                for (int i = 0; i < Nx; i++)
                {
                    int k = j * Nx + i;
                    if (D[k] < level) continue;
                    mark[k] = true;
                    bool edge = i == 0 || j == 0 || i == Nx - 1 || j == Ny - 1
                                || D[k - 1] < level || D[k + 1] < level || D[k - Nx] < level || D[k + Nx] < level;
                    if (edge) Disc(mark, P(k), radius);
                }
            return mark;
        }
    }

    public static IEnumerable<object[]> Cases()
    {
        foreach (var (name, _) in PocketTests.ShapeList())
        {
            yield return [name, 10.0, 0.0];
            yield return [name, 8.0, 0.4];
        }
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void ClearsWhatTheBigToolLeft(string name, double prevDiameter, double prevAllowance)
    {
        SPolygon region = PocketTests.ShapeList().Single(s => s.Item1 == name).Item2;
        double r = 1.5, a = 0.1;
        var rest = new RestMachining(region)
        {
            PreviousToolDiameter = prevDiameter, PreviousAllowance = prevAllowance, Allowance = a,
            Top = 0, Bottom = -4, StepDown = 2, Feed = 600,
        };
        rest.SetCutter(new CylCutter(3, 15));
        rest.Run();
        List<Seg> moves = EngravingTests.Moves(rest.GetPath());

        // no gouge: every tool position below the top at least r + a from the walls
        double nearest = double.PositiveInfinity;
        foreach (Seg m in moves.Where(m => Math.Min(m.A.Z, m.B.Z) < -1e-9))
            foreach (Vector p in m.Sample(0.05))
                nearest = Math.Min(nearest, PocketTests.SignedDist(region, p.X, p.Y));
        if (moves.Any(m => m.B.Z < -1e-9)) Assert.True(nearest >= r + a - 1e-6, $"tool centre {nearest} from a wall");
        // ramps no steeper than the angle; plunges only where the tool touches no rest material
        foreach (Seg m in moves.Where(m => !m.Rapid && m.B.Z < m.A.Z - 1e-12 && m.B.Z < -1e-12))
        {
            double run = VectorOps.XyDistance(m.A, m.B);
            if (run > 1e-12) Assert.True(m.A.Z - m.B.Z <= Math.Tan(3 * Math.PI / 180) * run + 1e-9, $"steep {m}");
        }

        // material model: cut by the big tool (generously), then by the passes at the bottom
        var floor = new Floor(region, 0.1);
        bool[] prevCut = floor.Reach(prevDiameter / 2 + prevAllowance, prevDiameter / 2 + 0.15);
        bool[] reach = floor.Reach(r + a, r - 0.15);   // where the small tool surely reaches
        var cut = new bool[floor.D.Length];
        foreach (Seg m in moves.Where(m => !m.Rapid && Math.Abs(m.A.Z + 4) < 1e-9 && Math.Abs(m.B.Z + 4) < 1e-9))
            foreach (Vector p in m.Sample(0.05)) floor.Disc(cut, p.ProjectXy(), r);
        int restCells = 0, left = 0;
        double worst = 0;
        for (int k = 0; k < floor.D.Length; k++)
        {
            if (floor.D[k] < a + 0.05 || prevCut[k] || !reach[k]) continue;
            restCells++;
            if (!cut[k]) { left++; worst = Math.Max(worst, floor.D[k]); }
        }
        // how much of the reachable area the passes touch, against a full pocket with the small tool
        var full = new Pocket(region) { Allowance = a, Stepover = rest.Stepover ?? 1.2 };
        full.SetCutter(new CylCutter(3, 15));
        full.SetDepths(0, -2, 2);
        full.Run();
        double fullLen = full.GetPasses().Sum(p => p.Points.Zip(p.Points.Skip(1), (x, y) => VectorOps.XyDistance(x, y)).Sum());
        output.WriteLine($"{name} after D{prevDiameter} +{prevAllowance}: {rest.AreaCount} areas, {rest.GetPasses().Count} passes, " +
                         $"{rest.PassLength:F0} mm (full pocket {fullLen:F0} mm), rest cells {restCells}, left {left}");
        Assert.Equal(0, left);
        if (prevAllowance == 0) Assert.True(rest.PassLength < 0.5 * fullLen);
    }

    [Fact]
    public void Rectangle_FourCorners()
    {
        var rest = new RestMachining(PocketTests.Region(PocketTests.Rect(0, 0, 40, 20))) { PreviousToolDiameter = 10, Top = 0, Bottom = -3 };
        rest.SetCutter(new CylCutter(3, 15));
        rest.Run();
        Assert.Equal(4, rest.AreaCount);
        var corners = new[] { new Vector(0, 0, 0), new Vector(40, 0, 0), new Vector(40, 20, 0), new Vector(0, 20, 0) };
        // every pass stays near a corner: within the big tool's radius (√2·5 − 5 of rest) plus leads
        foreach (RestPass p in rest.GetPasses())
            Assert.All(p.Points, q => Assert.True(corners.Min(c => VectorOps.XyDistance(c, q)) < 5 * Math.Sqrt(2) + 1.5 + 1e-6));
        Assert.All(rest.GetPasses(), p => Assert.True(p.ClearStart));
        // each corner: inside out
        foreach (var area in rest.GetPasses().GroupBy(p => p.Area))
        {
            var offs = area.Select(p => p.Offset).ToList();
            Assert.Equal(offs.OrderByDescending(o => o), offs);
        }
    }

    [Fact]
    public void NoRest_WhenTheBigToolReachedEverything()
    {
        // inside a 72-gon the corners leave slivers far thinner than MinRestThickness
        var circle = PocketTests.Region(Enumerable.Range(0, 72).Select(i => (10 * Math.Cos(i * Math.PI / 36), 10 * Math.Sin(i * Math.PI / 36))).ToArray());
        var rest = new RestMachining(circle) { PreviousToolDiameter = 10, Top = 0, Bottom = -1 };
        rest.SetCutter(new CylCutter(3, 15));
        rest.Run();
        Assert.Equal(0, rest.AreaCount);
        Assert.Empty(rest.GetPasses());
        Assert.True(rest.CutBefore(new Point2d(9.95, 0)));
    }

    [Fact]
    public void AllowanceLeftOnTheWalls_GivesAWholeRing_RampedIn()
    {
        var rest = new RestMachining(PocketTests.Region(PocketTests.Rect(0, 0, 30, 20)))
        {
            PreviousToolDiameter = 10, PreviousAllowance = 0.5, Top = 0, Bottom = -2, Feed = 500,
        };
        rest.SetCutter(new CylCutter(4, 15));
        rest.Run();
        RestPass ring = Assert.Single(rest.GetPasses(), p => p.Closed);
        Assert.Equal(2, ring.Offset, 12);
        Assert.False(ring.ClearStart);
        List<Seg> moves = EngravingTests.Moves(rest.GetPath());
        // the ring is ramped into, not plunged
        Assert.DoesNotContain(moves, m => !m.Rapid && m.B.Z < -1e-9 && m.B.Z < m.A.Z - 1e-9 && VectorOps.XyDistance(m.A, m.B) < 1e-12
                                          && VectorOps.XyDistance(m.B, ring.Points[0]) < 1e-9);
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var rest = new RestMachining(PocketTests.Region(PocketTests.Rect(0, 0, 10, 10))) { Top = 0, Bottom = -1 };
        Assert.Throws<InvalidOperationException>(() => rest.Run());
        Assert.Throws<InvalidOperationException>(() => rest.GetPath());
        rest.SetCutter(new CylCutter(6, 15));
        rest.PreviousToolDiameter = 4;          // smaller than the new tool
        Assert.Throws<InvalidOperationException>(() => rest.Run());
        rest.PreviousToolDiameter = 10; rest.Stepover = 4;
        Assert.Throws<InvalidOperationException>(() => rest.Run());
        rest.Stepover = null; rest.Bottom = 1;
        Assert.Throws<InvalidOperationException>(() => rest.Run());
    }
}
