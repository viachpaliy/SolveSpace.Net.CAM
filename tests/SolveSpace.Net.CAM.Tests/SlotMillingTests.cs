using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using Seg = SolveSpace.CAM.Tests.EngravingTests.Seg;

namespace SolveSpace.CAM.Tests;

public class SlotMillingTests(ITestOutputHelper output)
{
    private static readonly Dictionary<string, Vector[]> Lines = new()
    {
        ["straight"] = [new(0, 0, 0), new(40, 0, 0)],
        ["L"] = [new(0, 0, 0), new(30, 0, 0), new(30, 20, 0)],
        ["zigzag"] = [new(0, 0, 0), new(25, 10, 0), new(5, 20, 0), new(35, 25, 0)],
        ["ring"] = [new(0, 0, 0), new(30, 0, 0), new(30, 20, 0), new(0, 20, 0), new(0, 0, 0)],
    };

    public static IEnumerable<object[]> Cases()
    {
        foreach (string name in Lines.Keys)
        {
            yield return [name, 6.0, 0.0, 0.0, SlotEntry.Ramp];
            yield return [name, 10.0, 0.0, 0.0, SlotEntry.Ramp];
            yield return [name, 16.0, 0.1, 0.2, SlotEntry.Plunge];
        }
    }

    private static double DistToLine(Point2d p, IReadOnlyList<Vector> pl)
    {
        double best = double.PositiveInfinity;
        for (int i = 0; i + 1 < pl.Count; i++)
            best = Math.Min(best, p.DistanceToLine(pl[i].ProjectXy(), (pl[i + 1] - pl[i]).ProjectXy(), true));
        return best;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void CutsTheSlot_AndNothingElse(string name, double width, double allowance, double finish, SlotEntry entry)
    {
        Vector[] line = Lines[name];
        var slot = new SlotMilling([line])
        {
            Width = width, Allowance = allowance, FinishAllowance = finish, Entry = entry,
            Top = 0, Bottom = -5, StepDown = 2, Feed = 600, SafeHeight = 10,
        };
        slot.SetCutter(new CylCutter(6, 20));   // r = 3
        slot.Run();
        List<Seg> moves = EngravingTests.Moves(slot.GetPath());
        double r = 3, rhoMax = width / 2 - r - allowance;

        double far = 0;
        foreach (Seg m in moves.Where(m => Math.Min(m.A.Z, m.B.Z) < -1e-9))
            foreach (Vector p in m.Sample(0.05))
                far = Math.Max(far, DistToLine(p.ProjectXy(), line));
        Assert.True(far <= rhoMax + 1e-6, $"tool centre {far} from the centre line (max {rhoMax})");
        foreach (Seg m in moves.Where(m => m.Rapid && VectorOps.XyDistance(m.A, m.B) > 1e-12))
            Assert.True(Math.Min(m.A.Z, m.B.Z) >= 1 - 1e-12);
        Assert.Equal(-5, moves.Min(m => m.B.Z), 12);
        if (entry == SlotEntry.Ramp)
            foreach (Seg m in moves.Where(m => !m.Rapid && m.B.Z < m.A.Z - 1e-12 && VectorOps.XyDistance(m.A, m.B) > 1e-12))
                Assert.True(m.A.Z - m.B.Z <= Math.Tan(3 * Math.PI / 180) * VectorOps.XyDistance(m.A, m.B) + 1e-9, $"steep {m}");

        // at the bottom: every point of the slot (less the allowance) is within the tool
        var bottom = moves.Where(m => !m.Rapid && Math.Abs(m.A.Z + 5) < 1e-9 && Math.Abs(m.B.Z + 5) < 1e-9)
                          .SelectMany(m => m.Sample(0.1)).Select(p => p.ProjectXy()).ToList();
        double half = width / 2 - allowance - 0.03, gap = 0;
        for (double x = -10; x <= 50; x += 0.3)
            for (double y = -10; y <= 35; y += 0.3)
            {
                var p = new Point2d(x, y);
                if (DistToLine(p, line) > half) continue;
                gap = Math.Max(gap, bottom.Min(q => q.DistanceTo(p)) - r);
            }
        output.WriteLine($"{name} W{width}: offsets {string.Join(", ", slot.SideOffsets.Select(o => o.ToString("F2")))}" +
                         $"{(slot.FinishOffset is double fo ? $", finish {fo:F2}" : "")}; centre up to {far:F4}, uncut {gap:F3}");
        Assert.True(gap <= 1e-6, $"slot point {gap} beyond the tool");
    }

    [Fact]
    public void SidePasses_Climb_AndSpacing()
    {
        var slot = new SlotMilling([new[] { new Vector(0, 0, 0), new Vector(40, 0, 0) }]) { Width = 20, Top = 0, Bottom = -2 };
        slot.SetCutter(new CylCutter(6, 20));
        slot.Run();
        // out to 10 − 3 = 7 in steps of at most 3
        Assert.Equal([7 / 3.0, 14 / 3.0, 7.0], slot.SideOffsets.Select(o => Math.Round(o, 12)), new Tol());
        for (int k = 0; k < slot.SideOffsets.Count; k++)
        {
            var ring = Assert.Single(slot.GetSidePasses(0, k));
            double area = 0;
            for (int i = 0; i < ring.Count; i++)
            {
                Vector a = ring[i], b = ring[(i + 1) % ring.Count];
                area += a.X * b.Y - b.X * a.Y;
            }
            Assert.True(area > 0);   // the walls are outside: counter-clockwise puts them on the right
        }
        slot.Climb = false;
        slot.Run();
        var ccwRing = slot.GetSidePasses(0, 0)[0];
        Assert.False(ToolpathBuilder.IsCounterClockwise(ccwRing));
    }

    private sealed class Tol : IEqualityComparer<double>
    {
        public bool Equals(double a, double b) => Math.Abs(a - b) < 1e-9;
        public int GetHashCode(double x) => 0;
    }

    [Fact]
    public void ArcsStayArcs_OnTheCentrePass()
    {
        var curves = new SBezierList();
        curves.L.Add(SBezier.From(new Vector(0, 0, 0), new Vector(20, 0, 0)));
        curves.L.AddRange(SBezier.CircleArcs(new Vector(20, 10, 0), Vector.UnitZ, new Vector(20, 0, 0), Math.PI));
        var slot = SlotMilling.FromCurves(curves);
        slot.SetCutter(new CylCutter(6, 20));
        slot.Top = 0; slot.Bottom = -3; slot.StepDown = 1.5;
        slot.Run();
        List<Seg> moves = EngravingTests.Moves(slot.GetPath());
        var arcs = moves.Where(m => m.Centre is not null).ToList();
        Assert.NotEmpty(arcs);
        Assert.Equal(arcs.Count(a => Math.Abs(a.A.Z + 1.5) < 1e-9), arcs.Count(a => Math.Abs(a.A.Z + 3) < 1e-9));
        Assert.All(arcs, a => Assert.Equal(10, VectorOps.XyDistance(a.A, a.Centre!.Value), 9));
        Assert.Empty(slot.SideOffsets);
        Assert.Equal([-1.5, -3.0], slot.GetLevels().Select(z => Math.Round(z, 12)));
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var slot = new SlotMilling([new[] { new Vector(0, 0, 0), new Vector(10, 0, 0) }]) { Top = 0, Bottom = -1 };
        Assert.Throws<InvalidOperationException>(() => slot.Run());
        Assert.Throws<InvalidOperationException>(() => slot.GetPath());
        slot.SetCutter(new CylCutter(6, 20));
        slot.Width = 5;                          // narrower than the tool
        Assert.Throws<InvalidOperationException>(() => slot.Run());
        slot.Width = 6; slot.FinishAllowance = 0.2;
        Assert.Throws<InvalidOperationException>(() => slot.Run());
        slot.FinishAllowance = 0; slot.Stepover = 7;
        Assert.Throws<InvalidOperationException>(() => slot.Run());
        slot.Stepover = null; slot.Bottom = 1;
        Assert.Throws<InvalidOperationException>(() => slot.Run());
    }
}
