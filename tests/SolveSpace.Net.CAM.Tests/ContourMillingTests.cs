using SolveSpace.Geometry;
using SolveSpace.Sketch;
using Xunit.Abstractions;
using Seg = SolveSpace.CAM.Tests.EngravingTests.Seg;

namespace SolveSpace.CAM.Tests;

public class ContourMillingTests(ITestOutputHelper output)
{
    public static IEnumerable<object[]> Cases()
    {
        foreach (var (name, _, _) in ChamferingTests.Parts())
            foreach (ContourEntry e in Enum.GetValues<ContourEntry>())
                yield return [name, e];
    }

    // material distance: > 0 in the material, < 0 on the free side
    private static double MatDist(SPolygon region, bool materialInside, double x, double y) =>
        PocketTests.SignedDist(region, x, y) * (materialInside ? 1 : -1);

    private static List<Point2d> BoundarySamples(SPolygon region, double step)
    {
        var res = new List<Point2d>();
        foreach (SContour c in region.L)
        {
            var pts = c.Points.ToList();
            for (int i = 0; i + 1 < pts.Count; i++)
            {
                int n = Math.Max(1, (int)Math.Ceiling(VectorOps.XyDistance(pts[i], pts[i + 1]) / step));
                for (int j = 0; j < n; j++) res.Add((pts[i] + (pts[i + 1] - pts[i]) * ((double)j / n)).ProjectXy());
            }
        }
        return res;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void Walls_AtTheRadius_NoGouge(string name, ContourEntry entry)
    {
        var (_, region, materialInside) = ChamferingTests.Parts().Single(p => p.Item1 == name);
        var cm = new ContourMilling(region)
        {
            MaterialInside = materialInside, Entry = entry, Top = 0, Bottom = -6, StepDown = 2.5,
            Allowance = 0.2, Feed = 800, SafeHeight = 10,
        };
        cm.SetCutter(new CylCutter(4, 20));   // r = 2
        cm.Run();
        Assert.Equal([-2, -4, -6], cm.GetLevels().Select(z => Math.Round(z, 12)));
        List<Seg> moves = EngravingTests.Moves(cm.GetPath());
        double off = 2.2;

        // nothing below the top comes nearer to the walls than radius + allowance
        double worst = double.PositiveInfinity;
        foreach (Seg m in moves.Where(m => Math.Min(m.A.Z, m.B.Z) < -1e-9))
            foreach (Vector p in m.Sample(0.05))
            {
                double d = -MatDist(region, materialInside, p.X, p.Y);
                if (d < off - 1e-6) output.WriteLine($"near {d:F4} at {p} in {m}");
                worst = Math.Min(worst, d);
            }
        Assert.True(worst >= off - 1e-6, $"{name} {entry}: the tool centre came {worst} from a wall");
        // sideways rapids stay above the stock
        foreach (Seg m in moves.Where(m => m.Rapid && VectorOps.XyDistance(m.A, m.B) > 1e-12))
            Assert.True(Math.Min(m.A.Z, m.B.Z) >= 1 - 1e-12);
        Assert.True(moves.Min(m => m.B.Z) >= -6 - 1e-12);

        // at the bottom every wall point is reached (within the offset), except in the
        // corners the tool cannot get into
        var bottom = moves.Where(m => !m.Rapid && Math.Abs(m.A.Z + 6) < 1e-9 && Math.Abs(m.B.Z + 6) < 1e-9).ToList();
        var corners = ConcaveFreeCorners(region, materialInside);
        double miss = 0;
        foreach (Point2d b in BoundarySamples(region, 0.25))
        {
            if (corners.Any(c => c.DistanceTo(b) < 1.05 * off)) continue;
            double d = bottom.Min(m => b.DistanceToLine(m.A.ProjectXy(), (m.B - m.A).ProjectXy(), true));
            miss = Math.Max(miss, d - off);
        }
        output.WriteLine($"{name} {entry}: nearest {worst:F4}, wall missed by {miss:G3}, {cm.GetPaths().Count} paths, {moves.Count} moves");
        Assert.True(miss <= 0.01, $"wall missed by {miss}");
    }

    // corners where the free side is narrower than 180° (the material's reflex corners)
    private static List<Point2d> ConcaveFreeCorners(SPolygon region, bool materialInside)
    {
        var res = new List<Point2d>();
        foreach (SContour c in region.L)
        {
            var pts = c.Points.Select(p => p.ProjectXy()).ToList();
            if (pts[0].DistanceTo(pts[^1]) < 1e-12) pts.RemoveAt(pts.Count - 1);
            for (int i = 0; i < pts.Count; i++)
            {
                Point2d a = pts[(i + pts.Count - 1) % pts.Count], b = pts[i], d = pts[(i + 1) % pts.Count];
                Point2d bis = (a - b).WithMagnitude(1) + (d - b).WithMagnitude(1);
                if (bis.Magnitude() < 0.1) continue;   // nearly straight
                Point2d q = b + bis.WithMagnitude(1e-3);
                if (MatDist(region, materialInside, q.X, q.Y) < 0) res.Add(b);
            }
        }
        return res;
    }

    [Fact]
    public void Plate_HolesFirst_ClimbDirections()
    {
        var (_, plate, _) = ChamferingTests.Parts().First();
        var cm = new ContourMilling(plate) { Top = 0, Bottom = -3, Feed = 500 };
        cm.SetCutter(new CylCutter(6, 20));
        cm.Run();
        var paths = cm.GetPaths();
        Assert.Equal(2, paths.Count);
        Assert.True(paths[0].Inner);
        Assert.False(paths[1].Inner);
        foreach (ContourPath p in paths)
        {
            double area = 0;
            for (int i = 0; i < p.Points.Count; i++)
            {
                Vector a = p.Points[i], b = p.Points[(i + 1) % p.Points.Count];
                area += a.X * b.Y - b.X * a.Y;
            }
            // climb: material on the right: clockwise round the plate, counter-clockwise in the hole
            Assert.Equal(p.Inner, area > 0);
        }
        // the hole (a 72-gon of radius 6) path: 3 inside its edges
        Assert.All(paths[0].Points, q => Assert.InRange(VectorOps.XyDistance(q, new Vector(20, 15, 0)), 6 * Math.Cos(Math.PI / 72) - 3 - 1e-6, 3 + 1e-6));
    }

    [Fact]
    public void LeadArcs_AreTangent()
    {
        var cm = new ContourMilling(PocketTests.Region(PocketTests.Rect(0, 0, 30, 20))) { Top = 0, Bottom = -2, Feed = 500 };
        cm.SetCutter(new CylCutter(6, 20));
        cm.Run();
        Toolpath tp = cm.GetPath();
        List<Seg> moves = EngravingTests.Moves(tp);
        var arcs = moves.Where(m => m.Centre is not null).ToList();
        Assert.Equal(2, arcs.Count);
        foreach (Seg a in arcs)
        {
            Assert.Equal(3, VectorOps.XyDistance(a.A, a.Centre!.Value), 9);
            Assert.Equal(3, VectorOps.XyDistance(a.B, a.Centre!.Value), 9);
        }
        // at the joints the arc's direction is the path's
        int iin = moves.IndexOf(arcs[0]), iout = moves.IndexOf(arcs[1]);
        Vector Tan(Seg a, Vector at) { Vector rr = at - a.Centre!.Value; var t = new Vector(-rr.Y, rr.X, 0); return a.Ccw ? t : t * -1; }
        Vector d1 = (moves[iin + 1].B - moves[iin + 1].A).WithZ(0);
        Assert.Equal(0, Tan(arcs[0], arcs[0].B).WithZ(0).Cross(d1).Magnitude() / d1.Magnitude(), 6);
        Assert.True(Tan(arcs[0], arcs[0].B).Dot(d1) > 0);
        Vector d2 = (moves[iout - 1].B - moves[iout - 1].A).WithZ(0);
        Assert.Equal(0, Tan(arcs[1], arcs[1].A).WithZ(0).Cross(d2).Magnitude() / d2.Magnitude(), 6);
        Assert.True(Tan(arcs[1], arcs[1].A).Dot(d2) > 0);
        // the plunge is beside the part, at least the radius away
        Seg plunge = moves.First(m => !m.Rapid && m.B.Z < m.A.Z - 1e-9);
        Assert.True(-PocketTests.SignedDist(cm.Region, plunge.B.X, plunge.B.Y) >= 3 - 1e-6);
    }

    [Fact]
    public void Ramp_NeverSteeperThanTheAngle()
    {
        var cm = new ContourMilling(PocketTests.Region(PocketTests.Rect(0, 0, 30, 20)))
        {
            Top = 0, Bottom = -6, StepDown = 2, Entry = ContourEntry.Ramp, RampAngle = 5, Feed = 500,
        };
        cm.SetCutter(new CylCutter(6, 20));
        cm.Run();
        List<Seg> moves = EngravingTests.Moves(cm.GetPath());
        foreach (Seg m in moves.Where(m => m.B.Z < m.A.Z - 1e-12 && m.B.Z < -1e-12))
            Assert.True((m.A.Z - m.B.Z) <= Math.Tan(5 * Math.PI / 180) * VectorOps.XyDistance(m.A, m.B) + 1e-9, $"steep move {m}");
        // depth first without lifting: one retract for the path, one at the end
        Assert.Equal(2, moves.Count(m => m.B.Z > m.A.Z + 1e-12));
    }

    [Fact]
    public void Tabs_LeaveMaterialAtTheBottom()
    {
        var cm = new ContourMilling(PocketTests.Region(PocketTests.Rect(0, 0, 40, 30)))
        {
            Top = 0, Bottom = -5, StepDown = 2.5, TabCount = 4, TabWidth = 3, TabHeight = 1.5, Entry = ContourEntry.Plunge, Feed = 500,
        };
        cm.SetCutter(new CylCutter(6, 20));
        cm.Run();
        List<Seg> moves = EngravingTests.Moves(cm.GetPath());
        // the moves at the tab top on the last lap: 4 stretches of 3 + 6 long
        var high = moves.Where(m => !m.Rapid && Math.Abs(m.A.Z + 3.5) < 1e-9 && Math.Abs(m.B.Z + 3.5) < 1e-9
                                    && VectorOps.XyDistance(m.A, m.B) > 1e-12).ToList();
        Assert.Equal(4 * 9, high.Sum(m => VectorOps.XyDistance(m.A, m.B)), 6);
        Assert.Equal(-5, moves.Min(m => m.B.Z), 12);
        // the tool rises and falls vertically at the tab ends
        Assert.Equal(4, moves.Count(m => !m.Rapid && m.B.Z > m.A.Z + 1e-9 && VectorOps.XyDistance(m.A, m.B) < 1e-12));
    }

    [Fact]
    public void RadialPasses_StepIn_AndSpringPass()
    {
        var cm = new ContourMilling(PocketTests.Region(PocketTests.Rect(0, 0, 30, 20)))
        {
            Top = 0, Bottom = -2, RadialPasses = 3, RadialStepover = 1, SpringPass = true, Allowance = 0.1, Feed = 500,
        };
        cm.SetCutter(new CylCutter(6, 20));
        cm.Run();
        Assert.Equal([5.1, 4.1, 3.1, 3.1], cm.GetPaths().Select(p => Math.Round(p.Offset, 12)));
        Assert.Equal([0, 1, 2, 3], cm.GetPaths().Select(p => p.RadialPass));
    }

    [Fact]
    public void LevelFirst_VisitsEveryPathAtEachDepth()
    {
        var (_, plate, _) = ChamferingTests.Parts().First();
        var cm = new ContourMilling(plate) { Top = 0, Bottom = -4, StepDown = 2, DepthFirst = false, Entry = ContourEntry.Plunge, Feed = 500 };
        cm.SetCutter(new CylCutter(6, 20));
        cm.Run();
        List<Seg> moves = EngravingTests.Moves(cm.GetPath());
        var plunges = moves.Where(m => !m.Rapid && m.B.Z < m.A.Z - 1e-9).Select(m => Math.Round(m.B.Z, 9)).ToList();
        Assert.Equal([-2, -2, -4, -4], plunges);
    }

    [Fact]
    public void InvalidSettings_Throw()
    {
        var cm = new ContourMilling(PocketTests.Region(PocketTests.Rect(0, 0, 10, 10))) { Top = 0, Bottom = -1 };
        Assert.Throws<InvalidOperationException>(() => cm.Run());
        Assert.Throws<InvalidOperationException>(() => cm.GetPath());
        cm.SetCutter(new CylCutter(6, 20));
        cm.Bottom = 1;
        Assert.Throws<InvalidOperationException>(() => cm.Run());
        cm.Bottom = -1; cm.TabCount = 2; cm.TabHeight = 2;
        Assert.Throws<InvalidOperationException>(() => cm.Run());
        cm.TabCount = 0; cm.RadialPasses = 0;
        Assert.Throws<InvalidOperationException>(() => cm.Run());
        cm.RadialPasses = 1; cm.Entry = ContourEntry.Ramp; cm.RampAngle = 0;
        Assert.Throws<InvalidOperationException>(() => cm.Run());
    }
}
