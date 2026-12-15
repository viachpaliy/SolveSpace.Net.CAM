using SolveSpace.Geometry;
using static SolveSpace.CAM.Tests.AdaptiveTests;

namespace SolveSpace.CAM.Tests;

public class ThreadMillingTests
{
    /// <summary>An arc of the toolpath: start, end, centre, counter-clockwise, signed sweep
    /// (counter-clockwise positive) and change of Z.</summary>
    private sealed record ArcMove(Vector A, Vector B, Vector C, bool Ccw, double Sweep, double Dz)
    {
        public double Radius => VectorOps.XyDistance(A, C);
        /// <summary>Direction of travel at a point on the arc.</summary>
        public Vector Tangent(Vector p) => (Ccw ? new Vector(-(p.Y - C.Y), p.X - C.X, 0) : new Vector(p.Y - C.Y, -(p.X - C.X), 0)).XyNormalized();
    }

    private static List<ArcMove> Arcs(Toolpath tp)
    {
        var arcs = new List<ArcMove>();
        Vector cur = Vector.Zero;
        foreach (ToolpathCommand c in tp.Commands)
        {
            if (!c.IsMove) continue;
            var next = new Vector(c.X ?? cur.X, c.Y ?? cur.Y, c.Z ?? cur.Z);
            if (c.NormalizedName is "G2" or "G3")
            {
                var centre = new Vector(cur.X + c.I!.Value, cur.Y + c.J!.Value, 0);
                bool ccw = c.NormalizedName == "G3";
                double a0 = Math.Atan2(cur.Y - centre.Y, cur.X - centre.X), a1 = Math.Atan2(next.Y - centre.Y, next.X - centre.X);
                double sweep = ccw ? a1 - a0 : a0 - a1;
                while (sweep <= 1e-12) sweep += 2 * Math.PI;
                arcs.Add(new ArcMove(cur, next, centre, ccw, ccw ? sweep : -sweep, next.Z - cur.Z));
            }
            cur = next;
        }
        return arcs;
    }

    private static ThreadMilling Make(bool inside, bool rightHand, bool climb)
    {
        var tm = new ThreadMilling([new Vector(20, 10, 0)])
        {
            Internal = inside, RightHand = rightHand, Climb = climb,
            MajorDiameter = 10, Pitch = 1.5, Top = 0, Bottom = -12, Feed = 300,
        };
        tm.SetCutter(new CylCutter(6, 20));
        return tm;
    }

    public static IEnumerable<object[]> Cases()
    {
        foreach (bool inside in new[] { true, false })
            foreach (bool rh in new[] { true, false })
                foreach (bool climb in new[] { true, false })
                    yield return [inside, rh, climb];
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void Helix_HandDirectionCoverage_AndNoOvercut(bool inside, bool rightHand, bool climb)
    {
        ThreadMilling tm = Make(inside, rightHand, climb);
        tm.Run();
        Toolpath tp = tm.GetPath();
        var c = new Vector(20, 10, 0);
        double rc = tm.GetPassRadii()[^1];
        Assert.Equal(inside ? 5 - 3 : (10 - 1.226869 * 1.5) / 2 + 3, rc, 9);

        List<ArcMove> arcs = Arcs(tp);
        var helix = arcs.Where(a => VectorOps.XyDistance(a.C, c) < 1e-9 && Math.Abs(a.Radius - rc) < 1e-9).ToList();
        Assert.NotEmpty(helix);
        foreach (ArcMove a in helix)
        {
            // right-hand: up P per counter-clockwise turn; left-hand: down
            Assert.Equal((rightHand ? 1 : -1) * 1.5 / (2 * Math.PI), a.Dz / a.Sweep, 9);
            // climb: the material (outside a hole, inside a stud) on the right of the travel
            Vector t = a.Tangent(a.A);
            var right = new Vector(t.Y, -t.X, 0);
            Vector material = inside ? (a.A - c).WithZ(0) : (c - a.A).WithZ(0);
            Assert.Equal(climb, right.Dot(material) > 0);
        }
        // the thread is formed over its whole length
        Assert.Equal(-12, helix.Min(a => Math.Min(a.A.Z, a.B.Z)), 9);
        Assert.Equal(0, helix.Max(a => Math.Max(a.A.Z, a.B.Z)), 9);
        Assert.Equal(12 / 1.5 * 2 * Math.PI, helix.Sum(a => Math.Abs(a.Sweep)), 9);

        // the tool never goes past the finished thread, and arrives and leaves tangentially
        foreach (Move m in CuttingMoves(tp, 0.5))
        {
            double d = VectorOps.XyDistance(m.B, c);
            if (inside) Assert.True(d <= rc + 1e-9, $"{d} beyond {rc}");
            else Assert.True(d >= rc - 1e-9 || m.B.Z > 0, $"{d} inside {rc}");
        }
        for (int k = 0; k + 1 < arcs.Count; k++)
        {
            if (VectorOps.XyDistance(arcs[k].B, arcs[k + 1].A) > 1e-9) continue;   // not joined
            double cos = arcs[k].Tangent(arcs[k].B).Dot(arcs[k + 1].Tangent(arcs[k + 1].A));
            Assert.True(cos > 1 - 1e-9, $"kink between arcs {k} and {k + 1}");
        }
        // lead in and out: 2 arcs per helix beside the helix itself
        Assert.Equal(arcs.Count - 2, helix.Count);
        Assert.Equal(tm.CounterClockwise, helix[0].Ccw);
        Assert.Equal(tm.BottomUp, helix[0].Dz > 0);
    }

    [Fact]
    public void InternalLeadIn_StartsOnTheAxis_AndFeedIsScaledToTheCentre()
    {
        ThreadMilling tm = Make(true, true, true);
        tm.Run();
        Toolpath tp = tm.GetPath();
        List<ArcMove> arcs = Arcs(tp);
        Assert.Equal(new Vector(20, 10, -12), arcs[0].A);   // right-hand climb: from the bottom up
        Assert.Equal(1.0, arcs[0].Radius, 12);               // half circle from the axis to radius 2
        Assert.Equal(new Vector(20, 10, 0), arcs[^1].B);     // and back to the axis at the top
        Assert.Equal(300 * 2.0 / 5.0, tp.Commands.First(x => x.NormalizedName == "G3").F!.Value, 9);
        // nothing below the top is a rapid except straight up the axis
        Vector cur = Vector.Zero;
        foreach (ToolpathCommand x in tp.Commands.Where(x => x.IsMove))
        {
            var next = new Vector(x.X ?? cur.X, x.Y ?? cur.Y, x.Z ?? cur.Z);
            if (x.NormalizedName == "G0" && Math.Min(cur.Z, next.Z) < 0)
                Assert.True(VectorOps.XyDistance(next, new Vector(20, 10, 0)) < 1e-9 && next.Z > cur.Z);
            cur = next;
        }
    }

    [Fact]
    public void RadialPasses_SpringPass_MultiToothTool_AndToothOffset()
    {
        ThreadMilling tm = Make(true, true, true);
        tm.RadialPasses = 3;
        tm.SpringPass = true;
        tm.Teeth = 3;
        tm.ToothOffset = 0.75;
        tm.Run();
        double start = (10 - 1.082532 * 1.5) / 2 - 3, final = 2;
        Assert.Equal(new[] { start + (final - start) / 3, start + 2 * (final - start) / 3, final, final },
                     tm.GetPassRadii().Select(r => Math.Round(r, 12)).ToArray().Select(r => r), new RoundedComparer());
        // three teeth cover 4.5 per turn: 12 mm in three one-turn helixes
        Assert.Equal([(-12.0, 1.0), (-7.5, 1.0), (-3.0, 1.0)], tm.GetHelixes().Select(h => (Math.Round(h.Z0, 12), h.Turns)));
        List<ArcMove> arcs = Arcs(tm.GetPath());
        Assert.Equal(4 * 3 * (2 + 2), arcs.Count);   // passes x helixes x (2 half turns + 2 leads)
        // the tool tip is the tooth offset below the lowest tooth
        Assert.Equal(-12.75, arcs.Min(a => a.A.Z), 9);

        tm.Climb = false;   // conventional right-hand internal: top down, helixes in reverse order
        tm.Run();
        Assert.False(tm.BottomUp);
        Assert.Equal(-3.0, tm.GetHelixes()[0].Z0, 12);
    }

    private sealed class RoundedComparer : IEqualityComparer<double>
    {
        public bool Equals(double a, double b) => Math.Abs(a - b) < 1e-9;
        public int GetHashCode(double v) => 0;
    }

    [Fact]
    public void FromHoles_AndInvalidSettings()
    {
        var tm = ThreadMilling.FromHoles([new DrillHole(1, 2, 8.5), new DrillHole(30, 2, 8.5)]);
        Assert.Equal(2, tm.Centres.Count);
        Assert.Throws<InvalidOperationException>(tm.Run);          // no cutter
        tm.SetCutter(new CylCutter(6, 20));
        Assert.Throws<InvalidOperationException>(tm.Run);          // no bottom
        tm.Bottom = -10;
        Assert.Throws<ArgumentOutOfRangeException>(tm.Run);        // no pitch
        tm.Pitch = 1.5;
        Assert.Throws<ArgumentOutOfRangeException>(tm.Run);        // no diameter
        tm.MajorDiameter = 8;                                      // M8: minor 6.38, tool 6 fits
        tm.Run();
        Assert.Equal(2, Arcs(tm.GetPath()).Select(a => a.C).Where(c => c.X is 1 or 30).Distinct().Count());
        tm.SetCutter(new CylCutter(6.5, 20));
        Assert.Throws<ArgumentOutOfRangeException>(tm.Run);        // tool too big for the hole
        tm.Internal = false;
        tm.Run();                                                  // fine on a stud
        tm.Bottom = 1;
        Assert.Throws<ArgumentOutOfRangeException>(tm.Run);        // bottom above top
    }
}
