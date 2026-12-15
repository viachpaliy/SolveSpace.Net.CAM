using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// A parameter interval <c>[Lower, Upper]</c> on a <see cref="Fiber"/> where the cutter
/// would gouge the surface, with the limiting cutter-contact points.
/// </summary>
public sealed class Interval
{
    public double Lower;
    public double Upper;
    public CCPoint LowerCC;
    public CCPoint UpperCC;

    // weave support: vertices on this interval, sorted by position
    internal bool InWeave;
    internal readonly List<double> IKeys = new();
    internal readonly List<Weave.Vertex> IVerts = new();

    public Interval() { }

    /// <exception cref="ArgumentException"><paramref name="lower"/> &gt; <paramref name="upper"/>.</exception>
    public Interval(double lower, double upper)
    {
        if (lower > upper) throw new ArgumentException("Interval lower > upper");
        Lower = lower;
        Upper = upper;
    }

    public void UpdateUpper(double t, CCPoint cc)
    {
        if (UpperCC.Type == CCType.None)
        {
            Upper = t;
            Lower = t;
            UpperCC = cc;
            LowerCC = cc;
        }
        if (t > Upper)
        {
            Upper = t;
            UpperCC = cc;
        }
    }

    public void UpdateLower(double t, CCPoint cc)
    {
        if (LowerCC.Type == CCType.None)
        {
            Lower = t;
            Upper = t;
            LowerCC = cc;
            UpperCC = cc;
        }
        if (t < Lower)
        {
            Lower = t;
            LowerCC = cc;
        }
    }

    /// <summary>Extends the interval to include <paramref name="t"/>.</summary>
    public void Update(double t, CCPoint cc)
    {
        UpdateUpper(t, cc);
        UpdateLower(t, cc);
    }

    /// <summary><see cref="Update"/> if <paramref name="condition"/> holds and
    /// <paramref name="cc"/> lies within edge p1-p2.</summary>
    public bool UpdateIfCCInEdgeAndTrue(double tCl, CCPoint cc, Vector p1, Vector p2, bool condition)
    {
        if (condition && VectorOps.IsInsideEdge(cc.Position, p1, p2))
        {
            Update(tCl, cc);
            return true;
        }
        return false;
    }

    /// <summary>True if this interval does not overlap <paramref name="other"/>.</summary>
    public bool Outside(Interval other) => Lower > other.Upper || Upper < other.Lower;

    /// <summary>True if this interval lies strictly inside <paramref name="other"/>.</summary>
    public bool Inside(Interval other) => Lower > other.Lower && Upper < other.Upper;

    public bool Empty() => Lower == 0.0 && Upper == 0.0 && UpperCC.Type == CCType.None;

    internal void ResetWeave()
    {
        InWeave = false;
        IKeys.Clear();
        IVerts.Clear();
    }

    /// <summary>Inserts a weave vertex at <paramref name="pos"/>; like std::set, a vertex
    /// with an equal key is not replaced.</summary>
    internal bool InsertVertex(Weave.Vertex v, double pos)
    {
        int i = LowerBound(pos);
        if (i < IKeys.Count && IKeys[i] == pos) return false;
        IKeys.Insert(i, pos);
        IVerts.Insert(i, v);
        return true;
    }

    /// <summary>The vertices just above and just below <paramref name="pos"/>.</summary>
    internal (Weave.Vertex upper, Weave.Vertex lower) Neighbors(double pos)
    {
        int i = LowerBound(pos);
        return (IVerts[i], IVerts[i - 1]);
    }

    private int LowerBound(double pos)
    {
        int lo = 0, hi = IKeys.Count;
        while (lo < hi)
        {
            int mid = (lo + hi) >> 1;
            if (IKeys[mid] < pos) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }

    public override string ToString() => $"I [{Lower:G6} , {Upper:G6}]";
}

/// <summary>
/// A horizontal line segment <c>P1</c>-<c>P2</c>, parallel to X or Y, carrying the list of
/// cutter-collision <see cref="Interval"/>s (port of opencamlib <c>Fiber</c>).
/// </summary>
public sealed class Fiber
{
    public readonly Vector P1;
    public readonly Vector P2;

    /// <summary>Unit direction P1 → P2.</summary>
    public readonly Vector Dir;

    /// <summary>The intervals, not sorted.</summary>
    public List<Interval> Ints = new();

    /// <exception cref="ArgumentException">The fiber is not horizontal.</exception>
    public Fiber(Vector p1, Vector p2)
    {
        P1 = p1;
        P2 = p2;
        Vector d = p2 - p1;
        if (d.Z != 0.0) throw new ArgumentException("a Fiber must be horizontal");
        Dir = d.Normalized();
    }

    public bool IsXFiber() => Dir.IsXParallel();

    public bool IsYFiber() => Dir.IsYParallel();

    /// <summary>Fiber parameter of <paramref name="p"/>: <c>p = P1 + t·(P2 - P1)</c>.</summary>
    public double TVal(Vector p)
    {
        Vector d = P2 - P1;
        return (p - P1).Dot(d) / d.Dot(d);
    }

    /// <summary>The point at parameter <paramref name="t"/>.</summary>
    public Vector Point(double t) => P1 + (P2 - P1) * t;

    public bool Contains(Interval i) => Ints.Any(fi => i.Inside(fi));

    public bool Missing(Interval i) => Ints.All(fi => i.Outside(fi));

    /// <summary>Merges interval <paramref name="i"/> into the interval list.</summary>
    public void AddInterval(Interval i)
    {
        if (i.Empty()) return;
        if (Ints.Count == 0)
        {
            Ints.Add(i);
        }
        else if (Contains(i))
        {
            // already covered
        }
        else if (Missing(i))
        {
            Ints.Add(i);
        }
        else
        {
            var keep = new List<Interval>();
            var overlaps = new List<Interval>();
            foreach (Interval fi in Ints)
            {
                if (fi.Outside(i)) keep.Add(fi);
                else overlaps.Add(fi);
            }
            overlaps.Add(i);
            var s = new Interval();
            foreach (Interval o in overlaps)
            {
                s.UpdateLower(o.Lower, o.LowerCC);
                s.UpdateUpper(o.Upper, o.UpperCC);
            }
            keep.Add(s);
            Ints = keep;
        }
    }

    public bool Empty() => Ints.Count == 0;

    public int Size() => Ints.Count;

    public Vector UpperCLPoint(int n) => Point(Ints[n].Upper);

    public Vector LowerCLPoint(int n) => Point(Ints[n].Lower);

    /// <summary>Interval end points as <see cref="CLPoint"/>s (lower, upper, lower, ...),
    /// sorted along the fiber.</summary>
    public List<CLPoint> GetCLPoints()
    {
        var output = new List<CLPoint>();
        foreach (Interval i in Ints.OrderBy(iv => iv.Lower))
        {
            output.Add(new CLPoint(Point(i.Lower), i.LowerCC));
            output.Add(new CLPoint(Point(i.Upper), i.UpperCC));
        }
        return output;
    }

    public override string ToString() => $"Fiber({P1} -> {P2}, {Ints.Count} intervals)";
}
