using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>Vertex types of the weave graph (same values as opencamlib).</summary>
public enum VertexType
{
    CL = 0,
    CLDone = 1,
    Adj = 2,
    TwoAdj = 3,
    Int = 4,
    FullInt = 5,
}

/// <summary>
/// Builds waterline loops from X- and Y-fibers (port of opencamlib <c>SimpleWeave</c>).
/// </summary>
/// <remarks>
/// The intervals of crossing X and Y fibers form a planar graph stored as a half-edge
/// structure. Walking the faces of that graph and keeping only the cutter-location
/// (interval end) vertices gives closed toolpath loops.
/// </remarks>
public sealed class Weave
{
    internal sealed class Vertex
    {
        public readonly Vector Position;
        public readonly VertexType Type;
        public readonly Dictionary<Vertex, HalfEdge> Out = new(ReferenceEqualityComparer.Instance);

        public Vertex(Vector position, VertexType type)
        {
            Position = position;
            Type = type;
        }
    }

    internal sealed class HalfEdge
    {
        public readonly Vertex Source, Target;
        public HalfEdge? Next, Prev;

        public HalfEdge(Vertex source, Vertex target)
        {
            Source = source;
            Target = target;
        }
    }

    private readonly List<Fiber> _xfibers = new();
    private readonly List<Fiber> _yfibers = new();
    private readonly HashSet<Vertex> _vertices = new(ReferenceEqualityComparer.Instance);
    // insertion-ordered set of CL vertices not yet in a loop
    private readonly List<Vertex> _clOrder = new();
    private readonly HashSet<Vertex> _clSet = new(ReferenceEqualityComparer.Instance);
    private List<List<Vertex>> _loops = new();

    // ---- graph primitives ------------------------------------------------------------

    private Vertex AddVertex(Vector position, VertexType type)
    {
        var v = new Vertex(position, type);
        _vertices.Add(v);
        return v;
    }

    private static HalfEdge AddEdge(Vertex u, Vertex v)
    {
        var e = new HalfEdge(u, v);
        u.Out[v] = e;
        return e;
    }

    private static void RemoveEdge(Vertex u, Vertex v) => u.Out.Remove(v);

    private void RemoveVertex(Vertex v)
    {
        foreach (Vertex w in v.Out.Keys.ToList()) w.Out.Remove(v);
        v.Out.Clear();
        _vertices.Remove(v);
        _clSet.Remove(v);
    }

    // ---- building --------------------------------------------------------------------

    /// <summary>Adds a fiber; empty fibers are ignored.</summary>
    /// <exception cref="ArgumentException">The fiber is parallel to neither X nor Y.</exception>
    public void AddFiber(Fiber f)
    {
        if (f.Empty()) return;
        if (f.Dir.IsXParallel()) _xfibers.Add(f);
        else if (f.Dir.IsYParallel()) _yfibers.Add(f);
        else throw new ArgumentException("fiber must be parallel to X or Y");
    }

    private Vertex AddClVertex(Vector position, Interval ival, double ipos)
    {
        Vertex v = AddVertex(position, VertexType.CL);
        ival.InsertVertex(v, ipos);
        _clOrder.Add(v);
        _clSet.Add(v);
        return v;
    }

    /// <summary>Builds the graph from the fibers.</summary>
    public void Build()
    {
        foreach (Fiber f in _xfibers.Concat(_yfibers))
        {
            foreach (Interval i in f.Ints) i.ResetWeave();
        }
        foreach (Fiber xf in _xfibers)
        {
            foreach (Interval xi in xf.Ints)
            {
                Vector pl = xf.Point(xi.Lower);
                Vector pu = xf.Point(xi.Upper);
                if (!(pu.X - pl.X > 0)) continue; // zero-length interval
                xi.InWeave = true;
                Vertex xv1 = AddClVertex(pl, xi, pl.X);
                Vertex xv2 = AddClVertex(pu, xi, pu.X);
                HalfEdge e1 = AddEdge(xv1, xv2);
                HalfEdge e2 = AddEdge(xv2, xv1);
                e1.Next = e1.Prev = e2;
                e2.Next = e2.Prev = e1;
                double xmin = pl.X, xmax = pu.X;
                foreach (Fiber yf in _yfibers)
                {
                    if (!(xmin < yf.P1.X && yf.P1.X < xmax)) continue;
                    foreach (Interval yi in yf.Ints)
                    {
                        double ymin = yf.Point(yi.Lower).Y;
                        double ymax = yf.Point(yi.Upper).Y;
                        if (!(ymin < xf.P1.Y && xf.P1.Y < ymax)) continue;
                        if (!yi.InWeave)
                        {
                            Vector yp1 = yf.Point(yi.Lower);
                            AddClVertex(yp1, yi, yp1.Y);
                            Vector yp2 = yf.Point(yi.Upper);
                            AddClVertex(yp2, yi, yp2.Y);
                            yi.InWeave = true;
                        }
                        var pos = new Vector(yf.P1.X, xf.P1.Y, xf.P1.Z);
                        var (xU, xL) = xi.Neighbors(pos.X);
                        var (yU, yL) = yi.Neighbors(pos.Y);
                        AddIntVertex(pos, xL, xU, yL, yU, xi, yi);
                    }
                }
                if (xi.IKeys.Count == 2)
                {
                    // no y-fiber crosses this interval: drop it
                    RemoveVertex(xv1);
                    RemoveVertex(xv2);
                }
            }
        }
    }

    private static void Link(HalfEdge a, HalfEdge b)
    {
        a.Next = b;
        b.Prev = a;
    }

    private void AddIntVertex(Vector pos, Vertex xL, Vertex xU, Vertex yL, Vertex yU, Interval xInt, Interval yInt)
    {
        Vertex v = AddVertex(pos, VertexType.Int);
        HalfEdge xeLu = xL.Out[xU];
        HalfEdge xeUl = xU.Out[xL];
        HalfEdge xeLuNext = xeLu.Next!, xeLuPrev = xeLu.Prev!;
        HalfEdge xeUlNext = xeUl.Next!, xeUlPrev = xeUl.Prev!;
        bool yLuEdge = yL.Out.ContainsKey(yU);
        HalfEdge? yeLu = null, yeUl = null;
        HalfEdge? yeLuNext = null, yeLuPrev = null, yeUlNext = null, yeUlPrev = null;
        if (yLuEdge)
        {
            yeLu = yL.Out[yU];
            yeUl = yU.Out[yL];
            yeLuNext = yeLu.Next;
            yeLuPrev = yeLu.Prev;
            yeUlNext = yeUl.Next;
            yeUlPrev = yeUl.Prev;
        }

        HalfEdge xlV = AddEdge(xL, v);
        HalfEdge vYl = AddEdge(v, yL);
        HalfEdge ylV = AddEdge(yL, v);
        HalfEdge vXu = AddEdge(v, xU);
        HalfEdge xuV = AddEdge(xU, v);
        HalfEdge vYu = AddEdge(v, yU);
        HalfEdge yuV = AddEdge(yU, v);
        HalfEdge vXl = AddEdge(v, xL);

        if (ReferenceEquals(xeLuPrev, xeUl)) xeLuPrev = vXl;
        if (ReferenceEquals(xeLuNext, xeUl)) xeLuNext = xuV;
        if (ReferenceEquals(xeUlPrev, xeLu)) xeUlPrev = vXu;
        if (ReferenceEquals(xeUlNext, xeLu)) xeUlNext = xlV;
        if (yLuEdge)
        {
            if (ReferenceEquals(yeLuPrev, yeUl)) yeLuPrev = vYl;
            if (ReferenceEquals(yeLuNext, yeUl)) yeLuNext = yuV;
            if (ReferenceEquals(yeUlPrev, yeLu)) yeUlPrev = vYu;
            if (ReferenceEquals(yeUlNext, yeLu)) yeUlNext = ylV;
        }
        else
        {
            // form a y-hairpin
            yeLuNext = yuV;
            yeLuPrev = vYl;
            yeUlNext = ylV;
            yeUlPrev = vYu;
        }

        Link(xeLuPrev, xlV);
        Link(xlV, vYl);
        Link(vYl, yeUlNext!);
        Link(yeLuPrev!, ylV);
        Link(ylV, vXu);
        Link(vXu, xeLuNext);
        Link(xeUlPrev, xuV);
        Link(xuV, vYu);
        Link(vYu, yeLuNext!);
        Link(yeUlPrev!, yuV);
        Link(yuV, vXl);
        Link(vXl, xeUlNext);

        RemoveEdge(xL, xU);
        RemoveEdge(xU, xL);
        if (yLuEdge)
        {
            RemoveEdge(yL, yU);
            RemoveEdge(yU, yL);
        }
        xInt.InsertVertex(v, pos.X);
        yInt.InsertVertex(v, pos.Y);
    }

    // ---- traversal -------------------------------------------------------------------

    /// <summary>Walks the graph faces and collects the loops of CL vertices.</summary>
    public void FaceTraverse()
    {
        _loops = new List<List<Vertex>>();
        int guard = 4 * (_vertices.Sum(v => v.Out.Count) + 1);
        int cursor = 0;
        while (_clSet.Count > 0)
        {
            while (!_clSet.Contains(_clOrder[cursor])) cursor++;
            Vertex current = _clOrder[cursor];
            Vertex first = current;
            var loop = new List<Vertex>();
            while (true)
            {
                loop.Add(current);
                _clSet.Remove(current);
                if (current.Out.Count != 1) break; // malformed graph: give up on this loop
                HalfEdge? e = current.Out.Values.First();
                int steps = 0;
                while (true)
                {
                    current = e.Target;
                    e = e.Next;
                    steps++;
                    if (current.Type == VertexType.CL || e is null || steps > guard) break;
                }
                if (ReferenceEquals(current, first) || current.Type != VertexType.CL) break;
                if (!_clSet.Contains(current)) break; // would revisit another loop
            }
            if (loop.Count > 1) _loops.Add(loop);
        }
    }

    /// <summary>The loops, each a list of points (last point ≠ first point).</summary>
    public List<List<Vector>> GetLoops() => _loops.Select(l => l.Select(v => v.Position).ToList()).ToList();

    // ---- debugging -------------------------------------------------------------------

    public List<Vector> GetVertices() => _vertices.Select(v => v.Position).ToList();

    public List<Vector> GetVerticesByType(VertexType type) =>
        _vertices.Where(v => v.Type == type).Select(v => v.Position).ToList();

    public List<(Vector Source, Vector Target)> GetEdges() =>
        _vertices.SelectMany(v => v.Out.Values).Select(e => (e.Source.Position, e.Target.Position)).ToList();

    public override string ToString() =>
        $"Weave({_xfibers.Count} X-fibers, {_yfibers.Count} Y-fibers, {_vertices.Count} vertices)";
}
