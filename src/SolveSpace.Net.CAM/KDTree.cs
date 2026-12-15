namespace SolveSpace.CAM;

/// <summary>
/// KD-tree of triangle bounding boxes (port of opencamlib <c>KDTree</c>).
/// </summary>
/// <remarks>
/// SolveSpace.Net.Sketch has a kd-tree only for edges (<c>KdNodeEdges</c>, used for crossing
/// tests); the CAM algorithms need a search over triangle bounding boxes along a chosen
/// pair of axes, hence this tree. Triangles are indexed by their bounding box
/// <c>(minx, maxx, miny, maxy, minz, maxz)</c>; each node cuts along whichever of the
/// selected dimensions has the largest spread. The tree is read-only after
/// <see cref="Build"/>, so searches may run in parallel.
/// </remarks>
public sealed class KDTree
{
    private sealed class Node
    {
        public int Dim;
        public double CutVal;
        public Node? Hi, Lo;
        public List<Triangle>? Tris; // leaf nodes only
    }

    private Node? _root;
    private int _bucketSize = 1;
    private int[] _dimensions = [0, 1, 2, 3];

    public void SetBucketSize(int b) => _bucketSize = Math.Max(1, b);

    /// <summary>Search in the XY plane (drop-cutter).</summary>
    public void SetXYDimensions() => _dimensions = [0, 1, 2, 3];

    /// <summary>Search in the YZ plane (X-fibers).</summary>
    public void SetYZDimensions() => _dimensions = [2, 3, 4, 5];

    /// <summary>Search in the XZ plane (Y-fibers).</summary>
    public void SetXZDimensions() => _dimensions = [0, 1, 4, 5];

    /// <summary>Builds the tree.</summary>
    public void Build(IEnumerable<Triangle> tris)
    {
        var list = tris.ToList();
        _root = list.Count > 0 ? BuildNode(list) : null;
    }

    private (int dim, double val, double start) Spread(List<Triangle> tris)
    {
        int bestD = _dimensions[0];
        double bestVal = -1.0, bestStart = 0.0;
        foreach (int d in _dimensions)
        {
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            foreach (Triangle t in tris)
            {
                double v = t.Bbt[d];
                if (v < lo) lo = v;
                if (v > hi) hi = v;
            }
            double val = hi - lo;
            if (val > bestVal)
            {
                bestD = d;
                bestVal = val;
                bestStart = lo;
            }
        }
        return (bestD, bestVal, bestStart);
    }

    private Node BuildNode(List<Triangle> tris)
    {
        // Iterative construction would avoid deep recursion; the tree is balanced enough
        // by the spread rule that recursion depth stays ~log2(N) for real models.
        var (d, val, start) = Spread(tris);
        double cutValue = start + val / 2.0;
        if (tris.Count <= _bucketSize || Numeric.IsZeroTol(val))
            return new Node { Dim = d, CutVal = cutValue, Tris = tris };
        var hi = new List<Triangle>();
        var lo = new List<Triangle>();
        foreach (Triangle t in tris)
        {
            if (t.Bbt[d] > cutValue) hi.Add(t);
            else lo.Add(t);
        }
        var node = new Node { Dim = d, CutVal = cutValue };
        if (hi.Count > 0) node.Hi = BuildNode(hi);
        if (lo.Count > 0) node.Lo = BuildNode(lo);
        return node;
    }

    /// <summary>Triangles whose bounding box may overlap <paramref name="bb"/>
    /// (<c>minx, maxx, miny, maxy, minz, maxz</c>).</summary>
    public List<Triangle> Search(ReadOnlySpan<double> bb)
    {
        var output = new List<Triangle>();
        if (_root is null) return output;
        var stack = new Stack<Node>();
        stack.Push(_root);
        while (stack.Count > 0)
        {
            Node node = stack.Pop();
            if (node.Tris is not null)
            {
                output.AddRange(node.Tris);
                continue;
            }
            if (node.Dim % 2 == 0)
            {
                // cut along a min-dimension
                if (node.CutVal > bb[node.Dim + 1])
                {
                    if (node.Lo is not null) stack.Push(node.Lo);
                    continue;
                }
            }
            else
            {
                // cut along a max-dimension
                if (node.CutVal < bb[node.Dim - 1])
                {
                    if (node.Hi is not null) stack.Push(node.Hi);
                    continue;
                }
            }
            if (node.Hi is not null) stack.Push(node.Hi);
            if (node.Lo is not null) stack.Push(node.Lo);
        }
        return output;
    }

    /// <summary>Triangles that may be under <paramref name="cutter"/> positioned at
    /// <paramref name="cl"/>.</summary>
    public List<Triangle> SearchCutterOverlap(MillingCutter cutter, CLPoint cl)
    {
        double r = cutter.GetRadius();
        ReadOnlySpan<double> bb = [cl.X - r, cl.X + r, cl.Y - r, cl.Y + r, cl.Z, cl.Z + cutter.GetLength()];
        return Search(bb);
    }
}
