using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>Base of the drop-cutter operations: an XY kd-tree of the model.</summary>
public abstract class DropCutterBase : Operation
{
    internal KDTree? Root;

    protected override void BuildTree()
    {
        Root = new KDTree();
        Root.SetXYDimensions();
        Root.SetBucketSize(BucketSize);
        Root.Build(Surf!.Tris);
    }

    internal void ShareTree(STLSurf surf, KDTree root)
    {
        Surf = surf;
        Root = root;
    }

    /// <summary>Drops the cutter at <paramref name="cl"/> against the overlapping triangles.</summary>
    /// <returns>The number of cutter-triangle tests.</returns>
    protected int Drop(CLPoint cl)
    {
        MillingCutter cutter = Cutter!;
        int calls = 0;
        foreach (Triangle t in Root!.SearchCutterOverlap(cutter, cl))
        {
            if (cutter.Overlaps(cl, t) && cl.Below(t))
            {
                cutter.DropCutter(cl, t);
                calls++;
            }
        }
        return calls;
    }
}

/// <summary>Drops the cutter at a single <see cref="CLPoint"/> (port of opencamlib
/// <c>PointDropCutter</c>).</summary>
public sealed class PointDropCutter : DropCutterBase
{
    /// <summary>Lifts <paramref name="clp"/> in place; its z is the minimum z.</summary>
    public CLPoint Run(CLPoint clp)
    {
        Check();
        if (Root is null) BuildTree();
        NCalls = Drop(clp);
        return clp;
    }
}

/// <summary>Drops the cutter at many points, in parallel (port of opencamlib
/// <c>BatchDropCutter</c>).</summary>
public sealed class BatchDropCutter : DropCutterBase
{
    private readonly List<CLPoint> _clpoints = new();

    /// <summary>Adds a point; its z is the minimum z.</summary>
    public void AppendPoint(CLPoint p) => _clpoints.Add(p);

    /// <summary>Adds a point; its z is the minimum z.</summary>
    public void AppendPoint(Vector p) => _clpoints.Add(new CLPoint(p));

    public void ClearCLPoints() => _clpoints.Clear();

    public void Run()
    {
        Check();
        if (Root is null) BuildTree();
        NCalls = ParallelSum(_clpoints.Count, k => Drop(_clpoints[k]), 50);
    }

    public List<CLPoint> GetCLPoints() => _clpoints;
}

/// <summary>
/// Samples a path uniformly (every <c>sampling</c>) and drops the cutter at each sample
/// (port of opencamlib <c>PathDropCutter</c>).
/// </summary>
/// <example>
/// <code>
/// var pdc = new PathDropCutter();
/// pdc.SetSTL(surf);
/// pdc.SetCutter(new BallCutter(6, 20));
/// pdc.SetPath(Patterns.ZigzagPath(surf.Bb, stepover: 1.0));
/// pdc.SetZ(surf.Bb.MinP.Z);   // minimum z
/// pdc.SetSampling(0.5);
/// pdc.Run();
/// Toolpath tp = pdc.GetPath(safeHeight: 20, feed: 600);
/// </code>
/// </example>
public class PathDropCutter : DropCutterBase
{
    protected SpanPath? Path;
    protected double MinimumZ;
    protected List<CLPoint> CLPoints = new();
    private readonly BatchDropCutter _subOp = new();

    protected override void BuildTree()
    {
        base.BuildTree();
        _subOp.SetBucketSize(BucketSize);
        _subOp.ShareTree(Surf!, Root!);
    }

    public override void SetCutter(MillingCutter cutter)
    {
        base.SetCutter(cutter);
        _subOp.SetCutter(cutter);
    }

    public override void SetProgressCallback(ProgressCallback? cb)
    {
        base.SetProgressCallback(cb);
        _subOp.SetProgressCallback(cb);
    }

    /// <summary>Sets the XY pattern.</summary>
    public void SetPath(SpanPath path)
    {
        Path = path;
        _subOp.ClearCLPoints();
    }

    /// <summary>Sets the XY pattern from a toolpath (G0/G1/G2/G3).</summary>
    public void SetPath(Toolpath path) => SetPath(SpanPath.FromToolpath(path));

    /// <summary>Sets the XY pattern as a polyline.</summary>
    public void SetPath(IEnumerable<Vector> points) => SetPath(SpanPath.FromPoints(points));

    /// <summary>Minimum z of the cutter (it never goes below this).</summary>
    public void SetZ(double z) => MinimumZ = z;

    public double GetZ() => MinimumZ;

    public virtual void Run()
    {
        Check();
        if (Path is null) throw new InvalidOperationException("SetPath() must be called before Run()");
        _subOp.MaxDegreeOfParallelism = MaxDegreeOfParallelism;
        _subOp.ClearCLPoints();
        foreach (ISpan span in Path.SpanList) SampleSpan(span);
        _subOp.Run();
        NCalls = _subOp.GetCalls();
        CLPoints = _subOp.GetCLPoints().ToList();
    }

    private void SampleSpan(ISpan span)
    {
        int numSteps = (int)(span.Length2d() / Sampling + 1);
        for (int k = 0; k <= numSteps; k++)
        {
            Vector p = span.GetPoint((double)k / numSteps);
            _subOp.AppendPoint(new CLPoint(p.X, p.Y, MinimumZ));
        }
    }

    public List<CLPoint> GetCLPoints() => CLPoints;

    /// <summary>The result as a toolpath; see <see cref="ToolpathBuilder.FromCLPoints"/>.</summary>
    public Toolpath GetPath(double safeHeight = 10.0, double? feed = null, double? plungeFeed = null,
                            bool retract = true, double? maxStep = null) =>
        ToolpathBuilder.FromCLPoints(CLPoints, safeHeight, feed, plungeFeed, retract, maxStep);
}

/// <summary>
/// Like <see cref="PathDropCutter"/> but samples more densely where the surface is not
/// flat (port of opencamlib <c>AdaptivePathDropCutter</c>): a span is subdivided while the
/// step is longer than <c>sampling</c>, or the toolpath bends (cosine of the angle below
/// <c>cosLimit</c>) and the step is longer than <c>minSampling</c>.
/// </summary>
public sealed class AdaptivePathDropCutter : PathDropCutter
{
    private readonly PointDropCutter _pdc = new();

    public AdaptivePathDropCutter()
    {
        Sampling = 0.1;
        MinSampling = 0.01;
        CosLimit = 0.999;
    }

    protected override void BuildTree()
    {
        base.BuildTree();
        _pdc.ShareTree(Surf!, Root!);
    }

    public override void SetCutter(MillingCutter cutter)
    {
        base.SetCutter(cutter);
        _pdc.SetCutter(cutter);
    }

    public override void Run()
    {
        Check();
        if (Path is null) throw new InvalidOperationException("SetPath() must be called before Run()");
        CLPoints = new List<CLPoint>();
        int n = Path.SpanList.Count;
        int calls = 0;
        for (int k = 0; k < n; k++)
        {
            ISpan span = Path.SpanList[k];
            CLPoint start = ClAt(span, 0.0, ref calls);
            CLPoint stop = ClAt(span, 1.0, ref calls);
            CLPoints.Add(start);
            AdaptiveSample(span, 0.0, 1.0, start, stop, ref calls);
            Report(Progress, k + 1, n);
        }
        NCalls = calls;
    }

    private CLPoint ClAt(ISpan span, double t, ref int calls)
    {
        Vector p = span.GetPoint(t);
        var cl = new CLPoint(p.X, p.Y, MinimumZ);
        _pdc.Run(cl);
        calls += _pdc.GetCalls();
        return cl;
    }

    // iterative version of the recursive opencamlib algorithm
    private void AdaptiveSample(ISpan span, double startT, double stopT, CLPoint startCl, CLPoint stopCl,
                                ref int calls)
    {
        var stack = new Stack<(double t0, double t1, CLPoint c0, CLPoint c1)>();
        stack.Push((startT, stopT, startCl, stopCl));
        while (stack.Count > 0)
        {
            var (t0, t1, c0, c1) = stack.Pop();
            double midT = t0 + (t1 - t0) / 2.0;
            CLPoint mid = ClAt(span, midT, ref calls);
            double fwStep = (c1.Position - c0.Position).XyNorm();
            if (fwStep > Sampling || (!Flat(c0, mid, c1) && fwStep > MinSampling))
            {
                // push the second half first so that the first half is processed first
                stack.Push((midT, t1, mid, c1));
                stack.Push((t0, midT, c0, mid));
            }
            else
            {
                CLPoints.Add(c1);
            }
        }
    }

    private bool Flat(CLPoint a, CLPoint b, CLPoint c)
    {
        Vector v1 = b.Position - a.Position;
        Vector v2 = c.Position - b.Position;
        double l1 = v1.Magnitude(), l2 = v2.Magnitude();
        if (l1 == 0.0 || l2 == 0.0) return true;
        return v1.Dot(v2) / (l1 * l2) > CosLimit;
    }
}
