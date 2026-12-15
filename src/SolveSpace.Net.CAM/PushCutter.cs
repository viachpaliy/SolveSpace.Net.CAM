namespace SolveSpace.CAM;

/// <summary>Base of the push-cutter operations: a kd-tree in the plane of the fibers.</summary>
public abstract class PushCutterBase : Operation
{
    private bool _xDirection;
    private bool _yDirection;
    internal KDTree? Root;

    /// <summary>The fibers run along X (call before <see cref="Operation.SetSTL(STLSurf)"/>).</summary>
    public void SetXDirection()
    {
        _xDirection = true;
        _yDirection = false;
    }

    /// <summary>The fibers run along Y (call before <see cref="Operation.SetSTL(STLSurf)"/>).</summary>
    public void SetYDirection()
    {
        _xDirection = false;
        _yDirection = true;
    }

    protected override void BuildTree()
    {
        Root = new KDTree();
        Root.SetBucketSize(BucketSize);
        if (_xDirection) Root.SetYZDimensions();
        else if (_yDirection) Root.SetXZDimensions();
        else throw new InvalidOperationException("SetXDirection() or SetYDirection() must be called before SetSTL()");
        Root.Build(Surf!.Tris);
    }

    protected List<Triangle> OverlapTriangles(Fiber f)
    {
        CLPoint cl = _xDirection ? new CLPoint(0.0, f.P1.Y, f.P1.Z) : new CLPoint(f.P1.X, 0.0, f.P1.Z);
        return Root!.SearchCutterOverlap(Cutter!, cl);
    }

    /// <summary>Pushes the cutter along <paramref name="f"/> against the overlapping triangles.</summary>
    /// <returns>The number of cutter-triangle tests.</returns>
    protected int Push(Fiber f)
    {
        int calls = 0;
        MillingCutter cutter = Cutter!;
        foreach (Triangle t in OverlapTriangles(f))
        {
            var i = new Interval();
            cutter.PushCutter(f, i, t);
            f.AddInterval(i);
            calls++;
        }
        return calls;
    }
}

/// <summary>Pushes the cutter along one <see cref="Fiber"/> (port of opencamlib
/// <c>FiberPushCutter</c>).</summary>
public sealed class FiberPushCutter : PushCutterBase
{
    public Fiber Run(Fiber f)
    {
        Check();
        if (Root is null) BuildTree();
        NCalls = Push(f);
        return f;
    }
}

/// <summary>Pushes the cutter along many fibers (all X or all Y), in parallel (port of
/// opencamlib <c>BatchPushCutter</c>).</summary>
public sealed class BatchPushCutter : PushCutterBase
{
    private List<Fiber> _fibers = new();

    public void AppendFiber(Fiber f) => _fibers.Add(f);

    public List<Fiber> GetFibers() => _fibers;

    public void Reset() => _fibers = new List<Fiber>();

    public void Run()
    {
        Check();
        if (Root is null) BuildTree();
        NCalls = ParallelSum(_fibers.Count, k => Push(_fibers[k]), 10);
    }

    public List<CLPoint> GetCLPoints() => _fibers.SelectMany(f => f.GetCLPoints()).ToList();

    public List<Triangle> GetOverlapTriangles(Fiber f) => OverlapTriangles(f);
}
