using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>
/// Waterline (constant-z) toolpaths (port of opencamlib <c>Waterline</c>).
/// </summary>
/// <example>
/// <code>
/// var wl = new Waterline();
/// wl.SetSTL(surf);
/// wl.SetCutter(new CylCutter(6, 20));
/// wl.SetZ(5.0);
/// wl.SetSampling(0.5);
/// wl.Run();
/// List&lt;List&lt;Vector&gt;&gt; loops = wl.GetLoops();
/// SPolygon poly = wl.GetPolygon();       // the same loops as a SolveSpace polygon
/// Toolpath tp = wl.GetPath(safeHeight: 20, feed: 600, climb: true);
/// </code>
/// </example>
public class Waterline : Operation
{
    protected double Zh;
    protected List<Fiber> XFibers = new();
    protected List<Fiber> YFibers = new();
    protected List<List<Vector>> Loops = new();
    private readonly BatchPushCutter[] _subOp = [new(), new()];

    /// <summary>The weave of the last run (for debugging).</summary>
    public Weave? Weave { get; private set; }

    public Waterline()
    {
        _subOp[0].SetXDirection();
        _subOp[1].SetYDirection();
    }

    public override void SetSTL(STLSurf surf)
    {
        base.SetSTL(surf);
        foreach (BatchPushCutter op in _subOp)
        {
            op.SetBucketSize(BucketSize);
            op.SetSTL(surf);
        }
    }

    public override void SetCutter(MillingCutter cutter)
    {
        base.SetCutter(cutter);
        foreach (BatchPushCutter op in _subOp) op.SetCutter(cutter);
    }

    /// <summary>Height of the waterline (z of the cutter tip).</summary>
    public void SetZ(double z) => Zh = z;

    public double GetZ() => Zh;

    public void Reset()
    {
        XFibers = new List<Fiber>();
        YFibers = new List<Fiber>();
        Loops = new List<List<Vector>>();
        foreach (BatchPushCutter op in _subOp) op.Reset();
    }

    protected (double minx, double maxx, double miny, double maxy) Bounds()
    {
        BBox bb = Surf!.Bb;
        double r2 = 2.0 * Cutter!.GetRadius();
        return (bb.MinP.X - r2, bb.MaxP.X + r2, bb.MinP.Y - r2, bb.MaxP.Y + r2);
    }

    private static IEnumerable<double> GenerateRange(double start, double end, int n)
    {
        n = Math.Max(1, n);
        double d = (end - start) / n;
        for (int k = 0; k <= n; k++) yield return start + k * d;
    }

    private void InitFibers()
    {
        var (minx, maxx, miny, maxy) = Bounds();
        int nx = (int)((maxx - minx) / Sampling);
        int ny = (int)((maxy - miny) / Sampling);
        foreach (BatchPushCutter op in _subOp) op.Reset();
        foreach (double y in GenerateRange(miny, maxy, ny))
            _subOp[0].AppendFiber(new Fiber(new Vector(minx, y, Zh), new Vector(maxx, y, Zh)));
        foreach (double x in GenerateRange(minx, maxx, nx))
            _subOp[1].AppendFiber(new Fiber(new Vector(x, miny, Zh), new Vector(x, maxy, Zh)));
    }

    public virtual void Run()
    {
        Check();
        InitFibers();
        int nx = _subOp[0].GetFibers().Count;
        int ny = _subOp[1].GetFibers().Count;
        ProgressCallback? cb = Progress;
        _subOp[0].SetProgressCallback(cb is null ? null : (d, _) => cb(d, nx + ny));
        _subOp[1].SetProgressCallback(cb is null ? null : (d, _) => cb(nx + d, nx + ny));
        foreach (BatchPushCutter op in _subOp) op.MaxDegreeOfParallelism = MaxDegreeOfParallelism;
        _subOp[0].Run();
        _subOp[1].Run();
        NCalls = _subOp[0].GetCalls() + _subOp[1].GetCalls();
        XFibers = _subOp[0].GetFibers();
        YFibers = _subOp[1].GetFibers();
        WeaveProcess();
    }

    /// <summary>opencamlib's <c>run2()</c> uses SmartWeave; here it gives the same result
    /// as <see cref="Run"/>.</summary>
    public void Run2() => Run();

    protected void WeaveProcess()
    {
        var weave = new Weave();
        foreach (Fiber f in XFibers) weave.AddFiber(f);
        foreach (Fiber f in YFibers) weave.AddFiber(f);
        weave.Build();
        weave.FaceTraverse();
        Loops = weave.GetLoops();
        Weave = weave;
    }

    /// <summary>Closed loops (last point ≠ first point).</summary>
    public List<List<Vector>> GetLoops() => Loops;

    /// <summary>
    /// The loops as a SolveSpace polygon in the plane z = <see cref="GetZ"/>: one closed
    /// <see cref="SContour"/> per loop (the first point repeated at the end), normal +Z.
    /// Use <see cref="SPolygon.FixContourDirections"/> to orient outer contours and holes,
    /// <see cref="SPolygon.Offset"/> for further offsets.
    /// </summary>
    public SPolygon GetPolygon()
    {
        var poly = new SPolygon { Normal = Vector.UnitZ };
        foreach (List<Vector> loop in Loops)
        {
            SContour c = poly.AddEmptyContour();
            foreach (Vector p in loop) c.AddPoint(p);
            if (loop.Count > 0) c.AddPoint(loop[0]);
        }
        return poly;
    }

    public List<Fiber> GetXFibers() => XFibers;

    public List<Fiber> GetYFibers() => YFibers;

    /// <summary>The loops as a toolpath; see
    /// <see cref="ToolpathBuilder.FromLoops(IEnumerable{List{Vector}}, double, double?, double?, bool, bool?)"/>.</summary>
    public Toolpath GetPath(double safeHeight = 10.0, double? feed = null, double? plungeFeed = null,
                            bool retract = true, bool? climb = null) =>
        ToolpathBuilder.FromLoops(Loops, safeHeight, feed, plungeFeed, retract, climb);
}

/// <summary>
/// Waterline with adaptive fiber spacing (port of opencamlib <c>AdaptiveWaterline</c>):
/// fibers are added between <c>sampling</c> and <c>minSampling</c> where the interval end
/// points do not lie on straight lines (<c>cosLimit</c>).
/// </summary>
public sealed class AdaptiveWaterline : Waterline
{
    private readonly FiberPushCutter[] _fpc = [new(), new()];
    private double _minx, _maxx, _miny, _maxy;

    public AdaptiveWaterline()
    {
        _fpc[0].SetXDirection();
        _fpc[1].SetYDirection();
        Sampling = 1.0;
        MinSampling = 0.1;
        CosLimit = 0.999;
    }

    public override void SetSTL(STLSurf surf)
    {
        Surf = surf;
        foreach (FiberPushCutter op in _fpc)
        {
            op.SetBucketSize(BucketSize);
            op.SetSTL(surf);
        }
    }

    public override void SetCutter(MillingCutter cutter)
    {
        Cutter = cutter;
        foreach (FiberPushCutter op in _fpc) op.SetCutter(cutter);
    }

    public override void Run()
    {
        Check();
        AdaptiveSamplingRun();
        WeaveProcess();
    }

    private void AdaptiveSamplingRun()
    {
        (_minx, _maxx, _miny, _maxy) = Bounds();
        int calls = 0;
        // X-fibers, adaptive in y
        XFibers = new List<Fiber>();
        Fiber f0 = XFiber(_miny, ref calls);
        Fiber f1 = XFiber(_maxy, ref calls);
        XFibers.Add(f0);
        Adaptive(f0, f1, _miny, _maxy, XFiber, XFibers, ref calls);
        Report(Progress, 1, 2);
        // Y-fibers, adaptive in x
        YFibers = new List<Fiber>();
        f0 = YFiber(_minx, ref calls);
        f1 = YFiber(_maxx, ref calls);
        YFibers.Add(f0);
        Adaptive(f0, f1, _minx, _maxx, YFiber, YFibers, ref calls);
        Report(Progress, 2, 2);
        NCalls = calls;
    }

    private delegate Fiber FiberMaker(double v, ref int calls);

    private Fiber XFiber(double y, ref int calls)
    {
        var f = new Fiber(new Vector(_minx, y, Zh), new Vector(_maxx, y, Zh));
        _fpc[0].Run(f);
        calls += _fpc[0].GetCalls();
        return f;
    }

    private Fiber YFiber(double x, ref int calls)
    {
        var f = new Fiber(new Vector(x, _miny, Zh), new Vector(x, _maxy, Zh));
        _fpc[1].Run(f);
        calls += _fpc[1].GetCalls();
        return f;
    }

    private void Adaptive(Fiber startF, Fiber stopF, double startV, double stopV, FiberMaker make,
                          List<Fiber> output, ref int calls)
    {
        var stack = new Stack<(double v0, double v1, Fiber f0, Fiber f1)>();
        stack.Push((startV, stopV, startF, stopF));
        while (stack.Count > 0)
        {
            var (v0, v1, f0, f1) = stack.Pop();
            double midV = v0 + (v1 - v0) / 2.0;
            Fiber midF = make(midV, ref calls);
            double fwStep = Math.Abs(v1 - v0);
            if (fwStep > Sampling || (!FlatFibers(f0, midF, f1) && fwStep > MinSampling))
            {
                stack.Push((midV, v1, midF, f1));
                stack.Push((v0, midV, f0, midF));
            }
            else
            {
                output.Add(f1);
            }
        }
    }

    private bool FlatFibers(Fiber start, Fiber mid, Fiber stop)
    {
        if (start.Size() != mid.Size() || mid.Size() != stop.Size()) return false;
        var a = start.Ints.OrderBy(i => i.Lower).ToList();
        var b = mid.Ints.OrderBy(i => i.Lower).ToList();
        var c = stop.Ints.OrderBy(i => i.Lower).ToList();
        for (int k = 0; k < a.Count; k++)
        {
            if (!Flat(start.Point(a[k].Upper), mid.Point(b[k].Upper), stop.Point(c[k].Upper))) return false;
            if (!Flat(start.Point(a[k].Lower), mid.Point(b[k].Lower), stop.Point(c[k].Lower))) return false;
        }
        return true;
    }

    private bool Flat(Vector p0, Vector p1, Vector p2)
    {
        Vector v1 = p1 - p0, v2 = p2 - p1;
        double l1 = v1.Magnitude(), l2 = v2.Magnitude();
        if (l1 == 0.0 || l2 == 0.0) return true;
        return v1.Dot(v2) / (l1 * l2) > CosLimit;
    }
}
