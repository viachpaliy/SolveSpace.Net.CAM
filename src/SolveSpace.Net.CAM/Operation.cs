namespace SolveSpace.CAM;

/// <summary>
/// Progress callback: <paramref name="done"/> of <paramref name="total"/> items are
/// finished. Return <see langword="false"/> to cancel the operation, which then throws
/// <see cref="OperationCanceledException"/>.
/// </summary>
public delegate bool ProgressCallback(int done, int total);

/// <summary>Common settings of all operations.</summary>
public abstract class Operation
{
    /// <summary>The model.</summary>
    public STLSurf? Surf { get; protected set; }

    /// <summary>The cutter.</summary>
    public MillingCutter? Cutter { get; protected set; }

    protected double Sampling = 0.1;
    protected double MinSampling = 0.01;
    protected double CosLimit = 0.999;
    protected int BucketSize = 1;
    protected int NCalls;
    protected ProgressCallback? Progress;

    /// <summary>Maximum number of threads used by batch operations; -1 (default) for all
    /// cores, 1 to run sequentially.</summary>
    public int MaxDegreeOfParallelism { get; set; } = -1;

    /// <summary>Sets the model and builds the search tree.</summary>
    public virtual void SetSTL(STLSurf surf)
    {
        Surf = surf;
        BuildTree();
    }

    /// <summary>Sets the model from anything <see cref="STLSurf.FromObject"/> accepts
    /// (an <c>SMesh</c>, <c>SShell</c>, <c>Solid</c>, STL file name, ...).</summary>
    public void SetSTL(object model) => SetSTL(STLSurf.FromObject(model));

    protected virtual void BuildTree() { }

    public virtual void SetCutter(MillingCutter cutter) => Cutter = cutter;

    /// <exception cref="ArgumentOutOfRangeException"><paramref name="s"/> is not positive.</exception>
    public void SetSampling(double s)
    {
        if (!(s > 0)) throw new ArgumentOutOfRangeException(nameof(s), "sampling must be > 0");
        Sampling = s;
    }

    public double GetSampling() => Sampling;

    /// <exception cref="ArgumentOutOfRangeException"><paramref name="s"/> is not positive.</exception>
    public void SetMinSampling(double s)
    {
        if (!(s > 0)) throw new ArgumentOutOfRangeException(nameof(s), "min sampling must be > 0");
        MinSampling = s;
    }

    public double GetMinSampling() => MinSampling;

    public void SetCosLimit(double lim) => CosLimit = lim;

    public void SetBucketSize(int s) => BucketSize = s;

    /// <summary>Sets the progress callback; see <see cref="ProgressCallback"/>.</summary>
    public virtual void SetProgressCallback(ProgressCallback? cb) => Progress = cb;

    /// <summary>Number of cutter-triangle tests in the last run.</summary>
    public int GetCalls() => NCalls;

    /// <exception cref="InvalidOperationException">The model or cutter is not set.</exception>
    protected void Check()
    {
        if (Surf is null) throw new InvalidOperationException("SetSTL() must be called before Run()");
        if (Cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
    }

    /// <summary>Reports progress; throws if the callback cancels.</summary>
    protected static void Report(ProgressCallback? cb, int done, int total)
    {
        if (cb is not null && !cb(done, total)) throw new OperationCanceledException("operation cancelled");
    }

    /// <summary>
    /// Runs <paramref name="body"/>(k) for k in [0, n) on several threads and returns the sum
    /// of its results. Progress is reported every <paramref name="reportEvery"/> items.
    /// </summary>
    protected int ParallelSum(int n, Func<int, int> body, int reportEvery)
    {
        int total = 0, done = 0, cancelled = 0;
        var gate = new object();
        var opts = new ParallelOptions { MaxDegreeOfParallelism = MaxDegreeOfParallelism };
        Parallel.For(0, n, opts, () => 0, (k, state, local) =>
        {
            local += body(k);
            int d = Interlocked.Increment(ref done);
            if (Progress is not null && d % reportEvery == 0)
            {
                lock (gate)
                {
                    if (Volatile.Read(ref cancelled) == 0 && !Progress(d, n))
                    {
                        cancelled = 1;
                        state.Stop();
                    }
                }
            }
            return local;
        }, local => Interlocked.Add(ref total, local));
        if (cancelled != 0) throw new OperationCanceledException("operation cancelled");
        return total;
    }
}
