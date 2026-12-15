using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>
/// Chamfering (and deburring) of the top edges of a 2.5D part with a V-bit
/// (<see cref="ConeCutter"/>): a bevel <see cref="Width"/> wide at the top, at the bit's
/// half angle from the vertical.
/// </summary>
/// <remarks>
/// <para>The flank of the cone forms the chamfer. So that the sharp tip does not cut, it runs
/// <see cref="TipClearance"/> (e) below the bottom of the chamfer: the tool centre then
/// follows the edges at the distance <c>e·tan α</c> on the free side, with the tip at
/// <c>Top − Width / tan α − e</c>. The cone touches the wall exactly at the bottom of the
/// chamfer and the top face at <see cref="Width"/> from the edge.</para>
/// <para>The paths are offsets at that distance from the exact distance field of the
/// region, so no part of the cone comes nearer to any edge than the chamfer: nothing below
/// the chamfer surface is cut. Round convex corners the chamfer turns as a cone; sharp
/// concave corners keep a little material that a cone cannot reach.</para>
/// <para>The region is the part's material (outer contours and holes, even–odd): the outer
/// edges are chamfered from outside and the holes from inside. With
/// <see cref="MaterialInside"/> false it is a pocket, chamfered round its top edge from
/// inside. Climb milling keeps the material on the right of the travel.</para>
/// </remarks>
/// <example>
/// <code>
/// var ch = new Chamfering(part);                   // SPolygon: part outline and holes
/// ch.SetCutter(new ConeCutter(6, Math.PI / 4));   // 90° V-bit: 45° chamfers
/// ch.Top = 0; ch.Width = 1;
/// ch.Feed = 800;
/// ch.Run();
/// Toolpath tp = ch.GetPath();
/// </code>
/// </example>
public sealed class Chamfering
{
    private readonly SPolygon _region;
    private ConeCutter? _cutter;
    private List<List<Vector>> _rings = new();
    private List<double> _tipZ = new();
    private double _offset;

    /// <param name="region">The part (or with <see cref="MaterialInside"/> false the pocket),
    /// in the XY plane; contours in any direction.</param>
    public Chamfering(SPolygon region) { _region = region; }

    /// <summary>Chamfering of the area bounded by closed SolveSpace curves, made piecewise
    /// linear with <paramref name="chordTol"/> (0: <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not form closed loops.</exception>
    public static Chamfering FromCurves(SBezierList curves, double chordTol = 0)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        var sbl = new SBezierList(curves.L.Select(c => c.Clone()));
        SBezierLoopSet sbls = SBezierLoopSet.From(sbl, new SPolygon(), chordTol, out bool allClosed, out SEdge? errorAt);
        if (!allClosed) throw new ArgumentException($"Curves do not form closed loops; open at {errorAt}.");
        return new Chamfering(sbls.MakePwl(chordTol));
    }

    // ---- settings --------------------------------------------------------------------

    public SPolygon Region => _region;

    public ConeCutter? Cutter => _cutter;

    /// <exception cref="ArgumentException">The cutter is not a <see cref="ConeCutter"/>.</exception>
    public void SetCutter(MillingCutter cutter) =>
        _cutter = cutter as ConeCutter ?? throw new ArgumentException("chamfering needs a ConeCutter (V-bit)", nameof(cutter));

    /// <summary>The region is material (a part); otherwise a pocket whose top edge is chamfered.</summary>
    public bool MaterialInside { get; set; } = true;

    /// <summary>Width of the chamfer on the top face (horizontally, from the edge).</summary>
    public double Width { get; set; }

    /// <summary>Height of the top face.</summary>
    public double Top { get; set; }

    /// <summary>How far the tip runs below the bottom of the chamfer; by default 0.5, at
    /// most half of what the cone allows.</summary>
    public double? TipClearance { get; set; }

    /// <summary>Number of passes; the chamfer grows to its full width in equal steps.</summary>
    public int Passes { get; set; } = 1;

    /// <summary>Climb milling for a clockwise spindle (material on the right).</summary>
    public bool Climb { get; set; } = true;

    /// <summary>Grid spacing of the distance field; by default from the offset and the size.</summary>
    public double? Resolution { get; set; }

    public double SafeHeight { get; set; } = 10.0;

    /// <summary>The tool rapids down to this much above <see cref="Top"/> before feeding down.</summary>
    public double RapidClearance { get; set; } = 1.0;

    public double? Feed { get; set; }

    /// <summary>Feed for going down; by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    // ---- results ---------------------------------------------------------------------

    /// <summary>Distance of the tool centre from the edges (after <see cref="Run"/>).</summary>
    public double CentreOffset => _offset;

    /// <summary>Depth of the chamfer below <see cref="Top"/>: <c>Width / tan α</c>.</summary>
    public double ChamferDepth => Width / Math.Tan(HalfAngle);

    public double HalfAngle => _cutter?.Angle ?? throw new InvalidOperationException("no cutter");

    /// <summary>The tool paths (z = 0) in cutting order, each a closed ring (the first point
    /// is not repeated).</summary>
    public IReadOnlyList<IReadOnlyList<Vector>> GetRings() => _rings;

    /// <summary>Tip height of each pass, the last forming the full chamfer.</summary>
    public IReadOnlyList<double> GetTipHeights() => _tipZ;

    // ---- run -------------------------------------------------------------------------

    /// <summary>Computes the paths.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        if (!(Width > 0)) throw new InvalidOperationException("Width must be > 0");
        if (Passes < 1) throw new InvalidOperationException("Passes must be >= 1");
        double tanA = Math.Tan(_cutter.Angle), R = _cutter.Radius;
        // the cone's radius at the top face is Width + e·tan α, at most the cutter radius
        double eMax = (R - Width) / tanA;
        if (!(eMax > 0)) throw new InvalidOperationException($"Width must be less than the cutter radius {R:G6}");
        double e = TipClearance ?? Math.Min(0.5, eMax / 2);
        if (!(e > 0)) throw new InvalidOperationException("TipClearance must be > 0");
        if (e > eMax + 1e-12) throw new InvalidOperationException($"TipClearance is more than the cone allows ({eMax:G6})");
        _offset = e * tanA;

        double xmin = double.PositiveInfinity, ymin = double.PositiveInfinity, xmax = double.NegativeInfinity, ymax = double.NegativeInfinity;
        foreach (SContour c in _region.L)
            foreach (Vector p in c.Points)
            {
                xmin = Math.Min(xmin, p.X); xmax = Math.Max(xmax, p.X);
                ymin = Math.Min(ymin, p.Y); ymax = Math.Max(ymax, p.Y);
            }
        if (double.IsInfinity(xmin)) throw new InvalidOperationException("the region is empty");
        double size = Math.Max(xmax - xmin, ymax - ymin);
        double h = Resolution ?? Math.Max(Math.Min(_offset / 2, size / 400), size / 4000);

        // the free side as a region: the part's complement inside a frame, or the pocket
        SPolygon free = _region;
        double margin = 0;
        if (MaterialInside)
        {
            margin = 4 * _offset + 4 * h;
            free = new SPolygon { Normal = Vector.UnitZ };
            foreach (SContour c in _region.L)
            {
                SContour cc = free.AddEmptyContour();
                foreach (Vector p in c.Points) cc.AddPoint(p.WithZ(0));
            }
            SContour box = free.AddEmptyContour();
            foreach (var (x, y) in new[] { (xmin - margin, ymin - margin), (xmax + margin, ymin - margin),
                                           (xmax + margin, ymax + margin), (xmin - margin, ymax + margin), (xmin - margin, ymin - margin) })
                box.AddPoint(new Vector(x, y, 0));
        }
        var field = new RegionDistanceField(free, h);
        var rings = new List<List<Vector>>();
        foreach ((List<Vector> ring, _) in OffsetRings.Oriented(field, _offset, Climb, 1e-5))
        {
            if (ring.Count < 3) continue;
            // rings along the frame are not edges of the part
            if (MaterialInside && ring.All(p => p.X < xmin - margin / 2 || p.X > xmax + margin / 2
                                             || p.Y < ymin - margin / 2 || p.Y > ymax + margin / 2))
                continue;
            rings.Add(ring);
        }

        // nearest first, from the origin
        var verts = rings.Select(r => r.Select(p => p.ProjectXy()).ToList()).ToList();
        _rings = PathOrdering.Greedy(verts, rings.Select(_ => true).ToList(), new Point2d(0, 0))
            .Select(o => OffsetRings.RotateToNearest(rings[o.item], rings[o.item][o.vertex])).ToList();

        _tipZ = Enumerable.Range(1, Passes).Select(k => Top - Width * k / Passes / tanA - e).ToList();
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    public Toolpath GetPath()
    {
        if (_tipZ.Count == 0) throw new InvalidOperationException("Run() must be called before GetPath()");
        double clear = Top + RapidClearance;
        double? plunge = PlungeFeed ?? Feed;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"chamfering: width {Width:0.###} at {HalfAngle * 180 / Math.PI:0.##} deg, {_rings.Count} edge loops, {Passes} passes")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;
        foreach (List<Vector> ring in _rings)
        {
            tp.Add(ToolpathCommand.Rapid(ring[0].X, ring[0].Y));
            if (first) tp.Add(ToolpathCommand.Rapid(z: clear));
            first = false;
            foreach (double z in _tipZ)
            {
                tp.Add(ToolpathCommand.Linear(ring[0].WithZ(z), plunge));
                for (int i = 1; i <= ring.Count; i++)
                    tp.Add(ToolpathCommand.Linear(ring[i % ring.Count].WithZ(z), i == 1 ? Feed : null));
            }
            tp.Add(ToolpathCommand.Rapid(z: clear));
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}
