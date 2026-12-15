using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>How the tool enters each contour of a <see cref="ContourMilling"/>.</summary>
public enum ContourEntry
{
    /// <summary>Down beside the contour on the free side, then onto it on a tangent arc (and
    /// off it the same way). Needs room on the free side: open or already cleared.</summary>
    LeadArc,

    /// <summary>Ramped down along the contour itself (at <see cref="ContourMilling.RampAngle"/>):
    /// for slots through solid material, such as cutting a part out of a sheet.</summary>
    Ramp,

    /// <summary>Straight down onto the contour.</summary>
    Plunge,
}

/// <summary>One tool path round a contour (after <see cref="ContourMilling.Run"/>).</summary>
/// <param name="Points">The closed path (z = 0; the first point is not repeated), starting in
/// the middle of its longest segment, in the cutting direction.</param>
/// <param name="Offset">Distance of the tool centre from the walls.</param>
/// <param name="Inner">The free side is inside the path (a hole or a pocket); otherwise it is
/// outside (round a part or an island).</param>
/// <param name="RadialPass">0 for the first (roughest) radial pass, up to the finishing one.</param>
public sealed record ContourPath(IReadOnlyList<Vector> Points, double Offset, bool Inner, int RadialPass);

/// <summary>
/// Contour milling (2.5D profiling): the tool follows the walls of a part at its radius
/// (plus <see cref="Allowance"/>), outside the part and inside its holes, or inside a pocket.
/// </summary>
/// <remarks>
/// <para>The paths are offsets from the exact distance field of the region: no point of a
/// path is nearer to a wall than its offset, sharp corners of the part are turned round on
/// arcs, and the tool goes as far into inside corners as its radius lets it.</para>
/// <para>Depths: from <see cref="Top"/> to <see cref="Bottom"/> in equal steps of at most
/// <see cref="StepDown"/>. <see cref="RadialPasses"/> step in to the final offset from
/// further out; <see cref="SpringPass"/> repeats the last one. Climb milling keeps the
/// material on the right. Holes (and the walls of a pocket) are cut before the outlines.</para>
/// <para>Tabs keep a cut-out part in the sheet: on every path, <see cref="TabCount"/>
/// stretches where the tool rises to <see cref="TabHeight"/> above <see cref="Bottom"/>,
/// leaving <see cref="TabWidth"/> of material.</para>
/// </remarks>
/// <example>
/// <code>
/// var cm = new ContourMilling(part);            // SPolygon: outline and holes
/// cm.SetCutter(new CylCutter(6, 20));
/// cm.Top = 0; cm.Bottom = -10; cm.StepDown = 2.5;
/// cm.Entry = ContourEntry.Ramp;                 // cutting the part out of a plate
/// cm.TabCount = 4; cm.TabHeight = 1;
/// cm.Feed = 800;
/// cm.Run();
/// Toolpath tp = cm.GetPath();
/// </code>
/// </example>
public sealed class ContourMilling
{
    private readonly SPolygon _region;
    private MillingCutter? _cutter;
    private RegionDistanceField? _field;
    private List<ContourPath> _paths = new();
    private List<double> _levels = new();

    /// <param name="region">The part's material (outline and holes, even–odd), or with
    /// <see cref="MaterialInside"/> false a pocket (outline and islands).</param>
    public ContourMilling(SPolygon region) { _region = region; }

    /// <summary>Contour milling of the area bounded by closed SolveSpace curves, made
    /// piecewise linear with <paramref name="chordTol"/> (0: <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not form closed loops.</exception>
    public static ContourMilling FromCurves(SBezierList curves, double chordTol = 0)
    {
        if (chordTol == 0) chordTol = Tolerances.ChordTolMm;
        var sbl = new SBezierList(curves.L.Select(c => c.Clone()));
        SBezierLoopSet sbls = SBezierLoopSet.From(sbl, new SPolygon(), chordTol, out bool allClosed, out SEdge? errorAt);
        if (!allClosed) throw new ArgumentException($"Curves do not form closed loops; open at {errorAt}.");
        return new ContourMilling(sbls.MakePwl(chordTol));
    }

    // ---- settings --------------------------------------------------------------------

    public SPolygon Region => _region;

    public MillingCutter? Cutter => _cutter;

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    /// <summary>The region is a part (cut round outside, holes from inside); otherwise a
    /// pocket (cut along its walls from inside, and round its islands).</summary>
    public bool MaterialInside { get; set; } = true;

    /// <summary>Material left on the walls.</summary>
    public double Allowance { get; set; }

    /// <summary>Number of radial passes, the last at the final offset.</summary>
    public int RadialPasses { get; set; } = 1;

    /// <summary>Distance between radial passes; by default half the cutter radius.</summary>
    public double? RadialStepover { get; set; }

    /// <summary>Repeat the final pass (for tool deflection).</summary>
    public bool SpringPass { get; set; }

    public double Top { get; set; }

    public double Bottom { get; set; }

    /// <summary>Largest depth per level; null: the full depth at once.</summary>
    public double? StepDown { get; set; }

    /// <summary>Climb milling for a clockwise spindle (material on the right).</summary>
    public bool Climb { get; set; } = true;

    public ContourEntry Entry { get; set; } = ContourEntry.LeadArc;

    /// <summary>Radius of the lead-in and lead-out arcs; by default the cutter radius. Made
    /// smaller where the arc would not fit on the free side.</summary>
    public double? LeadRadius { get; set; }

    /// <summary>With lead arcs, how far the tool goes on past its starting point before it
    /// leaves; by default half the cutter radius.</summary>
    public double? Overlap { get; set; }

    /// <summary>Angle of the ramp entry in degrees.</summary>
    public double RampAngle { get; set; } = 3.0;

    /// <summary>Cut every path at all depths before the next one; otherwise all paths at
    /// each depth.</summary>
    public bool DepthFirst { get; set; } = true;

    /// <summary>Number of holding tabs per path (0: none).</summary>
    public int TabCount { get; set; }

    /// <summary>Length of material each tab keeps; by default the cutter radius.</summary>
    public double? TabWidth { get; set; }

    /// <summary>Height of the tabs above <see cref="Bottom"/>.</summary>
    public double TabHeight { get; set; } = 1.0;

    /// <summary>Largest deviation of the path's chords from arcs; they bulge outwards.</summary>
    public double ChordTolerance { get; set; } = 0.002;

    /// <summary>Grid spacing of the distance field; by default from the cutter and the size.</summary>
    public double? Resolution { get; set; }

    public double SafeHeight { get; set; } = 10.0;

    /// <summary>The tool rapids down to this much above <see cref="Top"/> before feeding down.</summary>
    public double RapidClearance { get; set; } = 1.0;

    public double? Feed { get; set; }

    /// <summary>Feed for going down; by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>The paths in cutting order (after <see cref="Run"/>).</summary>
    public IReadOnlyList<ContourPath> GetPaths() => _paths;

    /// <summary>The depth levels, from the top down; the last is <see cref="Bottom"/>.</summary>
    public IReadOnlyList<double> GetLevels() => _levels;

    /// <summary>Computes the levels and the paths.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        double r = _cutter.Radius;
        if (!(Top > Bottom)) throw new InvalidOperationException("Top must be above Bottom");
        if (StepDown is double sd && !(sd > 0)) throw new InvalidOperationException("StepDown must be > 0");
        if (!(Allowance > -r)) throw new InvalidOperationException("Allowance must be > -radius");
        if (RadialPasses < 1) throw new InvalidOperationException("RadialPasses must be >= 1");
        double rs = RadialStepover ?? r / 2;
        if (RadialPasses > 1 && !(rs > 0 && rs <= 2 * r)) throw new InvalidOperationException("RadialStepover must be in (0, diameter]");
        if (Entry == ContourEntry.Ramp && !(RampAngle > 0 && RampAngle <= 90)) throw new InvalidOperationException("RampAngle must be in (0, 90]");
        if (TabCount < 0) throw new InvalidOperationException("TabCount must be >= 0");
        if (TabCount > 0 && !(TabHeight > 0 && TabHeight < Top - Bottom)) throw new InvalidOperationException("TabHeight must be in (0, Top - Bottom)");
        if (TabWidth is double tw && !(tw > 0)) throw new InvalidOperationException("TabWidth must be > 0");
        if (!(ChordTolerance > 0)) throw new InvalidOperationException("ChordTolerance must be > 0");

        int n = StepDown is double step ? Math.Max(1, (int)Math.Ceiling((Top - Bottom) / step - 1e-9)) : 1;
        _levels = Enumerable.Range(1, n).Select(k => k == n ? Bottom : Top - (Top - Bottom) * k / n).ToList();

        double final = r + Allowance;
        var offsets = Enumerable.Range(0, RadialPasses).Select(k => final + (RadialPasses - 1 - k) * rs).ToList();
        if (SpringPass) offsets.Add(final);
        double lead = LeadRadius ?? r;

        // the free side as a region
        double xmin = double.PositiveInfinity, ymin = double.PositiveInfinity, xmax = double.NegativeInfinity, ymax = double.NegativeInfinity;
        foreach (SContour c in _region.L)
            foreach (Vector p in c.Points)
            {
                xmin = Math.Min(xmin, p.X); xmax = Math.Max(xmax, p.X);
                ymin = Math.Min(ymin, p.Y); ymax = Math.Max(ymax, p.Y);
            }
        if (double.IsInfinity(xmin)) throw new InvalidOperationException("the region is empty");
        double size = Math.Max(xmax - xmin, ymax - ymin);
        double h = Resolution ?? Math.Max(Math.Min(r / 4, size / 400), size / 4000);
        SPolygon free = _region;
        double margin = 0;
        if (MaterialInside)
        {
            margin = 2 * (offsets.Max() + 2 * lead) + 4 * h;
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
        _field = new RegionDistanceField(free, h);

        var paths = new List<ContourPath>();
        var done = new Dictionary<double, List<(List<Vector>, bool)>>();
        for (int k = 0; k < offsets.Count; k++)
        {
            double off = offsets[k];
            if (!done.TryGetValue(off, out var rings))
            {
                rings = new List<(List<Vector>, bool)>();
                foreach ((List<Vector> ring, bool outer) in Oriented(off))
                {
                    if (ring.Count < 3) continue;
                    if (MaterialInside && ring.All(p => p.X < xmin - margin / 2 || p.X > xmax + margin / 2
                                                     || p.Y < ymin - margin / 2 || p.Y > ymax + margin / 2))
                        continue;   // along the frame
                    rings.Add((StartOnLongest(ring), outer));
                }
                done[off] = rings;
            }
            foreach (var (ring, outer) in rings) paths.Add(new ContourPath(ring, off, outer, k));
        }

        // holes first, then outlines; rough before finish; nearest first within each
        var ordered = new List<ContourPath>();
        Point2d pos = new(0, 0);
        foreach (var group in paths.GroupBy(p => (inner: p.Inner ? 0 : 1, p.RadialPass)).OrderBy(g => g.Key.inner).ThenBy(g => g.Key.RadialPass))
        {
            var list = group.ToList();
            var verts = list.Select(p => new List<Point2d> { p.Points[0].ProjectXy() }).ToList();
            foreach (var (item, _) in PathOrdering.Greedy(verts, list.Select(_ => false).ToList(), pos))
                ordered.Add(list[item]);
            if (ordered.Count > 0) pos = ordered[^1].Points[0].ProjectXy();
        }
        _paths = ordered;
    }

    private List<(List<Vector>, bool)> Oriented(double level)
    {
        var res = new List<(List<Vector>, bool)>();
        foreach (List<Vector> loop in _field!.Contours(level, 0.0, 1e-5, ChordTolerance))
        {
            if (loop.Count > 1 && VectorOps.XyDistance(loop[0], loop[^1]) < 1e-12) loop.RemoveAt(loop.Count - 1);
            // the side where the distance grows (the free side) at the longest segment
            int best = 0;
            double bl = -1;
            for (int i = 0; i < loop.Count; i++)
            {
                double l = VectorOps.XyDistance(loop[i], loop[(i + 1) % loop.Count]);
                if (l > bl) { bl = l; best = i; }
            }
            Point2d a = loop[best].ProjectXy(), b = loop[(best + 1) % loop.Count].ProjectXy(), m = (a + b) * 0.5;
            Point2d left = new Point2d(-(b - a).Y, (b - a).X).WithMagnitude(1);
            double dl = Math.Min(_field.Resolution * 0.25, bl * 0.25);
            bool freeLeft = _field.SignedDistance(m + left * dl) > _field.SignedDistance(m - left * dl);
            // climb: material on the right, i.e. the free side on the left
            if (freeLeft != Climb) loop.Reverse();
            bool ccw = ToolpathBuilder.IsCounterClockwise(loop);
            // free side inside the loop: on the left of a counter-clockwise loop
            res.Add((loop, Climb == ccw));
        }
        return res;
    }

    private static List<Vector> StartOnLongest(List<Vector> ring)
    {
        int best = 0;
        double bl = -1;
        for (int i = 0; i < ring.Count; i++)
        {
            double l = VectorOps.XyDistance(ring[i], ring[(i + 1) % ring.Count]);
            if (l > bl) { bl = l; best = i; }
        }
        Vector mid = (ring[best] + ring[(best + 1) % ring.Count]) * 0.5;
        var res = new List<Vector> { mid };
        for (int i = 1; i <= ring.Count; i++) res.Add(ring[(best + i) % ring.Count]);
        return res;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    public Toolpath GetPath()
    {
        if (_field is null || _cutter is null) throw new InvalidOperationException("Run() must be called before GetPath()");
        double r = _cutter.Radius;
        double clear = Top + RapidClearance;
        double? plunge = PlungeFeed ?? Feed;
        double tabZ = Bottom + TabHeight, tabLen = (TabWidth ?? r) + 2 * r;
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"contour milling: {_paths.Count} paths, {_levels.Count} levels, {Entry}{(TabCount > 0 ? $", {TabCount} tabs" : "")}")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;

        void Approach(Vector p, double z)
        {
            tp.Add(ToolpathCommand.Rapid(p.X, p.Y));
            if (first) tp.Add(ToolpathCommand.Rapid(z: clear));
            first = false;
            tp.Add(ToolpathCommand.Linear(p.WithZ(z), plunge));
        }

        var visits = DepthFirst
            ? _paths.SelectMany(p => _levels.Select((z, k) => (p, k))).ToList()
            : _levels.SelectMany((z, k) => _paths.Select(p => (p, k))).ToList();
        double rampSlope = Math.Tan(RampAngle * Math.PI / 180);
        Ring? cur = null;   // the ring being cut, kept while its levels follow each other
        ContourPath? curPath = null;
        double pos = 0;   // with a ramp: unwrapped arc length where the tool is
        foreach (var (path, k) in visits)
        {
            Ring ring = ReferenceEquals(path, curPath) ? cur! : new Ring(path.Points, TabCount, tabLen);
            double z = _levels[k];
            if (Entry == ContourEntry.Ramp)
            {
                bool continuing = ReferenceEquals(path, curPath) && DepthFirst && k > 0;
                double zFrom = k == 0 ? Top : _levels[k - 1];
                if (!continuing)
                {
                    pos = 0;
                    Approach(ring.At(0), zFrom);
                }
                double len = (zFrom - z) / rampSlope;
                Emit(tp, ring.Walk(pos, pos + len, zFrom, z, tabZ), Feed);
                Emit(tp, ring.Walk(pos + len, pos + len + ring.Length, z, z, tabZ), null);
                pos += len + ring.Length;
                bool lastOfPath = !DepthFirst || k == _levels.Count - 1;
                if (lastOfPath) tp.Add(ToolpathCommand.Rapid(z: clear));
            }
            else
            {
                // with lead arcs, the tool leaves at the middle of a segment (where a chord
                // of a curved path runs parallel to the wall)
                double over = Entry == ContourEntry.LeadArc ? ring.MidpointAtOrAfter(Overlap ?? r / 2) : 0;
                Vector p0 = ring.At(0);
                (Vector a, Vector c, bool ccw)? leadIn = Entry == ContourEntry.LeadArc ? Lead(ring, 0, path.Offset, true) : null;
                Approach(leadIn?.a ?? p0, z);
                if (leadIn is var (la, lc, lccw)) tp.Add(ToolpathCommand.Arc(la.WithZ(z), p0.WithZ(z), lc.WithZ(z), lccw, Feed));
                Emit(tp, ring.Walk(0, ring.Length + over, z, z, tabZ), leadIn is null ? Feed : null);
                if (Entry == ContourEntry.LeadArc && Lead(ring, ring.Length + over, path.Offset, false) is var (lb, oc, occw))
                    tp.Add(ToolpathCommand.Arc(ring.At(ring.Length + over).WithZ(z), lb.WithZ(z), oc.WithZ(z), occw, null));
                tp.Add(ToolpathCommand.Rapid(z: clear));
            }
            cur = ring;
            curPath = path;
        }
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }

    private static void Emit(Toolpath tp, List<Vector> pts, double? feed)
    {
        // the first point is where the tool already is
        for (int i = 1; i < pts.Count; i++)
        {
            tp.Add(ToolpathCommand.Linear(pts[i], feed));
            feed = null;
        }
    }

    // a quarter-circle lead arc tangent to the path at arc length s, on the free side;
    // smaller if it would come nearer to a wall than the path's offset; null if none fits
    private (Vector a, Vector c, bool ccw)? Lead(Ring ring, double s, double offset, bool into)
    {
        Vector p = ring.At(s);
        Point2d t = ring.Tangent(s);
        Point2d nrm = Climb ? new Point2d(-t.Y, t.X) : new Point2d(t.Y, -t.X);   // towards the free side
        double rad = LeadRadius ?? _cutter!.Radius;
        for (int attempt = 0; attempt < 6 && rad > 1e-6; attempt++, rad /= 2)
        {
            Point2d c = p.ProjectXy() + nrm * rad;
            Point2d a = c + t * (into ? -rad : rad);
            bool ok = true;
            for (int i = 0; i <= 32 && ok; i++)
            {
                // the quarter arc from a to p (or p to a), sampled
                double ang0 = Math.Atan2(a.Y - c.Y, a.X - c.X), ang1 = Math.Atan2(p.Y - c.Y, p.X - c.X);
                double d = ang1 - ang0;
                while (d > Math.PI) d -= 2 * Math.PI;
                while (d < -Math.PI) d += 2 * Math.PI;
                double ang = ang0 + d * i / 32;
                var q = new Point2d(c.X + rad * Math.Cos(ang), c.Y + rad * Math.Sin(ang));
                ok = q.DistanceTo(p.ProjectXy()) < 1e-9 || _field!.SignedDistance(q) >= offset - 1e-6;
            }
            if (!ok) continue;
            Point2d from = into ? a : p.ProjectXy(), to = into ? p.ProjectXy() : a;
            bool ccw = (from.X - c.X) * (to.Y - c.Y) - (from.Y - c.Y) * (to.X - c.X) > 0;
            return (a.ToVector(0), c.ToVector(0), ccw);
        }
        return null;
    }

    /// <summary>A closed path with arc-length access and tabs.</summary>
    private sealed class Ring
    {
        private readonly IReadOnlyList<Vector> _p;
        private readonly double[] _cum;
        private readonly List<(double a, double b)> _tabs = new();

        public Ring(IReadOnlyList<Vector> pts, int tabCount, double tabLen)
        {
            _p = pts;
            _cum = new double[pts.Count + 1];
            for (int i = 0; i < pts.Count; i++) _cum[i + 1] = _cum[i] + VectorOps.XyDistance(pts[i], pts[(i + 1) % pts.Count]);
            Length = _cum[^1];
            tabLen = Math.Min(tabLen, Length / Math.Max(1, tabCount) / 2);
            for (int i = 0; i < tabCount; i++)
            {
                double c = Length * (i + 0.5) / tabCount;
                _tabs.Add((c - tabLen / 2, c + tabLen / 2));
            }
        }

        public double Length { get; }

        /// <summary>The arc length of the middle of the first segment whose middle is at or
        /// after <paramref name="s"/> (0 ≤ s ≤ Length).</summary>
        public double MidpointAtOrAfter(double s)
        {
            for (int i = 0; i < _p.Count; i++)
            {
                double m = (_cum[i] + _cum[i + 1]) / 2;
                if (m >= s - 1e-12) return m;
            }
            return Length + (_cum[0] + _cum[1]) / 2;
        }

        public IReadOnlyList<(double a, double b)> Tabs => _tabs;

        private double Wrap(double s) => ((s % Length) + Length) % Length;

        private int Seg(double s)
        {
            int i = Array.BinarySearch(_cum, s);
            if (i < 0) i = ~i - 1;
            return Math.Clamp(i, 0, _p.Count - 1);
        }

        public Vector At(double s)
        {
            s = Wrap(s);
            int i = Seg(s);
            double len = _cum[i + 1] - _cum[i];
            double t = len > 0 ? (s - _cum[i]) / len : 0;
            return _p[i] + (_p[(i + 1) % _p.Count] - _p[i]) * t;
        }

        public Point2d Tangent(double s)
        {
            s = Wrap(s);
            int i = Seg(s);
            return (_p[(i + 1) % _p.Count] - _p[i]).ProjectXy().WithMagnitude(1);
        }

        private bool InTab(double s)
        {
            s = Wrap(s);
            foreach (var (a, b) in _tabs) if (s > a && s < b) return true;
            return false;
        }

        /// <summary>Points from s0 to s1 (unwrapped), z linear from z0 to z1, raised to
        /// <paramref name="tabZ"/> over the tabs (with vertical steps at their ends).</summary>
        public List<Vector> Walk(double s0, double s1, double z0, double z1, double tabZ)
        {
            double Z(double s, bool tab) { double z = s1 > s0 ? z0 + (z1 - z0) * (s - s0) / (s1 - s0) : z1; return tab ? Math.Max(z, tabZ) : z; }
            var breaks = new SortedSet<double>();
            int m0 = (int)Math.Floor(s0 / Length) - 1, m1 = (int)Math.Ceiling(s1 / Length) + 1;
            for (int m = m0; m <= m1; m++)
            {
                for (int i = 0; i < _p.Count; i++) breaks.Add(m * Length + _cum[i]);
                foreach (var (a, b) in _tabs) { breaks.Add(m * Length + a); breaks.Add(m * Length + b); }
            }
            var pts = new List<Vector> { At(s0).WithZ(Z(s0, InTab(s0 + 1e-9))) };
            foreach (double s in breaks)
            {
                if (s <= s0 + 1e-9 || s >= s1 - 1e-9) continue;
                Vector p = At(s);
                double zb = Z(s, InTab(s - 1e-9)), za = Z(s, InTab(s + 1e-9));
                pts.Add(p.WithZ(zb));
                if (Math.Abs(za - zb) > 1e-12) pts.Add(p.WithZ(za));
            }
            pts.Add(At(s1).WithZ(Z(s1, InTab(s1 - 1e-9))));
            return pts;
        }
    }
}
