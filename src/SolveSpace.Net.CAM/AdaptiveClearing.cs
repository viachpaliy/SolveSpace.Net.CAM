using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>How the tool gets to the first point of an <see cref="AdaptivePass"/>.</summary>
public enum AdaptiveLink
{
    /// <summary>Retract, then ramp down on a helix (see <see cref="AdaptivePass.HelixCentre"/>)
    /// into uncut material; with a helix radius of 0, a straight plunge.</summary>
    Helix,

    /// <summary>Retract, move over and plunge into an area already cleared at this depth.</summary>
    Plunge,

    /// <summary>A straight feed move at cutting depth through cleared area.</summary>
    Direct,
}

/// <summary>One cutting move sequence of an adaptive clearing layer.</summary>
/// <param name="Points">The points (z = 0; the layer height is applied in the toolpath).</param>
/// <param name="Link">How the tool gets to the first point.</param>
/// <param name="Closed">A closed ring (finishing pass): the tool returns to the first point.</param>
/// <param name="HelixCentre">Centre of the entry helix (<see cref="AdaptiveLink.Helix"/>);
/// the helix starts and ends at the first point.</param>
/// <param name="HelixRadius">Radius of the entry helix; 0 for a straight plunge.</param>
public sealed record AdaptivePass(IReadOnlyList<Vector> Points, AdaptiveLink Link, bool Closed = false,
                                  Vector HelixCentre = default, double HelixRadius = 0);

/// <summary>
/// Adaptive clearing (constant engagement, "dynamic milling") of a planar region with a
/// flat-bottom cutter: the tool keeps a nearly constant width of cut
/// (<see cref="Stepover"/>) instead of following offset rings, so it never buries itself in
/// a corner or a full-width slot (except on the entry helix and in channels just wide
/// enough for the tool).
/// </summary>
/// <remarks>
/// <para>The material still to cut is kept on a grid (<see cref="Resolution"/>). At every
/// step (<see cref="StepLength"/>) the tool tries headings from the cleared side round to
/// the material side and takes the one where the area removed per unit length equals the
/// stepover; near walls the tool centre is kept at <c>radius + allowance</c> from them.
/// When a pass runs out of material, the next one starts from the nearest earlier tool
/// position, reached through cleared area at depth where possible. Every separate area is
/// entered with a helix at its widest point. A final ring along the walls and islands
/// (<see cref="FinishingPass"/>) removes the scallops.</para>
/// <para>All depths use the same XY passes; every layer starts with the entry helixes.</para>
/// </remarks>
/// <example>
/// <code>
/// var ac = new AdaptiveClearing(region);   // SPolygon: outer contour(s) + islands
/// ac.SetCutter(new CylCutter(6, 20));
/// ac.Stepover = 1.0;                       // width of cut
/// ac.SetDepths(top: 0, bottom: -12, stepdown: 6);
/// ac.Run();
/// Toolpath tp = ac.GetPath();
/// </code>
/// </example>
public sealed class AdaptiveClearing
{
    private readonly SPolygon _region;
    private MillingCutter? _cutter;
    private List<double> _levels = new();
    private RegionDistanceField? _field;
    private List<AdaptivePass> _passes = new();
    private ProgressCallback? _progress;

    // material grid (cell centres at x0 + (i + 0.5) g)
    private double _g, _x0, _y0;
    private int _nx, _ny;
    private byte[] _state = Array.Empty<byte>();   // 0 not cuttable, 1 material, 2 cleared, 3 material (given up)
    private int[] _owner = Array.Empty<int>();     // area (component) that can cut the cell
    private int[] _matCount = Array.Empty<int>();  // material cells (state 1) per area
    private double _d0, _rIn, _step, _rate, _minCut, _lastHeading;
    private int _initialMaterial;

    private const byte NotCuttable = 0, Material = 1, Cleared = 2, GivenUp = 3;
    private const double ChordTolerance = 1e-3;

    /// <param name="region">The area to clear, in the XY plane (outer contours and islands,
    /// even–odd rule).</param>
    public AdaptiveClearing(SPolygon region) { _region = region; }

    /// <summary>Adaptive clearing of the area bounded by closed SolveSpace curves, made
    /// piecewise linear with <paramref name="chordTol"/> (0: the global
    /// <see cref="Tolerances.ChordTolMm"/>).</summary>
    /// <exception cref="ArgumentException">The curves do not form closed loops.</exception>
    public static AdaptiveClearing FromCurves(SBezierList curves, double chordTol = 0) =>
        new(Pocket.FromCurves(curves, chordTol).Region);

    // ---- settings --------------------------------------------------------------------

    /// <summary>The region.</summary>
    public SPolygon Region => _region;

    /// <summary>The cutter; only its radius is used (flat floor).</summary>
    public MillingCutter? Cutter => _cutter;

    /// <summary>Width of cut (radial engagement); by default 20 % of the cutter diameter.
    /// At most the cutter diameter.</summary>
    public double? Stepover { get; set; }

    /// <summary>Material left on the walls and islands.</summary>
    public double Allowance { get; set; }

    /// <summary>Climb milling for a clockwise spindle: material on the right of the
    /// direction of travel; the helixes run counter-clockwise (G3).</summary>
    public bool Climb { get; set; } = true;

    /// <summary>A final ring along the walls and islands.</summary>
    public bool FinishingPass { get; set; } = true;

    /// <summary>Grid spacing of the material model and the distance field; by default
    /// 1/12 of the cutter radius. At most a quarter of the radius.</summary>
    public double? Resolution { get; set; }

    /// <summary>Length of one tool move; by default a quarter of the cutter radius.</summary>
    public double? StepLength { get; set; }

    /// <summary>Radius of the entry helixes; by default half the cutter radius. Smaller
    /// where the area is narrower.</summary>
    public double? HelixRadius { get; set; }

    /// <summary>Ramp angle of the entry helixes in degrees.</summary>
    public double HelixRampAngle { get; set; } = 3.0;

    /// <summary>Top of the stock: the first helix starts here. Set by <see cref="SetDepths"/>.</summary>
    public double Top { get; set; }

    /// <summary>Longest link made at cutting depth (always through cleared area);
    /// <see langword="null"/>: no limit.</summary>
    public double? MaxLinkDistance { get; set; }

    /// <summary>Retract height.</summary>
    public double SafeHeight { get; set; } = 10.0;

    /// <summary>Rapid moves go down to this height above the previous depth (cleared
    /// area) before plunging or ramping at feed rate.</summary>
    public double RapidClearance { get; set; } = 1.0;

    /// <summary>Horizontal feed; <see langword="null"/> writes no F word.</summary>
    public double? Feed { get; set; }

    /// <summary>Plunge and ramp feed, by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    /// <summary>The depths (z of the tool tip) to clear, in order.</summary>
    public void SetLevels(IEnumerable<double> levels) => _levels = levels.ToList();

    /// <summary>Depths from just below <paramref name="top"/> down to
    /// <paramref name="bottom"/> every <paramref name="stepdown"/>; also sets <see cref="Top"/>.</summary>
    public void SetDepths(double top, double bottom, double stepdown)
    {
        _levels = CamOperations.ZLevels(top, bottom, stepdown);
        Top = top;
    }

    public IReadOnlyList<double> GetLevels() => _levels;

    /// <summary>Called with the material cells cut so far and the total; return
    /// <see langword="false"/> to cancel (<see cref="Run"/> then throws
    /// <see cref="OperationCanceledException"/>).</summary>
    public void SetProgressCallback(ProgressCallback? callback) => _progress = callback;

    // ---- results ---------------------------------------------------------------------

    /// <summary>The passes of one layer, in machining order (z = 0).</summary>
    public IReadOnlyList<AdaptivePass> GetPasses() => _passes;

    /// <summary>The distance field of the last run.</summary>
    public RegionDistanceField? GetField() => _field;

    /// <summary>Area the tool could reach but the adaptive passes left uncut (before the
    /// finishing pass), in units². Zero apart from slivers below about
    /// <see cref="Resolution"/>.</summary>
    public double RemainingArea
    {
        get
        {
            int n = 0;
            foreach (byte s in _state) if (s is Material or GivenUp) n++;
            return n * _g * _g;
        }
    }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Computes the passes.</summary>
    /// <exception cref="InvalidOperationException">No cutter or no depths.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An invalid setting.</exception>
    /// <exception cref="OperationCanceledException">Cancelled by the progress callback.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        if (_levels.Count == 0) throw new InvalidOperationException("SetDepths() or SetLevels() must be called before Run()");
        double r = _cutter.GetRadius();
        double stepover = Stepover ?? 0.4 * r;
        if (!(stepover > 0) || stepover > 2 * r + 1e-12)
            throw new ArgumentOutOfRangeException(nameof(Stepover), "stepover must be > 0 and at most the cutter diameter");
        if (Allowance < 0) throw new ArgumentOutOfRangeException(nameof(Allowance), "allowance must be >= 0");
        _g = Resolution ?? r / 12.0;
        if (!(_g > 0) || _g > r / 4 + 1e-12)
            throw new ArgumentOutOfRangeException(nameof(Resolution), "resolution must be > 0 and at most a quarter of the cutter radius");
        _step = StepLength ?? r / 4.0;
        if (!(_step > 0) || _step > r)
            throw new ArgumentOutOfRangeException(nameof(StepLength), "step length must be > 0 and at most the cutter radius");
        if (!(HelixRampAngle > 0 && HelixRampAngle < 90))
            throw new ArgumentOutOfRangeException(nameof(HelixRampAngle), "ramp angle must be between 0 and 90 degrees");

        _d0 = r + Allowance;
        // a cell counts as cut when all of it is inside the tool
        _rIn = r - _g * Math.Sqrt(0.5);
        _rate = stepover / (_g * _g);                 // cells per unit length of travel
        _minCut = Math.Max(1.0, 0.05 * _rate * _step);
        _field = new RegionDistanceField(_region, _g);
        _passes = new List<AdaptivePass>();
        BuildGrid(out List<(int cell, double dist)> best);
        if (best.Count > 0) Plan(best);
        if (FinishingPass) AddFinishing();
    }

    // ---- material grid -----------------------------------------------------------------

    /// <summary>Builds the material grid; returns, per area (connected set of reachable
    /// tool positions), its widest cell.</summary>
    private void BuildGrid(out List<(int cell, double dist)> best)
    {
        var edges = new List<(Point2d a, Point2d b)>();
        double xmin = double.PositiveInfinity, ymin = xmin, xmax = double.NegativeInfinity, ymax = xmax;
        foreach (SContour c in _region.L)
        {
            var pts = c.Points.Select(v => v.ProjectXy()).ToList();
            for (int k = 0; k < pts.Count; k++)
            {
                edges.Add((pts[k], pts[(k + 1) % pts.Count]));
                xmin = Math.Min(xmin, pts[k].X); xmax = Math.Max(xmax, pts[k].X);
                ymin = Math.Min(ymin, pts[k].Y); ymax = Math.Max(ymax, pts[k].Y);
            }
        }
        if (edges.Count == 0) { best = new(); _state = Array.Empty<byte>(); return; }
        _x0 = xmin - _g;
        _y0 = ymin - _g;
        _nx = (int)Math.Ceiling((xmax - xmin) / _g) + 2;
        _ny = (int)Math.Ceiling((ymax - ymin) / _g) + 2;
        if ((long)_nx * _ny > 40_000_000)
            throw new ArgumentOutOfRangeException(nameof(Resolution), "resolution too fine for the size of the region");
        int n = _nx * _ny;
        _state = new byte[n];
        _owner = new int[n];
        Array.Fill(_owner, -1);
        var reach = new bool[n];
        var dist = new double[n];

        // inside test by scanlines, distance to the walls for cells inside
        Parallel.For(0, _ny, j =>
        {
            double y = _y0 + (j + 0.5) * _g;
            var xs = new List<double>();
            foreach (var (a, b) in edges)
                if ((a.Y <= y) != (b.Y <= y))
                    xs.Add(a.X + (y - a.Y) / (b.Y - a.Y) * (b.X - a.X));
            xs.Sort();
            int next = 0;
            bool inside = false;
            for (int i = 0; i < _nx; i++)
            {
                double x = _x0 + (i + 0.5) * _g;
                while (next < xs.Count && xs[next] < x) { inside = !inside; next++; }
                if (!inside) continue;
                double d = _field!.Distance(new Point2d(x, y));
                dist[j * _nx + i] = d;
                reach[j * _nx + i] = d >= _d0;
            }
        });

        // areas: 8-connected reachable cells
        var comp = new int[n];
        Array.Fill(comp, -1);
        best = new List<(int, double)>();
        var queue = new Queue<int>();
        for (int s = 0; s < n; s++)
        {
            if (!reach[s] || comp[s] >= 0) continue;
            int id = best.Count;
            best.Add((s, dist[s]));
            comp[s] = id;
            queue.Enqueue(s);
            while (queue.Count > 0)
            {
                int c = queue.Dequeue();
                if (dist[c] > best[id].dist) best[id] = (c, dist[c]);
                int ci = c % _nx, cj = c / _nx;
                for (int dj = -1; dj <= 1; dj++)
                    for (int di = -1; di <= 1; di++)
                    {
                        int i = ci + di, j = cj + dj;
                        if (i < 0 || j < 0 || i >= _nx || j >= _ny) continue;
                        int k = j * _nx + i;
                        if (reach[k] && comp[k] < 0) { comp[k] = id; queue.Enqueue(k); }
                    }
            }
        }

        // material: cells inside the tool at some reachable cell centre. Reachable cells
        // count themselves; only cells near the edge of the reachable set can add others.
        var disc = new List<(int di, int dj)>();
        int m = (int)Math.Ceiling(_rIn / _g);
        for (int dj = -m; dj <= m; dj++)
            for (int di = -m; di <= m; di++)
                if ((di * di + dj * dj) * _g * _g <= _rIn * _rIn) disc.Add((di, dj));
        for (int c = 0; c < n; c++)
        {
            if (!reach[c]) continue;
            Claim(c, comp[c]);
            if (dist[c] >= _d0 + _rIn + _g) continue;
            int ci = c % _nx, cj = c / _nx;
            foreach (var (di, dj) in disc)
            {
                int i = ci + di, j = cj + dj;
                if (i >= 0 && j >= 0 && i < _nx && j < _ny) Claim(j * _nx + i, comp[c]);
            }
        }
        _matCount = new int[best.Count];
        for (int c = 0; c < n; c++)
            if (_state[c] == Material) _matCount[_owner[c]]++;
        _initialMaterial = _matCount.Sum();
    }

    private void Claim(int cell, int comp)
    {
        if (_state[cell] != NotCuttable) return;
        _state[cell] = Material;
        _owner[cell] = comp;
    }

    private Point2d CellCentre(int c) => new(_x0 + (c % _nx + 0.5) * _g, _y0 + (c / _nx + 0.5) * _g);

    /// <summary>Counts (and with <paramref name="clear"/> removes) the material within
    /// <paramref name="rad"/> of the segment <paramref name="a"/>–<paramref name="b"/>.</summary>
    private int Sweep(Point2d a, Point2d b, double rad, bool clear)
    {
        int i0 = Math.Max(0, (int)Math.Floor((Math.Min(a.X, b.X) - rad - _x0) / _g));
        int i1 = Math.Min(_nx - 1, (int)Math.Floor((Math.Max(a.X, b.X) + rad - _x0) / _g));
        int j0 = Math.Max(0, (int)Math.Floor((Math.Min(a.Y, b.Y) - rad - _y0) / _g));
        int j1 = Math.Min(_ny - 1, (int)Math.Floor((Math.Max(a.Y, b.Y) + rad - _y0) / _g));
        double dx = b.X - a.X, dy = b.Y - a.Y, dd = dx * dx + dy * dy, r2 = rad * rad;
        int count = 0;
        for (int j = j0; j <= j1; j++)
        {
            double cy = _y0 + (j + 0.5) * _g;
            int row = j * _nx;
            for (int i = i0; i <= i1; i++)
            {
                byte s = _state[row + i];
                if (s != Material && s != GivenUp) continue;
                double cx = _x0 + (i + 0.5) * _g;
                double t = dd > 0 ? Math.Clamp(((cx - a.X) * dx + (cy - a.Y) * dy) / dd, 0, 1) : 0;
                double ex = a.X + t * dx - cx, ey = a.Y + t * dy - cy;
                if (ex * ex + ey * ey > r2) continue;
                count++;
                if (!clear) continue;
                if (s == Material) _matCount[_owner[row + i]]--;
                _state[row + i] = Cleared;
            }
        }
        return count;
    }

    // ---- tool positions ------------------------------------------------------------------

    /// <summary><paramref name="q"/> if it keeps the tool off the walls, else <paramref name="q"/>
    /// pushed out to just beyond <c>radius + allowance</c>; null if that fails.</summary>
    private Point2d? Reach(Point2d q) => _field!.PushOut(q, _d0, ChordTolerance);

    /// <summary>The move <paramref name="a"/>→<paramref name="b"/> as a polyline that keeps the
    /// tool off the walls (chords round convex corners are split); null if that fails.</summary>
    private List<Point2d>? SafeMove(Point2d a, Point2d b, int depth = 0)
    {
        if (_field!.SegmentClear(a, b, _d0 - 1e-7)) return new List<Point2d> { b };
        if (depth > 10) return null;
        Point2d? m = Reach((a + b) * 0.5);
        if (m is not Point2d mid) return null;
        List<Point2d>? first = SafeMove(a, mid, depth + 1);
        List<Point2d>? second = first is null ? null : SafeMove(mid, b, depth + 1);
        if (second is null) return null;
        first!.AddRange(second);
        return first;
    }

    private readonly record struct Candidate(bool Ok, Point2d Q, double Length, int Count)
    {
        public double Rate => Ok ? Count / Length : 0;
    }

    private Candidate Try(Point2d p, double angle)
    {
        Point2d? r = Reach(p + new Point2d(Math.Cos(angle), Math.Sin(angle)) * _step);
        if (r is not Point2d q) return default;
        double len = p.DistanceTo(q);
        if (len < 0.25 * _step) return default;
        return new Candidate(true, q, len, Sweep(p, q, _rIn, false));
    }

    /// <summary>
    /// The next tool position: the heading where the cut is as wide as the stepover, with
    /// the material on the milling side (right for climb). Of several such headings, the
    /// one nearest to <paramref name="heading"/>. Without one: if the material is thin all
    /// round, the heading that cuts most; if not, nothing (the pass ends), unless
    /// <paramref name="force"/>, which takes the heading nearest to the stepover.
    /// </summary>
    private Candidate NextStep(Point2d p, double heading, bool force = false)
    {
        const int n = 36;
        double sign = Climb ? -1 : 1;  // sweep order: from the free side to the material side
        double delta = 2 * Math.PI / n;
        var c = new Candidate[n];
        var angles = new double[n];
        bool anyAbove = false;
        for (int k = 0; k < n; k++)
        {
            angles[k] = heading + sign * k * delta;
            c[k] = Try(p, angles[k]);
            if (c[k].Ok && c[k].Rate >= _rate) anyAbove = true;
        }
        Candidate best = default;
        double bestTurn = double.PositiveInfinity;
        for (int k = 0; k < n; k++)
        {
            int k1 = (k + 1) % n;
            if (!c[k].Ok || !c[k1].Ok || c[k].Rate >= _rate || c[k1].Rate < _rate) continue;
            // bisect between the heading below the target and the one above it
            double lo = angles[k], hi = k1 == 0 ? angles[k] + sign * delta : angles[k1];
            Candidate cl = c[k], ch = c[k1];
            bool broken = false;
            for (int it = 0; it < 8; it++)
            {
                double mid = 0.5 * (lo + hi);
                Candidate cm = Try(p, mid);
                if (!cm.Ok) { broken = true; break; }
                if (cm.Rate < _rate) { lo = mid; cl = cm; } else { hi = mid; ch = cm; }
            }
            if (broken) continue;
            Candidate pick = Math.Abs(ch.Rate - _rate) <= Math.Abs(cl.Rate - _rate) ? ch : cl;
            if (pick.Count < _minCut) pick = ch;
            if (pick.Count < _minCut) continue;
            double turn = Math.Abs(Math.IEEERemainder(Math.Atan2(pick.Q.Y - p.Y, pick.Q.X - p.X) - heading, 2 * Math.PI));
            if (turn < bestTurn) { bestTurn = turn; best = pick; }
        }
        if (best.Ok) return best;
        if (anyAbove && !force) return default;
        // thin material all round: the most material; forced: the nearest to the target
        for (int k = 0; k < n; k++)
        {
            if (!c[k].Ok) continue;
            if (anyAbove)
            {
                if (!best.Ok || Math.Abs(c[k].Rate - _rate) < Math.Abs(best.Rate - _rate)) best = c[k];
            }
            else if (!best.Ok || c[k].Count > best.Count)
            {
                best = c[k];
            }
        }
        return best.Ok && best.Count >= _minCut ? best : default;
    }

    // ---- planning --------------------------------------------------------------------

    private void Plan(List<(int cell, double dist)> best)
    {
        var visited = new List<Point2d>[best.Count];
        for (int k = 0; k < visited.Length; k++) visited[k] = new List<Point2d>();
        Point2d? pos = null;
        int comp = -1;
        int guard = 0;
        while (guard++ < 1_000_000)
        {
            ReportProgress();
            if (comp < 0 || _matCount[comp] <= 0)
            {
                comp = NextArea(best, pos);
                if (comp < 0) break;
                pos = Enter(best[comp], visited[comp]);
                continue;
            }

            // the nearest earlier tool position from which the cut can go on
            Point2d here = pos!.Value;
            double heading0 = _lastHeading;
            var pts = new List<Point2d>();
            int cut = 0;
            bool direct = false;
            // the nearest start that can go on cleanly; among the next few, one reachable at
            // depth is preferred to a retract
            Point2d? chosen = null;
            List<Point2d>? linkPath = null;
            double chosenHeading = 0;
            int valid = 0;
            foreach (Point2d v in StartCandidates(visited[comp], here))
            {
                double h = Math.Atan2(v.Y - here.Y, v.X - here.X);
                if (v.DistanceTo(here) < 1e-9) h = heading0;
                if (!NextStep(v, h).Ok) continue;
                if (chosen is null) { chosen = v; chosenHeading = h; }
                if (LinkPath(here, v) is List<Point2d> lp) { chosen = v; chosenHeading = h; linkPath = lp; break; }
                if (++valid >= 24) break;
            }
            if (chosen is Point2d sv)
            {
                pts.Add(sv);
                cut = Cut(pts, sv, chosenHeading, false);
                if (cut == 0)
                {
                    // the step found from here could not be made: give the material up
                    int t = NearestMaterial(comp, sv);
                    if (t >= 0) GiveUp(CellCentre(t)); else _matCount[comp] = 0;
                    continue;
                }
                // the link's skim (cut before the pass, taken off after planning it: the
                // pass saw slightly more material than there is)
                if (linkPath is not null)
                {
                    ClearLink(here, linkPath);
                    pts.InsertRange(0, linkPath.SkipLast(1));
                    direct = true;
                }
            }
            if (pts.Count == 0)
            {
                // nowhere to go on cleanly: from the nearest earlier position to the nearest
                // material, accepting a wider cut for the first move
                int target = NearestMaterial(comp, here);
                if (target < 0) { _matCount[comp] = 0; continue; }
                Point2d m = CellCentre(target);
                Point2d start = visited[comp].MinBy(v => v.DistanceTo(m));
                linkPath = LinkPath(here, start);
                pts.Add(start);
                double heading = Math.Atan2(m.Y - start.Y, m.X - start.X);
                Point2d cur = start;
                int walk = (int)Math.Ceiling(start.DistanceTo(m) / _step) + 2;
                for (int k = 0; k < walk; k++)
                {
                    Point2d? r = Reach(cur + new Point2d(Math.Cos(heading), Math.Sin(heading)) * _step);
                    if (r is not Point2d q || cur.DistanceTo(q) < 0.25 * _step || Sweep(cur, q, _rIn, false) > 0) break;
                    List<Point2d>? move = SafeMove(cur, q);
                    if (move is null) break;
                    pts.AddRange(move);
                    cur = q;
                }
                cut = Cut(pts, cur, heading, true);
                if (cut == 0)
                {
                    // nothing can be cut from here: give this bit up (keeps the loop finite)
                    GiveUp(m);
                    continue;
                }
                if (linkPath is not null)
                {
                    ClearLink(here, linkPath);
                    pts.InsertRange(0, linkPath.SkipLast(1));
                    direct = true;
                }
            }
            AdaptiveLink link = direct ? AdaptiveLink.Direct : AdaptiveLink.Plunge;
            _passes.Add(new AdaptivePass(pts.Select(p => p.ToVector(0)).ToList(), link));
            visited[comp].AddRange(pts);
            pos = pts[^1];
        }
    }

    /// <summary>Earlier tool positions next to material, nearest to <paramref name="here"/> first.</summary>
    private IEnumerable<Point2d> StartCandidates(List<Point2d> visited, Point2d here)
    {
        var order = Enumerable.Range(0, visited.Count).OrderBy(k => visited[k].DistanceTo(here)).ToList();
        Point2d? last = null;
        int tried = 0;
        foreach (int k in order)
        {
            Point2d v = visited[k];
            if (last is Point2d l && l.DistanceTo(v) < 0.5 * _step) continue;  // thin out neighbours
            if (Sweep(v, v, _rIn + _step, false) == 0) continue;
            last = v;
            if (++tried > 400) yield break;
            yield return v;
        }
    }

    /// <summary>The next area to enter: the one with material whose widest point is
    /// nearest; -1 if none is left.</summary>
    private int NextArea(List<(int cell, double dist)> best, Point2d? pos)
    {
        int pick = -1;
        double bd = double.PositiveInfinity;
        for (int k = 0; k < best.Count; k++)
        {
            if (_matCount[k] <= 0) continue;
            double d = pos is Point2d p ? p.DistanceTo(CellCentre(best[k].cell)) : -best[k].dist;
            if (d < bd) { bd = d; pick = k; }
        }
        return pick;
    }

    /// <summary>Helix entry at the widest point of an area, followed by the first pass.</summary>
    private Point2d Enter((int cell, double dist) widest, List<Point2d> visited)
    {
        Point2d c = CellCentre(widest.cell);
        double rh = Math.Max(0, Math.Min(HelixRadius ?? 0.5 * (_d0 - Allowance), widest.dist - _d0 - ChordTolerance));
        if (rh < 0.02 * _d0) rh = 0;
        Sweep(c, c, rh + _rIn, true);
        var h0 = new Point2d(c.X + rh, c.Y);
        var pts = new List<Point2d> { h0 };
        visited.Add(c);
        double heading = Climb ? Math.PI / 2 : -Math.PI / 2;  // tangent of the helix at h0
        Cut(pts, h0, heading, false);
        _passes.Add(new AdaptivePass(pts.Select(p => p.ToVector(0)).ToList(), AdaptiveLink.Helix,
                                     HelixCentre: c.ToVector(0), HelixRadius: rh));
        visited.AddRange(pts);
        return pts[^1];
    }

    /// <summary>Cuts with constant engagement from <paramref name="p"/>, appending the
    /// positions to <paramref name="pts"/>; returns the material cells removed.</summary>
    private int Cut(List<Point2d> pts, Point2d p, double heading, bool forceFirst)
    {
        int total = 0;
        for (int it = 0; it < 2_000_000; it++)
        {
            Candidate next = NextStep(p, heading, forceFirst && it == 0);
            if (!next.Ok) break;
            List<Point2d>? move = SafeMove(p, next.Q);
            if (move is null) break;
            Point2d a = p;
            int cut = 0;
            foreach (Point2d b in move) { cut += Sweep(a, b, _rIn, true); a = b; }
            if (cut == 0) break;
            total += cut;
            pts.AddRange(move);
            heading = Math.Atan2(next.Q.Y - p.Y, next.Q.X - p.X);
            _lastHeading = heading;
            p = next.Q;
            if ((it & 255) == 255) ReportProgress();
        }
        return total;
    }

    private int NearestMaterial(int comp, Point2d p)
    {
        int pick = -1;
        double bd = double.PositiveInfinity;
        for (int c = 0; c < _state.Length; c++)
        {
            if (_state[c] != Material || _owner[c] != comp) continue;
            Point2d q = CellCentre(c);
            double d = (q.X - p.X) * (q.X - p.X) + (q.Y - p.Y) * (q.Y - p.Y);
            if (d < bd) { bd = d; pick = c; }
        }
        return pick;
    }

    private void GiveUp(Point2d m)
    {
        double rad = 1.5 * _g;
        int i0 = Math.Max(0, (int)Math.Floor((m.X - rad - _x0) / _g)), i1 = Math.Min(_nx - 1, (int)Math.Floor((m.X + rad - _x0) / _g));
        int j0 = Math.Max(0, (int)Math.Floor((m.Y - rad - _y0) / _g)), j1 = Math.Min(_ny - 1, (int)Math.Floor((m.Y + rad - _y0) / _g));
        for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++)
            {
                int c = j * _nx + i;
                if (_state[c] != Material || CellCentre(c).DistanceTo(m) > rad) continue;
                _state[c] = GivenUp;
                _matCount[_owner[c]]--;
            }
    }

    /// <summary>A link at depth from <paramref name="a"/> to <paramref name="b"/>: short
    /// enough, straight or bent round convex corners to stay off the walls, and cutting at
    /// most a light skim (a quarter of the stepover). The points after <paramref name="a"/>
    /// (the last is <paramref name="b"/>), or null if the tool has to retract.</summary>
    private List<Point2d>? LinkPath(Point2d a, Point2d b)
    {
        double len = a.DistanceTo(b);
        if (len < 1e-9) return new List<Point2d> { b };
        if (MaxLinkDistance is double max && len > max) return null;
        List<Point2d>? path = SafeMove(a, b);
        if (path is null) return null;
        int skim = 0;
        Point2d p = a;
        foreach (Point2d q in path) { skim += Sweep(p, q, _rIn, false); p = q; }
        return skim <= Math.Max(_minCut, 0.25 * _rate * len) ? path : null;
    }

    /// <summary>Takes the material cut by a link off the model.</summary>
    private void ClearLink(Point2d a, List<Point2d> path)
    {
        foreach (Point2d q in path) { Sweep(a, q, _rIn, true); a = q; }
    }

    private void ReportProgress()
    {
        if (_progress is null) return;
        int left = _matCount.Sum(c => Math.Max(c, 0));
        if (!_progress(_initialMaterial - left, _initialMaterial))
            throw new OperationCanceledException("Adaptive clearing cancelled by the progress callback");
    }

    private void AddFinishing()
    {
        if (_d0 >= _field!.MaxDistance) return;
        var rings = OffsetRings.Oriented(_field, _d0, Climb, 1e-4).Select(r => r.Points).ToList();
        Vector? pos = _passes.Count > 0 ? _passes[^1].Points[^1] : null;
        while (rings.Count > 0)
        {
            int bi = 0;
            if (pos is Vector p)
                bi = Enumerable.Range(0, rings.Count).MinBy(k => rings[k].Min(q => VectorOps.XyDistance(q, p)));
            List<Vector> ring = pos is Vector p0 ? OffsetRings.RotateToNearest(rings[bi], p0) : rings[bi];
            rings.RemoveAt(bi);
            AdaptiveLink link = AdaptiveLink.Plunge;
            if (pos is Vector p1 && LinkPath(p1.ProjectXy(), ring[0].ProjectXy()) is List<Point2d> lp)
            {
                ClearLink(p1.ProjectXy(), lp);
                if (lp.Count > 1) _passes.Add(new AdaptivePass(lp.Select(q => q.ToVector(0)).ToList(), AdaptiveLink.Direct));
                link = AdaptiveLink.Direct;
            }
            _passes.Add(new AdaptivePass(ring, link, Closed: true));
            pos = ring[0];
        }
    }

    // ---- toolpath ----------------------------------------------------------------------

    /// <summary>The toolpath: every pass at every depth, with helical entries.</summary>
    public Toolpath GetPath()
    {
        var tp = new Toolpath();
        double? plunge = PlungeFeed ?? Feed;
        double above = Top;
        foreach (double z in _levels)
        {
            double approach = Math.Min(SafeHeight, above + RapidClearance);
            foreach (AdaptivePass pass in _passes)
            {
                Vector s = pass.Points[0].WithZ(z);
                if (pass.Link == AdaptiveLink.Direct && tp.Count > 0)
                {
                    tp.Add(ToolpathCommand.Linear(s, Feed));
                }
                else
                {
                    tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
                    tp.Add(ToolpathCommand.Rapid(s.X, s.Y));
                    tp.Add(ToolpathCommand.Rapid(z: approach));
                    if (pass.Link == AdaptiveLink.Helix && pass.HelixRadius > 0)
                        Ramps.Helix(tp, pass.HelixCentre, pass.Points[0], above, z, Climb, HelixRampAngle, plunge, Feed);
                    else
                        tp.Add(ToolpathCommand.Linear(s, plunge));
                }
                IEnumerable<Vector> seq = pass.Points.Skip(1);
                if (pass.Closed) seq = seq.Append(pass.Points[0]);
                foreach (Vector p in seq) tp.Add(ToolpathCommand.Linear(p.WithZ(z), Feed));
            }
            above = z;
        }
        if (tp.Count > 0) tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}
