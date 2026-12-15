using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>
/// The distance from the boundary of a planar region, sampled on a grid, and its level
/// curves: robust inward offsets of a region with any number of islands.
/// </summary>
/// <remarks>
/// <para>
/// SolveSpace's <see cref="SPolygon.Offset"/> offsets every vertex on its own and does not
/// remove self-intersections, so repeated inward offsets of a concave pocket go wrong. Here
/// the exact distance to the nearest boundary edge is computed at the nodes of a grid
/// (positive inside the region, negative outside), and each offset is extracted as a level
/// curve by marching squares, which handles rings that split, merge with island rings or
/// vanish. Every point of a level curve is then projected onto the exact offset curve, and
/// sharp corners where two offset lines meet are rebuilt, so the result does not depend on
/// the grid except for features smaller than the resolution.
/// </para>
/// <para>The region lies in the XY plane; contours follow the even–odd rule (outer
/// contours and holes in any direction). The field is read-only after construction.</para>
/// </remarks>
public sealed class RegionDistanceField
{
    private readonly Point2d[] _ea;   // edge start
    private readonly Point2d[] _ed;   // edge vector
    private readonly double[] _elen2;

    // bucket grid of edges, for nearest-edge queries
    private readonly double _bx0, _by0, _bs;
    private readonly int _bnx, _bny;
    private readonly int[][] _buckets;

    // node grid
    private readonly double _x0, _y0, _h;
    private readonly int _nx, _ny;
    private readonly double[] _f;

    /// <summary>The region; for a field <see cref="AroundPaths"/>, the paths as open contours.</summary>
    public SPolygon Region { get; }

    /// <summary>A field around open paths (see <see cref="AroundPaths"/>) rather than a region.</summary>
    public bool IsAroundPaths { get; }

    /// <summary>Grid spacing actually used.</summary>
    public double Resolution => _h;

    /// <summary>Largest field value on the grid: about the radius of the largest circle
    /// that fits in the region (around paths: the distance to the edge of the grid).</summary>
    public double MaxDistance { get; }

    /// <summary>Number of boundary edges.</summary>
    public int EdgeCount => _ea.Length;

    /// <param name="region">The region (in the XY plane).</param>
    /// <param name="resolution">Grid spacing; it is increased if the grid would have more
    /// than <paramref name="maxNodes"/> nodes.</param>
    /// <param name="maxNodes">Upper limit on the number of grid nodes.</param>
    /// <exception cref="ArgumentException">The region has no edges, or the resolution is not positive.</exception>
    public RegionDistanceField(SPolygon region, double resolution, int maxNodes = 20_000_000)
        : this(region, RegionEdges(region), resolution, maxNodes, -1) { }

    /// <summary>
    /// The distance to open (or closed) paths, for offsets on both sides of them: the
    /// level curve at <c>d</c> bounds the points within <c>d</c> of the paths (a slot of
    /// width 2d along a centre line). <see cref="Contours"/> then keeps its chords on the
    /// near side: no point of a contour is farther than the level from the paths.
    /// </summary>
    /// <param name="paths">Polylines in the XY plane (a closed one repeats its first point).</param>
    /// <param name="maxLevel">The largest level that will be asked for (sizes the grid).</param>
    /// <param name="resolution">Grid spacing (see the region constructor).</param>
    /// <param name="maxNodes">Upper limit on the number of grid nodes.</param>
    /// <exception cref="ArgumentException">No path has a segment, or an argument is not positive.</exception>
    public static RegionDistanceField AroundPaths(IEnumerable<IReadOnlyList<Vector>> paths, double maxLevel,
                                                  double resolution, int maxNodes = 20_000_000)
    {
        if (!(maxLevel > 0)) throw new ArgumentException("maxLevel must be > 0", nameof(maxLevel));
        var poly = new SPolygon { Normal = Vector.UnitZ };
        var edges = new List<(Point2d, Point2d)>();
        foreach (IReadOnlyList<Vector> path in paths)
        {
            SContour c = poly.AddEmptyContour();
            for (int i = 0; i < path.Count; i++)
            {
                c.AddPoint(path[i]);
                if (i == 0) continue;
                Point2d a = path[i - 1].ProjectXy(), d = path[i].ProjectXy() - a;
                if (d.MagSquared() >= 1e-24) edges.Add((a, d));
            }
        }
        return new RegionDistanceField(poly, edges, resolution, maxNodes, maxLevel);
    }

    private static List<(Point2d a, Point2d d)> RegionEdges(SPolygon region)
    {
        var edges = new List<(Point2d, Point2d)>();
        foreach (SContour c in region.L)
        {
            var pts = c.Points.Select(p => p.ProjectXy()).ToList();
            if (pts.Count < 2) continue;
            if (!pts[0].Equals(pts[^1], 1e-12)) pts.Add(pts[0]);
            for (int i = 0; i + 1 < pts.Count; i++)
            {
                Point2d d = pts[i + 1] - pts[i];
                if (d.MagSquared() < 1e-24) continue;
                edges.Add((pts[i], d));
            }
        }
        return edges;
    }

    // tubeLevel < 0: a region (signed field, one cell of margin); otherwise a field around
    // paths with a margin beyond that level
    private RegionDistanceField(SPolygon region, List<(Point2d a, Point2d d)> edges, double resolution,
                                int maxNodes, double tubeLevel)
    {
        if (!(resolution > 0)) throw new ArgumentException("resolution must be > 0", nameof(resolution));
        Region = region;
        IsAroundPaths = tubeLevel >= 0;
        if (edges.Count == 0) throw new ArgumentException("the region has no edges", nameof(region));
        _ea = edges.Select(e => e.a).ToArray();
        _ed = edges.Select(e => e.d).ToArray();
        _elen2 = _ed.Select(d => d.MagSquared()).ToArray();

        double xmin = double.PositiveInfinity, ymin = double.PositiveInfinity;
        double xmax = double.NegativeInfinity, ymax = double.NegativeInfinity;
        for (int e = 0; e < _ea.Length; e++)
        {
            foreach (Point2d p in new[] { _ea[e], _ea[e] + _ed[e] })
            {
                xmin = Math.Min(xmin, p.X); xmax = Math.Max(xmax, p.X);
                ymin = Math.Min(ymin, p.Y); ymax = Math.Max(ymax, p.Y);
            }
        }
        double w = xmax - xmin, hgt = ymax - ymin;

        // node grid: one cell of margin so that the border nodes are outside the region;
        // around paths, the border nodes are beyond the largest level
        double h = resolution;
        double margin(double hh) => IsAroundPaths ? tubeLevel + 2 * hh : hh;
        double nodes = ((w + 2 * margin(h)) / h + 1) * ((hgt + 2 * margin(h)) / h + 1);
        if (nodes > maxNodes) h *= Math.Sqrt(nodes / maxNodes);
        _h = h;
        _x0 = xmin - margin(h);
        _y0 = ymin - margin(h);
        _nx = (int)Math.Ceiling((w + 2 * margin(h)) / h) + 1;
        _ny = (int)Math.Ceiling((hgt + 2 * margin(h)) / h) + 1;

        // bucket grid covering the node grid
        double bs = Math.Max(Math.Sqrt(Math.Max(w * hgt, (w + hgt) * h) / _ea.Length) * 2.0, 2.0 * h);
        _bs = bs;
        _bx0 = _x0 - h;
        _by0 = _y0 - h;
        _bnx = Math.Max(1, (int)Math.Ceiling((_nx * h + 2 * h) / bs));
        _bny = Math.Max(1, (int)Math.Ceiling((_ny * h + 2 * h) / bs));
        var lists = new List<int>[_bnx * _bny];
        for (int e = 0; e < _ea.Length; e++)
        {
            Point2d a = _ea[e], b = _ea[e] + _ed[e];
            int i0 = BucketX(Math.Min(a.X, b.X)), i1 = BucketX(Math.Max(a.X, b.X));
            int j0 = BucketY(Math.Min(a.Y, b.Y)), j1 = BucketY(Math.Max(a.Y, b.Y));
            for (int j = j0; j <= j1; j++)
                for (int i = i0; i <= i1; i++)
                    (lists[j * _bnx + i] ??= new List<int>()).Add(e);
        }
        _buckets = lists.Select(l => l?.ToArray() ?? []).ToArray();

        // field values
        _f = new double[_nx * _ny];
        Parallel.For(0, _ny, j =>
        {
            double y = _y0 + j * _h;
            // crossings of the row with the edges (half-open in y), for the inside test
            var xs = new List<double>();
            for (int e = 0; e < _ea.Length; e++)
            {
                double ay = _ea[e].Y, by = ay + _ed[e].Y;
                if ((ay <= y) == (by <= y)) continue;
                xs.Add(_ea[e].X + (y - ay) / _ed[e].Y * _ed[e].X);
            }
            xs.Sort();
            int k = 0;
            for (int i = 0; i < _nx; i++)
            {
                double x = _x0 + i * _h;
                while (k < xs.Count && xs[k] < x) k++;
                double d = Distance(new Point2d(x, y), out _, out _);
                _f[j * _nx + i] = (k % 2 == 1 || IsAroundPaths) ? d : -d;
            }
        });
        MaxDistance = _f.Max();
    }

    private int BucketX(double x) => Math.Clamp((int)Math.Floor((x - _bx0) / _bs), 0, _bnx - 1);
    private int BucketY(double y) => Math.Clamp((int)Math.Floor((y - _by0) / _bs), 0, _bny - 1);

    private double EdgeDistance2(int e, Point2d p, out double t)
    {
        Point2d a = _ea[e], d = _ed[e];
        t = ((p.X - a.X) * d.X + (p.Y - a.Y) * d.Y) / _elen2[e];
        t = Math.Clamp(t, 0.0, 1.0);
        double qx = a.X + t * d.X - p.X, qy = a.Y + t * d.Y - p.Y;
        return qx * qx + qy * qy;
    }

    /// <summary>
    /// Exact (unsigned) distance from <paramref name="p"/> to the region boundary.
    /// </summary>
    /// <param name="p">The point.</param>
    /// <param name="edge">Index of the nearest edge.</param>
    /// <param name="t">Parameter of the nearest point on that edge, in [0, 1].</param>
    public double Distance(Point2d p, out int edge, out double t)
    {
        double best = double.PositiveInfinity;
        edge = -1;
        t = 0;
        double fx = (p.X - _bx0) / _bs, fy = (p.Y - _by0) / _bs;
        if (fx < 0 || fy < 0 || fx >= _bnx || fy >= _bny)
        {
            // outside the bucket grid: brute force
            for (int e = 0; e < _ea.Length; e++)
            {
                double d2 = EdgeDistance2(e, p, out double te);
                if (d2 < best) { best = d2; edge = e; t = te; }
            }
            return Math.Sqrt(best);
        }
        int ci = (int)fx, cj = (int)fy;
        int maxRing = Math.Max(Math.Max(ci, _bnx - 1 - ci), Math.Max(cj, _bny - 1 - cj));
        for (int k = 0; k <= maxRing; k++)
        {
            for (int j = cj - k; j <= cj + k; j++)
            {
                if (j < 0 || j >= _bny) continue;
                bool edgeRow = j == cj - k || j == cj + k;
                for (int i = ci - k; i <= ci + k; i += edgeRow ? 1 : 2 * k)
                {
                    if (i >= 0 && i < _bnx)
                    {
                        foreach (int e in _buckets[j * _bnx + i])
                        {
                            double d2 = EdgeDistance2(e, p, out double te);
                            if (d2 < best) { best = d2; edge = e; t = te; }
                        }
                    }
                    if (k == 0) break;
                }
            }
            // edges not seen yet are at least k bucket sizes away
            if (best <= Numeric.Square(k * _bs)) break;
        }
        return Math.Sqrt(best);
    }

    /// <summary>Exact distance from <paramref name="p"/> to the region boundary.</summary>
    public double Distance(Point2d p) => Distance(p, out _, out _);

    /// <summary>The point of the region boundary nearest to <paramref name="p"/>.</summary>
    public Point2d NearestPoint(Point2d p)
    {
        Distance(p, out int edge, out double t);
        return _ea[edge] + _ed[edge] * t;
    }

    /// <summary>Signed distance: positive inside the region (even–odd), negative outside.
    /// Around paths: the distance.</summary>
    public double SignedDistance(Point2d p)
    {
        if (IsAroundPaths) return Distance(p);
        int crossings = 0;
        for (int e = 0; e < _ea.Length; e++)
        {
            double ay = _ea[e].Y, by = ay + _ed[e].Y;
            if ((ay <= p.Y) == (by <= p.Y)) continue;
            if (_ea[e].X + (p.Y - ay) / _ed[e].Y * _ed[e].X < p.X) crossings++;
        }
        double d = Distance(p);
        return crossings % 2 == 1 ? d : -d;
    }

    /// <summary>
    /// True if a tool centre moving straight from <paramref name="a"/> to
    /// <paramref name="b"/> stays at least <paramref name="minDistance"/> (&gt; 0) from the
    /// boundary, i.e. never cuts into a wall. Both ends must be inside the region.
    /// </summary>
    public bool SegmentClear(Point2d a, Point2d b, double minDistance)
    {
        // exact: segment-to-edge distances for the edges in the buckets near the segment
        int i0 = BucketX(Math.Min(a.X, b.X) - minDistance), i1 = BucketX(Math.Max(a.X, b.X) + minDistance);
        int j0 = BucketY(Math.Min(a.Y, b.Y) - minDistance), j1 = BucketY(Math.Max(a.Y, b.Y) + minDistance);
        double m2 = minDistance * minDistance;
        for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++)
                foreach (int e in _buckets[j * _bnx + i])
                    if (SegmentEdgeDistance2(a, b, e) < m2) return false;
        return true;
    }

    /// <summary>Squared distance between the segment <paramref name="a"/>–<paramref name="b"/> and edge <paramref name="e"/>.</summary>
    private double SegmentEdgeDistance2(Point2d a, Point2d b, int e)
    {
        Point2d c = _ea[e], d = _ea[e] + _ed[e];
        static double Orient(Point2d p, Point2d q, Point2d r) => (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);
        double o1 = Orient(a, b, c), o2 = Orient(a, b, d), o3 = Orient(c, d, a), o4 = Orient(c, d, b);
        if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) return 0;
        static double PointSeg2(Point2d p, Point2d s, Point2d t)
        {
            double dx = t.X - s.X, dy = t.Y - s.Y, dd = dx * dx + dy * dy;
            double u = dd > 0 ? Math.Clamp(((p.X - s.X) * dx + (p.Y - s.Y) * dy) / dd, 0, 1) : 0;
            double ex = s.X + u * dx - p.X, ey = s.Y + u * dy - p.Y;
            return ex * ex + ey * ey;
        }
        return Math.Min(Math.Min(PointSeg2(a, c, d), PointSeg2(b, c, d)), Math.Min(PointSeg2(c, a, b), PointSeg2(d, a, b)));
    }

    // ---- level curves ----------------------------------------------------------------

    /// <summary>
    /// The offset curves at distance <paramref name="level"/> (&gt; 0) inside the region:
    /// closed loops (first point not repeated) at height <paramref name="z"/>, in no
    /// particular direction.
    /// </summary>
    /// <param name="level">The offset distance.</param>
    /// <param name="z">z of the points.</param>
    /// <param name="simplifyTolerance">Points closer than this to the line through their
    /// neighbours are removed (Ramer–Douglas–Peucker); 0 keeps all points.</param>
    /// <param name="chordTolerance">Largest deviation of a chord from a curved part (arc)
    /// of the offset curve.</param>
    /// <remarks>
    /// Straight parts and sharp corners lie exactly at <paramref name="level"/>. On curved
    /// parts the chords would come closer to the boundary than the curve, so their points
    /// are moved outwards by the chord deviation: no point of the polyline is closer to the
    /// boundary than <paramref name="level"/> (up to a second-order term, below 1e-9 for the
    /// defaults), and none is farther than <c>level + chordTolerance</c>.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="level"/> is not positive.</exception>
    public List<List<Vector>> Contours(double level, double z = 0.0, double simplifyTolerance = 1e-4,
                                       double chordTolerance = 1e-3)
    {
        if (!(level > 0)) throw new ArgumentOutOfRangeException(nameof(level), "level must be > 0");
        var result = new List<List<Vector>>();
        foreach (List<Point2d> raw in MarchingSquares(level))
        {
            List<(Point2d p, int edge, double t)> pts = Project(raw, level);
            List<Point2d> loop = AddCorners(pts, level);
            loop = Dedupe(loop);
            if (simplifyTolerance > 0) loop = SimplifyClosed(loop, simplifyTolerance);
            if (loop.Count < 3) continue;
            loop = Refine(loop, level, Math.Max(chordTolerance, 1e-7));
            if (!IsAroundPaths)
            {
                // around paths the chords of curved parts already lie on the near side
                loop = Lift(loop, level);
                loop = FixChords(loop, level, Math.Max(chordTolerance, 1e-7));
            }
            result.Add(loop.Select(p => p.ToVector(z)).ToList());
        }
        return result;
    }

    /// <summary>Projects <paramref name="p"/> onto the level set <paramref name="level"/>.</summary>
    private Point2d ProjectTo(Point2d p, double level)
    {
        Point2d start = p;
        for (int it = 0; it < 4; it++)
        {
            double d = Distance(p, out int edge, out double t);
            if (d < 1e-12) break;
            double err = level - d;
            if (Math.Abs(err) < 1e-13) break;
            Point2d q = _ea[edge] + _ed[edge] * t;
            Point2d np = p + (p - q).ScaledBy(err / d);
            if (np.DistanceTo(start) > 2 * _h) break;
            p = np;
        }
        return p;
    }

    /// <summary>Subdivides chords whose middle is more than <paramref name="tol"/> closer
    /// to the boundary than <paramref name="level"/>.</summary>
    private List<Point2d> Refine(List<Point2d> loop, double level, double tol)
    {
        var pts = new List<Point2d>(loop);
        for (int pass = 0; pass < 12; pass++)
        {
            var output = new List<Point2d>(pts.Count * 2);
            bool changed = false;
            for (int k = 0; k < pts.Count; k++)
            {
                Point2d a = pts[k], b = pts[(k + 1) % pts.Count];
                output.Add(a);
                Point2d m = (a + b) * 0.5;
                if (level - Distance(m) > tol && a.DistanceTo(b) > 1e-6)
                {
                    output.Add(ProjectTo(m, level));
                    changed = true;
                }
            }
            pts = output;
            if (!changed) break;
        }
        return pts;
    }

    /// <summary>Moves the end points of every chord that dips below the level (curved
    /// parts) outwards by its dip.</summary>
    private List<Point2d> Lift(List<Point2d> pts, double level)
    {
        // Lift the ends of chords that still dip below the level (a chord from a straight
        // part into an arc dips most away from its middle, so sample it), until none does.
        int n = pts.Count;
        var target = new double[n];
        for (int k = 0; k < n; k++) target[k] = level;
        for (int pass = 0; pass < 6; pass++)
        {
            bool any = false;
            var dip = new double[n];
            for (int k = 0; k < n; k++)
            {
                dip[k] = ChordDip(pts[k], pts[(k + 1) % n], level);
                if (dip[k] > 1e-10) any = true;
            }
            if (!any) break;
            for (int k = 0; k < n; k++)
            {
                double lift = Math.Max(dip[k], dip[(k - 1 + n) % n]);
                if (lift <= 1e-10) continue;
                target[k] += lift * 1.1 + 1e-10;
                // the level cannot always be raised (a channel exactly 2 x level wide): keep
                // a point only where it really got farther from the walls
                Point2d np = ProjectTo(pts[k], target[k]);
                if (Distance(np) > Distance(pts[k])) pts[k] = np;
            }
        }
        return pts;
    }

    /// <summary>
    /// Exact final check: a chord that still comes closer to the boundary than
    /// <paramref name="level"/> (e.g. at the cusp where a channel exactly 2 x level wide
    /// opens out) gets a point at its closest place, pushed out to the level.
    /// </summary>
    private List<Point2d> FixChords(List<Point2d> loop, double level, double lift)
    {
        var output = new List<Point2d>(loop.Count);
        for (int k = 0; k < loop.Count; k++)
        {
            output.Add(loop[k]);
            AddSafe(output, loop[k], loop[(k + 1) % loop.Count], level, lift, 0);
        }
        return output;
    }

    private void AddSafe(List<Point2d> output, Point2d a, Point2d b, double level, double lift, int depth)
    {
        if (depth > 12 || SegmentClear(a, b, level - 1e-9)) return;
        // the closest place on the chord
        Point2d worst = a;
        double wd = double.PositiveInfinity;
        for (int s = 1; s < 32; s++)
        {
            Point2d p = a + (b - a) * (s / 32.0);
            double d = Distance(p);
            if (d < wd) { wd = d; worst = p; }
        }
        if (PushOut(worst, level, lift) is not Point2d m || m.DistanceTo(a) < 1e-9 || m.DistanceTo(b) < 1e-9) return;
        AddSafe(output, a, m, level, lift, depth + 1);
        output.Add(m);
        AddSafe(output, m, b, level, lift, depth + 1);
    }

    /// <summary><paramref name="q"/> moved away from the nearest boundary point until it
    /// is at least <paramref name="level"/> from the boundary (aiming at level + lift);
    /// null if that fails.</summary>
    internal Point2d? PushOut(Point2d q, double level, double lift)
    {
        // where the free area is thinner than the lift (near a cusp), aim lower
        for (double l = lift; l >= 1e-10; l *= 0.1)
        {
            Point2d p = q;
            for (int it = 0; it < 16; it++)
            {
                double d = Distance(p, out int edge, out double t);
                if (d >= level) return p;
                if (d < 1e-12) return null;
                Point2d n = _ea[edge] + _ed[edge] * t;
                p = n + (p - n) * ((level + l) / d);
            }
        }
        return null;
    }

    /// <summary>The largest amount by which the chord <paramref name="a"/>–<paramref name="b"/>
    /// comes closer to the boundary than <paramref name="level"/>.</summary>
    private double ChordDip(Point2d a, Point2d b, double level)
    {
        const int samples = 16;
        double worst = 0;
        for (int s = 1; s < samples; s++)
        {
            Point2d p = a + (b - a).ScaledBy((double)s / samples);
            worst = Math.Max(worst, level - Distance(p));
        }
        return worst;
    }

    /// <summary>The offset curves at <paramref name="level"/> as a SolveSpace polygon in the
    /// plane z = <paramref name="z"/> (contours closed, normal +Z).</summary>
    public SPolygon OffsetPolygon(double level, double z = 0.0, double simplifyTolerance = 1e-4)
    {
        var poly = new SPolygon { Normal = Vector.UnitZ };
        foreach (List<Vector> loop in Contours(level, z, simplifyTolerance))
        {
            SContour c = poly.AddEmptyContour();
            foreach (Vector p in loop) c.AddPoint(p);
            c.AddPoint(loop[0]);
        }
        return poly;
    }

    private int Node(int i, int j) => j * _nx + i;

    private List<List<Point2d>> MarchingSquares(double level)
    {
        // crossing points on grid edges: key 2*node (horizontal edge to the right of the
        // node) or 2*node + 1 (vertical edge above the node)
        var adj = new Dictionary<long, (long a, long b)>();
        void Link(long k1, long k2)
        {
            Add(k1, k2);
            Add(k2, k1);
        }
        void Add(long k, long other)
        {
            if (adj.TryGetValue(k, out var v)) adj[k] = (v.a, other);
            else adj[k] = (other, -1);
        }

        for (int j = 0; j + 1 < _ny; j++)
        {
            for (int i = 0; i + 1 < _nx; i++)
            {
                double f0 = _f[Node(i, j)], f1 = _f[Node(i + 1, j)];
                double f2 = _f[Node(i + 1, j + 1)], f3 = _f[Node(i, j + 1)];
                int c = (f0 >= level ? 1 : 0) | (f1 >= level ? 2 : 0) | (f2 >= level ? 4 : 0) | (f3 >= level ? 8 : 0);
                if (c == 0 || c == 15) continue;
                long e0 = 2L * Node(i, j);          // bottom
                long e1 = 2L * Node(i + 1, j) + 1;  // right
                long e2 = 2L * Node(i, j + 1);      // top
                long e3 = 2L * Node(i, j) + 1;      // left
                bool center = (f0 + f1 + f2 + f3) / 4.0 >= level;
                switch (c)
                {
                    case 1: case 14: Link(e3, e0); break;
                    case 2: case 13: Link(e0, e1); break;
                    case 3: case 12: Link(e3, e1); break;
                    case 4: case 11: Link(e1, e2); break;
                    case 6: case 9: Link(e0, e2); break;
                    case 7: case 8: Link(e2, e3); break;
                    case 5:
                        if (center) { Link(e0, e1); Link(e2, e3); }
                        else { Link(e3, e0); Link(e1, e2); }
                        break;
                    case 10:
                        if (center) { Link(e3, e0); Link(e1, e2); }
                        else { Link(e0, e1); Link(e2, e3); }
                        break;
                }
            }
        }

        var loops = new List<List<Point2d>>();
        var visited = new HashSet<long>();
        foreach (long start in adj.Keys)
        {
            if (visited.Contains(start)) continue;
            var loop = new List<Point2d>();
            long prev = -1, cur = start;
            while (true)
            {
                visited.Add(cur);
                loop.Add(CrossingPoint(cur, level));
                var (a, b) = adj[cur];
                long next = a != prev ? a : b;
                if (next < 0 || next == start || visited.Contains(next)) break;
                prev = cur;
                cur = next;
            }
            if (loop.Count >= 3) loops.Add(loop);
        }
        return loops;
    }

    private Point2d CrossingPoint(long key, double level)
    {
        int node = (int)(key >> 1);
        int i = node % _nx, j = node / _nx;
        bool vertical = (key & 1) == 1;
        int other = vertical ? Node(i, j + 1) : Node(i + 1, j);
        double fa = _f[node], fb = _f[other];
        double t = fb != fa ? (level - fa) / (fb - fa) : 0.5;
        t = Math.Clamp(t, 0.0, 1.0);
        return vertical
            ? new Point2d(_x0 + i * _h, _y0 + (j + t) * _h)
            : new Point2d(_x0 + (i + t) * _h, _y0 + j * _h);
    }

    /// <summary>Moves every point onto the exact offset curve (Newton steps along the
    /// gradient of the distance) and records its nearest edge.</summary>
    private List<(Point2d p, int edge, double t)> Project(List<Point2d> raw, double level)
    {
        var output = new List<(Point2d, int, double)>(raw.Count);
        foreach (Point2d p0 in raw)
        {
            Point2d p = p0;
            int edge = -1;
            double t = 0;
            for (int it = 0; it < 3; it++)
            {
                double d = Distance(p, out edge, out t);
                if (d < 1e-12) break;
                Point2d q = _ea[edge] + _ed[edge] * t;    // nearest boundary point
                Point2d g = (p - q).ScaledBy(1.0 / d);    // gradient of the distance
                double err = level - d;
                if (Math.Abs(err) < 1e-12) break;
                Point2d np = p + g * err;
                if (np.DistanceTo(p0) > 2 * _h) break;    // do not wander off (medial axis)
                p = np;
            }
            Distance(p, out edge, out t);
            output.Add((p, edge, t));
        }
        return output;
    }

    /// <summary>
    /// Where consecutive points lie on the offsets of two different edges (nearest points
    /// inside those edges), the offset curve has a corner at the intersection of the two
    /// offset lines; the grid cuts it off, so it is inserted.
    /// </summary>
    private List<Point2d> AddCorners(List<(Point2d p, int edge, double t)> pts, double level)
    {
        var output = new List<Point2d>(pts.Count + 8);
        int n = pts.Count;
        const double tEps = 1e-9;
        for (int k = 0; k < n; k++)
        {
            var (p, ei, ti) = pts[k];
            var (q, ej, tj) = pts[(k + 1) % n];
            output.Add(p);
            if (ei == ej || ei < 0 || ej < 0) continue;
            if (ti <= tEps || ti >= 1 - tEps || tj <= tEps || tj >= 1 - tEps) continue;
            Point2d di = _ed[ei], dj = _ed[ej];
            double den = di.X * dj.Y - di.Y * dj.X;
            if (Math.Abs(den) < 1e-12 * Math.Sqrt(_elen2[ei] * _elen2[ej])) continue;
            // p + s*di = q + u*dj
            Point2d w = q - p;
            double s = (w.X * dj.Y - w.Y * dj.X) / den;
            Point2d c = p + di * s;
            // the grid cuts the tip of an acute corner off by about h / (2 tan(angle / 2)), so
            // no tight distance limit: the detour p -> c -> q must run along the level curve
            if (c.DistanceTo(p) > 50 * _h || c.DistanceTo(q) > 50 * _h) continue;
            double tol = 1e-7 * (1 + level);
            if (Math.Abs(Distance(c) - level) > tol) continue;
            if (Math.Abs(Distance((p + c) * 0.5) - level) > tol || Math.Abs(Distance((c + q) * 0.5) - level) > tol) continue;
            output.Add(c);
        }
        return output;
    }

    private static List<Point2d> Dedupe(List<Point2d> loop)
    {
        var output = new List<Point2d>(loop.Count);
        foreach (Point2d p in loop)
        {
            if (output.Count == 0 || output[^1].DistanceTo(p) > 1e-9) output.Add(p);
        }
        while (output.Count > 1 && output[0].DistanceTo(output[^1]) <= 1e-9) output.RemoveAt(output.Count - 1);
        return output;
    }

    /// <summary>Ramer–Douglas–Peucker on a closed loop.</summary>
    private static List<Point2d> SimplifyClosed(List<Point2d> loop, double tol)
    {
        int n = loop.Count;
        if (n < 4) return loop;
        // split at point 0 and the point farthest from it
        int far = 0;
        double best = -1;
        for (int k = 1; k < n; k++)
        {
            double d = loop[k].DistanceTo(loop[0]);
            if (d > best) { best = d; far = k; }
        }
        var keep = new bool[n];
        keep[0] = keep[far] = true;
        var closed = new List<Point2d>(loop) { loop[0] };
        Rdp(closed, 0, far, tol, keep);
        var keep2 = new bool[n + 1];
        Rdp(closed, far, n, tol, keep2);
        for (int k = 0; k < n; k++) keep[k] |= keep2[k];
        var output = new List<Point2d>();
        for (int k = 0; k < n; k++) if (keep[k]) output.Add(loop[k]);
        return output;
    }

    private static void Rdp(List<Point2d> pts, int i0, int i1, double tol, bool[] keep)
    {
        var stack = new Stack<(int, int)>();
        stack.Push((i0, i1));
        while (stack.Count > 0)
        {
            var (a, b) = stack.Pop();
            if (b - a < 2) continue;
            Point2d pa = pts[a], d = pts[b] - pts[a];
            int idx = -1;
            double best = tol;
            for (int k = a + 1; k < b; k++)
            {
                double dist = d.MagSquared() < 1e-24 ? pts[k].DistanceTo(pa) : pts[k].DistanceToLine(pa, d, true);
                if (dist > best) { best = dist; idx = k; }
            }
            if (idx < 0) continue;
            keep[idx] = true;
            stack.Push((a, idx));
            stack.Push((idx, b));
        }
    }

    // ---- medial axis ----------------------------------------------------------------

    /// <summary>
    /// An approximation of the medial axis of the region: the points with two nearest
    /// boundary points, as polylines (z = 0). It is found where the nearest boundary points
    /// of two neighbouring grid nodes are far apart and seen in directions more than
    /// <paramref name="minAngle"/> apart; branches to convex corners whose sides turn by less
    /// than that are left out. Branch ends near a convex corner are extended to the corner.
    /// </summary>
    /// <param name="minAngle">Smallest angle (radians) between the directions to the two
    /// nearest boundary points.</param>
    internal List<List<Point2d>> MedialAxis(double minAngle)
    {
        if (IsAroundPaths) throw new InvalidOperationException("only for regions");
        int n = _nx * _ny;
        var foot = new Point2d[n];
        var footEdge = new int[n];
        Parallel.For(0, _ny, (int j) =>
        {
            for (int i = 0; i < _nx; i++)
            {
                int k = j * _nx + i;
                if (_f[k] <= 0) { footEdge[k] = -1; continue; }
                Distance(NodePoint(i, j), out int e, out double t);
                footEdge[k] = e;
                foot[k] = _ea[e] + _ed[e] * t;
            }
        });
        double cosMin = Math.Cos(minAngle);

        // crossings on grid edges: key = 2·node + (0: to the right, 1: up)
        var pts = new List<Point2d>();
        var ptEdges = new List<(int e1, int e2)>();
        var crossing = new Dictionary<long, int>();
        int Cross(int a, int b, long key)
        {
            if (crossing.TryGetValue(key, out int idx)) return idx;
            idx = -1;
            if (footEdge[a] >= 0 && footEdge[b] >= 0)
            {
                Point2d pa = NodeOf(a), pb = NodeOf(b), na = foot[a], nb = foot[b];
                Point2d D = nb - na;
                Point2d ua = pa - na, ub = pb - nb;
                double la = ua.Magnitude(), lb = ub.Magnitude();
                if (D.Magnitude() > 1e-9 * (1 + _h) && la > 1e-12 && lb > 1e-12
                    && (ua.X * ub.X + ua.Y * ub.Y) / (la * lb) < cosMin)
                {
                    // the point of pa–pb equidistant from the two feet
                    Point2d dir = pb - pa;
                    double den = 2 * (dir.X * D.X + dir.Y * D.Y);
                    if (Math.Abs(den) > 1e-18)
                    {
                        double s = -(2 * (pa.X * D.X + pa.Y * D.Y) + na.MagSquared() - nb.MagSquared()) / den;
                        if (s > -0.25 && s < 1.25)
                        {
                            idx = pts.Count;
                            pts.Add(pa + dir * Math.Clamp(s, 0, 1));
                            ptEdges.Add((footEdge[a], footEdge[b]));
                        }
                    }
                }
            }
            crossing[key] = idx;
            return idx;
        }

        var adj = new List<List<int>>();
        void Link(int a, int b)
        {
            while (adj.Count < pts.Count) adj.Add(new List<int>());
            if (a == b || adj[a].Contains(b)) return;
            adj[a].Add(b); adj[b].Add(a);
        }
        var cell = new List<int>(4);
        for (int j = 0; j + 1 < _ny; j++)
        {
            for (int i = 0; i + 1 < _nx; i++)
            {
                int k00 = j * _nx + i, k10 = k00 + 1, k01 = k00 + _nx, k11 = k01 + 1;
                cell.Clear();
                foreach (int c in new[] { Cross(k00, k10, 2L * k00), Cross(k10, k11, 2L * k10 + 1),
                                          Cross(k01, k11, 2L * k01), Cross(k00, k01, 2L * k00 + 1) })
                    if (c >= 0) cell.Add(c);
                if (cell.Count == 2) Link(cell[0], cell[1]);
                else if (cell.Count > 2)
                {
                    Point2d m = default;
                    foreach (int c in cell) m += pts[c];
                    m = m * (1.0 / cell.Count);
                    int mi = pts.Count;
                    pts.Add(m);
                    ptEdges.Add((-1, -1));
                    foreach (int c in cell) Link(mi, c);
                }
            }
        }
        while (adj.Count < pts.Count) adj.Add(new List<int>());

        // chain the graph into polylines
        var lines = new List<List<Point2d>>();
        var used = new HashSet<long>();
        long Key(int a, int b) => a < b ? (long)a * pts.Count + b : (long)b * pts.Count + a;
        List<int> Walk(int from, int next)
        {
            var line = new List<int> { from };
            int prev = from, cur = next;
            used.Add(Key(prev, cur));
            while (true)
            {
                line.Add(cur);
                if (adj[cur].Count != 2) break;
                int nxt = adj[cur][0] == prev ? adj[cur][1] : adj[cur][0];
                if (!used.Add(Key(cur, nxt))) break;
                prev = cur; cur = nxt;
            }
            return line;
        }
        var chains = new List<List<int>>();
        for (int v = 0; v < pts.Count; v++)
            if (adj[v].Count != 2)
                foreach (int w in adj[v])
                    if (!used.Contains(Key(v, w))) chains.Add(Walk(v, w));
        for (int v = 0; v < pts.Count; v++)
            foreach (int w in adj[v])
                if (!used.Contains(Key(v, w))) chains.Add(Walk(v, w));

        foreach (List<int> ch in chains)
        {
            var line = ch.Select(c => pts[c]).ToList();
            // extend free ends that point at a convex corner
            if (adj[ch[0]].Count == 1 && CornerOf(ptEdges[ch[0]], line[0]) is Point2d c0) line.Insert(0, c0);
            if (adj[ch[^1]].Count == 1 && CornerOf(ptEdges[ch[^1]], line[^1]) is Point2d c1) line.Add(c1);
            lines.Add(line);
        }
        return lines;
    }


    private Point2d NodeOf(int k) => new(_x0 + (k % _nx) * _h, _y0 + (k / _nx) * _h);
    private Point2d NodePoint(int i, int j) => new(_x0 + i * _h, _y0 + j * _h);

    // the common vertex of two adjacent edges if it is within a few cells of p
    private Point2d? CornerOf((int e1, int e2) ee, Point2d p)
    {
        if (ee.e1 < 0 || ee.e2 < 0 || ee.e1 == ee.e2) return null;
        foreach ((int a, int b) in new[] { (ee.e1, ee.e2), (ee.e2, ee.e1) })
        {
            Point2d v = _ea[a] + _ed[a];
            if (v.DistanceTo(_ea[b]) < 1e-9 && v.DistanceTo(p) < 4 * _h) return v;
        }
        return null;
    }
}
