using SolveSpace.Geometry;
using SolveSpace.Sketch;

namespace SolveSpace.CAM;

/// <summary>How the tool enters a <see cref="SlotMilling"/> slot at each depth.</summary>
public enum SlotEntry
{
    /// <summary>Back and forth along the centre line, down at <see cref="SlotMilling.RampAngle"/>.</summary>
    Ramp,

    /// <summary>Straight down at the start of the centre line.</summary>
    Plunge,
}

/// <summary>
/// Slot milling: conventional slotting along centre lines (lines and arcs, open or closed),
/// one centre pass per depth level, widened by side passes when the slot is wider than
/// the tool.
/// </summary>
/// <remarks>
/// <para>Every depth level starts with a pass along the centre line, entered by a ramp
/// (or a plunge); arcs stay G2/G3. If <see cref="Width"/> is more than the cutter diameter
/// the level goes on with passes round the centre line at growing distances (at most
/// <see cref="Stepover"/> apart), out to <c>Width/2 − r − Allowance − FinishAllowance</c>;
/// they are offsets from the exact distance to the centre line, with chords on the near
/// side, so nothing outside the slot is cut. With a <see cref="FinishAllowance"/> the walls
/// get a finishing pass at the end, at every <see cref="FinishStepDown"/>.</para>
/// <para>Climb milling keeps the walls on the right of the side passes. The tool moves
/// between passes at depth where the move stays inside the slot, and otherwise lifts.</para>
/// <para>For hard materials or deep slots in one pass, <see cref="TrochoidalSlot"/> keeps
/// the engagement low instead.</para>
/// </remarks>
/// <example>
/// <code>
/// var slot = SlotMilling.FromCurves(centreLine);   // or new SlotMilling(polylines)
/// slot.SetCutter(new CylCutter(8, 30));
/// slot.Width = 12; slot.Top = 0; slot.Bottom = -6; slot.StepDown = 2;
/// slot.FinishAllowance = 0.2;
/// slot.Feed = 600;
/// slot.Run();
/// Toolpath tp = slot.GetPath();
/// </code>
/// </example>
public sealed class SlotMilling
{
    private readonly List<EngravingChain> _input;
    private MillingCutter? _cutter;
    private List<Slot> _slots = new();
    private List<double> _levels = new();

    private sealed class Slot
    {
        public required EngravingChain Line;
        public required List<Vector> Flat;           // the centre line as a polyline
        public required RegionDistanceField? Field;  // distance to the centre line
        public List<(double rho, List<List<Vector>> rings)> Sides = new();
        public List<List<Vector>> Finish = new();
    }

    /// <param name="centreLines">Centre lines in the XY plane; one that repeats its first point is
    /// closed. Lines that meet end to end are joined.</param>
    public SlotMilling(IEnumerable<IReadOnlyList<Vector>> centreLines) { _input = new Engraving(centreLines).InputChains.ToList(); }

    private SlotMilling(List<EngravingChain> chains) { _input = chains; }

    /// <summary>Slots along SolveSpace curves; circular arcs stay arcs on the centre pass,
    /// other curves are flattened within <paramref name="chordTol"/> (0: <see cref="Tolerances.ChordTolMm"/>).</summary>
    public static SlotMilling FromCurves(SBezierList curves, double chordTol = 0) =>
        new(Engraving.FromCurves(curves, chordTol).InputChains.ToList());

    // ---- settings --------------------------------------------------------------------

    /// <summary>The centre lines (joined).</summary>
    public IReadOnlyList<EngravingChain> CentreLines => _input;

    public MillingCutter? Cutter => _cutter;

    public void SetCutter(MillingCutter cutter) => _cutter = cutter;

    /// <summary>Width of the slot; by default the cutter diameter.</summary>
    public double? Width { get; set; }

    /// <summary>Material left on the walls.</summary>
    public double Allowance { get; set; }

    /// <summary>Material the roughing passes leave for the finishing pass (0: none).</summary>
    public double FinishAllowance { get; set; }

    /// <summary>Largest depth per finishing pass; null: the full depth at once.</summary>
    public double? FinishStepDown { get; set; }

    /// <summary>Largest distance between side passes; by default the cutter radius. At most
    /// the cutter diameter.</summary>
    public double? Stepover { get; set; }

    public double Top { get; set; }

    public double Bottom { get; set; }

    /// <summary>Largest depth per level; null: the full depth at once.</summary>
    public double? StepDown { get; set; }

    public SlotEntry Entry { get; set; } = SlotEntry.Ramp;

    /// <summary>Angle of the ramp in degrees.</summary>
    public double RampAngle { get; set; } = 3.0;

    /// <summary>Climb milling for a clockwise spindle (walls on the right of the side passes).</summary>
    public bool Climb { get; set; } = true;

    /// <summary>Write the arcs of the centre pass as G2/G3.</summary>
    public bool UseArcs { get; set; } = true;

    /// <summary>Chord deviation for flattened curves and the side passes.</summary>
    public double ChordTolerance { get; set; } = 0.002;

    /// <summary>Grid spacing of the distance fields; by default from the cutter.</summary>
    public double? Resolution { get; set; }

    public Vector StartPoint { get; set; } = Vector.Zero;

    public double SafeHeight { get; set; } = 10.0;

    /// <summary>The tool rapids down to this much above <see cref="Top"/>.</summary>
    public double RapidClearance { get; set; } = 1.0;

    public double? Feed { get; set; }

    /// <summary>Feed for going down (plunges and ramps); by default <see cref="Feed"/>.</summary>
    public double? PlungeFeed { get; set; }

    // ---- results ---------------------------------------------------------------------

    /// <summary>The depth levels, from the top down.</summary>
    public IReadOnlyList<double> GetLevels() => _levels;

    /// <summary>The slots' centre lines in cutting order (after <see cref="Run"/>).</summary>
    public IReadOnlyList<EngravingChain> GetSlots() => _slots.Select(s => s.Line).ToList();

    /// <summary>Distances of the side passes from the centre line (the same for every slot).</summary>
    public IReadOnlyList<double> SideOffsets { get; private set; } = [];

    /// <summary>Distance of the finishing pass from the centre line, or null.</summary>
    public double? FinishOffset { get; private set; }

    /// <summary>The side passes of slot <paramref name="slot"/> at distance <paramref name="k"/>-th offset (z = 0).</summary>
    public IReadOnlyList<IReadOnlyList<Vector>> GetSidePasses(int slot, int k) => _slots[slot].Sides[k].rings;

    // ---- run -------------------------------------------------------------------------

    /// <summary>Computes the levels and passes.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings.</exception>
    public void Run()
    {
        if (_cutter is null) throw new InvalidOperationException("SetCutter() must be called before Run()");
        if (_input.Count == 0) throw new InvalidOperationException("no centre lines");
        double r = _cutter.Radius, w = Width ?? 2 * r;
        if (!(Top > Bottom)) throw new InvalidOperationException("Top must be above Bottom");
        if (StepDown is double sd && !(sd > 0)) throw new InvalidOperationException("StepDown must be > 0");
        if (FinishStepDown is double fsd && !(fsd > 0)) throw new InvalidOperationException("FinishStepDown must be > 0");
        if (!(Allowance >= 0 && FinishAllowance >= 0)) throw new InvalidOperationException("allowances must be >= 0");
        double rhoMax = w / 2 - r - Allowance;
        if (rhoMax < -1e-9) throw new InvalidOperationException("the slot is narrower than the cutter plus the allowance");
        if (FinishAllowance > 0 && rhoMax - FinishAllowance < -1e-9)
            throw new InvalidOperationException("no room for the finish allowance: the slot is too narrow");
        double s = Stepover ?? r;
        if (!(s > 0 && s <= 2 * r)) throw new InvalidOperationException("Stepover must be in (0, cutter diameter]");
        if (Entry == SlotEntry.Ramp && !(RampAngle > 0 && RampAngle <= 90)) throw new InvalidOperationException("RampAngle must be in (0, 90]");

        int n = StepDown is double step ? Math.Max(1, (int)Math.Ceiling((Top - Bottom) / step - 1e-9)) : 1;
        _levels = Enumerable.Range(1, n).Select(k => k == n ? Bottom : Top - (Top - Bottom) * k / n).ToList();

        double rough = Math.Max(0, rhoMax - FinishAllowance);
        var offsets = new List<double>();
        if (rough > 1e-6)
        {
            int m = (int)Math.Ceiling(rough / s - 1e-9);
            for (int k = 1; k <= m; k++) offsets.Add(rough * k / m);
        }
        SideOffsets = offsets;
        FinishOffset = FinishAllowance > 0 && rhoMax > 1e-6 ? rhoMax : null;

        _slots = new List<Slot>();
        foreach (EngravingChain line in Engraving.Order(_input, StartPoint.ProjectXy(), false))
        {
            List<Vector> flat = line.Points(ChordTolerance);
            var slot = new Slot { Line = line, Flat = flat, Field = null };
            if (offsets.Count > 0 || FinishOffset is not null)
            {
                double h = Resolution ?? Math.Max(Math.Min(r / 8, Math.Max(rhoMax, r) / 8), 1e-3);
                slot.Field = RegionDistanceField.AroundPaths([flat], rhoMax + r, h);
                foreach (double rho in offsets) slot.Sides.Add((rho, SideRings(slot.Field, rho)));
                if (FinishOffset is double fo) slot.Finish = SideRings(slot.Field, fo);
            }
            _slots.Add(slot);
        }
    }

    private List<List<Vector>> SideRings(RegionDistanceField f, double rho)
    {
        var rings = new List<List<Vector>>();
        foreach (List<Vector> loop in f.Contours(rho, 0.0, 1e-9, ChordTolerance))
        {
            if (loop.Count > 1 && VectorOps.XyDistance(loop[0], loop[^1]) < 1e-12) loop.RemoveAt(loop.Count - 1);
            if (loop.Count < 3) continue;
            // climb: the walls (outside the tube) on the right, the slot on the left
            if (TrochoidalSlot.SlotOnLeft(f, loop) != Climb) loop.Reverse();
            rings.Add(loop);
        }
        return rings;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The toolpath: tool tip positions.</summary>
    public Toolpath GetPath()
    {
        if (_cutter is null || _slots.Count == 0) throw new InvalidOperationException("Run() must be called before GetPath()");
        double clear = Top + RapidClearance;
        double? plunge = PlungeFeed ?? Feed;
        double slope = Math.Tan(RampAngle * Math.PI / 180);
        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"slot milling: {_slots.Count} slots, width {(Width ?? 2 * _cutter.Radius):0.###}, {_levels.Count} levels, {SideOffsets.Count} side passes")));
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        bool first = true;
        bool up = true;                 // the tool is at the clearance height
        Vector pos = Vector.Zero;       // where the tool is (z = 0)

        void GoUp()
        {
            if (!up) tp.Add(ToolpathCommand.Rapid(z: clear));
            up = true;
        }
        void RapidTo(Vector p)
        {
            GoUp();
            tp.Add(ToolpathCommand.Rapid(p.X, p.Y));
            if (first) tp.Add(ToolpathCommand.Rapid(z: clear));
            first = false;
            pos = p;
        }

        foreach (Slot slot in _slots)
        {
            double rhoMax = (Width ?? 2 * _cutter.Radius) / 2 - _cutter.Radius - Allowance;
            // moves at depth must stay within the slot
            bool Inside(Vector a, Vector b)
            {
                if (slot.Field is null) return VectorOps.XyDistance(a, b) < 1e-9;
                int k = Math.Max(1, (int)Math.Ceiling(VectorOps.XyDistance(a, b) / (slot.Field.Resolution / 2)));
                for (int i = 0; i <= k; i++)
                    if (slot.Field.Distance((a + (b - a) * ((double)i / k)).ProjectXy()) > rhoMax + 1e-9) return false;
                return true;
            }
            void Ring(List<Vector> ring0, double z, double zEntry)
            {
                List<Vector> ring = TrochoidalSlot.StartNearest(ring0, pos);
                if (!up && Inside(pos, ring[0])) tp.Add(ToolpathCommand.Linear(ring[0].WithZ(z), Feed));
                else
                {
                    RapidTo(ring[0]);
                    tp.Add(ToolpathCommand.Linear(ring[0].WithZ(zEntry), plunge));
                    tp.Add(ToolpathCommand.Linear(ring[0].WithZ(z), plunge));
                    up = false;
                }
                for (int i = 1; i <= ring.Count; i++) tp.Add(ToolpathCommand.Linear(ring[i % ring.Count].WithZ(z), i == 1 ? Feed : null));
                pos = ring[0];
            }

            for (int k = 0; k < _levels.Count; k++)
            {
                double z = _levels[k], zFrom = k == 0 ? Top : _levels[k - 1];
                // the centre pass
                EngravingChain line = slot.Line;
                RapidTo(line.Start);
                tp.Add(ToolpathCommand.Linear(line.Start.WithZ(zFrom), plunge));
                up = false;
                if (Entry == SlotEntry.Ramp)
                {
                    var flat = slot.Flat;
                    if (line.Closed && VectorOps.XyDistance(flat[0], flat[^1]) > 1e-9) flat = flat.Append(flat[0]).ToList();
                    bool f = true;
                    foreach (Vector p in RestMachining.Ramp(flat, zFrom, z, slope))
                    {
                        tp.Add(ToolpathCommand.Linear(p, f ? plunge : null));
                        f = false;
                    }
                }
                else tp.Add(ToolpathCommand.Linear(line.Start.WithZ(z), plunge));
                Vector cur = line.Start.WithZ(z);
                bool firstMove = true;
                foreach (EngravingMove mv in line.Moves)
                {
                    double? fd = firstMove ? Feed : null;
                    firstMove = false;
                    if (mv.Centre is Vector c && UseArcs) tp.Add(ToolpathCommand.Arc(cur, mv.End.WithZ(z), c.WithZ(z), mv.Ccw, fd));
                    else if (mv.Centre is Vector c2)
                    {
                        List<Vector> arc = EngravingChain.ArcPoints(cur.WithZ(0), mv, c2, ChordTolerance);
                        for (int i = 1; i < arc.Count; i++) { tp.Add(ToolpathCommand.Linear(arc[i].WithZ(z), fd)); fd = null; }
                    }
                    else tp.Add(ToolpathCommand.Linear(mv.End.WithZ(z), fd));
                    cur = mv.End.WithZ(z);
                }
                pos = line.End;
                // widen the slot
                foreach (var (_, rings) in slot.Sides)
                {
                    var left = rings.ToList();
                    while (left.Count > 0)
                    {
                        int bi = Enumerable.Range(0, left.Count).MinBy(i => left[i].Min(q => VectorOps.XyDistance(q, pos)));
                        Ring(left[bi], z, zFrom);
                        left.RemoveAt(bi);
                    }
                }
                GoUp();
            }

            // finishing the walls
            if (slot.Finish.Count > 0)
            {
                int nf = FinishStepDown is double fs ? Math.Max(1, (int)Math.Ceiling((Top - Bottom) / fs - 1e-9)) : 1;
                for (int k = 1; k <= nf; k++)
                {
                    double z = k == nf ? Bottom : Top - (Top - Bottom) * k / nf;
                    foreach (List<Vector> ring in slot.Finish) Ring(ring, z, z);
                }
                GoUp();
            }
        }
        GoUp();
        tp.Add(ToolpathCommand.Rapid(z: SafeHeight));
        return tp;
    }
}
