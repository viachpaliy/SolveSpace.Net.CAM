// SolveSpace.Net.CAM example: 3D finishing (drop-cutter) and waterline roughing of a model
// built with SolveSpace.Net.Shells (a box with a dome, joined by a Boolean union), and a
// 2.5D pocket with an island from SolveSpace curves, cleared with offset rings and adaptively,
// a trochoidal slot along a line and an arc, peck drilling of four holes found from circles,
// thread milling of two M8 holes, engraving of a frame and a circle, V-carving of a star,
// face milling of the stock top, chamfering of the pocket's top edge, and contour milling
// that cuts a part with a hole out of a plate, on tabs, and rest machining of the corners and
// a narrow slot of a pocket after a 12 mm tool, helical boring of two large holes, and a
// 10 mm wide slot along a line and an arc milled with a 6 mm tool, and rigid tapping of the
// four mounting holes (M8, pecked).
//
//   dotnet run --project examples/SolveSpace.Net.CAM.Example [output-folder]
//
// Writes model.stl, finishing.nc, waterline.nc, pocket.nc, adaptive.nc, slot.nc, drill.nc, thread.nc,
// engrave.nc, vcarve.nc, face.nc, chamfer.nc, contour.nc, rest.nc, bore.nc, slotmill.nc,
// tap_linuxcnc.nc, tap_fanuc.nc, whirl.nc, knurl.nc, partoff.nc, groove_od.nc, groove_face.nc,
// turn_od.nc, turn_id.nc, thread_od.nc, face_lathe.nc and drill_lathe.nc into the output folder
// (default: temp).

using System.Diagnostics;
using SolveSpace.CAM;
using SolveSpace.Geometry;
using SolveSpace.Shells;
using SolveSpace.Sketch;

string outDir = args.Length > 0 ? args[0] : Path.Combine(Path.GetTempPath(), "solvespace_cam_example");
Directory.CreateDirectory(outDir);
var grey = RgbaColor.From(100, 100, 100);
Tolerances.ChordTolMm = 0.05; // tessellation accuracy of the shells, set before building them

// ---------------------------------------------------------------- model
static SBezierList Rect(double x0, double y0, double x1, double y1)
{
    var p = new[] { new Vector(x0, y0, 0), new Vector(x1, y0, 0), new Vector(x1, y1, 0), new Vector(x0, y1, 0) };
    var l = new SBezierList();
    for (int i = 0; i < 4; i++) l.L.Add(SBezier.From(p[i], p[(i + 1) % 4]));
    return l;
}

var baseBox = new SShell();
baseBox.MakeFromExtrusionOf(SShell.LoopSetFrom(Rect(-30, -20, 30, 20)), Vector.Zero, new Vector(0, 0, 10), grey);

// dome: a quarter disc in the XZ plane revolved about Z
var quarter = new SBezierList();
quarter.L.Add(SBezier.From(Vector.Zero, new Vector(18, 0, 0)));
quarter.L.Add(SBezier.ArcFrom(Vector.Zero, Vector.UnitY.Negated(), new Vector(18, 0, 0), Math.PI / 2));
quarter.L.Add(SBezier.From(new Vector(0, 0, 18), Vector.Zero));
var dome = new SShell();
dome.MakeFromRevolutionOf(SShell.LoopSetFrom(quarter), Vector.Zero, Vector.UnitZ, grey);

SShell model = SShell.Union(baseBox, dome);
if (model.BooleanFailed)
{
    // drop-cutter and waterline only need the outer surface: overlapping parts are fine
    Console.WriteLine("Boolean union failed; using the assembly of both solids");
    model = new SShell();
    model.MakeFromAssemblyOf(baseBox, dome);
}

// The surface is built once and reused by all operations.
STLSurf surf = STLSurf.FromShell(model);
surf.WriteStl(Path.Combine(outDir, "model.stl"));
Console.WriteLine($"triangles: {surf.Count}, bounds {surf.Bb}");

// ------------------------------------------------- 1. drop-cutter finishing
MillingCutter ball = CutterFactory.FromTool(new ToolDefinition("ballend", 6.0) { CuttingEdgeHeight = 30 });
var sw = Stopwatch.StartNew();
var pdc = new PathDropCutter();
pdc.SetSTL(surf);
pdc.SetCutter(ball);
pdc.SetPath(Patterns.ZigzagPath(surf.Bb, stepover: 1.5, angle: 0.0, margin: ball.GetRadius()));
pdc.SetZ(surf.Bb.MinP.Z);   // never go below this
pdc.SetSampling(0.5);
pdc.Run();
List<CLPoint> cl = Filters.FilterCollinear(pdc.GetCLPoints(), tolerance: 0.005);
Toolpath finish = ToolpathBuilder.FromCLPoints(cl, safeHeight: 40.0, feed: 1200, plungeFeed: 300);
finish.Commands.Insert(0, ToolpathCommand.FromComment($"finishing, {ball}"));
finish.WriteGCode(Path.Combine(outDir, "finishing.nc"));
Console.WriteLine($"finishing: {pdc.GetCLPoints().Count} CL points -> {cl.Count} after filter, " +
                  $"{finish.Count} commands, {sw.ElapsedMilliseconds} ms");

// ---------------------------------------------------------- 2. waterline
var endmill = new CylCutter(6.0, 30.0);
sw.Restart();
var rough = new Toolpath();
rough.Add(ToolpathCommand.FromComment($"waterline, {endmill}"));
foreach (double z in CamOperations.ZLevels(top: 28.0, bottom: 0.5, stepdown: 3.0))
{
    var wl = new Waterline();
    wl.SetSTL(surf);
    wl.SetCutter(endmill);
    wl.SetZ(z);
    wl.SetSampling(0.5);
    wl.Run();
    rough.AddRange(wl.GetPath(safeHeight: 40.0, feed: 1200, plungeFeed: 300, climb: true).Commands);
    Console.WriteLine($"  z={z,5:F1}: {wl.GetLoops().Count} loop(s), area inside {Math.Abs(wl.GetPolygon().SignedArea()):F1} mm²");
}
rough.WriteGCode(Path.Combine(outDir, "waterline.nc"));
Console.WriteLine($"waterline: {rough.Count} commands, {sw.ElapsedMilliseconds} ms");

// ---------------------------------------------------------- 3. pocket (2.5D)
// outline: 80 x 50 with R8 corners; island: a circle of radius 9
static SBezierList RoundedRect(double w, double h, double rad)
{
    var l = new SBezierList();
    double x = w / 2, y = h / 2;
    var corners = new[] { (x - rad, -y + rad, -Math.PI / 2), (x - rad, y - rad, 0.0),
                          (-x + rad, y - rad, Math.PI / 2), (-x + rad, -y + rad, Math.PI) };
    for (int i = 0; i < 4; i++)
    {
        var (cx, cy, a0) = corners[i];
        var c = new Vector(cx, cy, 0);
        var start = c + new Vector(Math.Cos(a0), Math.Sin(a0), 0) * rad;
        l.L.AddRange(SBezier.CircleArcs(c, Vector.UnitZ, start, Math.PI / 2));
        var (nx, ny, na) = corners[(i + 1) % 4];
        var end = c + new Vector(Math.Cos(a0 + Math.PI / 2), Math.Sin(a0 + Math.PI / 2), 0) * rad;
        var next = new Vector(nx, ny, 0) + new Vector(Math.Cos(na), Math.Sin(na), 0) * rad;
        l.L.Add(SBezier.From(end, next));
    }
    return l;
}
var pocketCurves = RoundedRect(80, 50, 8);
pocketCurves.L.AddRange(SBezier.CircleArcs(new Vector(10, 0, 0), Vector.UnitZ, new Vector(19, 0, 0), 2 * Math.PI));

sw.Restart();
Pocket pocket = Pocket.FromCurves(pocketCurves, chordTol: 0.01);
pocket.SetCutter(new CylCutter(8.0, 30.0));
pocket.Stepover = 3.5;
pocket.SetDepths(top: 0, bottom: -6, stepdown: 2);
pocket.Feed = 1000;
pocket.PlungeFeed = 250;
pocket.SafeHeight = 5;
pocket.Run();
Toolpath pocketPath = pocket.GetPath();
pocketPath.WriteGCode(Path.Combine(outDir, "pocket.nc"));
Console.WriteLine($"pocket: {pocket.GetPasses().Count} pass(es) per level, levels " +
                  $"{string.Join(", ", pocket.GetLevels())}, {pocketPath.Count} commands, {sw.ElapsedMilliseconds} ms");

// ---------------------------------------------------------- 4. adaptive clearing
// the same pocket with constant engagement: 1 mm width of cut, full depth in two layers
sw.Restart();
AdaptiveClearing adaptive = AdaptiveClearing.FromCurves(pocketCurves, chordTol: 0.01);
adaptive.SetCutter(new CylCutter(8.0, 30.0));
adaptive.Stepover = 1.0;
adaptive.SetDepths(top: 0, bottom: -6, stepdown: 3);
adaptive.Feed = 2000;
adaptive.PlungeFeed = 500;
adaptive.SafeHeight = 5;
adaptive.Run();
Toolpath adaptivePath = adaptive.GetPath();
adaptivePath.WriteGCode(Path.Combine(outDir, "adaptive.nc"));
var ap = adaptive.GetPasses();
Console.WriteLine($"adaptive: {ap.Count} passes per layer ({ap.Count(p => p.Link == AdaptiveLink.Helix)} helix entry, " +
                  $"{ap.Count(p => p.Link == AdaptiveLink.Plunge)} retracts), {adaptivePath.Count} commands, " +
                  $"uncut {adaptive.RemainingArea:F2} mm², {sw.ElapsedMilliseconds} ms");

// ---------------------------------------------------------- 5. trochoidal slot
// a 12 mm slot with an 8 mm cutter along a straight line and a quarter circle
var slotLine = new SBezierList();
slotLine.L.Add(SBezier.From(new Vector(-30, 35, 0), new Vector(10, 35, 0)));
slotLine.L.AddRange(SBezier.CircleArcs(new Vector(10, 55, 0), Vector.UnitZ, new Vector(10, 35, 0), Math.PI / 2));
sw.Restart();
TrochoidalSlot slot = TrochoidalSlot.FromCurves(slotLine, chordTol: 0.01);
slot.SetCutter(new CylCutter(8.0, 30.0));
slot.Width = 12;
slot.Stepover = 0.8;
slot.SetDepths(top: 0, bottom: -8, stepdown: 4);
slot.Feed = 2500;
slot.PlungeFeed = 500;
slot.SafeHeight = 5;
slot.Run();
Toolpath slotPath = slot.GetPath();
slotPath.WriteGCode(Path.Combine(outDir, "slot.nc"));
Console.WriteLine($"slot: centre line {slot.Length:F1} mm, loop radius {slot.LoopRadius:F1}, " +
                  $"{slot.GetTrochoid().Count} points per layer, {slotPath.Count} commands, {sw.ElapsedMilliseconds} ms");

// ---------------------------------------------------------- 6. drilling
// four 6.6 mm mounting holes (circles in the sketch) and a 30 mm circle that is not a hole
var sketch = new SBezierList();
foreach (var (hx, hy) in new[] { (-45.0, -30.0), (45.0, -30.0), (45.0, 30.0), (-45.0, 30.0) })
    sketch.L.AddRange(SBezier.CircleArcs(new Vector(hx, hy, 0), Vector.UnitZ, new Vector(hx + 3.3, hy, 0), 2 * Math.PI));
sketch.L.AddRange(SBezier.CircleArcs(Vector.Zero, Vector.UnitZ, new Vector(15, 0, 0), 2 * Math.PI));
Drilling drill = Drilling.FromCurves(sketch, maxDiameter: 10);
drill.Cycle = DrillCycle.Peck;
drill.PeckDepth = 4;
drill.Top = 0;
drill.Bottom = -12;
drill.TipCompensation = true;          // full diameter down to -12
drill.Feed = 150;
drill.SafeHeight = 5;
drill.StartPoint = Vector.Zero;
drill.Run();
Toolpath drillPath = drill.GetPath();
drillPath.WriteGCode(Path.Combine(outDir, "drill.nc"));
Console.WriteLine($"drill: {drill.GetOrderedHoles().Count} holes, tip at {drill.TipDepth(drill.GetOrderedHoles()[0]):F2}, " +
                  $"travel {drill.TravelLength:F0} mm, canned: {drillPath.Count} commands, " +
                  $"expanded: {drillPath.ExpandCannedCycles().Count} commands");

// ---------------------------------------------------------- 7. thread milling
// two M8 x 1.25 internal threads, 10 mm deep, with a 5 mm single-profile thread mill
var thread = new ThreadMilling([new Vector(-45, 0, 0), new Vector(45, 0, 0)])
{
    MajorDiameter = 8, Pitch = 1.25, Top = 0, Bottom = -10,
    RadialPasses = 2, Feed = 400, PlungeFeed = 800, SafeHeight = 5,
};
thread.SetCutter(new CylCutter(5.0, 15.0));
thread.Run();
Toolpath threadPath = thread.GetPath();
threadPath.WriteGCode(Path.Combine(outDir, "thread.nc"));
Console.WriteLine($"thread: M8x1.25, drill {thread.Minor:F2}, {(thread.CounterClockwise ? "G3" : "G2")} " +
                  $"{(thread.BottomUp ? "bottom up" : "top down")}, radii {string.Join(" / ", thread.GetPassRadii().Select(r => r.ToString("F3")))}, " +
                  $"{threadPath.Count} commands");

// ---------------------------------------------------------- 8. engraving and V-carving
// a frame with rounded corners (lines and quarter arcs) and a circle, engraved 0.3 deep
var art = new SBezierList();
Vector P(double x, double y) => new(x, y, 0);
art.L.Add(SBezier.From(P(-35, -25), P(35, -25)));
art.L.AddRange(SBezier.CircleArcs(P(35, -20), Vector.UnitZ, P(35, -25), Math.PI / 2));
art.L.Add(SBezier.From(P(40, -20), P(40, 20)));
art.L.AddRange(SBezier.CircleArcs(P(35, 20), Vector.UnitZ, P(40, 20), Math.PI / 2));
art.L.Add(SBezier.From(P(35, 25), P(-35, 25)));
art.L.AddRange(SBezier.CircleArcs(P(-35, 20), Vector.UnitZ, P(-35, 25), Math.PI / 2));
art.L.Add(SBezier.From(P(-40, 20), P(-40, -20)));
art.L.AddRange(SBezier.CircleArcs(P(-35, -20), Vector.UnitZ, P(-40, -20), Math.PI / 2));
art.L.AddRange(SBezier.CircleArcs(P(0, 0), Vector.UnitZ, P(18, 0), 2 * Math.PI));
Engraving engrave = Engraving.FromCurves(art);
engrave.Top = 0; engrave.Depth = 0.3; engrave.Feed = 600; engrave.PlungeFeed = 200; engrave.SafeHeight = 5;
engrave.Run();
Toolpath engravePath = engrave.GetPath();
engravePath.WriteGCode(Path.Combine(outDir, "engrave.nc"));
Console.WriteLine($"engrave: {engrave.GetChains().Count} chains ({engrave.GetChains().Count(c => c.Closed)} closed), " +
                  $"cut {engrave.CutLength:F1} mm, {engravePath.Commands.Count(c => c.NormalizedName is "G2" or "G3")} arcs");

// a five-pointed star, V-carved with a 90° V-bit, at most 3 deep (flat in the middle)
var star = new SPolygon { Normal = Vector.UnitZ };
SContour sc = star.AddEmptyContour();
for (int k = 0; k <= 10; k++)
{
    double a = Math.PI / 2 + k * Math.PI / 5, rr = k % 2 == 0 ? 12 : 5;
    sc.AddPoint(P(rr * Math.Cos(a), rr * Math.Sin(a)));
}
sw.Restart();
var vcarve = new VCarving(star) { Top = 0, MaxDepth = 3, Feed = 600, PlungeFeed = 200, SafeHeight = 5 };
vcarve.SetCutter(new ConeCutter(6.35, Math.PI / 4));
vcarve.Run();
Toolpath vcarvePath = vcarve.GetPath();
vcarvePath.WriteGCode(Path.Combine(outDir, "vcarve.nc"));
Console.WriteLine($"v-carve: {vcarve.GetPasses().Count(p => !p.Flat)} axis passes, {vcarve.GetPasses().Count(p => p.Flat)} flat rings, " +
                  $"deepest {-vcarvePath.Points().Min(p => p.Z):F3}, {vcarvePath.Count} commands, {sw.ElapsedMilliseconds} ms");

// ---------------------------------------------------------- 9. face milling
// face the 100 x 70 stock top from z = 1.5 to 0 with a 40 mm face mill: two roughing levels
// and a 0.2 finishing level, back and forth across the part
var face = new FaceMilling(-50, -35, 50, 35)
{
    Top = 1.5, Bottom = 0, StepDown = 1.0, FinishDepth = 0.2,
    Feed = 1500, FinishFeed = 900, SafeHeight = 5,
};
face.SetCutter(new CylCutter(40, 30));
face.Run();
Toolpath facePath = face.GetPath();
facePath.WriteGCode(Path.Combine(outDir, "face.nc"));
Console.WriteLine($"face: levels {string.Join(", ", face.GetLevels().Select(z => z.ToString("F2")))}, " +
                  $"{face.LevelLength:F0} mm per level, {facePath.Count} commands");

// ---------------------------------------------------------- 10. chamfering
// a 1 mm 45° chamfer round the top edge of the pocket (and its island) with a 90° V-bit
var chamfer = Chamfering.FromCurves(pocketCurves, chordTol: 0.01);
chamfer.MaterialInside = false;          // the region is the pocket: chamfer from inside
chamfer.Top = 0; chamfer.Width = 1.0;
chamfer.Feed = 800; chamfer.PlungeFeed = 300; chamfer.SafeHeight = 5;
chamfer.SetCutter(new ConeCutter(6.35, Math.PI / 4));
chamfer.Run();
Toolpath chamferPath = chamfer.GetPath();
chamferPath.WriteGCode(Path.Combine(outDir, "chamfer.nc"));
Console.WriteLine($"chamfer: {chamfer.GetRings().Count} edge loops, centre {chamfer.CentreOffset:F3} from the edges, " +
                  $"tip at {chamfer.GetTipHeights()[^1]:F3}, {chamferPath.Count} commands");

// ---------------------------------------------------------- 11. contour milling
// cut a 60 x 40 part with rounded corners and a 20 mm bore out of a 6 mm plate: ramped
// entry, four tabs, rough pass 0.3 mm off the walls and a finishing pass
var outline = new SBezierList();
outline.L.Add(SBezier.From(P(-25, -20), P(25, -20)));
outline.L.AddRange(SBezier.CircleArcs(P(25, -15), Vector.UnitZ, P(25, -20), Math.PI / 2));
outline.L.Add(SBezier.From(P(30, -15), P(30, 15)));
outline.L.AddRange(SBezier.CircleArcs(P(25, 15), Vector.UnitZ, P(30, 15), Math.PI / 2));
outline.L.Add(SBezier.From(P(25, 20), P(-25, 20)));
outline.L.AddRange(SBezier.CircleArcs(P(-25, 15), Vector.UnitZ, P(-25, 20), Math.PI / 2));
outline.L.Add(SBezier.From(P(-30, 15), P(-30, -15)));
outline.L.AddRange(SBezier.CircleArcs(P(-25, -15), Vector.UnitZ, P(-30, -15), Math.PI / 2));
outline.L.AddRange(SBezier.CircleArcs(P(0, 0), Vector.UnitZ, P(10, 0), 2 * Math.PI));
var contour = ContourMilling.FromCurves(outline, chordTol: 0.005);
contour.Top = 0; contour.Bottom = -6.2; contour.StepDown = 2;
contour.Entry = ContourEntry.Ramp; contour.RampAngle = 3;
contour.RadialPasses = 2; contour.RadialStepover = 0.3;
contour.TabCount = 4; contour.TabWidth = 4; contour.TabHeight = 1.2;
contour.Feed = 900; contour.PlungeFeed = 300; contour.SafeHeight = 5;
contour.SetCutter(new CylCutter(6, 20));
contour.Run();
Toolpath contourPath = contour.GetPath();
contourPath.WriteGCode(Path.Combine(outDir, "contour.nc"));
Console.WriteLine($"contour: {contour.GetPaths().Count} paths (offsets {string.Join(", ", contour.GetPaths().Select(p => (p.Inner ? "hole " : "outline ") + p.Offset.ToString("F1")))}), " +
                  $"levels {string.Join(", ", contour.GetLevels().Select(z => z.ToString("F2")))}, {contourPath.Count} commands");

// ---------------------------------------------------------- 12. rest machining
// a sharp-cornered 70 x 40 pocket with a 6 mm wide slot, cleared before with a 12 mm tool:
// a 4 mm tool takes out what is left in the corners and the slot
var restPocket = new SPolygon { Normal = Vector.UnitZ };
SContour rc = restPocket.AddEmptyContour();
foreach (var (x, y) in new[] { (-35.0, -20.0), (35, -20), (35, -3), (50, -3), (50, 3), (35, 3), (35, 20), (-35, 20), (-35, -20) })
    rc.AddPoint(P(x, y));
sw.Restart();
var rest = new RestMachining(restPocket) { PreviousToolDiameter = 12, Top = 0, Bottom = -6, StepDown = 2, Feed = 700, SafeHeight = 5 };
rest.SetCutter(new CylCutter(4, 15));
rest.Run();
Toolpath restPath = rest.GetPath();
restPath.WriteGCode(Path.Combine(outDir, "rest.nc"));
Console.WriteLine($"rest: {rest.AreaCount} areas, {rest.GetPasses().Count} passes, {rest.PassLength:F0} mm per level, " +
                  $"{restPath.Count} commands, {sw.ElapsedMilliseconds} ms");

// ---------------------------------------------------------- 13. helical boring
// a 22 mm and a 36 mm bore, 15 deep, with a 10 mm end mill: helixes from the middle out,
// 0.2 mm left for a finishing helix
var bore = new HelicalBoring([new DrillHole(-30, 0, 22), new DrillHole(30, 0, 36)])
{
    Top = 0, Bottom = -15, Pitch = 1.0, FinishAllowance = 0.2, Feed = 600, SafeHeight = 5,
};
bore.SetCutter(new CylCutter(10, 30));
bore.Run();
Toolpath borePath = bore.GetPath();
borePath.WriteGCode(Path.Combine(outDir, "bore.nc"));
Console.WriteLine("bore: " + string.Join("; ", bore.GetOrderedHoles().Select(h =>
    $"D{h.Diameter:F0} radii {string.Join("/", bore.HelixRadii(h).Select(x => x.ToString("F2")))}")) + $", {borePath.Count} commands");

// ---------------------------------------------------------- 14. slot milling
// a 10 mm slot, 6 deep, along a line and a quarter arc, with a 6 mm end mill: ramped centre
// pass per level, side passes, and a finishing pass on the walls
var slotPathCurves = new SBezierList();
slotPathCurves.L.Add(SBezier.From(P(-40, -10), P(0, -10)));
slotPathCurves.L.AddRange(SBezier.CircleArcs(P(0, 10), Vector.UnitZ, P(0, -10), Math.PI / 2));
var slotMill = SlotMilling.FromCurves(slotPathCurves);
slotMill.Width = 10; slotMill.FinishAllowance = 0.2;
slotMill.Top = 0; slotMill.Bottom = -6; slotMill.StepDown = 2;
slotMill.Feed = 500; slotMill.PlungeFeed = 200; slotMill.SafeHeight = 5;
slotMill.SetCutter(new CylCutter(6, 20));
slotMill.Run();
Toolpath slotMillPath = slotMill.GetPath();
slotMillPath.WriteGCode(Path.Combine(outDir, "slotmill.nc"));
Console.WriteLine($"slot milling: levels {string.Join(", ", slotMill.GetLevels().Select(z => z.ToString("F1")))}, " +
                  $"side offsets {string.Join(", ", slotMill.SideOffsets.Select(o => o.ToString("F2")))}, finish {slotMill.FinishOffset:F2}, " +
                  $"{slotMillPath.Count} commands");

// ---------------------------------------------------------- 15. tapping
// rigid tapping of the drilled holes (as M8 x 1.25, 12 deep, in pecks of 4): G33.1 for
// LinuxCNC, M29 + G84 for Fanuc-style controllers
var tap = Tapping.FromHoles(drill.GetOrderedHoles());
tap.Pitch = 1.25; tap.SpindleSpeed = 400;
tap.Top = 0; tap.Bottom = -12; tap.PeckDepth = 4; tap.SafeHeight = 5;
tap.Mode = TapMode.RigidG331;
tap.Run();
Toolpath tapLinux = tap.GetPath();
tapLinux.WriteGCode(Path.Combine(outDir, "tap_linuxcnc.nc"));
tap.Mode = TapMode.RigidM29;
tap.Run();
Toolpath tapFanuc = tap.GetPath();
tapFanuc.WriteGCode(Path.Combine(outDir, "tap_fanuc.nc"));
Console.WriteLine($"tapping: {tap.GetOrderedHoles().Count} holes, F{tap.Feed:F0}, pecks to " +
                  $"{string.Join("/", tap.PeckDepths(tap.GetOrderedHoles()[0]).Select(z => z.ToString("F1")))}; " +
                  $"G33.1 {tapLinux.Count} lines, M29 {tapFanuc.Count} lines, expanded {tapFanuc.ExpandCannedCycles().Count}");
// ---------------------------------------------------------- 16. thread whirling
// a separate lathe part: an M6 x 1 bone-screw style thread, 20 long, whirled in one pass
// on a Swiss-type lathe (X diameter, Z, C in degrees), the head tilted by B
var whirl = new ThreadWhirling
{
    MajorDiameter = 6, Pitch = 1, ZStart = 0, ZEnd = -20,
    Inserts = 6, CutterCircleDiameter = 12, WhirlerSpeed = 3000, ChipLoad = 0.02,
    TiltWithB = true,
};
whirl.Run();
Toolpath whirlPath = whirl.GetPath();
whirlPath.WriteGCode(Path.Combine(outDir, "whirl.nc"));
Console.WriteLine($"thread whirling: helix angle {whirl.HelixAngle:F3} deg, workpiece {whirl.CSpeed:F1} rpm, " +
                  $"Z feed {whirl.ZFeed:F1}/min, cutting speed {whirl.CuttingSpeed / 1000:F0} m/min, " +
                  $"{whirl.CuttingTime * 60:F1} s, {whirlPath.Count} commands");
// ---------------------------------------------------------- 17. knurling
// a lathe part: a 1 mm 30-degree diamond knurl, 25 long, formed on a handle near D20,
// with the blank turned to the nearest diameter on which the pattern tracks
var knurl = new Knurling
{
    Pattern = KnurlPattern.Diamond, Mode = KnurlMode.Form, Pitch = 1,
    BlankDiameter = 20, ZStart = 0, ZEnd = -25, WheelWidth = 10,
    SpindleSpeed = 300, Passes = 2,
};
knurl.BlankDiameter = knurl.NearestTrackingDiameter;
knurl.Run();
Toolpath knurlPath = knurl.GetPath();
knurlPath.WriteGCode(Path.Combine(outDir, "knurl.nc"));
Console.WriteLine($"knurling: blank {knurl.BlankDiameter:F4} ({knurl.TeethCount:F0} teeth), depth {knurl.InfeedDepth:F3}, " +
                  $"passes to X {string.Join("/", knurl.PassDiameters.Select(d => d.ToString("F3")))}, " +
                  $"{knurl.CuttingTime * 60:F1} s, {knurlPath.Count} commands");
// ---------------------------------------------------------- 18. parting off
// the knurled handle parted off the D30 bar 40 from the end with a 3 mm blade: constant
// surface speed, pecks, a 0.5 chamfer on the part's back edge and a part catcher
var part = new PartingOff
{
    StockDiameter = 30, ZFace = -40, BladeWidth = 3,
    SurfaceSpeed = 120, MaxSpindleSpeed = 2500, FeedPerRev = 0.08,
    PeckDepth = 3, ChamferSize = 0.5, PartCatcherOnCode = "M10", PartCatcherOffCode = "M11",
};
part.Run();
Toolpath partPath = part.GetPath();
partPath.WriteGCode(Path.Combine(outDir, "partoff.nc"));
Console.WriteLine($"parting off: to X{part.End:F1}, feed halved below X{part.SlowDown:F1}, " +
                  $"{part.CuttingTime * 60:F1} s, {partPath.Count} commands");
// ---------------------------------------------------------- 19. grooving
// an O-ring groove on the D30 bar (8 wide, to D24, 0.5 chamfers) and a face groove
// (D20 to D32, 4 deep) with a 3 mm blade: plunge roughing, then a finishing pass per wall
var groove = new Grooving
{
    Kind = GrooveKind.External, WallLow = -20, WallHigh = -12, Top = 30, Bottom = 24,
    BladeWidth = 3, SurfaceSpeed = 150, MaxSpindleSpeed = 2500,
    FinishAllowance = 0.1, ChamferSize = 0.5, FinishFeedPerRev = 0.05,
};
groove.Run();
Toolpath groovePath = groove.GetPath();
groovePath.WriteGCode(Path.Combine(outDir, "groove_od.nc"));
var faceGroove = new Grooving
{
    Kind = GrooveKind.Face, WallLow = 20, WallHigh = 32, Top = 0, Bottom = -4,
    BladeWidth = 3, SpindleSpeed = 900, PeckDepth = 1.5, FinishAllowance = 0.1,
};
faceGroove.Run();
Toolpath faceGroovePath = faceGroove.GetPath();
faceGroovePath.WriteGCode(Path.Combine(outDir, "groove_face.nc"));
Console.WriteLine($"grooving: OD {groove.PlungePositions.Count} plunges + finish, {groove.CuttingTime * 60:F1} s; " +
                  $"face {faceGroove.PlungePositions.Count} plunges pecked + finish, {faceGroove.CuttingTime * 60:F1} s");
// ---------------------------------------------------------- 20. turning
// a shaft from D30 bar: face to the centre, 1 x 45 chamfer, D18, an R2 fillet up to a
// taper, D26 and a shoulder; then a bore in a part pre-drilled D12: entry chamfer, D20,
// R2 fillet down to D16. Roughed in 1.5 mm passes, contour pass, finished with a 0.8 nose
var shaft = new Turning(TurnProfile.Start(0, 0).LineTo(0, 8).LineTo(-1, 9).LineTo(-15, 9)
    .ArcTo(-17, 11, -15, 11, false).LineTo(-25, 13).LineTo(-32, 13).LineTo(-32, 15))
{
    StockDiameter = 30, NoseRadius = 0.8, DepthOfCut = 1.5, Allowance = 0.2,
    SurfaceSpeed = 200, MaxSpindleSpeed = 3000,
};
shaft.Run();
Toolpath shaftPath = shaft.GetPath();
shaftPath.WriteGCode(Path.Combine(outDir, "turn_od.nc"));
var boreTurn = new Turning(TurnProfile.Start(0, 11).LineTo(-1, 10).LineTo(-12, 10).ArcTo(-14, 8, -12, 8, true).LineTo(-25, 8))
{
    Kind = TurnKind.Internal, StockDiameter = 12, SafePosition = 5,
    NoseRadius = 0.4, DepthOfCut = 1.0, Allowance = 0.15, SurfaceSpeed = 150, MaxSpindleSpeed = 3000,
};
boreTurn.Run();
Toolpath boreTurnPath = boreTurn.GetPath();
boreTurnPath.WriteGCode(Path.Combine(outDir, "turn_id.nc"));
Console.WriteLine($"turning: OD rough D {string.Join("/", shaft.RoughDiameters.Select(d => d.ToString("0.#")))}, {shaft.CuttingTime * 60:F1} s; " +
                  $"ID rough D {string.Join("/", boreTurn.RoughDiameters.Select(d => d.ToString("0.#")))}, {boreTurn.CuttingTime * 60:F1} s");
// ---------------------------------------------------------- 21. threading
// M18 x 1.5 on the shaft's D18, 13 long up to the fillet, flank infeed, with a 1.5 pull-out
var thread18 = new Threading
{
    Diameter = 18, Pitch = 1.5, ZStart = 0, ZEnd = -13, PullOut = 1.5,
    SpindleSpeed = 800, FirstCutDepth = 0.25,
};
thread18.Run();
Toolpath thread18Path = thread18.GetPath();
thread18Path.WriteGCode(Path.Combine(outDir, "thread_od.nc"));
Console.WriteLine($"threading: M18x1.5 depth {thread18.Depth:F3} in {thread18.PassDepths.Count} passes " +
                  $"({string.Join("/", thread18.PassDepths.Select(d => d.ToString("F2")))}), {thread18.CuttingTime * 60:F1} s");
// ---------------------------------------------------------- 22. facing (lathe)
// the end of the D30 bar faced from Z2.6 to Z0 before turning: three roughing passes and a
// finishing pass, constant surface speed up to 3000 rpm near the centre
var facing = new Facing
{
    StockDiameter = 30, StockZ = 2.6, FinalZ = 0, NoseRadius = 0.8,
    SurfaceSpeed = 180, MaxSpindleSpeed = 3000,
};
facing.Run();
Toolpath facingPath = facing.GetPath();
facingPath.WriteGCode(Path.Combine(outDir, "face_lathe.nc"));
Console.WriteLine($"facing: passes at Z {string.Join("/", facing.Levels.Select(z => z.ToString("0.0")))}, {facing.CuttingTime * 60:F1} s");
// ---------------------------------------------------------- 23. drilling on the lathe
// the D12 hole for the bore (section 20) drilled 25 deep on the axis, 25 m/min, chip-breaking
// pecks getting smaller with depth and a full retract every third peck
var latheDrill = new LatheDrilling
{
    DrillDiameter = 12, ZStart = 0, ZBottom = -25, SurfaceSpeed = 25, FeedPerRev = 0.15,
    Peck = LathePeck.ChipBreak, PeckDepth = 8, PeckReduction = 0.8, FullRetractEvery = 3,
};
latheDrill.Run();
Toolpath latheDrillPath = latheDrill.GetPath();
latheDrillPath.WriteGCode(Path.Combine(outDir, "drill_lathe.nc"));
Console.WriteLine($"lathe drilling: {latheDrill.Rpm:F0} rpm, tip to Z{latheDrill.TipZ:F2}, pecks to " +
                  $"{string.Join("/", latheDrill.PeckDepths.Select(z => z.ToString("F1")))}, {latheDrill.CuttingTime * 60:F1} s");
Console.WriteLine($"written to {outDir}");
