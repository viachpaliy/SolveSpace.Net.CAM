# SolveSpace.Net.CAM

A C# (.NET 8) CAM library: drop-cutter, push-cutter and waterline toolpath algorithms,
plus 2.5D pocketing, adaptive clearing, trochoidal slotting, drilling cycles and thread milling. The 3D algorithms are ported from
[opencamlib](https://github.com/aewallin/opencamlib), built on the SolveSpace.Net packages:

| what                          | type                                                                 | package                    |
|-------------------------------|----------------------------------------------------------------------|----------------------------|
| points, vectors               | `Vector`, `Quaternion`                                               | SolveSpace.Net.Geometry    |
| bounding boxes                | `BBox`                                                               | SolveSpace.Net.Geometry    |
| model triangles               | `STriangle` (wrapped by `Triangle`)                                  | SolveSpace.Net.Geometry    |
| input curves                  | `SBezier`, `SBezierList`, `SBezierLoopSet`                           | Geometry / Sketch          |
| regions, loops                | `SPolygon`, `SContour`, `SEdgeList`                                  | SolveSpace.Net.Sketch      |
| models (input)                | `SMesh`, `Solid` (`SolidBuilder`), STL files                         | SolveSpace.Net.Surfaces    |
| exact models (input)          | `SShell` (extrusions, revolutions, Boolean union/difference/…)       | SolveSpace.Net.Shells      |
| toolpath (output)             | `Toolpath` / `ToolpathCommand`, G-code                               | this library               |

Namespace: `SolveSpace.CAM`. Class and method names follow opencamlib's API in C# style
(`STLSurf`, `CylCutter`, `PathDropCutter.SetSTL()`, `Waterline.GetLoops()`, …), so
opencamlib / freecamlib scripts port with few changes.

## Contents

```
src/SolveSpace.Net.CAM/
  Numeric.cs          tolerances, 2x2 solver, Brent's method
  VectorOps.cs        XY helpers on SolveSpace Vector (XyNorm, XyPerp, ClosestPoint, ...)
  Points.cs           CCType, CCPoint, CLPoint
  Triangle.cs         Triangle (cached normal/bounds; to/from STriangle)
  STLSurf.cs          STLSurf: from SMesh / SShell / Solid / STL file / triangles
  StlReader.cs        ASCII and binary STL reader (SolveSpace.Net only writes STL)
  KDTree.cs           kd-tree of triangle bounding boxes
  Cutters/            CylCutter, BallCutter, BullCutter, ConeCutter, CompositeCutter,
                      CylCone/BallCone/BullCone/ConeConeCutter, Ellipse solvers,
                      CutterFactory + ToolDefinition (tool library -> cutter)
  Fiber.cs            Fiber, Interval
  Operation.cs        common settings, progress/cancel, parallel execution
  DropCutter.cs       PointDropCutter, BatchDropCutter, PathDropCutter, AdaptivePathDropCutter
  PushCutter.cs       FiberPushCutter, BatchPushCutter
  Weave.cs            Weave: loops from fibers (half-edge graph)
  Waterline.cs        Waterline, AdaptiveWaterline (+ GetPolygon() -> SPolygon)
  Spans.cs            ISpan, Line, Arc, BezierSpan, SpanPath (input path)
  Toolpath.cs         Toolpath, ToolpathCommand, G-code writer/parser
  ToolpathBuilder.cs  CL points / loops / polygons -> Toolpath
  Filters.cs          LineCLFilter (remove collinear points)
  Patterns.cs         zigzag over a rectangle or over an SPolygon region
  CamOperations.cs    one-call helpers: DropCutterPath, WaterlinePath, WaterlineLoops, ZLevels
  RegionDistanceField.cs  distance field of an SPolygon region: exact offset curves
  Pocket.cs           2.5D pocketing (offset / zigzag), islands, depths, linking
  AdaptiveClearing.cs 2.5D adaptive clearing (constant engagement), helical entry
  TrochoidalSlot.cs   trochoidal slotting along a centre line (open or closed)
  Ramps.cs            helical entry shared by the operations
  Drilling.cs         drilling: G81/G82/G83/G73/G84/G74/G85/G89, hole order, holes from circles
  CannedCycles.cs     canned cycles -> plain moves (controllers without cycles, simulation)
  ThreadMilling.cs    thread milling: internal / external, RH / LH, helical G2/G3
  Engraving.cs        follow-path engraving: chained curves, G2/G3 arcs, depth passes, on a surface
  VCarving.cs         V-carving of a region with a V-bit: medial axis, flat bottom
  FaceMilling.cs      face milling: zigzag / one-way / spiral, overrun, finishing level
  Chamfering.cs       chamfering of top edges with a V-bit: outside, holes, pockets
  ContourMilling.cs   contour milling (profiling): leads, ramps, tabs, radial passes
  RestMachining.cs    rest machining of a pocket after a larger tool
  HelicalBoring.cs    helical boring of holes larger than the end mill
  SlotMilling.cs      slot milling: ramped centre pass, side passes, wall finishing
  Tapping.cs          tapping: floating holder (G84/G74), rigid (G33.1, M29 + G84), pecks
  ThreadWhirling.cs   thread whirling on a lathe: X (diameter), Z and C on the helix, B tilt
  Knurling.cs         knurling on a lathe: straight, diagonal, diamond; form or cut; tracking
  PartingOff.cs       parting off on a lathe: CSS, pecks, slow-down, chamfer, part catcher
  Grooving.cs         grooving on a lathe: external, internal, face; plunge roughing, finishing, chamfers
  Turning.cs          turning on a lathe: G71-style roughing, contour pass, finishing, nose radius compensation
  Threading.cs        single-point threading on a lathe: G33/G32 passes, flank infeed, multi-start
  Facing.cs           facing on a lathe: passes from the outside to the centre, finishing pass
  LatheDrilling.cs    drilling on a lathe's axis: chip-break / full-retract pecks, point, breakthrough
  LatheSpindle.cs     spindle, coolant and feed-mode codes shared by the lathe operations
tests/                xUnit tests (336)
examples/             console example: model from SShell Boolean union -> G-code,
                      pocket and adaptive clearing of a region from SolveSpace curves,
                      trochoidal slot along a line and an arc, peck drilling,
                      thread milling, engraving and V-carving,
                      face milling, chamfering, contour milling with tabs,
                      rest machining, helical boring, slot milling, rigid tapping
```

## Quick start

```csharp
using SolveSpace.CAM;
using SolveSpace.Geometry;
using SolveSpace.Shells;

SShell model = ...;                                   // or SMesh, Solid, "part.stl"
STLSurf surf = STLSurf.FromShell(model);              // STLSurf.FromObject(anything)
var cutter = new BallCutter(6.0, 30.0);               // diameter, cutting length

// 3D finishing: project a zigzag onto the model (drop-cutter)
var pdc = new PathDropCutter();
pdc.SetSTL(surf);
pdc.SetCutter(cutter);
pdc.SetPath(Patterns.ZigzagPath(surf.Bb, stepover: 1.0, angle: 45));
pdc.SetZ(surf.Bb.MinP.Z);            // the tool never goes below this
pdc.SetSampling(0.3);
pdc.Run();
var points = Filters.FilterCollinear(pdc.GetCLPoints(), 0.005);
Toolpath finish = ToolpathBuilder.FromCLPoints(points, safeHeight: 40, feed: 1200, plungeFeed: 300);
finish.WriteGCode("finish.nc");

// Waterline (z-level) machining
var wl = new Waterline();
wl.SetSTL(surf);
wl.SetCutter(new CylCutter(6, 30));
wl.SetZ(12.0);
wl.SetSampling(0.5);
wl.Run();
List<List<Vector>> loops = wl.GetLoops();
SPolygon region = wl.GetPolygon();   // the same loops as a SolveSpace polygon
Toolpath rough = wl.GetPath(safeHeight: 40, feed: 1200, climb: true);
```

The same with one call:

```csharp
Toolpath a = CamOperations.DropCutterPath(surf, cutter, stepover: 1.0, sampling: 0.3, feed: 1200);
Toolpath b = CamOperations.WaterlinePath(surf, new CylCutter(6, 30),
                                         CamOperations.ZLevels(top: 30, bottom: 0, stepdown: 2),
                                         sampling: 0.5, feed: 1200, climb: true);
```

### Input paths

`PathDropCutter.SetPath` takes a `SpanPath`, a `Toolpath` or a point list. A `SpanPath`
can be built from:

* `SpanPath.FromPoints(points)`: a polyline;
* `SpanPath.FromToolpath(toolpath)` / `SpanPath.FromGCode(text)`: G0/G1/G2/G3 with I/J
  arc centres (helical arcs and full circles included);
* `SpanPath.FromBeziers(SBezierList)`, `FromLoops(SBezierLoopSet)`: SolveSpace curves,
  e.g. `Sketch2D.ToBeziers()`. Straight curves become `Line`, horizontal circular arcs
  exact `Arc`, other curves `BezierSpan` (sampled uniformly by length);
* `SpanPath.FromContour(SContour)`, `FromPolygon(SPolygon)`.

`Patterns.ZigzagLines/ZigzagPath` cover a rectangle (`XyBounds`, `BBox`) or a region given as
an `SPolygon` with holes (even–odd rule), e.g. a pocket outline or a waterline polygon.

### Pocketing (2.5D)

`Pocket` clears a region given as an `SPolygon` (outer contours with islands, even–odd rule)
or as SolveSpace curves (`Pocket.FromCurves(SBezierList, chordTol)`):

```csharp
Pocket pocket = Pocket.FromCurves(sketch.ToBeziers(), chordTol: 0.01);
pocket.SetCutter(new CylCutter(8, 30));
pocket.Stepover = 3.5;                  // default 0.4 D, at most D
pocket.Pattern = PocketPattern.Offset;  // or Zigzag (with Angle, then a finishing pass)
pocket.Allowance = 0.2;                 // stock left on walls and islands
pocket.SetDepths(top: 0, bottom: -6, stepdown: 2);
pocket.Feed = 1000; pocket.PlungeFeed = 250; pocket.SafeHeight = 5;
pocket.Run();
Toolpath tp = pocket.GetPath();         // or GetPasses(): the 2D passes
```

* **Offset**: rings at distances r + allowance, + stepover, ... from the walls, machined from
  the inside out; the region splits where it narrows, and each part is finished before the
  next. Climb milling (`Climb = true`) runs counter-clockwise round walls and clockwise round
  islands. Neighbouring rings are joined by a straight feed move when it stays clear of the
  walls and is not longer than `MaxLinkDistance` (default 2 D); otherwise the tool retracts.
* **Zigzag**: parallel lines at `Angle` (degrees) over the region the tool centre may reach,
  then a finishing ring along the walls and islands (`FinishingPass`).
* The cutter is only used for its radius: the floor is flat. Areas narrower than the tool are
  left uncut.

The offset curves come from `RegionDistanceField` rather than SolveSpace's `SPolygon.Offset`,
which moves each vertex separately and does not remove self-intersections (wrong as soon as
the offset is larger than a feature). The field stores distances to the boundary on a grid
(`Resolution`, default stepover / 8), traces level curves with marching squares, then projects
every point exactly onto the level and rebuilds sharp corners as the intersection of the two
offset lines. Straight parts and corners are exact; curved parts (round convex corners and
islands) are polylines kept at most `chordTolerance` (1e-3) **outside** the exact curve, so
the tool never comes closer to the walls than its radius plus allowance. Curves given as
`SBezierList` are first flattened with `chordTol`: the pocket follows that polygon. Where
the region narrows to exactly twice the level (a channel just as wide as the tool), the
curve runs along the channel's centre line. `RegionDistanceField.SegmentClear` is exact
(segment-to-edge distances), and Pocket and AdaptiveClearing use it for every link.
Sharp corners are rebuilt however acute they are; the grid cuts the tip of an acute
corner short by about h / (2 tan(angle / 2)).

### Adaptive clearing (2.5D)

`AdaptiveClearing` clears the same kind of region as `Pocket`, but keeps the width of cut
nearly constant (also called dynamic or high-efficiency milling). It never buries the tool
in a corner or a full-width slot, so it can cut deeper at a higher feed:

```csharp
AdaptiveClearing ac = AdaptiveClearing.FromCurves(sketch.ToBeziers(), chordTol: 0.01);
ac.SetCutter(new CylCutter(8, 30));
ac.Stepover = 1.0;                       // width of cut; default 20 % of D
ac.SetDepths(top: 0, bottom: -6, stepdown: 3);
ac.Feed = 2000; ac.PlungeFeed = 500; ac.SafeHeight = 5;
ac.Run();
Toolpath tp = ac.GetPath();              // GetPasses(): passes with their links
```

How it works:

* The material still to cut is kept on a grid (`Resolution`, default r / 12). A cell counts
  as cut only once all of it is inside the tool.
* Every separate area is entered with a helix at its widest point (`HelixRadius`, default
  r / 2; `HelixRampAngle`, default 3°). Helixes and arcs are written as G3 for climb
  milling and G2 for conventional milling.
* At every step (`StepLength`, default r / 4), the tool tries 36 headings and bisects to
  the one where the area removed per unit length equals the stepover, with the material
  on the right for climb milling (on the left for conventional). Near walls the tool
  centre is pushed back to `radius + allowance`.
* A pass ends when the cut cannot go on that way. The next pass starts from the nearest
  earlier tool position where it can. The tool stays down for the link if the link stays
  off the walls (bending round convex corners) and cuts at most a quarter of the
  stepover. Otherwise it retracts and plunges into area already cleared at that depth.
* A finishing ring along the walls and islands (`FinishingPass`) removes the scallops.

Measured with an independent material model (0.05 mm grid, 6 mm tool, 1.2 mm stepover,
over five test shapes), 0.3–2.3 % of the cutting path takes more than 1.5× the stepover
and at most 0.1 % more than 2×. A channel narrower than the tool plus one stepover has to
be slotted. Near-full-width cuts happened only there and at the mouth of such a channel
(0.7 mm of path in the test shape). The paths are long and made of many short passes: in the
example (an 80 × 50 pocket with an island, 8 mm tool, 1 mm stepover) planning takes about
2.7 s, and one layer has about 2,700 passes. All of them but one are linked at depth.

### Trochoidal slotting

`TrochoidalSlot` cuts a slot wider than the cutter along a centre line. The tool runs in
loops round a centre that moves along the line, so it cuts a narrow width on part of each
loop instead of a full-width slot:

```csharp
TrochoidalSlot slot = TrochoidalSlot.FromCurves(centreLine, chordTol: 0.01);  // or new TrochoidalSlot(points)
slot.SetCutter(new CylCutter(8, 30));
slot.Width = 12;                 // slot width (more than D + 2 * allowance)
slot.Stepover = 0.8;             // advance per loop; default 10 % of D, at most r
slot.SetDepths(top: 0, bottom: -8, stepdown: 4);
slot.Run();
Toolpath tp = slot.GetPath();
```

* The slot is the centre line widened by `Width / 2` on both sides, with round ends. Its
  inside corners are sharp and its outside corners round. A centre line whose last point
  repeats the first gives a ring-shaped slot.
* The tool centre circles at the loop radius `R = Width / 2 - r - allowance` (CCW for climb
  milling). Each loop is a circle at a fixed angle round a centre moving along the line,
  so corners need no special case. Corners of the line are sampled, so no tool position
  and no chord between two positions is more than R from the line.
* Entry: a helix of radius R at the start. An open slot ends with a full turn at its end,
  which stops at the apex of the end cap. The finishing ring (`FinishingPass`) starts
  there and follows the walls (outer and inner wall for a ring slot) at every depth.
* The walls come from `RegionDistanceField.AroundPaths`, a distance field around open
  paths. Its contours keep their chords on the slot side.

Measured with the independent material model (6 mm tool, 10 mm slot, 0.6 mm advance):
the width of cut at the cutting edge is at most 0.55 mm on straight lines, 90° and acute
bends, zigzags and ring slots. The slot in the example (71 mm, two layers) takes 45 ms.

### Drilling cycles

`Drilling` drills a set of holes with a canned cycle:

```csharp
Drilling drill = Drilling.FromCurves(sketch.ToBeziers(), maxDiameter: 10);  // or new Drilling(points / DrillHole[])
drill.Cycle = DrillCycle.Peck;           // G83
drill.PeckDepth = 4;                     // Q
drill.Top = 0; drill.Bottom = -12;       // stock top, hole depth (DrillHole.Bottom per hole)
drill.Feed = 150;
drill.Run();
Toolpath tp = drill.GetPath();           // G98 / G83 X.. Y.. Z.. R.. Q.. F.. / G80
```

| `DrillCycle` | G-code | what it does |
|---|---|---|
| `Drill` | G81 | feed to depth, rapid out |
| `Dwell` | G82 | dwell `DwellTime` (P) at the bottom (spot drills, counterbores) |
| `Peck` | G83 | deep holes: pecks of `PeckDepth` (Q), out to the R plane after each |
| `ChipBreak` | G73 | pecks of Q, backing off a little after each |
| `Tap` | G84 / G74 | tapping (`LeftHandTap`); feed `TapPitch × SpindleSpeed` unless `Feed` is set |
| `Bore` | G85 | feed in and out (boring, reaming) |
| `BoreDwell` | G89 | feed in, dwell, feed out |

* **Heights:** each hole starts from the R plane (`RetractHeight`, default `Top + 1`).
  Between holes the tool goes up to `SafeHeight` (G98, the default) or stays at R
  (G99, `ReturnToSafeHeight = false`).
* **Tip compensation:** with `TipCompensation`, `Bottom` is where the full diameter ends, and
  the drill goes deeper by its point length `(D/2) / tan(TipAngle/2)` (118° by default).
* **Order:** the holes are visited nearest neighbour first, then improved by 2-opt
  (`OptimizeOrder`, from `StartPoint`). On a shuffled 8 × 8 grid the travel drops from
  2,664 mm to 683 mm; the shortest possible is 658 mm.
* **Holes from curves:** `Drilling.FromCurves` finds the full circles among SolveSpace curves
  (a circle split into arcs counts), filtered by diameter.
* **Expanded moves:** `UseCannedCycles = false` writes plain G0/G1/G4 moves instead, for
  controllers without canned cycles. The same expansion, `CannedCycles.Expand` (or
  `toolpath.ExpandCannedCycles()`), follows LinuxCNC's rules, including the modal words.
  It is also used by `Toolpath.Points()` and `SpanPath.FromToolpath`. Expanded tapping
  reverses the spindle with M4/M3, which suits a floating tap holder; rigid tapping needs
  the controller's G84.
* **G-code words:** `ToolpathCommand` has R, Q and P words. `Toolpath.ParseGCode` reads
  modal canned cycles (a line with only X/Y repeats the active cycle), G80, G98/G99 and G4.

### Thread milling

`ThreadMilling` cuts internal threads (in pre-drilled holes) or external ones (on studs)
with a thread mill on helical interpolation:

```csharp
var tm = ThreadMilling.FromHoles(drill.GetOrderedHoles());   // or new ThreadMilling(centres)
tm.MajorDiameter = 8; tm.Pitch = 1.25;   // M8; MinorDiameter defaults to ISO metric
tm.Top = 0; tm.Bottom = -10;             // thread length (heights of the tooth profile)
tm.SetCutter(new CylCutter(5, 15));      // the cutting diameter
tm.RadialPasses = 2; tm.Feed = 400;
tm.Run();
Toolpath tp = tm.GetPath();
```

* **Helix:** the tool advances one pitch per turn round the axis, written as exact G2/G3
  half turns with Z. A right-hand thread (`RightHand`) rises while turning
  counter-clockwise.
* **Direction:** climb milling (`Climb`) turns counter-clockwise (G3) in a hole and
  clockwise (G2) round a stud. So a right-hand internal thread is milled bottom up and a
  right-hand external one top down; left-hand and conventional milling follow from that.
* **Leads:** internal threads start on the hole's axis and arc out on a half circle onto
  the thread, tangentially, and leave the same way. External threads come down beside the
  stud, at least one thread depth outside the major diameter, and join the thread with a
  quarter circle.
* **Passes:** `RadialPasses` split the thread depth (minor to major diameter), and
  `SpringPass` repeats the last one. A multi-tooth tool (`Teeth`) cuts that many pitches
  per turn, in one-turn helixes.
* **Tool tip:** `ToothOffset` is the height of the lowest tooth above the tool tip.
* **Feed:** it is taken at the cutting edge (`FeedAtCuttingEdge`). The tool centre runs on
  a smaller circle in a hole and a larger one round a stud, so its feed is scaled
  (`CentreFeed`).
* **Minor diameter:** by default `D − 1.0825 P` internally (the drill size) and
  `d − 1.2269 P` externally. Internal threads check that the tool fits in that hole.

### Engraving

`Engraving` runs the tool tip along curves (outlines, lettering, scribed lines) at a set
depth below the top:

```csharp
var eng = Engraving.FromCurves(curves);  // SBezierList; or new Engraving(polylines)
eng.Top = 0; eng.Depth = 0.3;            // optional StepDown for several passes
eng.Feed = 600; eng.PlungeFeed = 200;
eng.Run();
Toolpath tp = eng.GetPath();
```

* **Chains:** curves that meet end to end are joined into chains, either way round. A chain
  that comes back to its start is closed.
* **Arcs:** circular arcs are written as exact G2/G3 moves (or as lines with
  `UseArcs = false`). Other curves become polylines within `ChordTolerance`.
* **Order:** chains are cut nearest first from `StartPoint`. Open chains may run
  backwards, and closed ones start at their vertex nearest the tool (`OptimizeOrder`).
* **Depth passes:** with a `StepDown`, each chain is cut at every depth before the next one.
  Closed chains repeat and open ones go back and forth, without lifting. Between chains
  the tool rises to `RetractHeight`.
* **On a surface:** `ProjectOnto(surf, cutter, sampling)` drops the sampled chains onto an
  `STLSurf` with the cutter. The cut follows the surface at `Depth` below it, and the
  retract height clears its highest point under the paths.

### V-carving

`VCarving` carves a filled region (letters, logos) with a V-bit (`ConeCutter`): the walls
slope from the outline down, and inside corners stay sharp.

```csharp
var vc = VCarving.FromCurves(letters);          // closed outlines; holes by even–odd
vc.SetCutter(new ConeCutter(6.35, Math.PI / 4)); // 90° V-bit (half angle 45°)
vc.Top = 0; vc.MaxDepth = 3;                     // default: the height of the cone
vc.Feed = 600;
vc.Run();
Toolpath tp = vc.GetPath();
```

* **Depth:** at distance `d` from the outline the tip goes down to `d / tan α`, where α is
  the half angle. The cone then just reaches the outline at the top, so it never cuts
  outside it.
* **Medial axis:** run along the centre lines of the region, with branches into its
  corners, the tool carves the whole V exactly. The axis is traced from the distance
  field. A straight move between two of its points is split wherever it would go deeper
  than the ideal V by more than `Tolerance` (0.002).
* **Flat bottom:** where the region is wider than `2·MaxDepth·tan α`, the depth stops at
  `MaxDepth`. A ring at distance `MaxDepth·tan α` cuts the walls, and rings every
  `Stepover` clear the floor. The ridges left between the rings are `Stepover / (2·tan α)`
  high.
* **Corners:** convex corners whose sides turn by less than `MinCornerAngle` (20°) get no
  branch of the axis. This applies to polylines from flattened curves, where a branch
  would cut almost nothing.
* **Passes:** `StepDown` cuts in several depth passes, and `OptimizeOrder` orders the passes
  nearest first.

### Face milling

`FaceMilling` machines the top of the stock flat, with the tool overhanging the edges:

```csharp
var face = new FaceMilling(0, 0, 120, 80);   // or new FaceMilling(region), FromCurves, FromBoundingBox(bb)
face.SetCutter(new CylCutter(50, 40));       // face mill
face.Top = 1.5; face.Bottom = 0;
face.StepDown = 1; face.FinishDepth = 0.2;   // equal roughing levels, then a finishing level
face.Feed = 1200; face.FinishFeed = 800;
face.Run();
Toolpath tp = face.GetPath();
```

* **Patterns:** `Zigzag` cuts both ways and steps over beside the part. `OneWay` cuts every
  pass the same way, then lifts and comes back. `Spiral` runs rectangular rings from the
  outside in, with a lead-in along the first side. Passes run at any `Angle`.
* **Passes:** they are spaced evenly at most `Stepover` apart (default 70 % of the
  diameter, at most the diameter). Each one covers the region's extent within its band and
  goes on `Overrun` (default radius + 2) beyond it. Ends are pushed out until they are that
  far from the region, so the tool goes down in the air and leaves the part fully.
* **Climb:** with `Climb` (a clockwise spindle), one-way passes step over to the right of
  the travel and the spiral turns clockwise.
* **Region:** any region can be faced, not only a rectangle. There are no walls, so the
  tool may pass over holes and gaps.

### Chamfering

`Chamfering` cuts a bevel along the top edges of a part with a V-bit. The bevel is `Width`
wide on the top face, at the bit's half angle from the vertical:

```csharp
var ch = new Chamfering(part);                  // SPolygon or FromCurves: outline and holes
ch.SetCutter(new ConeCutter(6, Math.PI / 4));   // 90° V-bit → 45° chamfers
ch.Top = 0; ch.Width = 1;
ch.Feed = 800;
ch.Run();
Toolpath tp = ch.GetPath();
```

* **Tip clearance:** the tip runs `TipClearance` (e, default 0.5) below the bottom of the
  chamfer, so the flank forms the chamfer and the sharp tip does no cutting. The tool
  centre follows the edges at `e·tan α` on the free side, with the tip at
  `Top − Width / tan α − e`. The cone's radius at the top face, `Width + e·tan α`, must fit
  within the cutter.
* **No gouge:** the paths are offsets from the exact distance field, at that distance from
  every edge. So nothing below the chamfer surface is cut. The chamfer turns round convex
  corners as a cone. In sharp concave corners a little material stays where no cone can
  reach.
* **Sides:** the region is the part's material, so outer edges are chamfered from outside
  and holes from inside. With `MaterialInside = false` it is a pocket, chamfered round its
  top edge (and any islands).
* **Direction and passes:** with `Climb` the material is on the right of the travel.
  `Passes` grow the chamfer to its full width in equal steps.

### Contour milling

`ContourMilling` (profiling) runs the tool along the walls at its radius plus
`Allowance`. It cuts round the outside of a part and inside its holes, or with
`MaterialInside = false` inside a pocket and round its islands:

```csharp
var cm = ContourMilling.FromCurves(outline);   // or new ContourMilling(region)
cm.SetCutter(new CylCutter(6, 20));
cm.Top = 0; cm.Bottom = -6.2; cm.StepDown = 2;
cm.Entry = ContourEntry.Ramp;                  // LeadArc (default), Ramp or Plunge
cm.TabCount = 4; cm.TabHeight = 1.2;           // hold the part in the sheet
cm.Feed = 900;
cm.Run();
Toolpath tp = cm.GetPath();
```

* **Paths:** offsets from the exact distance field. No point is nearer to a wall than
  the offset. Sharp outside corners are turned on arcs, and the tool goes as far into
  inside corners as its radius allows. Each path starts in the middle of its longest
  segment.
* **Passes:** equal depth steps of at most `StepDown`. `RadialPasses` step in to the final
  offset `RadialStepover` apart, and `SpringPass` repeats the last pass. With `DepthFirst`
  (the default) each path goes to full depth before the next one; otherwise every path is
  cut at each depth.
* **Entry:**
  * `LeadArc`: quarter-circle G2/G3 arcs onto and off the path, tangent to it, with an
    `Overlap` past the start. Each arc is checked against the walls and made smaller if
    it doesn't fit. It needs open or cleared space on the free side.
  * `Ramp`: down along the path at `RampAngle`, for slots through solid material, such as
    cutting a part out of a plate.
  * `Plunge`: straight down.
* **Tabs:** `TabCount` stretches on every path where the tool rises to `TabHeight` above
  the bottom. Each leaves `TabWidth` of material and has vertical ends.
* **Order and direction:** holes and pocket walls are cut before outlines, and rough
  passes before finishing. Climb milling keeps the material on the right.

### Rest machining

`RestMachining` clears, with a smaller tool, only what a larger one left in a pocket: in
inside corners and in channels too narrow for it.

```csharp
var rest = new RestMachining(pocketRegion) { PreviousToolDiameter = 12 };  // + PreviousAllowance
rest.SetCutter(new CylCutter(4, 15));
rest.Top = 0; rest.Bottom = -6; rest.StepDown = 2;
rest.Feed = 700;
rest.Run();
Toolpath tp = rest.GetPath();
```

* **Previous tool:** it is taken to have cleared everything it could reach, to the same
  depths. Its centre went wherever it is at least its radius plus `PreviousAllowance` from
  the walls, and it cut everything within its radius of there. That area is worked out
  exactly from distance fields, not on a grid.
* **Passes:** the small tool follows its own offset rings, from the walls in, every
  `Stepover`. It does so only where its disc reaches material the big tool left, thicker
  than `MinRestThickness`, plus `LeadLength` into cleared space at both ends.
* **Order:** each area of rest material is finished before the next, from the inside out.
* **Entry:** the tool goes straight down in cleared space. Where a pass starts in material,
  such as a whole ring along walls the big tool left allowance on, it ramps in at
  `RampAngle`.

### Helical boring

`HelicalBoring` cuts holes larger than the end mill by helical interpolation: G2/G3 moves
with Z, down to the bottom, then a full circle there for a flat floor.

```csharp
var hb = new HelicalBoring([new DrillHole(20, 10, Diameter: 36)]);  // or FromCurves(circles, minDiameter)
hb.SetCutter(new CylCutter(10, 30));
hb.Top = 0; hb.Bottom = -15; hb.Pitch = 1;    // depth per turn (default: a 2° ramp)
hb.FinishAllowance = 0.2;                     // roughing helixes, then a finishing one
hb.Feed = 600;
hb.Run();
Toolpath tp = hb.GetPath();
```

* **Radius:** the tool centre runs at `hole radius − cutter radius − Allowance`.
* **Wide holes:** a hole wider than twice the cutter diameter would leave a core. It is
  bored with several full-depth helixes, from one at half the cutter radius (which clears
  the middle) out to the final one, at most `Stepover` apart. Between them the tool comes
  off the wall and rises in the bore.
* **Finishing:** with `FinishAllowance`, the roughing helixes stay that much inside, and a
  last helix at `FinishPitch` (default twice the pitch) finishes the wall.
* **Holes:** `DrillHole` entries can give their own diameter and bottom. The holes are
  ordered like drilling: nearest neighbour, then 2-opt. Climb milling turns counter-clockwise
  (G3).

### Slot milling

`SlotMilling` mills slots along centre lines (lines and arcs, open or closed) the
conventional way: a full-width pass per depth level, widened by side passes when the slot
is wider than the tool.

```csharp
var slot = SlotMilling.FromCurves(centreLine);   // or new SlotMilling(polylines)
slot.SetCutter(new CylCutter(6, 20));
slot.Width = 10; slot.FinishAllowance = 0.2;     // Width defaults to the cutter diameter
slot.Top = 0; slot.Bottom = -6; slot.StepDown = 2;
slot.Feed = 500;
slot.Run();
Toolpath tp = slot.GetPath();
```

* **Centre pass:** every level starts with a pass along the centre line, entered by a ramp
  back and forth along it (`Entry`, `RampAngle`) or by a plunge. Arcs stay G2/G3.
* **Side passes:** loops round the centre line at growing distances, at most `Stepover`
  apart, out to `Width/2 − r − Allowance − FinishAllowance`. They are offsets from the
  exact distance to the centre line, with chords on the near side, so nothing outside the
  slot is cut. The tool stays down between passes when the move stays inside the slot.
  Climb milling keeps the walls on the right, which is counter-clockwise.
* **Finishing:** with `FinishAllowance`, the walls get a finishing pass at the end, at every
  `FinishStepDown`.
* **When to use which:** for full-depth slots in tough material, `TrochoidalSlot` keeps the
  engagement low instead.

### Tapping

`Tapping` cuts threads with a tap in pre-drilled holes. It works with a floating tap
holder or by rigid tapping, and rigid tapping can peck:

```csharp
var tap = Tapping.FromHoles(drill.GetOrderedHoles());   // or new Tapping(centres), FromCurves
tap.Mode = TapMode.RigidG331;                           // FloatingHolder, RigidG331, RigidM29
tap.Pitch = 1.25; tap.SpindleSpeed = 400;               // M8; feed = pitch × rpm
tap.Top = 0; tap.Bottom = -12; tap.PeckDepth = 4;
tap.Run();
Toolpath tp = tap.GetPath();
```

| Mode | Program | Notes |
|---|---|---|
| `FloatingHolder` | `G84` (`G74` left-hand) `X Y Z R F` [`P` dwell] | the holder takes up the feed error; no pecks |
| `RigidG331` | `G33.1 Z… K<pitch>` per hole (LinuxCNC) | synchronised, reverses and comes back out by itself; pecks repeat it deeper |
| `RigidM29` | `M29 S…`, then `G84`/`G74` `X Y Z R [Q] F` (Fanuc, Haas and others) | `Q` pecks |

* **Spindle:** a right-hand tap cuts turning M3 and a left-hand one (`LeftHand`) M4. With
  `SpindleCommands` the program starts the spindle (`M3 S…` or `M4 S…`) and stops it at
  the end.
* **Heights:** the tap goes down from the R plane (`RetractHeight`, by default
  `Top + max(1, 2·pitch)`, so the spindle is in step before the tap touches) to the bottom,
  which is the tap's tip. Every peck comes back out to R to clear the chips.
* **G-code words:** the writer and parser know the `K` and `S` words and `G33.1`.
  `ExpandCannedCycles` turns G33.1 into feed moves at `K × S` with the spindle reversed at
  the bottom, and expands `G84`/`G74` with `Q` into pecks. So every mode can be simulated
  or run on a controller without cycles.

### Thread whirling

`ThreadWhirling` writes programs for whirling external threads, such as bone screws,
ball-screw spindles and worms. The whirling ring of inserts is tilted to the helix angle
and turns fast around the workpiece. Meanwhile the workpiece turns slowly on the C axis and
the slide feeds one lead along Z per revolution, usually cutting the full depth in one
pass. The program is for a lathe, typically Swiss-type, in diameter programming: X is the
diameter, Z the axis, and C the workpiece angle in degrees.

```csharp
var tw = new ThreadWhirling
{
    MajorDiameter = 6, Pitch = 1, ZStart = 0, ZEnd = -20,     // M6 x 1, 20 long
    Inserts = 6, CutterCircleDiameter = 12, WhirlerSpeed = 3000, ChipLoad = 0.02,
    TiltWithB = true,                                          // or the angle as a comment only
};
tw.Run();
Toolpath tp = tw.GetPath();
// tw.HelixAngle 3.405°, tw.CSpeed 19.1 rpm, tw.ZFeed 19.1 mm/min
```

* **Thread:** `Pitch`, `Starts` (lead = pitch × starts) and `RightHand`. `MinorDiameter`
  and `PitchDiameter` default to ISO metric external threads (`d − 1.226869 P` and
  `d − 0.649519 P`). `HelixAngle = atan(lead / (π d₂))` is the head's tilt; with
  `TiltWithB` the program writes it as a `G0 B…` move, negative for a left-hand thread.
* **Speeds:** the workpiece speed is `WorkpieceSpeed`, or it comes from the chip load per
  insert at the major diameter: `n = fz · z · n_whirler / (π d)`. The Z feed is lead × n.
  `CuttingSpeed` (π × cutter circle × whirler rpm) and `CuttingTime` are reported. A cutter
  circle too small for the workpiece plus its clearance is refused.
* **Each pass:** X goes to the clearance diameter, then Z and C move on the helix to the
  run-in point (`RunIn` before the thread, in the air). X feeds in to the pass diameter,
  then Z and C move together along the thread. In the run-out, X rises back to the
  clearance diameter while Z and C go on along the helix for `RunOut`, which leaves a
  tapered thread run-out. With `RunOut = 0` the tool goes straight out. Multi-start
  threads repeat this with the workpiece turned by 360° / starts. `Passes` split the depth
  as `H·√(k/n)`, for a constant chip area.
* **C direction:** for a right-hand thread, C turns positive (counter-clockwise seen from
  +Z, as in ISO 841) while Z decreases. `ReverseC` is for machines whose C turns the other
  way. Before each pass, C is moved to the nearest angle on the helix, so it never unwinds
  more than half a turn.
* **Feed:** `WhirlFeedMode.UnitsPerMinute` (G94) gives each move a feed that makes its time
  right when the controller applies F to the linear axes. `InverseTime` writes `G93` with
  F = 1/minutes on every feed move, then restores `G94`.
* **Machine codes:** `WhirlerOnCode` (written with `S` = whirler rpm), `WhirlerOffCode`,
  `CAxisOnCode` and `CAxisOffCode` differ between controllers; set them, or set them to
  null to leave them out. The writer and parser know the `B` and `C` words.

### Knurling

`Knurling` makes straight, diagonal and diamond knurls on a lathe, either by forming or by
cutting. The knurl is on a cylinder from `ZStart` (the free end) to `ZEnd`. The program is
in diameter programming: X is the diameter at the wheel's tooth tips, and Z the wheel's
centre plane. The wheel never goes past `ZEnd`, so a shoulder there is safe.

```csharp
var k = new Knurling
{
    Pattern = KnurlPattern.Diamond, Mode = KnurlMode.Form,   // Straight, Diagonal; Cut
    Pitch = 1, BlankDiameter = 20, ZStart = 0, ZEnd = -25,
    WheelWidth = 10, SpindleSpeed = 300,
};
k.BlankDiameter = k.NearestTrackingDiameter;   // 19.8478: 54 teeth exactly
k.Run();
Toolpath tp = k.GetPath();
```

* **Tracking:** a knurl comes out clean only if the circumference holds a whole number of
  teeth, `π D / p_t`, where `p_t = p / cos β` for diagonal and diamond knurls (helix angle
  `HelixAngle`, usually 30°). `TeethCount`, `TrackingError` (in teeth),
  `TrackingDiameter(n)` and `NearestTrackingDiameter` help to choose the blank diameter.
  `StrictTracking` refuses a blank that is off by more than `TrackingTolerance`.
* **Depth:** the wheel's sharp tooth is `h = p / (2 tan(θ/2))` deep (`ToothAngle` θ,
  usually 90°, which gives half the pitch). A form knurl presses in about `h/2` by default,
  because the displaced material rises by the other half. A cut knurl cuts the whole `h`.
  The real result depends on the material and the wheels, so try a part and set `Depth`.
  `Passes` split the depth evenly.
* **Form knurling:** the wheel plunges with `Overhang` (by default a third) of its width
  over the end, which makes the pattern start more easily. It dwells `DwellRevolutions`
  (3), then feeds along the work. Extra passes go back and forth and go deeper at each
  reversal, without leaving the work. A knurl no longer than the wheel is a plunge knurl:
  the wheel's edge sits on `ZEnd`, and it dwells after every plunge.
* **Cut knurling:** the tool is set to depth in the air (`AirGap` before the end) and feeds
  toward `ZEnd`, then retracts. Extra passes start again from the end, deeper each time.
* **Feed:** `FeedPerRev` along Z and `PlungeFeedPerRev` radially, written with `G95`
  (switched back to `G94` at the end). With `FeedPerRevolution = false` they are written
  per minute instead. The dwell is `G4 P` in seconds. `SpindleOnCode` (with `S`) and
  `SpindleOffCode` can be changed or set to null. `CuttingTime` gives the time on the work.

### Parting off

`PartingOff` cuts the finished part off the bar with a parting blade, which feeds
straight in at one Z position. It works on solid bar or a tube. The feed slows near the
centre, and the operation can add pecks to break the chips, a chamfer on the part's edge,
and a part catcher.

```csharp
var po = new PartingOff
{
    StockDiameter = 30, ZFace = -40, BladeWidth = 3,           // InnerDiameter for a tube
    SurfaceSpeed = 120, MaxSpindleSpeed = 2500, FeedPerRev = 0.08,
    PeckDepth = 3, ChamferSize = 0.5, PartCatcherOnCode = "M10", PartCatcherOffCode = "M11",
};
po.Run();
Toolpath tp = po.GetPath();
```

* **Where:** `ZFace` is where the parted part's face will be. The part is on the +Z side
  (`PartTowardPlusZ`), so the blade's whole width cuts the stock that stays in the chuck.
  The programmed Z is the blade's corner on the part side; with
  `ReferenceOnPartSide = false` it is the other corner.
* **How far:** `EndDiameter` defaults to −0.5 for solid bar (a little past the centre, so
  no pip is left) and to 1 below the bore for a tube.
* **Speed:** constant surface speed with a spindle speed limit, written as
  `G96 D<max> S<speed>` (LinuxCNC) or as `G50 S<max>` then `G96 S<speed>` (Fanuc).
  `G97` is restored at the end. Alternatively a fixed `SpindleSpeed`. `SurfaceSpeedScale`
  is 1000 for mm with m/min, or 12 for inches with ft/min.
* **Feed:** `FeedPerRev` radially, written with `G95`. Below `SlowDownDiameter` (by default
  a quarter of the bar, or of the tube's wall above the bore) the feed is multiplied by
  `SlowDownFactor` (0.5). That is where the part is about to break off and the spindle is
  at its limit. `PartCatcherOnCode` is written there, and `PartCatcherOffCode` after the
  blade is out.
* **Pecks:** with `PeckDepth`, the blade backs off `PeckRetract` (0.2, radial) after each
  peck to break the chip.
* **Chamfer:** with `ChamferSize` c, the blade first grooves to `c + ChamferMargin` deep and
  comes out. Then it moves c toward the part and cuts the 45° chamfer with its corner,
  ending at `ZFace` and diameter D − 2c, before it parts off. The chamfer must be less than
  the blade's width (minus the 0.2 approach).
* **Codes:** `SpindleOnCode`, `SpindleOffCode`, `CoolantOnCode` and `CoolantOffCode`
  (M3, M5, M8 and M9 by default) can be changed or set to null. The writer and parser know
  the `D` word. S and D go with `G96`, `G97` and `G50` lines when the line has no M code.
  `CuttingTime` follows the spindle speed as the diameter shrinks.

### Grooving

`Grooving` cuts external (OD), internal (ID) and face grooves with a grooving blade. A
groove can be as wide as the blade or wider. The blade roughs it with side-by-side
plunges (optionally pecked), then finishes each wall and the bottom, and can cut 45°
chamfers on the top edges.

```csharp
var g = new Grooving
{
    Kind = GrooveKind.External,                       // Internal, Face
    WallLow = -20, WallHigh = -12, Top = 30, Bottom = 24,
    BladeWidth = 3, SurfaceSpeed = 150, MaxSpindleSpeed = 2500,
    FinishAllowance = 0.1, ChamferSize = 0.5, FinishFeedPerRev = 0.05,
};
g.Run();
Toolpath tp = g.GetPath();
```

* **Geometry:** the groove lies between `WallLow` and `WallHigh` and goes from `Top` (the
  surface) to `Bottom`. For external and internal grooves, the walls are Z positions and
  Top and Bottom are diameters (Bottom below Top outside, above it in a bore). For a face
  groove, the walls are diameters and Top and Bottom are Z positions. Allowances, pecks,
  chamfers and clearances are lengths, which count twice in X when radial. `Reference`
  picks the blade corner the program positions: `LowCorner` (lower Z, or the smaller
  diameter of a face groove) or `HighCorner`.
* **Roughing:** plunges from wall to wall, at most `Stepover` apart (default 0.8 × the
  blade width). With a finishing pass they leave `FinishAllowance` on the walls and the
  bottom. With `PeckDepth`, the blade backs off `PeckRetract` between pecks.
* **Finishing:** the blade goes down the low wall (cutting its chamfer with the low corner
  on the way), along the bottom to the middle, and out. Then it goes down the high wall and
  along the bottom to the middle, so each wall is finished by the corner facing it.
  `FinishFeedPerRev` sets its feed. With no allowance and no chamfer the pass is left out,
  because roughing has already reached the walls and left a flat bottom.
* **Approach:** external grooves come in from the safe diameter (`SafePosition`, by
  default the clearance diameter + 10). Internal grooves need `SafePosition`, a Z clear of
  the part: the tool goes there first, then to the clearance diameter inside the bore, and
  in along Z. Face grooves come in from a Z in front of the face. The tool leaves the same
  way it came in.
* **Speeds and codes:** the same as `PartingOff`: constant surface speed (LinuxCNC or
  Fanuc style) or a fixed speed, feed per revolution, and configurable spindle and coolant
  codes. `CuttingTime` is reported.

### Turning

`Turning` turns a profile on a lathe, outside or inside (boring). It roughs in axial
passes (like G71) down to an allowance, then makes a contour pass that removes the steps
left by roughing, then a finishing pass along the profile. The tool nose radius is
compensated in the program, and arcs come out as G2/G3 arcs.

```csharp
var profile = TurnProfile.Start(0, 0)          // (Z, radius), from the free end toward the chuck
    .LineTo(0, 8).LineTo(-1, 9).LineTo(-15, 9)  // face to the centre, chamfer, D18
    .ArcTo(-17, 11, -15, 11, false)             // R2 fillet (to, centre, ccw as drawn)
    .LineTo(-25, 13).LineTo(-32, 13).LineTo(-32, 15);
var t = new Turning(profile)                    // or TurnProfile.FromCurves(sketchCurves)
{
    StockDiameter = 30, NoseRadius = 0.8, DepthOfCut = 1.5, Allowance = 0.2,
    SurfaceSpeed = 200, MaxSpindleSpeed = 3000,
};
t.Run();
Toolpath tp = t.GetPath();
```

* **Profile:** a chain of lines and true arcs in the (Z, radius) half-section, from the
  free end toward the chuck, with Z never increasing. `TurnProfile.FromCurves` reads
  sketch curves (sketch X is Z, sketch Y is the radius) in any order and direction.
  Circles stay arcs; other curves become lines within the chord tolerance. Stock beyond
  the profile's last point is left alone, so the last element can end below the bar.
* **Nose radius compensation:** the nose path is the profile offset by the nose radius
  (plus the allowance when roughing). It is built exactly: offset lines, arcs round convex
  corners and convex arcs, smaller arcs in concave fillets, and lines meeting in concave
  corners. The program positions the imaginary tool tip (where the tool touches a face and
  a diameter, the usual point to set a tool on), so diameters and faces come out at their
  programmed values. `ProgramNoseCentre` writes the nose centre instead. The controller's
  own compensation is switched off (`G40`).
* **Roughing:** passes `DepthOfCut` deep (radial) from the stock, cut toward the chuck.
  Each pass ends where the tool meets the profile plus the allowance, then pulls off at 45°
  by `RetractDistance` and rapids back over what it has just cut. Then a contour pass
  along the allowance takes off the steps. `RoughDiameters` lists the levels that cut.
* **Finishing:** one pass along the profile at `FinishFeedPerRev`. It starts in front of
  the part (facing from the centre if the profile starts there), then climbs the last
  face out of the work. `Rough` or `Finish` can be switched off.
* **Undercuts:** a profile may dip toward the chuck only if `TrailingEdgeAngle` allows it.
  That is the angle of the insert's trailing edge to the axis, about 52° for a 35° insert
  in a 93° holder and 32° for a 55° insert; the default 0 allows no dips. Roughing reaches
  into a dip from above. A face that falls toward the chuck is refused, because it would
  need a back-facing tool.
* **Inside:** `Kind = TurnKind.Internal` with the pre-drilled bore as `StockDiameter` and
  `SafePosition`, a Z clear of the part. The tool enters and leaves along Z at a
  clearance diameter inside the bore, and arcs are mirrored (a concave fillet is G3).
* **Speeds and codes:** the same as the other lathe operations: constant surface speed or
  a fixed speed, feed per revolution, configurable spindle and coolant codes, and the
  `CuttingTime`.

### Threading

`Threading` cuts threads on a lathe with a single-point tool. Threads can be external or
internal, right- or left-hand, and multi-start. It cuts in passes of constant chip area
with radial, flank or alternating flank infeed, followed by spring passes. Every pass is
written out as spindle-synchronised moves, so no G76 cycle is needed.

```csharp
var t = new Threading
{
    Diameter = 20, Pitch = 2.5, ZStart = 0, ZEnd = -30,   // M20 x 2.5 (External = false: Diameter is the bore)
    SpindleSpeed = 600, Infeed = ThreadInfeed.Flank, PullOut = 2,
};
t.Run();
Toolpath tp = t.GetPath();   // G33 Z… K2.5 (LinuxCNC); Code = ThreadCode.G32: G32 Z… F2.5 (Fanuc)
```

* **Depth:** `ThreadDepth` defaults to ISO metric, 0.61343 P outside and 0.54127 P inside.
  The depth of pass k of n is `h·√(k/n)`, so every pass removes about the same area. n is
  chosen so the first pass is no deeper than `FirstCutDepth`, and steps smaller than
  `MinCutDepth` are merged. Then come `SpringPasses` at full depth. `PassDepths` lists
  them all.
* **Infeed:** `Radial` goes straight in. `Flank` goes along the flank at `InfeedAngle`
  (29.5° for 60° threads, like G76's compound angle), so one edge cuts. `AlternatingFlank`
  alternates the two flanks. The flank offset shifts where the helix starts, never where
  the pass ends, so every pass stays inside the final thread form and none goes past the
  thread's end.
* **Hand and starts:** a right-hand thread is cut from `ZStart` (the free end) toward
  `ZEnd` with M3. A left-hand thread is cut the other way with the same tool. Multi-start
  threads (`Starts`, lead = starts × pitch) are cut start by start within each pass, with
  the starts one pitch apart along Z.
* **Ends:** each pass starts `RunIn` (3 leads by default) before the thread, so the slide
  is up to speed, and the run-in is lengthened by the largest flank offset. With
  `PullOut`, X comes back to the surface over that length at the end, synchronised like
  a G76 chamfer. With 0 the tool goes straight out, which needs a groove or an undercut
  there.
* **Program:** fixed spindle speed (`G97`; a thread can't be cut at constant surface
  speed), diameter programming, X and Z of the tool's point. The writer and parser know
  `G33` and `G32` as threading moves (`IsThreading`). `ThreadFeed` is lead × rpm (check it
  against the machine's Z speed), and `CuttingTime` is reported.

### Facing (lathe)

`Facing` faces the end of a bar or tube on a lathe, from `StockZ` down to `FinalZ`. (For
facing on a mill, see `FaceMilling`.) It roughs in equal passes, each going from outside
the bar in to the centre, then makes a finishing pass at `FinalZ`.

```csharp
var f = new Facing
{
    StockDiameter = 30, StockZ = 2.6, FinalZ = 0, NoseRadius = 0.8,   // InnerDiameter for a tube
    SurfaceSpeed = 180, MaxSpindleSpeed = 3000,
};
f.Run();
Toolpath tp = f.GetPath();   // passes at Z1.8, 1.0, 0.2, finish at Z0, each across to X−1.6
```

* **Passes:** roughing depths are equal and no more than `DepthOfCut` (along Z), leaving
  `FinishAllowance` for the finishing pass at `FinishFeedPerRev`; with 0 there is no
  finishing pass. `Levels` lists the face Z of every pass.
* **Each pass:** the tool goes down to its Z outside the bar, then feeds in along X.
  It stops with the nose centre on the axis, so no pip is left, or for a tube
  `Overtravel` past the bore. Then it backs off the face by `RetractDistance` and rapids
  out over what it has just cut.
* **Nose radius:** the program positions the imaginary tip, so the face comes out at the
  programmed Z and the tip ends at X = −2 × nose radius. `ProgramNoseCentre` writes the
  nose centre instead.
* **Speeds and codes:** the same as the other lathe operations. Constant surface speed
  reaches its spindle speed limit near the centre, and `CuttingTime` follows it.

### Drilling on the lathe

`LatheDrilling` drills on the spindle axis (X0, a drill in the turret or the tailstock),
feeding along Z into the end of the part. (For holes drilled on a mill, see `Drilling`.)

```csharp
var d = new LatheDrilling
{
    DrillDiameter = 12, ZStart = 0, ZBottom = -25, SurfaceSpeed = 25, FeedPerRev = 0.15,
    Peck = LathePeck.ChipBreak, PeckDepth = 8, PeckReduction = 0.8, FullRetractEvery = 3,
};
d.Run();
Toolpath tp = d.GetPath();
```

* **Depth:** `ZBottom` is where the full diameter ends by default, so the tip goes deeper
  by the point's length (`(D/2) / tan(PointAngle/2)`, 0.30 D at 118°). With
  `BottomIsFullDiameter = false` it is the tip itself. A `Through` hole's `ZBottom` is the
  far face: the drill goes on until the full diameter is `BreakthroughDistance` past it,
  and from where the tip reaches the far face the feed is multiplied by
  `BreakthroughFeedFactor` (0.5).
* **Pecks:** `ChipBreak` backs off `ChipBreakRetract` after each peck (like G73), and with
  `FullRetractEvery` it also comes out of the hole every so many pecks. `FullRetract`
  comes out to the R plane after every peck and rapids back to `PeckClearance` above the
  last depth (like G83). Pecks start at `PeckDepth` (by default the drill's diameter),
  get smaller by `PeckReduction` down to `MinPeckDepth`, and a tiny last bit is joined to
  the peck before. `PeckDepths` lists them.
* **Program:** the moves are written out (G0/G1 along Z at X0), because lathe
  controllers differ in their axial drilling cycles. The spindle turns at a fixed speed
  (`G97`; constant surface speed makes no sense on the axis): `SpindleSpeed`, or worked
  out from `SurfaceSpeed` at the drill's diameter. Feed is per revolution (`G95`). An
  optional `Dwell` at the bottom of a blind hole is written as `G4 P` in seconds.
  `CuttingTime` is reported.

### Cutters

`CylCutter(d, L)`, `BallCutter(d, L)`, `BullCutter(d, r, L)`, `ConeCutter(d, halfAngle, L)`
and the composite `CylConeCutter`, `BallConeCutter`, `BullConeCutter`, `ConeConeCutter`.
**Cone angles are half angles in radians** (a 90° V-bit has `Math.PI / 4`).
`CutterFactory.FromTool(new ToolDefinition("vbit", 6) { CuttingEdgeAngle = 90 })` takes full
angles in degrees, as tool libraries store them. `cutter.ToSolid()` returns the cutter as a
SolveSpace `Solid` of revolution (mesh for display or simulation).

### Performance, progress and cancellation

`BatchDropCutter`, `PathDropCutter`, `BatchPushCutter` and `Waterline` run in parallel on all
cores (`op.MaxDegreeOfParallelism = 1` for a single thread; the results are identical).
`op.SetProgressCallback((done, total) => ...)`: return `false` to cancel; the operation then
throws `OperationCanceledException`. In the example (3,100 triangles), 4,400 drop-cutter
points take about 0.2 s and ten waterline levels with 0.5 mm sampling about 1.2 s, and the
pocket (three levels, nine passes each) about 0.2 s.

### Units

The library does not care about units. Feed rates are written to G-code as given (G-code
expects units per minute; freecamlib used FreeCAD's mm/s).

## Correspondence with freecamlib / opencamlib

| freecamlib (Python, FreeCAD)              | SolveSpace.Net.CAM                                        |
|-------------------------------------------|-----------------------------------------------------------|
| `FreeCAD.Vector` + `geometry` functions   | `SolveSpace.Geometry.Vector` + `VectorOps` (immutable)    |
| `FreeCAD.BoundBox`                        | `BBox` (`STLSurf.Bb`, `Triangle.Bb`)                      |
| `STLSurf.fromMesh/fromShape/fromFile`     | `STLSurf.FromMesh/FromShell/FromSolid/FromFile/FromObject`|
| `surfaceFromObject(obj)`                  | `STLSurf.FromObject(obj)`, `op.SetSTL(object)`            |
| `Path.Path`, `Path.Command`               | `Toolpath`, `ToolpathCommand` (+ G-code text)             |
| `SpanPath.fromPath / fromShape`           | `SpanPath.FromToolpath / FromBeziers / FromPolygon`       |
| `EdgeSpan` (Part edge)                    | `BezierSpan` (`SBezier`)                                  |
| `pathFromCLPoints/Polylines/Loops`        | `ToolpathBuilder.FromCLPoints/FromPolylines/FromLoops`    |
| `filterCollinear`                         | `Filters.FilterCollinear`                                 |
| `zigzagLines/zigzagPath`                  | `Patterns.ZigzagLines/ZigzagPath` (+ `SPolygon` regions)  |
| `dropCutterPath`, `waterlinePath`, …      | `CamOperations.DropCutterPath`, `WaterlinePath`, …        |
| `cutterFromTool(toolController)`          | `CutterFactory.FromTool(ToolDefinition)`                  |
| `cutter.toShape()` (Part solid)           | `cutter.ToSolid()` (SolveSpace `Solid`)                   |
| `RuntimeError` on cancel                  | `OperationCanceledException`                              |
| `CCPoint` (shared position)               | `CCPoint` immutable record struct                         |
| `run2()`                                  | `Run2()` = `Run()` (SimpleWeave)                          |

What comes from the SolveSpace.Net packages and what is implemented here:

* **Used from the packages:** vectors, quaternions, bounding boxes, mesh triangles and meshes
  (`SMesh`, STL output), shells and solids as model sources, curves (`SBezier`, arcs via
  `IsCircle`) as input paths, `SPolygon`/`SContour` for regions, waterline output and loop
  orientation (`SignedAreaProjdToNormal`), `SolidBuilder.Revolve` for cutter solids.
* **Implemented here:** the triangle kd-tree. SolveSpace.Net.Sketch's `KdNodeEdges` indexes
  edges for crossing tests; the CAM algorithms need a search over triangle bounding boxes along
  a chosen pair of axes. Also implemented here: an STL reader, the toolpath/G-code model, and
  all CAM algorithms.

The fixes freecamlib made to opencamlib's algorithms are kept: the cone facet contact, the
composite cutter running all three drop tests, barycentric facet-push tests for vertical
facets, the cone edge hyperbola, the adaptive waterline that no longer loses fibers, full
circles in G2/G3, and the full length for composite sub-cutters.

## Building and testing

```
dotnet build SolveSpace.Net.CAM.slnx
dotnet test  SolveSpace.Net.CAM.slnx
dotnet run --project examples/SolveSpace.Net.CAM.Example [output-folder]
dotnet pack  src/SolveSpace.Net.CAM -c Release
```

The tests port all of freecamlib's tests and add new ones. All 9 cutter types are compared
with a brute-force reference drop-cutter, including triangles with horizontal and vertical
edges and vertical facets. Push-cutter intervals are checked against drop-cutter heights.
Waterlines are checked around boxes for four cutters, around two islands built by an
`SShell.Union`, and around a sphere, with analytic distances. Parallel results are checked
against sequential ones. Other tests cover cancellation, G-code round trip, SolveSpace curves
as input paths, zigzag over a polygon with a hole, the STL round trip, and cutter solids.
Pockets (rectangle, L shape, island, a region that splits, a skewed quadrilateral; both
patterns) are checked against a brute-force distance to the walls: no tool position closer
than the radius, and every point the tool can reach is cut. Adaptive clearing gets the same
checks on the same shapes, with helixes and arcs included. Its width of cut is also
measured with an independent material model. Other tests cover the helix ramp, separate
areas, allowance, island direction, progress and cancellation. Trochoidal slots (straight,
90° corner, acute bend, zigzag, ring) are checked against the exact distance to the centre
line: nothing outside the slot is cut, the whole slot is cut, and the width of cut stays
within the advance. Every drilling cycle is checked, with G98 and with G99, by running the
expanded program. The checks: no sideways move below the R plane, only vertical moves
below the stock top, every hole drilled once to its depth, pecks no deeper than Q, and
travel at the right height. The canned G-code, written out and parsed back, must expand
to the same moves. Thread milling is checked for all eight combinations of internal or
external, right or left hand, and climb or conventional. The arcs are read back from the
G-code: the helix rises or falls one pitch per turn according to the hand, and its
direction puts the material on the right exactly when climb milling. The checks also
cover the whole thread length, no move past the finished diameter, and tangential leads.
Engraving is checked against its input: joined chains, cut points on the curves, every curve
covered, exact arcs, depth passes back and forth, ordering, and projection onto flat and
sloped surfaces. V-carving (rectangle, triangle, L shape, frame with a hole, annulus from
polygons, arrow; 90° and 60° bits, with and without a depth limit) is checked with a
brute-force distance to the outline. At every point the tip passes, the cone stays inside
the outline and no deeper than the ideal V. On a grid over the region, the depth the cone
carves is compared with the ideal V: within one grid cell's worth (about 0.01) without a
depth limit, and within the ridge height with one. Face milling is checked on five shapes
with every pattern, at 0° and 30°. At every level each point of the region must be within
the cutter radius of a feed move. The tool may go down only at least the overrun away from
the region, and sideways rapids must stay above the stock. The tests also check the
levels, even spacing, overrun, climb direction and the spiral's turn. Chamfering is
checked on parts (a plate with a hole, an L shape, a skewed outline) and on pockets
(rectangular and round), with 90° and 60° bits. Random points of material near the edges,
at random depths, are tested against the cone at every tool position. A point that is cut
must lie inside the ideal chamfer. A point that is not cut must lie outside it, except
near concave corners. Contour milling is checked on the same parts and pockets with every
entry. No tool position below the top comes nearer to a wall than radius plus allowance,
and at the bottom every wall point is reached except in corners the tool cannot enter.
The tests also check that holes come first, climb directions, tangent lead arcs, ramps no
steeper than the angle, tab lengths and heights, radial passes and level-first order.
Rest machining is checked on the five pocket shapes after a 10 mm tool and after an 8 mm
tool that left allowance. The model is the pocket floor on a grid: the big tool's ideal
cut is removed by brute force, then the new tool's discs along the passes. Every point
the small tool can reach must end up cut, with no tool position nearer to a wall than
radius plus allowance. Other tests check the four corners of a rectangle, cutting from
the inside out, no passes where only negligible slivers remain, and a ramped whole ring
when the walls carry allowance. Helical boring is checked from a hole just wider than the
tool to one six times wider, with allowance, finishing and conventional milling. No tool
position goes past the wall, and the wall is reached. Every helix arc is centred on the
hole, turns the right way and drops no more than the pitch allows. At the bottom, every
point of the floor is within the cutter radius of a tool position. The tests also check
the helix radii, per-hole sizes and bottoms, holes found from circles, and the hole order.
Slot milling is checked along a straight line, an L, an acute zigzag and a closed ring,
with slots as wide as the tool, wider with side passes, and wider still with allowance and
finishing. No tool position below the top is farther from the centre line than allowed.
At the bottom every point of the slot is within the tool. Ramps are no steeper than the
angle. The tests also check side-pass spacing and direction, arcs on the centre pass, and
invalid settings. Tapping is checked in every mode, right and left hand, with and without
pecks, and with G98 and G99, by running the expanded program like a machine. Every hole
is tapped to its depth. Below R the tool moves only up and down, at `pitch × rpm`, going
down with the spindle forward and coming out reversed. Every peck starts at R and goes at
most the peck depth deeper. The spindle ends stopped. The program, written as text and
parsed back, expands to the same moves. Thread whirling is checked with right- and
left-hand threads, one to three starts, reversed C and both feed modes, by running the
program like a machine. Every move that turns C follows the helix (degrees per Z = 360 /
lead) and takes exactly its turns divided by the workpiece rpm. Each start crosses the
thread start at 360° × start / starts, and every pass of a start is on the same helix.
The infeed is only at the run-in point, and no rapid goes below the clearance diameter.
The tests also check the speeds and helix angle, the pass depths (equal steps of chip
area, ending at the minor diameter), the machine codes and their order, the B and C words
written and parsed back, C never unwinding between passes, threads cut toward +Z, and
invalid settings. Knurling is checked by forming and by cutting, with one to three
passes, per revolution and per minute, toward −Z and +Z, and as a plunge knurl shorter
than the wheel. The program is run like a lathe. At full depth the wheel covers the
whole knurl, and it never goes past `ZEnd`. A form wheel stays partly on the work while
it is below the blank and goes deeper only at the ends of its travel. A cut knurl is set
to depth only in the air. Rapids stay above the clearance diameter, except when
retracting straight out. The time on the work matches `CuttingTime`. The tests also check
tracking diameters and errors for straight and diamond knurls, the default depths,
back-and-forth versus one-way passes, the codes and feeds in both feed modes, and invalid
settings. Parting off is checked on solid bar and a tube, with and without a chamfer and
pecks, with the part on either side and either corner as the reference. The program is
run like a lathe, and no point of any move enters the parted part, which is the stock
beyond the face, outside the bore and the chamfer. The blade cuts through to the end
diameter with its corner on the face. Feeds are halved exactly below the slow-down
diameter. Pecks go no deeper than the peck depth and back off by the retract. Rapids
enter the stock only to back out. The chamfer is a true 45° move onto the face, after the
deeper relief groove. The tests also check the codes and their order (LinuxCNC and Fanuc
constant surface speed, fixed speed, coolant, part catcher at the slow-down diameter), the
round trip with the D word, the time at fixed and constant surface speed, the reference
corner, and invalid settings. Grooving is checked on external, internal and face grooves,
as wide as the blade and wider, with and without allowance, chamfers and pecks, and with
either reference corner. The program is mapped back to groove coordinates in the test,
independently of the class. No move cuts anything outside the finished groove (chamfers
included), roughing never cuts into the allowance, and rapids in the material only back
out. Every point of the groove, chamfers included, is under the blade at some point, and
pecks and plunge spacing stay within their limits. The tests also check the finishing
order from each wall to the middle, the approach and exit for each kind, the time, the
codes and the round trip, and invalid settings. Turning is checked on a shaft (face to
the centre, chamfer, concave fillet, taper, shoulder), a ball end, a profile with a dip,
and a bore. Each is checked roughed and finished, roughed only, finished only, and
programmed at the nose centre. The program is run like a lathe, with arcs taken from
their R word and the tip turned back into the nose centre. The nose never comes nearer
to the profile than its radius (the closest is exactly the radius) and is never inside
the part. Roughing never cuts into the allowance. Rapids never touch stock that is still
there, modelling the nose and the insert above it. After roughing nothing is left, apart
from the corners the nose cannot reach. The finishing (or contour) pass touches every
point of the profile the nose can reach. The tests also check exact arcs (G2/G3 with the
right radii, mirrored inside), the pass levels, the programmed diameters and faces,
profiles read from sketch curves, and invalid profiles and settings. Threading is checked
on external and internal, right- and left-hand, one- to three-start threads, with radial,
flank and alternating infeed, G33 and G32, and with and without a pull-out. Every pass is
at its depth with the lead, starts a full run-in before the thread, ends exactly at the
thread's end, and pulls out to the surface. Taking the helix's phase from the start Z,
every pass lies inside the final thread form, always on the same flank for flank infeed
and alternating for alternating infeed, and the starts are one pitch apart. Rapids move
along Z only at the clearance diameter, and the tool goes in to depth only before the
thread. The tests also check the constant chip area of the depths, the minimum step and
spring passes, the codes and round trip, the time, and invalid settings. Facing is checked
on solid bar and a tube, with and without a finishing pass, programmed at the tip and at
the nose centre. The nose never goes below the finished face, and roughing never goes into
the allowance. Every pass runs from clear outside the bar to the axis (or past the bore)
along a single Z, so the whole face is cut. Rapids cross the stock only above what has
been cut, and go down only outside the bar. The passes are equal and no deeper than the
depth of cut, and the last is at the final Z. The tests also check the programmed Z and X,
the time at a fixed speed, the round trip, and invalid settings. Drilling on the lathe is
checked without pecks, with chip-breaking pecks (also smaller with depth, and with a full
retract every third peck), and with full-retract pecks, for blind and through holes. The
drill stays on the axis below the R plane, and its tip reaches the bottom with the point
(or the breakthrough) allowed for. Each peck takes no more new material than planned.
Rapids never go into uncut material and come back short of the bottom. Chip breaks and
full retracts come where they should. A through hole is fed at half speed exactly from
the far face. The tests also check the point length, the rpm from the cutting speed, the
codes and their order, the dwell, the time, the round trip, smaller pecks with a minimum,
and invalid settings.

## License

GPL-3.0-or-later. opencamlib and freecamlib are LGPL-2.1-or-later, and the SolveSpace.Net
packages are GPL-3.0-or-later, so the combined work is distributed under GPLv3 (see
[LICENSE](LICENSE)).
