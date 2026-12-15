using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// Expands canned drilling cycles into the moves they stand for, for controllers without
/// canned cycles and for simulation. Semantics as in LinuxCNC (absolute distances, XY plane):
/// </summary>
/// <remarks>
/// <list type="bullet">
/// <item>Before each hole: if the tool is below the retract plane R, rapid up to R; rapid
/// to X Y; rapid down to R.</item>
/// <item>G81 feed to Z, rapid out. G82: dwell P at the bottom. G83: pecks of Q, rapid out to
/// R after each, rapid back to <c>peckClearance</c> above the last depth. G73: pecks of Q,
/// backing off <c>chipBreakRetract</c> after each. G85 feed in and out. G89: dwell, then
/// feed out. G86: spindle stop (M5) at the bottom, rapid out, spindle on (M3). G84
/// (right-hand tap) and G74 (left-hand): feed in, reverse the spindle (M4 / M3), feed out,
/// restore it. With Q they peck: each peck feeds in, reverses and feeds back out to R.
/// After M29 (Fanuc rigid tapping mode, until G80) the same moves are synchronised with the
/// spindle by the controller; M29 is not copied.</item>
/// <item>G33.1 (LinuxCNC rigid tapping): from the current position feed to Z at K per
/// revolution (F = K × the last S), reverse the spindle, feed back to the start height and
/// restore the spindle.</item>
/// <item>After each hole: G98 returns to the Z the tool was at before the first cycle of
/// the run (if above R), G99 to R. G98 is the initial mode.</item>
/// <item>Z, R, Q, P and F are kept from the previous cycle when omitted. G80 or any move
/// ends the run; G80, G98 and G99 are not copied to the output.</item>
/// </list>
/// </remarks>
public static class CannedCycles
{
    /// <param name="path">A toolpath with canned cycles.</param>
    /// <param name="peckClearance">G83: how far above the last depth the tool rapids back down.</param>
    /// <param name="chipBreakRetract">G73: how far the tool backs off after each peck.</param>
    /// <exception cref="InvalidOperationException">A cycle without a position, depth or
    /// retract plane, a peck cycle without Q, or Z above R.</exception>
    public static Toolpath Expand(Toolpath path, double peckClearance = 0.25, double chipBreakRetract = 0.25)
    {
        var tp = new Toolpath();
        double? x = null, y = null, z = null;  // current position (unknown until set)
        double? feed = null;
        bool g98 = true;
        double? initialZ = null;               // Z before the first cycle of a run
        double? cz = null, cr = null, cq = null, cp = null;  // sticky cycle words
        double? speed = null;                  // last spindle speed
        bool reverse = false;                  // spindle turning M4

        foreach (ToolpathCommand c in path.Commands)
        {
            string n = c.NormalizedName;
            if (c.F is double f) feed = f;
            if (c.S is double sp) speed = sp;
            if (n == "M3") reverse = false;
            if (n == "M4") reverse = true;
            if (n == "G98") { g98 = true; continue; }
            if (n == "G99") { g98 = false; continue; }
            if (n == "G80") { initialZ = null; continue; }
            if (n == "M29") continue;
            if (c.IsRigidTap)
            {
                double k = c.K is double kk && kk > 0 ? kk : throw new InvalidOperationException("G33.1: K (pitch) must be > 0");
                double tz = c.Z ?? throw new InvalidOperationException("G33.1: no Z");
                double sx = x ?? throw new InvalidOperationException("G33.1: the tool position is not known");
                double sy = y ?? throw new InvalidOperationException("G33.1: the tool position is not known");
                double sz = z ?? throw new InvalidOperationException("G33.1: the tool height is not known");
                if (c.X is double cx && Math.Abs(cx - sx) > 1e-9 || c.Y is double cyy && Math.Abs(cyy - sy) > 1e-9)
                    throw new InvalidOperationException("G33.1: X and Y must be the current position");
                if (tz > sz) throw new InvalidOperationException("G33.1: Z is above the start");
                double? syncFeed = speed is double rpm ? k * rpm : null;
                tp.Add(ToolpathCommand.Linear(new Vector(sx, sy, tz), syncFeed));
                tp.Add(ToolpathCommand.Code(reverse ? "M3" : "M4"));
                tp.Add(ToolpathCommand.Linear(new Vector(sx, sy, sz), syncFeed));
                tp.Add(ToolpathCommand.Code(reverse ? "M4" : "M3"));
                if (syncFeed is not null) feed = syncFeed;
                continue;
            }
            if (!c.IsCannedCycle)
            {
                tp.Add(c);
                if (c.IsMove)
                {
                    x = c.X ?? x; y = c.Y ?? y; z = c.Z ?? z;
                    initialZ = null;
                }
                continue;
            }

            cz = c.Z ?? cz; cr = c.R ?? cr; cq = c.Q ?? cq; cp = c.P ?? cp;
            double hx = c.X ?? x ?? throw new InvalidOperationException($"{n}: no X position");
            double hy = c.Y ?? y ?? throw new InvalidOperationException($"{n}: no Y position");
            double bottom = cz ?? throw new InvalidOperationException($"{n}: no Z (hole bottom)");
            double r = cr ?? throw new InvalidOperationException($"{n}: no R (retract plane)");
            if (bottom > r) throw new InvalidOperationException($"{n}: Z {bottom} is above R {r}");
            double cur = z ?? throw new InvalidOperationException($"{n}: the tool height is not known");
            initialZ ??= cur;

            // to the hole, never below R
            if (cur < r) { tp.Add(ToolpathCommand.Rapid(z: r)); cur = r; }
            tp.Add(ToolpathCommand.Rapid(hx, hy));
            if (cur > r) tp.Add(ToolpathCommand.Rapid(z: r));

            Vector At(double zz) => new(hx, hy, zz);
            void Feed(double zz) => tp.Add(ToolpathCommand.Linear(At(zz), feed));
            void RapidZ(double zz) => tp.Add(ToolpathCommand.Rapid(z: zz));
            void DwellIfAny() { if (cp is double p && p > 0) tp.Add(ToolpathCommand.Dwell(p)); }
            double q() => cq is double qq && qq > 0 ? qq : throw new InvalidOperationException($"{n}: Q (peck) must be > 0");

            bool feedOut = false;
            switch (n)
            {
                case "G81":
                    Feed(bottom);
                    break;
                case "G82":
                    Feed(bottom);
                    DwellIfAny();
                    break;
                case "G83":
                {
                    double depth = r, step = q();
                    while (depth > bottom)
                    {
                        if (depth < r) RapidZ(Math.Min(r, depth + peckClearance));
                        depth = Math.Max(bottom, depth - step);
                        Feed(depth);
                        if (depth > bottom) RapidZ(r);
                    }
                    break;
                }
                case "G73":
                {
                    double depth = r, step = q();
                    while (depth > bottom)
                    {
                        depth = Math.Max(bottom, depth - step);
                        Feed(depth);
                        if (depth > bottom) RapidZ(Math.Min(r, depth + chipBreakRetract));
                    }
                    break;
                }
                case "G85":
                    Feed(bottom);
                    Feed(r);
                    feedOut = true;
                    break;
                case "G89":
                    Feed(bottom);
                    DwellIfAny();
                    Feed(r);
                    feedOut = true;
                    break;
                case "G86":
                    Feed(bottom);
                    tp.Add(ToolpathCommand.Code("M5"));
                    RapidZ(r);
                    tp.Add(ToolpathCommand.Code("M3"));
                    feedOut = true;
                    break;
                case "G84":
                case "G74":
                {
                    // with Q: pecks, each fed back out to R
                    double depth = r, step = cq ?? 0;
                    if (step <= 0) step = r - bottom;
                    while (depth > bottom)
                    {
                        depth = Math.Max(bottom, depth - step);
                        Feed(depth);
                        if (depth <= bottom) DwellIfAny();
                        tp.Add(ToolpathCommand.Code(n == "G84" ? "M4" : "M3"));
                        Feed(r);
                        tp.Add(ToolpathCommand.Code(n == "G84" ? "M3" : "M4"));
                    }
                    feedOut = true;
                    break;
                }
                default:
                    throw new InvalidOperationException($"{n} cannot be expanded");
            }

            // retract: G98 to the initial height (if above R), G99 to R
            double top = g98 ? Math.Max(initialZ.Value, r) : r;
            if (!feedOut || top > r) RapidZ(top);
            x = hx; y = hy; z = top;
        }
        return tp;
    }
}
