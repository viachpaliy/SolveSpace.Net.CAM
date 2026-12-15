using System.Globalization;
using System.Text;
using SolveSpace.Geometry;

namespace SolveSpace.CAM;

/// <summary>
/// One toolpath command: a move (<c>G0</c>, <c>G1</c>, <c>G2</c>, <c>G3</c>), a canned
/// drilling cycle (<c>G73</c>, <c>G74</c>, <c>G81</c>–<c>G89</c>), rigid tapping
/// (<c>G33.1</c>), any other code with
/// optional words, or a comment. Takes the place of FreeCAD's <c>Path.Command</c>. Coordinates
/// that are <see langword="null"/> are not written (modal, as in G-code).
/// </summary>
public sealed record ToolpathCommand
{
    /// <summary>The command name: "G0", "G1", "G2", "G3", or any other G/M code.</summary>
    public string Name { get; init; } = "G1";
    public double? X { get; init; }
    public double? Y { get; init; }
    public double? Z { get; init; }
    /// <summary>Rotary axis B in degrees (e.g. the tilt of a whirling head).</summary>
    public double? B { get; init; }
    /// <summary>Rotary axis C in degrees (e.g. the workpiece spindle of a lathe in C-axis mode).</summary>
    public double? C { get; init; }
    /// <summary>Arc centre offsets relative to the start point (G2/G3).</summary>
    public double? I { get; init; }
    public double? J { get; init; }
    /// <summary>Distance per spindle revolution of a synchronised move (G33.1: the thread pitch).</summary>
    public double? K { get; init; }
    /// <summary>Retract plane of a canned cycle.</summary>
    public double? R { get; init; }
    /// <summary>Peck increment of a canned cycle (G73, G83).</summary>
    public double? Q { get; init; }
    /// <summary>Dwell (G4, G82, G89), written as given: seconds on LinuxCNC and grbl.</summary>
    public double? P { get; init; }
    /// <summary>D word, e.g. the spindle speed limit of LinuxCNC's <c>G96 D… S…</c>.</summary>
    public double? D { get; init; }
    /// <summary>Feed rate, written as given.</summary>
    public double? F { get; init; }
    /// <summary>Spindle speed (rpm), e.g. with M3, M4 or M29.</summary>
    public double? S { get; init; }
    /// <summary>For a comment line (<see cref="Name"/> is empty).</summary>
    public string? Comment { get; init; }

    /// <summary>True for G0/G1/G2/G3.</summary>
    public bool IsMove => NormalizedName is "G0" or "G1" or "G2" or "G3";

    /// <summary>True for rigid tapping (G33.1): down to Z synchronised with the spindle at K
    /// per revolution, spindle reversed, back out to the start height.</summary>
    public bool IsRigidTap => NormalizedName == "G33.1";

    /// <summary>True for a spindle-synchronised threading move: G33 (LinuxCNC, K = distance
    /// per revolution) or G32 (Fanuc, F = lead).</summary>
    public bool IsThreading => NormalizedName is "G33" or "G32";

    /// <summary>True for a canned drilling cycle (G73, G74, G81–G89).</summary>
    public bool IsCannedCycle => NormalizedName is "G73" or "G74" or "G81" or "G82" or "G83" or "G84"
                                                 or "G85" or "G86" or "G87" or "G88" or "G89";

    /// <summary>The name with leading zeros removed ("G01" → "G1").</summary>
    public string NormalizedName
    {
        get
        {
            string n = Name.ToUpperInvariant();
            if (n.Length > 1 && (n[0] == 'G' || n[0] == 'M') && int.TryParse(n.AsSpan(1), out int k))
                return $"{n[0]}{k}";
            return n;
        }
    }

    public static ToolpathCommand Rapid(double? x = null, double? y = null, double? z = null) =>
        new() { Name = "G0", X = x, Y = y, Z = z };

    public static ToolpathCommand Rapid(Vector p) => Rapid(p.X, p.Y, p.Z);

    public static ToolpathCommand Linear(Vector p, double? feed = null) =>
        new() { Name = "G1", X = p.X, Y = p.Y, Z = p.Z, F = feed };

    /// <summary>A clockwise (G2) or counter-clockwise (G3) arc to <paramref name="end"/>
    /// around <paramref name="center"/>, seen from +Z.</summary>
    public static ToolpathCommand Arc(Vector start, Vector end, Vector center, bool ccw, double? feed = null) =>
        new()
        {
            Name = ccw ? "G3" : "G2",
            X = end.X, Y = end.Y, Z = end.Z,
            I = center.X - start.X, J = center.Y - start.Y,
            F = feed,
        };

    public static ToolpathCommand FromComment(string text) => new() { Name = "", Comment = text };

    /// <summary>A canned cycle (e.g. "G83") at (<paramref name="x"/>, <paramref name="y"/>)
    /// down to <paramref name="z"/>, starting from the retract plane <paramref name="r"/>.</summary>
    public static ToolpathCommand Cycle(string name, double x, double y, double z, double r,
                                        double? q = null, double? p = null, double? feed = null) =>
        new() { Name = name, X = x, Y = y, Z = z, R = r, Q = q, P = p, F = feed };

    /// <summary>A dwell (G4).</summary>
    public static ToolpathCommand Dwell(double p) => new() { Name = "G4", P = p };

    /// <summary>A command without words, such as "G80", "G98" or "M3"; with a spindle speed
    /// if <paramref name="s"/> is given ("M3 S800", "M29 S500").</summary>
    public static ToolpathCommand Code(string name, double? s = null) => new() { Name = name, S = s };

    /// <summary>Rigid tapping (LinuxCNC G33.1) from the current position down to
    /// <paramref name="z"/> at <paramref name="pitch"/> per spindle revolution, and back.</summary>
    public static ToolpathCommand RigidTap(double z, double pitch) => new() { Name = "G33.1", Z = z, K = pitch };

    /// <summary>The G-code line.</summary>
    public string ToGCode(int decimals = 4)
    {
        // G-code comments cannot nest: parentheses inside become brackets
        string? comment = Comment?.Replace('(', '[').Replace(')', ']');
        if (comment is not null && Name.Length == 0) return $"({comment})";
        var sb = new StringBuilder(Name);
        string fmt = "0." + new string('#', Math.Max(1, decimals));
        void Word(char c, double? v)
        {
            if (v is not double d) return;
            string t = d.ToString(fmt, CultureInfo.InvariantCulture);
            if (t == "-0") t = "0";   // a tiny negative value rounds to "-0"
            sb.Append(' ').Append(c).Append(t);
        }
        Word('X', X);
        Word('Y', Y);
        Word('Z', Z);
        Word('B', B);
        Word('C', C);
        Word('I', I);
        Word('J', J);
        Word('K', K);
        Word('R', R);
        Word('Q', Q);
        Word('P', P);
        Word('D', D);
        Word('S', S);
        Word('F', F);
        if (comment is not null) sb.Append(" (").Append(comment).Append(')');
        return sb.ToString().TrimStart();
    }

    public override string ToString() => ToGCode();
}

/// <summary>A list of <see cref="ToolpathCommand"/>s; takes the place of FreeCAD's
/// <c>Path.Path</c>.</summary>
public sealed class Toolpath
{
    public List<ToolpathCommand> Commands { get; } = new();

    public Toolpath() { }

    public Toolpath(IEnumerable<ToolpathCommand> commands) { Commands.AddRange(commands); }

    public void Add(ToolpathCommand c) => Commands.Add(c);

    public void AddRange(IEnumerable<ToolpathCommand> c) => Commands.AddRange(c);

    public int Count => Commands.Count;

    /// <summary>The toolpath as G-code, one command per line.</summary>
    public string ToGCode(int decimals = 4) =>
        string.Join(Environment.NewLine, Commands.Select(c => c.ToGCode(decimals))) + Environment.NewLine;

    /// <summary>Writes the G-code to a file.</summary>
    public void WriteGCode(string filename, int decimals = 4) => File.WriteAllText(filename, ToGCode(decimals));

    /// <summary>
    /// Parses G-code: G0/G1/G2/G3, the canned cycles G73, G74, G81–G89 (modal: a line
    /// with only coordinates repeats the active one; G80 cancels a cycle) and G33.1, with
    /// X, Y, Z, B, C, I, J, K, R, Q, P, D, F words; an S word goes with the line's M code (else G96, G97 or G50), a D word with G96; G4 dwells with P; comments in parentheses or after ';' are kept as
    /// comment commands; other codes are kept by name.
    /// </summary>
    public static Toolpath ParseGCode(string text)
    {
        var tp = new Toolpath();
        string modal = "G0";
        foreach (string raw in text.Split('\n'))
        {
            string line = raw.Trim();
            string? comment = null;
            int sc = line.IndexOf(';');
            if (sc >= 0)
            {
                comment = line[(sc + 1)..].Trim();
                line = line[..sc];
            }
            var clean = new StringBuilder();
            int depth = 0;
            var paren = new StringBuilder();
            foreach (char ch in line)
            {
                if (ch == '(') { depth++; continue; }
                if (ch == ')') { depth = Math.Max(0, depth - 1); continue; }
                if (depth > 0) paren.Append(ch);
                else clean.Append(ch);
            }
            if (paren.Length > 0) comment = comment is null ? paren.ToString() : paren + " " + comment;

            var words = Tokenize(clean.ToString());
            string? name = null;
            var vals = new Dictionary<char, double>();
            var other = new List<string>();
            foreach (var (letter, value) in words)
            {
                if (letter == 'G')
                {
                    int g = (int)Math.Round(value);
                    if (Math.Abs(value - g) < 1e-9 && g is 0 or 1 or 2 or 3 or 32 or 33 or 73 or 74 or (>= 81 and <= 89))
                    {
                        name = modal = $"G{g}";
                    }
                    else if (Math.Abs(value - 33.1) < 1e-9)
                    {
                        name = "G33.1";
                    }
                    else
                    {
                        if (Math.Abs(value - 80) < 1e-9) modal = "G0";   // cycle cancelled
                        other.Add($"G{value.ToString(CultureInfo.InvariantCulture)}");
                    }
                }
                else if (letter == 'M' || letter == 'T' || letter == 'N')
                {
                    if (letter != 'N') other.Add($"{letter}{value.ToString(CultureInfo.InvariantCulture)}");
                }
                else
                {
                    vals[letter] = value;
                }
            }
            double? Get(char c) => vals.TryGetValue(c, out double v) ? v : null;
            bool hasCoord = vals.ContainsKey('X') || vals.ContainsKey('Y') || vals.ContainsKey('Z')
                            || vals.ContainsKey('B') || vals.ContainsKey('C');
            bool motion = name is not null || hasCoord;
            // S goes with the first M code on the line (M3 S800), else with a spindle speed
            // code (G96 D2500 S200, G97 S800, G50 S3000), else with the motion; D goes with G96
            double? spindle = Get('S'), dWord = Get('D');
            static bool SpeedCode(string o) => o is "G96" or "G97" or "G50";
            bool hasM = other.Any(o => o.StartsWith('M'));
            foreach (string o in other)
            {
                bool takesS = hasM ? o.StartsWith('M') : SpeedCode(o);
                double? sw = spindle is not null && takesS ? spindle : null;
                if (sw is not null) spindle = null;
                double? dw = dWord is not null && o == "G96" ? dWord : null;
                if (dw is not null) dWord = null;
                tp.Add(o == "G4" ? ToolpathCommand.Dwell(Get('P') ?? 0) : new ToolpathCommand { Name = o, S = sw, D = dw });
            }
            if (motion)
            {
                tp.Add(new ToolpathCommand
                {
                    Name = name ?? modal,
                    X = Get('X'), Y = Get('Y'), Z = Get('Z'), B = Get('B'), C = Get('C'),
                    I = Get('I'), J = Get('J'), K = Get('K'), R = Get('R'), Q = Get('Q'), P = Get('P'), D = dWord, F = Get('F'),
                    S = spindle,
                });
            }
            else if (spindle is not null) tp.Add(new ToolpathCommand { Name = "", S = spindle });
            if (comment is not null && comment.Length > 0) tp.Add(ToolpathCommand.FromComment(comment));
        }
        return tp;
    }

    private static List<(char, double)> Tokenize(string s)
    {
        var result = new List<(char, double)>();
        int i = 0;
        while (i < s.Length)
        {
            char c = char.ToUpperInvariant(s[i]);
            if (!char.IsLetter(c))
            {
                i++;
                continue;
            }
            int j = i + 1;
            while (j < s.Length && (char.IsWhiteSpace(s[j]))) j++;
            int start = j;
            while (j < s.Length && (char.IsDigit(s[j]) || s[j] is '.' or '-' or '+')) j++;
            if (j > start &&
                double.TryParse(s.AsSpan(start, j - start), NumberStyles.Float, CultureInfo.InvariantCulture, out double v))
                result.Add((c, v));
            i = j;
        }
        return result;
    }

    /// <summary>True if the toolpath contains canned drilling cycles or rigid tapping (G33.1).</summary>
    public bool HasCannedCycles => Commands.Any(c => c.IsCannedCycle || c.IsRigidTap);

    /// <summary>The toolpath with canned cycles replaced by the moves they stand for
    /// (see <see cref="CannedCycles.Expand"/>).</summary>
    public Toolpath ExpandCannedCycles(double peckClearance = 0.25, double chipBreakRetract = 0.25) =>
        CannedCycles.Expand(this, peckClearance, chipBreakRetract);

    /// <summary>End points of all moves, in order (canned cycles expanded).</summary>
    public List<Vector> Points()
    {
        var pts = new List<Vector>();
        Vector cur = Vector.Zero;
        foreach (ToolpathCommand c in (HasCannedCycles ? ExpandCannedCycles() : this).Commands)
        {
            if (!c.IsMove) continue;
            cur = new Vector(c.X ?? cur.X, c.Y ?? cur.Y, c.Z ?? cur.Z);
            pts.Add(cur);
        }
        return pts;
    }

    public override string ToString() => $"Toolpath({Commands.Count} commands)";
}
