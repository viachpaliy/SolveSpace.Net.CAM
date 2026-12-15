namespace SolveSpace.CAM;

/// <summary>The knurl pattern; it sets the pitch round the circumference.</summary>
public enum KnurlPattern
{
    /// <summary>Teeth parallel to the axis.</summary>
    Straight,

    /// <summary>Teeth along a helix at <see cref="Knurling.HelixAngle"/> to the axis.</summary>
    Diagonal,

    /// <summary>Two crossing helices at ±<see cref="Knurling.HelixAngle"/> (a pair of
    /// wheels, or one wheel with a diamond pattern).</summary>
    Diamond,
}

/// <summary>How the knurl is made.</summary>
public enum KnurlMode
{
    /// <summary>Form (displacement) knurling: the wheels press the pattern in. The material
    /// rises between the teeth, so the outside diameter grows. The wheels plunge with part
    /// of their width over the end of the workpiece, dwell a few revolutions for the
    /// pattern to track, then feed along; extra passes go back and forth, deeper at each
    /// reversal, without leaving the work.</summary>
    Form,

    /// <summary>Cut knurling: the wheels are set at an angle and cut the pattern from the
    /// workpiece's end, so there is no growth and much less force. The tool is set to depth
    /// in the air before the end and feeds in one direction; extra passes start again from
    /// the end, deeper.</summary>
    Cut,
}

/// <summary>
/// Knurling on a lathe: straight, diagonal or diamond knurls, by forming or cutting, on a
/// cylinder from <see cref="ZStart"/> (the free end) to <see cref="ZEnd"/>.
/// </summary>
/// <remarks>
/// <para>The program is in diameter programming: X is the diameter at the knurl's tooth
/// tips (where the wheel's teeth reach) and Z the position of the wheel's centre plane.
/// The wheel never goes past <see cref="ZEnd"/>, so a shoulder there is safe.</para>
/// <para>A knurl only comes out clean if the pattern tracks: the circumference must hold
/// a whole number of teeth, <c>π D / p_t</c>, with <c>p_t = p / cos β</c> for a helix
/// angle β. <see cref="TeethCount"/>, <see cref="TrackingError"/> and
/// <see cref="NearestTrackingDiameter"/> help to choose the blank diameter;
/// <see cref="StrictTracking"/> refuses a blank that does not track.</para>
/// <para>The default depth follows the sharp-tooth form of the wheel
/// (<c>h = p / (2 tan(θ/2))</c> for a tooth angle θ, half the pitch at 90°). A form knurl
/// presses in about half of it, because the displaced material rises by the other half.
/// A cut knurl cuts the full depth. Real knurls depend on the material and the tool: try a
/// part and adjust <see cref="Depth"/>.</para>
/// </remarks>
/// <example>
/// <code>
/// var k = new Knurling
/// {
///     Pattern = KnurlPattern.Diamond, Pitch = 1, BlankDiameter = 20,
///     ZStart = 0, ZEnd = -25, WheelWidth = 10, SpindleSpeed = 300,
/// };
/// k.BlankDiameter = k.NearestTrackingDiameter;   // a blank that tracks
/// k.Run();
/// Toolpath tp = k.GetPath();
/// </code>
/// </example>
public sealed class Knurling
{
    private bool _ran;

    // ---- knurl -----------------------------------------------------------------------

    public KnurlPattern Pattern { get; set; } = KnurlPattern.Diamond;

    public KnurlMode Mode { get; set; } = KnurlMode.Form;

    /// <summary>Pitch of the wheel's teeth, measured square to the teeth (the pitch the
    /// knurl is sold by).</summary>
    public double Pitch { get; set; }

    /// <summary>Angle of the teeth to the axis for diagonal and diamond knurls, in degrees (usually 30).</summary>
    public double HelixAngle { get; set; } = 30;

    /// <summary>Included angle of the wheel's teeth, in degrees (usually 90).</summary>
    public double ToothAngle { get; set; } = 90;

    /// <summary>Diameter of the turned blank.</summary>
    public double BlankDiameter { get; set; }

    /// <summary>Z of the free end where the knurl starts.</summary>
    public double ZStart { get; set; }

    /// <summary>Z where the knurl ends (either side of <see cref="ZStart"/>); the wheel does not pass it.</summary>
    public double ZEnd { get; set; }

    /// <summary>Width of the wheel (or of the pair's contact); Z is its centre plane.</summary>
    public double WheelWidth { get; set; }

    /// <summary>Radial depth below the blank surface; by default half the tooth depth for
    /// form knurling, the whole tooth depth for cut knurling.</summary>
    public double? Depth { get; set; }

    /// <summary>Passes; the depth of pass k of n is <c>Depth · k / n</c>.</summary>
    public int Passes { get; set; } = 1;

    /// <summary>Form knurling: the part of the wheel's width over the end of the workpiece
    /// at the plunge (0 to 0.9); the smaller contact makes the pattern start more easily.</summary>
    public double Overhang { get; set; } = 1.0 / 3;

    /// <summary>Cut knurling: the gap in Z between the wheel's edge and the end where the tool is set to depth.</summary>
    public double AirGap { get; set; } = 1.0;

    /// <summary>Radial clearance above the blank for moves between passes.</summary>
    public double RadialClearance { get; set; } = 1.0;

    /// <summary>Safe X diameter at the start and end; by default the clearance diameter + 10.</summary>
    public double? SafeDiameter { get; set; }

    /// <summary>Refuse a blank whose circumference is off a whole number of teeth by more than <see cref="TrackingTolerance"/>.</summary>
    public bool StrictTracking { get; set; }

    /// <summary>Tracking tolerance in teeth.</summary>
    public double TrackingTolerance { get; set; } = 0.1;

    // ---- cutting data ----------------------------------------------------------------

    /// <summary>Spindle speed in rpm.</summary>
    public double SpindleSpeed { get; set; }

    /// <summary>Feed along Z per revolution.</summary>
    public double FeedPerRev { get; set; } = 0.2;

    /// <summary>Radial infeed per revolution (form plunges and deepening at reversals).</summary>
    public double PlungeFeedPerRev { get; set; } = 0.05;

    /// <summary>Form knurling: revolutions to dwell after the first plunge, and after every
    /// plunge of a plunge knurl (0: none); written as G4 P in seconds.</summary>
    public double DwellRevolutions { get; set; } = 3;

    /// <summary>Feed per revolution (G95, restored to G94 at the end) or per minute (G94, F = feed per rev × rpm).</summary>
    public bool FeedPerRevolution { get; set; } = true;

    /// <summary>Codes at the start (written with S = rpm) and end; null: not written.</summary>
    public string? SpindleOnCode { get; set; } = "M3";
    public string? SpindleOffCode { get; set; } = "M5";

    // ---- results ---------------------------------------------------------------------

    private double CosBeta => Pattern == KnurlPattern.Straight ? 1 : Math.Cos(HelixAngle * Math.PI / 180);

    /// <summary>Pitch round the circumference: <c>p / cos β</c>.</summary>
    public double TransversePitch => Pitch / CosBeta;

    /// <summary>Depth of the wheel's sharp tooth form, <c>p / (2 tan(θ/2))</c>.</summary>
    public double ToothDepth => Pitch / (2 * Math.Tan(ToothAngle * Math.PI / 360));

    /// <summary>The radial depth used.</summary>
    public double InfeedDepth => Depth ?? (Mode == KnurlMode.Form ? ToothDepth / 2 : ToothDepth);

    /// <summary>Teeth round the blank (whole for a tracking blank).</summary>
    public double TeethCount => Math.PI * BlankDiameter / TransversePitch;

    /// <summary>How far the blank is from tracking, in teeth (from −0.5 to 0.5).</summary>
    public double TrackingError => TeethCount - Math.Round(TeethCount);

    /// <summary>The blank diameter that holds <paramref name="teeth"/> teeth exactly.</summary>
    public double TrackingDiameter(int teeth) => teeth * TransversePitch / Math.PI;

    /// <summary>The tracking diameter nearest to <see cref="BlankDiameter"/>.</summary>
    public double NearestTrackingDiameter => TrackingDiameter((int)Math.Max(1, Math.Round(TeethCount)));

    public double ClearanceDiameter => BlankDiameter + 2 * RadialClearance;

    /// <summary>X of each pass, from the first to the final depth.</summary>
    public IReadOnlyList<double> PassDiameters =>
        Enumerable.Range(1, Passes).Select(k => BlankDiameter - 2 * InfeedDepth * k / Passes).ToList();

    /// <summary>Z of the wheel's centre at the start and end of each pass along the work
    /// (equal for a plunge knurl, with the wheel's edge on <see cref="ZEnd"/>).</summary>
    public (double from, double to) CentreTravel
    {
        get
        {
            double u = Math.Sign(ZEnd - ZStart), w = WheelWidth / 2;
            double to = ZEnd - u * w;
            double from = Mode == KnurlMode.Form ? ZStart + u * (w - Overhang * WheelWidth) : ZStart - u * (w + AirGap);
            // a knurl no longer than the wheel: pressed in at one place, the wheel's edge on ZEnd
            if (IsPlungeKnurl) from = to;
            return (from, to);
        }
    }

    /// <summary>The knurl is pressed in without feeding along Z (form knurling no longer than the wheel).</summary>
    public bool IsPlungeKnurl => Mode == KnurlMode.Form && Math.Abs(ZEnd - ZStart) <= WheelWidth;

    /// <summary>Time with the tool on the work or feeding, in minutes.</summary>
    public double CuttingTime { get; private set; }

    // ---- run -------------------------------------------------------------------------

    /// <summary>Checks the settings.</summary>
    /// <exception cref="InvalidOperationException">Invalid settings, or a blank that does
    /// not track when <see cref="StrictTracking"/> is set.</exception>
    public void Run()
    {
        _ran = false;
        if (!(Pitch > 0)) throw new InvalidOperationException("Pitch must be > 0");
        if (Pattern != KnurlPattern.Straight && !(HelixAngle > 0 && HelixAngle < 60))
            throw new InvalidOperationException("HelixAngle must be in (0, 60) degrees");
        if (!(ToothAngle >= 30 && ToothAngle < 180)) throw new InvalidOperationException("ToothAngle must be in [30, 180) degrees");
        if (!(BlankDiameter > 0)) throw new InvalidOperationException("BlankDiameter must be > 0");
        if (Math.Abs(ZEnd - ZStart) < 1e-9) throw new InvalidOperationException("ZEnd must differ from ZStart");
        if (!(WheelWidth > 0)) throw new InvalidOperationException("WheelWidth must be > 0");
        if (!(InfeedDepth > 0 && 2 * InfeedDepth < BlankDiameter)) throw new InvalidOperationException("Depth must be > 0 and less than the blank radius");
        if (Passes < 1) throw new InvalidOperationException("Passes must be >= 1");
        if (!(Overhang >= 0 && Overhang <= 0.9)) throw new InvalidOperationException("Overhang must be in [0, 0.9]");
        if (!(AirGap >= 0 && RadialClearance > 0)) throw new InvalidOperationException("AirGap must be >= 0 and RadialClearance > 0");
        if (!(SpindleSpeed > 0 && FeedPerRev > 0 && PlungeFeedPerRev > 0)) throw new InvalidOperationException("SpindleSpeed, FeedPerRev and PlungeFeedPerRev must be > 0");
        if (!(DwellRevolutions >= 0)) throw new InvalidOperationException("DwellRevolutions must be >= 0");
        if (StrictTracking && Math.Abs(TrackingError) > TrackingTolerance)
            throw new InvalidOperationException(FormattableString.Invariant(
                $"the blank does not track: {TeethCount:0.###} teeth; nearest tracking diameter {NearestTrackingDiameter:0.####}"));
        _ran = true;
    }

    // ---- toolpath --------------------------------------------------------------------

    /// <summary>The program: X diameters, Z.</summary>
    public Toolpath GetPath()
    {
        if (!_ran) throw new InvalidOperationException("Run() must be called before GetPath()");
        double s = SpindleSpeed;
        double clear = ClearanceDiameter, safe = SafeDiameter ?? clear + 10;
        double feed = FeedPerRevolution ? FeedPerRev : FeedPerRev * s;
        double plunge = FeedPerRevolution ? PlungeFeedPerRev : PlungeFeedPerRev * s;
        double zFeedPerMin = FeedPerRev * s, xFeedPerMin = PlungeFeedPerRev * s;   // radial
        var (from, to) = CentreTravel;
        IReadOnlyList<double> dias = PassDiameters;
        double time = 0;

        var tp = new Toolpath();
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"knurling, {Mode} {Pattern}: pitch {Pitch:0.###}{(Pattern == KnurlPattern.Straight ? "" : FormattableString.Invariant($" at {HelixAngle:0.#} deg"))}, blank {BlankDiameter:0.###}, depth {InfeedDepth:0.###}")));
        tp.Add(ToolpathCommand.FromComment(FormattableString.Invariant(
            $"{TeethCount:0.###} teeth round the blank (tracking diameter {NearestTrackingDiameter:0.####})")));
        tp.Add(ToolpathCommand.Rapid(x: safe));
        if (SpindleOnCode is not null) tp.Add(ToolpathCommand.Code(SpindleOnCode, s));
        if (FeedPerRevolution) tp.Add(ToolpathCommand.Code("G95"));
        tp.Add(ToolpathCommand.Rapid(z: from));
        tp.Add(ToolpathCommand.Rapid(x: clear));

        double x = clear;
        void Plunge(double d)
        {
            tp.Add(new ToolpathCommand { Name = "G1", X = d, F = plunge });
            time += Math.Abs(x - d) / 2 / xFeedPerMin;
            x = d;
        }
        void Along(double z)
        {
            tp.Add(new ToolpathCommand { Name = "G1", Z = z, F = feed });
            time += Math.Abs(to - from) / zFeedPerMin;
        }

        if (Mode == KnurlMode.Form)
        {
            double z = from;
            for (int k = 0; k < Passes; k++)
            {
                Plunge(dias[k]);
                if ((k == 0 || IsPlungeKnurl) && DwellRevolutions > 0)
                {
                    tp.Add(ToolpathCommand.Dwell(Math.Round(DwellRevolutions * 60 / s, 3)));
                    time += DwellRevolutions / s;
                }
                if (IsPlungeKnurl) continue;
                z = z == from ? to : from;   // back and forth
                Along(z);
            }
            tp.Add(new ToolpathCommand { Name = "G1", X = clear, F = plunge });
            time += (clear - x) / 2 / xFeedPerMin;
        }
        else
        {
            for (int k = 0; k < Passes; k++)
            {
                if (k > 0)
                {
                    tp.Add(ToolpathCommand.Rapid(z: from));
                    x = clear;
                }
                Plunge(dias[k]);   // in the air before the end
                Along(to);
                tp.Add(ToolpathCommand.Rapid(x: clear));
            }
        }
        tp.Add(ToolpathCommand.Rapid(x: safe));
        if (FeedPerRevolution) tp.Add(ToolpathCommand.Code("G94"));
        if (SpindleOffCode is not null) tp.Add(ToolpathCommand.Code(SpindleOffCode));
        CuttingTime = time;
        return tp;
    }
}
