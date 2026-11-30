namespace KSAStarbase;

/// <summary>One arm's rail cap in a frame: whether the pin is over it, how far it is pressed, and what it pushes.</summary>
internal struct StripSide
{
    /// <summary>
    /// The pin's centre is over the rail cap: past the rail's inner face and within the rail's run along the arm
    /// (<see cref="CatchArmsSpec.RailRootAlongM"/> to <see cref="CatchArmsSpec.RailTipAlongM"/> from the hinge), anywhere along it.
    /// </summary>
    public bool Over;

    /// <summary>How far the pin's centre is past the rail's inner face, m (negative: still inside it, over the hull side).</summary>
    public double PastM;

    /// <summary>The pin's underside above the rail cap's top at rest (the datum plus the stroke), m; negative once it presses.</summary>
    public double HeightM;

    /// <summary>The compression, 0 to the stroke, m, and its rate (the pin's sink rate, + down), m/s.</summary>
    public double X, U;

    /// <summary>The spring's push up the tower's +X, N, never below zero.</summary>
    public double Fn;

    /// <summary>The cap's drag on a sliding pin, across the tower's +X, N.</summary>
    public TowerVec3 Ft;

    /// <summary>Where the force acts: the pin's underside, tower frame.</summary>
    public TowerVec3 At;

    /// <summary>The rail cap's pose for the eye: -X while the pin presses it, springing back to 0 after (its actuator's value, m along the arm's up).</summary>
    public double Value;

    /// <summary>The whole force on the ship, tower frame.</summary>
    public readonly TowerVec3 Force => new TowerVec3(Fn, 0.0, 0.0) + Ft;
}

/// <summary>
/// The arms' sprung rail caps, pure (the spring of reports/catch-shock-strips-design.md section 3; the type and its
/// settings record keep that design's "strip" name). Each arm's whole catch rail, root to tip on its struts, is the
/// shock absorber, as on the real tower (the user, 2026-11-29 22:20): it stands <see cref="StripSpec.StrokeM"/> above the
/// datum at rest and a pin anywhere along it presses it straight down onto the arm's fixed sleeves, where the rail
/// collider (the hard stop) has its top at the datum. It was a strip 8 m long at the vehicle station on the fixed rail
/// before. A massless spring and damper in parallel (Kelvin-Voigt), so its force is
/// a function of where the pin is and how fast it sinks, worked out once a tower tick from the measured ship and held
/// over the next frame. KSA can only teleport a tower collider (one refit a frame, no surface velocity), and a collider
/// at rest arrests a ship rigidly at first touch (7e6-4e7 Pa on two pins), so the cap has no collider: the game side
/// applies <see cref="StripSide.Force"/> to the ship's body as a disturbance, which costs the pins nothing in
/// PartContactLoad, and the rail collider under it stays the hard stop.
/// <list type="bullet">
/// <item>The ship's mass is latched at the first touch: k = Support W / S and c = 2 zeta sqrt(k M) (totals, half per
/// strip), so every ship meets the same dynamics, omega = sqrt(Support g / S), 4.8 rad/s by default.</item>
/// <item>The damper ramps in over <see cref="StripSpec.RampM"/>, so the first touch is no force step, and the strip
/// never pulls.</item>
/// <item>Once both rails carry the pins (<see cref="RailReadings"/> whole readings), or <see cref="FadeAfterS"/> after
/// the first touch whatever the rails say, the spring fades out over <see cref="StripSpec.FadeS"/>, so the rails take the
/// whole weight statically and SEATED, the clamp and the release see the rails as they always have.</item>
/// <item><see cref="Caught"/>: both strips push with at least <see cref="BearingShare"/> of the weight; the catch's
/// CONTACT then counts it as the pins bearing (three readings), Held follows, and the flight computer cuts the engine
/// as on legs.</item>
/// </list>
/// </summary>
internal sealed class CatchStrips
{
    /// <summary>A strip bears once it pushes with this share of the latched weight.</summary>
    public const double BearingShare = 0.05;

    /// <summary>
    /// A strip pushes only with its pin clearly over it: its push is scaled by how far the pin's centre is past the rail's
    /// inner face, from none at the face to whole this far past it, m (2026-11-29, 15:01: a pin 1-14 mm past its face
    /// took a one-sided 580 kN push, 61 % of the weight, then slid off inboard). An upright hull at the floor's gap has its
    /// pins 0.10-0.14 m past; the stall's own margin is the same (CatchCore.StallPastFaceM).
    /// </summary>
    public const double OverRampM = 0.05;

    /// <summary>The fade starts after this many whole readings with both rails loaded.</summary>
    public const int RailReadings = 3;

    /// <summary>The fade starts this long after the first touch even if the rails never load, s.</summary>
    public const double FadeAfterS = 3.0;

    /// <summary>
    /// A latch ends once neither pin has pressed a strip for this long, s: a ship that touched one strip and lifted off it
    /// again (one pin down on a pin-line tilt, then the ship rising out of CLOSE, or a bounce) meets her next touch
    /// afresh, where the old latch's <see cref="FadeAfterS"/> would have faded the spring out before she came down on it.
    /// </summary>
    public const double LiftOffS = 0.3;

    /// <summary>A strip within this of its rest (or of the rail) is posed there, m: nothing keeps re-posing the tower, so the bodies can sleep.</summary>
    public const double SnapM = 0.001;

    /// <summary>How fast a strip the pin has left springs back up, m/s (the eye only).</summary>
    public const double ReturnMps = 0.5;

    public readonly StripSpec Spec;
    public readonly StripSide[] Sides = new StripSide[2];

    /// <summary>The ship's mass and weight latched at the first touch, and the spring's totals from them (N/m, N s/m).</summary>
    public bool Latched;
    public double MassKg = double.NaN, WeightN = double.NaN, K = double.NaN, C = double.NaN;
    public double LatchedAt = double.NaN, FadeFrom = double.NaN;

    /// <summary>The spring's share now, 1 to 0.</summary>
    public double Fade = 1.0;

    /// <summary>Both strips bear (<see cref="BearingShare"/> each).</summary>
    public bool Caught;

    private int _railReadings;
    private double _clearFor;

    public CatchStrips(StripSpec spec)
    {
        Spec = spec;
    }

    /// <summary>The spring's total stiffness for a ship of <paramref name="massKg"/> under <paramref name="gravity"/>, N/m.</summary>
    public static double Stiffness(StripSpec s, double massKg, double gravity) => s.Support * massKg * gravity / s.StrokeM;

    /// <summary>The damper's total coefficient for that stiffness, N s/m.</summary>
    public static double Damping(StripSpec s, double k, double massKg) => 2.0 * s.DampingRatio * Math.Sqrt(Math.Max(0.0, k * massKg));

    /// <summary>
    /// One strip's push for compression <paramref name="x"/> (m) and sink rate <paramref name="u"/> (m/s, + down), with
    /// its own share of the spring (<paramref name="kSide"/>, <paramref name="cSide"/>): the damper ramped in over
    /// <paramref name="rampM"/>, never below zero, times <paramref name="fade"/>. Zero when not pressed.
    /// </summary>
    public static double Normal(double kSide, double cSide, double x, double u, double rampM, double fade)
    {
        if (!(x > 0.0))
            return 0.0;
        double r = rampM > 0.0 ? Math.Min(1.0, x / rampM) : 1.0;
        return Math.Max(0.0, kSide * x + r * cSide * u) * Math.Clamp(fade, 0.0, 1.0);
    }

    /// <summary>
    /// The strip's drag on a pin sliding across it at <paramref name="lateral"/> (m/s, no +X part): the damper's own
    /// across it, capped at <paramref name="mu"/> of the push, against the slide. The rails carry nothing during the
    /// stroke, so this stands in for their friction.
    /// </summary>
    public static TowerVec3 Drag(double fn, double cSide, double mu, TowerVec3 lateral)
    {
        double speed = lateral.Length();
        if (!(speed > 1e-9) || !(fn > 0.0))
            return TowerVec3.Zero;
        double f = Math.Min(mu * fn, cSide * speed);
        return lateral * (-f / speed);
    }

    /// <summary>
    /// A new catch: nothing latched, the spring whole again. The sides keep what the last step worked out (a push already
    /// published for this frame stands, and the strips spring back from their poses); the next step starts afresh.
    /// </summary>
    public void Reset()
    {
        Latched = false;
        MassKg = WeightN = K = C = LatchedAt = FadeFrom = double.NaN;
        Fade = 1.0;
        Caught = false;
        _railReadings = 0;
        _clearFor = 0.0;
    }

    /// <summary>A ship already resting on the rails (a re-adopt after a load): latched and faded out, so the strips never lift her off them.</summary>
    public void Spend(double now, double massKg, double gravity)
    {
        Latch(now, massKg, gravity);
        FadeFrom = now - Spec.FadeS;
        Fade = 0.0;
    }

    /// <summary>No ship this frame: no force, and the strips spring back.</summary>
    public void Absent(double dt)
    {
        Caught = false;
        for (int i = 0; i < 2; i++)
        {
            ref StripSide s = ref Sides[i];
            s.Over = false;
            s.PastM = double.NaN;
            s.X = s.U = s.Fn = 0.0;
            s.Ft = TowerVec3.Zero;
            s.HeightM = double.NaN;
            s.Value = Spring(s.Value, dt);
        }
    }

    /// <summary>
    /// The strips for the measured ship: <paramref name="ax"/> and its pins (<paramref name="p"/>), the arms at
    /// <paramref name="phiPort"/> and <paramref name="phiStbd"/>. <paramref name="railsLoaded"/> says both rails carry the
    /// pins this reading (the sensor's rail flags, or the geometry without it), <paramref name="readingHeld"/> that the
    /// reading is a sliver's held-over one, which does not count toward the fade.
    /// </summary>
    public void Step(double now, double dt, in ShipAxis ax, CatchPointSpec p, double datum, in ArmFrame port, double phiPort, in ArmFrame stbd,
        double phiStbd, double massKg, double gravity, bool railsLoaded, bool readingHeld)
    {
        if (!Spec.Enabled)
        {
            Absent(dt);
            return;
        }
        double stroke = Spec.StrokeM;
        (TowerVec3 a, TowerVec3 b) = CatchGeometry.PinCentres(ax, p);
        // Port is the +Z side (CatchContactClassifier): the pin further that way rests on the port rail.
        TowerVec3 portPin = a.Z >= b.Z ? a : b, stbdPin = a.Z >= b.Z ? b : a;
        bool touching = false;
        for (int i = 0; i < 2; i++)
        {
            ref StripSide s = ref Sides[i];
            ArmFrame f = i == 0 ? port : stbd;
            double phi = i == 0 ? phiPort : phiStbd;
            TowerVec3 pin = i == 0 ? portPin : stbdPin;
            s.PastM = -f.RailDistance(phi, pin);
            // Over the rail cap anywhere along its run (the whole rail is the cap), not only at the vehicle station.
            double along = f.Qu(phi, pin);
            s.Over = s.PastM >= 0.0 && along >= f.Spec.RailRootAlongM && along <= f.Spec.RailTipAlongM;
            s.HeightM = pin.X - p.PinSphereR - datum - stroke;
            s.X = s.Over ? Math.Clamp(-s.HeightM, 0.0, stroke) : 0.0;
            TowerVec3 v = ax.V + TowerVec3.Cross(ax.Omega, pin - ax.C);
            s.U = -v.X;
            s.At = pin - new TowerVec3(p.PinSphereR, 0.0, 0.0);
            touching |= s.X > 0.0;
        }

        // Lifted off the strips (and not on the rails, where the spring hands her to them): the next touch latches afresh.
        _clearFor = Latched && !touching && !railsLoaded ? _clearFor + dt : 0.0;
        if (_clearFor >= LiftOffS - 1e-9)
            Reset();
        if (touching && !Latched)
        {
            // First seen with a pin already flush on its rail (a load, a ship set down there): she never came down the
            // stroke, so the spring is spent rather than lifting her off the rails.
            if (Sides[0].X >= stroke - SnapM || Sides[1].X >= stroke - SnapM)
                Spend(now, massKg, gravity);
            else
                Latch(now, massKg, gravity);
        }
        // The rails carry the pins: the spring hands the weight to them. A ship found on the rails before any touch was
        // never on the strips (they would have been pressed flat first): the spring is spent at once.
        if (!readingHeld)
            _railReadings = railsLoaded ? _railReadings + 1 : 0;
        if (_railReadings >= RailReadings && double.IsNaN(FadeFrom))
        {
            if (Latched)
                FadeFrom = now;
            else
                Spend(now, massKg, gravity);
        }
        if (Latched && double.IsNaN(FadeFrom) && now - LatchedAt >= FadeAfterS - 1e-9)
            FadeFrom = now;
        Fade = double.IsNaN(FadeFrom) ? 1.0 : Math.Clamp(1.0 - (now - FadeFrom) / Spec.FadeS, 0.0, 1.0);

        double kSide = Latched ? 0.5 * K : 0.0, cSide = Latched ? 0.5 * C : 0.0;
        for (int i = 0; i < 2; i++)
        {
            ref StripSide s = ref Sides[i];
            s.Fn = Latched ? Normal(kSide, cSide, s.X, s.U, Spec.RampM, Fade) * OverShare(s.PastM) : 0.0;
            TowerVec3 v = ax.V + TowerVec3.Cross(ax.Omega, s.At - ax.C);
            s.Ft = Drag(s.Fn, cSide * Fade, Spec.Friction, new TowerVec3(0.0, v.Y, v.Z));
            // The strip top sits under the pin while it presses; else it springs back up.
            s.Value = s.X > 0.0 ? Snap(-s.X, stroke) : Spring(s.Value, dt);
        }
        Caught = Latched && Sides[0].Fn >= BearingShare * WeightN && Sides[1].Fn >= BearingShare * WeightN;
    }

    /// <summary>The share of its push a strip gives with its pin's centre <paramref name="pastM"/> past the rail's inner face (<see cref="OverRampM"/>).</summary>
    public static double OverShare(double pastM) => double.IsFinite(pastM) ? Math.Clamp(pastM / OverRampM, 0.0, 1.0) : 0.0;

    /// <summary>The total push on the ship, tower frame, N.</summary>
    public TowerVec3 Total => Sides[0].Force + Sides[1].Force;

    private void Latch(double now, double massKg, double gravity)
    {
        Latched = true;
        MassKg = Math.Max(1.0, massKg);
        WeightN = MassKg * gravity;
        K = Stiffness(Spec, MassKg, gravity);
        C = Damping(Spec, K, MassKg);
        LatchedAt = now;
    }

    private static double Spring(double value, double dt)
    {
        double v = value + Math.Clamp(-value, -ReturnMps * dt, ReturnMps * dt);
        return Math.Abs(v) < SnapM ? 0.0 : v;
    }

    private static double Snap(double value, double stroke)
        => value > -SnapM ? 0.0 : value < -stroke + SnapM ? -stroke : value;
}
