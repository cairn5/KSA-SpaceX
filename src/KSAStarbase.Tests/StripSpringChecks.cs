using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The sprung catch strips (CatchStrips; reports/catch-shock-strips-design.md sections 3 and 4, T1 and T3): the spring
// function's own rules, a port of the design's 1-D heave model (reports/catch-shock-strips-sim.py) with its pass bars,
// and the whole catch with the ship's height integrated under the strips' push (CatchSim's heave mode), the engine cut
// on Held. KSASTARBASE_CATCH_VERBOSE=1 prints one line per model case and heave.
internal static class StripSpringChecks
{
    private static readonly bool Verbose = Environment.GetEnvironmentVariable("KSASTARBASE_CATCH_VERBOSE") == "1";
    private const double G = 9.81;

    public static void Run()
    {
        Function();
        Footprint();
        Latch();
        Bearing();
        Fade();
        Snap();
        Spent();
        Model();
        Heave();
        CloseFirst();
    }

    private static ArmFrame Port(CatchArmsSpec a) => new(+1, 10.5, 0.35, CatchSim.DatumX, a, 60.0, CatchSim.MinValue, 0.0);
    private static ArmFrame Stbd(CatchArmsSpec a) => new(-1, 10.5, -0.35, CatchSim.DatumX, a, 60.0, CatchSim.MinValue, 0.0);

    // A vertical ship on the catch axis (or ey along the arms, ez across) with her pins' underside h above the datum.
    private static ShipAxis Ship(CatchPointSpec p, double h, double ez = 0.0, double ey = 0.0, double vx = 0.0, double tiltDeg = 0.0)
    {
        double r = tiltDeg * TowerKinematics.DegToRad;
        var pin = new TowerVec3(Math.Sin(r), 0, Math.Cos(r));
        var axis = new TowerVec3(Math.Cos(r), 0, -Math.Sin(r));
        return new ShipAxis(new TowerVec3(CatchSim.DatumX + h - p.OffsetBelowPinsM, CatchSim.TargetY + ey, ez), axis, pin, new TowerVec3(vx, 0, 0));
    }

    // The arms at the floor about a centred ship (R + gap).
    private static (double Port, double Stbd) AtFloor(CatchArmsSpec a, CatchPointSpec p)
    {
        ShipAxis centred = Ship(p, 0.0);
        return (Port(a).Target(p.BodyRadiusM + a.GapM, centred, out _), Stbd(a).Target(p.BodyRadiusM + a.GapM, centred, out _));
    }

    private static void Step(CatchStrips s, CatchArmsSpec a, CatchPointSpec p, double now, in ShipAxis ax, double mass, (double Port, double Stbd) phi,
        bool rails = false, bool held = false, double dt = 1.0 / 60.0)
        => s.Step(now, dt, ax, p, CatchSim.DatumX, Port(a), phi.Port, Stbd(a), phi.Stbd, mass, G, rails, held);

    private static void Function()
    {
        StripSpec d = StripSpec.Default;
        double m = 95e3, k = CatchStrips.Stiffness(d, m, G), c = CatchStrips.Damping(d, k, m);
        bool neverNegative = true, zeroUnpressed = true, neverPulls = true;
        for (double x = -0.1; x <= d.StrokeM + 1e-9; x += 0.01)
            for (double u = -5.0; u <= 5.0; u += 0.25)
            {
                double f = CatchStrips.Normal(0.5 * k, 0.5 * c, x, u, d.RampM, 1.0);
                neverNegative &= f >= 0.0;
                if (x <= 0.0)
                    zeroUnpressed &= f == 0.0;
                if (x > 0.0 && 0.5 * k * x + Math.Min(1.0, x / d.RampM) * 0.5 * c * u <= 0.0)
                    neverPulls &= f == 0.0;
            }
        Check("strips: the push is never below zero, for any compression and sink rate", neverNegative);
        Check("strips: no push unpressed", zeroUnpressed);
        Check("strips: a pin rising off the strip faster than the spring follows gets no pull", neverPulls);
        double w = m * G;
        double touch = CatchStrips.Normal(0.5 * k, 0.5 * c, 0.001, 1.5, d.RampM, 1.0);
        double unramped = 0.5 * k * 0.001 + 0.5 * c * 1.5;
        Check("strips: the damper ramps in, so 1 mm into the strip at 1.5 m/s is under the bearing share (no force step at touch)",
            touch < CatchStrips.BearingShare * w && touch < unramped / 20.0, $"{touch / w:0.0000} W, unramped {unramped / w:0.000} W");
        Check("strips: fully pressed at rest each strip carries half the support (0.475 W)", Math.Abs(CatchStrips.Normal(0.5 * k, 0.5 * c, d.StrokeM, 0.0, d.RampM, 1.0) - 0.5 * d.Support * w) < 1e-6);
        TowerVec3 slide = new(0.0, 0.3, -0.4);
        TowerVec3 drag = CatchStrips.Drag(1e5, 0.5 * c, d.Friction, slide);
        Check("strips: the drag on a sliding pin opposes the slide and is at most mu Fn", TowerVec3.Dot(drag, slide) < 0.0 && drag.Length() <= d.Friction * 1e5 + 1e-6
            && drag.X == 0.0, $"{drag.Length():0} N");
        Check("strips: no drag with no push", CatchStrips.Drag(0.0, 0.5 * c, d.Friction, slide) == TowerVec3.Zero);
        Check("strips: the default stroke is under AFC's drop rule (sqrt(2 g S) under 3 m/s)", Math.Sqrt(2.0 * G * d.StrokeM) < 3.0 && d.StrokeM <= CatchDeclarationFile.MaxRailCapStrokeM);
    }

    private static void Footprint()
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var floor = AtFloor(a, p);
        var s = new CatchStrips(a.Strips);
        Step(s, a, p, 0.0, Ship(p, 0.2, vx: -0.5), 95e3, floor);
        Check("strips: pins 0.2 m into the strips over the rails both press", s.Sides[0].Over && s.Sides[1].Over && Math.Abs(s.Sides[0].X - 0.2) < 1e-9
            && Math.Abs(s.Sides[1].X - 0.2) < 1e-9 && s.Sides[0].Fn > 0.0 && s.Sides[1].Fn > 0.0, $"{s.Sides[0].X:0.000} / {s.Sides[1].X:0.000}");
        double openPhi = Port(a).PhiOfValue(-35.0);
        var open = new CatchStrips(a.Strips);
        Step(open, a, p, 0.0, Ship(p, 0.2, vx: -0.5), 95e3, (openPhi, Stbd(a).PhiOfValue(-35.0)));
        Check("strips: no push with the arms open (the pins not over the rails), however low", !open.Sides[0].Over && !open.Sides[1].Over
            && open.Total == TowerVec3.Zero && !open.Latched && !open.Caught);
        // 2026-11-30: the whole catch rail is the sprung part (the rail cap), so a pin anywhere along it is carried, and only
        // one off its ends is not (it was a strip 8 m long at the station, and a pin 5 m along it got no push).
        var along = new CatchStrips(a.Strips);
        Step(along, a, p, 0.0, Ship(p, 0.2, ey: 5.0, vx: -0.5), 95e3, floor);
        Check("rail caps: pins 5 m along the arms from the station both press (the whole rail is the cap)", along.Sides[0].Over && along.Sides[1].Over
            && Math.Abs(along.Sides[0].X - 0.2) < 1e-9 && along.Sides[0].Fn > 0.0 && along.Sides[1].Fn > 0.0, $"{along.Sides[0].X:0.000} / {along.Sides[1].X:0.000}");
        double toTip = a.RailTipAlongM - a.PadAlongM, toRoot = a.RailRootAlongM - a.PadAlongM;
        var nearTip = new CatchStrips(a.Strips);
        Step(nearTip, a, p, 0.0, Ship(p, 0.2, ey: toTip - 0.5, vx: -0.5), 95e3, floor);
        var pastTip = new CatchStrips(a.Strips);
        Step(pastTip, a, p, 0.0, Ship(p, 0.2, ey: toTip + 0.5, vx: -0.5), 95e3, floor);
        var pastRoot = new CatchStrips(a.Strips);
        Step(pastRoot, a, p, 0.0, Ship(p, 0.2, ey: toRoot - 0.5, vx: -0.5), 95e3, floor);
        Check("rail caps: a pin 0.5 m inside the rail's tip presses; 0.5 m past its tip or its root, nothing", nearTip.Sides[0].Over && nearTip.Sides[0].Fn > 0.0
            && pastTip.Total == TowerVec3.Zero && !pastTip.Sides[0].Over && pastRoot.Total == TowerVec3.Zero && !pastRoot.Sides[0].Over,
            $"tip {toTip:0.0} m, root {toRoot:0.0} m from the station");
        var off = new CatchStrips(a.Strips with { StrokeM = 0.0 });
        Step(off, a, p, 0.0, Ship(p, 0.2, vx: -0.5), 95e3, floor);
        Check("strips: a stroke of 0 turns them off", off.Total == TowerVec3.Zero && !off.Caught && !CatchSim.NoStrips.Enabled);
        Check("strips: the push acts at each pin's underside", Math.Abs(s.Sides[0].At.X - (CatchSim.DatumX + 0.2)) < 1e-9 && s.Sides[0].At.Z > 4.0
            && s.Sides[1].At.Z < -4.0, $"{s.Sides[0].At} {s.Sides[1].At}");
    }

    private static void Latch()
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var floor = AtFloor(a, p);
        var s = new CatchStrips(a.Strips);
        Step(s, a, p, 0.0, Ship(p, 0.5, vx: -0.5), 100e3, floor);
        Check("strips: nothing latched above the strips", !s.Latched && s.Total == TowerVec3.Zero);
        Step(s, a, p, 1.0 / 60.0, Ship(p, 0.39, vx: -0.5), 100e3, floor);
        double k = s.K, c = s.C;
        Check("strips: k = support W / S and c = 2 zeta sqrt(k M), latched at the first touch", s.Latched
            && Math.Abs(k - 0.95 * 100e3 * G / 0.4) < 1e-6 && Math.Abs(c - 2.0 * Math.Sqrt(k * 100e3)) < 1e-6, $"k {k:0} c {c:0}");
        Step(s, a, p, 2.0 / 60.0, Ship(p, 0.3, vx: -0.5), 50e3, floor);
        Check("strips: k and c stay latched as the measured mass changes", s.K == k && s.C == c && s.MassKg == 100e3);
        bool sameOmega = true;
        double omega = Math.Sqrt(a.Strips.Support * G / a.Strips.StrokeM);
        foreach (double m in new[] { 30e3, 95e3, 108e3, 250e3 })
        {
            double km = CatchStrips.Stiffness(a.Strips, m, G), cm = CatchStrips.Damping(a.Strips, km, m);
            sameOmega &= Math.Abs(Math.Sqrt(km / m) - omega) < 1e-9 && Math.Abs(cm / (2.0 * Math.Sqrt(km * m)) - a.Strips.DampingRatio) < 1e-12;
        }
        Check("strips: every ship meets the same dynamics: omega = sqrt(support g / S) (4.83 rad/s), whatever her mass", sameOmega && Math.Abs(omega - 4.826) < 0.001,
            $"{omega:0.000} rad/s");
        s.Reset();
        Check("strips: a new catch latches afresh", !s.Latched && double.IsNaN(s.K) && s.Fade == 1.0);
    }

    private static void Bearing()
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var floor = AtFloor(a, p);
        // A pin-line tilt of 1 deg: the pins 0.084 m apart in height; the lower one presses first.
        var s = new CatchStrips(a.Strips);
        Step(s, a, p, 0.0, Ship(p, 0.38, vx: -0.7, tiltDeg: 1.0), 95e3, floor);
        int low = s.Sides[0].X > 0.0 ? 0 : 1;
        Check("strips: one pin bearing is not Caught", s.Sides[low].X > 0.0 && s.Sides[1 - low].X == 0.0 && !s.Caught,
            $"{s.Sides[0].X:0.000} / {s.Sides[1].X:0.000}");
        Step(s, a, p, 0.1, Ship(p, 0.25, vx: -0.7, tiltDeg: 1.0), 95e3, floor);
        Check("strips: both bearing (each over 5 % of the weight) is Caught", s.Caught && s.Sides.All(x => x.Fn >= CatchStrips.BearingShare * s.WeightN),
            $"{s.Sides[0].Fn / s.WeightN:0.000} / {s.Sides[1].Fn / s.WeightN:0.000} W");

        // One pin down on a pin-line tilt, then the ship rising off it (CLOSE -> ARMED, SHIP ROSE) and coming down again
        // later in the same attempt: the old latch would have started its fade 3 s after that first touch, so the second
        // descent met no spring at all. Off the strips for LiftOffS, the latch ends, and the next touch meets them whole.
        double dt = 1.0 / 60.0, t = 0.0;
        var rose = new CatchStrips(a.Strips);
        for (; t < 0.5; t += dt)
            Step(rose, a, p, t, Ship(p, 0.38, vx: 0.0, tiltDeg: 1.0), 95e3, floor);
        bool firstLatched = rose.Latched && !rose.Caught;
        double firstAt = rose.LatchedAt;
        bool heldBriefly = true;
        for (double t0 = t; t < t0 + CatchStrips.LiftOffS - 2.0 * dt; t += dt)
        {
            Step(rose, a, p, t, Ship(p, 1.5, vx: 0.5), 95e3, floor);
            heldBriefly &= rose.Latched;
        }
        for (double t0 = t; t < t0 + 3.5; t += dt)
            Step(rose, a, p, t, Ship(p, 1.5), 95e3, floor);
        bool released = !rose.Latched && rose.Fade == 1.0;
        Step(rose, a, p, t, Ship(p, 0.3, vx: -0.5), 95e3, floor);
        Check("strips: a ship that touched one strip and rose off it meets the strips afresh coming down again, more than 3 s after the first touch",
            firstLatched && heldBriefly && released && rose.Latched && rose.LatchedAt > firstAt + CatchStrips.FadeAfterS && rose.Fade == 1.0
            && rose.Sides.All(x => x.Fn > 0.0),
            $"first {firstLatched}, held over a short lift {heldBriefly}, released {released}, relatched at +{rose.LatchedAt - firstAt:0.00} s, fade {rose.Fade:0.00}");
    }

    private static void Fade()
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var floor = AtFloor(a, p);
        double m = 95e3, w = m * G, dt = 1.0 / 60.0;
        var s = new CatchStrips(a.Strips);
        // Down through the stroke onto the rails, then resting there with both rails loaded.
        double t = 0.0;
        for (double h = 0.39; h > 0.0; h -= 0.3 * dt, t += dt)
            Step(s, a, p, t, Ship(p, h, vx: -0.3), m, floor);
        double fadeLast = 1.0, worst = 0.0;
        bool monotonic = true, heldWaits = true;
        // Held-over sliver readings do not count toward the fade.
        for (int i = 0; i < 5; i++, t += dt)
        {
            Step(s, a, p, t, Ship(p, 0.0), m, floor, rails: true, held: true);
            heldWaits &= double.IsNaN(s.FadeFrom);
        }
        Check("strips: held-over sliver readings do not start the fade", heldWaits);
        double fadeStart = double.NaN, halfAt = double.NaN, zeroAt = double.NaN;
        for (int i = 0; i < 120; i++, t += dt)
        {
            Step(s, a, p, t, Ship(p, 0.0), m, floor, rails: true);
            monotonic &= s.Fade <= fadeLast + 1e-12;
            fadeLast = s.Fade;
            // Statically the rails carry the rest: rail + spring is the weight, so the spring alone must never pass it.
            worst = Math.Max(worst, s.Total.X / w);
            if (double.IsNaN(fadeStart) && double.IsFinite(s.FadeFrom))
                fadeStart = s.FadeFrom;
            if (double.IsNaN(halfAt) && s.Fade <= 0.5)
                halfAt = t;
            if (double.IsNaN(zeroAt) && s.Fade <= 0.0)
                zeroAt = t;
        }
        Check("strips: the fade starts after three whole readings with both rails loaded", double.IsFinite(fadeStart));
        Check("strips: the fade only falls, 1 to 0 over railCapFadeS", monotonic && s.Fade == 0.0 && Math.Abs(halfAt - fadeStart - 0.5) < 0.02
            && Math.Abs(zeroAt - fadeStart - a.Strips.FadeS) < 0.02, $"half {halfAt - fadeStart:0.000} s, zero {zeroAt - fadeStart:0.000} s");
        Check("strips: the fade never takes rail plus spring above the weight (the spring alone at most support W)", worst <= a.Strips.Support + 1e-9, $"{worst:0.000} W");
        Check("strips: faded out, the strips push nothing and are not Caught", s.Total == TowerVec3.Zero && !s.Caught);

        // Rails never loaded (no sensor, a sensor that does not see them): the fade starts 3 s after the first touch anyway.
        var late = new CatchStrips(a.Strips);
        for (int i = 0; i < 260; i++)
            Step(late, a, p, i * dt, Ship(p, 0.1), m, floor);
        Check("strips: with the rails never loaded the fade starts 3 s after the first touch", double.IsFinite(late.FadeFrom)
            && Math.Abs(late.FadeFrom - late.LatchedAt - CatchStrips.FadeAfterS) < dt + 1e-9, $"from {late.FadeFrom - late.LatchedAt:0.000} s");
    }

    private static void Snap()
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var floor = AtFloor(a, p);
        double dt = 1.0 / 60.0;
        var s = new CatchStrips(a.Strips);
        Step(s, a, p, 0.0, Ship(p, 0.1), 95e3, floor);
        Check("strips: the pose follows the pin while it presses (-x)", Math.Abs(s.Sides[0].Value + 0.3) < 1e-9 && Math.Abs(s.Sides[1].Value + 0.3) < 1e-9);
        Step(s, a, p, dt, Ship(p, 0.0005), 95e3, floor);
        Check("strips: within 1 mm of the rail the strip poses flush (-S)", s.Sides[0].Value == -a.Strips.StrokeM);
        Step(s, a, p, 2 * dt, Ship(p, a.Strips.StrokeM - 0.0005), 95e3, floor);
        Check("strips: within 1 mm of its top the strip poses at rest (0)", s.Sides[0].Value == 0.0);
        Step(s, a, p, 3 * dt, Ship(p, 0.1), 95e3, floor);
        double t = 4 * dt;
        int frames = 0;
        bool rate = true;
        double last = s.Sides[0].Value;
        while (s.Sides[0].Value != 0.0 && frames < 600)
        {
            Step(s, a, p, t, Ship(p, 2.0), 95e3, floor);
            rate &= s.Sides[0].Value - last <= CatchStrips.ReturnMps * dt + 1e-12 && s.Sides[0].Value >= last;
            last = s.Sides[0].Value;
            t += dt;
            frames++;
        }
        bool stays = true;
        for (int i = 0; i < 30; i++, t += dt)
        {
            Step(s, a, p, t, Ship(p, 2.0), 95e3, floor);
            stays &= s.Sides[0].Value == 0.0 && s.Sides[1].Value == 0.0;
        }
        Check("strips: a strip the pin left springs back at 0.5 m/s and snaps to exactly 0, and stays there (nothing re-poses)",
            rate && frames <= (int)Math.Ceiling(0.3 / (CatchStrips.ReturnMps * dt)) + 1 && stays, $"{frames} frames");
        var gone = new CatchStrips(a.Strips);
        Step(gone, a, p, 0.0, Ship(p, 0.1), 95e3, floor);
        gone.Absent(dt);
        Check("strips: no ship: no push, and the strips spring back", gone.Total == TowerVec3.Zero && !gone.Caught && gone.Sides[0].Value > -0.3);
    }

    private static void Spent()
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var floor = AtFloor(a, p);
        // Already on the rails at the first sight of her (a load, a ship set down there): never lift her off them.
        var s = new CatchStrips(a.Strips);
        Step(s, a, p, 0.0, Ship(p, 0.0), 95e3, floor);
        Check("strips: a ship first seen with her pins on the rails is not pushed (the strips are spent)", s.Total == TowerVec3.Zero && s.Fade == 0.0 && s.Latched);
        // The catch's re-adopt after a load.
        var core = new CatchCore(a);
        var input = new CatchInput
        {
            Now = 5.0, Dt = 1.0 / 60.0, DtNext = 1.0 / 60.0, Gravity = G, Port = Port(a), Stbd = Stbd(a), TargetY = CatchSim.TargetY, ArmRefusal = "",
            PortValue = Port(a).ValueOfPhi(floor.Port), StbdValue = Stbd(a).ValueOfPhi(floor.Stbd),
            Ship = new CatchShip { Present = true, Axis = Ship(p, 0.0), MassKg = 95e3, InertiaAcross = 95e3 * 2500.0 / 12.0, ComToCatchM = 12.0, Point = p },
            Forces = new CatchForces { Status = CatchSensorStatus.On, RailPort = 4.6e5, RailStbd = 4.6e5, RailContactPort = true, RailContactStbd = true },
        };
        core.Adopt(input);
        input.Now += 1.0 / 60.0;
        core.Step(input);
        Check("strips: a re-adopted ship on the rails gets no push", core.Strips.Total == TowerVec3.Zero && core.State == CatchState.Hold);
    }

    // The design's 1-D heave model (catch-shock-strips-sim.py), with the spring function itself: from the strip top at
    // v0, the engine at the floor thrust (a ship below 1 hovers on her throttle) until cutFrames frames with the strips
    // bearing, the push from the frame's start held over it, the rail a hard stop whose arrest impulse beyond the
    // frame's own weight goes into KSA's contact-load accumulator (0.5 s decay, 1 cm), the fade from 3 frames on the rail.
    private readonly record struct ModelRun(double K, double C, double CutAt, double XCutM, double PeakW, double RailAt, double RailMps, double PeakPa,
        bool Separated, double OnRailPeakW);

    private static ModelRun Model1D(double massKg, double twrFloor, double v0, double fps, StripSpec? spec = null, int cutFrames = 4, double areaM2 = 0.18)
    {
        StripSpec s = spec ?? StripSpec.Default;
        double w = massKg * G, dt = 1.0 / fps, stroke = s.StrokeM;
        double k = CatchStrips.Stiffness(s, massKg, G), c = CatchStrips.Damping(s, k, massKg);
        double thrust = twrFloor < 1.0 ? w : twrFloor * w;
        double x = 0.0, u = v0, t = 0.0, fadeAt = double.NaN, acc = 0.0, peakPa = 0.0, peak = 0.0, onRailPeak = 0.0;
        double cutAt = double.NaN, xCut = double.NaN, railAt = double.NaN, railMps = double.NaN;
        bool lit = true, onRail = false, touched = false, separated = false;
        int bearing = 0;
        for (int n = 0; n < (int)(8.0 / dt); n++)
        {
            double fade = double.IsNaN(fadeAt) ? 1.0 : Math.Clamp(1.0 - (t - fadeAt) / s.FadeS, 0.0, 1.0);
            double fs = 2.0 * CatchStrips.Normal(0.5 * k, 0.5 * c, x, u, s.RampM, fade);
            peak = Math.Max(peak, fs);
            if (onRail)
                onRailPeak = Math.Max(onRailPeak, fs);
            if (fs > CatchStrips.BearingShare * w)
                bearing++;
            if (lit && bearing >= cutFrames)
            {
                lit = false;
                cutAt = t;
                xCut = x;
            }
            double a = ((lit ? thrust : 0.0) + fs - w) / massKg;
            double un = u - a * dt, xn = x + un * dt, j = 0.0;
            if (xn >= stroke)
            {
                if (!onRail)
                {
                    onRail = true;
                    railAt = t;
                    railMps = un;
                }
                j = Math.Max(0.0, massKg * Math.Max(un, 0.0) - massKg * G * dt);
                xn = stroke;
                un = 0.0;
                if (double.IsNaN(fadeAt) && n > 0)
                    fadeAt = t + 3.0 / fps;
            }
            acc = acc * Math.Exp(-dt / 0.5) + j / areaM2;
            peakPa = Math.Max(peakPa, acc / 0.01);
            x = xn;
            u = un;
            t += dt;
            touched |= x > 0.0;
            if (x < 0.0)
            {
                x = 0.0;
                separated |= touched && !onRail;
            }
        }
        return new ModelRun(k, c, cutAt, xCut, peak / w, railAt, railMps, peakPa, separated, onRailPeak / w);
    }

    private static void Model()
    {
        // The design's cases (section 3's table): mass, floor thrust-to-weight, speed at the strip top.
        (string Name, double M, double Twr, double V0, bool Squeezed)[] cases =
        [
            ("95 t, floor TWR 1.05", 95e3, 1.05, 0.69, false),
            ("95 t, floor TWR 1.13", 95e3, 1.13, 1.05, false),
            ("108 t harness, floor TWR 0.9", 108e3, 0.9, 0.35, false),
            ("95 t squeezed plan, 1.5 m/s", 95e3, 1.1, 1.5, true),
        ];
        foreach (double fps in new[] { 60.0, 30.0 })
        {
            foreach (var c in cases)
            {
                ModelRun r = Model1D(c.M, c.Twr, c.V0, fps);
                string name = $"1-D model, {c.Name}, {fps:0} fps";
                if (Verbose)
                    Console.WriteLine($"  {name}: k {r.K / 1e6:0.00} MN/m c {r.C / 1e6:0.00} MN s/m cut {r.CutAt:0.000} s at {r.XCutM * 100:0.0} cm, peak {r.PeakW:0.000} W, "
                        + $"rail {r.RailAt:0.000} s at {r.RailMps:0.000} m/s, {r.PeakPa:0} Pa");
                Check(name + ": on the rails, arriving under 0.12 m/s", double.IsFinite(r.RailAt) && r.RailMps < 0.12, $"{r.RailMps:0.000} m/s at {r.RailAt:0.00} s");
                Check(name + ": the engine cut before the rails", r.CutAt < r.RailAt, $"cut {r.CutAt:0.000}, rail {r.RailAt:0.000}");
                Check(name + ": no separation from the strips", !r.Separated);
                Check(name + ": pin pressure under 1e6 Pa", r.PeakPa < 1e6, $"{r.PeakPa:0} Pa");
                Check(name + ": on the rails the spring never passes the weight", r.OnRailPeakW <= 1.0, $"{r.OnRailPeakW:0.000} W");
                if (c.Squeezed)
                    Check(name + ": peak push under 1.6 W", r.PeakW < 1.6, $"{r.PeakW:0.000} W");
                if (fps == 60.0 && !c.Squeezed)
                    Check(name + ": the design's numbers (peak about 1.14 W, rail about 0.08 m/s)", Math.Abs(r.PeakW - 1.14) < 0.02 && Math.Abs(r.RailMps - 0.079) < 0.003,
                        $"{r.PeakW:0.000} W, {r.RailMps:0.000} m/s");
            }
        }
        // Why the support is below 1: at 1 the critically damped spring creeps toward the rail and never arrives.
        ModelRun full = Model1D(95e3, 1.05, 0.69, 60.0, StripSpec.Default with { Support = 1.0 });
        Check("1-D model: with a support of 1 the ship never reaches the rails (why it is 0.95)", double.IsNaN(full.RailAt), $"rail at {full.RailAt:0.00} s");
        // A 3 m/s arrival (well off the plan) still lands softly, at about three times the weight.
        ModelRun hard = Model1D(95e3, 1.1, 3.0, 60.0);
        Check("1-D model: a 3 m/s arrival still lands under 0.12 m/s with no separation, peak about 3 W", hard.RailMps < 0.12 && !hard.Separated && hard.PeakW < 3.3,
            $"{hard.RailMps:0.000} m/s, {hard.PeakW:0.00} W");
    }

    // The whole catch with the ship's height integrated under the strips' push: scripted down to the strip tops, then
    // her weight, the push, and the stand-in engine at the floor thrust, cut on Held.
    private static CatchSim HeaveSim(ShipScript script, double planUntil, double massKg, double thrustShare, double fps, double cutRamp = 0.0, bool plan = true)
    {
        var s = new CatchSim(script)
        {
            Heave = true,
            MassKg = massKg,
            InertiaAcross = massKg * 50.0 * 50.0 / 12.0,
            ThrustShare = thrustShare,
            Fps = fps,
            CutRampS = cutRamp,
            PlanUntil = planUntil,
            UsePlan = plan,
        };
        return s.Run(40.0, holdS: 3.0);
    }

    private static void Heave()
    {
        (string Name, double M, double Twr, Func<(ShipScript S, double Until)> Script, bool Plan)[] cases =
        [
            ("95 t, floor TWR 1.05, 0.69 m/s", 95e3, 1.05, () => (CatchSim.ConstDecel(2.4, out double r), r), true),
            ("95 t, floor TWR 1.13, 1.05 m/s", 95e3, 1.13, () => (CatchSim.ConstDecel(5.5, out double r), r), true),
            ("108 t harness, hovering, 0.35 m/s", 108e3, 1.0, () => (CatchSim.ConstDecel(0.6, out double r, 20.0), r), true),
            ("95 t squeezed, 1.5 m/s", 95e3, 1.1, () => (CatchSim.ConstSpeed(1.5, 20.0), double.PositiveInfinity), false),
        ];
        foreach (double fps in new[] { 60.0, 30.0 })
        {
            foreach (var c in cases)
            {
                (ShipScript script, double until) = c.Script();
                CatchSim s = HeaveSim(script, until, c.M, c.Twr, fps);
                string name = $"heave, {c.Name}, {fps:0} fps";
                double w = c.M * G;
                if (Verbose)
                    Console.WriteLine($"  {name}: close {s.CloseAt:0.00} touch {s.FirstStripAt:0.000} at {s.StripTouchMps:0.00} m/s, caught {s.StripsCaughtAt:0.000} contact {s.ContactAt:0.000} "
                        + $"cut {s.CutAt:0.000}, rails {s.LandedAt:0.000} at {s.RailArrivalMps:0.000} m/s, seated {s.SeatedAt:0.00}, peak {s.PeakStripN / w:0.000} W, "
                        + $"{string.Join(">", s.States.Select(x => x.S))} {s.Core.Machine.Reason}");
                Check(name + ": caught (HOLD, clamped), the arms never opened after CONTACT", s.Core.State == CatchState.Hold && s.Core.Machine.Clamped
                    && !s.States.Exists(x => x.S == CatchState.Abort) && !s.OpenedAfterContact, string.Join(">", s.States.Select(x => x.S)) + " " + s.Core.Machine.Reason);
                Check(name + ": CLOSE before the pins reach the strip tops", s.CloseAt < s.FirstStripAt, $"close {s.CloseAt:0.000}, touch {s.FirstStripAt:0.000}");
                Check(name + ": CONTACT from both strips bearing, Held and the cut before the rails", s.StripsCaughtAt <= s.ContactAt && s.CutAt < s.LandedAt
                    && Math.Abs(s.HeldAt - s.ContactAt) < 1e-9, $"caught {s.StripsCaughtAt:0.000} contact {s.ContactAt:0.000} cut {s.CutAt:0.000} rails {s.LandedAt:0.000}");
                Check(name + ": the cut within 0.15 s of the first touch (three readings, then Held)", s.CutAt - s.FirstStripAt <= 0.15 + 1e-9,
                    $"{s.CutAt - s.FirstStripAt:0.000} s");
                Check(name + ": on the rails under 0.15 m/s", s.RailArrivalMps < 0.15, $"{s.RailArrivalMps:0.000} m/s");
                Check(name + ": no separation from the strips", !s.Separated);
                Check(name + ": peak push under 1.6 W, and on the rails at most the weight", s.PeakStripN < 1.6 * w && s.PeakStripAfterLandN <= w,
                    $"{s.PeakStripN / w:0.000} W, {s.PeakStripAfterLandN / w:0.000} W on the rails");
                Check(name + ": SEATED once the fade has handed the rails the weight", s.SeatedAt > s.LandedAt && double.IsFinite(s.Core.Strips.FadeFrom)
                    && s.SeatedAt > s.Core.Strips.FadeFrom, $"seated {s.SeatedAt:0.00} landed {s.LandedAt:0.00} fade {s.Core.Strips.FadeFrom:0.00}");
                Check(name + ": the spring faded out by the end", s.Core.Strips.Fade == 0.0 && s.Core.Strips.Total == TowerVec3.Zero);
            }
        }
        // The engine's run-down: 0.1 s instead of instant still lands softly.
        CatchSim ramp = HeaveSim(CatchSim.ConstDecel(5.5, out double r1), r1, 95e3, 1.13, 60.0, cutRamp: 0.1);
        Check("heave: a 0.1 s engine run-down still lands under 0.15 m/s with no separation", ramp.RailArrivalMps < 0.15 && !ramp.Separated
            && ramp.Core.State == CatchState.Hold, $"{ramp.RailArrivalMps:0.000} m/s, {ramp.Core.State}");
        // An engine never cut (no flight computer to tell): the strips hold her up at her floor thrust, CONTACT and no SEATED.
        var lit = new CatchSim(CatchSim.ConstDecel(2.4, out double r2))
        {
            Heave = true, MassKg = 95e3, InertiaAcross = 95e3 * 50.0 * 50.0 / 12.0, ThrustShare = 1.05, CutOnHeld = false, PlanUntil = r2,
        }.Run(30.0);
        Check("heave: an engine never cut gives CONTACT but no SEATED, the pins never on the rails", !double.IsNaN(lit.ContactAt) && double.IsNaN(lit.SeatedAt)
            && double.IsNaN(lit.LandedAt), $"{lit.Core.State} landed {lit.LandedAt:0.00}");
    }

    // The strips meet the pins 0.4 m higher than the rails did: the arms must be in CLOSE (at the floor) before then.
    private static void CloseFirst()
    {
        foreach (double a in new[] { 1.2, 2.4, 5.0, 8.6 })
        {
            CatchSim s = new CatchSim(CatchSim.ConstDecel(a, out double rest)) { PlanUntil = rest }.Run();
            Check($"strips: decel {a} m/s², plan: CLOSE before the pins reach the strip tops", s.CloseAt < s.FirstStripAt, $"close {s.CloseAt:0.000}, touch {s.FirstStripAt:0.000}");
        }
        foreach (double v in new[] { 2.0, 4.0 })
        {
            CatchSim s = new CatchSim(CatchSim.ConstSpeed(v)) { UsePlan = false }.Run();
            Check($"strips: constant {v} m/s: CLOSE before the pins reach the strip tops", s.CloseAt < s.FirstStripAt, $"close {s.CloseAt:0.000}, touch {s.FirstStripAt:0.000}");
        }
    }
}
