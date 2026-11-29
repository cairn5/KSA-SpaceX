using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>
/// The arms' close on the time to go (CatchCore.DueLeadS, 2026-11-29; the user: "the arms should just start wide and then
/// come in at their own rate with the time to go"; "they come in, they brush the sides of the ship, and then it settles
/// straight onto them"; "once one bumper makes contact, treat that as the new correct landing position, and the other
/// bumper should move in"), on CatchSim's scripted Starship at the 12 m standoff with the aborts off, as the game starts
/// them: the arrivals of AFC's agreed approach (r5-afc-design c2: about 13 m/s at pins 10 m, 8 m/s at 5 m) and faster,
/// a creep, plans that say sooner or later than she comes, a ship off the axis (in reach, and out of the far arm's reach,
/// where the arms hold off her), the first touch and its Cradled report, and a wave-off climb.
/// KSASTARBASE_CATCH_VERBOSE=1 prints one line per case.
/// </summary>
internal static class ScheduleChecks
{
    private static readonly bool Verbose = Environment.GetEnvironmentVariable("KSASTARBASE_CATCH_VERBOSE") == "1";

    // KSASTARBASE_SCHEDULE_TRACE=<case name part> prints that case every 0.25 s.
    private static bool Trace;
    private static readonly string? TraceCase = Environment.GetEnvironmentVariable("KSASTARBASE_SCHEDULE_TRACE");

    /// <summary>One run's measures; times are the sim's, s.</summary>
    private sealed class Measures
    {
        public double StripT = double.NaN, BothOnT = double.NaN, MoveT = double.NaN, DueT = double.NaN, TouchT = double.NaN, CradledT = double.NaN;
        public double WaveOffT = double.NaN, WaveOffPins = double.NaN, TouchPins = double.NaN;
        public double FlapClear = double.PositiveInfinity, HeldFace = double.PositiveInfinity, MinPadGap = double.PositiveInfinity;
        public bool ReachHeld, CradledAfterContact;
        private readonly double[] _phi0 = [double.NaN, double.NaN];

        public void Frame(CatchSim sim, in ShipAxis truth, CatchState s)
        {
            CatchCore c = sim.Core;
            CatchPointSpec p = sim.Point;
            CatchArmsSpec arms = sim.Arms;
            double t = sim.Time, r = p.BodyRadiusM;
            double h = CatchGeometry.PinHeight(truth, p, CatchSim.DatumX) - arms.Strips.StrokeM;
            if (double.IsNaN(StripT) && h <= 0.0)
                StripT = t;
            if (double.IsNaN(DueT) && (c.Due[0] || c.Due[1]))
                DueT = t;
            if (double.IsNaN(TouchT) && c.Touched)
            {
                TouchT = t;
                TouchPins = h;
            }
            if (double.IsNaN(WaveOffT) && c.Report == CatchReport.WaveOff)
            {
                WaveOffT = t;
                WaveOffPins = h;
            }
            if (c.Report == CatchReport.Cradled)
            {
                CradledT = double.IsNaN(CradledT) ? t : CradledT;
                CradledAfterContact |= c.Machine.Contact;
            }
            ReachHeld |= c.ReachHolding;
            if (Trace && (int)(t * 4.0) != (int)((t - 1.0 / sim.Fps) * 4.0))
                Console.WriteLine($"    t {t,6:0.00} {s,-6} pins {h,6:0.00} vz {truth.V.X,6:0.00} CEz {c.CEz,5:0.00} togo {c.StripTau,5:0.00} due {(c.Due[0] ? "Y" : "n")}{(c.Due[1] ? "Y" : "n")} "
                    + $"sched {c.SchedGapM[0],5:0.00}/{c.SchedGapM[1],5:0.00} gap {c.Arms[0].GapM,5:0.00}/{c.Arms[1].GapM,5:0.00} travel {c.TravelS[0],4:0.00}/{c.TravelS[1],4:0.00} "
                    + $"ref {c.RefDeg(0),6:0.00}/{c.RefDeg(1),6:0.00} tq {c.Plants[0].Torque / 1e6:0.0}/{c.Plants[1].Torque / 1e6:0.0} g {c.Controllers[0].GuardActive}/{c.Controllers[1].GuardActive} star {c.StarDeg(0),6:0.00}/{c.StarDeg(1),6:0.00} cr {c.CradleY:0.00},{c.CradleZ:0.00} phi {c.Arms[0].PhiDeg,6:0.00}/{c.Arms[1].PhiDeg,6:0.00} fl {c.FloorDeg(0),6:0.00}/{c.FloorDeg(1),6:0.00} min {c.Plants[0].ThetaMin / TowerKinematics.DegToRad,6:0.00}/{c.Plants[1].ThetaMin / TowerKinematics.DegToRad,6:0.00} modes {c.Modes[0]}/{c.Modes[1]} strips {c.Strips.Sides[0].Over}/{c.Strips.Sides[1].Over} {c.Strips.Sides[0].Fn:0}/{c.Strips.Sides[1].Fn:0} {(c.ReachHolding ? "REACH " : "")}{(c.Touched ? "TOUCH " : "")}{(c.Snug ? "SNUG " : "")}{(c.HoldingOpen ? "OPEN " : "")}{c.Machine.Reason}");
            bool pre = s is CatchState.Armed or CatchState.Close && !c.Machine.Contact;
            bool on = true;
            for (int i = 0; i < 2; i++)
            {
                ArmFrame f = i == 0 ? sim.Port : sim.Stbd;
                double phi = c.Plants[i].Theta;
                if (double.IsNaN(_phi0[i]) && c.Machine.Drives)
                    _phi0[i] = phi;
                if (double.IsNaN(MoveT) && Math.Abs(phi - _phi0[i]) > 0.3 * TowerKinematics.DegToRad)
                    MoveT = t;
                double gap = f.PadGap(phi, truth, r);
                double floor = f.Target(r + arms.GapM, truth, out _);
                on &= gap <= arms.GapM + CatchCore.HoldSlackM + 0.03 || (floor <= f.PhiMin && phi <= f.PhiMin + 0.25 * TowerKinematics.DegToRad);
                if (!pre || !c.HullAlongside)
                    continue;
                // The nearest arm face where the hull is: the pad, and the inner face at the arm's top, datum and bottom.
                double rh = r / Math.Max(0.5, truth.A.X);
                double face = CatchSim.HullSpans(truth, f.PadCentre(phi), p) ? gap : double.PositiveInfinity;
                foreach (double x in new[] { f.TopX, f.DatumX, f.BottomX })
                    if (CatchSim.HullSpans(truth, truth.At(x), p))
                        face = Math.Min(face, f.RailDistance(phi, truth.At(x)) - rh);
                MinPadGap = Math.Min(MinPadGap, gap);
                if (c.ReachHolding)
                    HeldFace = Math.Min(HeldFace, face);
                double bl = CatchSim.DatumX + arms.ArmBottomM - CatchCore.HullBandMarginM, bh = CatchSim.DatumX + arms.ArmTopM + CatchCore.HullBandMarginM;
                double cos = Math.Max(0.5, truth.A.X), baseX = truth.C.X - p.HullBelowM * cos;
                if (baseX + CatchCore.FlapSpanM * cos > bl && baseX < bh)
                    FlapClear = Math.Min(FlapClear, face - p.FlapReachM);
            }
            if (double.IsNaN(BothOnT) && on && pre && c.HullAlongside)
                BothOnT = t;
        }

        public string Say(CatchSim s)
            => $"due {DueT - StripT:+0.00;-0.00}, moved {MoveT - StripT:+0.00;-0.00}, both on the hull {BothOnT - StripT:+0.00;-0.00}, touch {TouchT - StripT:+0.00;-0.00}, "
                + $"Cradled {CradledT - StripT:+0.00;-0.00}, Held {s.HeldAt - StripT:+0.00;-0.00} (s from the strip tops at {StripT:0.00}); flaps {FlapClear:0.00} m, "
                + $"reach hold {ReachHeld} (faces {HeldFace:0.00} m), wave-off {WaveOffT - StripT:+0.00;-0.00} at pins {WaveOffPins:0.00} m, rails {s.RailGapAtArrival[0]:0.000}/{s.RailGapAtArrival[1]:0.000} m; "
                + string.Join(">", s.States.Select(x => x.S)) + " " + s.Core.Machine.Reason;
    }

    // Stand-ins for AdvancedFlightComputer.Api.ExternalContact: today's (no KindsKnown) and one that reads Cradled.
    private static class OldContact
    {
        public const int SchemaVersion = 1;
    }

    private static class NewContact
    {
        public const int SchemaVersion = 1;
        public const int KindsKnown = 3;
    }

    public static void Run()
    {
        // The bridge: Cradled goes only to an AFC that says it reads it; Held and WaveOff to any.
        int oldKinds = AfcContactKinds.Of(typeof(OldContact)), newKinds = AfcContactKinds.Of(typeof(NewContact));
        Check("schedule, the AFC bridge: an AFC without KindsKnown reads Held and WaveOff only, and is sent no Cradled", oldKinds == 2
            && AfcContactKinds.Sends(CatchReport.Held, oldKinds) && AfcContactKinds.Sends(CatchReport.WaveOff, oldKinds) && !AfcContactKinds.Sends(CatchReport.Cradled, oldKinds),
            $"{oldKinds}");
        Check("schedule, the AFC bridge: one with KindsKnown 3 is sent Cradled (kind 3) too", newKinds == 3 && (int)CatchReport.Cradled == 3
            && AfcContactKinds.Sends(CatchReport.Cradled, newKinds) && !AfcContactKinds.Sends(CatchReport.None, newKinds), $"{newKinds}");
        // The strips push only with a pin clearly over them (CatchStrips.OverRampM).
        Check("schedule, the strips: a pin at its rail's face pushes nothing, 1 cm past a fifth, 5 cm past or more all",
            CatchStrips.OverShare(0.0) == 0.0 && Math.Abs(CatchStrips.OverShare(0.01) - 0.2) < 1e-12 && CatchStrips.OverShare(0.05) == 1.0
            && CatchStrips.OverShare(0.12) == 1.0 && CatchStrips.OverShare(-0.01) == 0.0 && CatchStrips.OverShare(double.NaN) == 0.0);
        bool aborts = CatchMachine.Aborts;
        CatchMachine.Aborts = false;
        try
        {
            Cases();
        }
        finally
        {
            CatchMachine.Aborts = aborts;
        }
    }

    // (pins over the strip tops, sink speed) knots of AFC's c2 arrival, a fast one, and creeps.
    private static readonly (double, double)[] C2 = [(70.0, 21.0), (30.0, 17.0), (10.0, 13.3), (5.0, 8.1), (1.0, 2.5), (0.0, 0.6)];
    private static readonly (double, double)[] Fast = [(70.0, 28.0), (18.6, 20.0), (0.3, 1.0)];
    private static readonly (double, double)[] Creep05 = [(70.0, 18.0), (4.0, 0.5)];
    private static readonly (double, double)[] Creep03 = [(70.0, 18.0), (6.0, 0.3)];

    private static (CatchSim Sim, Measures M) Fly(Func<double, (double, double, double, double, double)> f, Action<CatchSim>? set = null, double runS = 60.0, string name = "")
    {
        var sim = new CatchSim(Scripted(f), CatchSim.Specs().Arms, CatchSim.Specs().Point) { Heave = true, ThrustShare = 1.0 };
        Trace = TraceCase is { Length: > 0 } && name.Contains(TraceCase, StringComparison.OrdinalIgnoreCase);
        set?.Invoke(sim);
        var m = new Measures();
        sim.Observe = (s, truth, st) => m.Frame(s, truth, st);
        sim.Run(runS, 1.0);
        return (sim, m);
    }

    private static void Cases()
    {
        double lead = CatchCore.DueLeadS + CatchCore.DueMarginS;
        // AFC's agreed approach, with its plan and without: the arms wait at the standoff until due, then each comes in at
        // its own rate and is on the hull as the pins reach the strips; caught.
        foreach (bool plan in new[] { true, false })
        {
            string name = $"schedule, c2 arrival ({(plan ? "plan" : "extrapolated")})";
            (CatchSim s, Measures m) = Fly(Knots(C2), x => x.UsePlan = plan);
            Say(name, s, m);
            Check($"{name}: the arms wait at the standoff until an arm is due, at least {lead:0.0} s before the strip tops", m.MoveT >= m.DueT - 1e-9
                && m.StripT - m.DueT >= lead, m.Say(s));
            Check($"{name}: both arms on the hull by the strip tops{(plan ? "" : " (extrapolated: by the rail tops)")}",
                m.BothOnT <= (plan ? m.StripT : s.LandedAt) + 1e-9, m.Say(s));
            Check($"{name}: the aft flaps clear of every arm face", m.FlapClear >= 0.0, m.Say(s));
            Check($"{name}: caught, Held", s.Core.State == CatchState.Hold && double.IsFinite(s.HeldAt) && !m.ReachHeld, m.Say(s));
        }
        // Faster than AFC flies (20 m/s at pins 18.6 m): still on her by the strip tops, the flaps passed clear.
        {
            (CatchSim s, Measures m) = Fly(Knots(Fast));
            Say("schedule, fast arrival", s, m);
            Check("schedule, fast arrival (20 m/s at pins 18.6 m, plan): both arms on the hull by the strip tops, the flaps clear, caught",
                m.BothOnT <= m.StripT + 1e-9 && m.FlapClear >= 0.0 && s.Core.State == CatchState.Hold, m.Say(s));
        }
        // A creep (13:36: 0.5 m/s from pins 4 m): the arms do not wait on the hull for it, they come in as she settles
        // (the height line had them on her 4.7 s early).
        foreach (double warp in new[] { 1.0, 1.5, 0.67 })
        {
            string name = $"schedule, a 0.5 m/s creep from pins 4 m{(warp == 1.0 ? "" : warp > 1.0 ? ", the plan 1.5x sooner than she comes" : ", the plan 1.5x later than she comes")}";
            (CatchSim s, Measures m) = Fly(Knots(Creep05), x => x.PlanWarp = warp);
            Say(name, s, m);
            Check($"{name}: both arms on the hull by the strip tops but not over 2 s before, caught", m.BothOnT <= m.StripT + 1e-9 && m.StripT - m.BothOnT <= 2.0
                && s.Core.State == CatchState.Hold, m.Say(s));
        }
        // A plan later than she comes, on the c2 arrival: the rest guard (braking to rest at the strips) keeps the arms in time.
        {
            (CatchSim s, Measures m) = Fly(Knots(C2), x => x.PlanWarp = 0.67);
            Say("schedule, c2 with a plan later than she comes", s, m);
            Check("schedule, c2 with a plan 1.5x later than she comes: both arms on the hull by the strip tops, caught", m.BothOnT <= m.StripT + 1e-9
                && s.Core.State == CatchState.Hold, m.Say(s));
        }
        // 1.5 m off the axis to the end, in reach: a pad's first touch re-centres the catch on her (CLOSE "PAD TOUCH", the
        // other arm closing in), Cradled reported from the touch until CONTACT, caught.
        {
            (CatchSim s, Measures m) = Fly(Knots(C2, lateral: (t, h) => (-1.5, 0.0)));
            Say("schedule, 1.5 m off", s, m);
            Check("schedule, 1.5 m off the axis: a pad's first touch, then CLOSE on it, Cradled reported before CONTACT and not after", double.IsFinite(m.TouchT)
                && s.States.Exists(x => x.S == CatchState.Close) && double.IsFinite(m.CradledT) && m.CradledT < s.ContactAt && !m.CradledAfterContact, m.Say(s));
            Check("schedule, 1.5 m off the axis: both arms on the hull by the strip tops, caught", m.BothOnT <= m.StripT + 1e-9 && s.Core.State == CatchState.Hold, m.Say(s));
        }
        // Out of reach to the end: held off her (the reach hold), never closed onto her hull, and waved off (aborts off) before
        // the pins reach the strips, so the flight computer does not cut over open arms. Changed deliberately 2026-11-29 (the
        // pair swings toward an off-axis ship: 2.2 and 2.5 m off, out of the old arms' reach on their -8 deg stops, are caught
        // now; an unrolled ship's pins reach the turned rails to about 6.2 m, PairChecks A3): out of reach is now 7 m off.
        foreach (double ez in new[] { -7.0, 7.0 })
        {
            (CatchSim s, Measures m) = Fly(Knots(C2, lateral: (t, h) => (ez, 0.0)), runS: 20.0, name: $"{ez:+0.0;-0.0} m off");
            string who = $"schedule, {ez:+0.0;-0.0} m off";
            Say(who, s, m);
            Check($"{who} (out of the pins' reach of the turned rails): the reach hold keeps every arm face over 1 m off her hull, no pad touches, no Held",
                m.ReachHeld && m.HeldFace >= 1.0 && double.IsNaN(m.TouchT) && double.IsNaN(s.HeldAt), m.Say(s));
            Check($"{who}: waved off (OUT OF REACH AT THE STRIPS, the aborts off) with the pins 1 m over the strip tops, not lower or much higher",
                double.IsFinite(m.WaveOffT) && m.WaveOffPins > 0.0 && m.WaveOffPins <= CatchCore.ReachWaveOffBelowM + 0.05
                && s.States.Exists(x => x.S == CatchState.Abort), m.Say(s));
        }
        // 13:36-like: off the axis from high up, coming back across at 0.5 m/s, creeping 0.3 m/s: held off her while out of
        // reach, then caught once back in it. Changed deliberately 2026-11-29 (13:36's 2.6 m off is in the pair swing's
        // reach): 7 m off, back across from pins 3 m (was 2.6 m off from pins 1.7 m), in reach again from 6.2 m and in the
        // capture box from 5 m with the pins 1.8 m over the strips. Her sideways speed stops once she is on the axis (the old
        // script went on reporting 0.5 m/s there, unseen while she arrived at the end).
        {
            static double Ez(double h) => Math.Min(0.0, -7.0 + (3.0 - h) / 0.3 * 0.5);
            (CatchSim s, Measures m) = Fly(Knots(Creep03, lateral: (t, h) => h > 3.0 ? (-7.0, 0.0) : (Ez(h), Ez(h) < 0.0 ? 0.5 : 0.0)), name: "13:36");
            Say("schedule, 13:36-like", s, m);
            Check("schedule, 13:36-like (7 m off, back at 0.5 m/s from pins 3 m): held off her out of reach, caught once back in it, never waved off", m.ReachHeld
                && m.HeldFace >= 1.0 && s.Core.State == CatchState.Hold && double.IsNaN(m.WaveOffT), m.Say(s));
        }
        // A knock on a pad (the sensor, 5 kN for 0.1 s) while her aft flaps pass the arms, pins about 27 m up: not the first
        // touch (review 2026-11-29: it was, and CLOSE, the snug and Cradled came 3 s early, the flap floor dropped). The touch
        // comes near the end, and she is caught.
        foreach (double ez in new[] { 0.0, -1.0 })
        {
            bool knocked = false;
            double knockAt = double.NaN, knockPins = double.NaN;
            (CatchSim s, Measures m) = Fly(Knots(C2, lateral: (t, h) => (ez, 0.0)), x => x.ForceHook = (sim, f) =>
            {
                if (!knocked && sim.Core.FlapsAlongside && sim.Core.Closing && sim.Core.State == CatchState.Armed && sim.Core.Dz < 27.0)
                {
                    knocked = true;
                    knockAt = sim.Time;
                    knockPins = sim.Core.PinHeight;
                }
                if (knocked && sim.Time - knockAt < 0.1)
                    f.PadPort = 5000.0;
                return f;
            }, name: "knock");
            string name = $"schedule, a knock on the port pad with the flaps alongside{(ez == 0.0 ? "" : $", {-ez:0.0} m off")}";
            Say(name, s, m);
            Check($"{name}: not the first touch (that comes with the pins within {CatchCore.ReachCommitBelowM:0} m of the strips), no Cradled before it, caught",
                knocked && knockPins > CatchCore.ReachCommitBelowM && double.IsFinite(m.TouchT) && m.TouchPins <= CatchCore.ReachCommitBelowM && m.TouchT > knockAt + 0.1
                && !(m.CradledT < m.TouchT) && m.FlapClear >= 0.0 && s.Core.State == CatchState.Hold, $"knock at pins {knockPins:0.0} m, touch at pins {m.TouchPins:0.00} m; " + m.Say(s));
        }
        // A hull that leaves the capture box once an arm is due (the aborts on, as the window's TOWER ABORTS box sets them):
        // waved off as one outside it while the arms wait.
        {
            CatchMachine.Aborts = true;
            try
            {
                (CatchSim s, Measures m) = Fly(Knots(C2, lateral: (t, h) => h > 34.0 ? (0.0, 0.0) : (Math.Max(-7.0, -(34.0 - h) * 0.4), -6.0)), runS: 20.0, name: "leaves the box");
                Say("schedule, leaves the box once due", s, m);
                Check("schedule, a hull leaving the capture box once an arm is due (aborts on): waved off OUTSIDE THE CAPTURE BOX", double.IsFinite(m.DueT)
                    && s.States.Exists(x => x.S == CatchState.Abort) && s.Core.Machine.Reason.Contains("OUTSIDE THE CAPTURE BOX") && double.IsFinite(m.WaveOffT),
                    m.Say(s));
            }
            finally
            {
                CatchMachine.Aborts = false;
            }
        }
        // The flight computer pulling her back to the axis after the touch, against hearing Cradled and holding where she is.
        {
            (CatchSim pulled, Measures mp) = Fly(Knots(C2, lateral: (t, h) => (-1.2, 0.0)), x => { x.Lateral = true; x.AfcPullMps2 = 0.8; });
            (CatchSim heard, Measures mh) = Fly(Knots(C2, lateral: (t, h) => (-1.2, 0.0)), x => { x.Lateral = true; x.AfcPullMps2 = 0.8; x.AfcHearsCradled = true; });
            Say("schedule, 1.2 m off, AFC pulling to the axis", pulled, mp);
            Say("schedule, 1.2 m off, AFC hearing Cradled", heard, mh);
            double Asym(CatchSim x) => Math.Abs(x.RailGapAtArrival[0] - x.RailGapAtArrival[1]);
            Check("schedule, 1.2 m off, lateral: caught whether or not the flight computer reads Cradled", pulled.Core.State == CatchState.Hold
                && heard.Core.State == CatchState.Hold && double.IsFinite(heard.HeardCradledAt), mp.Say(pulled) + " | " + mh.Say(heard));
            Check("schedule, 1.2 m off, lateral: heeding Cradled leaves the rails no less even under the pins", Asym(heard) <= Asym(pulled) + 0.005,
                $"{Asym(heard):0.000} m heeded, {Asym(pulled):0.000} m pulled to the axis");
        }
        // A climb from low (the pins 1 and 3 m over the strip tops, at 3 m/s): the capture ends at once in ARMED (from
        // CLOSE, once SHIP ROSE has her back in ARMED: a metre over the floor's height) and the arms open and stay wide
        // while she climbs (review 2026-11-29: the backstop brought them back in, Capturing until she was 8 m up).
        foreach (double hz in new[] { -1.6, 0.4 })
        {
            var s = new CatchSim(CatchSim.Hover(hz, 2.0, 2.0, 60.0, climb: 3.0), CatchSim.Specs().Arms, CatchSim.Specs().Point) { Heave = false, PlanUntil = 40.0 };
            var m = new Measures();
            double climbAt = double.NaN, armedAt = double.NaN, capturingTill = double.NaN, gapAt1s = double.NaN, closedBy = 0.0;
            var lastGap = new double[] { double.NaN, double.NaN };
            s.Observe = (x, truth, st) =>
            {
                m.Frame(x, truth, st);
                if (truth.V.X <= 1.0)
                    return;
                if (double.IsNaN(climbAt))
                    climbAt = x.Time;
                if (double.IsNaN(armedAt) && st == CatchState.Armed)
                    armedAt = x.Time;
                if (x.Core.Machine.Capturing)
                    capturingTill = x.Time;
                for (int i = 0; i < 2; i++)
                {
                    ArmFrame f = i == 0 ? x.Port : x.Stbd;
                    double gap = f.PadGap(x.Core.Plants[i].Theta, truth, x.Point.BodyRadiusM);
                    if (x.Time - armedAt > ClimbGraceS && double.IsFinite(lastGap[i]))
                        closedBy = Math.Max(closedBy, lastGap[i] - gap);
                    lastGap[i] = gap;
                }
                if (double.IsNaN(gapAt1s) && x.Time - armedAt >= 1.0)
                    gapAt1s = Math.Min(lastGap[0], lastGap[1]);
            };
            s.Run(16.0, 1.0);
            string name = $"schedule, a climb from pins {hz + PinsOverDz:0.0} m over the strips";
            Say(name, s, m);
            Check($"{name}: in ARMED the capture over within 0.6 s, the arms never closing on her after that, wider than 1.5 m 1 s on, back in ARMED",
                capturingTill - Math.Max(climbAt, armedAt) <= 0.6 && closedBy <= 0.01 && gapAt1s >= 1.5 && s.Core.State == CatchState.Armed && !s.Core.Machine.Capturing,
                $"ARMED {armedAt - climbAt:0.00} s into the climb, capturing till {capturingTill - climbAt:0.00} s, closed {closedBy:0.000} m, nearest pad {gapAt1s:0.00} m 1 s on; " + m.Say(s));
        }
        // A wave-off: hovering over the arms, then climbing away: the arms never close onto her.
        {
            var s = new CatchSim(CatchSim.Hover(3.4, 2.0, 2.0, 60.0, climb: 3.0), CatchSim.Specs().Arms, CatchSim.Specs().Point) { Heave = true, PlanUntil = 40.0 };
            var m = new Measures();
            s.Observe = (x, truth, st) => m.Frame(x, truth, st);
            s.Run(12.0, 1.0);
            Say("schedule, wave-off climb", s, m);
            Check("schedule, a wave-off climb from a hover: no pad within 3.5 m of her, back to ARMED", m.MinPadGap >= CatchCore.FlapClearM + s.Point.FlapReachM
                && s.Core.State == CatchState.Armed && !s.Core.Machine.Capturing, m.Say(s));
        }
    }

    private static void Say(string name, CatchSim s, Measures m)
    {
        if (Verbose)
            Console.WriteLine($"  {name}: {m.Say(s)}");
    }

    // Her pin line turned `deg` about the vertical (toward +Y, the arms' tips, at its +Z end), the rest of the script as it is.
    private static void Roll(CatchSim x, double deg)
    {
        ShipScript inner = x.Script;
        double r = deg * TowerKinematics.DegToRad, c = Math.Cos(r), sn = Math.Sin(r);
        x.Script = t =>
        {
            var (cp, v, a, pin) = inner(t);
            return (cp, v, a, new TowerVec3(pin.X, pin.Y * c + pin.Z * sn, pin.Z * c - pin.Y * sn));
        };
    }

    // A climb's first moments, before the capture can have ended (ClimbS plus a frame or two), s.
    private const double ClimbGraceS = 0.6;

    // A ship's catch point and axis from (dz, vz, ez, vez, tilt), leaning across the arms (toward +Z).
    private static ShipScript Scripted(Func<double, (double Dz, double Vz, double Ez, double Vez, double TiltDeg)> f)
        => t =>
        {
            var (dz, vz, ez, vez, tilt) = f(t);
            double a = tilt * TowerKinematics.DegToRad;
            var axis = new TowerVec3(Math.Cos(a), 0, Math.Sin(a));
            var pin = new TowerVec3(-Math.Sin(a), 0, Math.Cos(a));
            return (new TowerVec3(CatchSim.DatumX + dz, CatchSim.TargetY, ez), new TowerVec3(vz, 0, vez), axis, pin);
        };

    // The lower pin's underside over its strip top for CatchSim's Starship: the catch point's dz + 3 - 0.4.
    private const double PinsOverDz = 3.0 - 0.4;

    /// <summary>
    /// A descent by knots of (pins over the strip tops, sink speed), constant deceleration between knots, then at the last
    /// knot's speed on down; t = 0 at the first knot. Lateral (ez, vez) of (t, pins' height) as given.
    /// </summary>
    private static Func<double, (double, double, double, double, double)> Knots((double H, double V)[] k, Func<double, double, (double Ez, double Vez)>? lateral = null)
    {
        int n = k.Length;
        var t0 = new double[n];
        var acc = new double[n];
        for (int i = 0; i + 1 < n; i++)
        {
            double dh = k[i].H - k[i + 1].H;
            acc[i] = (k[i].V * k[i].V - k[i + 1].V * k[i + 1].V) / (2.0 * dh);
            t0[i + 1] = t0[i] + (Math.Abs(acc[i]) > 1e-9 ? (k[i].V - k[i + 1].V) / acc[i] : dh / k[i].V);
        }
        return t =>
        {
            int i = n - 1;
            for (int j = 0; j + 1 < n; j++)
            {
                if (t < t0[j + 1])
                {
                    i = j;
                    break;
                }
            }
            double s = t - t0[i];
            double h = i == n - 1 ? k[i].H - k[i].V * s : k[i].H - k[i].V * s + 0.5 * acc[i] * s * s;
            double v = i == n - 1 ? k[i].V : k[i].V - acc[i] * s;
            (double ez, double vez) = lateral?.Invoke(t, h) ?? (0.0, 0.0);
            return (h - PinsOverDz, -v, ez, vez, 0.0);
        };
    }
}
