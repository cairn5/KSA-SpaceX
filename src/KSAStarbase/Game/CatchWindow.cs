using System.Globalization;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>
/// The CATCH section of the STARBASE TOWER window, for a tower with [[catchArms]]: the ship, ARM / DISARM / ABORT /
/// RELEASE / FORCE RELEASE (two clicks), the clamp setpoint and CLAMP, the feed-forward source, and a DUMMY TARGET for
/// the first game test; then the state, its reason and alarm, NO-OPEN, the ship's errors, the time budget, each arm's
/// angle, speed, torque, pad gap, mode and flags, the sensor, the CONTACT and SEATED lamps and the plan's age; and the
/// RAIL CAPS (each arm's rail cap: its compression and push, the fade, the push applied) with SPRING TEST. The window only presses
/// buttons; the tick does the rest.
/// </summary>
internal static class CatchWindow
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static readonly float4 WarnInk = new(1f, 0.72f, 0.25f, 1f);
    private static readonly float4 BadInk = new(1f, 0.35f, 0.3f, 1f);
    private static readonly float4 GoodInk = new(0.45f, 0.9f, 0.45f, 1f);
    private static readonly string[] FeedNames = ["AUTO", "PLAN", "EXTRAP", "OFF"];
    private static double _forceArmedUntil = double.NegativeInfinity;
    private static readonly List<Vehicle> _ships = new();

    /// <summary>Whether a ship is held, so the window greys the sliders and presets.</summary>
    internal static bool Caught(TowerHandle t) => t.State.Caught;

    internal static void Section(TowerHandle t)
    {
        CatchController? c = CatchManager.For(t);
        if (c == null)
            return;
        ImGui.Separator();
        if (!ImGui.CollapsingHeader("CATCH##KSAStarbaseCatch", ImGuiTreeNodeFlags.DefaultOpen))
            return;
        CatchCore core = c.Core;
        CatchMachine m = core.Machine;

        ShipRow(t, c);
        Buttons(t, c);
        StateLines(t, c);
        if (c.ArmWhenReady)
            ImGui.TextColored(in WarnInk, "ARMING: THE TOWER IS MOVING TO " + CatchController.ReadyPreset + "; IT ARMS ONCE THE CARRIAGE IS AT REST.");
        if (core.State != CatchState.Standby || c.DummyOn)
            Readouts(c);
        Dummy(c);
        ImGui.Checkbox("TOWER ABORTS##KSAStarbaseCatchAborts", ref CatchMachine.Aborts);
        if (!CatchMachine.Aborts)
            ImGui.TextColored(in WarnInk, "TOWER ABORTS OFF: THE ARMS CLOSE ON WHATEVER COMES. ONLY ABORT PRESSED OR A LOST SHIP OPENS THEM.");
    }

    private static void ShipRow(TowerHandle t, CatchController c)
    {
        string ship = c.DummyOn ? "DUMMY TARGET" : c.Ship is { IsDisposed: false } v ? $"'{v.Id}'" : "NONE IN RANGE";
        ImGui.Text("SHIP: " + ship + (c.PickedByHand ? "" : " (NEAREST)"));
        bool canPick = c.Core.State is CatchState.Standby or CatchState.Armed;
        ImGui.BeginDisabled(!canPick);
        ImGui.SameLine();
        if (ImGui.Button("NEXT##KSAStarbaseCatchNext"))
        {
            CatchController.Candidates(t, _ships);
            if (_ships.Count > 0)
            {
                int at = c.Ship != null ? _ships.IndexOf(c.Ship) : -1;
                c.Pick(t, _ships[(at + 1) % _ships.Count]);
            }
        }
        ImGui.SameLine();
        if (ImGui.Button("AUTO##KSAStarbaseCatchAuto"))
            c.Pick(t, null);
        ImGui.EndDisabled();
    }

    private static void Buttons(TowerHandle t, CatchController c)
    {
        CatchMachine m = c.Core.Machine;
        double now = Universe.GetElapsedSeconds();
        ImGui.BeginDisabled(m.State != CatchState.Standby);
        if (ImGui.Button("ARM##KSAStarbaseCatchArm"))
            c.Press(t, new CatchCommands { Arm = true });
        ImGui.EndDisabled();
        ImGui.SameLine();
        ImGui.BeginDisabled(m.State == CatchState.Standby || m.NoOpen);
        if (ImGui.Button("DISARM##KSAStarbaseCatchDisarm"))
            c.Press(t, new CatchCommands { Disarm = true });
        ImGui.EndDisabled();
        ImGui.SameLine();
        ImGui.BeginDisabled(m.State == CatchState.Standby);
        if (ImGui.Button("ABORT##KSAStarbaseCatchAbort"))
            c.Press(t, new CatchCommands { Abort = true });
        ImGui.EndDisabled();
        ImGui.SameLine();
        ImGui.BeginDisabled(!(m.State is CatchState.Clamp or CatchState.Hold));
        if (ImGui.Button("RELEASE##KSAStarbaseCatchRelease"))
            c.Press(t, new CatchCommands { Release = true });
        ImGui.EndDisabled();
        ImGui.SameLine();
        ImGui.BeginDisabled(!m.NoOpen);
        bool armed = now < _forceArmedUntil;
        if (ImGui.Button((armed ? "CONFIRM FORCE RELEASE" : "FORCE RELEASE") + "##KSAStarbaseCatchForce"))
        {
            if (armed)
            {
                c.Press(t, new CatchCommands { ForceRelease = true });
                _forceArmedUntil = double.NegativeInfinity;
            }
            else
                _forceArmedUntil = now + 5.0;
        }
        ImGui.EndDisabled();

        float kn = (float)(c.ClampSetpointN / 1000.0);
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 12f);
        if (ImGui.SliderFloat("CLAMP##KSAStarbaseCatchClampN", ref kn, 0f, (float)(c.Spec.Clamp.MaxN / 1000.0), "%.0f kN per arm"))
            c.ClampSetpointN = Math.Clamp(kn * 1000.0, 0.0, c.Spec.Clamp.MaxN);
        ImGui.SameLine();
        ImGui.BeginDisabled(!(m.State == CatchState.Hold && !m.Clamped && m.Alarm.Length == 0));
        if (ImGui.Button("CLAMP##KSAStarbaseCatchClamp"))
            c.Press(t, new CatchCommands { Clamp = true });
        ImGui.EndDisabled();

        ImGui.Text("FF:");
        for (int i = 0; i < FeedNames.Length; i++)
        {
            ImGui.SameLine();
            string label = (int)c.Feed == i ? "[" + FeedNames[i] + "]" : FeedNames[i];
            if (ImGui.Button(label + "##KSAStarbaseCatchFeed" + i.ToString(Inv)))
                c.Feed = (FeedMode)i;
        }
    }

    private static void StateLines(TowerHandle t, CatchController c)
    {
        CatchCore core = c.Core;
        CatchMachine m = core.Machine;
        float4 ink = m.State == CatchState.Abort ? BadInk : m.NoOpen ? GoodInk : WarnInk;
        ImGui.TextColored(in ink, Fmt("CATCH {0}: {1}", m.State.ToString().ToUpperInvariant(), m.Reason));
        if (m.NoOpen)
            ImGui.TextColored(in GoodInk, t.State.Caught ? "NO-OPEN: CAUGHT. THE ARMS DO NOT OPEN, THE CARRIAGE DOES NOT MOVE." : "NO-OPEN.");
        if (m.Alarm.Length > 0)
            ImGui.TextColored(in BadInk, m.Alarm);
        if (core.SensorAlarm.Length > 0)
            ImGui.TextColored(in WarnInk, core.SensorAlarm);
        if (core.Refusal.Length > 0)
            ImGui.TextColored(in WarnInk, "ARM REFUSED: " + core.Refusal);
        if (c.WarpNote.Length > 0)
            ImGui.TextColored(in WarnInk, c.WarpNote);
        if (core.HoldingOpen && m.State == CatchState.Armed)
            ImGui.TextColored(in WarnInk, "HELD OPEN: A HULL OUTSIDE THE CAPTURE BOX IS COMING ALONGSIDE THE ARMS.");
        CatchReport report = m.ReportAt(Universe.GetElapsedSeconds());
        if (report == CatchReport.Held && !AfcBridge.HasContact)
            ImGui.TextColored(in WarnInk, "CONTACT: CUT THE ENGINES (AFC IS NOT THERE TO BE TOLD).");
        if (report == CatchReport.Cradled)
            ImGui.TextColored(in WarnInk, AfcBridge.HasCradled ? "CRADLED: A PAD TOUCHED, THE HULL IS THE NEW CENTRE (AFC TOLD)." : "CRADLED: A PAD TOUCHED, THE HULL IS THE NEW CENTRE (THIS AFC DOES NOT READ IT).");
        if (report == CatchReport.WaveOff && !AfcBridge.HasContact)
            ImGui.TextColored(in WarnInk, "WAVE OFF: THE CATCH WAS ABANDONED.");
        if (c.Detached && m.Drives)
            ImGui.TextColored(in WarnInk, "TAKEN OVER: RELEASE OR FORCE RELEASE TAKES THE TOWER BACK.");
        ImGui.Text("CONTACT");
        ImGui.SameLine();
        Lamp(m.Contact);
        ImGui.SameLine();
        ImGui.Text("SEATED");
        ImGui.SameLine();
        Lamp(m.Seated);
    }

    private static void Lamp(bool on)
    {
        if (on)
            ImGui.TextColored(in GoodInk, "ON");
        else
            ImGui.TextDisabled("OFF");
    }

    private static void Readouts(CatchController c)
    {
        CatchCore core = c.Core;
        ImGui.Text(Fmt("dz {0:0.00} m   e_z {1:+0.00;-0.00} m   e_y {2:+0.00;-0.00} m   pins {3:0.00} m", core.Dz, core.Ez, core.Ey, core.PinHeight));
        ImGui.Text(Fmt("      catch point off the target: e_z {0:+0.00;-0.00} m   e_y {1:+0.00;-0.00} m (ARMED's capture box)", core.CEz, core.CEy));
        ImGui.Text(Fmt("roll {0:0.0} deg (to the arms, limit {1:0.0})   pin tilt {2:0.0} deg   axis tilt {3:0.0} deg", core.RollDeg, core.RollLimitDeg, core.PinTiltDeg, core.AxisTiltDeg));
        ImGui.Text(Fmt("pair: swing {0:+0.00;-0.00} deg   spread {1:+0.00;-0.00} deg   rail faces {2:0.00} m apart{3}", core.SwingDeg, core.SpreadDeg, core.PairGapM,
            core.InReach ? "" : "   OUT OF THE PINS' REACH"));
        ImGui.Text(Fmt("time to floor {0:0.00} s   to seat {1:0.00} s ({2})", core.TimeToFloor, core.TimeToSeat, core.SeatSource.ToString().ToUpperInvariant()));
        string Due(int i) => core.Due[i] ? Fmt("due at {0:0.00} s, gap {1:0.00} m", core.DueTau[i], core.SchedGapM[i]) : Fmt("waits ({0:0.00} s travel)", core.TravelS[i]);
        ImGui.Text(Fmt("rail caps in {0:0.00} s   port {1}   stbd {2}{3}{4}{5}", core.StripTau, Due(0), Due(1),
            core.Touched ? (core.TouchArm == 0 ? "   PORT PAD TOUCHED" : "   STBD PAD TOUCHED") : "", core.FlapsAlongside ? "   FLAPS ALONGSIDE" : "",
            core.ReachHolding ? "   REACH HOLD" : ""));
        if (core.ReachHolding)
            ImGui.TextColored(in WarnInk, "REACH HOLD: AN ARM CANNOT REACH THE HULL, SO BOTH HOLD OFF HER.");
        string plan = double.IsFinite(c.PlanAge) ? Fmt("plan {0:0.00} s old{1}", c.PlanAge, core.PlanTrusted ? "" : ", NOT TRUSTED") : "no plan";
        ImGui.Text(Fmt("FF {0}, {1}{2}", core.Feed.ToString().ToUpperInvariant(), plan, c.PlanNote.Length > 0 ? " (" + c.PlanNote + ")" : ""));
        for (int i = 0; i < 2; i++)
        {
            ArmReadout a = core.Arms[i];
            string flags = a.Flags == ArmFlags.None ? "" : " " + a.Flags.ToString().ToUpperInvariant().Replace(", ", " ");
            ImGui.Text(Fmt("{0}: {1:0.00} deg {2:+0.00;-0.00} deg/s  {3:0} kN m ({4:0} %)  gap {5:0.000} m / {6:0.000}  {7}{8}",
                i == 0 ? "PORT" : "STBD", a.PhiDeg, a.OmegaDegS, a.TorqueNm / 1000.0, 100.0 * Math.Abs(a.TorqueShare), a.GapM, a.GapTargetM,
                a.Mode.ToString().ToUpperInvariant(), flags));
            if (a.Mode == ArmMode.Force)
                ImGui.Text(Fmt("      clamp {0:0.0} kN, measured {1:0.0} kN, interference {2:0.000} mm{3}", a.ClampN / 1000.0,
                    a.ClampMeasuredN / 1000.0, a.DeltaM * 1000.0, c.Forces.Status == CatchSensorStatus.On ? "" : " (EST)"));
            else if (a.Mode == ArmMode.Approach && core.State == CatchState.Clamp)
                ImGui.Text(Fmt("      onto her at {0:0.00} mm/s at the last (a touch within the command), her swing at the arm {1:0.0} mm/s",
                    core.TouchSpeedMps[i] * 1000.0, core.HullSwingMps[i] * 1000.0));
        }
        CatchForces f = c.Forces;
        string sensor = f.Status switch
        {
            CatchSensorStatus.On => "ON",
            CatchSensorStatus.NoPair => "NO PAIR",
            _ => "OFF",
        };
        ImGui.Text(Fmt("SENSOR {0}: rail {1:0} / {2:0} kN, pad {3:0} / {4:0} kN, other {5:0} kN", sensor, f.RailPort / 1000.0, f.RailStbd / 1000.0,
            f.PadPort / 1000.0, f.PadStbd / 1000.0, f.Other / 1000.0));
        if (f.Status == CatchSensorStatus.On)
            ImGui.Text(Fmt("      chunk {0:0.00} ms{1}, {2} sliver readings held over, {3} blended", f.ChunkDt * 1000.0,
                core.Forces.Held ? " (SLIVER: LAST WHOLE READING HELD)" : core.Forces.Blended ? " (SLIVERS: BLENDED BY CHUNK LENGTH)" : "",
                core.Gate.HeldCount, core.Gate.BlendedCount));
        if (core.GuardHits > 0)
            ImGui.TextColored(in WarnInk, Fmt("FLOOR GUARD took over {0} substeps.", core.GuardHits));
        Strips(c);
        Pads(c);
    }

    // The snug and the pads' spring: the gap the arms close by, the cradle, each pad's gap and push; the stall.
    private static void Pads(CatchController c)
    {
        CatchCore core = c.Core;
        CatchPads p = core.Pads;
        string snug = core.Snug ? Fmt("SNUG {0:0.0} s", core.Machine.Time - core.SnugAt) : "NOT SNUG";
        string Side(int i) => Fmt("gap {0:0.000} m, F {1:0.0} kN", p.Sides[i].GapM, p.Sides[i].Fn / 1000.0);
        ImGui.Text(Fmt("PADS: {0}, closing to {1:0.000} m   port {2}   stbd {3}   share {4:0.00}{5}", snug, core.CloseGapM, Side(0), Side(1), p.Share,
            p.Spec.Enabled ? "" : "   SPRING OFF"));
        if (core.StallContact)
            ImGui.TextColored(in WarnInk, "STALL: " + core.StallWhy + ": CONTACT, THE ENGINE IS TO BE CUT.");
    }

    // The sprung rail caps: each one's compression and push, the fade, and what the force patch applies.
    private static void Strips(CatchController c)
    {
        CatchStrips st = c.Core.Strips;
        if (!st.Spec.Enabled)
        {
            ImGui.TextDisabled(TowerPatches.StripsApplied ? "RAIL CAPS OFF (railCapStrokeM 0): CONTACT ON THE HARD STOP." : "RAIL CAPS OFF: THEIR FORCE PATCH IS NOT ON. CONTACT ON THE HARD STOP.");
            return;
        }
        double w = st.Latched ? st.WeightN : double.NaN;
        string Side(int i) => Fmt("x {0:0.000} m, F {1:0} kN{2}", st.Sides[i].X, st.Sides[i].Fn / 1000.0,
            st.Latched ? Fmt(" ({0:0.00} W)", st.Sides[i].Fn / w) : "");
        ImGui.Text(Fmt("RAIL CAPS: port {0}   stbd {1}   fade {2:0.00}{3}", Side(0), Side(1), st.Fade, st.Caught ? "   BOTH BEARING" : ""));
        StripForce? applied = StripForcePatch.Current;
        string push = "";
        if (applied != null && ReferenceEquals(applied.Owner, c))
        {
            double fx = applied.ForceBody.X, fy = applied.ForceBody.Y, fz = applied.ForceBody.Z;
            push = Fmt("   applying {0:0} kN", Math.Sqrt(fx * fx + fy * fy + fz * fz) / 1000.0);
        }
        string shown = c.RailCapPort >= 0 && c.RailCapStbd >= 0 ? "" : "   FORCE ONLY (NO RAIL CAP ACTUATORS)";
        ImGui.Text(Fmt("      k {0:0.00} MN/m  c {1:0.00} MN s/m  latched {2:0} t{3}{4}", st.K / 1e6, st.C / 1e6, st.MassKg / 1000.0, push, shown));
        ImGui.Checkbox(Fmt("SPRING TEST: +{0:0.0} W UP THROUGH THE CENTRE OF MASS##KSAStarbaseStripTest", StripForcePatch.TestShare), ref StripForcePatch.Test);
        if (StripForcePatch.Test)
            ImGui.TextColored(in WarnInk, "SPRING TEST ON: AFC SHOULD READ +0.1 g ON TOP OF WHAT IT FLIES. TURN IT OFF BEFORE A CATCH.");
    }

    private static void Dummy(CatchController c)
    {
        ImGui.BeginDisabled(c.Core.Machine.NoOpen);
        ImGui.Checkbox("DUMMY TARGET##KSAStarbaseCatchDummy", ref c.DummyOn);
        ImGui.EndDisabled();
        if (!c.DummyOn)
            return;
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 12f);
        ImGui.SliderFloat("dz##KSAStarbaseCatchDummyDz", ref c.DummyDz, -3.5f, 20f, "%.2f m");
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 12f);
        ImGui.SliderFloat("e_z##KSAStarbaseCatchDummyEz", ref c.DummyEz, -2.5f, 2.5f, "%.2f m");
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 12f);
        ImGui.SliderFloat("e_y##KSAStarbaseCatchDummyEy", ref c.DummyEy, -2.5f, 2.5f, "%.2f m");
    }

    private static string Fmt(string format, params object[] args) => string.Format(Inv, format, args);
}
