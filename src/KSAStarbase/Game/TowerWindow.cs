using System.Globalization;
using Brutal.GlfwApi;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>
/// The STARBASE TOWER window, drawn after the game's own UI in the pattern of KSAero's FinDebugWindow: one ImGui
/// window that sizes itself, a try/catch that logs a failure once, and nothing drawn in the editor or with no
/// declaration loaded.
///
/// It shows the declared tower nearest the controlled craft: its name, craft, distance and whether it is landed and
/// awake; the time warp hold, the slow-down near craft and the interlocks that hold an actuator now; the presets and
/// STOP; one row per actuator with its value now, a command slider in the units the declaration shows
/// (displayBase + value) and a moving or held marker; and SEAT TOWER, greyed out with the reason while it may not
/// run. The window only sets commands and queues a seat request; the tick, the limiter and the interlocks do the rest.
///
/// How it opens: by itself while a tower is within <see cref="AutoRangeM"/> of the controlled craft, unless the player
/// has closed it; and with <see cref="HotkeyText"/>, which toggles it. Opened by the key it shows with no tower near
/// too, naming the nearest tower however far, or saying where to launch one. Once closed it stays closed for the
/// session until the key opens it again. Like KSAero's window, nothing is remembered across sessions.
/// </summary>
internal static class TowerWindow
{
    internal const string Title = "STARBASE TOWER";

    /// <summary>The window opens by itself while a tower is this close to the controlled craft, m.</summary>
    internal const double AutoRangeM = 20_000.0;

    /// <summary>Where the player launches the site vehicle (mount and tower, KSAStarship vehicles/starbase), once per save (mod/KSAStarbaseLaunchSite.xml).</summary>
    internal const string LaunchLandmark = "Starbase OLM A";

    /// <summary>
    /// The toggle key. KSA binds no Alt chord by default and its bindings match modifiers exactly (Binding.Matches),
    /// so Alt+T never fires T's stabilisation toggle. AFC reads only F4 (through the stock planner action) and the
    /// keypad, KSAero no key at all. A player's own binding of Alt+T to a stock action wins (<see cref="StockOwnsHotkey"/>).
    /// </summary>
    internal const string HotkeyText = "ALT+T";

    private const ImGuiKey HotkeyKey = ImGuiKey.T;
    private const GlfwKey HotkeyGlfw = GlfwKey.T;

    // The stock bindings are looked at about once a second for an Alt+T of the player's own.
    private const int BindingLookFrames = 60;

    // While the patches are off the tick lists no tower, so the window looks for tower craft itself, this often.
    private const int HooksOffLookFrames = 60;

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static readonly float4 WarnInk = new(1f, 0.72f, 0.25f, 1f);
    private static readonly float4 BadInk = new(1f, 0.35f, 0.3f, 1f);
    private static readonly List<Vehicle> _hooksOffCraft = new();

    private static bool _open = true;
    private static bool _byKey;
    private static bool _failureLogged;
    private static int _bindingFrames = BindingLookFrames;
    private static bool _stockOwnsHotkey;
    private static int _hooksOffFrames = HooksOffLookFrames;
    private static bool _toggleRequested;

    /// <summary>The tower the window shows: its handle (bound or refused) while the tick runs, only its craft while the patches are off.</summary>
    private readonly record struct Shown(Vehicle Vehicle, TowerHandle? Tower, double DistanceM, bool SameBody, int Count);

    internal static void Draw(double dt)
    {
        try
        {
            DrawWindow();
        }
        catch (Exception ex)
        {
            if (!_failureLogged)
                Log.Warning($"The {Title} window failed (logged once): {ex}");
            _failureLogged = true;
        }
    }

    /// <summary>The KSAStarship menu's "Starbase tower" item (Vent.VentWindow): the same toggle as the key, taken at the next draw.</summary>
    internal static void RequestToggle() => _toggleRequested = true;

    internal static void Reset()
    {
        _open = true;
        _byKey = false;
        _toggleRequested = false;
        _bindingFrames = BindingLookFrames;
        _stockOwnsHotkey = false;
        _hooksOffFrames = HooksOffLookFrames;
        _hooksOffCraft.Clear();
    }

    private static void DrawWindow()
    {
        if (!TowerRegistry.Any || Program.Editor != null)
        {
            _toggleRequested = false;
            return;
        }
        Vehicle? controlled = Program.ControlledVehicle;
        if (controlled != null && controlled.IsDisposed)
            controlled = null;

        Shown? shown = Nearest(controlled);
        bool visible = Visible(shown);
        bool toggle = HotkeyPressed() | _toggleRequested;
        _toggleRequested = false;
        if (toggle)
        {
            _open = !visible;
            _byKey = !visible;
            visible = Visible(shown);
        }
        if (!visible)
            return;

        bool keepOpen = true;
        bool drawn = ImGui.Begin(Title, ref keepOpen, ImGuiWindowFlags.AlwaysAutoResize);
        try
        {
            if (drawn)
                Body(shown);
        }
        finally
        {
            ImGui.End();
        }
        if (!keepOpen)
        {
            _open = false;
            _byKey = false;
        }
    }

    // Left open, the window shows by itself while a tower is near; opened by the key it shows anyway. While the
    // patches are off it shows for a tower anywhere, so the HOOKS OFF line is seen.
    private static bool Visible(Shown? shown)
    {
        if (!_open)
            return false;
        if (_byKey)
            return true;
        if (shown is not { } s)
            return false;
        return !TowerPatches.CoreApplied || (s.SameBody && s.DistanceM <= AutoRangeM);
    }

    #region Which tower

    // The declared tower nearest the controlled craft: its own if it holds one, then the nearest on the same body,
    // then one on another body. A refused tower counts too, so the window can say why it does not move.
    private static Shown? Nearest(Vehicle? from)
    {
        if (!TowerPatches.CoreApplied)
            return NearestHooksOff(from);
        TowerHandle? best = null;
        double bestD = double.PositiveInfinity;
        bool bestSame = false;
        int count = 0;
        foreach (TowerHandle t in LaunchTowers.Loaded)
        {
            if (t.Vehicle.IsDisposed)
                continue;
            count++;
            (double d, bool same) = Distance(from, t.Vehicle);
            if (best == null || Better(d, same, bestD, bestSame))
            {
                best = t;
                bestD = d;
                bestSame = same;
            }
        }
        return best is { } b ? new Shown(b.Vehicle, b, bestD, bestSame, count) : null;
    }

    private static Shown? NearestHooksOff(Vehicle? from)
    {
        if (++_hooksOffFrames >= HooksOffLookFrames)
        {
            _hooksOffFrames = 0;
            _hooksOffCraft.Clear();
            if (Universe.CurrentSystem is { } system)
                foreach (Astronomical body in system.All.AsSpan())
                    if (body is Vehicle v && !v.IsDisposed && TowerRegistry.HoldsTower(v.Parts))
                        _hooksOffCraft.Add(v);
            if (_hooksOffCraft.Count > 0)
                Log.WarnOnce("hooks-off", "TOWER HOOKS OFF: POSES NOT RESTORED. A declared launch tower is loaded, but the patches did not load (the log says why above), so it stands in its rest pose and cannot be moved.");
        }
        Vehicle? best = null;
        double bestD = double.PositiveInfinity;
        bool bestSame = false;
        int count = 0;
        foreach (Vehicle v in _hooksOffCraft)
        {
            if (v.IsDisposed)
                continue;
            count++;
            (double d, bool same) = Distance(from, v);
            if (best == null || Better(d, same, bestD, bestSame))
            {
                best = v;
                bestD = d;
                bestSame = same;
            }
        }
        return best != null ? new Shown(best, null, bestD, bestSame, count) : null;
    }

    private static bool Better(double d, bool same, double bestD, bool bestSame)
        => same != bestSame ? same : d < bestD;

    // Metres from the controlled craft while both have the same parent body; the craft itself is 0.
    private static (double DistanceM, bool SameBody) Distance(Vehicle? from, Vehicle tower)
    {
        if (from == null)
            return (double.NaN, false);
        if (ReferenceEquals(from, tower))
            return (0.0, true);
        if (!ReferenceEquals(from.Parent, tower.Parent))
            return (double.PositiveInfinity, false);
        double d = (tower.GetPositionCce() - from.GetPositionCce()).Length();
        return double.IsFinite(d) ? (d, true) : (double.PositiveInfinity, false);
    }

    #endregion

    #region Drawing

    private static void Body(Shown? shown)
    {
        if (shown is not { } s)
        {
            ImGui.Text($"NO TOWER LOADED. LAUNCH THE SITE VEHICLE (MOUNT AND TOWER) AT \"{LaunchLandmark.ToUpperInvariant()}\", THEN SEAT TOWER.");
            Footer();
            return;
        }

        Header(s);
        if (!TowerPatches.CoreApplied)
        {
            ImGui.TextColored(in BadInk, "TOWER HOOKS OFF: POSES NOT RESTORED.");
            ImGui.TextDisabled("The patches did not load (the game log says why), so the tower stands in its rest pose.");
        }
        else if (s.Tower is { } t && !t.State.Bound)
        {
            ImGui.TextColored(in BadInk, "NOT MOVED: " + t.State.Refused);
        }
        else if (s.Tower is { } u && u.Usable)
        {
            StatusLines(u);
            ImGui.Separator();
            Presets(u);
            ImGui.Separator();
            Actuators(u);
            ImGui.Separator();
            SeatRow(u);
            CatchWindow.Section(u);
        }
        Footer();
    }

    private static void Header(Shown s)
    {
        string where = s.DistanceM == 0.0 ? "THIS CRAFT"
            : !s.SameBody ? (s.Vehicle.Parent is { } parent ? "AT " + parent.Id.ToUpperInvariant() : "DISTANCE UNKNOWN")
            : s.DistanceM < 1000.0 ? Fmt("{0:0} m", s.DistanceM)
            : Fmt("{0:0.0} km", s.DistanceM / 1000.0);
        string name = s.Tower is { } t ? t.Spec.Name : "TOWER";
        Situation situation = s.Vehicle.Situation;
        string ground = SiteOceanContact.OnGround((byte)situation) ? "LANDED" : "NOT LANDED";
        string sleep = situation.IsOnRails() ? "ASLEEP" : "AWAKE";
        ImGui.Text(Fmt("{0} on '{1}', {2}. {3}, {4}.", name, s.Vehicle.Id, where, ground, sleep));
        if (s.Count > 1)
            ImGui.TextDisabled(Fmt("{0} tower craft loaded; this is the nearest.", s.Count));
    }

    private static void StatusLines(TowerHandle t)
    {
        TowerState s = t.State;
        TowerSpec spec = t.Spec;

        string motion = s.Motion.Moving ? "MOVING" : s.Busy ? (s.Held ? "HELD" : "WAITING") : "SETTLED";
        string owner = s.Owner switch
        {
            TowerOwner.Tracker => "TRACKER",
            TowerOwner.Preset => "PRESET",
            _ => "MANUAL",
        };
        ImGui.Text(Fmt("{0}. OWNER {1}.", motion, owner));

        if (TowerActuators.HeldByWarp)
        {
            string why = Universe.GetSimulationSpeed() == 0.0 ? "HELD: PAUSED" : "HELD: TIME WARP";
            ImGui.TextColored(in WarnInk, s.Busy ? why + ". THE MOVES GO ON AT 1X." : why + ".");
        }
        else if (s.NearContact)
        {
            ImGui.TextColored(in WarnInk, "SLOW: A CRAFT IS NEAR THE TOWER.");
        }

        // The interlocks that hold an actuator now, in the units the sliders show.
        foreach (InterlockSpec rule in spec.Interlocks)
        {
            ActuatorSpec guard = spec.Actuators[rule.Guard];
            ActuatorSpec blocked = spec.Actuators[rule.Blocks];
            string band = Fmt("{0}-{1} {2}", Num(blocked.Display(rule.From)), Num(blocked.Display(rule.To)), Unit(blocked));
            if (!rule.GuardClear(s.Motion.Current[rule.Guard]))
                ImGui.TextColored(in WarnInk, Fmt("{0} OUT: {1} KEPT OUT OF {2}.", guard.Label, blocked.Label, band));
            else if (rule.InBand(s.Motion.Current[rule.Blocks]))
                ImGui.TextColored(in WarnInk, Fmt("{0} IN {1}: {2} KEPT AT OR {3} {4} {5}.", blocked.Label, band, guard.Label,
                    rule.ClearBelow ? "BELOW" : "ABOVE", Num(guard.Display(rule.ClearAt)), Unit(guard)));
        }

        // While a stack stands at the pad, a guard that is not clear (the QD arm out) must be cleared before ignition.
        foreach (InterlockSpec rule in spec.Interlocks)
        {
            if (rule.GuardClear(s.Motion.Current[rule.Guard]))
                continue;
            if (TowerSeat.CraftAtPad(t) is not null)
                ImGui.TextColored(in BadInk, spec.Actuators[rule.Guard].Label + " OUT: RETRACT BEFORE IGNITION.");
            break;
        }

        if (TowerSeat.OtherTowerAtPad(t) is TowerHandle other)
            ImGui.TextColored(in WarnInk, Fmt("ANOTHER TOWER AT THIS PAD: '{0}'.", other.Vehicle.Id));
    }

    private static void Presets(TowerHandle t)
    {
        TowerSpec spec = t.Spec;
        PresetSpec? commanded = LaunchTowers.CommandedPreset(t);
        // While a ship is caught the presets and sliders are greyed; the tower's CAUGHT hold would keep the arms anyway.
        bool caught = t.State.Caught;
        ImGui.BeginDisabled(caught);
        for (int i = 0; i < spec.Presets.Length; i++)
        {
            PresetSpec preset = spec.Presets[i];
            if (i > 0)
                ImGui.SameLine();
            string label = ReferenceEquals(preset, commanded) ? "[" + preset.Name + "]" : preset.Name;
            if (ImGui.Button(label + "##KSAStarbasePreset" + i.ToString(Inv)))
                LaunchTowers.ApplyPreset(t, preset.Name);
        }
        ImGui.EndDisabled();
        if (spec.Presets.Length > 0)
            ImGui.SameLine();
        if (ImGui.Button("STOP##KSAStarbaseStop"))
            LaunchTowers.Stop(t);
    }

    // One row per actuator: label, value now, the command slider (its text is the command) and a marker.
    private static void Actuators(TowerHandle t)
    {
        TowerSpec spec = t.Spec;
        if (!ImGui.BeginTable("##KSAStarbaseActuators", 4, ImGuiTableFlags.SizingFixedFit, (float2?)null))
            return;
        try
        {
            ImGui.TableSetupColumn("##label");
            ImGui.TableSetupColumn("NOW");
            ImGui.TableSetupColumn("COMMAND");
            ImGui.TableSetupColumn("##marker");
            ImGui.TableHeadersRow();
            for (int i = 0; i < spec.Actuators.Length; i++)
                ActuatorRow(t, i);
        }
        finally
        {
            ImGui.EndTable();
        }
    }

    private static void ActuatorRow(TowerHandle t, int index)
    {
        TowerState s = t.State;
        TowerMotion m = s.Motion;
        ActuatorSpec a = t.Spec.Actuators[index];
        string unit = Unit(a);

        ImGui.TableNextRow();
        ImGui.TableNextColumn();
        ImGui.Text(a.Label);

        ImGui.TableNextColumn();
        ImGui.Text(Fmt("{0:0.0} {1}", a.Display(m.Current[index]), unit));

        // A rail cap has no slider: the catch poses it under the pins and it springs back by itself, and a manual move
        // would take the tower from the catch (the CATCH section reads it out under RAIL CAPS).
        if (CatchRegistry.IsRailCap(t.Spec.PartId, a.Name))
        {
            ImGui.TableNextColumn();
            ImGui.TextDisabled(Fmt("{0:0.00} m: THE CATCH POSES IT", a.Display(m.Current[index])));
            ImGui.TableNextColumn();
            ImGui.TextDisabled(t.State.Subparts.Length > index && t.State.Subparts[index] == null ? "NOT IN THE PREFAB" : "SPRUNG");
            return;
        }

        ImGui.TableNextColumn();
        float shown = (float)a.Display(m.Command[index]);
        float lo = (float)a.Display(a.Min), hi = (float)a.Display(a.Max);
        ImGui.PushID(index);
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 14f);
        ImGui.BeginDisabled(s.Caught);
        if (ImGui.SliderFloat("##command", ref shown, lo, hi, "%.1f " + unit.Replace("%", "%%")))
            LaunchTowers.Command(t, index, shown - a.DisplayBase, TowerOwner.Manual);
        ImGui.EndDisabled();
        ImGui.PopID();

        ImGui.TableNextColumn();
        int waiting = m.WaitingFor[index];
        bool off = m.Current[index] != m.Command[index];
        if (waiting >= 0 && waiting < t.Spec.Actuators.Length)
            ImGui.TextColored(in WarnInk, "WAITS FOR " + t.Spec.Actuators[waiting].Label);
        else if (off && s.Held)
            ImGui.TextColored(in WarnInk, "HELD");
        else if (m.Velocity[index] != 0.0 || off)
            ImGui.Text(s.NearContact ? "MOVING, SLOW" : "MOVING");
        else
            ImGui.TextDisabled("SET");
    }

    private static void SeatRow(TowerHandle t)
    {
        SeatCheck check = TowerSeat.Check(t);
        bool seated = check.Can && check.OffsetM <= TowerSeat.SeatedM;
        ImGui.BeginDisabled(!check.Can || seated);
        if (ImGui.Button("SEAT TOWER##KSAStarbaseSeat") && check.Can && !seated)
            TowerSeat.Request(t);
        ImGui.EndDisabled();
        ImGui.SameLine();
        if (seated)
            ImGui.TextDisabled("SEATED ON " + check.Pad.ToUpperInvariant() + ".");
        else if (check.Can)
            ImGui.TextDisabled(Fmt("Puts its booster axis on {0}, {1:0.0} m away.", check.Pad.ToUpperInvariant(), check.OffsetM));
        else
            ImGui.TextDisabled(check.Why + ".");
    }

    private static void Footer()
    {
        if (TowerPatches.CoreApplied && !TowerPatches.AeroApplied)
            ImGui.TextColored(in WarnInk, "AERO PATCH OFF: A WAKING TOWER BUILDS ITS FULL AERO MESH.");
        ImGui.TextDisabled(_stockOwnsHotkey
            ? HotkeyText + " is bound to a stock action, so it does not toggle this window."
            : HotkeyText + " shows or hides this window.");
    }

    #endregion

    #region Hotkey

    // Alt+T with no other modifier, while no text field has the keyboard. The press reaches ImGui through its GLFW
    // backend whatever the game does with it.
    private static bool HotkeyPressed()
    {
        if (++_bindingFrames >= BindingLookFrames)
        {
            _bindingFrames = 0;
            _stockOwnsHotkey = StockOwnsHotkey();
        }
        if (_stockOwnsHotkey)
            return false;
        ImGuiIOPtr io = ImGui.GetIO();
        if (io.WantTextInput || !io.KeyAlt || io.KeyCtrl || io.KeyShift || io.KeySuper)
            return false;
        return ImGui.IsKeyPressed(HotkeyKey, repeat: false);
    }

    /// <summary>Whether the player has bound Alt+T to a stock action, which then keeps it: the window opens by itself only.</summary>
    private static bool StockOwnsHotkey()
    {
        if (GameSettings.Current?.KeyBindings is not { } bindings)
            return false;
        foreach (BindingValue value in bindings.Values)
        {
            if (value.Kind != BindingValueKind.Key || value.Key.Key != HotkeyGlfw)
                continue;
            if ((value.Modifiers & ~(GlfwModifier.CapsLock | GlfwModifier.NumLock)) == GlfwModifier.Alt)
            {
                Log.InfoOnce("hotkey-taken", $"{HotkeyText} is bound to a stock action, so it does not toggle the {Title} window; the window still opens by itself near a tower.");
                return true;
            }
        }
        return false;
    }

    #endregion

    private static string Unit(ActuatorSpec a) => a.Unit.Length > 0 ? a.Unit : a.Kind == ActuatorKind.Hinge ? "deg" : "m";

    private static string Num(double value) => value.ToString("0.#", Inv);

    private static string Fmt(string format, params object[] args) => string.Format(Inv, format, args);
}
