using System.Globalization;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;
using SysVector3 = System.Numerics.Vector3;

namespace KSAStarbase.Fuel;

/// <summary>
/// The "Starship fuel" window and its "Fuel" entry in Mods > KSAStarship (<see cref="StarshipMenu"/>): the controlled
/// craft's tanks with what they hold, a transfer between any two of them, a dump of any tank down to the reserve set
/// for it, and the CG: where the centre of mass is now, where it would be with the ticked tanks dumped down to their
/// reserves, and how far each is from trimming at the belly-flop centre of pressure (<see cref="FuelTrim"/>).
///
/// The CG is the vehicle builder's: the inert parts' mass properties (PartTree.ComputeInertMassPropertiesAsmb) plus
/// the propellant's (PartTree.ComputePropellantMassPropertiesAsmb, on the mole masses as they are, or as they would
/// be), as VehicleEditor.DrawCenterOfMassMarkers sums them for its markers; and, like those markers, the two centres
/// of mass can be drawn on the craft (blue now, as the builder's wet marker; orange after the dump).
///
/// The window only reads the craft and asks <see cref="FuelFlows"/> to start or stop a flow; the moles change in its
/// step. Begin's End always runs, a failure is logged once, and nothing draws in the editor. No text goes to ImGui
/// with a raw '%'.
/// </summary>
internal static class FuelWindow
{
    internal const string Title = "Starship fuel###KsaStarshipFuel";

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static readonly float4 WarnInk = new(1f, 0.72f, 0.25f, 1f);
    private static readonly float4 GoodInk = new(0.45f, 0.85f, 0.45f, 1f);
    private static readonly byte4 NowMarker = new(30, 110, 235, 220);
    private static readonly byte4 AfterMarker = new(245, 150, 30, 220);

    private static bool _open;
    private static bool _menuFailureLogged;
    private static bool _windowFailureLogged;
    private static bool _showMarkers = true;
    private static Vehicle? _vehicle;
    private static readonly HashSet<Tank> Picked = new(ReferenceEqualityComparer.Instance);
    private static Tank? _from, _to;
    private static float _amountT = 10f, _rateTS = 1f;
    private static FuelEntryTrim.Plan? _plan;
    private static string _planWhy = "";

    // The last CG sums, for the markers drawn after the window.
    private static bool _haveCg, _haveAfter;
    private static SysVector3 _comNow, _comAfter;

    /// <summary>Harmony postfix on Program.DrawProgramMenusHook(), inside the menu bar.</summary>
    internal static void MenuPostfix()
    {
        try
        {
            StarshipMenu.Draw(static () =>
                ImGui.MenuItem("Fuel", FuelFlows.AnyRunning ? "flowing" : "", ref _open, FuelFeature.Loaded));
        }
        catch (Exception ex)
        {
            if (!_menuFailureLogged)
                Log.Warning($"Fuel: the KSAStarship menu entry failed (logged once): {ex}");
            _menuFailureLogged = true;
        }
    }

    internal static void Reset()
    {
        _open = false;
        _menuFailureLogged = false;
        _windowFailureLogged = false;
        _showMarkers = true;
        _vehicle = null;
        Picked.Clear();
        _from = _to = null;
        _amountT = 10f;
        _rateTS = 1f;
        _plan = null;
        _planWhy = "";
        _haveCg = _haveAfter = false;
    }

    internal static void Draw()
    {
        try
        {
            if (!_open || Program.Editor != null)
                return;
            _haveCg = _haveAfter = false;
            ImGui.SetNextWindowSize(new float2(620f, 0f), ImGuiCond.FirstUseEver);
            bool keep = true;
            bool drawn = ImGui.Begin(Title, ref keep, ImGuiWindowFlags.None);
            try
            {
                if (drawn)
                    Body();
            }
            finally
            {
                ImGui.End();
            }
            if (!keep)
                _open = false;
            if (_open && _showMarkers)
                DrawMarkers();
        }
        catch (Exception ex)
        {
            if (!_windowFailureLogged)
                Log.Warning($"Fuel: the fuel window failed (logged once): {ex}");
            _windowFailureLogged = true;
        }
    }

    private static void Body()
    {
        Vehicle? vehicle = Program.ControlledVehicle;
        if (vehicle == null || vehicle.IsDisposed)
        {
            Hint("No controlled craft.");
            return;
        }
        if (!ReferenceEquals(vehicle, _vehicle))
        {
            _vehicle = vehicle;
            Picked.Clear();
            _from = _to = null;
            _plan = null;
            _planWhy = "";
        }
        PartTree parts = vehicle.Parts;
        Span<Tank> span = parts.Modules.Get<Tank>();
        Tank[] tanks = span.ToArray();
        ReadOnlySpan<MoleState> states = parts.Moles.States;
        if (tanks.Length == 0)
        {
            Hint(vehicle.Id + " has no tanks.");
            return;
        }

        TankTable(tanks, states);
        ImGui.Separator();
        TransferSection(tanks, states);
        ImGui.Separator();
        DumpSection();
        if (ImGui.CollapsingHeader("CG##KsaFuelCgH", ImGuiTreeNodeFlags.DefaultOpen))
            CgSection(vehicle, parts, tanks, states);
    }

    #region Tanks

    private static void TankTable(Tank[] tanks, ReadOnlySpan<MoleState> states)
    {
        Hint("Tick a tank to see the CG with it dumped down to its reserve. Dump empties it to the reserve at the dump rate.");
        if (!ImGui.BeginTable("##KsaFuelTanks", 7, ImGuiTableFlags.RowBg | ImGuiTableFlags.SizingFixedFit | ImGuiTableFlags.BordersInnerV, (float2?)null))
            return;
        try
        {
            ImGui.TableSetupColumn("CG", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableSetupColumn("Tank", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableSetupColumn("Holds", ImGuiTableColumnFlags.WidthStretch, 1f, 0);
            ImGui.TableSetupColumn("Total, t", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableSetupColumn("Fill", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableSetupColumn("Reserve, t", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableSetupColumn("Dump", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableHeadersRow();
            for (int i = 0; i < tanks.Length; i++)
            {
                Tank tank = tanks[i];
                ImGui.TableNextRow();
                ImGui.TableNextColumn();
                bool picked = Picked.Contains(tank);
                if (ImGui.Checkbox("##KsaFuelPick" + i, ref picked))
                {
                    if (picked)
                        Picked.Add(tank);
                    else
                        Picked.Remove(tank);
                }
                ImGui.TableNextColumn();
                ImGui.Text(Escape(Label(tanks, i)));
                ImGui.TableNextColumn();
                ImGui.Text(Escape(Contents(tank, states)));
                ImGui.TableNextColumn();
                ImGui.Text(Fmt("{0:0.0}", tank.ComputeSubstanceMass(states) / 1000.0));
                ImGui.TableNextColumn();
                ImGui.Text(Escape(Fmt("{0:0} %", 100.0 * tank.FilledFraction(states))));
                ImGui.TableNextColumn();
                float reserveT = (float)(FuelFlows.ReserveOf(tank) / 1000.0);
                ImGui.SetNextItemWidth(ImGui.GetFontSize() * 5f);
                if (ImGui.DragFloat("##KsaFuelReserve" + i, ref reserveT, 0.1f, 0f, 10000f, "%.1f"))
                    FuelFlows.SetReserve(tank, Math.Max(0.0, reserveT) * 1000.0);
                ImGui.TableNextColumn();
                if (FuelFlows.IsDumping(tank))
                {
                    if (ImGui.SmallButton("Stop##KsaFuelDump" + i))
                        FuelFlows.StopDump(tank, "Stopped.");
                }
                else
                {
                    if (ImGui.SmallButton("Dump##KsaFuelDump" + i))
                        FuelFlows.StartDump(tank);
                    if (FuelFlows.DumpEnded.TryGetValue(tank, out string? why))
                    {
                        ImGui.SameLine();
                        ImGui.TextDisabled(Escape(why));
                    }
                }
            }
        }
        finally
        {
            ImGui.EndTable();
        }
    }

    private static string Label(Tank[] tanks, int i)
    {
        Tank tank = tanks[i];
        string part = tank.FullPart.DisplayName;
        string key = string.IsNullOrEmpty(tank.TemplateId) ? "" : " " + tank.TemplateId;
        return Fmt("{0}. {1}{2}", i + 1, part, key);
    }

    private static string Contents(Tank tank, ReadOnlySpan<MoleState> states)
    {
        if (tank.Moles.Count == 0)
            return "empty, no mix";
        var parts = new List<string>(tank.Moles.Count);
        foreach (Mole mole in tank.Moles)
            parts.Add(Fmt("{0} {1:0.0} t", mole.SubstancePhase.Name, states[mole.StatesIdx].Mass / 1000.0));
        return string.Join(", ", parts);
    }

    #endregion

    #region Transfer and dump

    private static void TransferSection(Tank[] tanks, ReadOnlySpan<MoleState> states)
    {
        ImGui.Text("Transfer");
        if (_from != null && Array.IndexOf(tanks, _from) < 0)
            _from = null;
        if (_to != null && Array.IndexOf(tanks, _to) < 0)
            _to = null;
        TankCombo("From##KsaFuelFrom", tanks, ref _from);
        ImGui.SameLine();
        TankCombo("To##KsaFuelTo", tanks, ref _to);

        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 6f);
        ImGui.DragFloat("Amount, t##KsaFuelAmount", ref _amountT, 0.1f, 0f, 10000f, "%.1f");
        ImGui.SameLine();
        if (ImGui.SmallButton("All##KsaFuelAll") && _from != null)
            _amountT = (float)(_from.ComputeSubstanceMass(states) / 1000.0);
        ImGui.SameLine();
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 6f);
        ImGui.DragFloat("Rate, t/s##KsaFuelRate", ref _rateTS, 0.05f, 0.01f, 1000f, "%.2f");
        _amountT = Math.Max(0f, _amountT);
        _rateTS = Math.Clamp(_rateTS, 0.01f, 1000f);

        FuelFlows.Transfer? running = FuelFlows.Running;
        if (running != null)
        {
            Colored(GoodInk, Fmt("Moving {0}: {1:0.0} of {2:0.0} t.", TransferName(tanks, running.From, running.To), running.MovedKg / 1000.0, running.AmountKg / 1000.0));
            if (ImGui.Button("Stop transfer##KsaFuelStopT", (float2?)null))
                FuelFlows.StopTransfer("Stopped.");
            return;
        }
        string? why = _from == null || _to == null ? "Pick a source and a destination." : FuelFlows.CannotTransfer(_from, _to);
        if (why != null)
            Hint(why);
        else
        {
            Hint(Fmt("Moves {0} in the source's mix ratio; stops early if one of them runs out or the destination fills.", MixText(_from!)));
            if (ImGui.Button("Start transfer##KsaFuelStartT", (float2?)null) && _amountT > 0f)
                FuelFlows.StartTransfer(_from!, _to!, _amountT * 1000.0, _rateTS * 1000.0);
        }
        if (FuelFlows.TransferEnded is { } ended)
            Hint("Last transfer: " + ended);
    }

    private static void TankCombo(string label, Tank[] tanks, ref Tank? pick)
    {
        int at = pick == null ? -1 : Array.IndexOf(tanks, pick);
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 14f);
        if (!ImGui.BeginCombo(label, at >= 0 ? Label(tanks, at) : "(pick)"))
            return;
        try
        {
            for (int i = 0; i < tanks.Length; i++)
            {
                if (ImGui.Selectable(Label(tanks, i) + "##" + label + i, i == at, ImGuiSelectableFlags.None, (float2?)null))
                    pick = tanks[i];
            }
        }
        finally
        {
            ImGui.EndCombo();
        }
    }

    private static string TransferName(Tank[] tanks, Tank from, Tank to)
    {
        int a = Array.IndexOf(tanks, from), b = Array.IndexOf(tanks, to);
        return Fmt("{0} to {1}", a >= 0 ? Label(tanks, a) : "?", b >= 0 ? Label(tanks, b) : "?");
    }

    private static string MixText(Tank tank)
    {
        double sum = 0.0;
        foreach (Mole mole in tank.Moles)
        {
            if (!mole.IsSolid && mole.MassFraction > 0f)
                sum += mole.MassFraction;
        }
        var parts = new List<string>();
        foreach (Mole mole in tank.Moles)
        {
            if (!mole.IsSolid && mole.MassFraction > 0f && sum > 0.0)
                parts.Add(Fmt("{0} {1:0.0} %", mole.SubstancePhase.Name, 100.0 * mole.MassFraction / sum));
        }
        return string.Join(" + ", parts);
    }

    private static void DumpSection()
    {
        float rate = (float)(FuelFlows.DumpRateKgS / 1000.0);
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 6f);
        if (ImGui.DragFloat("Dump rate, t/s (each tank)##KsaFuelDumpRate", ref rate, 0.05f, 0.01f, 1000f, "%.2f"))
            FuelFlows.DumpRateKgS = Math.Clamp(rate, 0.01f, 1000f) * 1000.0;
        if (FuelFlows.DumpCount > 0)
        {
            ImGui.SameLine();
            Colored(GoodInk, Fmt("Dumping {0} tank(s).", FuelFlows.DumpCount));
        }
        if (FuelFlows.AnyRunning)
        {
            ImGui.SameLine();
            if (ImGui.Button("Stop all##KsaFuelStopAll", (float2?)null))
                FuelFlows.StopAll();
        }
        Hint("A dump takes from every substance in the tank in proportion to what it holds, and stops at the tank's reserve. Flows run in simulation time (paused with the game, faster in warp) and stop if control moves to another craft.");
    }

    #endregion

    #region CG

    private static void CgSection(Vehicle vehicle, PartTree parts, Tank[] tanks, ReadOnlySpan<MoleState> states)
    {
        // The vehicle builder's sums: the inert parts plus the propellant at its masses.
        OffsetMassProperties inert = parts.ComputeInertMassPropertiesAsmb();
        OffsetMassProperties now = inert + PartTree.ComputePropellantMassPropertiesAsmb(parts.SubstanceStores, states);
        _comNow = new SysVector3(now.Offset.X, now.Offset.Y, now.Offset.Z);
        _haveCg = true;

        OffsetMassProperties after = now;
        int picked = 0;
        foreach (Tank tank in tanks)
        {
            if (Picked.Contains(tank))
                picked++;
        }
        if (picked > 0)
        {
            MoleState[] dumped = states.ToArray();
            foreach (Tank tank in tanks)
            {
                if (!Picked.Contains(tank))
                    continue;
                var held = new double[tank.Moles.Count];
                for (int i = 0; i < held.Length; i++)
                    held[i] = tank.Moles[i].IsSolid ? 0.0 : states[tank.Moles[i].StatesIdx].Mass;
                double[] left = FuelMath.AfterDump(held, FuelFlows.ReserveOf(tank));
                for (int i = 0; i < held.Length; i++)
                {
                    if (!tank.Moles[i].IsSolid)
                        dumped[tank.Moles[i].StatesIdx].Mass = (float)left[i];
                }
            }
            after = inert + PartTree.ComputePropellantMassPropertiesAsmb(parts.SubstanceStores, dumped);
            _comAfter = new SysVector3(after.Offset.X, after.Offset.Y, after.Offset.Z);
            _haveAfter = true;
        }

        FuelTrim.Refresh(vehicle, _comNow);
        double nose = FuelTrim.NoseX;
        ImGui.Text(Escape(ComLine("Now", now, nose)));
        if (picked > 0)
        {
            ImGui.Text(Escape(ComLine(Fmt("After the dump of {0} tank(s)", picked), after, nose)));
            double shift = after.Offset.X - now.Offset.X;
            Hint(Fmt("The CoM moves {0:0.00} m towards the {1}, and the craft sheds {2:0.0} t.",
                Math.Abs(shift), shift >= 0.0 ? "nose" : "tail", (now.Props.Mass - after.Props.Mass) / 1000.0));
        }
        else
        {
            Hint("Tick tanks above for the CG after dumping them down to their reserves.");
        }
        Hint(Fmt("Inert {0:0.0} t; the CoM in the craft frame is X {1:0.00} m (+X to the nose).", inert.Props.Mass / 1000.0, now.Offset.X));
        ImGui.Checkbox("Show the CoM on the craft (blue now, orange after the dump)##KsaFuelMarkers", ref _showMarkers);

        EntrySection(parts, tanks, states, now);

        ImGui.Spacing();
        ImGui.Text("Belly-flop trim (belly +Z into the air, flaps at rest)");
        for (int i = 0; i < FuelTrim.MachRows.Length; i++)
        {
            ImGui.SameLine();
            string label = Fmt("Mach {0:0.#}", FuelTrim.MachRows[i]);
            if (ImGui.SmallButton((i == FuelTrim.MachRow ? "[" + label + "]" : label) + "##KsaFuelMach" + i))
                FuelTrim.MachRow = i;
        }
        if (FuelTrim.Note.Length > 0)
        {
            Hint(FuelTrim.Note);
            return;
        }
        if (!ImGui.BeginTable("##KsaFuelTrim", picked > 0 ? 4 : 3, ImGuiTableFlags.RowBg | ImGuiTableFlags.SizingFixedFit, (float2?)null))
            return;
        try
        {
            ImGui.TableSetupColumn("AoA", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableSetupColumn("CP from nose", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableSetupColumn("Now: to trim, move the CoM", ImGuiTableColumnFlags.None, 0f, 0);
            if (picked > 0)
                ImGui.TableSetupColumn("After the dump", ImGuiTableColumnFlags.None, 0f, 0);
            ImGui.TableHeadersRow();
            ReadOnlySpan<double> cp = FuelTrim.CpX;
            for (int i = 0; i < cp.Length; i++)
            {
                ImGui.TableNextRow();
                ImGui.TableNextColumn();
                ImGui.Text(Fmt("{0:0}", FuelTrim.AnglesDeg[i]));
                ImGui.TableNextColumn();
                ImGui.Text(double.IsFinite(cp[i]) ? Fmt("{0:0.00} m", nose - cp[i]) : "-");
                ImGui.TableNextColumn();
                ImGui.Text(TrimText(cp[i], now.Offset.X));
                if (picked > 0)
                {
                    ImGui.TableNextColumn();
                    ImGui.Text(TrimText(cp[i], after.Offset.X));
                }
            }
        }
        finally
        {
            ImGui.EndTable();
        }
        Hint("AoA from nose-first. The sums of AFC's BELLY-FLOP BALANCE window in the vehicle builder, on this craft's aero mesh, in sea-level air.");
    }

    // SET TRIM FOR ENTRY (FuelEntryTrim): the CoM where the bare body trims at the entry angle, and the one transfer that puts it there.
    private static void EntrySection(PartTree parts, Tank[] tanks, ReadOnlySpan<MoleState> states, OffsetMassProperties now)
    {
        ImGui.Spacing();
        ImGui.Text("Entry trim");
        ImGui.SameLine();
        float aoa = (float)FuelTrim.EntryAoaDeg;
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 5f);
        if (ImGui.DragFloat("Entry AoA, deg##KsaFuelEntryAoa", ref aoa, 0.25f, 20f, 85f, "%.1f"))
        {
            FuelTrim.EntryAoaDeg = Math.Clamp(aoa, 20f, 85f);
            _plan = null;
            _planWhy = "";
        }
        double cp = FuelTrim.EntryCpX;
        double nose = FuelTrim.NoseX;
        if (!double.IsFinite(cp) || !double.IsFinite(nose))
        {
            Hint(FuelTrim.Note.Length > 0 ? FuelTrim.Note : "No entry centre of pressure yet.");
            return;
        }
        ImGui.Text(Escape(Fmt("The bare body trims at {0:0.#} deg (Mach {1:0}, flaps at rest) with the CoM {2:0.00} m from the nose. Now: {3}.",
            FuelTrim.EntryAoaDeg, FuelTrim.EntryMach, nose - cp, TrimText(cp, now.Offset.X))));
        Hint("With the CoM there the flaps start the entry at rest, with all their reach both ways: folding the forward pair pitches the nose down, the aft pair up. AFC's ENTRY AoA is not read here, so set the same angle. The RCS burns propellant through the entry, which moves the CoM again.");

        if (ImGui.Button("Set trim for entry##KsaFuelEntryPlan", (float2?)null))
            _plan = FuelEntryTrim.Solve(parts, tanks, states, cp, out _planWhy);

        if (_plan is { } stale && (Array.IndexOf(tanks, stale.From) < 0 || Array.IndexOf(tanks, stale.To) < 0))
        {
            _plan = null;
            _planWhy = "A tank of the plan left the craft: set trim again.";
        }
        else if (_plan is { } moved && Math.Abs(now.Offset.X - moved.ComNowX) > 0.01)
        {
            _plan = null;
            _planWhy = "The CoM has moved since the plan was made: set trim again.";
        }

        if (_plan is { } plan)
        {
            double shift = plan.ComX - plan.ComNowX;
            string lands = plan.Reached
                ? "on the entry trim"
                : Fmt("{0:0.00} m from it, the closest one transfer gets", plan.MissM);
            Colored(plan.Reached ? GoodInk : WarnInk, Fmt("Move {0:0.00} t from {1} to {2}: the CoM moves {3:0.00} m towards the {4} and lands {5}.",
                plan.AmountKg / 1000.0, Label(tanks, Array.IndexOf(tanks, plan.From)), Label(tanks, Array.IndexOf(tanks, plan.To)),
                Math.Abs(shift), shift >= 0.0 ? "nose" : "tail", lands));
            if (FuelFlows.Running != null)
                Hint("A transfer is running: stop it before starting this one.");
            else if (ImGui.Button("Start the trim transfer##KsaFuelEntryGo", (float2?)null))
            {
                _from = plan.From;
                _to = plan.To;
                _amountT = (float)(plan.AmountKg / 1000.0);
                FuelFlows.StartTransfer(plan.From, plan.To, plan.AmountKg, _rateTS * 1000.0);
                _plan = null;
                _planWhy = "Trim transfer started at the transfer rate above.";
            }
        }
        else if (_planWhy.Length > 0)
            Hint(_planWhy);
    }

    private static string ComLine(string what, OffsetMassProperties props, double noseX)
        => double.IsFinite(noseX)
            ? Fmt("{0}: {1:0.0} t, CoM {2:0.00} m from the nose.", what, props.Props.Mass / 1000.0, noseX - props.Offset.X)
            : Fmt("{0}: {1:0.0} t, CoM at X {2:0.00} m.", what, props.Props.Mass / 1000.0, props.Offset.X);

    private static string TrimText(double cpX, double comX)
    {
        if (!double.IsFinite(cpX))
            return "-";
        double move = FuelMath.TrimMove(cpX, comX);
        return Math.Abs(move) < 0.05 ? "trimmed" : Fmt("{0:0.00} m towards the {1}", Math.Abs(move), move > 0.0 ? "nose" : "tail");
    }

    // As the vehicle builder's CoM markers (VehicleEditor.DrawCenterOfMassMarker): a circle and a cross, on the main viewport's overlay.
    private static void DrawMarkers()
    {
        Vehicle? vehicle = _vehicle;
        if (!_haveCg || vehicle == null || vehicle.IsDisposed || !ReferenceEquals(vehicle, Program.ControlledVehicle))
            return;
        IGameViewport viewport = Program.MainViewport;
        Camera camera = viewport.GetCamera();
        double4x4 asmb2Ego = vehicle.GetMatrixAsmb2Ego(camera);
        ImDrawListPtr drawList = ImGuiHelper.GetMainOverlayDrawList();
        Marker(drawList, viewport, camera, asmb2Ego, _comNow, NowMarker);
        if (_haveAfter)
            Marker(drawList, viewport, camera, asmb2Ego, _comAfter, AfterMarker);
    }

    private static void Marker(ImDrawListPtr drawList, IGameViewport viewport, Camera camera, double4x4 asmb2Ego, SysVector3 comAsmb, byte4 ink)
    {
        float2 screen = camera.EgoToScreen(new double3(comAsmb.X, comAsmb.Y, comAsmb.Z).Transform(asmb2Ego));
        if (float.IsNaN(screen.X))
            return;
        float2 center = viewport.Position + screen;
        float scale = ImGuiHelper.InterfaceScale;
        float r = 11f * scale, w = 2f * scale;
        drawList.AddCircle(in center, r, ink, 0, w);
        drawList.AddLine(center - new float2(r, 0f), center + new float2(r, 0f), ink, w);
        drawList.AddLine(center - new float2(0f, r), center + new float2(0f, r), ink, w);
    }

    #endregion

    #region Widgets

    private static void Hint(string text)
    {
        ImGui.PushTextWrapPos(0f);
        ImGui.TextDisabled(Escape(text));
        ImGui.PopTextWrapPos();
    }

    private static void Colored(float4 ink, string text)
    {
        ImGui.PushTextWrapPos(0f);
        ImGui.TextColored(in ink, Escape(text));
        ImGui.PopTextWrapPos();
    }

    private static string Escape(string text) => text.Replace("%", "%%");

    private static string Fmt(string format, params object[] args) => string.Format(Inv, format, args);

    #endregion
}
