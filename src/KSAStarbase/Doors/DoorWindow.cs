using System.Globalization;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase.Doors;

/// <summary>
/// Mods > KSAStarship > Payload bay: the doors of the controlled craft, with OPEN, CLOSE and STOP for each part and for
/// each door, and how far each is open. Nothing draws in the editor. Begin's End always runs and a failure is logged
/// once.
/// </summary>
internal static class DoorWindow
{
    internal const string Title = "Payload bay###KsaStarshipDoors";

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static bool _open;
    private static bool _menuFailureLogged;
    private static bool _windowFailureLogged;

    internal static void MenuPostfix()
    {
        try
        {
            StarshipMenu.Draw(static () =>
                ImGui.MenuItem("Payload bay", AnyMoving() ? "moving" : "", ref _open, DoorFeature.Loaded));
        }
        catch (Exception ex)
        {
            if (!_menuFailureLogged)
                Log.Warning($"Doors: the KSAStarship menu entry failed (logged once): {ex}");
            _menuFailureLogged = true;
        }
    }

    private static bool AnyMoving()
    {
        foreach ((Vehicle _, DoorState s) in DoorActuators.Live)
            if (s.Bound && s.Busy)
                return true;
        return false;
    }

    internal static void Draw()
    {
        try
        {
            if (!_open || Program.Editor != null)
                return;
            ImGui.SetNextWindowSize(new float2(420f, 0f), ImGuiCond.FirstUseEver);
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
        }
        catch (Exception ex)
        {
            if (!_windowFailureLogged)
                Log.Warning($"Doors: the payload bay window failed (logged once): {ex}");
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
        int shown = 0;
        foreach ((Vehicle v, DoorState s) in DoorActuators.Live)
        {
            if (!ReferenceEquals(v, vehicle))
                continue;
            shown++;
            ImGui.PushID(shown);
            try
            {
                PartRows(s, shown);
            }
            finally
            {
                ImGui.PopID();
            }
        }
        if (shown == 0)
        {
            Hint("The controlled craft has no payload bay.");
            return;
        }
        if (DoorActuators.HeldByWarp)
            Hint("Held: the doors move only at 1x. They carry on when time warp ends.");
        Hint("The doors' colliders move with them; stock aero still sees the bay closed.");
    }

    private static void PartRows(DoorState s, int index)
    {
        string group = s.Doors.Length > 0 && s.Doors[0].Group.Length > 0 ? s.Doors[0].Group : "Doors";
        ImGui.Text(Escape(index > 1 ? $"{group} {index}" : group));
        if (!s.Bound)
        {
            Hint("Left as loaded: " + s.Refused);
            return;
        }
        if (ImGui.Button("Open##all", (float2?)null))
            DoorActuators.Command(s, open: true);
        ImGui.SameLine();
        if (ImGui.Button("Close##all", (float2?)null))
            DoorActuators.Command(s, open: false);
        ImGui.SameLine();
        if (ImGui.Button("Stop##all", (float2?)null))
            DoorActuators.Stop(s);
        ImGui.Separator();
        for (int i = 0; i < s.Doors.Length; i++)
        {
            DoorSpec door = s.Doors[i];
            ImGui.PushID(i);
            try
            {
                string state = s.Angle[i] == s.Target[i]
                    ? s.Angle[i] <= 0.0 ? "closed" : s.Angle[i] >= door.OpenDeg ? "open" : "stopped"
                    : s.Target[i] > s.Angle[i] ? "opening" : "closing";
                ImGui.Text(Escape(string.Format(Inv, "{0,-18} {1,5:0.0} deg  {2}", Spaced(door.Name), s.Angle[i], state)));
                ImGui.SameLine();
                if (ImGui.Button("Open", (float2?)null))
                    DoorActuators.Command(s, open: true, door.Name);
                ImGui.SameLine();
                if (ImGui.Button("Close", (float2?)null))
                    DoorActuators.Command(s, open: false, door.Name);
            }
            finally
            {
                ImGui.PopID();
            }
        }
        ImGui.Separator();
    }

    /// <summary>"ForwardStarboard" as "Forward starboard".</summary>
    private static string Spaced(string name)
    {
        var sb = new System.Text.StringBuilder(name.Length + 4);
        for (int i = 0; i < name.Length; i++)
        {
            char c = name[i];
            if (i > 0 && char.IsUpper(c))
                sb.Append(' ').Append(char.ToLowerInvariant(c));
            else
                sb.Append(c);
        }
        return sb.ToString();
    }

    private static void Hint(string text)
    {
        ImGui.PushTextWrapPos(0f);
        ImGui.TextDisabled(Escape(text));
        ImGui.PopTextWrapPos();
    }

    private static string Escape(string text) => text.Replace("%", "%%");

    internal static void Reset()
    {
        _open = false;
        _menuFailureLogged = false;
        _windowFailureLogged = false;
    }
}
