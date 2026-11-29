using System.Runtime.CompilerServices;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase.Cameras;

/// <summary>
/// The "Starship cameras" window and its "Cameras" entry in the KSAStarship menu (the vent's menu: the same ImGui id,
/// so the two postfixes fill one menu). The window lists the camera mounts on the vehicles in view, one checkbox each
/// to open or close its picture-in-picture window, and a field of view slider for each open one. Begin's End always
/// runs, a failure is logged once, and nothing draws in the editor. No text goes to ImGui with a raw '%'.
/// </summary>
internal static class CameraWindow
{
    internal const string Title = "Starship cameras###KsaStarshipCameras";

    private static readonly float4 WarnInk = new(1f, 0.72f, 0.25f, 1f);

    private static bool _open;
    private static bool _menuFailureLogged;
    private static string? _lastProblem;

    /// <summary>Harmony postfix on Program.DrawProgramMenusHook(), inside the menu bar.</summary>
    internal static void MenuPostfix()
    {
        try
        {
            if (!ImGui.BeginMenu(Vent.VentWindow.MenuLabel))
                return;
            try
            {
                if (Program.MainViewport is IGameViewportLifecycle viewport)
                    viewport.SetMenuBarInUse(true);
                ImGui.MenuItem("Cameras", "", ref _open, CameraFeature.Loaded);
            }
            finally
            {
                ImGui.EndMenu();
            }
        }
        catch (Exception ex)
        {
            if (!_menuFailureLogged)
                Log.Warning($"Cameras: the KSAStarship menu entry failed (logged once): {ex}");
            _menuFailureLogged = true;
        }
    }

    internal static void Reset()
    {
        _open = false;
        _menuFailureLogged = false;
        _lastProblem = null;
    }

    internal static void Draw()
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

    private static void Body()
    {
        CameraView? main = CameraFeature.MainView;
        if (main != null)
        {
            ImGui.TextColored(in WarnInk, $"Main view: {main.Mount.Name}".Replace("%", "%%"));
            ImGui.SameLine();
            if (ImGui.Button("Back to the game's view##KsaCamMainBack", (float2?)null))
                CameraFeature.CloseView(main);
            if (CineCamGuard.IsBusy)
                ImGui.TextDisabled("CineCam has the main view now; this camera comes back when it is done.");
        }

        int rows = 0;
        ReadOnlySpan<Vehicle> vehicles = Program.VehiclesInFrame;
        for (int vi = 0; vi < vehicles.Length; vi++)
        {
            Vehicle vehicle = vehicles[vi];
            bool header = false;
            foreach (Part part in vehicle.Parts.Parts)
            {
                if (part.IsSubPart || part.Template == null || !CameraFeature.ByPart.TryGetValue(part.Template.Id, out CameraMountSpec[]? mounts))
                    continue;
                if (!header)
                {
                    ImGui.SeparatorText(vehicle.Id.Replace("%", "%%"));
                    header = true;
                }
                foreach (CameraMountSpec mount in mounts)
                {
                    rows++;
                    Row(vehicle, part, mount);
                }
            }
        }

        if (rows == 0)
        {
            ImGui.TextDisabled("No camera mounts on the vehicles in view.");
            ImGui.TextDisabled($"{CameraFeature.MountCount} mount(s) declared in {CameraDeclarationFile.FileName}.");
        }

        // Open cameras whose vehicle is no longer in view still get their row, so they can be closed here too.
        bool lonely = false;
        var shown = new HashSet<(Part, CameraMountSpec)>();
        foreach (CameraView view in CameraFeature.OpenViews.ToArray())
        {
            if (IsInFrame(view.Vehicle) || !shown.Add((view.FullPart, view.Mount)))
                continue;
            if (!lonely)
            {
                ImGui.SeparatorText("Out of view");
                lonely = true;
            }
            Row(view.Vehicle, view.FullPart, view.Mount);
        }

        ImGui.Separator();
        ImGui.TextDisabled($"{ViewportRegistry.AvailableSecondaryCount} camera window(s) free (shared with docking cameras and View > Add Camera).");
        ImGui.TextDisabled("Windows have no plumes, smoke or shadows: the game draws those in the main view only.");
        ImGui.TextDisabled("Main view gives the full picture; the keys still fly the craft.");
        if (_lastProblem != null)
            ImGui.TextColored(in WarnInk, _lastProblem.Replace("%", "%%"));
        if (CameraFeature.OpenViews.Count > 0 && ImGui.Button("Close all##KsaCamCloseAll", (float2?)null))
            CameraFeature.CloseAll();
    }

    private static void Row(Vehicle vehicle, Part part, CameraMountSpec mount)
    {
        ImGui.PushID(RuntimeHelpers.GetHashCode(part) ^ mount.Key.GetHashCode(StringComparison.Ordinal));
        try
        {
            CameraView? view = CameraFeature.Find(mount, part);
            bool on = view != null;
            if (ImGui.Checkbox(mount.Name.Replace("%", "%%") + "##on", ref on))
            {
                if (on && view == null)
                {
                    CameraView? opened = CameraFeature.OpenView(mount, vehicle, part, out string? why);
                    _lastProblem = opened == null ? $"{mount.Name}: {why}" : null;
                }
                else if (!on && view != null)
                {
                    CameraFeature.CloseView(view);
                }
            }
            CameraView? mainView = CameraFeature.Find(mount, part, mainView: true);
            ImGui.SameLine();
            if (mainView != null)
            {
                if (ImGui.Button("Leave main view##main", (float2?)null))
                {
                    CameraFeature.CloseView(mainView);
                    mainView = null;
                }
            }
            else
            {
                bool blocked = CineCamGuard.IsBusy || !CameraFeature.SaveGuarded;
                if (blocked)
                    ImGui.BeginDisabled(true);
                try
                {
                    if (ImGui.Button("Main view##main", (float2?)null))
                    {
                        CameraView? opened = CameraFeature.OpenMain(mount, vehicle, part, out string? why);
                        _lastProblem = opened == null ? $"{mount.Name}: {why}" : null;
                    }
                }
                finally
                {
                    if (blocked)
                        ImGui.EndDisabled();
                }
            }
            if (view != null && view.Viewport != null)
                FovRow(view, mount, "Window FOV %.0f deg", "w");
            if (mainView != null && mainView.Viewport != null)
                FovRow(mainView, mount, "Main FOV %.0f deg", "m");
        }
        finally
        {
            ImGui.PopID();
        }
    }

    private static void FovRow(CameraView view, CameraMountSpec mount, string format, string id)
    {
        ImGui.Indent();
        float fov = view.FovDeg;
        ImGui.SetNextItemWidth(200f);
        if (ImGui.SliderFloat("##fov" + id, ref fov, (float)CameraDeclarationFile.MinFovDeg, (float)CameraDeclarationFile.MaxFovDeg, format))
            view.FovDeg = fov;
        ImGui.SameLine();
        if (ImGui.Button("Reset##fovreset" + id, (float2?)null))
            view.FovDeg = (float)mount.FovDeg;
        ImGui.Unindent();
    }

    private static bool IsInFrame(Vehicle vehicle)
    {
        ReadOnlySpan<Vehicle> vehicles = Program.VehiclesInFrame;
        for (int i = 0; i < vehicles.Length; i++)
            if (ReferenceEquals(vehicles[i], vehicle))
                return true;
        return false;
    }
}
