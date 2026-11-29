using System.Reflection;
using HarmonyLib;
using KSA;

namespace KSAStarbase.Cameras;

/// <summary>
/// GoPro-style cameras fixed to parts: the mounts every enabled mod declares in its
/// <see cref="CameraDeclarationFile.FileName"/>, opened from the KSAStarship menu's "Cameras" window into the game's
/// picture-in-picture windows (<see cref="CameraView"/>). It owns its Harmony instance, kept apart from the tower's
/// and the vent's, so it loads and unloads on its own; with no mount declared it patches nothing.
///
/// The patches: a prefix on FixedController.OnFrame that poses the controllers of this feature's viewports and leaves
/// every other one (the main view, docking cameras, CineCam's main-view shots) to the game; a prefix on
/// FixedController.OnSwitchOn that drops the "Fixed camera" alert for them; and the KSAStarship menu entry.
///
/// A secondary viewport renders less than the main view: no engine plumes, particles (the vent), sun shadows, ambient
/// occlusion or part lights (KSA renders those for the main viewport only).
/// </summary>
internal static class CameraFeature
{
    internal const string HarmonyId = "ksastarbase.cameras";

    private static Harmony? _harmony;
    private static bool _guiFailed;

    private static readonly Dictionary<FixedController, CameraView> ByController = new(ReferenceEqualityComparer.Instance);
    private static readonly List<CameraView> Open = new();

    /// <summary>The declared mounts by full part template id.</summary>
    internal static IReadOnlyDictionary<string, CameraMountSpec[]> ByPart { get; private set; } = new Dictionary<string, CameraMountSpec[]>();

    internal static int MountCount { get; private set; }

    internal static bool Loaded => _harmony != null;

    internal static IReadOnlyList<CameraView> OpenViews => Open;

    /// <summary>The camera that has the main view, if any.</summary>
    internal static CameraView? MainView { get; private set; }

    /// <summary>Whether the save postfix is in, so a save made in a main-view camera keeps the view as it was.</summary>
    internal static bool SaveGuarded { get; private set; }

    internal static void Load()
    {
        try
        {
            ReadDeclarations();
            if (MountCount == 0)
                return;

            var harmony = new Harmony(HarmonyId);
            try
            {
                MethodInfo onFrame = AccessTools.Method(typeof(FixedController), nameof(FixedController.OnFrame), new[] { typeof(IViewport), typeof(double) })
                    ?? throw new MissingMethodException("FixedController.OnFrame(IViewport, double)");
                harmony.Patch(onFrame, prefix: new HarmonyMethod(typeof(CameraFeature), nameof(OnFramePrefix)));
                harmony.Patch(AccessTools.Method(typeof(Program), nameof(Program.DrawProgramMenusHook), Type.EmptyTypes),
                    postfix: new HarmonyMethod(typeof(CameraWindow), nameof(CameraWindow.MenuPostfix)));
            }
            catch (Exception ex)
            {
                harmony.UnpatchAll(HarmonyId);
                Log.Warning($"Cameras: patching failed, so there are no part cameras. The towers and the vent are not affected: {ex}");
                return;
            }
            try
            {
                MethodInfo? switchOn = AccessTools.Method(typeof(FixedController), nameof(FixedController.OnSwitchOn), new[] { typeof(CameraMode) });
                if (switchOn != null)
                    harmony.Patch(switchOn, prefix: new HarmonyMethod(typeof(CameraFeature), nameof(SwitchOnPrefix)));
            }
            catch (Exception ex)
            {
                Log.Warning($"Cameras: the alert patch failed, so opening a camera shows the game's \"Fixed camera\" alert: {ex.Message}");
            }
            try
            {
                MethodInfo save = AccessTools.Method(typeof(Camera), nameof(Camera.SerializeSave), Type.EmptyTypes)
                    ?? throw new MissingMethodException("Camera.SerializeSave()");
                harmony.Patch(save, postfix: new HarmonyMethod(typeof(CameraFeature), nameof(SavePostfix)));
                SaveGuarded = true;
            }
            catch (Exception ex)
            {
                Log.Warning($"Cameras: the save patch failed, so the Main view button is off (a save made in it would load a broken camera): {ex.Message}");
            }
            KeepMenuHookCall(harmony);
            _harmony = harmony;
            Log.Info($"Cameras: loaded, {MountCount} camera mount(s). Open them from the KSAStarship menu (Cameras).");
        }
        catch (Exception ex)
        {
            _harmony?.UnpatchAll(HarmonyId);
            _harmony = null;
            Log.Warning($"Cameras: could not load, so there are no part cameras: {ex}");
        }
    }

    private static void ReadDeclarations()
    {
        var mounts = new List<CameraMountSpec>();
        var notes = new List<string>();
        int files = 0;
        ModManifest? manifest = ModLibrary.Manifest;
        if (manifest != null)
        {
            foreach (ModEntry entry in manifest.Mods)
            {
                if (!entry.Enabled || string.IsNullOrEmpty(entry.Id) || ModLibrary.Find(entry.Id) is not { DirectoryPath.Length: > 0 } mod)
                    continue;
                string path = Path.Combine(mod.DirectoryPath, CameraDeclarationFile.FileName);
                if (!File.Exists(path))
                    continue;
                files++;
                try
                {
                    CameraDeclarationFile.Parse(File.ReadAllLines(path), entry.Id + "/" + CameraDeclarationFile.FileName, mounts, notes);
                }
                catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
                {
                    notes.Add($"{entry.Id}/{CameraDeclarationFile.FileName}: could not be read: {ex.Message}");
                }
            }
        }
        foreach (string note in notes)
            Log.Warning("Cameras: " + note);
        ByPart = mounts.GroupBy(m => m.PartId, StringComparer.Ordinal).ToDictionary(g => g.Key, g => g.ToArray(), StringComparer.Ordinal);
        MountCount = mounts.Count;
        if (files == 0)
            Log.Info($"Cameras: no enabled mod has a {CameraDeclarationFile.FileName}, so there are no part cameras.");
        else
            Log.Info($"Cameras: {mounts.Count} camera mount(s) on {ByPart.Count} part(s) read from {files} file(s).");
    }

    /// <summary>Opens a camera on <paramref name="mount"/> of <paramref name="part"/>. Null with a reason when it cannot.</summary>
    internal static CameraView? OpenView(CameraMountSpec mount, Vehicle vehicle, Part part, out string? why)
    {
        CameraView? view = CameraView.TryOpen(mount, vehicle, part, out why);
        if (view != null)
            Open.Add(view);
        return view;
    }

    /// <summary>
    /// Puts <paramref name="mount"/> of <paramref name="part"/> in the main view, in place of any other main-view
    /// camera. Null with a reason when it cannot (CineCam is using the main view, the map is open, a subpart is missing).
    /// </summary>
    internal static CameraView? OpenMain(CameraMountSpec mount, Vehicle vehicle, Part part, out string? why)
    {
        why = null;
        if (!SaveGuarded)
        {
            why = "the save patch is not in, so the main view stays the game's";
            return null;
        }
        if (CineCamGuard.IsBusy)
        {
            why = "CineCam is using the main view";
            return null;
        }
        if (MainView != null)
            CloseView(MainView);
        CameraView? view = CameraView.TryOpenMain(mount, vehicle, part, out why);
        if (view != null)
        {
            Open.Add(view);
            MainView = view;
        }
        return view;
    }

    internal static void Register(FixedController controller, CameraView view) => ByController[controller] = view;

    internal static void Unregister(FixedController controller) => ByController.Remove(controller);

    internal static void CloseView(CameraView view, bool leaveMain = false)
    {
        if (view.Viewport != null)
            Unregister(view.Viewport.FixedController);
        view.Close(leaveMain);
        Forget(view);
    }

    private static void Forget(CameraView view)
    {
        Open.Remove(view);
        if (ReferenceEquals(MainView, view))
            MainView = null;
    }

    internal static void CloseAll()
    {
        foreach (CameraView view in Open.ToArray())
            CloseView(view);
        ByController.Clear();
        MainView = null;
    }

    /// <summary>Harmony postfix on Camera.SerializeSave: a save made in a main-view camera keeps the main view as it was.</summary>
    private static void SavePostfix(Camera __instance, CameraData __result)
    {
        try
        {
            if (MainView != null && __result != null && ReferenceEquals(__instance, Program.MainViewport.BaseCamera))
                MainView.PatchSave(__result);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("camera-save", $"Cameras: could not keep the main view out of the save: {ex.Message}");
        }
    }

    /// <summary>The open window (or, with <paramref name="mainView"/>, the main view) of <paramref name="mount"/> on <paramref name="part"/>, if any.</summary>
    internal static CameraView? Find(CameraMountSpec mount, Part part, bool mainView = false)
    {
        foreach (CameraView view in Open)
            if (view.IsMainView == mainView && ReferenceEquals(view.FullPart, part) && ReferenceEquals(view.Mount, mount))
                return view;
        return null;
    }

    /// <summary>Harmony prefix on FixedController.OnFrame: poses this feature's viewports, and skips the stock pose for them.</summary>
    private static bool OnFramePrefix(FixedController __instance)
    {
        if (ByController.Count == 0 || !ByController.TryGetValue(__instance, out CameraView? view))
            return true;
        using var perf = Perf.CameraPose.Time();
        // While CineCam drives the main view its own prefix poses it; this one writes nothing and still skips the
        // stock pose, whose zero offset would give the camera no direction. CineCam hands the fixed mode back after.
        if (view.Viewport != null && !(view.IsMainView && CineCamGuard.IsBusy))
            view.WritePose(view.Viewport.BaseCamera);
        return false;
    }

    /// <summary>Harmony prefix on FixedController.OnSwitchOn: no "Fixed camera" alert for this feature's viewports.</summary>
    private static bool SwitchOnPrefix(FixedController __instance) => !ByController.ContainsKey(__instance);

    /// <summary>After the game's GUI: drops the cameras whose window was closed or whose part is gone, then draws the window.</summary>
    internal static void AfterGui()
    {
        if (!Loaded || _guiFailed)
            return;
        try
        {
            if (Open.Count > 0)
            {
                bool editing = Program.Editor != null || Universe.CurrentSystem == null;
                foreach (CameraView view in Open.ToArray())
                {
                    if (editing)
                    {
                        // The editor sets up the main view itself: give it up without touching it.
                        CloseView(view, leaveMain: true);
                    }
                    else if (!view.StillOwned)
                    {
                        if (view.Viewport != null)
                            Unregister(view.Viewport.FixedController);
                        if (view.IsMainView)
                            view.ReleaseMainKeepMode();
                        else
                            view.Close();
                        Forget(view);
                    }
                    else if (!view.Refresh())
                    {
                        CloseView(view);
                    }
                }
            }
            CameraWindow.Draw();
        }
        catch (Exception ex)
        {
            _guiFailed = true;
            Log.Warning($"Cameras: the camera GUI failed and is off for this session; the open cameras close: {ex}");
            try
            {
                CloseAll();
            }
            catch (Exception)
            {
            }
        }
    }

    internal static void Unload()
    {
        try
        {
            CloseAll();
        }
        catch (Exception ex)
        {
            Log.Warning($"Cameras: closing the cameras at unload failed: {ex.Message}");
        }
        _harmony?.UnpatchAll(HarmonyId);
        _harmony = null;
        _guiFailed = false;
        SaveGuarded = false;
        ByPart = new Dictionary<string, CameraMountSpec[]>();
        MountCount = 0;
        CameraWindow.Reset();
        CineCamGuard.Reset();
    }

    // As the vent does: a DrawMenuBar patch made before ours can have the empty menu hook inlined into it, so the menu
    // postfix would never run. Patching DrawMenuBar again rebuilds it with the call.
    private static void KeepMenuHookCall(Harmony harmony)
    {
        MethodInfo? menuBar = AccessTools.Method(typeof(Program), nameof(Program.DrawMenuBar), new[] { typeof(IGameViewport), typeof(int) });
        if (menuBar == null)
            return;
        try
        {
            harmony.Patch(menuBar, transpiler: new HarmonyMethod(typeof(CameraFeature), nameof(KeepMenuBar)));
        }
        catch (Exception ex)
        {
            Log.Warning($"Cameras: could not compile Program.DrawMenuBar again, so a mod that patches the menu bar can hide the Cameras entry: {ex.Message}");
        }
    }

    private static IEnumerable<CodeInstruction> KeepMenuBar(IEnumerable<CodeInstruction> instructions) => instructions;
}
