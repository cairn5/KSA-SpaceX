using System.Reflection;
using HarmonyLib;
using KSA;
using KSA.Rendering.Particles;

namespace KSAStarbase.Vent;

/// <summary>
/// The Starship propellant vent plume: a smoke plume from an imaginary vent on the aft lee side of the Starship
/// body, tuned live from the KSAStarship menu's "Vent plume" window. It owns its Harmony instance, kept apart from
/// the tower's so that each can fail and unpatch on its own, and the settings file.
///
/// Mod.cs calls <see cref="Load"/>, <see cref="AfterGui"/> and <see cref="Unload"/> first, ahead of the tower code
/// and its early returns, so the vent works with no tower declared. Each catches its own exceptions.
/// </summary>
internal static class VentFeature
{
    internal const string HarmonyId = "ksastarbase.vent";
    internal const string SettingsFileName = "ksastarship-vent.toml";
    internal const string ModId = "KSAStarship";

    /// <summary>With no menu hook seen this many GUI frames after load, a small opener window shows instead.</summary>
    internal const int MenuGraceFrames = 300;

    private const long WriteDelayMs = 1000;

    internal static readonly VentSettings Settings = new();

    /// <summary>
    /// The look the loaded template carries, seeded at load: where the window starts with no settings file, and what
    /// its Defaults preset goes back to. The field defaults while no template is loaded.
    /// </summary>
    internal static readonly VentSettings Shipped = new();

    private static Harmony? _harmony;
    private static string? _settingsPath;
    private static long _lastChangeMs = -1;
    private static int _guiFrames;
    private static bool _guiFailed;

    /// <summary>Whether the patches are on: the vent can run.</summary>
    internal static bool Loaded => _harmony != null;

    /// <summary>Whether KSAStarship_VentPlume (the strands) was found in the mod library at load: without it nothing spawns.</summary>
    internal static bool TemplateLoaded { get; private set; }

    /// <summary>Whether KSAStarship_VentCore was found at load: without it the core spawns from the strands' template.</summary>
    internal static bool CoreTemplateLoaded { get; private set; }

    /// <summary>The watchdog runs the tick from the GUI callback because the per-frame hook has stopped firing.</summary>
    internal static bool HookFallback { get; private set; }

    /// <summary>The settings file's path, for the window.</summary>
    internal static string? SettingsPath => _settingsPath;

    /// <summary>GUI frames since load, for the menu's grace period.</summary>
    internal static int GuiFrames => _guiFrames;

    internal static void Load()
    {
        try
        {
            _settingsPath = ResolveSettingsPath();
            Shipped.CopyFrom(new VentSettings());
            TemplateLoaded = ModLibrary.TryGet<ParticleEmitterReference>(VentSettings.TemplateId, out ParticleEmitterReference? template) && template != null;
            CoreTemplateLoaded = ModLibrary.TryGet<ParticleEmitterReference>(VentSettings.CoreTemplateId, out ParticleEmitterReference? coreTemplate) && coreTemplate != null;
            if (TemplateLoaded)
                SeedFromTemplates(template!, CoreTemplateLoaded ? coreTemplate : null);
            else
                Log.Warning($"Vent: no {VentSettings.TemplateId} template (is KSAStarshipVents.xml in mod.toml's assets?). The vent window says so and spawns nothing.");
            if (TemplateLoaded && !CoreTemplateLoaded)
                Log.Warning($"Vent: no {VentSettings.CoreTemplateId} template (an old KSAStarshipVents.xml?), so the core jet spawns from {VentSettings.TemplateId} with the built-in core look.");
            ReadSettings();

            var harmony = new Harmony(HarmonyId);
            try
            {
                harmony.Patch(AccessTools.Method(typeof(Vehicle), nameof(Vehicle.SpawnParticles), new[] { typeof(float) }),
                    postfix: new HarmonyMethod(typeof(VentEmitters), nameof(VentEmitters.SpawnParticlesPostfix)));
                harmony.Patch(AccessTools.Method(typeof(Program), nameof(Program.DrawProgramMenusHook), Type.EmptyTypes),
                    postfix: new HarmonyMethod(typeof(VentWindow), nameof(VentWindow.MenuPostfix)));
            }
            catch (Exception ex)
            {
                harmony.UnpatchAll(HarmonyId);
                Log.Warning($"Vent: patching failed, so there is no vent plume. The towers are not affected: {ex}");
                return;
            }
            KeepMenuHookCall(harmony);
            _harmony = harmony;
            Log.Info("Vent: loaded, off until switched on in the KSAStarship menu (Vent plume). Settings: " + (_settingsPath ?? "none, kept in memory"));
        }
        catch (Exception ex)
        {
            _harmony?.UnpatchAll(HarmonyId);
            _harmony = null;
            Log.Warning($"Vent: could not load, so there is no vent plume: {ex}");
        }
    }

    // A DrawMenuBar patch made before ours can have the empty menu hook inlined into it, so our menu postfix would
    // never run. Patching DrawMenuBar again rebuilds it with the call (AFC's GuidanceFeature.KeepMenuHookCall).
    private static void KeepMenuHookCall(Harmony harmony)
    {
        MethodInfo? menuBar = AccessTools.Method(typeof(Program), nameof(Program.DrawMenuBar), new[] { typeof(IGameViewport), typeof(int) });
        if (menuBar == null)
        {
            Log.Warning("Vent: Program.DrawMenuBar was not found, so a mod that patches the menu bar can hide the KSAStarship menu.");
            return;
        }
        try
        {
            harmony.Patch(menuBar, transpiler: new HarmonyMethod(typeof(VentFeature), nameof(KeepMenuBar)));
        }
        catch (Exception ex)
        {
            Log.Warning($"Vent: could not compile Program.DrawMenuBar again, so a mod that patches the menu bar can hide the KSAStarship menu: {ex.Message}");
        }
    }

    private static IEnumerable<CodeInstruction> KeepMenuBar(IEnumerable<CodeInstruction> instructions) => instructions;

    internal static void AfterGui()
    {
        if (!Loaded || _guiFailed)
            return;
        try
        {
            _guiFrames++;
            VentEmitters.SweepIfNewFrame();
            Watchdog();
            VentWindow.Draw();
            if (_lastChangeMs >= 0 && Environment.TickCount64 - _lastChangeMs >= WriteDelayMs)
                WriteSettings();
        }
        catch (Exception ex)
        {
            _guiFailed = true;
            Log.Warning($"Vent: the GUI callback failed, so the vent window is off for this session: {ex}");
            VentEmitters.Fail("GUI callback", ex);
        }
    }

    // The per-frame hook can stop firing if the game's frame method was compiled with SpawnParticles inlined before
    // the patch. Then the GUI callback runs the same tick, a frame later, which does not drift: the offset is
    // vehicle-relative and re-based at each spawn.
    private static void Watchdog()
    {
        // Program.IsLoaded: while a save loads, OnFrame returns before OnPreRender but this GUI callback still runs
        bool silent = Settings.Enabled && !VentEmitters.Failed && Program.IsLoaded && Program.Editor == null && Program.VehiclesInFrame.Length > 0
            && Program.FrameNumber > VentEmitters.LastPostfixFrame
            && Program.FrameNumber - VentEmitters.LastPostfixFrame > VentEmitters.HookSilentFrames;
        if (!silent)
        {
            if (HookFallback && VentEmitters.PostfixSeen && Program.FrameNumber - VentEmitters.LastPostfixFrame <= 1)
                HookFallback = false;
            return;
        }
        if (!HookFallback)
            Log.WarnOnce("vent-fallback", "Vent: the per-frame hook is not firing, so the vent runs from the GUI callback.");
        HookFallback = true;
        VentEmitters.TickFromGui((float)Universe.GetNextSimStep().DeltaTime);
    }

    /// <summary>A setting changed: the file is written a second after the last change.</summary>
    internal static void MarkDirty() => _lastChangeMs = Environment.TickCount64;

    internal static void Unload()
    {
        try
        {
            if (_lastChangeMs >= 0)
                WriteSettings();
            VentEmitters.Reset();
            VentWindow.Reset();
            _harmony?.UnpatchAll(HarmonyId);
        }
        catch (Exception ex)
        {
            Log.Warning($"Vent: unload failed: {ex.Message}");
        }
        _harmony = null;
        _lastChangeMs = -1;
        _guiFrames = 0;
        _guiFailed = false;
        HookFallback = false;
        TemplateLoaded = false;
        CoreTemplateLoaded = false;
        Shipped.CopyFrom(new VentSettings());
    }

    #region Settings file

    // The templates' live values become the shipped look, so a "Copy XML" pair of blocks pasted into
    // KSAStarshipVents.xml is what the window starts from when there is no settings file. The reverse of
    // VentSettingsText.CopyXml: the strands' template gives the bare keys and the shared air and brightness, the core's
    // the core_ keys. Paste the WHOLE Copy XML: a value a template lacks does not keep the field default (Drag and
    // Density read as 0, so Density clamps to its minimum; SpawnRate, sizes and lifespans come back as KSA's own
    // defaults). The motion (strands, turbulence) is in no template and keeps the field defaults. A failure keeps them all.
    private static void SeedFromTemplates(ParticleEmitterReference strands, ParticleEmitterReference? core)
    {
        try
        {
            var look = new List<KeyValuePair<string, float>>();
            AddLook(look, strands, VentSettings.TemplateId);
            if (core != null)
                AddLook(look, core, VentSettings.CoreTemplateId);
            Shipped.SetLook(look);
        }
        catch (Exception ex)
        {
            Shipped.CopyFrom(new VentSettings());
            Log.Warning($"Vent: could not read the look from {VentSettings.TemplateId} and {VentSettings.CoreTemplateId}, so the built-in defaults are used: {ex.Message}");
        }
    }

    private static void AddLook(List<KeyValuePair<string, float>> look, ParticleEmitterReference t, string templateId)
    {
        void Add(string baseKey, double? value)
        {
            if (value is { } v && VentSettingsText.TemplateKey(templateId, baseKey) is { } key)
                look.Add(new KeyValuePair<string, float>(key, (float)v));
        }
        Add("flow", t.SpawnRate?.Value);
        Add("exit_speed", t.ParticleVelocity?.X);
        Add("speed_jitter", t.ParticleVelocityShift?.Value);
        Add("spread_deg", t.EmitterExtents is { } ext ? VentSettings.SpreadDegFromRadians(ext.X) : null);
        Add("vent_radius", t.EmitterSize?.Value);
        Add("gas_density", t.Density);
        Add("drag", t.Drag);
        Add("life_min", t.ParticleLifespan?.X);
        Add("life_max", t.ParticleLifespan?.Y);
        Add("size_min", t.ParticleSize?.X);
        Add("size_max", t.ParticleSize?.Y);
        if (t.ScaleEnvelope is { } grow)
        {
            Add("grow_start", grow.Start);
            Add("grow_peak", grow.Peak);
            Add("grow_peak_at", grow.PeakAt);
            Add("grow_end", grow.End);
        }
        if (t.AlphaEnvelope is { } alpha)
        {
            Add("alpha_start", alpha.Start);
            Add("alpha_peak", alpha.Peak);
            Add("alpha_peak_at", alpha.PeakAt);
            Add("alpha_end", alpha.End);
        }
        Add("opacity", t.Opacity?.Value);
        Add("brightness", t.ColorStops?.Start is { } start ? VentSettings.BrightnessFromStartRed(start.R) : null);
    }

    // The loaded KSAStarship mod folder, which is the profile's copy, so each profile keeps its own tuning and
    // copying mod/ into a profile does not overwrite it. Else the DLL's own folder.
    private static string? ResolveSettingsPath()
    {
        string? folder = ModLibrary.Find(ModId)?.DirectoryPath;
        if (string.IsNullOrEmpty(folder))
            folder = Path.GetDirectoryName(typeof(VentFeature).Assembly.Location);
        return string.IsNullOrEmpty(folder) ? null : Path.Combine(folder, SettingsFileName);
    }

    private static void ReadSettings()
    {
        Settings.CopyFrom(Shipped);
        if (_settingsPath == null || !File.Exists(_settingsPath))
            return;
        try
        {
            var notes = new List<string>();
            VentSettingsText.Read(File.ReadAllLines(_settingsPath), Settings, notes);
            foreach (string note in notes)
                Log.Warning($"Vent: {SettingsFileName} {note}");
        }
        catch (Exception ex)
        {
            Settings.CopyFrom(Shipped);
            Log.Warning($"Vent: could not read {_settingsPath}, so the template's look is used: {ex.Message}");
        }
        Settings.Enabled = false;
    }

    private static void WriteSettings()
    {
        _lastChangeMs = -1;
        if (_settingsPath == null)
            return;
        string tmp = _settingsPath + ".tmp";
        try
        {
            File.WriteAllText(tmp, VentSettingsText.Write(Settings));
            File.Move(tmp, _settingsPath, overwrite: true);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("vent-write", $"Vent: could not write {_settingsPath}, so the tuning is kept in memory only (logged once): {ex.Message}");
            try
            {
                if (File.Exists(tmp))
                    File.Delete(tmp);
            }
            catch (Exception)
            {
                // The temporary file is left; the next write replaces it.
            }
        }
    }

    #endregion
}
