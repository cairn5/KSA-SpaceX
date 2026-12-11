using System.Reflection;
using Brutal.Numerics;
using HarmonyLib;
using KSA;
using KSA.Rendering.Lighting;

namespace KSAStarbase.Lights;

/// <summary>
/// Floodlights on static objects: the lamps every enabled mod declares in its <see cref="PadLightFile.FileName"/> (the
/// Starbase pad's four corner masts). KSA puts lights on vehicle parts only (LightModule); a static object's XML has
/// none. So, as Maximilian Neßlauer's Andoya Spaceport does, a postfix on StaticObject.UpdateRenderData, which runs
/// once per viewport and frame with the object's frame, adds each lamp to the game's light system as LightModule does.
///
/// The lights cast no shadows (as Andoya's): a shadow map each of the tower and a whole stack, every frame, would
/// cost more than they show. A static object's material cannot glow either, so a lens shows lit by a second small light in front
/// of it that shines back on it.
///
/// It owns its Harmony instance and needs no tower, and with no lamp declared it patches nothing.
/// </summary>
internal static class PadLightFeature
{
    internal const string HarmonyId = "ksastarbase.padlights";

    // The glow light: this far in front of the lens, reaching just past it, on the bank alone.
    private const double GlowOffsetM = 1.6;
    private const float GlowRangeM = 4f, GlowInner = 0.7f, GlowOuter = 0.9f;

    private sealed class Lamp(PadLightSpec s)
    {
        public readonly double3 Position = new(s.Position.X, s.Position.Y, s.Position.Z);
        public readonly double3 Direction = new(s.Direction.X, s.Direction.Y, s.Direction.Z);
        public readonly float Range = (float)s.Range;
        public readonly float Intensity = (float)s.Intensity;
        public readonly float Inner = (float)(s.InnerDeg * Math.PI / 180.0);
        public readonly float Outer = (float)(s.OuterDeg * Math.PI / 180.0);
        public readonly float3 Color = new((float)s.Color.X, (float)s.Color.Y, (float)s.Color.Z);
        public readonly float Glow = (float)s.Glow;
    }

    private static Harmony? _harmony;
    private static bool _failed;
    private static Dictionary<string, Lamp[]> _byObject = new(StringComparer.Ordinal);

    internal static void Load()
    {
        try
        {
            List<PadLightSpec> specs = ReadDeclarations();
            if (specs.Count == 0)
                return;
            _byObject = specs.GroupBy(s => s.ObjectId, StringComparer.Ordinal)
                .ToDictionary(g => g.Key, g => g.Select(s => new Lamp(s)).ToArray(), StringComparer.Ordinal);
            _failed = false;
            MethodInfo target = AccessTools.Method(typeof(StaticObject), nameof(StaticObject.UpdateRenderData))
                ?? throw new MissingMethodException("StaticObject.UpdateRenderData");
            _harmony = new Harmony(HarmonyId);
            _harmony.Patch(target, postfix: new HarmonyMethod(typeof(PadLightFeature), nameof(UpdatePostfix)));
            Log.Info($"Pad lights: loaded, {specs.Count} floodlight(s). They come on when the sun is low at the pad.");
        }
        catch (Exception ex)
        {
            Unload();
            Log.Warning($"Pad lights: could not load, so the pad stays dark. Nothing else is affected: {ex}");
        }
    }

    internal static void Unload()
    {
        _harmony?.UnpatchAll(HarmonyId);
        _harmony = null;
        _byObject = new(StringComparer.Ordinal);
    }

    private static List<PadLightSpec> ReadDeclarations()
    {
        var specs = new List<PadLightSpec>();
        var notes = new List<string>();
        foreach (ModEntry entry in ModLibrary.Manifest?.Mods ?? [])
        {
            if (!entry.Enabled || string.IsNullOrEmpty(entry.Id) || ModLibrary.Find(entry.Id) is not { DirectoryPath.Length: > 0 } mod)
                continue;
            string path = Path.Combine(mod.DirectoryPath, PadLightFile.FileName);
            if (!File.Exists(path))
                continue;
            try
            {
                PadLightFile.Parse(File.ReadAllLines(path), entry.Id + "/" + PadLightFile.FileName, specs, notes);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                notes.Add($"{entry.Id}/{PadLightFile.FileName}: could not be read: {ex.Message}");
            }
        }
        foreach (string note in notes)
            Log.Warning("Pad lights: " + note);
        return specs;
    }

    // matrixAsmb2Ego: the object's frame (+X up, +Y east, +Z north) to the camera's, whose origin is the camera.
    private static void UpdatePostfix(StaticObject __instance, IViewport viewport, in double4x4 matrixAsmb2Ego)
    {
        if (_failed || !_byObject.TryGetValue(__instance.Template.Id, out Lamp[]? lamps))
            return;
        try
        {
            double sunDeg = -90.0;
            if (Universe.WorldSun != null)
            {
                double3 up = double3.UnitX.Transform(matrixAsmb2Ego) - matrixAsmb2Ego.Translation;
                double3 sun = viewport.GetCamera().GetPositionEgo(Universe.WorldSun) - matrixAsmb2Ego.Translation;
                sunDeg = Math.Asin(Math.Clamp(double3.Dot(sun.Normalized(), up.Normalized()), -1.0, 1.0)) * 180.0 / Math.PI;
            }
            float factor = (float)PadLightFile.Factor(sunDeg, matrixAsmb2Ego.Translation.Length());
            if (factor <= 0f)
                return;
            foreach (Lamp lamp in lamps)
            {
                double3 position = lamp.Position.Transform(matrixAsmb2Ego);
                double3 direction = ((lamp.Position + lamp.Direction).Transform(matrixAsmb2Ego) - position).Normalized();
                Program.LightSystem.CreateLightInstance(Light.CreateSpotLight(position, direction, lamp.Range, lamp.Outer, lamp.Inner,
                    lamp.Color, lamp.Intensity * factor), viewport);
                if (lamp.Glow > 0f)
                    Program.LightSystem.CreateLightInstance(Light.CreateSpotLight(position + direction * GlowOffsetM, -direction,
                        GlowRangeM, GlowOuter, GlowInner, lamp.Color, lamp.Glow * factor), viewport);
            }
        }
        catch (Exception ex)
        {
            _failed = true;
            Log.Warning($"Pad lights: failed while drawing, so they are off until the game restarts: {ex}");
        }
    }
}
