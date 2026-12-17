using System.Text;
using Brutal.Logging;
using Brutal.ShaderCApi;
using Brutal.VulkanApi;
using HarmonyLib;
using KSA;
using RenderCore;
using RenderCore.Shaders;

namespace KSAStarbase;

internal static class SteelFeature
{
    private const string Id = "ksastarship.steel";
    private static readonly Harmony Hooks = new(Id);
    private static int[] _handles = [];
    private static bool _cityOwnsMesh;

    public static void Load()
    {
        try
        {
            Hooks.Patch(AccessTools.DeclaredMethod(typeof(ModLibrary), nameof(ModLibrary.Bind)),
                postfix: new HarmonyMethod(typeof(SteelFeature), nameof(AfterBind)));
        }
        catch (Exception ex) { Warn(ex.Message); }
    }

    public static void Unload()
    {
        Hooks.UnpatchAll(Id);
        ProbeBudget.Reset();
        _handles = [];
        _cityOwnsMesh = false;
    }

    private static void Warn(string reason) =>
        DefaultCategory.Log.Warning($"[KSAStarship] Using stock steel lighting: {reason}");

    private static void AfterBind()
    {
        try
        {
            if (!GameSettings.Current.Graphics.VesselCubemapReflections)
            {
                Warn("Cubemap Reflections is off");
                return;
            }
            string[] names = ["Body", "Nose", "BoosterTank", "BoosterBay"];
            int[] handles = names.Select(name => ModLibrary.Get<TextureReference>($"KSAStarship_{name}_PBR"))
                .Where(t => t.IsBound && !t.Stream && t.Mod?.Id == "KSAStarship" && t.BindlessHandle > 0)
                .Select(t => t.BindlessHandle).Distinct().ToArray();
            if (handles.Length != names.Length) { Warn("missing steel textures"); return; }
            if (_handles.Length != 0) { _handles = handles; return; }
            var compile = AccessTools.DeclaredMethod(typeof(ShaderReference),
                nameof(ShaderReference.CompileVariantWithCustomOptions), [typeof(CompileOptions)]);
            // EarthStream already compiles these variants itself. Feed its public splice
            // the augmented source so its glow and fade still run in the same module.
            var city = Harmony.GetPatchInfo(compile)?.Prefixes.FirstOrDefault(p =>
                p.PatchMethod.DeclaringType?.FullName == "EarthStream.Shader.PartGlowHook");
            if (city != null)
            {
                var type = city.PatchMethod.Module.Assembly.GetType("EarthStream.Shader.PartGlowPatch", true);
                var build = AccessTools.DeclaredMethod(type, "Build");
                if (build?.GetParameters() is not [_, { ParameterType: var text }] || text != typeof(string))
                { Warn("unknown EarthStream version"); return; }
                Hooks.Patch(build, prefix: new HarmonyMethod(typeof(SteelFeature), nameof(BeforeCity)));
            }
            _cityOwnsMesh = city != null;
            Hooks.Patch(compile, prefix: new HarmonyMethod(typeof(SteelFeature), nameof(BeforeCompile)));
            _handles = handles;
            ProbeBudget.Install(Hooks);
            DefaultCategory.Log.Info($"[KSAStarship] Vessel cubemap steel enabled (EarthStream: {city != null}).");
        }
        catch (Exception ex) { Warn(ex.Message); }
    }

    private static void BeforeCity(ref string __1) =>
        __1 = SteelReflection.Insert(__1, _handles) ?? __1;

    private static bool BeforeCompile(ShaderReference __instance, CompileOptions options, ref VkShaderModule? __result)
    {
        // The forward mesh path already uses the capture. EarthStream owns only
        // the mesh shaders, so the deferred lighting hook always runs here.
        bool lighting = __instance.Id == "PbrMaterialFrag";
        if (!lighting && (_cityOwnsMesh || __instance.Id != "PrePassIndirectFrag")) return true;
        if (__instance.Mod?.Id != "Core") return true;
        try
        {
            string path = Path.GetFullPath(__instance.ModPath);
            string stock = File.ReadAllText(path);
            string? source = lighting ? SteelReflection.Lighting(stock) : SteelReflection.Insert(stock, _handles);
            if (source == null) { Warn($"shader changed: {__instance.Id}"); return true; }
            __result = ShaderModuleUtils.FromString(KSA.Program.GetRenderer()!.Device, Encoding.UTF8.GetBytes(source),
                VkShaderStageFlags.FragmentBit, options, Encoding.UTF8.GetBytes(path + "\0"));
            return __result == null;
        }
        catch (Exception ex) { Warn(ex.Message); return true; }
    }
}
