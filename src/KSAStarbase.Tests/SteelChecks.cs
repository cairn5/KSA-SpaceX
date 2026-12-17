namespace KSAStarbase.Tests;

internal static class SteelChecks
{
    public static void Run()
    {
        const string prepass = "outColor[GBUFFER_PBR_TARGET] = vec4(rough, metallic, ao, extra);";
        const string ambient = "float extra = sampledPbr.a;\ngetPBRLightingAmbient(\n SHOW_STARS, SHOW_ATMOS, starsMultiplier\r\n);";
        int[] handles = [7, 11, 35, 41];
        string? mesh = SteelReflection.Insert(prepass, handles);
        Checks.Check("steel keeps the stock output", mesh?.EndsWith(prepass) == true);
        Checks.Check("steel uses all four maps", mesh != null && handles.All(
            h => mesh.Contains($"drawData.pbrTextureIndex == {h}")));
        Checks.Check("followed vessel only", mesh?.Contains("1u << 13u") == true);
        Checks.Check("preserve highlights and translucency", mesh?.Contains("extra == 1.0") == true);
        Checks.Check("require live probe", mesh?.Contains("ReflectionProbeAvailable()") == true);
        Checks.Check("no synthetic radiance", mesh?.Contains("color +=") == false);
        Checks.Check("mesh does not reapply", mesh != null && SteelReflection.Insert(mesh, handles) == null);
        Checks.Check("ambiguous mesh left alone", SteelReflection.Insert(prepass + prepass, handles) == null);
        Checks.Check("forward already handles probes", SteelReflection.Insert("return lightColor;", handles) == null);
        Checks.Check("no default texture", SteelReflection.Insert(prepass, [0]) == null);
        Checks.Check("no missing texture", SteelReflection.Insert(prepass, []) == null);

        string? lighting = SteelReflection.Lighting(ambient);
        Checks.Check("tag survives UNORM", mesh?.Contains("254.0 / 255.0") == true &&
            lighting?.Contains("int(round(extra * 255.0)) == 254") == true);
        Checks.Check("no double patch", lighting != null && SteelReflection.Lighting(lighting) == null);
        Checks.Check("unknown PBR layout", SteelReflection.Lighting(ambient.Replace("sampledPbr.a", "0")) == null);
        Checks.Check("ambiguous lighting left alone", SteelReflection.Lighting(ambient + ambient) == null);
    }
}
