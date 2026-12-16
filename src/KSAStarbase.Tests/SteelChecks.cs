namespace KSAStarbase.Tests;

internal static class SteelChecks
{
    public static void Run()
    {
        const string deferred = "outColor[GBUFFER_COLOR_TARGET] = vec4(color, 1.0);";
        const string forward = "return lightColor;";
        int[] handles = [7, 11, 35, 41];
        foreach (string anchor in new[] { deferred, forward })
        {
            string? result = SteelReflection.Insert(anchor, handles);
            Checks.Check("steel keeps the stock output", result?.EndsWith(anchor) == true);
            Checks.Check("steel uses all four maps", result != null && handles.All(
                h => result.Contains($"drawData.pbrTextureIndex == {h}")));
            Checks.Check("steel reflects into the correct pass",
                result?.Contains(anchor == deferred ? "color += earth" : "lightColor += earth") == true);
            Checks.Check("steel does not reapply", result != null && SteelReflection.Insert(result, handles) == null);
            Checks.Check("ambiguous shader left alone", SteelReflection.Insert(anchor + anchor, handles) == null);
        }
        Checks.Check("unknown shader left alone", SteelReflection.Insert("void main() {}", handles) == null);
        Checks.Check("no default texture", SteelReflection.Insert(deferred, [0]) == null);
        Checks.Check("no missing texture", SteelReflection.Insert(forward, []) == null);
    }
}
