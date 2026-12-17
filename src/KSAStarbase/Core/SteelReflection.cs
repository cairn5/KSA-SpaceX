namespace KSAStarbase;

/// <summary>Carry the followed vessel's cubemap flag through KSA's opaque deferred pass.</summary>
internal static class SteelReflection
{
    // The PBR target is RGBA8. KSA uses alpha bytes 0..4 for transparency and
    // highlights and 255 for ordinary pixels. Leave all special states alone.
    private const int ProbeTag = 254;
    private const string Prepass = "outColor[GBUFFER_PBR_TARGET] = vec4(rough, metallic, ao, extra);";
    private const string Ambient = "SHOW_STARS, SHOW_ATMOS, starsMultiplier";

    public static string? Insert(string source, IReadOnlyList<int> handles)
    {
        if (handles.Count == 0 || handles.Any(x => x <= 0) || source.Contains("ksSteelProbe")) return null;
        int at = Unique(source, Prepass);
        if (at < 0) return null;
        string test = string.Join(" || ", handles.Select(h => $"drawData.pbrTextureIndex == {h}"));
        return source.Insert(at, $$"""
            // ksSteelProbe: bit 13 belongs to the followed vessel outside interiors and capture views.
            if ((inStateFlags & (1u << 13u)) != 0u && extra == 1.0 && planetShine &&
                metallic > 0.5 && ({{test}}) && ReflectionProbeAvailable())
                extra = {{ProbeTag}}.0 / 255.0;

            """);
    }

    public static string? Lighting(string source)
    {
        // Select the stock probe-aware overload. It replaces the sky specular
        // term, filters by roughness and falls back to the sky if no probe is bound.
        int at = Unique(source, Ambient);
        if (at < 0 || !source.Contains("float extra = sampledPbr.a;")) return null;
        int end = at + Ambient.Length;
        if (!source.AsSpan(end).TrimStart().StartsWith(");")) return null;
        return source.Insert(end, $", int(round(extra * 255.0)) == {ProbeTag}");
    }

    private static int Unique(string source, string anchor)
    {
        int at = source.IndexOf(anchor, StringComparison.Ordinal);
        return at == source.LastIndexOf(anchor, StringComparison.Ordinal) ? at : -1;
    }
}
