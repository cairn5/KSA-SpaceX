namespace KSAStarbase;

/// <summary>Insert reflected radiance where both mesh passes still know the material and final normal.</summary>
internal static class SteelReflection
{
    private const string Deferred = "outColor[GBUFFER_COLOR_TARGET] = vec4(color, 1.0);";
    private const string Forward = "return lightColor;";

    public static string? Insert(string source, IReadOnlyList<int> handles)
    {
        if (handles.Count == 0 || handles.Any(x => x <= 0) || source.Contains("ksSteelRay")) return null;
        bool deferred = source.Contains(Deferred);
        string anchor = deferred ? Deferred : Forward;
        int at = source.IndexOf(anchor, StringComparison.Ordinal);
        if (at < 0 || at != source.LastIndexOf(anchor, StringComparison.Ordinal)) return null;
        string test = string.Join(" || ", handles.Select(h => $"drawData.pbrTextureIndex == {h}"));
        // Only the forward path opts individual meshes into KSA's local probe.
        string probe = deferred ? "true" : "(!receivesReflectionProbe || !ReflectionProbeAvailable())";
        string output = deferred ? "color" : "lightColor";
        return source.Insert(at, $$"""
            // V3 stainless. Keep KSA's sun, diffuse planet shine, atmosphere and probe lighting.
            if (({{test}}) && planetShine && metallic > 0.5 &&
                abs(global.lighting.planetRadius - 6371000.0) < 30000.0 &&
                global.lighting.atmosphereHeight > 0.0 && {{probe}})
            {
                vec3 ksSteelRay = reflect(-V, normalize(worldNormal));
                vec3 toEarth = global.lighting.planetPosition.xyz - inWorldPosition;
                float distanceM = max(length(toEarth), 1.0);
                float radius = global.lighting.planetRadius / distanceM;
                vec3 centre = toEarth / distanceM;
                // cos(apparent angular radius) is the tangent-ray threshold.
                // Scale the filter width by its sine to soften the edge in angle.
                float along = dot(ksSteelRay, centre);
                float tangent = sqrt(max(0.0, 1.0 - radius * radius));
                float edge = along - tangent;
                float spread = max(0.0001, rough * rough * radius);
                // A planet smaller than the rough reflection lobe contributes less light.
                float fill = min(1.0, radius / max(0.0001, rough * rough));
                float coverage = smoothstep(-spread, spread, edge) * fill * fill;
                float orbit = smoothstep(0.0, 1.0, atmosDistFactor(inWorldPosition));
                if (coverage * orbit > 0.0)
                {
                    // Closest visible point, clamped to the limb for the soft edge.
                    float nearHit = along - sqrt(max(0.0, along * along - tangent * tangent));
                    vec3 surface = normalize(ksSteelRay * nearHit - centre);
                    vec3 sun = normalize(global.lighting.sunPosition.xyz - global.lighting.planetPosition.xyz);
                    float noon = dot(surface, sun);
                    float daylight = max(noon, 0.0);
                    float rim = 1.0 - smoothstep(0.0, spread * 1.6, abs(edge));
                    vec3 earth = vec3(0.10, 0.24, 0.43) * daylight;
                    earth += vec3(0.09, 0.20, 0.32) * rim * smoothstep(-0.12, 0.24, noon);
                    vec3 fresnel = F_SchlickR(clamp(dot(worldNormal, V), 0.0, 1.0), sampledColor, rough);
                    {{output}} += earth * global.lighting.sunColor.rgb * fresnel
                        * (0.31831 * metallic * ao * coverage * orbit);
                }
            }

            """);
    }
}
