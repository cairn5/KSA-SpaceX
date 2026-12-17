namespace KSAStarbase.Tests;

internal static class SteelChecks
{
    public static void Run()
    {
        CheckCadence();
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

    private static void CheckCadence()
    {
        static int Captures(int fps, double speed, double altitude)
        {
            ProbeCadence clock = new();
            int count = 0;
            for (int frame = 0; frame < fps * 10; ++frame)
            {
                double time = (double)frame / fps;
                if (clock.Due(time, speed * time, 0, 0, altitude, frame == 0)) count++;
            }
            return count;
        }

        foreach (int fps in new[] { 8, 24, 30, 60, 120, 144 })
        {
            int count = Captures(fps, 0, 0);
            Checks.Check($"pad capture count at {fps} fps", Math.Abs(count - 10 * Math.Min(12, fps)) <= 1, count.ToString());
        }
        int orbit = Captures(60, 7700, 200000);
        Checks.Check("orbital cadence", Math.Abs(orbit - 120) <= 1, orbit.ToString());
        Checks.Check("fast low flight updates every frame", Captures(60, 150, 100) == 600);
        Checks.Check("time warp displacement bypasses limit", Captures(60, 770000, 200000) == 600);
        ProbeCadence c = new();
        Checks.Check("first frame", c.Due(0, 0, 0, 0, 0, true));
        Checks.Check("ignore small vibration", !c.Due(.01, 0, 0, .1, 0, false));
        Checks.Check("target switch", c.Due(.02, 0, 0, 0, 0, true));
        Checks.Check("motion since last capture", c.Due(.03, 0, 1, 0, 0, false));
        Checks.Check("resume after pause", c.Due(30, 0, 1, 0, 0, false));
        Checks.Check("no catch-up burst", !c.Due(30.01, 0, 1, 0, 0, false));
    }
}
