using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>The pad's floodlights: the declaration (mod/KSAStarbaseLights.toml) against the pad, its parse rules, and when they are on.</summary>
internal static class PadLightChecks
{
    public static void Run()
    {
        Live();
        Rules();
        OnAtNight();
    }

    private static List<PadLightSpec> Parse(string text, out List<string> notes)
    {
        var lights = new List<PadLightSpec>();
        notes = new List<string>();
        PadLightFile.Parse(text.Replace("\r", "").Split('\n'), "test.toml", lights, notes);
        return lights;
    }

    private static void Live()
    {
        List<PadLightSpec> lights = Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Live", PadLightFile.FileName)), out List<string> notes);
        Check("the live light file reads with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the live light file has four lights on the pad object", lights.Count == 4 && lights.All(l => l.ObjectId == "KSAStarbasePad_Prefab_BaseA"));
        // The masts stand at the old slab's corners: 65 m west to 55 m east, 40 m north and south of the mount's axis
        // (sb_common.SPEC flood_masts).
        Check("one light stands in each corner of the site", lights.Select(l => (East: l.Position.Y > 0, North: l.Position.Z > 0)).Distinct().Count() == 4
            && lights.All(l => l.Position.Y is > -65 and < 55 && Math.Abs(l.Position.Z) < 40
                && Math.Min(l.Position.Y + 65, 55 - l.Position.Y) < 4 && 40 - Math.Abs(l.Position.Z) < 4));
        foreach (PadLightSpec l in lights)
        {
            // The tower: 32 m west of the mount, 143 m to the roof; the stack on the mount stands to 141 m.
            foreach ((string what, double y, double top) in new[] { ("tower", -32.0, 143.0), ("stack", 0.0, 141.0) })
            {
                double worst = 0.0;
                for (double x = 0.0; x <= top; x += 1.0)
                {
                    TowerVec3 to = new(x - l.Position.X, y - l.Position.Y, -l.Position.Z);
                    worst = Math.Max(worst, Math.Acos(Math.Clamp(TowerVec3.Dot(to, l.Direction) / to.Length(), -1.0, 1.0)) * 180.0 / Math.PI);
                }
                Check($"the {l.Name} light's beam holds the whole {what}, foot to top", worst < l.OuterDeg, worst.ToString("F1"));
            }
        }
    }

    private static void Rules()
    {
        const string good = "[[light]]\nobject = \"O\"\nname = \"a\"\nposX = 1\nposY = 0\nposZ = 0\naimX = 1\naimY = 10\naimZ = 0\n";
        List<PadLightSpec> one = Parse("format = 1\n" + good, out List<string> notes);
        Check("a light with only its place and aim takes the defaults", notes.Count == 0 && one is [{ OuterDeg: 66, InnerDeg: 40, Glow: 0 }]);
        Check("it shines from its place to its aim", one.Count == 1 && Math.Abs(one[0].Direction.Y - 1.0) < 1e-12);
        Check("a second light of the same name is left out", Parse(good + good, out notes).Count == 1 && notes.Count == 1);
        Check("a newer format is not read", Parse("format = 2\n" + good, out notes).Count == 0 && notes.Count == 1);
        foreach (string bad in new[] { "outer = 95", "inner = 70", "range = \"far\"", "intensity = NaN", "aimY = 0\naimX = 1" })
            Check($"a light with '{bad.Replace("\n", ", ")}' is left out with a note", Parse(good.Replace("aimX = 1\naimY = 10\n", bad.StartsWith("aim") ? "" : "aimX = 1\naimY = 10\n") + bad, out notes).Count == 0 && notes.Count == 1);
        Check("a light with no object is left out with a note", Parse(good.Replace("object = \"O\"\n", ""), out notes).Count == 0 && notes.Count == 1);
        Check("a light with no aim is left out with a note", Parse(good.Replace("aimY = 10\n", ""), out notes).Count == 0 && notes.Count == 1);
        Check("an unknown key is noted and the light kept", Parse(good + "colour = 1\n", out notes).Count == 1 && notes.Count == 1);
    }

    private static void OnAtNight()
    {
        Check("the lights are off by day", PadLightFile.Factor(40.0, 100.0) == 0.0 && PadLightFile.Factor(PadLightFile.SunOnDeg, 100.0) == 0.0);
        Check("half on with the sun at 4 deg", Math.Abs(PadLightFile.Factor(4.0, 100.0) - 0.5) < 1e-12);
        Check("full on from sunset", PadLightFile.Factor(0.0, 100.0) == 1.0 && PadLightFile.Factor(-50.0, 100.0) == 1.0);
        Check("gone far away", PadLightFile.Factor(-50.0, PadLightFile.FadeEndM) == 0.0 && PadLightFile.Factor(-50.0, PadLightFile.FadeStartM) == 1.0);
    }
}
