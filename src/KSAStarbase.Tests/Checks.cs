namespace KSAStarbase.Tests;

/// <summary>The check counter and the helpers the check classes share.</summary>
internal static class Checks
{
    public const string TowerPart = "KSAStarbase_Prefab_TowerA";

    public static int Count;
    public static int Failures;

    public static void Check(string name, bool ok, string detail = "")
    {
        Count++;
        if (ok)
            return;
        Failures++;
        Console.WriteLine("FAIL " + name + (detail.Length > 0 ? ": " + detail : ""));
    }

    /// <summary>The copy of the declaration that the exact-value checks read.</summary>
    public static string[] FixtureLines()
        => File.ReadAllLines(Path.Combine(AppContext.BaseDirectory, "Fixtures", TowerDeclarationFile.FileName));

    /// <summary>The mod's own declaration as it is now, for the checks that hold whatever its numbers are.</summary>
    public static string[] LiveLines()
        => File.ReadAllLines(Path.Combine(AppContext.BaseDirectory, "Live", TowerDeclarationFile.FileName));

    public static TowerSpec? ParseOne(string[] lines, string source, out List<string> notes)
    {
        var towers = new List<TowerSpec>();
        notes = new List<string>();
        TowerDeclarationFile.Parse(lines, source, towers, notes);
        return towers.Count == 1 ? towers[0] : null;
    }

    public static TowerSpec? FixtureTower(out List<string> notes)
        => ParseOne(FixtureLines(), "KSAStarship/" + TowerDeclarationFile.FileName, out notes);

    public static TowerSpec? FixtureTower() => FixtureTower(out _);

    /// <summary>Actuator values by index, from names; the rest are 0, the rest pose.</summary>
    public static double[] Values(TowerSpec tower, params (string Name, double Value)[] named)
    {
        var values = new double[tower.Actuators.Length];
        foreach ((string name, double value) in named)
            values[tower.IndexOf(name)] = value;
        return values;
    }

    public static bool Near(double a, double b, double tolerance = 1e-9) => Math.Abs(a - b) <= tolerance;

    /// <summary>
    /// The live notes less the strips' (2026-11-29): the live [[catchArms]] names its strip actuators, which come with the
    /// next Blender build and Bundle export, so until then the load notes each strip once and runs its spring with
    /// nothing to show it (CatchRegistry.Set).
    /// </summary>
    public static List<string> WithoutPendingStrips(IEnumerable<string> notes)
        => notes.Where(n => !(n.Contains("the catch strip '") && n.Contains("its spring still works"))).ToList();

    public static bool Near(TowerVec3 a, TowerVec3 b, double tolerance = 1e-9)
        => Near(a.X, b.X, tolerance) && Near(a.Y, b.Y, tolerance) && Near(a.Z, b.Z, tolerance);

    /// <summary>A scratch folder under the temp folder, removed by <see cref="RemoveScratch"/>.</summary>
    public static string Scratch(string what)
    {
        string root = Path.Combine(Path.GetTempPath(), "ksastarbase-checks-" + what + "-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(root);
        return root;
    }

    public static void RemoveScratch(string root)
    {
        try
        {
            Directory.Delete(root, true);
        }
        catch (IOException)
        {
        }
        catch (UnauthorizedAccessException)
        {
        }
    }
}
