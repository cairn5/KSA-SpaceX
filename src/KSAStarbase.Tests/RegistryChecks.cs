using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The registry's pure folder read: the mod's own folder whatever it is called, manifest order between two mods that
// declare one part, folders with no file, and folders or files that cannot be read, none of which may throw.
internal static class RegistryChecks
{
    public static void Run()
    {
        string root = Scratch("registry");
        try
        {
            Folders(root);
        }
        finally
        {
            TowerRegistry.Reset();
            RemoveScratch(root);
        }
    }

    private static void Folders(string root)
    {
        // The live file, read from a folder named as a user might name the mod's copy.
        string renamed = Path.Combine(root, "KSAStarship (my copy)");
        Directory.CreateDirectory(renamed);
        File.WriteAllLines(Path.Combine(renamed, TowerDeclarationFile.FileName), LiveLines());
        TowerLoadReport live = TowerRegistry.LoadFrom([("KSAStarship", renamed)]);
        Check("the mod's own declaration is found in its folder whatever it is called", live.Files == 1 && live.Towers.Count == 1 && WithoutPendingStrips(live.Notes).Count == 0
            && TowerRegistry.Any && TowerRegistry.TowerOf(TowerPart) is { } found && found.Source == "KSAStarship/" + TowerDeclarationFile.FileName,
            string.Join(" | ", live.Notes));
        Check("the registry finds no tower for another part, a subpart or nothing", TowerRegistry.TowerOf("KSAStarbase_Subpart_Carriage") == null
            && TowerRegistry.TowerOf("") == null && TowerRegistry.TowerOf(null) == null);
        Check("the report counts the actuators", live.Actuators == live.Towers.Sum(t => t.Actuators.Length) && live.Actuators > 0);

        // Two mods that declare one part: the first in manifest order keeps it, and the second is a note.
        string first = Path.Combine(root, "First"), second = Path.Combine(root, "Second"), none = Path.Combine(root, "None");
        Directory.CreateDirectory(first);
        Directory.CreateDirectory(second);
        Directory.CreateDirectory(none);
        File.WriteAllLines(Path.Combine(first, TowerDeclarationFile.FileName), FixtureLines());
        File.WriteAllLines(Path.Combine(second, TowerDeclarationFile.FileName), FixtureLines());
        TowerLoadReport twice = TowerRegistry.LoadFrom([("First", first), ("Second", second), ("None", none), ("Missing", Path.Combine(root, "Missing")), ("Blank", "")]);
        Check("a part that two mods declare keeps the first", twice.Files == 2 && twice.Towers.Count == 1 && twice.Towers[0].Source == "First/" + TowerDeclarationFile.FileName
            && twice.Notes.Count == 1 && twice.Notes[0].Contains("First/" + TowerDeclarationFile.FileName + " already declares"), string.Join(" | ", twice.Notes));
        Check("the registry holds the first mod's tower", TowerRegistry.TowerOf(TowerPart)?.Source == "First/" + TowerDeclarationFile.FileName);

        TowerLoadReport empty = TowerRegistry.LoadFrom([("None", none)]);
        Check("folders with no declaration give no towers and replace the earlier ones", empty.Files == 0 && empty.Towers.Count == 0 && !TowerRegistry.Any
            && TowerRegistry.TowerOf(TowerPart) == null);

        // A folder path the system refuses, a file held open by another program, and a folder where the file should be.
        string locked = Path.Combine(root, "Locked"), odd = Path.Combine(root, "Odd");
        Directory.CreateDirectory(locked);
        Directory.CreateDirectory(Path.Combine(odd, TowerDeclarationFile.FileName));
        string lockedFile = Path.Combine(locked, TowerDeclarationFile.FileName);
        File.WriteAllLines(lockedFile, FixtureLines());
        TowerLoadReport? hard = null;
        bool threw = false;
        using (new FileStream(lockedFile, FileMode.Open, FileAccess.ReadWrite, FileShare.None))
        {
            try
            {
                hard = TowerRegistry.LoadFrom([("Bad", "a\0b"), ("Locked", locked), ("Odd", odd), ("First", first)]);
            }
            catch (Exception)
            {
                threw = true;
            }
        }
        Check("folders and files that cannot be read never make the load throw", !threw && hard != null);
        if (hard != null)
            Check("a file that cannot be read costs only its own towers, with one note", hard.Towers.Count == 1 && hard.Towers[0].Source == "First/" + TowerDeclarationFile.FileName
                && hard.Notes.Count == 1 && hard.Notes[0].Contains("Locked/" + TowerDeclarationFile.FileName + " could not be read"), string.Join(" | ", hard.Notes));

        TowerRegistry.Reset();
        Check("Reset leaves no tower", !TowerRegistry.Any && TowerRegistry.All.Count == 0);
    }
}
