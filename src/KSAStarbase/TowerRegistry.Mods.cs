using Brutal.Logging;
using KSA;

namespace KSAStarbase;

// The game half of the registry: which folders to read, the log lines, and the part tree tests.
internal static partial class TowerRegistry
{
    /// <summary>
    /// Reads the declarations of the enabled mods the game loaded, in manifest order, and logs one line per note and
    /// a summary. StarMap raises the all-mods-loaded hook after ModLibrary.LoadAll, so ModLibrary.Find gives each mod
    /// with the folder it was read from.
    /// </summary>
    internal static void LoadFromMods()
    {
        var folders = new List<(string ModId, string Folder)>();
        ModManifest? manifest = ModLibrary.Manifest;
        if (manifest != null)
        {
            foreach (ModEntry entry in manifest.Mods)
            {
                if (entry.Enabled && !string.IsNullOrEmpty(entry.Id) && ModLibrary.Find(entry.Id) is { DirectoryPath.Length: > 0 } mod)
                    folders.Add((entry.Id, mod.DirectoryPath));
            }
        }
        TowerLoadReport report = LoadFrom(folders);
        foreach (string note in report.Notes)
            DefaultCategory.Log.Warning("[KSAStarbase] " + note);
        if (report.Files == 0)
            DefaultCategory.Log.Info($"[KSAStarbase] No enabled mod has a {TowerDeclarationFile.FileName}: no launch towers to move.");
        else
            DefaultCategory.Log.Info($"[KSAStarbase] {report.Towers.Count} launch tower(s) with {report.Actuators} actuator(s) and {report.Sites.Count} site part(s) read from {report.Files} file(s).");
    }

    /// <summary>Whether <paramref name="tree"/> holds a declared tower part. Full parts only: tree.Parts holds subparts too, which AeroMeshSource.Gather skips the same way.</summary>
    internal static bool HoldsTower(PartTree? tree)
    {
        if (tree == null || !Any)
            return false;
        foreach (Part part in tree.Parts)
            if (!part.IsSubPart && TowerOf(part.Template.Id) != null)
                return true;
        return false;
    }

    /// <summary>Whether <paramref name="tree"/> holds a declared tower or site part (full parts only).</summary>
    internal static bool HoldsSitePart(PartTree? tree)
    {
        if (tree == null || !AnySitePart)
            return false;
        foreach (Part part in tree.Parts)
            if (!part.IsSubPart && IsSitePart(part.Template.Id))
                return true;
        return false;
    }

    /// <summary>
    /// Whether every full part of <paramref name="tree"/> is a declared tower or site part, and there is at least one:
    /// the site vehicle (mount and tower) with nothing on it, or a tower on its own.
    /// </summary>
    internal static bool OnlySiteParts(PartTree? tree)
    {
        if (tree == null || !AnySitePart)
            return false;
        bool any = false;
        foreach (Part part in tree.Parts)
        {
            if (part.IsSubPart)
                continue;
            if (!IsSitePart(part.Template.Id))
                return false;
            any = true;
        }
        return any;
    }

    /// <summary>Whether every full part of <paramref name="tree"/> is a declared tower part, and there is at least one.</summary>
    internal static bool OnlyTowers(PartTree? tree)
    {
        if (tree == null || !Any)
            return false;
        bool any = false;
        foreach (Part part in tree.Parts)
        {
            if (part.IsSubPart)
                continue;
            if (TowerOf(part.Template.Id) == null)
                return false;
            any = true;
        }
        return any;
    }
}
