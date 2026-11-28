using System.Text.RegularExpressions;
using System.Xml.Linq;
using KSA;
using KSA.GlbImport;

/// <summary>
/// merge: runs the game's own content pre-pass (ContentPrePass.Resolve, the step ContentLoader takes before it
/// binds any row) over the stock Core files and this mod's files, in load order, so every Modify="Patch" row of
/// the mod is merged into what it patches exactly as a game load would merge it. No game is launched and nothing
/// is written. It reports:
///   * every content error the pre-pass raises for a row the mod defines or patches (a patch whose target is
///     missing, a child it cannot place, a duplicate key ...);
///   * each merged row the mod touches, read back with the game's serializer, with every element or attribute
///     it would drop (as `check` does for the files on their own);
///   * each landmark the mod patches, as it stands after the merge (its static object and place).
/// With no files named it takes every asset file of mod/mod.toml, commented-out lines too, so the mod is checked
/// with everything switched on.
/// </summary>
internal static class MergeCheck
{
    private const string Core = "Core";
    private const string Mod = "KSAStarship";

    public static int Run(string ksaDir, string modDir, IReadOnlyList<string> named)
    {
        string coreDir = Path.Combine(ksaDir, "Content", Core);
        List<string> coreFiles = AssetFiles(Path.Combine(coreDir, "mod.toml"), includeCommented: false)
            .Select(f => Path.Combine(coreDir, f)).ToList();
        // A file named on its own is in mod/; a path is taken as it is.
        List<string> modFiles = named.Count > 0
            ? named.Select(f => Path.GetFileName(f) != f ?Path.GetFullPath(f) : Path.Combine(modDir, f)).ToList()
            : AssetFiles(Path.Combine(modDir, "mod.toml"), includeCommented: true).Select(f => Path.Combine(modDir, f)).ToList();

        var rows = new List<XElement>();
        int missing = Load(rows, Core, 0, coreFiles) + Load(rows, Mod, 1, modFiles);
        if (missing > 0)
            return 1;

        // What the mod touches: (tag, id) of every row in its files, and the landmark keys it patches.
        var touched = new HashSet<(string, string)>();
        var landmarks = new HashSet<string>(StringComparer.Ordinal);
        foreach (XElement row in rows.Where(r => (string?)r.Attribute(ContentStamps.MOD) == Mod))
        {
            touched.Add((row.Name.LocalName, (string?)row.Attribute("Id") ?? ""));
            foreach (XElement landmark in row.Descendants("Landmark"))
                if (landmark.Attribute("Key") is { } key)
                    landmarks.Add(key.Value);
        }

        var errors = new ContentErrors();
        List<FlatRow> flats = ContentPrePass.Resolve(rows, errors);
        int problems = 0;
        for (int i = 0; i < errors.Count; i++)
        {
            ContentError e = errors[i];
            if (e.Mod != Mod && !touched.Contains((e.Tag, e.Id)))
                continue;
            problems++;
            Console.WriteLine($"  PROBLEM {e.Kind}: <{e.Tag} Id=\"{e.Id}\"> in {e.Mod}/{e.File}, at <{e.ParentElement}>: {e.Detail}");
        }

        List<FlatRow> mine = flats.Where(f => touched.Contains((f.Tag, f.Id))).ToList();
        foreach ((string tag, string id) in touched)
            if (!mine.Any(f => f.Tag == tag && f.Id == id))
            {
                problems++;
                Console.WriteLine($"  PROBLEM <{tag} Id=\"{id}\"> is not among the merged rows (removed, abstract or failed)");
            }

        // The merged rows, read as the game reads them.
        var bundle = new XDocument(new XElement("Assets", mine.Select(f => new XElement(f.Row))));
        int dropped = 0;
        var serializer = new System.Xml.Serialization.XmlSerializer(typeof(AssetBundle), ToolXml.BuildOverrides());
        serializer.UnknownElement += (_, e) => { dropped++; Console.WriteLine($"  PROBLEM merged rows: the game drops <{e.Element.Name}> (in {e.ExpectedElements})"); };
        serializer.UnknownAttribute += (_, e) => { dropped++; Console.WriteLine($"  PROBLEM merged rows: the game drops {e.Attr.Name}=\"{e.Attr.Value}\""); };
        try
        {
            using var reader = bundle.CreateReader();
            var read = (AssetBundle)serializer.Deserialize(reader)!;
            Console.WriteLine($"merge: {mine.Count} merged rows of the mod read back as {read.Assets.Count} assets");
        }
        catch (Exception ex)
        {
            problems++;
            Console.WriteLine($"  PROBLEM the merged rows cannot be read: {ex.GetBaseException().Message}");
        }
        problems += dropped;

        foreach (FlatRow f in mine.Where(f => f.ContributingFiles.Length > 0))
            Console.WriteLine($"  {f.Tag} {f.Id}: defined in {f.File}, patched by {string.Join(", ", f.ContributingFiles)}");

        foreach (string key in landmarks)
        {
            XElement[] found = mine.SelectMany(f => f.Row.Descendants("Landmark")).Where(l => (string?)l.Attribute("Key") == key).ToArray();
            if (found.Length != 1)
            {
                problems++;
                Console.WriteLine($"  PROBLEM landmark '{key}': {found.Length} after the merge, not 1");
                continue;
            }
            XElement l = found[0];
            string[] statics = l.Elements("StaticObject").Select(s => (string?)s.Attribute("Ref") ?? "?").ToArray();
            Console.WriteLine($"  landmark '{key}': lat {l.Element("Latitude")?.Attribute("Degrees")?.Value}, lon {l.Element("Longitude")?.Attribute("Degrees")?.Value}, "
                + $"IsLaunchPad {l.Attribute("IsLaunchPad")?.Value ?? "-"}, static object {string.Join(" + ", statics)}");
            if (statics.Length != 1)
            {
                problems++;
                Console.WriteLine($"  PROBLEM landmark '{key}' has {statics.Length} static objects, not 1");
            }
        }

        Console.WriteLine(problems == 0 ? "merge: every patch of the mod merges cleanly" : $"merge: {problems} problem(s)");
        return problems == 0 ? 0 : 1;
    }

    // Each row stamped as ContentLoader stamps it (mod, mod index, file, file index, row index), then detached.
    private static int Load(List<XElement> rows, string mod, int modIndex, List<string> files)
    {
        int missing = 0;
        for (int i = 0; i < files.Count; i++)
        {
            string path = files[i];
            if (!File.Exists(path))
            {
                missing++;
                Console.WriteLine($"  PROBLEM {mod}: no file {path}");
                continue;
            }
            XElement root = XDocument.Load(path).Root!;
            List<XElement> items = root.Elements().ToList();
            for (int j = 0; j < items.Count; j++)
            {
                XElement row = items[j];
                row.Remove();
                ContentStamps.Stamp(row, mod, modIndex, Path.GetFileName(path), i, j);
                rows.Add(row);
            }
        }
        return missing;
    }

    // The "assets = [ ... ]" list of a mod.toml, in order. includeCommented also takes `# "File.xml",` lines.
    private static List<string> AssetFiles(string modToml, bool includeCommented)
    {
        var files = new List<string>();
        bool inList = false;
        foreach (string raw in File.ReadLines(modToml))
        {
            string line = raw.Trim();
            if (!inList)
            {
                inList = Regex.IsMatch(line, @"^assets\s*=\s*\[");
                continue;
            }
            if (line.StartsWith(']'))
                break;
            Match m = Regex.Match(line, includeCommented ? @"^(?:#\s*)?""([^""]+\.xml)""" : @"^""([^""]+\.xml)""");
            if (m.Success)
                files.Add(m.Groups[1].Value);
        }
        return files;
    }
}
