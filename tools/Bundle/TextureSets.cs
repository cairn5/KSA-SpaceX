// One texture set (Diffuse, Normal, PBR) and PbrMaterial per part instead of the converter's one atlas
// material. model/textures/KSAStarship_TextureSets.json (written by the Blender export) says which set
// each subpart draws with; the images are model/textures/KSAStarship_<set>_<Diffuse|Normal|PBR>.png
// (tools/blender/init_textures.py makes any that are missing). The game gives every PartModel its own
// material's textures (bindless), so subparts with different materials draw side by side.
// A set may also have a _TFI map (thin film: R thickness, G heat gradient, B frost gradient;
// tools/blender/frost_map.py makes the Body's): its material gets it as ThinFilm and its subparts are drawn
// as PartModelDynamic, the model the game frosts when the part's tanks are full and cold (and heat-tints).
// Sets without one stay plain PartModels: they never frost (the nose).
using System.Text.Json;
using System.Xml;
using System.Xml.Linq;

static class TextureSets
{
    // The part set: "KSAStarship" (the ship) or "KSAStarbase" (the launch tower), set by Apply.
    static string Stem = "KSAStarship";
    static readonly string[] Kinds = { "Diffuse", "Normal", "PBR" };

    // PNG by default: the game reads it with stb as linear RGBA8, as the mod's first working builds did.
    // KTX2 (Basis UASTC transcoded on load, Ktx2Textures.cs) drew the ship black in game (2026-11-25):
    // set KSASTARSHIP_KTX2=1 to try it again.
    static readonly bool UseKtx2 = Environment.GetEnvironmentVariable("KSASTARSHIP_KTX2") == "1";
    static string Ext => UseKtx2 ? ".ktx2" : ".png";

    public static string MaterialId(string set) => $"{Stem}_{set}_Material";

    /// Rewrites the assets XML's textures and materials, and copies the images into the mod.
    /// Returns false (and says why) if anything is missing.
    public static bool Apply(string repo, string mod, string xmlPath, string stem = "KSAStarship")
    {
        Stem = stem;
        string dir = Path.Combine(repo, "model", "textures");
        string manifestPath = Path.Combine(dir, Stem + "_TextureSets.json");
        if (!File.Exists(manifestPath))
        {
            Console.WriteLine($"  no {Path.GetRelativePath(repo, manifestPath)}: export the .blend (don't pass --no-blend)");
            return false;
        }
        using var json = JsonDocument.Parse(File.ReadAllText(manifestPath));
        var sets = json.RootElement.GetProperty("sets").EnumerateObject().Select(p => p.Name).OrderBy(s => s).ToList();
        var subparts = json.RootElement.GetProperty("subparts").EnumerateObject().ToDictionary(p => p.Name, p => p.Value.GetString()!);

        bool ok = true;
        foreach (string set in sets)
            foreach (string kind in Kinds)
                if (!File.Exists(Path.Combine(dir, $"{Stem}_{set}_{kind}.png")))
                {
                    Console.WriteLine($"  missing model/textures/{Stem}_{set}_{kind}.png: run tools/blender/init_textures.py");
                    ok = false;
                }
        if (!ok)
            return false;

        XDocument doc = XDocument.Load(xmlPath, LoadOptions.PreserveWhitespace);
        XElement root = doc.Root!;
        // The converter's atlas textures and its one material go.
        foreach (XElement e in root.Elements("Texture").Where(e => ((string?)e.Attribute("Id"))?.StartsWith(Stem + "_TextureAtlas_") == true).ToList())
            e.Remove();
        foreach (XElement e in root.Elements("PbrMaterial").Where(e => (string?)e.Attribute("Id") == Stem + "_Material").ToList())
            e.Remove();

        XElement anchor = root.Elements("MeshAtlas").Last();
        var added = new List<XElement>();
        var dynamicSets = sets.Where(set => File.Exists(Path.Combine(dir, $"{Stem}_{set}_TFI.png"))).ToHashSet();
        foreach (string set in sets)
        {
            foreach (string kind in KindsOf(set, dynamicSets))
                added.Add(new XElement("Texture", new XAttribute("Id", $"{Stem}_{set}_{kind}"),
                    new XAttribute("Path", $"Textures/{Stem}_{set}_{kind}{Ext}"), new XAttribute("Category", "Vessel")));
            var material = new XElement("PbrMaterial", new XAttribute("Id", MaterialId(set)),
                new XElement("Diffuse", new XAttribute("Ref", $"{Stem}_{set}_Diffuse")),
                new XElement("Normal", new XAttribute("Ref", $"{Stem}_{set}_Normal")),
                new XElement("AoRoughMetal", new XAttribute("Ref", $"{Stem}_{set}_PBR")));
            if (dynamicSets.Contains(set))
                material.Add(new XElement("ThinFilm", new XAttribute("Ref", $"{Stem}_{set}_TFI")));
            added.Add(material);
        }
        anchor.AddAfterSelf(added);

        // A gimbaled subpart (a <Gimbal> of its part names its instance) is drawn as PartModelDynamic whatever
        // its set: the game swings only that model with the gimbal (PartTreeRenderData.ApplyGimbal); a plain
        // PartModel stays still while the thrust and plume turn. Without a _TFI map it draws as a PartModel does.
        var gimbaled = new HashSet<string>();
        foreach (XElement part in root.Elements("Part"))
        {
            var refOfKey = new Dictionary<string, string>();
            foreach (XElement sub in part.Element("SubParts")?.Elements("SubPart") ?? Enumerable.Empty<XElement>())
                if ((string?)sub.Attribute("Key") is string subKey && (string?)sub.Attribute("Ref") is string subRef)
                    refOfKey[subKey] = subRef;
            foreach (XElement gimbal in part.Element("Gimbals")?.Elements("Gimbal") ?? Enumerable.Empty<XElement>())
                if ((string?)gimbal.Element("SubPart")?.Attribute("KeyRef") is string keyRef && refOfKey.TryGetValue(keyRef, out string? gimbaledId))
                    gimbaled.Add(gimbaledId);
        }

        // vehicle parts' SubParts and static objects' StaticSubObjects alike
        foreach (XElement subpart in root.Elements().Where(e => e.Name == "SubPart" || e.Name == "StaticSubObject"))
        {
            string id = (string)subpart.Attribute("Id")!;
            foreach (XElement material in subpart.Descendants("PartModel").Elements("Material").ToList())
            {
                if (!subparts.TryGetValue(id, out string? set))
                {
                    Console.WriteLine($"  {id} has no texture set in {Path.GetFileName(manifestPath)}");
                    ok = false;
                    continue;
                }
                material.SetAttributeValue("Ref", MaterialId(set));
                if (dynamicSets.Contains(set) || gimbaled.Contains(id))
                    material.Parent!.Name = "PartModelDynamic";     // frosts and heat-tints in game; swings with a gimbal
            }
        }
        if (!ok)
            return false;

        var settings = new XmlWriterSettings { Indent = true, IndentChars = "  ", Encoding = new System.Text.UTF8Encoding(false) };
        // Re-indent from scratch (the inserted elements have no whitespace of their own).
        XDocument clean = XDocument.Parse(doc.ToString(SaveOptions.DisableFormatting));
        clean.Declaration = new XDeclaration("1.0", "utf-8", null);
        using (var writer = XmlWriter.Create(xmlPath, settings))
            clean.Save(writer);

        // The images go into the mod as PNG (copied when newer), or as KTX2 (Ktx2Textures.cs, re-encoded
        // only when the PNG is newer) with KSASTARSHIP_KTX2=1.
        string textures = Path.Combine(mod, "Textures");
        var wanted = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        int encoded = 0;
        foreach (string set in sets)
            foreach (string kind in KindsOf(set, dynamicSets))
            {
                string name = $"{Stem}_{set}_{kind}";
                string png = Path.Combine(dir, name + ".png");
                if (!UseKtx2)
                {
                    string dst = Path.Combine(textures, name + ".png");
                    wanted.Add(name + ".png");
                    if (!File.Exists(dst) || File.GetLastWriteTimeUtc(dst) < File.GetLastWriteTimeUtc(png))
                    {
                        File.Copy(png, dst, true);
                        encoded++;
                    }
                    continue;
                }
                string ktx = Path.Combine(textures, name + ".ktx2");
                var texKind = kind == "Normal" ? Ktx2Textures.Kind.Normal : Ktx2Textures.Kind.Colour;
                wanted.Add(name + ".ktx2");
                wanted.Add(name + ".toml");
                if (Ktx2Textures.Encode(png, ktx, texKind))
                {
                    encoded++;
                    Console.WriteLine($"  encoded {name}.ktx2: {Ktx2Textures.Verify(ktx, png, texKind)}");
                }
            }
        foreach (string stale in Directory.GetFiles(textures, Stem + "_*").Where(f => !wanted.Contains(Path.GetFileName(f))))
            File.Delete(stale);
        Console.WriteLine($"  {sets.Count} texture sets as {Ext} ({encoded} images {(UseKtx2 ? "encoded" : "copied")}): {string.Join(", ", sets)}");
        if (dynamicSets.Count > 0)
            Console.WriteLine($"  with a thin-film map, drawn as PartModelDynamic (frost): {string.Join(", ", dynamicSets.OrderBy(s => s))}");
        return true;
    }

    static IEnumerable<string> KindsOf(string set, HashSet<string> dynamicSets) =>
        dynamicSets.Contains(set) ? Kinds.Append("TFI") : Kinds;
}
