// Turns model/source into the mod's asset XML with KSA's own converter, then copies the meshes and
// textures beside it. The converter names textures .ktx2, as stock ships them; the game also reads
// PNG (stb), so the XML is pointed at the PNGs as they are.
using System.Reflection;
using KSA;
using KSA.GlbImport;

string repo = FindRepo();
string source = Path.Combine(repo, "model", "source");
string mod = Path.Combine(repo, "mod");
string ksaDir = Environment.GetEnvironmentVariable("KSA_DIR") ?? @"C:\Program Files\Ahwoo\Games\Kitten Space Agency";

// The game's own dependencies (and native libraries) load from its folder.
AppDomain.CurrentDomain.AssemblyResolve += (_, e) =>
{
    string path = Path.Combine(ksaDir, new AssemblyName(e.Name).Name + ".dll");
    return File.Exists(path) ? Assembly.LoadFrom(path) : null;
};
NativeLibraryPath(ksaDir);

// Saved craft and saves: re-seat the parts on the current definitions, and set an entry attitude.
//   fit <vehicle.xml | universe.xml>     entry <universe.xml> <aoa deg>     selfcheck
if (args.Length > 0 && args[0] == "selfcheck")
    return VehicleFit.SelfCheck() ? 0 : 1;
if (args.Length > 1 && args[0] == "fit")
    return VehicleFit.SelfCheck() ? VehicleFit.Fit(args[1], Path.Combine(mod, "KSAStarshipAssets.xml")) : 1;
if (args.Length > 2 && args[0] == "entry")
    return VehicleFit.Entry(args[1], double.Parse(args[2], System.Globalization.CultureInfo.InvariantCulture));

if (args.Length > 0 && args[0] == "check")
{
    // Parse XML with the game's own serializer and report every element or attribute it would
    // silently drop. Pass stock files after "check" to compare.
    var files = args.Length > 1 ? args[1..] : new[] { Path.Combine(mod, "KSAStarshipAssets.xml"), Path.Combine(mod, "KSAStarshipGameData.xml"), Path.Combine(mod, "KSAStarshipRcsWiring.xml") };
    int unknown = 0;
    var serializer = new System.Xml.Serialization.XmlSerializer(typeof(AssetBundle), ToolXml.BuildOverrides());
    serializer.UnknownElement += (_, e) => { unknown++; Console.WriteLine($"  unknown element <{e.Element.Name}> at line {e.LineNumber} (in {e.ExpectedElements})"); };
    serializer.UnknownAttribute += (_, e) =>
    {
        if (e.Attr.Name is "Modify") return;   // the content loader's patch marker, read outside the serializer
        unknown++;
        Console.WriteLine($"  unknown attribute {e.Attr.Name}=\"{e.Attr.Value}\" at line {e.LineNumber}");
    };
    foreach (string file in files)
    {
        using var stream = File.OpenRead(file);
        var bundleIn = (AssetBundle)serializer.Deserialize(stream)!;
        Console.WriteLine($"{Path.GetFileName(file)}: {bundleIn.Assets.Count} assets");
    }
    Console.WriteLine(unknown == 0 ? "check: nothing dropped" : $"check: {unknown} dropped");
    int flapFailures = args.Length > 1 ? 0 : FlapCheck.Run(Path.Combine(mod, "KSAStarshipAssets.xml"), Path.Combine(mod, "KSAeroSurfaces.xml"));
    return unknown == 0 && flapFailures == 0 ? 0 : 1;
}

// model/KSAStarship.blend is the source: write model/source/*.glb from it first (--no-blend to skip).
string blend = Path.Combine(repo, "model", "KSAStarship.blend");
if (File.Exists(blend) && !args.Contains("--no-blend") && ExportBlend(repo, blend, source) != 0)
    return 1;

PartInputSet set = PartInputSet.FromDirectory(new DirectoryInfo(source)).Single(s => s.Stem == "KSAStarship");
Directory.CreateDirectory(Path.Combine(mod, "Meshes"));
Directory.CreateDirectory(Path.Combine(mod, "Textures"));

AssetBundle bundle = PartAssetBundler.Build("[KSAStarship] ", set, mod);
foreach (TextureReference texture in bundle.Assets.OfType<TextureReference>())
    texture.LocalPath = Path.ChangeExtension(texture.LocalPath, ".png");
string xml = Path.Combine(mod, "KSAStarshipAssets.xml");
ToolXml.Write(bundle, xml);
Console.WriteLine("  writing " + Path.GetRelativePath(repo, xml));
ConnectorOrder.Apply(xml);          // saved craft link parts by connector index: keep it fixed
RcsWiring.Write(xml, Path.Combine(mod, "KSAStarshipRcsWiring.xml"));

File.Copy(set.MeshAtlasGlb!.FullName, Path.Combine(mod, "Meshes", set.MeshAtlasGlb.Name), overwrite: true);
// Each part's own texture set replaces the converter's one atlas material (TextureSets.cs).
if (!TextureSets.Apply(repo, mod, xml))
    return 1;
Console.WriteLine($"  {bundle.Assets.Count(a => a.GetType() == typeof(PartTemplate))} parts, {bundle.Assets.OfType<SubPartTemplate>().Count()} subparts");
return 0;

// Runs Blender headless on the .blend (its last saved state) with tools/blender/export_glb.py.
// Blender is $BLENDER, else the newest under Program Files\Blender Foundation.
static int ExportBlend(string repo, string blend, string source)
{
    string? blender = Environment.GetEnvironmentVariable("BLENDER");
    if (blender == null)
    {
        string foundation = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles), "Blender Foundation");
        blender = Directory.Exists(foundation)
            ? Directory.GetDirectories(foundation).OrderBy(d => Version.TryParse(Path.GetFileName(d).Replace("Blender", "").Trim(), out var v) ? v : new Version())
                .Select(d => Path.Combine(d, "blender.exe")).LastOrDefault(File.Exists)
            : null;
    }
    if (blender == null || !File.Exists(blender))
    {
        Console.WriteLine("  Blender not found: set BLENDER to blender.exe, or pass --no-blend to bundle model/source as it is");
        return 1;
    }
    Console.WriteLine($"  exporting {Path.GetRelativePath(repo, blend)} with {blender}");
    var start = new System.Diagnostics.ProcessStartInfo(blender) { RedirectStandardOutput = true, RedirectStandardError = true };
    foreach (string arg in new[] { "-b", blend, "--python", Path.Combine(repo, "tools", "blender", "export_glb.py"), "--", source })
        start.ArgumentList.Add(arg);
    using var process = System.Diagnostics.Process.Start(start)!;
    process.ErrorDataReceived += (_, e) => { if (e.Data?.Contains("Error", StringComparison.OrdinalIgnoreCase) == true) Console.WriteLine("  " + e.Data); };
    process.BeginErrorReadLine();
    for (string? line; (line = process.StandardOutput.ReadLine()) != null;)
        if (line.StartsWith("[export]") || line.Contains("Error", StringComparison.OrdinalIgnoreCase))
            Console.WriteLine("  " + line);
    process.WaitForExit();
    if (process.ExitCode != 0)
        Console.WriteLine($"  Blender export failed (exit {process.ExitCode}); model/source may be part-written");
    return process.ExitCode;
}

static string FindRepo()
{
    for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null; d = d.Parent)
        if (File.Exists(Path.Combine(d.FullName, "model", "make_model.py")))
            return d.FullName;
    throw new DirectoryNotFoundException("Run from inside the KSAStarship checkout.");
}

static void NativeLibraryPath(string dir)
{
    string path = Environment.GetEnvironmentVariable("PATH") ?? "";
    if (!path.Contains(dir, StringComparison.OrdinalIgnoreCase))
        Environment.SetEnvironmentVariable("PATH", dir + Path.PathSeparator + path);
}
