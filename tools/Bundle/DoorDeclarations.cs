using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Xml.Linq;

/// <summary>
/// Writes mod/KSAStarshipDoors.toml, the declaration KSAStarbase.dll (src/KSAStarbase/Doors) reads to swing the
/// payload bay's doors, from model/source/KSAStarship_Doors.json (export_glb.py: the "Bay hinge" empties that
/// tools/blender/payload_bay.py builds). The exporter writes the pivot and axis in the part root's Blender frame; the
/// glTF export maps (x, y, z) to (x, z, -y), the frame of the bundled XML, so they go through the same map. The axis
/// comes with the opening sense folded in: a door opens by turning positively (right hand) about it.
///
/// Checks (each a PROBLEM, Bundle exits 1): every door's part is in the bundled XML with each of its subparts placed
/// once, the subparts carry at least one box collider between them (else the door would leave its hole closed to the
/// touch), the axis is a unit vector, and the open angle and rate are in range.
/// </summary>
internal static class DoorDeclarations
{
    public const string FileName = "KSAStarshipDoors.toml";

    public static bool Write(string jsonPath, string assetsXmlPath, string outPath)
    {
        if (!File.Exists(jsonPath))
        {
            Console.WriteLine($"  no {Path.GetFileName(jsonPath)}: export the .blend (don't pass --no-blend)");
            return false;
        }
        using var json = JsonDocument.Parse(File.ReadAllText(jsonPath));
        XElement assets = XDocument.Load(assetsXmlPath).Root!;
        var problems = new List<string>();
        var sb = new StringBuilder();
        sb.Append("# KSAStarshipDoors.toml: written by tools/Bundle from model/source/KSAStarship_Doors.json; do not edit.\n");
        sb.Append("# The doors KSAStarbase.dll swings (Mods > KSAStarship > Payload bay). One [[door]] per door:\n");
        sb.Append("#   part      full part template id\n");
        sb.Append("#   name      the door's name, unique per part; group: the doors that open together\n");
        sb.Append("#   subparts  the subparts that swing as one (comma separated), each placed once in the part\n");
        sb.Append("#   pivotX/Y/Z  a point on the hinge line, m, in KSA's part frame (+X up the ship)\n");
        sb.Append("#   axisX/Y/Z   the hinge's unit axis: the door opens turning positively (right hand) about it\n");
        sb.Append("#   open      fully open, degrees from closed; rate: degrees per second\n");
        sb.Append("format = 1\n");
        int count = 0;
        foreach (JsonElement d in json.RootElement.GetProperty("doors").EnumerateArray())
        {
            string part = d.GetProperty("part").GetString()!;
            string name = d.GetProperty("name").GetString()!;
            string group = d.TryGetProperty("group", out JsonElement g) ? g.GetString() ?? "" : "";
            string[] subparts = d.GetProperty("subparts").EnumerateArray().Select(s => s.GetString()!).ToArray();
            double[] pivot = Ksa(Vec(d.GetProperty("pivot")));
            double[] axis = Ksa(Vec(d.GetProperty("axis")));
            double open = d.GetProperty("open").GetDouble();
            double rate = d.GetProperty("rate").GetDouble();
            string where = $"door {name} of {part}";

            XElement? p = assets.Elements("Part").FirstOrDefault(e => (string?)e.Attribute("Id") == part);
            if (p == null)
                problems.Add($"{where}: no such part in the bundled XML");
            int boxes = 0;
            foreach (string sub in subparts)
            {
                int placed = p?.Element("SubParts")?.Elements("SubPart").Count(e => (string?)e.Attribute("Ref") == sub) ?? 0;
                if (p != null && placed != 1)
                    problems.Add($"{where}: subpart {sub} is placed {placed} times in the part, and one is needed");
                XElement? template = assets.Elements("SubPart").FirstOrDefault(e => (string?)e.Attribute("Id") == sub);
                boxes += template?.Descendants("Box").Count() ?? 0;
            }
            if (subparts.Length == 0)
                problems.Add($"{where}: no subparts");
            else if (boxes == 0)
                problems.Add($"{where}: its subparts carry no box collider (export_glb.py puts a ksa_on_subpart marker under its subpart)");
            double len = Math.Sqrt(axis.Sum(a => a * a));
            if (Math.Abs(len - 1.0) > 1e-3)
                problems.Add($"{where}: axis length {len:0.####}, not 1");
            if (!(open > 0.0 && open <= 180.0))
                problems.Add($"{where}: open {open} deg is outside 0-180");
            if (!(rate > 0.0 && rate <= 90.0))
                problems.Add($"{where}: rate {rate} deg/s is outside 0-90");

            sb.Append('\n').Append("[[door]]\n");
            sb.Append($"part = \"{part}\"\n");
            sb.Append($"name = \"{name}\"\n");
            sb.Append($"group = \"{group}\"\n");
            sb.Append($"subparts = \"{string.Join(",", subparts)}\"\n");
            sb.Append($"pivotX = {F(pivot[0])}\npivotY = {F(pivot[1])}\npivotZ = {F(pivot[2])}\n");
            sb.Append($"axisX = {F(axis[0])}\naxisY = {F(axis[1])}\naxisZ = {F(axis[2])}\n");
            sb.Append($"open = {F(open)}\n");
            sb.Append($"rate = {F(rate)}\n");
            Console.WriteLine($"  {part}: door {name} ({subparts.Length} subparts, {boxes} box colliders), opens {open:0} deg at {rate:0.#} deg/s");
            count++;
        }
        foreach (string problem in problems)
            Console.WriteLine("  PROBLEM " + problem);
        if (problems.Count > 0)
            return false;
        File.WriteAllText(outPath, sb.ToString(), new UTF8Encoding(false));
        Console.WriteLine($"  writing {Path.GetFileName(outPath)}: {count} doors");
        return true;
    }

    // Blender part-local -> glTF (y up) -> KSA part frame
    private static double[] Ksa(double[] v) => [v[0], v[2], -v[1]];

    private static double[] Vec(JsonElement e) => e.EnumerateArray().Select(x => x.GetDouble()).ToArray();

    private static string F(double v) => v.ToString("0.######", CultureInfo.InvariantCulture);
}
