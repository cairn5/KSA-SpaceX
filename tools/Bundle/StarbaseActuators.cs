using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Xml.Linq;

/// Writes mod/KSAStarbaseTowers.toml, the declaration KSAStarbase.dll (src/KSAStarbase) reads to pose the launch tower's
/// moving subparts, from model/source/KSAStarbase_Actuators.json (export_starbase_glb.py).
///
/// The exporter writes points and axes in the part root's Blender frame. The glTF export (export_yup) maps
/// (x, y, z) to (x, z, -y), which is the frame of the bundled XML: KSA's part frame, +X up. Values in the JSON
/// are as modelled (0 = the pose the component scripts build); the prefab stands at each actuator's rest,
/// so the declaration's values are offsets from rest (0 = the pose a loaded part has).
///
/// Site parts (the launch mount: part of the site, nothing on it moves) become [[site]] tables: the part, a name,
/// the booster axis (the point at grade on the booster's axis, in the part's frame, that SEAT TOWER puts on the
/// pad landmark) and the pad.
///
/// Checks (each a PROBLEM, Bundle exits 1): every actuator's pivot is its subpart's position in the bundled
/// prefab (to 1 cm: catches a frame mistake), min &lt;= rest &lt;= max, rides names an actuator of the same part,
/// presets and interlocks name actuators; a site part is in the bundled XML, and its booster axis is under its
/// _connectorBooster (to 1 cm across the axis), and no part is both a tower and a site.
static partial class StarbaseActuators
{
    public const string FileName = "KSAStarbaseTowers.toml";

    record Act(string Part, string Subpart, string Name, string Label, string Kind, double[] Axis, double[] Pivot,
        double Min, double Max, double Rest, double Rate, double Accel, double ContactRate, double DisplayBase,
        string Unit, string? Rides, bool Returns = false);

    public static bool Write(string jsonPath, string assetsXmlPath, string modDir, string ksaDir)
    {
        if (!File.Exists(jsonPath))
        {
            Console.WriteLine($"  no {Path.GetFileName(jsonPath)}: export the .blend (don't pass --no-blend)");
            return false;
        }
        var problems = new List<string>();
        using var json = JsonDocument.Parse(File.ReadAllText(jsonPath));
        XDocument assets = XDocument.Load(assetsXmlPath);

        var acts = new List<Act>();
        foreach (JsonElement a in json.RootElement.GetProperty("actuators").EnumerateArray())
        {
            string part = a.GetProperty("part").GetString()!;
            string sub = a.GetProperty("subpart").GetString()!;
            string name = a.GetProperty("name").GetString() ?? "";
            var act = new Act(part, sub, name,
                a.TryGetProperty("label", out var l) && l.ValueKind == JsonValueKind.String ? l.GetString()! : name,
                a.GetProperty("kind").GetString()!,
                Ksa(Vec(a.GetProperty("axis"))), Ksa(Vec(a.GetProperty("pivot"))),
                a.GetProperty("min").GetDouble(), a.GetProperty("max").GetDouble(), a.GetProperty("rest").GetDouble(),
                a.GetProperty("rate").GetDouble(), a.GetProperty("accel").GetDouble(),
                a.GetProperty("contactRate").GetDouble(), a.GetProperty("displayBase").GetDouble(),
                a.GetProperty("unit").GetString()!,
                a.TryGetProperty("rides", out var r) && r.ValueKind == JsonValueKind.String ? r.GetString() : null,
                a.TryGetProperty("returns", out var back) && back.ValueKind == JsonValueKind.True);
            acts.Add(act);

            if (act.Kind is not ("translate" or "hinge"))
                problems.Add($"{name}: kind {act.Kind}");
            if (!(act.Min <= act.Rest && act.Rest <= act.Max))
                problems.Add($"{name}: rest {act.Rest} outside {act.Min}..{act.Max}");
            if (act.Rate <= 0)
                problems.Add($"{name}: rate {act.Rate}");
            double[]? at = SubpartPosition(assets, part, sub);
            if (at == null)
                problems.Add($"{name}: no subpart {sub} on part {part} in {Path.GetFileName(assetsXmlPath)}");
            else if (Dist(at, act.Pivot) > 0.01)
                problems.Add($"{name}: pivot {Fmt(act.Pivot)} is {Dist(at, act.Pivot):0.###} m from {sub}'s position {Fmt(at)}");
        }
        foreach (Act a in acts)
            if (a.Rides != null && !acts.Any(b => b.Part == a.Part && b.Name == a.Rides))
                problems.Add($"{a.Name}: rides {a.Rides}, no actuator of {a.Part}");
        foreach (var g in acts.GroupBy(a => (a.Part, a.Name)).Where(g => g.Count() > 1))
            problems.Add($"{g.Key.Part}: two actuators named {g.Key.Name}");

        var sb = new StringBuilder();
        sb.AppendLine("# KSAStarbaseTowers.toml: launch tower actuators for KSAStarbase.dll (src/KSAStarbase).");
        sb.AppendLine("# Written by KSAStarship tools/Bundle (StarbaseActuators.cs) from model/KSAStarbase.blend; edit the .blend,");
        sb.AppendLine("# not this. Frames: the full part's assembly frame (KSA +X up, metres). Actuator values are offsets from the");
        sb.AppendLine("# prefab's rest pose (0 = as loaded): metres along the axis, or degrees right-handed about it through the");
        sb.AppendLine("# pivot. The page shows displayBase + value.");
        sb.AppendLine("format = 1");

        Dictionary<(string, string), double> restOf = acts.ToDictionary(a => (a.Part, a.Name), a => a.Rest);
        foreach (JsonElement t in json.RootElement.GetProperty("towers").EnumerateArray())
        {
            string part = t.GetProperty("part").GetString()!;
            sb.AppendLine().AppendLine("[[tower]]");
            Kv(sb, "part", part);
            Kv(sb, "name", t.GetProperty("name").GetString()!);
            if (t.TryGetProperty("boosterAxis", out var ax))
            {
                double[] b = Ksa(Vec(ax));
                Kv(sb, "boosterAxisX", b[0]); Kv(sb, "boosterAxisY", b[1]); Kv(sb, "boosterAxisZ", b[2]);
            }
            if (t.TryGetProperty("pad", out var pad))
                Kv(sb, "pad", pad.GetString()!);
            if (t.TryGetProperty("padClearM", out var clear))
                Kv(sb, "padClearM", clear.GetDouble());
            if (!acts.Any(a => a.Part == part))
                problems.Add($"tower {part} has no actuators");
        }
        var catchFiles = new CatchFiles();
        var divertIdOfPad = new Dictionary<string, string>(StringComparer.Ordinal);
        if (json.RootElement.TryGetProperty("sites", out JsonElement sites))
            foreach (JsonElement t in sites.EnumerateArray())
            {
                DivertPad(catchFiles, t, ksaDir, divertIdOfPad, problems);
                string part = t.GetProperty("part").GetString()!;
                sb.AppendLine().AppendLine("[[site]]");
                Kv(sb, "part", part);
                Kv(sb, "name", t.GetProperty("name").GetString()!);
                double[] b = Ksa(Vec(t.GetProperty("boosterAxis")));
                Kv(sb, "boosterAxisX", b[0]); Kv(sb, "boosterAxisY", b[1]); Kv(sb, "boosterAxisZ", b[2]);
                Kv(sb, "pad", t.GetProperty("pad").GetString()!);
                if (json.RootElement.GetProperty("towers").EnumerateArray().Any(x => x.GetProperty("part").GetString() == part))
                    problems.Add($"site {part} is a tower too");
                if (acts.Any(a => a.Part == part))
                    problems.Add($"site {part} has actuators (a site part does not move)");
                double[]? seat = ConnectorPosition(assets, part, "_connectorBooster");
                if (!assets.Root!.Elements("Part").Any(e => (string?)e.Attribute("Id") == part))
                    problems.Add($"site {part} is no part in {Path.GetFileName(assetsXmlPath)}");
                else if (seat == null)
                    problems.Add($"site {part} has no _connectorBooster");
                else if (Math.Sqrt((seat[1] - b[1]) * (seat[1] - b[1]) + (seat[2] - b[2]) * (seat[2] - b[2])) > 0.01)
                    problems.Add($"site {part}: booster axis {Fmt(b)} is not under _connectorBooster {Fmt(seat)}");
            }
        foreach (Act a in acts)
        {
            sb.AppendLine().AppendLine("[[actuator]]");
            Kv(sb, "part", a.Part);
            Kv(sb, "name", a.Name);
            Kv(sb, "label", a.Label);
            Kv(sb, "subpart", a.Subpart);
            Kv(sb, "kind", a.Kind);
            Kv(sb, "axisX", a.Axis[0]); Kv(sb, "axisY", a.Axis[1]); Kv(sb, "axisZ", a.Axis[2]);
            Kv(sb, "pivotX", a.Pivot[0]); Kv(sb, "pivotY", a.Pivot[1]); Kv(sb, "pivotZ", a.Pivot[2]);
            if (a.Rides != null)
                Kv(sb, "rides", a.Rides);
            Kv(sb, "min", a.Min - a.Rest);
            Kv(sb, "max", a.Max - a.Rest);
            Kv(sb, "rate", a.Rate);
            Kv(sb, "accel", a.Accel);
            if (a.ContactRate > 0)
                Kv(sb, "contactRate", a.ContactRate);
            Kv(sb, "displayBase", a.DisplayBase + a.Rest);
            Kv(sb, "unit", a.Unit);
            // A catch strip goes back to rest by itself whenever nothing drives it (ActuatorSpec.Returns).
            if (a.Returns)
                sb.AppendLine("returns = true");
        }
        foreach (JsonElement t in json.RootElement.GetProperty("towers").EnumerateArray())
        {
            string part = t.GetProperty("part").GetString()!;
            if (t.TryGetProperty("interlocks", out var locks))
                foreach (JsonElement i in locks.EnumerateArray())
                {
                    string guard = i.GetProperty("guard").GetString()!, blocks = i.GetProperty("blocks").GetString()!;
                    if (!restOf.TryGetValue((part, guard), out double gRest) || !restOf.TryGetValue((part, blocks), out double bRest))
                    {
                        problems.Add($"interlock {guard}/{blocks}: no such actuator on {part}");
                        continue;
                    }
                    sb.AppendLine().AppendLine("[[interlock]]");
                    sb.AppendLine("# while the guard is not clear, the blocked actuator may not enter [from, to]; while it is inside, the");
                    sb.AppendLine("# guard may not leave clear");
                    Kv(sb, "part", part);
                    Kv(sb, "guard", guard);
                    if (i.TryGetProperty("guardClearMax", out var cmax))
                        Kv(sb, "guardClearMax", cmax.GetDouble() - gRest);
                    if (i.TryGetProperty("guardClearMin", out var cmin))
                        Kv(sb, "guardClearMin", cmin.GetDouble() - gRest);
                    Kv(sb, "blocks", blocks);
                    Kv(sb, "from", i.GetProperty("from").GetDouble() - bRest);
                    Kv(sb, "to", i.GetProperty("to").GetDouble() - bRest);
                }
            if (t.TryGetProperty("presets", out var presets))
                foreach (JsonElement p in presets.EnumerateArray())
                {
                    var values = new List<string>();
                    foreach (string pair in p.GetProperty("values").GetString()!.Split(';', StringSplitOptions.RemoveEmptyEntries))
                    {
                        string[] kv = pair.Split('=');
                        if (kv.Length != 2 || !double.TryParse(kv[1], NumberStyles.Float, CultureInfo.InvariantCulture, out double v)
                            || !restOf.TryGetValue((part, kv[0].Trim()), out double rest))
                        {
                            problems.Add($"preset {p.GetProperty("name").GetString()}: bad entry '{pair}'");
                            continue;
                        }
                        values.Add($"{kv[0].Trim()}={Num(v - rest)}");
                    }
                    sb.AppendLine().AppendLine("[[preset]]");
                    Kv(sb, "part", part);
                    Kv(sb, "name", p.GetProperty("name").GetString()!);
                    Kv(sb, "values", string.Join(";", values));
                }
        }
        // The ship catch (StarbaseCatch.cs): each tower's catch arms, then the ship's catch pins.
        bool anyCatch = false;
        foreach (JsonElement t in json.RootElement.GetProperty("towers").EnumerateArray())
        {
            anyCatch |= t.TryGetProperty("catchArms", out _);
            CatchArms(sb, catchFiles, t, t.GetProperty("part").GetString()!, acts, assets, divertIdOfPad, problems);
        }
        if (anyCatch)
            CatchPoint(sb, catchFiles, Path.Combine(modDir, "KSAStarshipAssets.xml"), problems);

        foreach (string p in problems)
            Console.WriteLine("  PROBLEM " + p);
        if (problems.Count > 0)
            return false;
        string path = Path.Combine(modDir, FileName);
        File.WriteAllText(path, sb.ToString().Replace("\r\n", "\n"), new UTF8Encoding(false));
        int siteCount = json.RootElement.TryGetProperty("sites", out JsonElement written) ? written.GetArrayLength() : 0;
        Console.WriteLine($"  writing {FileName}: {acts.Count} actuators, {siteCount} site part(s){(anyCatch ? ", catch arms and the ship's catch point" : "")}");
        WriteCatchFiles(catchFiles, modDir);
        return true;
    }

    // Blender part-local -> glTF (y up) -> KSA part frame
    static double[] Ksa(double[] v) => [v[0], v[2], -v[1]];

    static double[] Vec(JsonElement e) => e.EnumerateArray().Select(x => x.GetDouble()).ToArray();

    static double Dist(double[] a, double[] b) => Math.Sqrt(a.Zip(b, (x, y) => (x - y) * (x - y)).Sum());

    static double[]? SubpartPosition(XDocument assets, string part, string subpart)
    {
        XElement? p = assets.Root!.Elements("Part").FirstOrDefault(e => (string?)e.Attribute("Id") == part);
        XElement? s = p?.Element("SubParts")?.Elements("SubPart").FirstOrDefault(e => (string?)e.Attribute("Ref") == subpart);
        if (s == null)
            return null;
        XElement? pos = s.Element("Transform")?.Element("Position");
        double At(string k) => pos?.Attribute(k) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;
        return [At("X"), At("Y"), At("Z")];
    }

    static double[]? ConnectorPosition(XDocument assets, string part, string key)
    {
        XElement? p = assets.Root!.Elements("Part").FirstOrDefault(e => (string?)e.Attribute("Id") == part);
        XElement? c = p?.Element("Connectors")?.Elements("Connector").FirstOrDefault(e => (string?)e.Attribute("Key") == key);
        if (c == null)
            return null;
        XElement? pos = c.Element("Transform")?.Element("Position");
        double At(string k) => pos?.Attribute(k) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;
        return [At("X"), At("Y"), At("Z")];
    }

    static string Num(double v) => (Math.Round(v, 4) + 0.0).ToString("0.####", CultureInfo.InvariantCulture);   // + 0.0: no "-0"
    static string Fmt(double[] v) => "(" + string.Join(", ", v.Select(Num)) + ")";
    static void Kv(StringBuilder sb, string k, string v) => sb.AppendLine($"{k} = \"{v}\"");
    static void Kv(StringBuilder sb, string k, double v) => sb.AppendLine($"{k} = {Num(v)}");
}
