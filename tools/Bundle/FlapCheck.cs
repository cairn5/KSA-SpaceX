using System.Globalization;
using System.Xml.Linq;
using Brutal.Numerics;
using KSA;

/// <summary>
/// KSAero moves the surfaces mod/KSAeroSurfaces.xml lists (KSAero's SurfaceCatalog reads it in the
/// game), so that file and the parts must agree:
///  - every flap subpart in the assets (the flap and its heat shield) is listed, and every listed
///    subpart exists with one box collider (the flying shape KSAero finds and turns), or with none
///    (a look-only subpart, such as a flap's heat shield, that turns with it);
///  - each listed flap's box lies as its entry says KSAero will hinge it: one end on the hinge line
///    (part Z through the origin), its span (local X) out along the flap at the entry's rest fold
///    from tucked (towards part +Y), its chord (local Y) along the hinge, and thin through the plate.
/// Composed with KSA's own Euler convention, as the game reads the XML. How much of each box stock
/// aero meshes is KSAero.Tests' job (AeroCheck.StarshipCoverage).
/// </summary>
internal static class FlapCheck
{
    public static int Run(string assetsXml, string surfacesXml)
    {
        if (!File.Exists(surfacesXml))
        {
            Console.WriteLine($"flaps: {surfacesXml} not found");
            return 1;
        }
        XElement assets = XDocument.Load(assetsXml).Root!;
        XElement surfaces = XDocument.Load(surfacesXml).Root!;
        int failures = 0;
        void Fail(string what)
        {
            failures++;
            Console.WriteLine($"flaps: {what}");
        }
        // The flap shapes' measurements, from the export (tools/blender/flap_fit.py).
        string modDir = Path.GetDirectoryName(Path.GetFullPath(assetsXml))!;
        string measuredPath = Path.Combine(modDir, "..", "model", "source", "KSAStarship_Flaps.json");
        System.Text.Json.JsonElement? measured = null;
        if (File.Exists(measuredPath))
        {
            measured = System.Text.Json.JsonDocument.Parse(File.ReadAllText(measuredPath)).RootElement;
            if (measured.Value.TryGetProperty("Aft", out var aft))
                AftTrailingEdgeOffset = aft.GetProperty("trailing_edge_behind_hinge_m").GetDouble();
        }
        else
            Fail($"no {measuredPath}: export the .blend (tools/Bundle without --no-blend)");

        var listed = new Dictionary<string, XElement>(StringComparer.Ordinal);
        foreach (XElement entry in surfaces.Elements())
            foreach (XElement s in entry.Elements("Subpart"))
                listed[(string)s.Attribute("Id")!] = entry;

        var subparts = assets.Elements("SubPart").ToDictionary(e => (string)e.Attribute("Id")!, StringComparer.Ordinal);
        foreach (string id in subparts.Keys.Where(id => id.Contains("Flap", StringComparison.Ordinal) && !listed.ContainsKey(id)))
            Fail($"{id} is a flap in the assets but not listed in KSAeroSurfaces.xml, so KSAero will not move it");

        foreach ((string id, XElement entry) in listed)
        {
            if (!subparts.ContainsKey(id))
            {
                Fail($"{id} is listed in KSAeroSurfaces.xml but is no subpart of KSAStarship's");
                continue;
            }
            if (entry.Name.LocalName != "Flap")
            {
                Console.WriteLine($"flaps: {id} is a <{entry.Name.LocalName}>; only flaps are checked here");
                continue;
            }
            if (!subparts[id].Descendants("Collider").Any())
            {
                Console.WriteLine($"flaps: {id} is look-only (no collider) and turns with its entry");
                continue;
            }
            Box? found = BoxOf(assets, id);
            if (found is not { } box)
            {
                Fail($"{id} has no single box collider for KSAero to turn");
                continue;
            }
            double rest = Num(entry, "RestFoldDeg", 60.0) * Math.PI / 180.0;
            var span = new double3(-Math.Sin(rest), Math.Cos(rest), 0.0);
            bool axes = SameLine(box.X, span) && SameLine(box.Y, double3.UnitZ);
            double3 endA = box.Centre + box.X * (0.5 * box.Size.X), endB = box.Centre - box.X * (0.5 * box.Size.X);
            double rootOff = Math.Min(Math.Sqrt(endA.X * endA.X + endA.Y * endA.Y), Math.Sqrt(endB.X * endB.X + endB.Y * endB.Y));
            bool root = rootOff < 1e-3, thin = box.Size.Z <= 0.05;
            if (axes && root && thin)
                Console.WriteLine($"flaps: {id} lies as KSAero will hinge it: box {S(box.Size)} m, built {rest * 180 / Math.PI:F0} deg out");
            else
                Fail($"{id} DOES NOT lie as KSAero will hinge it (axes {(axes ? "right" : "wrong")}, root {rootOff:F4} m off the hinge, {box.Size.Z} m thick)");
        }
        failures += HardPoints(assets, Fail);
        if (measured is { } m)
            failures += Masses(m, Path.Combine(modDir, "KSAStarshipGameData.xml"), Fail);
        return failures;
    }

    /// <summary>
    /// Each flap part's InertMasses in KSAStarshipGameData.xml (by hand) should be what the export
    /// measured from its shape: mass by planform area, at the planform's centroid at rest.
    /// </summary>
    private static int Masses(System.Text.Json.JsonElement measured, string gameDataXml, Action<string> fail)
    {
        int failures = 0;
        XElement data = XDocument.Load(gameDataXml).Root!;
        foreach (System.Text.Json.JsonProperty kind in measured.EnumerateObject())
            foreach (string side in new[] { "Port", "Starboard" })
            {
                string id = $"KSAStarship_Prefab_Flap{kind.Name}{side}A";
                XElement? mass = data.Elements("Part").SingleOrDefault(p => (string?)p.Attribute("Id") == id)?.Descendants("SolidCuboidMass").SingleOrDefault();
                var want = kind.Value.GetProperty("inert_mass_part_frame").GetProperty(side);
                double wantKg = kind.Value.GetProperty("mass_kg").GetDouble();
                double3 wantAt = new(want.GetProperty("location_asmb")[0].GetDouble(), want.GetProperty("location_asmb")[1].GetDouble(), want.GetProperty("location_asmb")[2].GetDouble());
                if (mass == null)
                {
                    failures++;
                    fail($"{id} has no SolidCuboidMass in KSAStarshipGameData.xml");
                    continue;
                }
                double kg = Num(mass.Element("Mass")!, "Kg", 0);
                double3 at = Vec(mass.Element("LocationAsmb"));
                double off = (at - wantAt).Length();
                if (Math.Abs(kg - wantKg) <= 0.02 * wantKg && off <= 0.05)
                    Console.WriteLine($"flaps: {id} mass {kg:F0} kg at the planform's centroid, as measured");
                else
                {
                    failures++;
                    fail($"{id} mass {kg:F0} kg at {S(at)} m, but its shape says {wantKg:F0} kg at {S(wantAt)} m (KSAStarshipGameData.xml)");
                }
            }
        return failures;
    }

    /// <summary>
    /// Each flap attaches at its own hard point: the flap part's _connectorRoot (at its origin, the
    /// hinge) mates _connectorFlap{Aft,Forward}{Port,Starboard} on the body or nose. The editor turns
    /// a mated part's connector to the other's turned half a turn about the other's Z
    /// (VehicleEditor.ComputeMatedConnectorRotation), so the flap's frame in the hull's is that
    /// turn of the hard point's. With the ship belly (+Z) down and nose (+X) forward, as KSA's helm
    /// and AFC take a belly, a seated flap must lean leeward (its +Y up, -Z), put its swept leading
    /// edge (at part Z times -1 for port, +1 for starboard) towards the nose, sit on its own side
    /// (port -Y, starboard +Y), and an aft flap's trailing edge must not hang below the base.
    /// </summary>
    private static int HardPoints(XElement assets, Action<string> fail)
    {
        int failures = 0;
        void Fail(string what)
        {
            failures++;
            fail(what);
        }
        foreach ((string hull, string kind, double teBase) in new[] { ("BodyA", "Aft", -16.5), ("NoseA", "Forward", double.NaN) })
        {
            XElement? part = assets.Elements("Part").SingleOrDefault(p => (string?)p.Attribute("Id") == $"KSAStarship_Prefab_{hull}");
            foreach ((string side, double sign) in new[] { ("Port", -1.0), ("Starboard", 1.0) })
            {
                string key = $"_connectorFlap{kind}{side}";
                XElement? c = part?.Element("Connectors")?.Elements("Connector").SingleOrDefault(e => (string?)e.Attribute("Key") == key);
                XElement? flap = assets.Elements("Part").SingleOrDefault(p => (string?)p.Attribute("Id") == $"KSAStarship_Prefab_Flap{kind}{side}A");
                if (c == null || flap == null || flap.Element("Connectors")?.Elements("Connector").Any(e => (string?)e.Attribute("Key") == "_connectorRoot") != true)
                {
                    Fail($"{hull} has no {key}, or Flap{kind}{side} no _connectorRoot to mate it");
                    continue;
                }
                double3 pos = Vec(c.Element("Transform")?.Element("Position"));
                doubleQuat cr = QuaternionEx.CreateFromXyzRadians(Vec(c.Element("Transform")?.Element("Rotation")));
                doubleQuat mated = doubleQuat.Concatenate(cr, doubleQuat.CreateFromAxisAngle(double3.UnitZ.Transform(cr), Math.PI));
                double3 fx = double3.UnitX.Transform(mated), fy = double3.UnitY.Transform(mated), fz = double3.UnitZ.Transform(mated);
                double3 leadingEdge = fz * sign;
                bool leeward = fy.Z < -0.99, nose = leadingEdge.X > 0.9, ownSide = Math.Sign(pos.Y) == (side == "Port" ? -1 : 1);
                bool inward = fx.Y * Math.Sign(pos.Y) < -0.9;      // the flap's root faces into the hull
                string at = "";
                bool te = true;
                if (!double.IsNaN(teBase))
                {
                    // The trailing edge lies AftTrailingEdgeOffset behind the hinge, the other way from the leading edge.
                    double teX = pos.X + fz.X * sign * -AftTrailingEdgeOffset;
                    te = teX > teBase - 1e-3;           // not hanging below the base
                    at = $", trailing edge {teX - teBase:F2} m above the base";
                }
                if (leeward && nose && ownSide && inward && te)
                    Console.WriteLine($"flaps: {key} seats Flap{kind}{side} leaning leeward, leading edge forward{at}");
                else
                    Fail($"{key} seats Flap{kind}{side} wrongly (leeward {leeward}, leading edge forward {nose}, own side {ownSide}, root facing in {inward}{at})");
            }
        }
        return failures;
    }

    /// <summary>The aft flap's trailing edge behind its hinge, m, as the export measured the shape (model/source/KSAStarship_Flaps.json).</summary>
    private static double AftTrailingEdgeOffset = double.NaN;

    private readonly record struct Box(double3 Centre, double3 Size, double3 X, double3 Y, double3 Z);

    /// <summary>The subpart's one box collider in the part frame of the part that places it, or null.</summary>
    private static Box? BoxOf(XElement root, string subpartId)
    {
        XElement sub = root.Elements("SubPart").Single(e => (string?)e.Attribute("Id") == subpartId);
        var boxes = sub.Descendants("Box").ToList();
        XElement? placed = root.Elements("Part").SelectMany(p => p.Element("SubParts")?.Elements("SubPart") ?? [])
            .FirstOrDefault(s => (string?)s.Attribute("Ref") == subpartId);
        if (boxes.Count != 1 || placed == null)
            return null;
        XElement box = boxes[0];
        XElement? tf = placed.Element("Transform");
        double3 subPos = Vec(tf?.Element("Position"));
        doubleQuat subRot = QuaternionEx.CreateFromXyzRadians(Vec(tf?.Element("Rotation")));
        doubleQuat boxRot = QuaternionEx.CreateFromXyzRadians(Vec(box.Element("Collider2Asmb")));
        doubleQuat rot = doubleQuat.Concatenate(boxRot, subRot);
        double3 centre = subPos + Vec(box.Element("LocationAsmb")).Transform(subRot);
        double3 size = new(M(box.Element("LengthX")), M(box.Element("LengthY")), M(box.Element("LengthZ")));
        return new Box(centre, size, double3.UnitX.Transform(rot), double3.UnitY.Transform(rot), double3.UnitZ.Transform(rot));
    }

    private static double Num(XElement e, string name, double fallback) =>
        e.Attribute(name) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : fallback;

    private static double Attr(XElement? e, string name) =>
        e?.Attribute(name) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;

    private static double3 Vec(XElement? e) => new(Attr(e, "X"), Attr(e, "Y"), Attr(e, "Z"));

    private static double M(XElement? e) => Attr(e, "M");

    private static double Len(double3 v) => Math.Sqrt(v.X * v.X + v.Y * v.Y + v.Z * v.Z);

    private static bool SameLine(double3 a, double3 b) => Len(a - b) < 1e-3 || Len(a + b) < 1e-3;

    private static string S(double3 v) => FormattableString.Invariant($"({v.X:F4}, {v.Y:F4}, {v.Z:F4})");
}
