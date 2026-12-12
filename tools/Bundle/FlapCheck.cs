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
/// Super Heavy's grid fin (a KSAero &lt;Fin&gt;) is checked on its own (GridFin): its plate, faked larger than the
/// lattice, seated on the tank's three hard points.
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
                Console.WriteLine($"flaps: {id} is a <{entry.Name.LocalName}>; " + (id == "KSAStarship_Subpart_GridFin" ? "its plate is checked as the grid fin, below" : "only flaps are checked here"));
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
        failures += GridFin(assets, Path.Combine(modDir, "KSAStarshipGameData.xml"), Fail);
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
        foreach ((string hull, string kind, double teBase) in new[] { ("BodyA", "Aft", -16.5), ("NoseA", "Forward", double.NaN), ("NoseBayA", "Forward", double.NaN) })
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

    /// <summary>The grid fin plate's lower edge under its hinge, m: the lattice's own bottom (half its 0.6 m depth), where the catch pins' underside is: the fins are the pins (2026-12-12; it was 1.0, 0.53 m under the pins).</summary>
    internal const double GridFinLowerEdgeM = 0.3;

    /// <summary>The least gap, m, between the grid fin plate's root edge and the 9 m skin.</summary>
    internal const double GridFinRootGapM = 0.2;

    /// <summary>
    /// Super Heavy's grid fin flies as the box collider in KSAStarshipGameData.xml (KSAero's &lt;Fin&gt;), faked larger than the
    /// lattice, to its effective area; KSA has no aero-only collider, so the box is also what touches. Seated on each of the
    /// tank's hard points as the editor mates it (as the flaps above), the box must be thin with its normal round the hull,
    /// its root GridFinRootGapM off the skin, its tip within the reach the tower's arms clear (BoosterFinReachM), its lower
    /// edge GridFinLowerEdgeM under the hinge (only the area above it is faked) and its top under the hot stage ring.
    /// </summary>
    private static int GridFin(XElement assets, string gameDataXml, Action<string> fail)
    {
        int failures = 0;
        void Fail(string what)
        {
            failures++;
            fail(what);
        }
        XElement? box = XDocument.Load(gameDataXml).Root!.Elements("SubPart")
            .SingleOrDefault(e => (string?)e.Attribute("Id") == "KSAStarship_Subpart_GridFin")?.Descendants("Box").SingleOrDefault();
        XElement? tank = assets.Elements("Part").SingleOrDefault(p => (string?)p.Attribute("Id") == "KSAStarship_Prefab_BoosterTankA");
        if (box == null || tank == null)
        {
            Fail("grid fin: no single box collider on KSAStarship_Subpart_GridFin in KSAStarshipGameData.xml, or no booster tank");
            return failures;
        }
        double3 loc = Vec(box.Element("LocationAsmb"));
        doubleQuat rot = QuaternionEx.CreateFromXyzRadians(Vec(box.Element("Collider2Asmb")));
        double3 size = new(M(box.Element("LengthX")), M(box.Element("LengthY")), M(box.Element("LengthZ")));
        double3 bx = double3.UnitX.Transform(rot), by = double3.UnitY.Transform(rot), bz = double3.UnitZ.Transform(rot);
        const double skin = 4.5;
        foreach (string key in new[] { "_connectorGridFinA", "_connectorGridFinB", "_connectorGridFinC" })
        {
            XElement? c = tank.Element("Connectors")?.Elements("Connector").SingleOrDefault(e => (string?)e.Attribute("Key") == key);
            if (c == null)
            {
                Fail($"grid fin: the booster tank has no {key}");
                continue;
            }
            double3 pos = Vec(c.Element("Transform")?.Element("Position"));
            doubleQuat cr = QuaternionEx.CreateFromXyzRadians(Vec(c.Element("Transform")?.Element("Rotation")));
            doubleQuat mated = doubleQuat.Concatenate(cr, doubleQuat.CreateFromAxisAngle(double3.UnitZ.Transform(cr), Math.PI));
            double lowX = double.MaxValue, highX = double.MinValue, inner = double.MaxValue, outer = 0.0;
            foreach (double i in new[] { -0.5, 0.5 })
                foreach (double j in new[] { -0.5, 0.5 })
                    foreach (double k in new[] { -0.5, 0.5 })
                    {
                        double3 p = pos + (loc + bx * (i * size.X) + by * (j * size.Y) + bz * (k * size.Z)).Transform(mated);
                        double r = Math.Sqrt(p.Y * p.Y + p.Z * p.Z);
                        lowX = Math.Min(lowX, p.X);
                        highX = Math.Max(highX, p.X);
                        inner = Math.Min(inner, r);
                        outer = Math.Max(outer, r);
                    }
            double3 normal = by.Transform(mated);
            double3 radial = new(0.0, pos.Y, pos.Z);
            bool thin = size.Y <= 0.05 && Math.Abs(normal.X) < 1e-3 && Math.Abs(double3.Dot(normal, radial)) < 1e-3 * Len(radial);
            double below = pos.X - lowX, above = highX - pos.X, ringGap = StarbaseActuators.BoosterTankHalfM - highX;
            bool lower = Math.Abs(below - GridFinLowerEdgeM) < 1e-3, top = ringGap >= 0.0;
            bool root = inner - skin >= GridFinRootGapM - 1e-3, tip = outer - skin <= StarbaseActuators.BoosterFinReachM + 1e-3;
            string what = FormattableString.Invariant(
                $"{key} seats the {size.X:F2} x {size.Z:F2} m plate ({size.X * size.Z:F1} m2): lower edge {below:F2} m under the hinge, top {above:F2} m over it ({ringGap:F2} m under the ring), {inner - skin:F2} to {outer - skin:F2} m off the skin");
            if (thin && lower && top && root && tip)
                Console.WriteLine($"grid fin: {what}");
            else
                Fail($"grid fin: {what}: " + string.Join(", ", new[]
                {
                    thin ? null : "not a thin plate with its normal round the hull",
                    lower ? null : FormattableString.Invariant($"the lower edge must stay {GridFinLowerEdgeM} m under the hinge (with no Collider2Asmb turn: LocationAsmb Z = {GridFinLowerEdgeM - 0.5 * size.Z:F4})"),
                    top ? null : "its top reaches the hot stage ring",
                    root ? null : $"its root is under {GridFinRootGapM} m off the skin",
                    tip ? null : $"its tip reaches past {StarbaseActuators.BoosterFinReachM} m, the reach the tower's arms clear (flapReachM)",
                }.Where(x => x != null)));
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
