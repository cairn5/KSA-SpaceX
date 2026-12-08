using System.Xml.Linq;

/// <summary>
/// Wires every RCS thruster to the main propellant, crossfed: as on the real ship, the thrusters run
/// on gas from the main tank, and the header is kept for the landing burn. The body's feed from its
/// main tank, and on through its top connector to the nose's header once the main tank is dry; the
/// nose's only through its bottom connector, so the body's main tank is the nearest tank they reach
/// and drains first (KSA's nearest-to-furthest flow order, by distance through the BulkFluid
/// connectors), and the header, round through the body's top connector, is the last. Fed from the
/// header first, the forward RCS spent the landing propellant and ran dry with the main tank full
/// (2026-11-24). The converter keys each placed thruster subpart from its mesh name
/// (KSAStarship_Subpart_RcsThruster, _2, _3, ...), and a ConsumerFeedWiring names each thruster's
/// core by that key, so the wiring is written from the converter's output: add or remove thrusters
/// in Blender and it follows. Super Heavy's roll ports (KSAStarship_Subpart_BoosterRcsThruster, the same thruster with
/// a rotation-only ControlMap) run on the booster tank's MainTank, its only tank: the hot stage ring carries no propellant.
/// </summary>
internal static class RcsWiring
{
    /// <summary>The thruster subparts: the ship's port, and Super Heavy's (its own subpart for its ControlMap).</summary>
    public static readonly string[] Thrusters = ["KSAStarship_Subpart_RcsThruster", "KSAStarship_Subpart_BoosterRcsThruster"];

    /// <summary>What each part's thrusters draw from, in order: a tank of the part's own (Container) or a connector to feed on through (Connector).</summary>
    private static readonly Dictionary<string, (string Kind, string Key)[]> FeedsOf = new()
    {
        ["KSAStarship_Prefab_NoseA"] = [("Connector", "_connectorBottom")],
        ["KSAStarship_Prefab_NoseBayA"] = [("Connector", "_connectorBottom")],   // the payload-bay nose, as the nose
        ["KSAStarship_Prefab_BodyA"] = [("Container", "MainTank"), ("Connector", "_connectorTop")],
        ["KSAStarship_Prefab_BoosterTankA"] = [("Container", "MainTank")],
    };

    public static void Write(string assetsXml, string outPath)
    {
        XElement root = XDocument.Load(assetsXml).Root!;
        var doc = new XElement("Assets",
            new XComment(" Written by tools/Bundle from KSAStarshipAssets.xml; do not edit. The RCS runs on the main tank, crossfed: the body's thrusters from its MainTank and on through its top connector to the header; the nose's through its bottom connector, so the body's main tank drains first and the header, kept for the landing burn, last. Super Heavy's roll ports from its tank's MainTank. "));
        int total = 0;
        foreach (XElement part in root.Elements("Part"))
        {
            var keys = (part.Element("SubParts")?.Elements("SubPart") ?? [])
                .Where(s => Thrusters.Contains((string?)s.Attribute("Ref")))
                .Select(s => (string)s.Attribute("Key")!)
                .ToList();
            if (keys.Count == 0)
                continue;
            string partId = (string)part.Attribute("Id")!;
            if (!FeedsOf.TryGetValue(partId, out var feeds))
                throw new InvalidOperationException($"{partId} has RCS thrusters but nothing to feed them: add it to RcsWiring.FeedsOf.");
            total += keys.Count;
            doc.Add(new XElement("Part",
                new XAttribute("Id", (string)part.Attribute("Id")!),
                new XAttribute("Modify", "Patch"),
                new XElement("ConsumerFeedWirings", new XAttribute("Modify", "Extend"),
                    keys.Select(key => new XElement("ConsumerFeedWiring",
                        new XAttribute("SubPart", key),
                        new XAttribute("KeyRef", "Chamber"),
                        new XElement("FeedsFroms",
                            feeds.Select(f => new XElement("FeedsFrom",
                                new XElement(f.Kind, new XAttribute("KeyRef", f.Key))))))))));
            Console.WriteLine($"  {(string)part.Attribute("Id")!}: {keys.Count} RCS thrusters wired to {string.Join(", ", feeds.Select(f => f.Key))}");
        }
        new XDocument(new XDeclaration("1.0", "utf-8", null), doc).Save(outPath);
        Console.WriteLine($"  writing {Path.GetFileName(outPath)} ({total} thrusters)");
    }
}
