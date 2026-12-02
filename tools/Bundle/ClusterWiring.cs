using System.Globalization;
using System.Xml.Linq;

/// <summary>
/// The Super Heavy engine cluster is one part with 33 Raptors, placed as one subpart 33 times (as
/// Maximilian's Prisma engine bay places its nine Altairs). The converter keys the placements from the
/// mesh name (KSAStarship_Subpart_RaptorCluster, _2, _3, ...) in its own order, so their wiring is
/// written here from its output, into the cluster part of KSAStarshipAssets.xml itself:
///  - one RocketEngineController per engine, so each is lit, throttled and shut down on its own
///    (named by ring: RaptorCentre1-3, RaptorInner01-10, RaptorOuter01-20, round from part +Y);
///  - one ConsumerFeedWiring per engine, fed through the cluster's _connectorTop from the tank above;
///  - a Gimbal for each of the centre three and the inner ten (closer than GimbalRadius to the axis),
///    with the sea-level Raptor's limits; the outer twenty are fixed. In the assets rather than a patch,
///    so TextureSets sees them and draws those engines as models that swing with the gimbal.
/// Runs after ConnectorOrder and before TextureSets.
/// </summary>
internal static class ClusterWiring
{
    public const string Part = "KSAStarship_Prefab_BoosterEnginesA";
    public const string Engine = "KSAStarship_Subpart_RaptorCluster";
    private const double GimbalRadius = 3.0;     // m: the inner ring is at 2.45, the outer at 3.8

    public static void Apply(string assetsXml)
    {
        XDocument doc = XDocument.Load(assetsXml);
        XElement? part = doc.Root!.Elements("Part").SingleOrDefault(p => (string?)p.Attribute("Id") == Part);
        if (part == null)
        {
            Console.WriteLine($"  {Part} not in the assets: no cluster to wire");
            return;
        }
        var engines = (part.Element("SubParts")?.Elements("SubPart") ?? [])
            .Where(s => (string?)s.Attribute("Ref") == Engine)
            .Select(s =>
            {
                XElement? pos = s.Element("Transform")?.Element("Position");
                double y = Num(pos, "Y"), z = Num(pos, "Z");
                return (Key: (string)s.Attribute("Key")!, R: Math.Sqrt(y * y + z * z), Angle: (Math.Atan2(z, y) + 2 * Math.PI) % (2 * Math.PI));
            })
            .OrderBy(e => Math.Round(e.R, 1)).ThenBy(e => e.Angle)
            .ToList();
        int centre = 0, inner = 0, outer = 0;
        var controllers = new XElement("RocketEngineControllers");
        var feeds = new XElement("ConsumerFeedWirings");
        var gimbals = new XElement("Gimbals");
        foreach (var e in engines)
        {
            string name = e.R < 1.5 ? $"RaptorCentre{++centre}" : e.R < GimbalRadius ? $"RaptorInner{++inner:00}" : $"RaptorOuter{++outer:00}";
            controllers.Add(new XElement("RocketEngineController", new XAttribute("Key", name),
                new XElement("Rockets", new XElement("Rocket", new XAttribute("SubPart", e.Key), new XAttribute("KeyRef", "Engine")))));
            feeds.Add(new XElement("ConsumerFeedWiring", new XAttribute("SubPart", e.Key), new XAttribute("KeyRef", "ThrustChamber"),
                new XElement("FeedsFroms", new XElement("FeedsFrom", new XElement("Connector", new XAttribute("KeyRef", "_connectorTop"))))));
            if (e.R < GimbalRadius)
                gimbals.Add(new XElement("Gimbal", new XAttribute("Key", e.Key),
                    new XElement("SubPart", new XAttribute("KeyRef", e.Key)),
                    new XElement("Transform"),
                    new XElement("MaxAngleY", new XAttribute("Degrees", "15")),
                    new XElement("MaxAngleZ", new XAttribute("Degrees", "15")),
                    new XElement("ConstrainToCircle", new XAttribute("Value", "true")),
                    new XElement("MaxSlewRate", new XAttribute("DegreesPerSecond", "20"))));
        }
        if (engines.Count != 33 || centre != 3 || inner != 10 || outer != 20)
            throw new InvalidOperationException($"{Part}: {engines.Count} engines ({centre} centre, {inner} inner, {outer} outer), wants 33 (3, 10, 20)");
        part.Element("Gimbals")?.Remove();
        part.Element("SubParts")!.AddAfterSelf(gimbals);
        part.Add(controllers, feeds);
        doc.Save(assetsXml);
        Console.WriteLine($"  {Part}: {engines.Count} engine controllers, {gimbals.Elements().Count()} gimbaled ({centre} centre, {inner} inner), {outer} outer fixed");
    }

    private static double Num(XElement? e, string attr) =>
        double.TryParse((string?)e?.Attribute(attr), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : 0.0;
}
