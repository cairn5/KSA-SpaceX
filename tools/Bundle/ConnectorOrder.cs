// Keeps each part's connectors in a fixed order in the assets XML.
//
// Saved craft and saves link parts by connector INDEX (PartConnectorRef Index), not by name. The
// converter lists connectors in the glTF's node order, which since the in-place assembly is
// alphabetical; before it, the body's were Top, Bottom, Sea A-C, Vac A-C, flap mounts. The change
// silently re-pointed every saved link: the nose landed on the body's bottom (body upside down), and
// engines and flaps on the wrong mounts. So the order is pinned here, to the original one: listed
// connectors first in this order, any others after them in the converter's order. Append new ones;
// never reorder (that breaks every saved craft again).
using System.Xml.Linq;

static class ConnectorOrder
{
    static readonly Dictionary<string, string[]> Order = new()
    {
        ["KSAStarship_Prefab_BodyA"] = new[]
        {
            "_connectorTop", "_connectorBottom",
            "_connectorSeaA", "_connectorSeaB", "_connectorSeaC",
            "_connectorVacA", "_connectorVacB", "_connectorVacC",
            "_connectorFlapAftPort", "_connectorFlapAftStarboard",
        },
        ["KSAStarship_Prefab_NoseA"] = new[] { "_connectorBottom", "_connectorFlapForwardPort", "_connectorFlapForwardStarboard" },
        ["KSAStarship_Prefab_TankShortA"] = new[] { "_connectorTop", "_connectorBottom" },
        // Super Heavy (2026-11-30)
        ["KSAStarship_Prefab_HotStageA"] = new[] { "_connectorTop", "_connectorBottom" },
        ["KSAStarship_Prefab_BoosterTankA"] = new[]
        {
            "_connectorTop", "_connectorBottom",
            "_connectorGridFinA", "_connectorGridFinB", "_connectorGridFinC",   // three fins since 2026-12-06 (was A-D)
        },
        ["KSAStarship_Prefab_BoosterEnginesA"] = new[] { "_connectorTop", "_connectorBottom" },
        ["KSAStarship_Prefab_GridFinA"] = new[] { "_connectorRoot" },
        // The Starbase site vehicle (vehicles/starbase/vehicle.xml links the tower on the mount's index 1).
        ["KSAStarbase_Prefab_MountA"] = new[] { "_connectorBooster", "_connectorTower" },
        ["KSAStarbase_Prefab_TowerA"] = new[] { "_connectorMount" },
    };

    public static void Apply(string xmlPath)
    {
        XDocument doc = XDocument.Load(xmlPath, LoadOptions.PreserveWhitespace);
        int changed = 0;
        foreach (XElement part in doc.Root!.Elements("Part"))
        {
            if (!Order.TryGetValue((string?)part.Attribute("Id") ?? "", out string[]? order))
                continue;
            foreach (XElement holder in part.Descendants().Where(e => e.Elements("Connector").Any()).ToList())
            {
                var conns = holder.Elements("Connector").ToList();
                var sorted = conns.OrderBy(c =>
                {
                    int i = Array.IndexOf(order, (string?)c.Attribute("Key"));
                    return i < 0 ? order.Length + conns.IndexOf(c) : i;
                }).ToList();
                if (sorted.SequenceEqual(conns))
                    continue;
                foreach (XElement c in conns)
                    c.Remove();
                holder.Add(sorted);
                changed++;
            }
        }
        doc.Save(xmlPath);
        Console.WriteLine($"  connector order pinned ({changed} lists reordered)");
    }
}
