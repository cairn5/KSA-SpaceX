using System.Globalization;
using System.Xml.Linq;
using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// Site parts (the launch mount: [[site]] tables) and SEAT TOWER's sums: the live declaration's mount read exactly, its
// axis agreeing with the tower's on the craft as modelled (vehicles/starbase), every kind of bad site left out with its
// note, the registry's lookups, the teleport target and which part a craft is seated by.
internal static class SiteChecks
{
    public const string MountPart = "KSAStarbase_Prefab_MountA";

    public static void Run()
    {
        Live();
        Craft();
        BadSites();
        Registry();
        Teleport();
        Anchor();
    }

    private static (List<TowerSpec> Towers, List<SiteSpec> Sites, List<string> Notes) Parse(string[] lines, string source = "Mod/" + TowerDeclarationFile.FileName)
    {
        var towers = new List<TowerSpec>();
        var sites = new List<SiteSpec>();
        var notes = new List<string>();
        TowerDeclarationFile.Parse(lines, source, towers, sites, notes);
        return (towers, sites, notes);
    }

    private static void Live()
    {
        var (towers, sites, notes) = Parse(LiveLines(), "KSAStarship/" + TowerDeclarationFile.FileName);
        Check("the live declaration with its site reads with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the live declaration still has its one tower", towers.Count == 1 && towers[0].PartId == TowerPart);
        SiteSpec? mount = sites.Count == 1 ? sites[0] : null;
        Check("the live declaration has one site part, the launch mount", mount != null && mount.PartId == MountPart && mount.Name == "OLM-A",
            $"{sites.Count} sites");
        Check("the mount's booster axis is its own origin, at grade", mount != null && Near(mount.BoosterAxis, new TowerVec3(0, 0, 0)));
        Check("the mount goes on the stock Starbase pad landmark, with no aero of its own", mount != null && mount.Pad == "Starbase OLM A" && !mount.Aero);
        Check("the tower and the mount name the same pad", mount != null && towers.Count == 1 && towers[0].Pad == mount.Pad);

        // Read through the old overload, a file with a site gives no note (the site is read and set aside).
        var oldNotes = new List<string>();
        TowerDeclarationFile.Parse(LiveLines(), "KSAStarship/" + TowerDeclarationFile.FileName, new List<TowerSpec>(), oldNotes);
        Check("the overload without sites reads the live file with no notes", oldNotes.Count == 0, string.Join(" | ", oldNotes));
    }

    // The craft as shipped: the tower part sits where the mount's axis is the tower's declared axis, so SEAT TOWER by
    // the mount and by the tower agree, and nothing in the craft is turned.
    private static void Craft()
    {
        string path = Path.Combine(AppContext.BaseDirectory, "Live", "starbase-vehicle.xml");
        XDocument doc = XDocument.Load(path);
        XElement? root = doc.Root?.Element("RootPartRef");
        XElement? tower = root?.Elements("PartRef").FirstOrDefault(p => (string?)p.Attribute("InstanceOf") == TowerPart);
        Check("the site craft's root is the launch mount", (string?)root?.Attribute("InstanceOf") == MountPart);
        Check("the site craft has the tower on the mount", tower != null);
        if (root == null || tower == null)
            return;
        static TowerVec3 Vec(XElement? e) => new(Num(e, "X"), Num(e, "Y"), Num(e, "Z"));
        static double Num(XElement? e, string k) => e?.Attribute(k) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;
        TowerVec3 mountAt = Vec(root.Element("Transform")?.Element("Position"));
        TowerVec3 towerAt = Vec(tower.Element("Transform")?.Element("Position"));
        Check("the mount is at the craft's origin, unturned", Near(mountAt, new TowerVec3(0, 0, 0))
            && Near(Vec(root.Element("Transform")?.Element("Rotation")), new TowerVec3(0, 0, 0)));
        Check("the tower stands 32 m west of the mount, unturned", Near(towerAt, new TowerVec3(0, -32, 0), 1e-3)
            && Near(Vec(tower.Element("Transform")?.Element("Rotation")), new TowerVec3(0, 0, 0)));

        var (towers, sites, _) = Parse(LiveLines());
        if (towers.Count != 1 || sites.Count != 1 || towers[0].BoosterAxis is not { } towerAxis)
        {
            Check("the live declaration gives a tower axis and a site for the craft check", false);
            return;
        }
        // Both axes in the craft's frame (no part is turned, so a part's point is its position plus the point).
        TowerVec3 byMount = mountAt + sites[0].BoosterAxis;
        TowerVec3 byTower = towerAt + towerAxis;
        Check("the mount's axis and the tower's declared axis are one point in the craft (to 1 mm)", Near(byMount, byTower, 1e-3),
            $"mount {byMount}, tower {byTower}");
        Check("the mount links the tower by its connector 1, the tower the mount by its connector 0",
            root.Elements("PartConnectorRef").Any(c => (string?)c.Attribute("Index") == "1" && (string?)c.Attribute("ConnectedLocalInstanceId") == (string?)tower.Attribute("LocalInstanceId"))
            && tower.Elements("PartConnectorRef").Any(c => (string?)c.Attribute("Index") == "0" && (string?)c.Attribute("ConnectedLocalInstanceId") == (string?)root.Attribute("LocalInstanceId")));
    }

    private static void BadSites()
    {
        string[] lines =
        [
            "format = 1",
            "[[tower]]", "part = \"T\"", "name = \"T\"", "boosterAxisX = 0", "boosterAxisY = 1", "boosterAxisZ = 0", "pad = \"P\"",
            "[[actuator]]", "part = \"T\"", "name = \"A\"", "subpart = \"S\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[site]]", "part = \"M\"", "name = \"Mount\"", "boosterAxisX = 0", "boosterAxisY = 2", "boosterAxisZ = 3", "pad = \"P\"", "colour = \"grey\"",
            "[[site]]", "part = \"M\"", "name = \"Again\"", "boosterAxisX = 0", "boosterAxisY = 0", "boosterAxisZ = 0", "pad = \"P\"",
            "[[site]]", "part = \"T\"", "name = \"TowerToo\"", "boosterAxisX = 0", "boosterAxisY = 0", "boosterAxisZ = 0", "pad = \"P\"",
            "[[site]]", "part = \"NoPad\"", "name = \"N\"", "boosterAxisX = 0", "boosterAxisY = 0", "boosterAxisZ = 0",
            "[[site]]", "part = \"NoAxis\"", "name = \"N\"", "pad = \"P\"",
            "[[site]]", "part = \"Thin\"", "name = \"N\"", "boosterAxisX = 0", "pad = \"P\"",
            "[[site]]", "name = \"NoPart\"", "boosterAxisX = 0", "boosterAxisY = 0", "boosterAxisZ = 0", "pad = \"P\"",
            "[[site]]", "part = \"Aero\"", "name = \"A\"", "aero = true", "boosterAxisX = 1", "boosterAxisY = 0", "boosterAxisZ = 0", "pad = \"Q\"",
            "[[actuator]]", "part = \"M\"", "name = \"B\"", "subpart = \"S2\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
        ];
        bool threw = false;
        (List<TowerSpec> Towers, List<SiteSpec> Sites, List<string> Notes) r = ([], [], []);
        try
        {
            r = Parse(lines, "Bad/" + TowerDeclarationFile.FileName);
        }
        catch (Exception)
        {
            threw = true;
        }
        Check("a file of bad sites does not throw", !threw);
        string all = string.Join(" | ", r.Notes);
        bool Noted(string text) => r.Notes.Exists(n => n.Contains(text, StringComparison.Ordinal));
        Check("the good sites stay, in file order", r.Sites.Count == 2 && r.Sites[0].PartId == "M" && r.Sites[1].PartId == "Aero",
            string.Join(", ", r.Sites.Select(x => x.PartId)));
        Check("a site keeps its name, axis and pad, with no aero by default", r.Sites.Count > 0 && r.Sites[0].Name == "Mount"
            && Near(r.Sites[0].BoosterAxis, new TowerVec3(0, 2, 3)) && r.Sites[0].Pad == "P" && !r.Sites[0].Aero && r.Sites[0].Source == "Bad/" + TowerDeclarationFile.FileName);
        Check("aero = true is read", r.Sites.Count > 1 && r.Sites[1].Aero && r.Sites[1].Pad == "Q");
        Check("the tower of a file with sites stays", r.Towers.Count == 1 && r.Towers[0].PartId == "T" && r.Towers[0].Actuators.Length == 1);
        Check("an unknown key in a site is a note", Noted("the site part 'M' has keys that KSAStarbase does not read: colour"), all);
        Check("a second site for one part is a note", Noted("the site part 'M' is left out, because Bad/" + TowerDeclarationFile.FileName + " already declares that part"), all);
        Check("a site on a tower's part is a note", Noted("the site part 'T' is left out, because a [[tower]] declares that part"), all);
        Check("a site with no pad is a note", Noted("the site part 'NoPad' is left out, because it has no pad"), all);
        Check("a site with no axis is a note", Noted("the site part 'NoAxis' is left out, because it has no boosterAxisX, boosterAxisY and boosterAxisZ"), all);
        Check("a site with part of an axis is a note", Noted("the site part 'Thin' is left out, because it has only some of boosterAxisX, boosterAxisY and boosterAxisZ"), all);
        Check("a site with no part is a note", Noted("a site part is left out, because it has no part"), all);
        Check("an actuator on a site part is a note", Noted("names the part 'M', which no [[tower]] in this file declares"), all);
        Check("the bad sites give exactly their notes", r.Notes.Count == 8, $"{r.Notes.Count}: {all}");

        // Across files: an earlier site keeps its part against a later site or tower.
        var towers = new List<TowerSpec>();
        var sites = new List<SiteSpec>();
        var notes = new List<string>();
        TowerDeclarationFile.Parse(["format = 1", "[[site]]", "part = \"M\"", "name = \"First\"", "boosterAxisX = 0", "boosterAxisY = 0", "boosterAxisZ = 0", "pad = \"P\""],
            "First/" + TowerDeclarationFile.FileName, towers, sites, notes);
        TowerDeclarationFile.Parse(["format = 1",
            "[[site]]", "part = \"M\"", "name = \"Second\"", "boosterAxisX = 0", "boosterAxisY = 0", "boosterAxisZ = 0", "pad = \"P\"",
            "[[tower]]", "part = \"M\"", "name = \"AsTower\"",
            "[[actuator]]", "part = \"M\"", "name = \"A\"", "subpart = \"S\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1"],
            "Second/" + TowerDeclarationFile.FileName, towers, sites, notes);
        string both = string.Join(" | ", notes);
        Check("a part that two files declare as a site keeps the first", sites.Count == 1 && sites[0].Name == "First"
            && notes.Exists(n => n.Contains("the site part 'M' is left out, because First/" + TowerDeclarationFile.FileName + " already declares")), both);
        Check("a later tower on an earlier site's part is left out with its tables, under one note", towers.Count == 0
            && notes.Exists(n => n.Contains("the tower 'M' is left out, with the tables that name its part, because First/"))
            && notes.Count == 2, both);
    }

    private static void Registry()
    {
        string root = Scratch("sites");
        try
        {
            string folder = Path.Combine(root, "KSAStarship");
            Directory.CreateDirectory(folder);
            File.WriteAllLines(Path.Combine(folder, TowerDeclarationFile.FileName), LiveLines());
            TowerLoadReport report = TowerRegistry.LoadFrom([("KSAStarship", folder)]);
            Check("the registry reads the live tower and site with no notes (but the strips the prefab does not have yet)", report.Towers.Count == 1
                && report.Sites.Count == 1 && WithoutPendingStrips(report.Notes).Count == 0,
                string.Join(" | ", report.Notes));
            Check("the registry finds the mount as a site part, not a tower", TowerRegistry.SiteOf(MountPart) is { Name: "OLM-A" } && TowerRegistry.TowerOf(MountPart) == null);
            Check("tower and mount are both site parts, a stack's part is not", TowerRegistry.IsSitePart(MountPart) && TowerRegistry.IsSitePart(TowerPart)
                && !TowerRegistry.IsSitePart("KSAStarship_Prefab_BodyA") && !TowerRegistry.IsSitePart(null) && !TowerRegistry.IsSitePart(""));
            Check("the registry knows it has site parts", TowerRegistry.AnySitePart && TowerRegistry.Sites.Count == 1);
            TowerRegistry.Reset();
            Check("Reset leaves no site part", !TowerRegistry.AnySitePart && TowerRegistry.SiteOf(MountPart) == null && TowerRegistry.Sites.Count == 0);
        }
        finally
        {
            TowerRegistry.Reset();
            RemoveScratch(root);
        }
    }

    private static void Teleport()
    {
        const double R = 6_371_000.0;
        const double Lat = 25.996143841726674, Lon = -97.15441574026951;    // Starbase OLM A
        const double Deg = 180.0 / Math.PI;
        bool ok = SeatMath.TryTeleportTarget(Lat, Lon, 0.0, 0.0, R, out double lat0, out double lon0);
        Check("no offset: the craft goes on the pad", ok && Near(lat0, Lat, 1e-12) && Near(lon0, Lon, 1e-12));

        // The site craft as launched: the mount's axis 21 m east of the centre of mass. The craft goes 21 m west.
        ok = SeatMath.TryTeleportTarget(Lat, Lon, 21.0, 0.0, R, out double lat, out double lon);
        double westM = (Lon - lon) / Deg * R * Math.Cos(Lat / Deg);
        Check("an axis east of the centre of mass sends the craft that far west, at the same latitude", ok && Near(lat, Lat, 1e-12) && Near(westM, 21.0, 1e-6),
            $"{westM} m");
        ok = SeatMath.TryTeleportTarget(Lat, Lon, 0.0, -5.0, R, out lat, out lon);
        Check("an axis south of the centre of mass sends the craft that far north", ok && Near(lon, Lon, 1e-12) && Near((lat - Lat) / Deg * R, 5.0, 1e-6));

        // The forward sum: from the target, the axis offset lands on the pad (small offsets: flat to a micrometre).
        ok = SeatMath.TryTeleportTarget(Lat, Lon, 13.5, -7.25, R, out lat, out lon);
        double eastOfTarget = (Lon - lon) / Deg * R * Math.Cos(Lat / Deg), northOfTarget = (Lat - lat) / Deg * R;
        Check("the axis, offset from the target, lands on the pad", ok && Near(eastOfTarget, 13.5, 1e-5) && Near(northOfTarget, -7.25, 1e-6),
            $"{eastOfTarget}, {northOfTarget}");

        ok = SeatMath.TryTeleportTarget(10.0, 179.9999, -50.0, 0.0, R, out _, out lon);
        Check("the longitude is wrapped across 180", ok && lon < -179.0 && lon > -180.0, lon.ToString(CultureInfo.InvariantCulture));
        Check("a pad at a pole has no east", !SeatMath.TryTeleportTarget(90.0, 0.0, 1.0, 0.0, R, out _, out _)
            && !SeatMath.TryTeleportTarget(-89.995, 0.0, 1.0, 0.0, R, out _, out _));
        Check("a radius that is not above zero is refused", !SeatMath.TryTeleportTarget(Lat, Lon, 1.0, 0.0, 0.0, out _, out _)
            && !SeatMath.TryTeleportTarget(Lat, Lon, 1.0, 0.0, -R, out _, out _));
        Check("a number that is not finite is refused, with no answer", !SeatMath.TryTeleportTarget(double.NaN, Lon, 0, 0, R, out double nl, out double no)
            && double.IsNaN(nl) && double.IsNaN(no) && !SeatMath.TryTeleportTarget(Lat, Lon, double.PositiveInfinity, 0, R, out _, out _)
            && !SeatMath.TryTeleportTarget(Lat, Lon, 0, 0, double.NaN, out _, out _));
    }

    private static void Anchor()
    {
        Check("a craft with the mount is seated by the mount, wherever the tower is listed",
            SeatMath.PickAnchor([(false, true), (true, true)]) == 1 && SeatMath.PickAnchor([(true, true), (false, true)]) == 0);
        Check("a site part with no pad is passed over for the tower", SeatMath.PickAnchor([(true, false), (false, true)]) == 1);
        Check("a tower alone is seated by its own axis", SeatMath.PickAnchor([(false, true)]) == 0);
        Check("the first usable site wins", SeatMath.PickAnchor([(false, true), (true, false), (true, true), (true, true)]) == 2);
        Check("nothing usable gives -1", SeatMath.PickAnchor([(false, false), (true, false)]) == -1 && SeatMath.PickAnchor([]) == -1);
    }
}
