namespace KSAStarbase;

/// <summary>What one load of the declarations found: the towers and site parts kept, the files read, and one note per entry, line or file left out.</summary>
internal sealed record TowerLoadReport(IReadOnlyList<TowerSpec> Towers, IReadOnlyList<SiteSpec> Sites, int Files, IReadOnlyList<string> Notes)
{
    public int Actuators => Towers.Sum(t => t.Actuators.Length);
}

/// <summary>
/// The launch towers and site parts of every enabled mod, read once at load from the
/// <see cref="TowerDeclarationFile.FileName"/> in each mod's folder. Any mod may declare towers this way, KSAStarship's
/// own folder among them, whatever that folder is called. Without such a file there are no towers, and the mod moves
/// nothing. This half is pure: it reads the folders it is given (<see cref="LoadFrom"/>). The game half
/// (TowerRegistry.Mods.cs) finds the enabled mods' folders and logs the report. The lookups may be called from any
/// thread.
/// </summary>
internal static partial class TowerRegistry
{
    private static readonly object _gate = new();
    private static TowerSpec[] _all = [];
    private static SiteSpec[] _sites = [];
    private static Dictionary<string, TowerSpec> _byPart = new(StringComparer.Ordinal);
    private static Dictionary<string, SiteSpec> _siteByPart = new(StringComparer.Ordinal);

    internal static bool Any => Volatile.Read(ref _all).Length > 0;

    /// <summary>Whether any tower or site part is declared.</summary>
    internal static bool AnySitePart => Volatile.Read(ref _all).Length > 0 || Volatile.Read(ref _sites).Length > 0;

    internal static IReadOnlyList<TowerSpec> All => Volatile.Read(ref _all);

    internal static IReadOnlyList<SiteSpec> Sites => Volatile.Read(ref _sites);

    /// <summary>The tower declared for this full part template id, or null.</summary>
    internal static TowerSpec? TowerOf(string? fullPartTemplateId)
    {
        if (string.IsNullOrEmpty(fullPartTemplateId))
            return null;
        Dictionary<string, TowerSpec> byPart = Volatile.Read(ref _byPart);
        return byPart.Count > 0 && byPart.TryGetValue(fullPartTemplateId, out TowerSpec? spec) ? spec : null;
    }

    /// <summary>The site part declared for this full part template id, or null.</summary>
    internal static SiteSpec? SiteOf(string? fullPartTemplateId)
    {
        if (string.IsNullOrEmpty(fullPartTemplateId))
            return null;
        Dictionary<string, SiteSpec> byPart = Volatile.Read(ref _siteByPart);
        return byPart.Count > 0 && byPart.TryGetValue(fullPartTemplateId, out SiteSpec? spec) ? spec : null;
    }

    /// <summary>Whether this full part template id is part of a launch site: a declared tower or site part.</summary>
    internal static bool IsSitePart(string? fullPartTemplateId) => TowerOf(fullPartTemplateId) != null || SiteOf(fullPartTemplateId) != null;

    /// <summary>
    /// Replaces the towers and site parts with those declared in these folders, in order: a part that two folders
    /// declare keeps the first. Never throws; a folder that cannot be read is a note.
    /// </summary>
    internal static TowerLoadReport LoadFrom(IEnumerable<(string ModId, string Folder)> folders)
    {
        var notes = new List<string>();
        var sites = new List<SiteSpec>();
        var folderList = folders.ToList();
        List<TowerSpec> towers = TowerDeclarationFile.ReadFolders(folderList, sites, notes, out int files);
        Set(towers, sites);
        var arms = new List<CatchArmsSpec>();
        var points = new List<CatchPointSpec>();
        CatchDeclarationFile.ReadFolders(folderList, arms, points, notes);
        CatchRegistry.Set(arms, points, All, notes);
        // The catch arms' pair rule goes on their tower, for the limiter (every move, by hand or by the catch).
        if (CatchRegistry.Arms.Count > 0)
            Set(All.Select(t => WithPairs(t, CatchRegistry.ArmsOf(t.PartId))).ToList(), Sites);
        return new TowerLoadReport(All, Sites, files, notes);
    }

    /// <summary>The tower with its catch arms' pair rule (<see cref="PairLimitSpec"/>), or as it is without arms, a rule turned off or a hinge with no pivot.</summary>
    internal static TowerSpec WithPairs(TowerSpec tower, CatchArmsSpec? arms)
    {
        if (arms == null || !(arms.PairClearM > 0.0))
            return tower;
        int p = tower.IndexOf(arms.Port), s = tower.IndexOf(arms.Starboard);
        if (p < 0 || s < 0 || tower.Actuators[p].Pivot is not { } pp || tower.Actuators[s].Pivot is not { } sp)
            return tower;
        ActuatorSpec a = tower.Actuators[p], b = tower.Actuators[s];
        var fp = new ArmFrame(+1, pp.Y, pp.Z, pp.X + arms.DatumUpM, arms, a.DisplayBase, a.Min, a.Max);
        var fs = new ArmFrame(-1, sp.Y, sp.Z, sp.X + arms.DatumUpM, arms, b.DisplayBase, b.Min, b.Max);
        return tower with { Pairs = [new PairLimitSpec(p, s, fp, fs)] };
    }

    internal static void Reset()
    {
        Set([], []);
        CatchRegistry.Reset();
    }

    private static void Set(IReadOnlyList<TowerSpec> towers, IReadOnlyList<SiteSpec> sites)
    {
        lock (_gate)
        {
            var byPart = new Dictionary<string, TowerSpec>(StringComparer.Ordinal);
            var all = new List<TowerSpec>();
            foreach (TowerSpec tower in towers)
                if (byPart.TryAdd(tower.PartId, tower))
                    all.Add(tower);
            var siteByPart = new Dictionary<string, SiteSpec>(StringComparer.Ordinal);
            var allSites = new List<SiteSpec>();
            foreach (SiteSpec site in sites)
                if (!byPart.ContainsKey(site.PartId) && siteByPart.TryAdd(site.PartId, site))
                    allSites.Add(site);
            Volatile.Write(ref _byPart, byPart);
            Volatile.Write(ref _siteByPart, siteByPart);
            Volatile.Write(ref _all, all.ToArray());
            Volatile.Write(ref _sites, allSites.ToArray());
        }
    }
}
