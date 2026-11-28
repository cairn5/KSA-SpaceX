using KSA;

namespace KSAStarbase;

/// <summary>
/// The poses of the towers, kept with the game save. KSA's save rebuilds subparts from their template transforms,
/// so after UncompressedSave.Write the positions of every bound tower are written to
/// <see cref="TowerSaveText.FileName"/> in the folder of that save, and after UncompressedSave.ApplyLoaded they are
/// put back and posed at once, before the first step, so the first compound KSA builds for the tower already has
/// the posed colliders. A record is keyed on Vehicle.Id at the save and the ordinal of the part among that craft's
/// parts of the same template; the tower is launched once and kept in the save, so the key stays stable. Only
/// positions are kept: commands equal the values, so a load starts nothing. A saved pose that breaks a range or an
/// interlock is brought inside (<see cref="TowerLimiter.Restore"/>). Main thread; never throws into the game.
/// </summary>
internal static class TowerSaveFile
{
    internal static void OnSaveWritten(string saveId, DirectoryInfo? saveDirectory)
    {
        try
        {
            WriteTo(saveDirectory, Universe.CurrentSystem);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("save-write:" + ex.GetType().Name,
                $"Could not write the tower poses into save '{saveId}', so its towers load at their rest pose: {ex.Message}");
        }
    }

    internal static void OnSaveLoaded(string saveId, DirectoryInfo? saveDirectory)
    {
        try
        {
            RestoreFrom(saveId, saveDirectory, Universe.CurrentSystem);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("save-read:" + ex.GetType().Name,
                $"Could not read the tower poses of save '{saveId}', so its towers keep their rest pose: {ex.Message}");
        }
    }

    /// <summary>Writes the pose of every bound tower of <paramref name="system"/> and returns their count. With none the save gets no file, and an old one goes.</summary>
    internal static int WriteTo(DirectoryInfo? saveDirectory, CelestialSystem? system)
    {
        if (saveDirectory == null || system == null)
            return 0;
        var records = new List<TowerSaveRecord>();
        foreach (Astronomical body in system.All.AsSpan())
        {
            if (body is not Vehicle vehicle || vehicle.IsDisposed || vehicle.Parts is not { IsDisposed: false } tree)
                continue;
            var ordinals = new Dictionary<string, int>(StringComparer.Ordinal);
            foreach (Part part in tree.Parts)
            {
                if (part.IsSubPart || TowerRegistry.TowerOf(part.Template?.Id) is not { } spec)
                    continue;
                int ordinal = ordinals.GetValueOrDefault(spec.PartId);
                ordinals[spec.PartId] = ordinal + 1;
                if (TowerState.Existing(part) is not { Bound: true } state || !ReferenceEquals(state.Spec, spec))
                    continue;
                var values = new List<(string, double)>(spec.Actuators.Length);
                for (int i = 0; i < spec.Actuators.Length; i++)
                    values.Add((spec.Actuators[i].Name, state.Motion.Current[i]));
                records.Add(new TowerSaveRecord(vehicle.Id, spec.PartId, ordinal, values));
            }
        }

        saveDirectory.Refresh();
        if (!saveDirectory.Exists)
            return 0;
        string path = Path.Combine(saveDirectory.FullName, TowerSaveText.FileName);
        if (records.Count == 0)
        {
            if (File.Exists(path))
                File.Delete(path);
            return 0;
        }
        string temp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            using (var writer = new StreamWriter(temp))
                TowerSaveText.Write(writer, records);
            File.Move(temp, path, overwrite: true);
        }
        finally
        {
            if (File.Exists(temp))
                File.Delete(temp);
        }
        return records.Count;
    }

    /// <summary>Puts the saved poses of <paramref name="saveDirectory"/> back on the towers of <paramref name="system"/>, poses them, and returns the count restored.</summary>
    internal static int RestoreFrom(string saveId, DirectoryInfo? saveDirectory, CelestialSystem? system)
    {
        if (saveDirectory == null || system == null)
            return 0;
        string path = Path.Combine(saveDirectory.FullName, TowerSaveText.FileName);
        if (!File.Exists(path))
            return 0;

        var notes = new List<string>();
        List<TowerSaveRecord> records = TowerSaveText.Parse(File.ReadAllLines(path), notes);
        int restored = 0;
        foreach (TowerSaveRecord record in records)
        {
            if (!system.All.TryGet(record.Vehicle, out Astronomical? found) || found is not Vehicle vehicle || vehicle.IsDisposed
                || vehicle.Parts is not { IsDisposed: false } tree)
            {
                notes.Add($"craft '{record.Vehicle}' is not in the save");
                continue;
            }
            if (TowerRegistry.TowerOf(record.Part) is not { } spec)
            {
                notes.Add($"part '{record.Part}' is not a declared tower");
                continue;
            }
            Part? part = NthPart(tree, record.Part, record.Ordinal);
            if (part == null)
            {
                notes.Add($"craft '{record.Vehicle}' has no tower part '{record.Part}' number {record.Ordinal}");
                continue;
            }
            TowerState state = TowerState.For(part, spec);
            if (!state.Bound)
                continue;
            double[] saved = TowerSaveText.ByActuator(spec, record.Values, notes);
            bool changed = TowerLimiter.Restore(spec, state.Motion, saved);
            LaunchTowers.TakeOver(state, TowerOwner.Manual);
            state.LastMoveSim = double.NegativeInfinity;
            TowerActuators.PoseNow(state);
            if (changed)
                notes.Add($"the saved pose of tower '{spec.Name}' on '{record.Vehicle}' was brought inside its ranges and interlocks");
            restored++;
        }

        if (notes.Count > 0)
            Log.Warning($"Tower poses of save '{saveId}': {restored} restored; {string.Join("; ", notes)}.");
        else if (restored > 0)
            Log.Info($"Tower poses of save '{saveId}': {restored} restored.");
        return restored;
    }

    private static Part? NthPart(PartTree tree, string partId, int ordinal)
    {
        int seen = 0;
        foreach (Part part in tree.Parts)
        {
            if (part.IsSubPart || !string.Equals(part.Template?.Id, partId, StringComparison.Ordinal))
                continue;
            if (seen++ == ordinal)
                return part;
        }
        return null;
    }
}
