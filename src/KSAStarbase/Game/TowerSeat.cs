using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>Whether SEAT TOWER may run for a tower now, why not, and how far the booster axis is from the pad.</summary>
internal readonly record struct SeatCheck(bool Can, string Why, double OffsetM, string Pad);

/// <summary>
/// The part a craft is seated by: a declared booster axis (a point at grade in <see cref="Part"/>'s assembly frame) and
/// the pad landmark it goes on. <see cref="Site"/>: the part is a site part (the launch mount), not the tower.
/// </summary>
internal readonly record struct SeatAnchor(Part Part, TowerVec3 Axis, string Pad, bool Site, string Label);

/// <summary>
/// SEAT TOWER. A launch puts the craft's centre of mass over its landmark. The site vehicle (the launch mount with the
/// tower on it, 32 m west, launched at the pad landmark itself) then stands with the mount's axis about 21 m east of
/// the landmark, as the tower's mass pulls the centre of mass west; this moves the craft so the declared booster axis
/// stands over the pad landmark. The axis is the craft's site part's (the mount's) when it has one, else the tower's
/// own (a tower launched on its own, the older layout) (<see cref="SeatMath.PickAnchor"/>). It is one
/// Vehicle.TeleportToLocation, whose latitude and longitude are the pad's, shifted by the axis-to-centre-of-mass
/// offset (<see cref="SeatMath.TryTeleportTarget"/>). The height comes from the craft's collider box, which the
/// teleport reads, and the pad's height (0: the site stands on the ground) applies there as at a launch. It runs only from the
/// button, and only while the craft stands still on the ground near the pad with no other craft at the pad, so it
/// never teleports into another craft. A craft of site parts and a stack (a stack on the mount) may be seated: the
/// stack goes with it. A tower in a craft with no site part may not. Requests are carried out in the tower tick, on
/// the main thread, and the teleport itself in the input events that follow it.
/// </summary>
internal static class TowerSeat
{
    /// <summary>The farthest the booster axis may be from the pad, m.</summary>
    internal const double SeatRangeM = 150.0;

    /// <summary>No other craft may be this close to the pad, m (its bounding sphere counted).</summary>
    internal const double PadClearM = 60.0;

    /// <summary>Two towers whose axes are this close to one pad stand at the same pad, m.</summary>
    internal const double SamePadM = 100.0;

    /// <summary>The axis counts as seated within this distance of the pad, m.</summary>
    internal const double SeatedM = 0.05;

    /// <summary>The tower counts as standing still below this surface speed, m/s (as stock Vehicle.CanRecover).</summary>
    internal const double StillMps = 0.5;

    private static readonly List<TowerHandle> _requests = new();

    internal static void Request(TowerHandle t)
    {
        foreach (TowerHandle r in _requests)
            if (ReferenceEquals(r.Part, t.Part))
                return;
        _requests.Add(t);
    }

    internal static void Tick()
    {
        if (_requests.Count == 0)
            return;
        foreach (TowerHandle t in _requests)
        {
            if (t.Vehicle.IsDisposed)
                continue;
            SeatCheck check = Check(t);
            if (!check.Can)
            {
                Log.Warning($"SEAT TOWER for '{t.Vehicle.Id}' did not run: {check.Why}.");
                continue;
            }
            TrySeat(t);
        }
        _requests.Clear();
    }

    internal static void Reset() => _requests.Clear();

    /// <summary>
    /// The part <paramref name="t"/>'s craft is seated by: its first site part with a pad, else the tower itself if it
    /// declares a booster axis and a pad, else null.
    /// </summary>
    internal static SeatAnchor? AnchorOf(TowerHandle t)
    {
        var parts = new List<Part>();
        var candidates = new List<(bool Site, bool Usable)>();
        if (!t.Vehicle.IsDisposed)
        {
            foreach (Part part in t.Vehicle.Parts.Parts)
            {
                if (part.IsSubPart || TowerRegistry.SiteOf(part.Template.Id) is not { } site)
                    continue;
                parts.Add(part);
                candidates.Add((true, site.Pad.Length > 0));
            }
        }
        parts.Add(t.Part);
        candidates.Add((false, t.Spec.BoosterAxis is not null && t.Spec.Pad.Length > 0));
        int pick = SeatMath.PickAnchor(candidates);
        if (pick < 0)
            return null;
        Part chosen = parts[pick];
        if (candidates[pick].Site && TowerRegistry.SiteOf(chosen.Template.Id) is { } s)
            return new SeatAnchor(chosen, s.BoosterAxis, s.Pad, true, s.Name);
        return new SeatAnchor(t.Part, t.Spec.BoosterAxis!.Value, t.Spec.Pad, false, t.Spec.Name);
    }

    /// <summary>Whether <paramref name="t"/> may be seated now. The reason is upper case for the window.</summary>
    internal static SeatCheck Check(TowerHandle t)
    {
        TowerSpec spec = t.Spec;
        Vehicle vehicle = t.Vehicle;
        if (!t.Usable)
            return new SeatCheck(false, "TOWER NOT BOUND", double.NaN, spec.Pad);
        if (AnchorOf(t) is not { } anchor)
            return new SeatCheck(false, "THE DECLARATION NAMES NO PAD OR BOOSTER AXIS", double.NaN, spec.Pad);
        if (!TryPad(vehicle, anchor.Pad, anchor.Label, out _, out double3 padCce))
            return new SeatCheck(false, $"PAD '{anchor.Pad.ToUpperInvariant()}' IS NOT ON THIS BODY", double.NaN, anchor.Pad);
        double offset = HorizontalDistance(AxisCce(vehicle, anchor), padCce);
        if (!anchor.Site && !TowerRegistry.OnlySiteParts(vehicle.Parts))
            return new SeatCheck(false, "THE TOWER IS PART OF A CRAFT WITHOUT ITS LAUNCH MOUNT", offset, anchor.Pad);
        // Terrain contact, awake or asleep, or asleep on any surface (KSA's IsAsleepOnSurface), then still.
        if (!SiteOceanContact.OnGround((byte)vehicle.Situation) || !(vehicle.GetSurfaceSpeed() < StillMps))
            return new SeatCheck(false, "THE TOWER IS NOT STANDING STILL ON THE GROUND", offset, anchor.Pad);
        if (!(offset <= SeatRangeM))
            return new SeatCheck(false, $"THE TOWER IS {offset:0} M FROM {anchor.Pad.ToUpperInvariant()}, MORE THAN {SeatRangeM:0} M", offset, anchor.Pad);
        // Another tower counts too: a seat must never put one tower into another.
        if (CraftAtPad(vehicle, padCce, towersToo: true) is { } craft)
            return new SeatCheck(false, $"'{craft.Id}' IS WITHIN {PadClearM:0} M OF THE PAD", offset, anchor.Pad);
        return new SeatCheck(true, "", offset, anchor.Pad);
    }

    /// <summary>
    /// A stack at the tower's pad, or null: the tower's own craft when a stack stands on its mount (the craft holds a
    /// site part and parts that are not site parts), else another craft, not only site parts, within
    /// <see cref="PadClearM"/> of the pad.
    /// </summary>
    internal static Vehicle? CraftAtPad(TowerHandle t)
    {
        if (AnchorOf(t) is not { } anchor)
            return null;
        if (anchor.Site && !TowerRegistry.OnlySiteParts(t.Vehicle.Parts))
            return t.Vehicle;
        return TryPad(t.Vehicle, anchor.Pad, anchor.Label, out _, out double3 padCce) ? CraftAtPad(t.Vehicle, padCce, towersToo: false) : null;
    }

    private static Vehicle? CraftAtPad(Vehicle tower, double3 padCce, bool towersToo)
    {
        CelestialSystem? system = Universe.CurrentSystem;
        if (system == null)
            return null;
        foreach (Astronomical other in system.All.AsSpan())
        {
            if (other is not Vehicle craft || craft.IsDisposed || ReferenceEquals(craft, tower) || !ReferenceEquals(craft.Parent, tower.Parent))
                continue;
            if (HorizontalDistance(craft.GetPositionCce(), padCce) < PadClearM + craft.BoundingSphereRadiusBody
                && (towersToo || !TowerRegistry.OnlySiteParts(craft.Parts)))
                return craft;
        }
        return null;
    }

    /// <summary>Another usable tower whose booster axis stands within <see cref="SamePadM"/> of the same pad, or null.</summary>
    internal static TowerHandle? OtherTowerAtPad(TowerHandle t)
    {
        if (AnchorOf(t) is not { } anchor || !TryPad(t.Vehicle, anchor.Pad, anchor.Label, out _, out double3 padCce))
            return null;
        if (!(HorizontalDistance(AxisCce(t.Vehicle, anchor), padCce) <= SamePadM))
            return null;
        foreach (TowerHandle other in LaunchTowers.Loaded)
        {
            if (ReferenceEquals(other.Part, t.Part) || !other.Usable || !ReferenceEquals(other.Vehicle.Parent, t.Vehicle.Parent)
                || AnchorOf(other) is not { } theirs || !string.Equals(theirs.Pad, anchor.Pad, StringComparison.Ordinal))
                continue;
            if (HorizontalDistance(AxisCce(other.Vehicle, theirs), padCce) <= SamePadM)
                return other;
        }
        return null;
    }

    private static void TrySeat(TowerHandle t)
    {
        Vehicle vehicle = t.Vehicle;
        if (AnchorOf(t) is not { } anchor || !TryPad(vehicle, anchor.Pad, anchor.Label, out Celestial? body, out _) || body == null
            || body.GetLocation(anchor.Pad) is not { } site)
            return;
        // The axis in the craft's assembly frame, from its centre of mass; after the teleport X is up, Y east and Z north.
        double3 axis = LaunchTowers.TowerToVehicleAsmb(anchor.Part, TowerState.ToGame(anchor.Axis));
        double3 off = axis - vehicle.CenterOfMassAsmb;
        if (!SeatMath.TryTeleportTarget(site.Latitude.ToDegrees(), site.Longitude.ToDegrees(), off.Y, off.Z, body.MeanRadius,
                out double latDeg, out double lonDeg))
            return;
        vehicle.TeleportToLocation(body, latDeg, lonDeg);
        Log.Info($"SEAT TOWER moves '{vehicle.Id}' so the booster axis of its {(anchor.Site ? "site part" : "tower")} '{anchor.Label}' stands on '{anchor.Pad}' (the axis is {off.Y:0.00} m east and {off.Z:0.00} m north of its centre of mass).");
    }

    // The pad landmark on the craft's body, as a point of that body's CCE frame at its mean radius.
    private static bool TryPad(Vehicle vehicle, string pad, string label, out Celestial? body, out double3 padCce)
    {
        padCce = default;
        body = vehicle.Parent as Celestial;
        if (body == null || pad.Length == 0)
            return false;
        LocationReference? site = body.GetLocation(pad);
        if (site == null)
        {
            Log.WarnOnce($"pad:{label}:{body.Id}",
                $"'{label}' names pad '{pad}', which is no landmark of {body.Id}, so SEAT TOWER cannot run there.");
            return false;
        }
        padCce = body.MeanRadius * body.GetDirCcfFromLatLon(site.Latitude.ToDegrees(), site.Longitude.ToDegrees()).Transform(body.GetCcf2Cce());
        return true;
    }

    private static double3 AxisCce(Vehicle vehicle, SeatAnchor anchor)
        => LaunchTowers.TowerToCce(vehicle, anchor.Part, TowerState.ToGame(anchor.Axis));

    // The distance along the ground: the part of the separation across the pad's vertical.
    private static double HorizontalDistance(double3 pointCce, double3 padCce)
    {
        double3 up = padCce.Normalized();
        double3 d = pointCce - padCce;
        return (d - double3.Dot(d, up) * up).Length();
    }
}
