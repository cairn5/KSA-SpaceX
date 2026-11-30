using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>A tower part on a loaded craft, with its state.</summary>
internal readonly record struct TowerHandle(Vehicle Vehicle, Part Part, TowerState State)
{
    public TowerSpec Spec => State.Spec;

    public bool Usable => State.Bound && !Vehicle.IsDisposed;
}

/// <summary>
/// What the tower window, and later a catch tracker, use of the launch towers: the towers that are loaded, their
/// values in declaration units, commands and presets through the limiter, STOP, and an owner token, so a tracker can
/// hold a tower until a manual move takes it back. Setpoints are values of the declaration (offsets from the rest
/// pose); frames are the tower part's assembly frame (+X up, metres). The limiter and the interlocks always apply.
/// Main thread only.
/// </summary>
internal static class LaunchTowers
{
    /// <summary>The towers loaded in the last tick, bound or refused, in the order of the system's craft.</summary>
    internal static ReadOnlySpan<TowerHandle> Loaded => TowerActuators.Live;

    /// <summary>
    /// The usable towers within <paramref name="rangeM"/> of <paramref name="from"/>, nearest first, with their
    /// distance in metres. With no craft, every usable tower, at an unknown distance.
    /// </summary>
    internal static void Near(Vehicle? from, double rangeM, List<(TowerHandle Tower, double DistanceM)> into)
    {
        into.Clear();
        foreach (TowerHandle t in Loaded)
        {
            if (!t.Usable)
                continue;
            if (from == null || from.IsDisposed)
            {
                into.Add((t, double.NaN));
                continue;
            }
            if (ReferenceEquals(t.Vehicle, from))
            {
                into.Add((t, 0.0));
                continue;
            }
            if (!ReferenceEquals(t.Vehicle.Parent, from.Parent))
                continue;
            double d = (t.Vehicle.GetPositionCce() - from.GetPositionCce()).Length();
            if (d <= rangeM)
                into.Add((t, d));
        }
        into.Sort(static (a, b) => a.DistanceM.CompareTo(b.DistanceM));
    }

    /// <summary>The first usable tower on <paramref name="vehicle"/>.</summary>
    internal static bool TryGet(Vehicle vehicle, out TowerHandle tower)
    {
        foreach (TowerHandle t in Loaded)
        {
            if (ReferenceEquals(t.Vehicle, vehicle) && t.Usable)
            {
                tower = t;
                return true;
            }
        }
        tower = default;
        return false;
    }

    /// <summary>The current value of an actuator, in declaration units, or NaN for an unknown name.</summary>
    internal static double Value(TowerHandle t, string actuator)
        => t.Spec.IndexOf(actuator) is int i and >= 0 ? t.State.Motion.Current[i] : double.NaN;

    internal static double Velocity(TowerHandle t, string actuator)
        => t.Spec.IndexOf(actuator) is int i and >= 0 ? t.State.Motion.Velocity[i] : double.NaN;

    internal static double CommandOf(TowerHandle t, string actuator)
        => t.Spec.IndexOf(actuator) is int i and >= 0 ? t.State.Motion.Command[i] : double.NaN;

    /// <summary>
    /// Sets one command, clamped to its range. A manual command or a preset takes the tower back from a tracker; a
    /// tracker command needs the token it claimed the tower with. Returns whether the command was taken.
    /// </summary>
    internal static bool Command(TowerHandle t, int actuator, double value, TowerOwner owner, object? token = null)
    {
        if (!t.Usable || !MayCommand(t.State, owner, token) || (uint)actuator >= (uint)t.Spec.Actuators.Length || !double.IsFinite(value))
            return false;
        TowerLimiter.SetCommand(t.Spec, t.State.Motion, actuator, value);
        TakeOver(t.State, owner);
        return true;
    }

    internal static bool Command(TowerHandle t, string actuator, double value, TowerOwner owner, object? token = null)
        => Command(t, t.Spec.IndexOf(actuator), value, owner, token);

    internal static bool ApplyPreset(TowerHandle t, string preset, TowerOwner owner = TowerOwner.Preset, object? token = null)
    {
        if (!t.Usable || t.Spec.Preset(preset) is not { } p || !MayCommand(t.State, owner, token))
            return false;
        TowerLimiter.ApplyPreset(t.Spec, t.State.Motion, p);
        TakeOver(t.State, owner);
        return true;
    }

    /// <summary>STOP: every actuator stays where it is now, and a tracker loses the tower.</summary>
    internal static void Stop(TowerHandle t)
    {
        if (!t.Usable)
            return;
        TowerLimiter.Stop(t.State.Motion);
        TakeOver(t.State, TowerOwner.Manual);
    }

    /// <summary>
    /// A tracker takes the tower with its token, and with <paramref name="tracker"/> its Update runs in each tick
    /// before the limiter. A manual command, a preset or STOP takes it back. A claim replaces an earlier tracker's.
    /// </summary>
    internal static bool Claim(TowerHandle t, object token, ITowerTracker? tracker = null)
    {
        if (!t.Usable)
            return false;
        t.State.Owner = TowerOwner.Tracker;
        t.State.OwnerToken = token;
        t.State.Tracker = tracker;
        return true;
    }

    internal static void Release(TowerHandle t, object token)
    {
        if (t.State.Owner == TowerOwner.Tracker && ReferenceEquals(t.State.OwnerToken, token))
            TakeOver(t.State, TowerOwner.Manual);
    }

    /// <summary>
    /// A tracker poses one actuator this tick at <paramref name="value"/>, moving at <paramref name="velocity"/>
    /// (declaration units): Command = Current = value, so any takeover holds it where it is. The limiter then only
    /// keeps it inside its range and its interlock band, and it is posed at the fine quantum. While the tower holds a
    /// caught ship, the hold follows the driven arm (it may not open past where it was last driven). Needs the token
    /// the tracker claimed the tower with.
    /// </summary>
    internal static bool Drive(TowerHandle t, int actuator, object token, double value, double velocity)
    {
        if (!t.Usable || !MayCommand(t.State, TowerOwner.Tracker, token))
            return false;
        if (!TowerLimiter.Drive(t.Spec, t.State.Motion, actuator, value, velocity))
            return false;
        if (t.State.Caught)
            HoldCaught(t.State);
        return true;
    }

    /// <summary>
    /// The CAUGHT interlock, in the tower's state so that it outlives any takeover: while set, no command, preset,
    /// STOP or tracker fault opens a catch arm (each may not rise above its value when it was last driven) or moves
    /// what they ride on. Set by a catch at CONTACT, cleared only by its RELEASE (or FORCE RELEASE), or when the
    /// caught ship is gone. <paramref name="arms"/> are the actuators that may not open; <paramref name="frozen"/> may
    /// not move at all.
    /// </summary>
    internal static void SetCaught(TowerHandle t, bool caught, int[] arms, int[] frozen)
    {
        TowerState s = t.State;
        if (!caught)
        {
            s.Caught = false;
            s.CaughtArms = [];
            s.CaughtFrozen = [];
            TowerLimiter.Unlock(s.Motion);
            return;
        }
        s.Caught = true;
        s.CaughtArms = arms;
        s.CaughtFrozen = frozen;
        HoldCaught(s);
    }

    private static void HoldCaught(TowerState s)
    {
        TowerMotion m = s.Motion;
        foreach (int i in s.CaughtArms)
            if ((uint)i < (uint)m.Count)
                TowerLimiter.Lock(m, i, double.NaN, m.Current[i]);
        foreach (int i in s.CaughtFrozen)
            if ((uint)i < (uint)m.Count)
                TowerLimiter.Lock(m, i, m.Current[i], m.Current[i]);
    }

    /// <summary>The preset whose every command is the tower's command now, or null.</summary>
    internal static PresetSpec? CommandedPreset(TowerHandle t)
    {
        foreach (PresetSpec preset in t.Spec.Presets)
        {
            bool all = preset.Values.Length > 0;
            foreach ((int actuator, double value) in preset.Values)
                all &= Math.Abs(t.State.Motion.Command[actuator] - value) < TowerLimiter.Quantum(t.Spec.Actuators[actuator]);
            if (all)
                return preset;
        }
        return null;
    }

    private static bool MayCommand(TowerState s, TowerOwner owner, object? token)
        => owner != TowerOwner.Tracker || (s.Owner == TowerOwner.Tracker && token != null && ReferenceEquals(s.OwnerToken, token));

    internal static void TakeOver(TowerState s, TowerOwner owner)
    {
        if (owner == TowerOwner.Tracker)
            return;
        s.Owner = owner;
        s.OwnerToken = null;
        s.Tracker = null;
    }

    #region Frames

    /// <summary>
    /// A point of the parent body's CCE frame in the tower part's assembly frame. The craft's position is its
    /// centre of mass, and Asmb2Cce (the body frame's rotation) turns its assembly frame.
    /// </summary>
    internal static double3 CceToTower(Vehicle vehicle, Part part, double3 cce)
    {
        double3 asmb = (cce - vehicle.GetPositionCce()).Transform(vehicle.Asmb2Cce.Inverse()) + vehicle.CenterOfMassAsmb;
        return (asmb - part.PositionVehicleAsmb).Transform(part.Asmb2VehicleAsmb.Inverse());
    }

    internal static double3 CceToTower(TowerHandle t, double3 cce) => CceToTower(t.Vehicle, t.Part, cce);

    /// <summary>A point of the tower part's assembly frame in the parent body's CCE frame.</summary>
    internal static double3 TowerToCce(Vehicle vehicle, Part part, double3 local)
        => (TowerToVehicleAsmb(part, local) - vehicle.CenterOfMassAsmb).Transform(vehicle.Asmb2Cce) + vehicle.GetPositionCce();

    internal static double3 TowerToCce(TowerHandle t, double3 local) => TowerToCce(t.Vehicle, t.Part, local);

    /// <summary>A point of the tower part's assembly frame in the craft's assembly frame.</summary>
    internal static double3 TowerToVehicleAsmb(Part part, double3 local) => local.Transform(part.Asmb2VehicleAsmb) + part.PositionVehicleAsmb;

    #endregion
}
