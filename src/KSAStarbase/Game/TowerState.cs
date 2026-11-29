using System.Runtime.CompilerServices;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>Who set a tower's commands last. A manual move, a preset or STOP takes the tower back from a tracker, as the stock pilot does when overriding.</summary>
internal enum TowerOwner
{
    Manual,
    Preset,
    Tracker,
}

/// <summary>
/// A catch tracker, or anything else that steers a tower each frame. Once it has claimed a tower
/// (<see cref="LaunchTowers.Claim"/>), <see cref="Update"/> runs on the main thread in every tick, before the
/// limiter steps, and may set commands with <see cref="TowerOwner.Tracker"/> and the token it claimed with. It
/// stops being called when a manual move, a preset or STOP takes the tower back, or when it throws.
/// </summary>
internal interface ITowerTracker
{
    void Update(TowerHandle tower, double dt);
}

/// <summary>
/// The runtime state of one tower part: the subparts its actuators move, their pivots, the motion and the pose last
/// applied. It is keyed on the full <see cref="Part"/> object, so a rename, a split or a docking merge needs
/// nothing, because those move the same Part objects into a new tree. It binds on first use and never again: a part
/// that does not bind stays as loaded for the life of the part, with one log line. Main thread only.
/// </summary>
internal sealed class TowerState
{
    private static readonly ConditionalWeakTable<Part, TowerState> States = new();

    public readonly TowerSpec Spec;
    public readonly Part Part;

    /// <summary>
    /// The subpart each actuator moves, by actuator index; null for a catch strip the prefab does not have (its spring
    /// still pushes, with nothing to show it). Empty when the part did not bind.
    /// </summary>
    public readonly Part?[] Subparts;

    /// <summary>The subparts below the moved ones, if any: their cached vehicle-frame values go stale with their parent's, so a pose clears and refills them too.</summary>
    public readonly Part[] Riders;

    /// <summary>The pivot of each actuator, in the part's assembly frame.</summary>
    public readonly TowerVec3[] Pivots;

    public readonly TowerMotion Motion;

    /// <summary>The values the subparts are posed at now.</summary>
    public readonly double[] Applied;

    /// <summary>Why the part did not bind, or empty when it did.</summary>
    public readonly string Refused;

    public bool Bound => Refused.Length == 0;

    /// <summary>A pose is owed whatever the quanta say.</summary>
    public bool PoseDirty;

    /// <summary>Sim time of the last step that moved an actuator.</summary>
    public double LastMoveSim = double.NegativeInfinity;

    /// <summary>Held by time warp in the last tick.</summary>
    public bool Held;

    /// <summary>Another loaded craft was near the tower in the last tick, so the contact rates applied.</summary>
    public bool NearContact;

    public TowerOwner Owner = TowerOwner.Manual;

    /// <summary>The token a tracker claimed the tower with, while <see cref="Owner"/> is <see cref="TowerOwner.Tracker"/>.</summary>
    public object? OwnerToken;

    /// <summary>The tracker that runs each tick, while it holds the tower.</summary>
    public ITowerTracker? Tracker;

    public int PoseCount;

    /// <summary>A catch holds a ship on this tower (<see cref="LaunchTowers.SetCaught"/>): the arms may not open and the carriage may not move.</summary>
    public bool Caught;

    /// <summary>While <see cref="Caught"/>: the actuators that may not open, and those that may not move.</summary>
    public int[] CaughtArms = [];
    public int[] CaughtFrozen = [];

    private TowerState(TowerSpec spec, Part part, Part?[] subparts, Part[] riders, TowerVec3[] pivots, string refused)
    {
        Spec = spec;
        Part = part;
        Subparts = subparts;
        Riders = riders;
        Pivots = pivots;
        Refused = refused;
        Motion = new TowerMotion(spec.Actuators.Length);
        Applied = new double[spec.Actuators.Length];
    }

    /// <summary>Whether any actuator is moving or has a command it has not reached.</summary>
    public bool Busy
    {
        get
        {
            if (Motion.Moving)
                return true;
            for (int i = 0; i < Motion.Count; i++)
                if (Motion.Command[i] != Motion.Current[i])
                    return true;
            return false;
        }
    }

    /// <summary>The state of a declared tower part, bound on the first call.</summary>
    internal static TowerState For(Part part, TowerSpec spec)
    {
        if (States.TryGetValue(part, out TowerState? state) && ReferenceEquals(state.Spec, spec))
            return state;
        state = Bind(part, spec);
        States.AddOrUpdate(part, state);
        return state;
    }

    /// <summary>The state of a part that was already bound or refused, or null.</summary>
    internal static TowerState? Existing(Part part) => States.TryGetValue(part, out TowerState? state) ? state : null;

    // Every actuator needs exactly one direct subpart with its template id, which is the SubPart Ref of the part's
    // definition. A part with a KeyframeAnimationModule is refused: stock ApplyAnimationTransforms puts every subpart
    // outside its clip back to its rest pose whenever it applies, which would undo the poses.
    private static TowerState Bind(Part part, TowerSpec spec)
    {
        string where = $"tower part '{spec.PartId}' ({spec.Source})";
        if (part.SubtreeModules.Get<KeyframeAnimationModule>().Length > 0)
            return Refuse(part, spec, where, "it carries a part animation, which would undo the poses");

        ReadOnlySpan<Part> subParts = part.SubParts;
        var bound = new Part?[spec.Actuators.Length];
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            ActuatorSpec actuator = spec.Actuators[i];
            Part? found = null;
            int count = 0;
            for (int k = 0; k < subParts.Length; k++)
            {
                if (!string.Equals(subParts[k].Template?.Id, actuator.SubpartId, StringComparison.Ordinal))
                    continue;
                found ??= subParts[k];
                count++;
            }
            // A catch strip the prefab was built without (its declaration came first): the tower binds without it, and the
            // catch runs the strip's spring with nothing to show it.
            if (count == 0 && CatchRegistry.IsStrip(spec.PartId, actuator.Name))
            {
                Log.WarnOnce($"bind-strip:{spec.PartId}:{actuator.Name}",
                    $"Catch strip {actuator.Name} of {where} has no subpart '{actuator.SubpartId}' in the prefab, so it is not shown; its spring still works.");
                continue;
            }
            if (count != 1 || found == null)
                return Refuse(part, spec, where, count == 0
                    ? $"it has no subpart '{actuator.SubpartId}' for actuator {actuator.Name}"
                    : $"it has {count} subparts '{actuator.SubpartId}' for actuator {actuator.Name}, and one is needed");
            if (!ReferenceEquals(found.PartParent, part))
                return Refuse(part, spec, where, $"subpart '{actuator.SubpartId}' of actuator {actuator.Name} is not a direct subpart of the tower");
            bound[i] = found;
        }

        var riders = new List<Part>();
        foreach (Part? moved in bound)
            if (moved != null)
                AddDescendants(moved, riders, 0);

        TowerVec3[] pivots = TowerKinematics.Pivots(spec.Actuators, i => bound[i] is { } b ? ToTower(b.PositionParentAsmbSafe) : TowerVec3.Zero);
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            ActuatorSpec actuator = spec.Actuators[i];
            // Bundle puts each moving object's origin on its pivot, so a declared pivot away from the rest position is most likely an axis or frame mistake.
            double off = actuator.Pivot is TowerVec3 declared && bound[i] is { } b ? (declared - ToTower(b.PositionParentAsmbSafe)).Length() : 0.0;
            if (actuator.Kind == ActuatorKind.Hinge && off > 0.01)
                Log.WarnOnce($"pivot:{spec.PartId}:{actuator.Name}",
                    $"Actuator {actuator.Name} of {where} declares its pivot {off:0.###} m from its subpart's rest position. The declared pivot is used.");
        }
        Log.InfoOnce($"bound:{spec.PartId}", $"Tower '{spec.Name}' ({spec.PartId}) bound: {spec.Actuators.Length} actuator(s), {riders.Count} subpart(s) riding on them.");
        return new TowerState(spec, part, bound, riders.ToArray(), pivots, "");
    }

    private static void AddDescendants(Part parent, List<Part> into, int depth)
    {
        // Subparts nest a few levels at most; the bound keeps a malformed tree from running away.
        if (depth > 16)
            return;
        foreach (Part child in parent.SubParts)
        {
            into.Add(child);
            AddDescendants(child, into, depth + 1);
        }
    }

    private static TowerState Refuse(Part part, TowerSpec spec, string where, string why)
    {
        Log.WarnOnce($"bind:{spec.PartId}:{why}", $"{where} is left as loaded, because {why}.");
        return new TowerState(spec, part, [], [], [], why);
    }

    internal static TowerVec3 ToTower(double3 v) => new(v.X, v.Y, v.Z);

    internal static double3 ToGame(TowerVec3 v) => new(v.X, v.Y, v.Z);
}
