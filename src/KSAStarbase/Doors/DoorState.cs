using System.Runtime.CompilerServices;
using KSA;

namespace KSAStarbase.Doors;

/// <summary>
/// The doors of one part: each door's subparts, bound once, and its angle (0 closed, as built) and target, degrees.
/// Keyed on the Part, so a load (new Part objects) starts afresh. A part is refused, and left as loaded, when a door's
/// subpart is missing, placed more than once or not a direct subpart, or the part carries a part animation (stock
/// ApplyAnimationTransforms puts subparts back to their rest pose, which would undo the doors' poses).
/// </summary>
internal sealed class DoorState
{
    private static readonly ConditionalWeakTable<Part, DoorState> States = new();

    public readonly Part Part;
    public readonly DoorSpec[] Doors;
    public readonly Part[][] Subparts;
    public readonly Part[] Riders;
    public readonly double[] Angle;
    public readonly double[] Target;
    public readonly double[] Applied;
    public readonly string Refused;
    public double LastMoveSim = double.NegativeInfinity;
    public bool PoseDirty;

    public bool Bound => Refused.Length == 0;

    /// <summary>Whether a door is still on its way to its target.</summary>
    public bool Busy
    {
        get
        {
            for (int i = 0; i < Doors.Length; i++)
                if (Angle[i] != Target[i])
                    return true;
            return false;
        }
    }

    private DoorState(Part part, DoorSpec[] doors, Part[][] subparts, Part[] riders, string refused)
    {
        Part = part;
        Doors = doors;
        Subparts = subparts;
        Riders = riders;
        Refused = refused;
        Angle = new double[doors.Length];
        Target = new double[doors.Length];
        Applied = new double[doors.Length];
    }

    internal static DoorState For(Part part, DoorSpec[] doors)
    {
        if (States.TryGetValue(part, out DoorState? state) && ReferenceEquals(state.Doors, doors))
            return state;
        state = Bind(part, doors);
        States.AddOrUpdate(part, state);
        return state;
    }

    internal static DoorState? Existing(Part part) => States.TryGetValue(part, out DoorState? state) ? state : null;

    private static DoorState Bind(Part part, DoorSpec[] doors)
    {
        string where = $"part '{part.Template?.Id}'";
        if (part.SubtreeModules.Get<KeyframeAnimationModule>().Length > 0)
            return Refuse(part, doors, where, "it carries a part animation, which would undo the door poses");
        ReadOnlySpan<Part> subParts = part.SubParts;
        var bound = new Part[doors.Length][];
        var riders = new List<Part>();
        for (int d = 0; d < doors.Length; d++)
        {
            DoorSpec door = doors[d];
            bound[d] = new Part[door.Subparts.Length];
            for (int s = 0; s < door.Subparts.Length; s++)
            {
                Part? found = null;
                int count = 0;
                for (int k = 0; k < subParts.Length; k++)
                {
                    if (!string.Equals(subParts[k].Template?.Id, door.Subparts[s], StringComparison.Ordinal))
                        continue;
                    found ??= subParts[k];
                    count++;
                }
                if (count != 1 || found == null)
                    return Refuse(part, doors, where, $"it has {count} subparts '{door.Subparts[s]}' for door {door.Name}, and one is needed");
                if (!ReferenceEquals(found.PartParent, part))
                    return Refuse(part, doors, where, $"subpart '{door.Subparts[s]}' of door {door.Name} is not a direct subpart");
                bound[d][s] = found;
                AddDescendants(found, riders, 0);
            }
        }
        Log.InfoOnce($"doors-bound:{part.Template?.Id}", $"Doors: {where} bound, {doors.Length} door(s).");
        return new DoorState(part, doors, bound, riders.ToArray(), "");
    }

    private static void AddDescendants(Part parent, List<Part> into, int depth)
    {
        if (depth > 16)
            return;
        foreach (Part child in parent.SubParts)
        {
            into.Add(child);
            AddDescendants(child, into, depth + 1);
        }
    }

    private static DoorState Refuse(Part part, DoorSpec[] doors, string where, string why)
    {
        Log.WarnOnce($"doors-bind:{part.Template?.Id}:{why}", $"Doors: {where} is left as loaded, because {why}.");
        return new DoorState(part, doors, [], [], why);
    }
}
