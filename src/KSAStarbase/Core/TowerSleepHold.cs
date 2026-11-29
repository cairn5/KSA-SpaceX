namespace KSAStarbase;

/// <summary>
/// The pure rule behind <c>TowerSleepPatch</c>: what sleep threshold a craft's Bepu body gets, so that a tower held
/// awake is never put to sleep by Bepu (and so on rails by KSA for one frame), and gets KSA's own threshold back
/// when it is let go.
///
/// Bepu (PoseIntegrator.UpdateSleepCandidacy) counts the steps a body's velocity heuristic stays at or below its
/// BodyActivity.SleepThreshold; once the count reaches MinimumTimestepsUnderThreshold (KSA: 255 for a craft) the body
/// is a sleep candidate, and Simulation.Sleep, the first stage of the next timestep, sleeps its island. The heuristic
/// is never negative, so a negative threshold means the body never becomes a candidate (KSA does the same for a
/// kitten on a ladder or swimming, with -1). KSA gives every craft body 0.005 (ConstraintSim.AddVehicle) and never
/// rewrites it for a craft that is not a kitten.
///
/// A held body gets <see cref="HoldThreshold"/>, a negative value no one else uses, so the release puts back
/// <see cref="StockThreshold"/> only on a body this rule held, and leaves any other threshold alone. When the hold is
/// set, the step count and the candidate flag are cleared too: Simulation.Sleep runs before the next candidacy
/// update, so a body that was already a candidate would otherwise still sleep once.
/// </summary>
internal static class TowerSleepHold
{
    /// <summary>KSA's sleep threshold for a craft body (ConstraintSim.AddVehicle's BodyActivityDescription).</summary>
    public const float StockThreshold = 0.005f;

    /// <summary>The held body's threshold: negative, so it never sleeps; distinct from KSA's kitten value (-1).</summary>
    public const float HoldThreshold = -0.005f;

    /// <summary>What to do with a body's activity.</summary>
    public enum Action : byte
    {
        /// <summary>Leave it as it is.</summary>
        None,

        /// <summary>Set <see cref="HoldThreshold"/>, and clear the step count and the candidate flag.</summary>
        Hold,

        /// <summary>Set <see cref="StockThreshold"/> back.</summary>
        Release,
    }

    /// <summary>
    /// The action for a body: <paramref name="held"/> when its craft's tree is one the towers keep awake,
    /// <paramref name="isKitten"/> for a kitten (KSA manages a kitten's threshold itself), and its threshold now.
    /// </summary>
    public static Action Decide(bool held, bool isKitten, float threshold)
    {
        if (isKitten)
            return Action.None;
        bool ours = threshold == HoldThreshold;
        if (held)
            return ours ? Action.None : Action.Hold;
        return ours ? Action.Release : Action.None;
    }

    /// <summary>Whether a body with this threshold can ever become a sleep candidate (the heuristic is never negative).</summary>
    public static bool CanSleep(float threshold) => threshold >= 0f;
}
