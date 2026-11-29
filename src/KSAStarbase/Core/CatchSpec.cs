namespace KSAStarbase;

/// <summary>
/// The physical drive of one catch arm, the same for both: the arm's inertia about its hinge (kg m^2), the motor's
/// torque limit (N m), the viscous loss (N m s/rad), the catch speed limit (deg/s; the motor's torque tapers from
/// half of it to none at it) and the first-order lag of the torque (s). The catch integrates these itself
/// (<see cref="ArmPlant"/>); the limiter's rate and accel still govern every manual move.
/// </summary>
internal sealed record ArmDriveSpec(double Inertia, double Torque, double Damping, double CatchRateDeg, double LagS)
{
    public static readonly ArmDriveSpec Default = new(7.5e7, 3.18e7, 2e6, 12.0, 0.05);

    public double CatchRateRad => CatchRateDeg * TowerKinematics.DegToRad;
}

/// <summary>
/// The clamp: the force each arm holds on the hull once the ship is seated (N, and the most the window offers),
/// the slow trim of the motor torque from the measured force (/s), the filter on that force (s), the caps on the
/// posed interference (m) and its rate (m/s), and the contact spring of the game's solver (Hz), which sets the
/// stiffness estimate k = m_eff (2 pi Hz)^2.
/// </summary>
internal sealed record ClampSpec(double DefaultN, double MaxN, double GainPerS, double FilterS, double MaxDeltaM, double MaxDeltaRateMps, double ContactHz, double RampS)
{
    public static readonly ClampSpec Default = new(100e3, 300e3, 0.8, 0.25, 0.25e-3, 0.05e-3, 30.0, 2.0);
}

/// <summary>
/// The catch arms of one tower part, from a [[catchArms]] table (<see cref="CatchDeclarationFile"/>). The two arms are
/// hinge actuators of that tower, named <see cref="Port"/> and <see cref="Starboard"/>, whose display angle
/// (displayBase + value) is the arm's angle from the tower's +Y in degrees, opening positive, as the Starbase arms'
/// is. The arm frame: the hinge pivot of each actuator (it rides the carriage), the arm running out along the
/// display angle, and the arm's inner surfaces offset from the hinge line on the far side from the ship axis.
/// <list type="bullet">
/// <item><see cref="DatumUpM"/>: the rail top (the datum the pins seat on) above the hinge pivot, along tower +X.</item>
/// <item><see cref="RailFaceM"/>: the rail's inner face, its distance from the hinge line.</item>
/// <item>The pad: a sphere of <see cref="PadRadiusM"/> whose centre is <see cref="PadAlongM"/> out along the arm,
/// <see cref="PadUpM"/> above the datum and <see cref="PadOffsetM"/> from the hinge line.</item>
/// <item><see cref="ArmTopM"/> and <see cref="ArmBottomM"/>: the arm's inner faces' extent about the datum.</item>
/// <item>The funnel: the arms wait at <see cref="StandoffM"/> from the ship axis when armed, close on the user's
/// y = x line to <see cref="GapM"/> off the hull, rounded with a parabola <see cref="BlendM"/> long.</item>
/// </list>
/// The catch target is the tower's booster axis (its Y and Z; <see cref="TowerSpec.BoosterAxis"/>).
/// </summary>
internal sealed record CatchArmsSpec(
    string PartId,
    string Port,
    string Starboard,
    double DatumUpM,
    double RailFaceM,
    double PadAlongM,
    double PadUpM,
    double PadOffsetM,
    double PadRadiusM,
    double ArmTopM,
    double ArmBottomM,
    double StandoffM,
    double GapM,
    double BlendM,
    ArmDriveSpec Drive,
    ClampSpec Clamp,
    string Source)
{
    /// <summary>The pad's innermost point from the hinge line.</summary>
    public double PadFaceM => PadOffsetM - PadRadiusM;
}

/// <summary>
/// A ship's catch pins, declared for one of its parts in a [[catchPoint]] table (<see cref="CatchDeclarationFile"/>).
/// Every coordinate is in that part's assembly frame (KSA: +X up the ship). The ship's axis runs through
/// (0, <see cref="AxisY"/>, <see cref="AxisZ"/>) along <see cref="Up"/>; the two pins stand out either side along
/// <see cref="PinLine"/>. Each pin's collider is a sphere of <see cref="PinSphereR"/> whose lowest point is at
/// <see cref="PinUndersideX"/> along the axis and whose tip reaches <see cref="PinReachM"/> from the axis; its centre
/// sits <see cref="PinCentreZ"/> off the pin line along Up x PinLine. The hull is a cylinder of
/// <see cref="BodyRadiusM"/>. The catch point, where the user's funnel meets the hull, is
/// <see cref="OffsetBelowPinsM"/> below the pins' underside. <see cref="FlapParts"/> are the part ids of the flaps,
/// for audits.
/// </summary>
internal sealed record CatchPointSpec(
    string PartId,
    string Name,
    double AxisY,
    double AxisZ,
    TowerVec3 Up,
    TowerVec3 PinLine,
    double PinUndersideX,
    double PinReachM,
    double PinSphereR,
    double PinCentreZ,
    double BodyRadiusM,
    double OffsetBelowPinsM,
    string[] FlapParts,
    string Source)
{
    /// <summary>The catch point along the axis, part frame X.</summary>
    public double CatchX => PinUndersideX - OffsetBelowPinsM;

    /// <summary>A pin sphere's centre from the axis, along the pin line.</summary>
    public double PinCentreOut => PinReachM - PinSphereR;

    /// <summary>The catch point in the part's frame.</summary>
    public TowerVec3 CatchPoint => new TowerVec3(0.0, AxisY, AxisZ) + Up * CatchX;

    /// <summary>The Starship's hull below its catch point (the base at nose X -33.0), m: the default when a catch point declares none.</summary>
    public const double DefaultHullBelowM = 33.0;

    /// <summary>The Starship's hull above its catch point (the tip at nose X +17.785), m.</summary>
    public const double DefaultHullAboveM = 18.0;

    /// <summary>How far past the hull radius the Starship's aft flaps reach deployed square (hinges at the hull, 2.99 m plates), m.</summary>
    public const double DefaultFlapReachM = 3.0;

    /// <summary>How far the hull runs down the axis from the catch point, m (<c>hullBelowM</c>): with <see cref="HullAboveM"/>, when it is alongside the arms.</summary>
    public double HullBelowM { get; init; } = DefaultHullBelowM;

    /// <summary>How far the hull runs up the axis from the catch point, m (<c>hullAboveM</c>).</summary>
    public double HullAboveM { get; init; } = DefaultHullAboveM;

    /// <summary>How far past <see cref="BodyRadiusM"/> anything on the hull (flaps, fins) can reach, m (<c>flapReachM</c>).</summary>
    public double FlapReachM { get; init; } = DefaultFlapReachM;
}
