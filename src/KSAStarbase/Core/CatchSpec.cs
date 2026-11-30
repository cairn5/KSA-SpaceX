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
/// <item>The standoff: the arms wait at <see cref="StandoffM"/> from the ship axis when armed, and close from there to
/// <see cref="GapM"/> off the hull, each at its own rate on the time to go (CatchCore.DueLeadS). <see cref="CloseSlope"/>
/// and <see cref="BlendM"/> shape the old closing line by height (<see cref="Funnel"/>), which the arms no longer fly
/// (2026-11-29): still read, for the declared files and the replays' what-if.</item>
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

    /// <summary>
    /// The arms' standoff by default, m from the ship axis: wide, 7.5 m off the 4.5 m hull and 4.5 m past its aft flaps
    /// (2026-11-29, the user: "the chopsticks start too narrow, too close together"; the 8.6 m standoff left AFC's
    /// keep-out boxes 0.1 m from a hull on the axis, 12 m leaves it 3.5 m at no cost to the plan, r5-afc-design). The arms
    /// close from here on the time to go, so a wide start no longer closes late, as the 10.5 m one did on its height line.
    /// </summary>
    public const double DefaultStandoffM = 12.0;

    /// <summary>
    /// The old closing line's slope by default (no longer flown, see <see cref="StandoffM"/>): 1:4, a quarter of a metre of gap per metre of the catch point's descent. The
    /// user's first y = x line asked the pads for the ship's own descent rate (9-13 m/s on the line in the 2026-11-29
    /// catches) where the arms give 3.8 m/s (0.85 of 12 deg/s at the 21.5 m pad), so they ran metres behind it. From
    /// the 4.1 m start gap a quarter slope starts the line at a catch point 16.25 m up, as the aft flaps (the hull's lowest
    /// 9 m) leave the arms' band, and asks the pads for a quarter of the descent rate.
    /// </summary>
    public const double DefaultCloseSlope = 0.25;

    /// <summary>The closing line's slope, gap per metre of the catch point's descent (<c>closeSlope</c>; 1 is the user's first y = x line).</summary>
    public double CloseSlope { get; init; } = DefaultCloseSlope;

    /// <summary>The funnel's target distance from the ship axis to each arm's pad face, for a hull of radius <paramref name="r"/> with its catch point <paramref name="dz"/> above the datum.</summary>
    public double Funnel(double dz, double r) => CatchGeometry.Funnel(dz, r, GapM, BlendM, StandoffM, CloseSlope);

    /// <summary>The catch point's height above the datum where the closing line meets the standoff (above it the arms wait), m.</summary>
    public double FunnelTopDz(double r) => GapM + Math.Max(0.0, StandoffM - r - GapM) / CloseSlope;

    /// <summary>The arms' sprung rail caps (<see cref="CatchStrips"/>): the spring's settings (<c>railCap*</c>); a stroke of 0 turns it off.</summary>
    public StripSpec Strips { get; init; } = StripSpec.Default;

    /// <summary>
    /// The translate actuators that pose each arm's rail cap for the eye (<c>railCapPort</c>, <c>railCapStbd</c>), or empty.
    /// The spring is a force on the ship whether or not they exist: a tower whose prefab has no rail caps yet runs the
    /// spring with nothing to show it.
    /// </summary>
    public string RailCapPort { get; init; } = "";

    /// <inheritdoc cref="RailCapPort"/>
    public string RailCapStarboard { get; init; } = "";

    /// <summary>The snug and the pads' spring (<see cref="CatchPads"/>): how close the pads close on the hull before the pins reach the rail caps, and what they push; a cap of 0 turns the spring off.</summary>
    public PadSpringSpec Pads { get; init; } = PadSpringSpec.Default;

    /// <summary>
    /// The pair rule (2026-11-29, the user: the two arms rotate together, so both can move without moving relative to one
    /// another): each arm may close past its rest pose as far as its own range (a swing of the pair toward an off-axis
    /// ship), but the two rail faces never come nearer each other than this, m (<see cref="CatchGeometry.PairGap"/>, at the
    /// rail's root and tip and the pads). <c>pairClearM</c>; 0 turns the rule off.
    /// </summary>
    public double PairClearM { get; init; } = DefaultPairClearM;

    /// <summary>The pair rule's clearance by default, m (the tower's record declares it: tools/blender/starbase/build_starbase.py).</summary>
    public const double DefaultPairClearM = 1.0;

    /// <summary>The rail's run along the arm from the hinge, m: where the pair rule measures the faces' gap (<c>railRootAlongM</c>, <c>railTipAlongM</c>; Bundle measures them from the rail's collider).</summary>
    public double RailRootAlongM { get; init; } = 9.0;

    /// <inheritdoc cref="RailRootAlongM"/>
    public double RailTipAlongM { get; init; } = 35.0;
}

/// <summary>
/// The snug and the pads' spring, from [[catchArms]] (2026-11-29, the user: "the arm should actually make contact with the
/// booster slightly below the pins, and then basically hold position"). In CLOSE, once the pins are within a metre of the
/// strip tops with both arms on their floor, the arms close from <see cref="CatchArmsSpec.GapM"/> to <see cref="SnugGapM"/>
/// off the hull (the pads look touching) and hold a cradle about where the ship is (no carry back to the catch axis).
/// The touch is a force, as the strips' is (a collider posed into a lit, hovering hull arrests it rigidly, and AFC does not
/// read a vehicle contact as its own): each pad pushes the hull horizontally once it is within <see cref="RangeM"/>,
/// k (range - gap) plus a damper on the closing speed, never pulling, at most <see cref="CapN"/>. A centred ship is squeezed
/// equally from both sides, so only an offset pushes, and gently: at the defaults each pad squeezes her with its cap at the
/// snug gap, and a hull off the cradle meets 300 kN/m from the far pad's spring easing off, at most 15 kN (1.5 % of a
/// 100 t ship's weight) from 5 cm off, where the far arm starts to follow her (CatchCore.HoldSlackM). The analyst's first
/// numbers (0.12 m, 100 kN/m) held her at 5 kN at most, under what a ship leaned on at 0.08 m/s² needs.
/// </summary>
internal sealed record PadSpringSpec(double RangeM, double Stiffness, double Damping, double CapN, double SnugGapM)
{
    public static readonly PadSpringSpec Default = new(0.07, 300e3, 150e3, 15e3, 0.02);

    /// <summary>The spring is on (a cap and a stiffness above zero, and a range past the snug gap).</summary>
    public bool Enabled => CapN > 0.0 && Stiffness > 0.0 && RangeM > SnugGapM;
}

/// <summary>
/// The sprung rail caps' settings, from [[catchArms]] railCap* (reports/catch-shock-strips-design.md section 3, where it was a strip): a cap
/// rides <see cref="StrokeM"/> above each rail top, and a ship's pins coming down on it meet a spring that carries
/// <see cref="Support"/> of her weight fully compressed (k = Support W / stroke), critically damped by default
/// (<see cref="DampingRatio"/>; c = 2 zeta sqrt(k M)), the damper ramped in over <see cref="RampM"/> so the first touch
/// is no force step. <see cref="Friction"/> caps the sideways drag of the cap under a sliding pin (mu Fn), and
/// <see cref="FadeS"/> is how long the spring takes to hand the whole weight to the rails once they carry the pins.
/// Support below 1 puts the spring's rest point just below the rail top (stroke / Support, 0.42 m for 0.95), so a
/// critically damped approach reaches the rail at about 0.08 m/s instead of creeping toward it for ever. The stroke is
/// at most 0.46 m by AFC's drop rule (a 0.40 m drop is 2.8 m/s, under its 3 m/s safe drop); 0.40 m by default.
/// </summary>
internal sealed record StripSpec(double StrokeM, double Support, double DampingRatio, double RampM, double Friction, double FadeS)
{
    public static readonly StripSpec Default = new(0.40, 0.95, 1.0, 0.05, 0.95, 1.0);

    /// <summary>The sprung rail is on (a stroke above zero).</summary>
    public bool Enabled => StrokeM > 0.0;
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
