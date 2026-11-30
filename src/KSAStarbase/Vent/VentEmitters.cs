using System.Runtime.CompilerServices;
using Brutal.Numerics;
using KSA;
using KSA.Rendering.Particles;
using Emitter = KSA.Rendering.Particles.ParticleEmitter<KSA.Rendering.Particles.ParticleUpdateData, KSA.Rendering.Particles.ParticleRenderData>;
using Handle = KSA.Rendering.Particles.ParticleEmitter<KSA.Rendering.Particles.ParticleUpdateData, KSA.Rendering.Particles.ParticleRenderData>.Handle;

namespace KSAStarbase.Vent;

/// <summary>
/// The vent emitters' lifecycle, all on the main thread. Each vent (one per Starship body, two with the mirror pair)
/// is several emitters from the game's shared pool sharing one placement: a core jet from KSAStarship_VentCore and
/// up to four wisp strands from KSAStarship_VentPlume (<see cref="VentRules.LayerPlan"/>), each attached to the body
/// part the way the stock thruster sparks attach and given its layer's values of <see cref="VentFeature.Settings"/>
/// each frame. At most <see cref="VentSettings.MaxEmitters"/> are alive at once; a layer past that, or refused by a
/// full pool, is left out (the pool refusal is retried once a second) and the rest of the vent runs without it.
///
/// A volumetric particle is a lumpy sphere at any size, so the look comes from overlap. Three things feed it: a spawn
/// delegate that wraps the stock Fountain, staggering each frame's particles back through the frame step (no more
/// clumps v/fps apart), skewing their sizes small and kicking them sideways; a meander that swings each layer's axis
/// and speed on its own slow noise every frame, so the strands sway into ribbons; and Particle Quality and camera
/// distance LOD that trade rate for size.
///
/// The per-frame hook is a postfix on Vehicle.SpawnParticles, which the game calls for each vehicle in the frame
/// just before it updates the emitters. An emitter not seen for <see cref="VentRules.StaleFrames"/> frames (its craft
/// left the frame, control moved, the mirror or a strand was switched off, the part was destroyed) is stopped by the
/// sweep.
///
/// Stopping is ForceSpawningComplete, never RemoveEmitter: the vehicle keeps the handle in its own list, so a plume
/// that is trailing out still gets the floating-origin shifts and is handed off if the craft is destroyed, and the
/// vehicle drops the handle itself once the slot resets. That is what the stock ice stop does.
/// </summary>
internal static class VentEmitters
{
    /// <summary>The window says the per-frame hook is not firing after this many frames without it.</summary>
    internal const ulong HookSilentFrames = 30;

    private const long SpawnRetryMs = 1000;

    private sealed class VentState
    {
        public Vehicle? Vehicle;
        public Part Part = null!;
        public int Side;
        public int Layer;
        public Handle Handle;
        public bool HasHandle;
        public ulong LastSeenFrame = ulong.MaxValue;
        public long NextSpawnTryMs;
        public double CentreDeg = double.NaN;
        public bool HasPose;

        // The meander's own clock (sim time, so it holds while paused) and phases.
        public double Time;
        public VentPhases Phases;

        // What the spawn delegate reads, written each frame by Apply.
        public float Dt;
        public float Skew = 1f;
        public float LateralJitter;
        public Func<Emitter, ParticleUpdateData?>? SpawnLogic;
    }

    // Keys by the part object itself: Part's own equality must not merge two parts.
    private sealed class KeyComparer : IEqualityComparer<(Part Part, int Side, int Layer)>
    {
        public bool Equals((Part Part, int Side, int Layer) a, (Part Part, int Side, int Layer) b)
            => ReferenceEquals(a.Part, b.Part) && a.Side == b.Side && a.Layer == b.Layer;

        public int GetHashCode((Part Part, int Side, int Layer) key) => (RuntimeHelpers.GetHashCode(key.Part) * 31 + key.Side) * 17 + key.Layer;
    }

    private static readonly Dictionary<(Part Part, int Side, int Layer), VentState> States = new(new KeyComparer());
    private static readonly List<(Part Part, int Side, int Layer)> Removing = new();

    // Emitters stopped by the sweep that are still trailing out on our part: no longer in States, but still holding a
    // pool slot until their last particle has gone, and the Kill button must reach them. Pruned once the slot resets.
    private static readonly List<(Handle Handle, Part Part)> Trailing = new();
    private static readonly Random PhaseRandom = new();

    private static readonly HashSet<Vehicle> Selected = new(ReferenceEqualityComparer.Instance);
    private static readonly List<Vehicle> CandidateVehicles = new();
    private static readonly List<(double DistanceM, int Vents)> Candidates = new();
    private static ulong _selectionFrame = ulong.MaxValue;

    private static ulong _lastSweepFrame = ulong.MaxValue;
    private static bool _failed;

    // The emitter budget, counted afresh each frame.
    private static ulong _budgetFrame = ulong.MaxValue;
    private static int _claimed;

    // A fault inside the spawn delegate, which runs inside the game's emitter update: the next tick stops the vent.
    private static Exception? _spawnFault;

    /// <summary>The last frame the per-frame hook ran in, and whether it has run at all this session.</summary>
    internal static ulong LastPostfixFrame { get; private set; }
    internal static bool PostfixSeen { get; private set; }

    /// <summary>Spawns refused because the shared pool was full: retried once a second.</summary>
    internal static int PoolMisses { get; private set; }

    /// <summary>Layers left out in the last frame because the vent emitters were at <see cref="VentSettings.MaxEmitters"/>.</summary>
    internal static int BudgetSkipped { get; private set; }

    /// <summary>The message of the fault that stopped the vent for the session, or null.</summary>
    internal static string? LastError { get; private set; }

    internal static bool Failed => _failed;

    /// <summary>The last simulation step a tick saw, s: the window's warp line.</summary>
    internal static float LastDt { get; private set; }

    /// <summary>The camera's distance from the controlled craft at its last tick, m (0: unknown): the window's LOD line.</summary>
    internal static double LastControlledDistance { get; private set; }

    /// <summary>
    /// One low-resolution pixel of the volumetric renderer per metre of camera distance, from the camera's field of
    /// view and screen height at the last tick (0: no camera): the LOD's size floor and the window's tile estimate.
    /// </summary>
    internal static double LastPixelPerMetre { get; private set; }

    #region Hook

    /// <summary>Harmony postfix on Vehicle.SpawnParticles(float). Never lets an exception out into the game's frame.</summary>
    internal static void SpawnParticlesPostfix(Vehicle __instance, float deltaTime)
    {
        if (_failed)
            return;
        LastPostfixFrame = Program.FrameNumber;
        PostfixSeen = true;
        VentSettings s = VentFeature.Settings;
        if (!s.Enabled && States.Count == 0 && Trailing.Count == 0)
            return;
        using var perf = Perf.Vent.Time();
        try
        {
            SweepIfNewFrame();
            if (s.Enabled)
                Log.InfoOnce("vent-hook", "Vent: running from the per-frame hook (Vehicle.SpawnParticles).");
            Tick(__instance, deltaTime);
        }
        catch (Exception ex)
        {
            Fail("per-frame update", ex);
        }
    }

    /// <summary>The watchdog's fallback: the same tick, from the GUI callback, for every vehicle in the frame.</summary>
    internal static void TickFromGui(float dt)
    {
        if (_failed)
            return;
        try
        {
            ReadOnlySpan<Vehicle> vehicles = Program.VehiclesInFrame;
            for (int i = 0; i < vehicles.Length; i++)
                Tick(vehicles[i], dt);
        }
        catch (Exception ex)
        {
            Fail("GUI fallback update", ex);
        }
    }

    internal static void Fail(string where, Exception ex)
    {
        _failed = true;
        LastError = ex.Message;
        try
        {
            KillAll();
        }
        catch (Exception killEx)
        {
            States.Clear();
            Log.Warning($"Vent: could not kill the vent emitters after a fault: {killEx.Message}");
        }
        Log.WarnOnce("vent-fault", $"Vent: the {where} failed, so the vent is off for this session: {ex}");
    }

    #endregion

    #region Tick

    private static void Tick(Vehicle v, float dt)
    {
        LastDt = dt;
        if (_spawnFault is { } fault)
        {
            _spawnFault = null;
            Fail("spawn logic", fault);
            return;
        }
        VentSettings s = VentFeature.Settings;
        if (!s.Enabled || v.IsDisposed || v is KittenEva)
            return;
        if (Universe.CurrentSystem == null || Program.Editor != null)
            return;
        if (Program.Instance?.ParticleSystem is not { } ps)
            return;
        bool controlled = ReferenceEquals(v, Program.ControlledVehicle);
        if (s.ControlledOnly ? !controlled : !IsSelected(v))
            return;
        if (v.Parts is not { IsDisposed: false } tree)
            return;

        ulong frame = Program.FrameNumber;
        if (frame != _budgetFrame)
        {
            _budgetFrame = frame;
            _claimed = 0;
            BudgetSkipped = 0;
        }

        int sides = s.MirrorPair ? 2 : 1;
        Span<int> layers = stackalloc int[1 + VentSettings.MaxStrands];
        int layerCount = VentRules.LayerPlan(s.HasCore, s.StrandCount, far: !s.ControlledOnly && !controlled, layers);
        int strands = layerCount - (s.HasCore ? 1 : 0);
        double distance = CameraDistance(v, out double pixelPerMetre);
        if (controlled)
            LastControlledDistance = distance;
        LastPixelPerMetre = pixelPerMetre;
        double pixelM = pixelPerMetre * distance;
        bool canSpawn = GameSettings.Current.Graphics.Particles && VentFeature.TemplateLoaded;
        long now = Environment.TickCount64;
        int vents = 0;
        foreach (Part part in tree.Parts)
        {
            if (part.IsSubPart || !string.Equals(part.Template?.Id, VentSettings.BodyPartId, StringComparison.Ordinal))
                continue;
            double? lee = s.AutoLee ? LeeAzimuth(v, part, out _) : null;
            for (int side = 0; side < sides; side++)
            {
                if (vents >= VentSettings.MaxVents)
                    return;
                vents++;
                for (int li = 0; li < layerCount; li++)
                {
                    // Each emitter counts once a frame, however many ticks see it. The budget is checked before a
                    // state is made: a state made and then skipped would never be stamped, so would never go stale.
                    bool known = States.TryGetValue((part, side, layers[li]), out VentState? seen);
                    if (!known || seen!.LastSeenFrame != frame)
                    {
                        if (_claimed >= VentSettings.MaxEmitters)
                        {
                            BudgetSkipped += layerCount - li;
                            break;
                        }
                        _claimed++;
                    }
                    VentState state = known ? seen! : StateFor(part, side, layers[li]);
                    state.Vehicle = v;
                    state.LastSeenFrame = frame;

                    Emitter? e = state.HasHandle ? state.Handle.TryGet() : null;
                    if (e == null)
                    {
                        state.HasHandle = false;
                    }
                    else if (!ReferenceEquals(e.Context.Vehicle, v) || !ReferenceEquals(e.Context.Part, part))
                    {
                        // Detached (handed to the celestial) or moved on: the game owns it now and it trails out on
                        // its own, so it is neither stopped nor killed here. A new one is spawned.
                        state.HasHandle = false;
                        e = null;
                    }
                    if (e == null && canSpawn && now >= state.NextSpawnTryMs)
                        e = TrySpawn(ps, state, v, part, now);
                    if (e != null)
                        Apply(e, s, state, part, dt, lee, distance, pixelM, strands);
                }
            }
        }
    }

    private static VentState StateFor(Part part, int side, int layer)
    {
        if (!States.TryGetValue((part, side, layer), out VentState? state))
        {
            state = new VentState { Part = part, Side = side, Layer = layer, Phases = VentPhases.From(PhaseRandom) };
            States[(part, side, layer)] = state;
        }
        return state;
    }

    /// <summary>The template a layer spawns from: the core's own, or the strands' while the core's is missing.</summary>
    private static string TemplateFor(int layer)
        => layer == VentRules.CoreLayer && VentFeature.CoreTemplateLoaded ? VentSettings.CoreTemplateId : VentSettings.TemplateId;

    private static Emitter? TrySpawn(ParticleSystem<ParticleUpdateData, ParticleRenderData> ps, VentState state, Vehicle v, Part part, long now)
    {
        state.NextSpawnTryMs = now + SpawnRetryMs;
        string id = TemplateFor(state.Layer);
        // ModLibrary.Get, inside GetAndInitializeEmitters, throws on an unknown id.
        if (!ModLibrary.TryGet<ParticleEmitterReference>(id, out _))
            return null;
        if (!ps.GetAndInitializeEmitters(id, out List<Handle> handles) || handles.Count == 0)
        {
            PoolMisses++;
            return null;
        }
        // The templates have no children, so one slot. Should a later edit add some, only the first is driven.
        for (int i = 1; i < handles.Count; i++)
            handles[i].TryGet()?.Kill();
        Handle h = handles[0];
        Emitter? e = h.TryGet();
        if (e == null)
            return null;
        // As the stock thruster sparks: the part decides which vehicle keeps the emitter after a split.
        e.Context.Vehicle = v;
        e.Context.Part = part;
        e.Origin = v.BubbleOrigin;
        v.AddEmitter(h);
        state.Handle = h;
        state.HasHandle = true;
        state.HasPose = false;
        // ApplyTo has just set the template's Fountain; Apply puts the staggered one in every frame.
        state.SpawnLogic ??= pe => SpawnParticle(pe, state);
        return e;
    }

    // Every value, each frame. The envelopes and opacity go to the GPU each frame and restyle particles already
    // alive; speed, size, life, spread and the axis apply to new ones.
    private static void Apply(Emitter e, VentSettings s, VentState state, Part part, float dt, double? lee, double distance, double pixelM, int strands)
    {
        bool core = state.Layer == VentRules.CoreLayer;
        VentLayerLook look = core ? s.CoreLook : s.StrandLook;
        state.CentreDeg = s.AutoLee
            ? VentGeometry.SmoothAngleDeg(state.CentreDeg, lee ?? 0.0, dt, s.AutoLeeTau)
            : 0.0;
        if (dt > 0f && float.IsFinite(dt))
            state.Time += dt;
        double azimuth = VentGeometry.SideAzimuth(state.CentreDeg, s.AzimuthDeg, state.Side);
        VentPose pose = VentGeometry.At(s.StationX, azimuth, s.StandoffM, look.VentRadius, s.CantDeg);
        double3 posV = new double3(pose.Position.X, pose.Position.Y, pose.Position.Z).Transform(part.MatrixAsmb2VehicleAsmb);
        double3 nV = new double3(pose.Normal.X, pose.Normal.Y, pose.Normal.Z).Transform(part.Asmb2VehicleAsmb);
        (double amp, double hz, double wobble) = VentGeometry.LayerMotion(s, state.Layer);
        (double swingA, double swingB, double speedFactor) = VentGeometry.Meander(state.Time, amp, hz, wobble, state.Phases);
        if (VentRules.PoseUsable(new VentVec3(posV.X, posV.Y, posV.Z), new VentVec3(nV.X, nV.Y, nV.Z)))
        {
            float3 n = float3.Pack(in nV).NormalizeOrZero();
            n.GetOrthonormalBasis(out float3 b1, out float3 b2);
            // The strands leave side by side round the vent centre, then each swings on its own meander.
            (double u, double w) = core ? (0.0, 0.0) : VentGeometry.StrandOffset(state.Layer - 1, strands, s.StrandOffsetM);
            double3 at = new double3(posV.X + b1.X * u + b2.X * w, posV.Y + b1.Y * u + b2.Y * w, posV.Z + b1.Z * u + b2.Z * w);
            VentVec3 swung = VentGeometry.SwingAxis(Vec(n), Vec(b1), Vec(b2), swingA, swingB);
            double3 dirV = new double3(swung.X, swung.Y, swung.Z);
            // Local +X becomes the swung axis: the axis of the Fountain cone (Vehicle.SpawnThrusterSparks).
            float3 dir = float3.Pack(in dirV).NormalizeOrZero();
            dir.GetOrthonormalBasis(out float3 c1, out float3 c2);
            e.LocalOffset = new float3x3(dir, c1, c2).ToFloat4x4() * float4x4.CreateTranslation(float3.Pack(in at));
            state.HasPose = true;
        }

        // Read only: the getter divides by Particle Quality, the setter would store that back.
        float cap = e.MaximumParticleCount;
        int quality = VentGeometry.QualityDivisor(cap);
        (double rate, double size) = VentGeometry.LayerSpawn(s, state.Layer, core ? 1 : strands, quality, cap, distance, pixelM);
        float sizeFactor = (float)size;
        // No pose yet means LocalOffset is still the identity, at the centre of mass inside the hull: spawn nothing.
        e.SpawnRate = state.HasPose ? (float)rate : 0f;
        float speed = look.ExitSpeed * (float)speedFactor;
        e.ParticleInfo.Velocity = new float3(speed);
        e.ParticleInfo.VelocityVariation = (float)VentGeometry.ClampJitter(look.SpeedJitter, speed);
        e.ParticleInfo.Lifespan = new float2(look.LifeMin, look.LifeMax);
        e.ParticleInfo.Size = new float2(look.SizeMin * sizeFactor, look.SizeMax * sizeFactor);
        e.EmitterSpawnInfo.Radius = look.VentRadius;
        e.EmitterSpawnInfo.Extents = new float3(look.SpreadDeg * MathF.PI / 180f, 0f, 0f);
        e.Density = s.GasDensity;
        e.Drag = s.Drag;
        e.Opacity = look.Opacity;

        // The packing ParticleEmitterReference.ApplyTo writes: alpha in the colour stops' w, mid's w is MidAt.
        float b = s.Brightness;
        (float R, float G, float B) k0 = VentSettings.ColourStart, k1 = VentSettings.ColourMid, k2 = VentSettings.ColourEnd;
        e.EnvelopeColorStart = new float4(b * k0.R, b * k0.G, b * k0.B, look.AlphaStart);
        e.EnvelopeColorMid = new float4(b * k1.R, b * k1.G, b * k1.B, VentSettings.ColourMidAt);
        e.EnvelopeColorEnd = new float4(b * k2.R, b * k2.G, b * k2.B, look.AlphaEnd);
        e.EnvelopeParams = new float4(look.GrowStart, look.GrowPeak, look.GrowPeakAt, look.GrowEnd);
        e.EnvelopeAlphaParams = new float4(look.AlphaPeak, look.AlphaPeakAt, ParticleEmitterReference.PackEnvelopeMask(true, true, true), 0f);

        state.Dt = dt > 0f && float.IsFinite(dt) ? dt : 0f;
        state.Skew = s.SizeSkew;
        state.LateralJitter = s.LateralJitter;
        if (state.SpawnLogic != null)
            e.ParticleInfo.ParticleSpawnLogic = state.SpawnLogic;
    }

    private static VentVec3 Vec(float3 v) => new(v.X, v.Y, v.Z);

    /// <summary>
    /// The spawn delegate: the stock Fountain (position in the spawn ball, velocity in the cone about local +X), then
    /// a size drawn skewed small, a sideways kick, and the stagger: aged and moved on by a random share of the frame
    /// step, so a frame's particles string out along the jet. It runs inside the game's emitter update, so it never
    /// throws: a fault drops the particle and the next tick stops the vent.
    /// </summary>
    private static ParticleUpdateData? SpawnParticle(Emitter pe, VentState st)
    {
        if (_spawnFault != null)
            return ParticleSpawnPresets.Fountain(pe);
        try
        {
            if (ParticleSpawnPresets.Fountain(pe) is not { } p)
                return null;
            float2 size = pe.ParticleInfo.Size;
            if (st.Skew != 1f && size.Y > size.X)
            {
                float r = (float)VentGeometry.SkewedSize(size.X, size.Y, Random.Shared.NextDouble(), st.Skew);
                p.InitialScale = r;
                p.CurrentScale = r;
            }
            float3 v = p.Velocity;
            if (st.LateralJitter > 0f)
            {
                double speed = Math.Sqrt((double)v.X * v.X + (double)v.Y * v.Y + (double)v.Z * v.Z);
                (double ky, double kz) = VentGeometry.LateralKick(speed, st.LateralJitter, Random.Shared.NextDouble(), Random.Shared.NextDouble());
                v = new float3(v.X, v.Y + (float)ky, v.Z + (float)kz);
                p.Velocity = v;
            }
            float lag = (float)VentGeometry.StaggerLag(Random.Shared.NextDouble(), st.Dt);
            if (lag > 0f && lag < p.Lifespan)
            {
                float3 at = p.Position;
                p.Position = new float3(at.X + v.X * lag, at.Y + v.Y * lag, at.Z + v.Z * lag);
                p.Age = lag;
            }
            return p;
        }
        catch (Exception ex)
        {
            _spawnFault ??= ex;
            return null;
        }
    }

    private static double CameraDistance(Vehicle v, out double pixelPerMetre)
    {
        pixelPerMetre = 0.0;
        Camera? camera = Program.GetCamera();
        if (camera == null)
            return 0.0;
        pixelPerMetre = VentScreen.LowResPixelM(1.0, camera.GetFieldOfView(), camera.FramebufferSize.Y);
        double d = camera.EclToEgo(v.GetPositionEcl()).Length();
        return double.IsFinite(d) ? d : 0.0;
    }

    /// <summary>
    /// The lee side's azimuth on <paramref name="part"/>, from the craft's velocity through the air in its body
    /// axes (AFC's KsaFrameBridge.BodyToCci), or null with no usable flow. Main-thread reads the game itself makes
    /// before it spawns particles.
    /// </summary>
    internal static double? LeeAzimuth(Vehicle v, Part part, out double crossFlow)
    {
        crossFlow = 0.0;
        if (v.Orbit?.Parent is not { } parent)
            return null;
        doubleQuat body2Cci = doubleQuat.Concatenate(v.Body2Cce, parent.GetCce2Cci());
        double3 vBody = v.GetSurfaceVelocityCci().Transform(doubleQuat.Inverse(body2Cci));
        double3 vPart = vBody.Transform(doubleQuat.Inverse(part.Asmb2VehicleAsmb));
        return VentGeometry.LeeAzimuthDeg(new VentVec3(vPart.X, vPart.Y, vPart.Z), v.PhysicsEnvironment.AtmosphericPressure, out crossFlow);
    }

    #endregion

    #region Every-Starship selection

    // Once a frame: the Starships within range of the camera, nearest first, up to the vent cap. The game's frame
    // list is every vehicle in the system, so parked ships on other bodies are left out by the range.
    private static bool IsSelected(Vehicle v)
    {
        ulong frame = Program.FrameNumber;
        if (frame != _selectionFrame)
        {
            _selectionFrame = frame;
            RebuildSelection();
        }
        return Selected.Contains(v);
    }

    private static void RebuildSelection()
    {
        Selected.Clear();
        CandidateVehicles.Clear();
        Candidates.Clear();
        Camera? camera = Program.GetCamera();
        if (camera == null)
            return;
        int sides = VentFeature.Settings.MirrorPair ? 2 : 1;
        ReadOnlySpan<Vehicle> vehicles = Program.VehiclesInFrame;
        for (int i = 0; i < vehicles.Length; i++)
        {
            Vehicle v = vehicles[i];
            if (v.IsDisposed || v is KittenEva)
                continue;
            int bodies = CountBodies(v);
            if (bodies == 0)
                continue;
            double d = camera.EclToEgo(v.GetPositionEcl()).Length();
            CandidateVehicles.Add(v);
            Candidates.Add((d, bodies * sides));
        }
        foreach (int i in VentRules.SelectNearest(Candidates, VentSettings.EveryStarshipRangeM, VentSettings.MaxVents))
            Selected.Add(CandidateVehicles[i]);
    }

    internal static int CountBodies(Vehicle v)
    {
        if (v.Parts is not { IsDisposed: false } tree)
            return 0;
        int n = 0;
        foreach (Part part in tree.Parts)
            if (!part.IsSubPart && string.Equals(part.Template?.Id, VentSettings.BodyPartId, StringComparison.Ordinal))
                n++;
        return n;
    }

    /// <summary>The first Starship body of <paramref name="v"/>, or null.</summary>
    internal static Part? FirstBody(Vehicle? v)
    {
        if (v == null || v.IsDisposed || v.Parts is not { IsDisposed: false } tree)
            return null;
        foreach (Part part in tree.Parts)
            if (!part.IsSubPart && string.Equals(part.Template?.Id, VentSettings.BodyPartId, StringComparison.Ordinal))
                return part;
        return null;
    }

    #endregion

    #region Stop and sweep

    /// <summary>Once a frame, from whichever of the hook and the GUI callback comes first: stops stale emitters, and all of them while off.</summary>
    internal static void SweepIfNewFrame()
    {
        ulong frame = Program.FrameNumber;
        if (frame == _lastSweepFrame)
            return;
        _lastSweepFrame = frame;
        if (Trailing.Count > 0)
            PruneTrailing();
        if (States.Count == 0)
            return;
        bool off = !VentFeature.Settings.Enabled;
        Removing.Clear();
        foreach (KeyValuePair<(Part Part, int Side, int Layer), VentState> kv in States)
            if (off || VentRules.IsStale(frame, kv.Value.LastSeenFrame))
                Removing.Add(kv.Key);
        foreach ((Part Part, int Side, int Layer) key in Removing)
        {
            Stop(States[key]);
            States.Remove(key);
        }
        Removing.Clear();
    }

    // Lets the plume trail out; the vehicle prunes the handle once the slot resets. An emitter that is no longer on
    // this vent's part is the game's (a destroyed craft's HandOffEmitters detaches it to the celestial, Context.Vehicle
    // null, so its particles live out), and is left alone, as in Tick. Only an emitter still attached to a disposed
    // craft is killed, so that nothing reads the disposed craft afterwards.
    private static void Stop(VentState state)
    {
        if (!state.HasHandle || state.Handle.TryGet() is not { } e)
        {
            state.HasHandle = false;
            return;
        }
        state.HasHandle = false;
        if (e.Context.Vehicle is not { } attached || !ReferenceEquals(e.Context.Part, state.Part))
            return;
        if (attached.IsDisposed)
        {
            e.Kill();
        }
        else
        {
            e.ForceSpawningComplete();
            Trailing.Add((state.Handle, state.Part));
        }
    }

    /// <summary>Forgets the trailing emitters whose slot has reset or that the game has taken over.</summary>
    private static void PruneTrailing()
    {
        Trailing.RemoveAll(t => t.Handle.TryGet() is not { } e || !ReferenceEquals(e.Context.Part, t.Part) || e.Context.Vehicle == null);
    }

    /// <summary>The emitters stopped by the sweep that are still trailing out on a vent's part, each holding a pool slot.</summary>
    internal static int TrailingCount
    {
        get
        {
            PruneTrailing();
            return Trailing.Count;
        }
    }

    /// <summary>
    /// The Kill button, a fault and the unload: every vent's particles go at once, the live vents' and those still
    /// trailing out after a stop (a layer dropped, the mirror off, Stop). An emitter the game has taken over (handed to
    /// the celestial when its craft was destroyed) is left to it.
    /// </summary>
    internal static void KillAll()
    {
        foreach (VentState state in States.Values)
            if (state.HasHandle)
                state.Handle.TryGet()?.Kill();
        States.Clear();
        PruneTrailing();
        foreach ((Handle h, Part _) in Trailing)
            h.TryGet()?.Kill();
        Trailing.Clear();
    }

    /// <summary>The unload: kills what is alive if the particle system still exists, and forgets everything.</summary>
    internal static void Reset()
    {
        try
        {
            if (Program.Instance?.ParticleSystem != null)
                KillAll();
        }
        catch (Exception ex)
        {
            Log.Warning($"Vent: could not kill the vent emitters at unload: {ex.Message}");
        }
        States.Clear();
        Trailing.Clear();
        Selected.Clear();
        CandidateVehicles.Clear();
        Candidates.Clear();
        _selectionFrame = ulong.MaxValue;
        _lastSweepFrame = ulong.MaxValue;
        _budgetFrame = ulong.MaxValue;
        _claimed = 0;
        _spawnFault = null;
        _failed = false;
        LastPostfixFrame = 0;
        PostfixSeen = false;
        PoolMisses = 0;
        BudgetSkipped = 0;
        LastError = null;
        LastDt = 0f;
        LastControlledDistance = 0.0;
        LastPixelPerMetre = 0.0;
    }

    #endregion

    #region Status

    /// <summary>
    /// What the window shows about the live vents: vents and emitters alive (cores and strands), the ring-buffer
    /// slots used against the caps, the steady-state estimate of the particles alive at the rates being spawned, and,
    /// on the controlled craft's main vent, the core's and the first strand's rate and LOD size factor as spawned.
    /// SlotsUsed is the game's ActiveParticles, a high-water mark: it only goes up, to the cap, until the emitter
    /// resets, so it is not the live count; LiveEstimate is (rate x mean life, under the cap).
    /// </summary>
    internal readonly record struct VentStatus(int Vents, int Emitters, int Cores, int Strands, int SlotsUsed, int Cap, double LiveEstimate,
        double CoreRate, double StrandRate, double CoreSize, double StrandSize, int EmitterCap);

    internal static VentStatus Status()
    {
        VentSettings s = VentFeature.Settings;
        int emitters = 0, cores = 0, strands = 0, slots = 0, cap = 0, emitterCap = 0;
        double estimate = 0.0, coreRate = 0.0, strandRate = 0.0, coreSize = 1.0, strandSize = 1.0;
        var vents = new HashSet<(Part, int)>();
        foreach (VentState state in States.Values)
        {
            if (!state.HasHandle || state.Handle.TryGet() is not { } e)
                continue;
            bool core = state.Layer == VentRules.CoreLayer;
            VentLayerLook look = core ? s.CoreLook : s.StrandLook;
            emitters++;
            if (core)
                cores++;
            else
                strands++;
            vents.Add((state.Part, state.Side));
            int c = e.MaximumParticleCount;
            slots += e.ActiveParticles;
            cap += c;
            emitterCap = c;
            estimate += VentGeometry.LiveEstimate(e.SpawnRate, look.LifeMin, look.LifeMax, c);
            if (ReferenceEquals(state.Vehicle, Program.ControlledVehicle) && state.Side == 0 && (core || state.Layer == 1))
            {
                float mid = 0.5f * (e.ParticleInfo.Size.X + e.ParticleInfo.Size.Y), lookMid = 0.5f * (look.SizeMin + look.SizeMax);
                double factor = lookMid > 0f ? mid / lookMid : 1.0;
                if (core)
                {
                    coreRate = e.SpawnRate;
                    coreSize = factor;
                }
                else
                {
                    strandRate = e.SpawnRate;
                    strandSize = factor;
                }
            }
        }
        return new VentStatus(vents.Count, emitters, cores, strands, slots, cap, estimate, coreRate, strandRate, coreSize, strandSize, emitterCap);
    }

    #endregion
}
