using System.Runtime.CompilerServices;
using Brutal.Numerics;
using KSA;
using KSA.Rendering.Particles;
using Emitter = KSA.Rendering.Particles.ParticleEmitter<KSA.Rendering.Particles.ParticleUpdateData, KSA.Rendering.Particles.ParticleRenderData>;
using Handle = KSA.Rendering.Particles.ParticleEmitter<KSA.Rendering.Particles.ParticleUpdateData, KSA.Rendering.Particles.ParticleRenderData>.Handle;

namespace KSAStarbase.Vent;

/// <summary>
/// The vent emitters' lifecycle, all on the main thread: one emitter from the game's shared pool per vent (one per
/// Starship body, two with the mirror pair), spawned from the KSAStarship_VentPlume template, attached to the body
/// part the way the stock thruster sparks attach, and given every value of <see cref="VentFeature.Settings"/> each
/// frame.
///
/// The per-frame hook is a postfix on Vehicle.SpawnParticles, which the game calls for each vehicle in the frame
/// just before it updates the emitters. A vent not seen for <see cref="VentRules.StaleFrames"/> frames (its craft
/// left the frame, control moved, the mirror was switched off, the part was destroyed) is stopped by the sweep.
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
        public Handle Handle;
        public bool HasHandle;
        public ulong LastSeenFrame;
        public long NextSpawnTryMs;
        public double CentreDeg = double.NaN;
        public bool HasPose;
    }

    // Keys by the part object itself: Part's own equality must not merge two parts.
    private sealed class PartSideComparer : IEqualityComparer<(Part Part, int Side)>
    {
        public bool Equals((Part Part, int Side) a, (Part Part, int Side) b) => ReferenceEquals(a.Part, b.Part) && a.Side == b.Side;

        public int GetHashCode((Part Part, int Side) key) => RuntimeHelpers.GetHashCode(key.Part) * 31 + key.Side;
    }

    private static readonly Dictionary<(Part Part, int Side), VentState> States = new(new PartSideComparer());
    private static readonly List<(Part Part, int Side)> Removing = new();

    private static readonly HashSet<Vehicle> Selected = new(ReferenceEqualityComparer.Instance);
    private static readonly List<Vehicle> CandidateVehicles = new();
    private static readonly List<(double DistanceM, int Vents)> Candidates = new();
    private static ulong _selectionFrame = ulong.MaxValue;

    private static ulong _lastSweepFrame = ulong.MaxValue;
    private static bool _failed;

    /// <summary>The last frame the per-frame hook ran in, and whether it has run at all this session.</summary>
    internal static ulong LastPostfixFrame { get; private set; }
    internal static bool PostfixSeen { get; private set; }

    /// <summary>Spawns refused because the shared pool was full: retried once a second.</summary>
    internal static int PoolMisses { get; private set; }

    /// <summary>The message of the fault that stopped the vent for the session, or null.</summary>
    internal static string? LastError { get; private set; }

    internal static bool Failed => _failed;

    /// <summary>The last simulation step a tick saw, s: the window's warp line.</summary>
    internal static float LastDt { get; private set; }

    #region Hook

    /// <summary>Harmony postfix on Vehicle.SpawnParticles(float). Never lets an exception out into the game's frame.</summary>
    internal static void SpawnParticlesPostfix(Vehicle __instance, float deltaTime)
    {
        if (_failed)
            return;
        LastPostfixFrame = Program.FrameNumber;
        PostfixSeen = true;
        VentSettings s = VentFeature.Settings;
        if (!s.Enabled && States.Count == 0)
            return;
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

        int sides = s.MirrorPair ? 2 : 1;
        bool canSpawn = GameSettings.Current.Graphics.Particles && VentFeature.TemplateLoaded;
        ulong frame = Program.FrameNumber;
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
                VentState state = StateFor(part, side);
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
                    Apply(e, s, state, part, dt, lee);
            }
        }
    }

    private static VentState StateFor(Part part, int side)
    {
        if (!States.TryGetValue((part, side), out VentState? state))
        {
            state = new VentState { Part = part, Side = side };
            States[(part, side)] = state;
        }
        return state;
    }

    private static Emitter? TrySpawn(ParticleSystem<ParticleUpdateData, ParticleRenderData> ps, VentState state, Vehicle v, Part part, long now)
    {
        state.NextSpawnTryMs = now + SpawnRetryMs;
        // ModLibrary.Get, inside GetAndInitializeEmitters, throws on an unknown id.
        if (!ModLibrary.TryGet<ParticleEmitterReference>(VentSettings.TemplateId, out _))
            return null;
        if (!ps.GetAndInitializeEmitters(VentSettings.TemplateId, out List<Handle> handles) || handles.Count == 0)
        {
            PoolMisses++;
            return null;
        }
        // The template has no children, so one slot. Should a later edit add some, only the first is driven.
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
        return e;
    }

    // Every value, each frame. The envelopes and opacity go to the GPU each frame and restyle puffs already alive;
    // speed, size, life and spread apply to new puffs.
    private static void Apply(Emitter e, VentSettings s, VentState state, Part part, float dt, double? lee)
    {
        state.CentreDeg = s.AutoLee
            ? VentGeometry.SmoothAngleDeg(state.CentreDeg, lee ?? 0.0, dt, s.AutoLeeTau)
            : 0.0;
        double azimuth = VentGeometry.SideAzimuth(state.CentreDeg, s.AzimuthDeg, state.Side);
        VentPose pose = VentGeometry.At(s, azimuth);
        double3 posV = new double3(pose.Position.X, pose.Position.Y, pose.Position.Z).Transform(part.MatrixAsmb2VehicleAsmb);
        double3 nV = new double3(pose.Normal.X, pose.Normal.Y, pose.Normal.Z).Transform(part.Asmb2VehicleAsmb);
        if (VentRules.PoseUsable(new VentVec3(posV.X, posV.Y, posV.Z), new VentVec3(nV.X, nV.Y, nV.Z)))
        {
            // Local +X becomes the vent normal: the axis of the Fountain cone (Vehicle.SpawnThrusterSparks).
            float3 dir = float3.Pack(in nV).NormalizeOrZero();
            dir.GetOrthonormalBasis(out float3 b1, out float3 b2);
            e.LocalOffset = new float3x3(dir, b1, b2).ToFloat4x4() * float4x4.CreateTranslation(float3.Pack(in posV));
            state.HasPose = true;
        }

        // Read only: the getter divides by Particle Quality, the setter would store that back.
        float cap = e.MaximumParticleCount;
        // No pose yet means LocalOffset is still the identity, at the centre of mass inside the hull: spawn nothing.
        e.SpawnRate = state.HasPose ? (float)VentGeometry.Budget(s.Flow, s.LifeMax, cap) : 0f;
        e.ParticleInfo.Velocity = new float3(s.ExitSpeed);
        e.ParticleInfo.VelocityVariation = (float)VentGeometry.ClampJitter(s.SpeedJitter, s.ExitSpeed);
        e.ParticleInfo.Lifespan = new float2(s.LifeMin, s.LifeMax);
        e.ParticleInfo.Size = new float2(s.SizeMin, s.SizeMax);
        e.EmitterSpawnInfo.Radius = s.VentRadius;
        e.EmitterSpawnInfo.Extents = new float3(s.SpreadDeg * MathF.PI / 180f, 0f, 0f);
        e.Density = s.GasDensity;
        e.Drag = s.Drag;
        e.Opacity = s.Opacity;

        // The packing ParticleEmitterReference.ApplyTo writes: alpha in the colour stops' w, mid's w is MidAt.
        float b = s.Brightness;
        (float R, float G, float B) c0 = VentSettings.ColourStart, c1 = VentSettings.ColourMid, c2 = VentSettings.ColourEnd;
        e.EnvelopeColorStart = new float4(b * c0.R, b * c0.G, b * c0.B, s.AlphaStart);
        e.EnvelopeColorMid = new float4(b * c1.R, b * c1.G, b * c1.B, VentSettings.ColourMidAt);
        e.EnvelopeColorEnd = new float4(b * c2.R, b * c2.G, b * c2.B, s.AlphaEnd);
        e.EnvelopeParams = new float4(s.GrowStart, s.GrowPeak, s.GrowPeakAt, s.GrowEnd);
        e.EnvelopeAlphaParams = new float4(s.AlphaPeak, s.AlphaPeakAt, ParticleEmitterReference.PackEnvelopeMask(true, true, true), 0f);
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

    /// <summary>Once a frame, from whichever of the hook and the GUI callback comes first: stops stale vents, and all of them while off.</summary>
    internal static void SweepIfNewFrame()
    {
        ulong frame = Program.FrameNumber;
        if (frame == _lastSweepFrame)
            return;
        _lastSweepFrame = frame;
        if (States.Count == 0)
            return;
        bool off = !VentFeature.Settings.Enabled;
        Removing.Clear();
        foreach (KeyValuePair<(Part Part, int Side), VentState> kv in States)
            if (off || VentRules.IsStale(frame, kv.Value.LastSeenFrame))
                Removing.Add(kv.Key);
        foreach ((Part Part, int Side) key in Removing)
        {
            Stop(States[key]);
            States.Remove(key);
        }
        Removing.Clear();
    }

    // Lets the plume trail out; the vehicle prunes the handle once the slot resets. An emitter that is no longer on
    // this vent's part is the game's (a destroyed craft's HandOffEmitters detaches it to the celestial, Context.Vehicle
    // null, so its puffs live out), and is left alone, as in Tick. Only an emitter still attached to a disposed craft
    // is killed, so that nothing reads the disposed craft afterwards.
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
            e.Kill();
        else
            e.ForceSpawningComplete();
    }

    /// <summary>The Kill button, a fault and the unload: every vent's puffs go at once.</summary>
    internal static void KillAll()
    {
        foreach (VentState state in States.Values)
            if (state.HasHandle)
                state.Handle.TryGet()?.Kill();
        States.Clear();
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
        Selected.Clear();
        CandidateVehicles.Clear();
        Candidates.Clear();
        _selectionFrame = ulong.MaxValue;
        _lastSweepFrame = ulong.MaxValue;
        _failed = false;
        LastPostfixFrame = 0;
        PostfixSeen = false;
        PoolMisses = 0;
        LastError = null;
        LastDt = 0f;
    }

    #endregion

    #region Status

    /// <summary>What the window shows about the live vents.</summary>
    internal readonly record struct VentStatus(int Vents, int Live, int HighWater, int Cap, double LiveEstimate);

    internal static VentStatus Status()
    {
        VentSettings s = VentFeature.Settings;
        int live = 0, highWater = 0, cap = 0;
        double estimate = 0.0;
        foreach (VentState state in States.Values)
        {
            if (!state.HasHandle || state.Handle.TryGet() is not { } e)
                continue;
            live++;
            int c = e.MaximumParticleCount;
            highWater += e.ActiveParticles;
            cap += c;
            estimate += VentGeometry.LiveEstimate(VentGeometry.Budget(s.Flow, s.LifeMax, c), s.LifeMin, s.LifeMax, c);
        }
        return new VentStatus(States.Count, live, highWater, cap, estimate);
    }

    #endregion
}
