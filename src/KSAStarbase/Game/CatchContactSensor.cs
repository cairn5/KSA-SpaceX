using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints.Contact;
using BepuUtilities;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>
/// The tower's contact sensor, with no Harmony patch: in the tower tick (after the vehicle solvers have been waited
/// for and applied, so no worker touches the sim), it reads the solver's contact data of the tower-ship body pair.
/// The tower's bubble sim comes from <c>Vehicle.TryGetClutterStatics</c>; a ship in another sim has no pair (NO PAIR,
/// and the catch falls back to geometry). In the sim, both bodies are found in <c>HandleToState</c>, the pair is
/// looked up as (lower handle, higher) in the narrow phase's pair cache, and <c>TryExtractSolverContactData</c> gives
/// each contact's offset (from body A), normal (B to A), depth and penetration impulse λ. The force is λ over the
/// last contact chunk's dt; this reads the frame's last chunk only (all of it at 60 fps and above, one of two at 30).
/// That chunk's dt goes out with the forces (<see cref="CatchForces.ChunkDt"/>): a frame just over 1/60 s ends in a
/// sliver, whose noisy reading <see cref="CatchForceGate"/> replaces with the last whole one, or, when every frame
/// ends in one (a steady 48-60 fps), blends in by its share of a whole chunk.
/// Points and normals go to the tower part frame and are sorted by <see cref="CatchContactClassifier"/>. Main thread.
/// </summary>
internal static class CatchContactSensor
{
    private const int MaxContacts = 8;

    // Contacts of the pair in the physics frame, relative to body A, filled by the extractor (main thread only).
    private static readonly Vector3[] Offsets = new Vector3[MaxContacts];
    private static readonly Vector3[] Normals = new Vector3[MaxContacts];
    private static readonly float[] Depths = new float[MaxContacts];
    private static readonly float[] Lambdas = new float[MaxContacts];

    private struct Extractor : ISolverContactDataExtractor
    {
        public int Count;

        private void Add(in Vector3Wide offset, in Vector3Wide normal, float depth, float lambda)
        {
            if (Count >= MaxContacts)
                return;
            Offsets[Count] = new Vector3(offset.X[0], offset.Y[0], offset.Z[0]);
            Normals[Count] = new Vector3(normal.X[0], normal.Y[0], normal.Z[0]);
            Depths[Count] = depth;
            Lambdas[Count] = lambda;
            Count++;
        }

        public void ConvexOneBody<TPrestep, TAccumulatedImpulses>(BodyHandle bodyHandle, ref TPrestep prestep, ref TAccumulatedImpulses impulses)
            where TPrestep : struct, IConvexContactPrestep<TPrestep>
            where TAccumulatedImpulses : struct, IConvexContactAccumulatedImpulses<TAccumulatedImpulses>
        {
        }

        public void ConvexTwoBody<TPrestep, TAccumulatedImpulses>(BodyHandle bodyHandleA, BodyHandle bodyHandleB, ref TPrestep prestep, ref TAccumulatedImpulses impulses)
            where TPrestep : struct, ITwoBodyConvexContactPrestep<TPrestep>
            where TAccumulatedImpulses : struct, IConvexContactAccumulatedImpulses<TAccumulatedImpulses>
        {
            ref Vector3Wide normal = ref TPrestep.GetNormal(ref prestep);
            for (int i = 0; i < TPrestep.ContactCount; i++)
            {
                ref ConvexContactWide c = ref TPrestep.GetContact(ref prestep, i);
                ref Vector<float> lambda = ref TAccumulatedImpulses.GetPenetrationImpulseForContact(ref impulses, i);
                Add(c.OffsetA, normal, c.Depth[0], lambda[0]);
            }
        }

        public void NonconvexOneBody<TPrestep, TAccumulatedImpulses>(BodyHandle bodyHandle, ref TPrestep prestep, ref TAccumulatedImpulses impulses)
            where TPrestep : struct, INonconvexContactPrestep<TPrestep>
            where TAccumulatedImpulses : struct, INonconvexContactAccumulatedImpulses<TAccumulatedImpulses>
        {
        }

        public void NonconvexTwoBody<TPrestep, TAccumulatedImpulses>(BodyHandle bodyHandleA, BodyHandle bodyHandleB, ref TPrestep prestep, ref TAccumulatedImpulses impulses)
            where TPrestep : struct, ITwoBodyNonconvexContactPrestep<TPrestep>
            where TAccumulatedImpulses : struct, INonconvexContactAccumulatedImpulses<TAccumulatedImpulses>
        {
            for (int i = 0; i < TPrestep.ContactCount; i++)
            {
                ref NonconvexContactPrestepData c = ref TPrestep.GetContact(ref prestep, i);
                ref NonconvexAccumulatedImpulses imp = ref TAccumulatedImpulses.GetImpulsesForContact(ref impulses, i);
                Add(c.Offset, c.Normal, c.Depth[0], imp.Penetration[0]);
            }
        }
    }

    /// <summary>The contact forces between <paramref name="tower"/> and <paramref name="ship"/> in the last contact chunk, by arm.</summary>
    public static CatchForces Read(TowerHandle tower, Vehicle ship, double datumX, TowerVec3 padPort, TowerVec3 padStbd, double axisZ)
    {
        if (!tower.Vehicle.TryGetClutterStatics(out _, out ConstraintSim? sim) || sim?.Simulation == null)
            return CatchForces.None(CatchSensorStatus.Off);
        if (!ship.TryGetClutterStatics(out _, out ConstraintSim? shipSim) || !ReferenceEquals(sim, shipSim))
            return CatchForces.None(CatchSensorStatus.NoPair);
        BodyHandle towerBody = default, shipBody = default;
        bool haveTower = false, haveShip = false;
        foreach (KeyValuePair<BodyHandle, VehicleUpdateState> kv in sim.HandleToState)
        {
            if (ReferenceEquals(kv.Value.ReadOnlyVehicle, tower.Vehicle))
            {
                towerBody = kv.Key;
                haveTower = true;
            }
            else if (ReferenceEquals(kv.Value.ReadOnlyVehicle, ship))
            {
                shipBody = kv.Key;
                haveShip = true;
            }
        }
        if (!haveTower || !haveShip)
            return CatchForces.None(CatchSensorStatus.NoPair);

        CatchForces forces = CatchForces.None(CatchSensorStatus.On);
        forces.ChunkDt = sim.SimStep.DeltaTime;
        BodyHandle a = towerBody.Value < shipBody.Value ? towerBody : shipBody;
        BodyHandle b = towerBody.Value < shipBody.Value ? shipBody : towerBody;
        var pair = new CollidablePair(new CollidableReference(CollidableMobility.Dynamic, a), new CollidableReference(CollidableMobility.Dynamic, b));
        if (!sim.Simulation.NarrowPhase.PairCache.Mapping.TryGetValue(pair, out ConstraintCache cache))
            return forces;
        var extractor = new Extractor();
        if (!sim.Simulation.NarrowPhase.TryExtractSolverContactData(cache.ConstraintHandle, ref extractor))
            return forces;
        double dt = forces.ChunkDt;
        RigidPose poseA = sim.Simulation.Bodies[a].Pose;
        RigidPose poseT = sim.Simulation.Bodies[towerBody].Pose;
        Quaternion toTower = Quaternion.Conjugate(poseT.Orientation);
        Vehicle tv = tower.Vehicle;
        Part part = tower.Part;
        doubleQuat partInverse = part.Asmb2VehicleAsmb.Inverse();
        for (int i = 0; i < extractor.Count; i++)
        {
            Vector3 pointPhys = poseA.Position + Offsets[i];
            Vector3 body = Vector3.Transform(pointPhys - poseT.Position, toTower);
            Vector3 n = Vector3.Transform(Normals[i], toTower);
            double3 asmb = new double3(body.X, body.Y, body.Z) + tv.CenterOfMassAsmb;
            double3 local = (asmb - part.PositionVehicleAsmb).Transform(partInverse);
            double3 normal = new double3(n.X, n.Y, n.Z).Transform(partInverse);
            var contact = new CatchContactPoint(TowerState.ToTower(local), TowerState.ToTower(normal), Lambdas[i], Depths[i]);
            CatchContactClassifier.Add(ref forces, contact, dt, datumX, padPort, padStbd, axisZ);
        }
        return forces;
    }
}
