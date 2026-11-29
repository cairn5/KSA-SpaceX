using System.Numerics;
using System.Runtime.CompilerServices;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// TowerSleepHold: the rule TowerSleepPatch applies to a craft body's BodyActivity, and (with the game's own
// BepuPhysics.dll) that the rule really keeps a resting body awake, lets it sleep again once released, and stops a body
// that is already a sleep candidate from sleeping once more.
internal static class SleepHoldChecks
{
    public static void Run()
    {
        Rule();
        if (Environment.GetEnvironmentVariable("KSASTARBASE_NO_GAME") == "1")
            Console.WriteLine("skip: Bepu sleep hold (KSASTARBASE_NO_GAME=1, built against reference assemblies)");
        else
            BepuSleep();
    }

    private static void Rule()
    {
        Check("sleep hold: the hold threshold is negative, so never a candidate", TowerSleepHold.HoldThreshold < 0f && !TowerSleepHold.CanSleep(TowerSleepHold.HoldThreshold));
        Check("sleep hold: the hold threshold is not KSA's kitten value", TowerSleepHold.HoldThreshold != -1f);
        Check("sleep hold: KSA's craft threshold can sleep", TowerSleepHold.CanSleep(TowerSleepHold.StockThreshold) && TowerSleepHold.StockThreshold == 0.005f);

        float stock = TowerSleepHold.StockThreshold, hold = TowerSleepHold.HoldThreshold;
        Check("sleep hold: a held stock body is held", TowerSleepHold.Decide(true, false, stock) == TowerSleepHold.Action.Hold);
        Check("sleep hold: a held body already held is left", TowerSleepHold.Decide(true, false, hold) == TowerSleepHold.Action.None);
        Check("sleep hold: a let-go held body is released", TowerSleepHold.Decide(false, false, hold) == TowerSleepHold.Action.Release);
        Check("sleep hold: any other craft is left", TowerSleepHold.Decide(false, false, stock) == TowerSleepHold.Action.None);
        Check("sleep hold: another negative threshold is not ours to release", TowerSleepHold.Decide(false, false, -1f) == TowerSleepHold.Action.None);
        Check("sleep hold: another threshold is not ours to release", TowerSleepHold.Decide(false, false, 0.02f) == TowerSleepHold.Action.None);
        Check("sleep hold: a held body with another threshold is held", TowerSleepHold.Decide(true, false, 0.02f) == TowerSleepHold.Action.Hold);
        foreach (bool held in new[] { false, true })
            foreach (float t in new[] { stock, hold, -1f })
                Check($"sleep hold: a kitten is never touched (held {held}, {t})", TowerSleepHold.Decide(held, true, t) == TowerSleepHold.Action.None);
    }

    private const float Dt = 1f / 60f;

    // A 1 m box resting on a static slab, with KSA's craft activity (0.005, 255 steps), stepped as KSA steps it, with
    // the patch's rule applied before every step as the postfix applies it (UpdateSimFromVehicle runs before Simulate).
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void BepuSleep()
    {
        // Stock: the resting body sleeps, after at least 255 steps under the threshold.
        using (var world = new RestingBox())
        {
            int slept = world.StepUntilAsleep(2000, held: null);
            Check("bepu: a resting craft body with KSA's activity sleeps", slept > 0, $"slept at step {slept}");
            Check("bepu: not before 255 steps", slept >= 255, $"slept at step {slept}");
        }

        // Held from the start: it never sleeps; let go, it sleeps again, again after 255 steps at least.
        using (var world = new RestingBox())
        {
            int slept = world.StepUntilAsleep(3000, held: _ => true);
            Check("bepu: a held body never sleeps (3000 steps, 50 s)", slept < 0, $"slept at step {slept}");
            Check("bepu: its threshold is the hold", world.Activity.SleepThreshold == TowerSleepHold.HoldThreshold);
            int again = world.StepUntilAsleep(2000, held: _ => false);
            Check("bepu: let go, it sleeps again", again > 0, $"slept at step {again}");
            Check("bepu: let go, not before 255 steps", again >= 255, $"slept at step {again}");
            Check("bepu: let go, its threshold is KSA's again", world.Activity.SleepThreshold == TowerSleepHold.StockThreshold);
        }

        // A body that is already a sleep candidate when the hold comes: Simulation.Sleep runs first in the next
        // timestep, so without the cleared count and flag it would still sleep once.
        foreach (bool clear in new[] { true, false })
        {
            using var world = new RestingBox();
            int candidate = world.StepUntilCandidate(2000);
            Check($"bepu: a resting body becomes a candidate (clear {clear})", candidate > 0, $"step {candidate}");
            if (candidate <= 0)
                continue;
            if (clear)
                world.Apply(held: true);
            else
                world.Activity.SleepThreshold = TowerSleepHold.HoldThreshold;
            world.Step();
            bool awake = world.Body.Awake;
            if (clear)
                Check("bepu: the hold on a candidate keeps it awake", awake);
            else
                Check("bepu: the threshold alone lets a candidate sleep once (why the hold clears the count)", !awake);
        }
    }

    private sealed class RestingBox : IDisposable
    {
        private readonly BufferPool _pool = new();
        private readonly Simulation _sim;
        private readonly BodyHandle _body;

        public RestingBox()
        {
            _sim = Simulation.Create(_pool, new Contacts(), new Gravity(), new SolveDescription(8, 1));
            TypedIndex slab = _sim.Shapes.Add(new Box(100f, 1f, 100f));
            _sim.Statics.Add(new StaticDescription(new Vector3(0f, -0.5f, 0f), Quaternion.Identity, slab));
            var box = new Box(1f, 1f, 1f);
            TypedIndex shape = _sim.Shapes.Add(box);
            // KSA's craft activity (ConstraintSim.AddVehicle), and the minimum it sets again each call for a craft.
            _body = _sim.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(new Vector3(0f, 0.5f, 0f)), box.ComputeInertia(1000f),
                new CollidableDescription(shape), new BodyActivityDescription(TowerSleepHold.StockThreshold, byte.MaxValue)));
        }

        public BodyReference Body => _sim.Bodies[_body];

        public ref BodyActivity Activity => ref _sim.Bodies[_body].Activity;

        // TowerSleepPatch.Postfix's body, for one craft that is not a kitten.
        public void Apply(bool held)
        {
            ref BodyActivity a = ref Activity;
            switch (TowerSleepHold.Decide(held, isKitten: false, a.SleepThreshold))
            {
                case TowerSleepHold.Action.Hold:
                    a.SleepThreshold = TowerSleepHold.HoldThreshold;
                    a.TimestepsUnderThresholdCount = 0;
                    a.SleepCandidate = false;
                    break;
                case TowerSleepHold.Action.Release:
                    a.SleepThreshold = TowerSleepHold.StockThreshold;
                    break;
            }
        }

        public void Step() => _sim.Timestep(Dt);

        // The step (1-based) after which the body is asleep, or -1.
        public int StepUntilAsleep(int steps, Func<int, bool>? held)
        {
            for (int i = 1; i <= steps; i++)
            {
                if (held != null)
                    Apply(held(i));
                Step();
                if (!Body.Awake)
                    return i;
            }
            return -1;
        }

        // The step (1-based) after which the body is an awake sleep candidate, or -1.
        public int StepUntilCandidate(int steps)
        {
            for (int i = 1; i <= steps; i++)
            {
                Step();
                if (!Body.Awake)
                    return -1;
                if (Activity.SleepCandidate)
                    return i;
            }
            return -1;
        }

        public void Dispose()
        {
            _sim.Dispose();
            _pool.Clear();
        }
    }

    private struct Gravity : IPoseIntegratorCallbacks
    {
        private Vector<float> _dv;

        public readonly AngularIntegrationMode AngularIntegrationMode => AngularIntegrationMode.Nonconserving;

        public readonly bool AllowSubstepsForUnconstrainedBodies => false;

        public readonly bool IntegrateVelocityForKinematics => false;

        public void Initialize(Simulation simulation)
        {
        }

        public void PrepareForIntegration(float dt) => _dv = new Vector<float>(-9.81f * dt);

        public void IntegrateVelocity(Vector<int> bodyIndices, Vector3Wide position, QuaternionWide orientation, BodyInertiaWide localInertia,
            Vector<int> integrationMask, int workerIndex, Vector<float> dt, ref BodyVelocityWide velocity)
            => velocity.Linear.Y += _dv;
    }

    private struct Contacts : INarrowPhaseCallbacks
    {
        public void Initialize(Simulation simulation)
        {
        }

        public bool AllowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, ref float speculativeMargin)
            => a.Mobility == CollidableMobility.Dynamic || b.Mobility == CollidableMobility.Dynamic;

        public bool ConfigureContactManifold<TManifold>(int workerIndex, CollidablePair pair, ref TManifold manifold, out PairMaterialProperties pairMaterial)
            where TManifold : unmanaged, IContactManifold<TManifold>
        {
            pairMaterial = new PairMaterialProperties(1f, 2f, new SpringSettings(30f, 1f));
            return true;
        }

        public bool AllowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) => true;

        public bool ConfigureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ref ConvexContactManifold manifold) => true;

        public void Dispose()
        {
        }
    }
}
