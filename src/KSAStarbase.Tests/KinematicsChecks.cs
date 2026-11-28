using Brutal.Numerics;
using KSA;
using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// Where the subparts go for a set of actuator values: hinges about their pivots, arms riding the carriage, and the
// core's own quaternion against the game's doubleQuat and Double3Ex.Transform.
internal static class KinematicsChecks
{
    public static void Run()
    {
        Basics();
        // CI builds against KSA reference assemblies (no method bodies), which cannot run: it sets
        // KSASTARBASE_NO_GAME=1 to skip the one check that calls into the game.
        if (Environment.GetEnvironmentVariable("KSASTARBASE_NO_GAME") == "1")
            Console.WriteLine("skip: game conventions (KSASTARBASE_NO_GAME=1, built against reference assemblies)");
        else
            GameConventions();
        Tower();
        HingeOnHinge();
    }

    private static void Basics()
    {
        TowerVec3 x = new(1, 0, 0);
        TowerRigid quarter = TowerKinematics.Hinge(x, new TowerVec3(0, 1, 0), Math.PI / 2);
        Check("a hinge turns a point right-handed about its pivot", Near(quarter.Apply(new TowerVec3(0, 2, 0)), new TowerVec3(0, 1, 1)));
        Check("a hinge leaves its pivot where it is", Near(quarter.Apply(new TowerVec3(5, 1, 0)), new TowerVec3(5, 1, 0)));

        TowerQuat qa = TowerQuat.AxisAngle(x, Math.PI / 2), qb = TowerQuat.AxisAngle(new TowerVec3(0, 0, 1), Math.PI / 2);
        TowerVec3 p = new(0.3, 1.0, -0.7);
        Check("Then turns by the first and then the second", Near(TowerQuat.Then(qa, qb).Rotate(p), qb.Rotate(qa.Rotate(p))));
        TowerQuat both = TowerQuat.Then(qa, qb);
        Check("Then of x 90 and z 90 has all four components 0.5", Near(both.X, 0.5) && Near(both.Y, 0.5) && Near(both.Z, 0.5) && Near(both.W, 0.5), both.ToString());

        TowerRigid a = TowerKinematics.Hinge(new TowerVec3(0, 0, 1), new TowerVec3(1, 2, 3), 0.7);
        TowerRigid b = new(TowerQuat.AxisAngle(x, -0.4), new TowerVec3(4, -1, 2));
        Check("TowerRigid.Then applies the first and then the second", Near(TowerRigid.Then(a, b).Apply(p), b.Apply(a.Apply(p)), 1e-12));
        Check("a translate moves along its axis by its value", Near(TowerKinematics.Own(
            new ActuatorSpec("L", "L", "S", ActuatorKind.Translate, new TowerVec3(0, 1, 0), null, "", -1, -5, 5, 1, 1, null, 0, "m"), TowerVec3.Zero, 2.5).Apply(p), p + new TowerVec3(0, 2.5, 0)));
    }

    // The glue copies X, Y, Z and W across unchanged, so the core's conventions must be the game's.
    private static void GameConventions()
    {
        var random = new Random(5901);
        double worstRotate = 0.0, worstThen = 0.0, worstAxis = 0.0;
        for (int i = 0; i < 200; i++)
        {
            TowerVec3 axis1 = Unit(random), axis2 = Unit(random), v = new(random.NextDouble() * 20 - 10, random.NextDouble() * 20 - 10, random.NextDouble() * 20 - 10);
            double angle1 = random.NextDouble() * 6.0 - 3.0, angle2 = random.NextDouble() * 6.0 - 3.0;
            TowerQuat t1 = TowerQuat.AxisAngle(axis1, angle1), t2 = TowerQuat.AxisAngle(axis2, angle2);
            doubleQuat g1 = doubleQuat.CreateFromAxisAngle(D(axis1), angle1), g2 = doubleQuat.CreateFromAxisAngle(D(axis2), angle2);
            worstAxis = Math.Max(worstAxis, Math.Max(Math.Max(Math.Abs(t1.X - g1.X), Math.Abs(t1.Y - g1.Y)), Math.Max(Math.Abs(t1.Z - g1.Z), Math.Abs(t1.W - g1.W))));
            double3 rotated = D(v).Transform(g1);
            worstRotate = Math.Max(worstRotate, Diff(t1.Rotate(v), rotated));
            TowerQuat tThen = TowerQuat.Then(t1, t2);
            doubleQuat gThen = doubleQuat.Concatenate(g1, g2);
            worstThen = Math.Max(worstThen, Math.Max(Math.Max(Math.Abs(tThen.X - gThen.X), Math.Abs(tThen.Y - gThen.Y)), Math.Max(Math.Abs(tThen.Z - gThen.Z), Math.Abs(tThen.W - gThen.W))));
        }
        Check("AxisAngle is doubleQuat.CreateFromAxisAngle", worstAxis < 1e-12, worstAxis.ToString("R"));
        Check("Rotate is Double3Ex.Transform(doubleQuat)", worstRotate < 1e-9, worstRotate.ToString("R"));
        Check("Then(a, b) is doubleQuat.Concatenate(a, b)", worstThen < 1e-12, worstThen.ToString("R"));

        // The glue's pose builds the game's quaternion as new doubleQuat(X, Y, Z, W) from the core's.
        doubleQuat g = doubleQuat.CreateFromAxisAngle(new double3(0.48, -0.6, 0.64), 1.234);
        var built = new doubleQuat(g.X, g.Y, g.Z, g.W);
        Check("new doubleQuat(X, Y, Z, W) keeps the components in that order", built.X == g.X && built.Y == g.Y && built.Z == g.Z && built.W == g.W && g.W != g.X);
    }

    private static void Tower()
    {
        TowerSpec? tower = FixtureTower();
        if (tower == null || tower.Actuators.Length != 4)
        {
            Check("the fixture tower reads for the kinematics checks", false);
            return;
        }
        TowerVec3 x = new(1, 0, 0), p = new(0.3, 1.0, -0.7);
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), qd = tower.IndexOf("QD");
        TowerVec3[] pivots = TowerKinematics.Pivots(tower.Actuators, _ => new TowerVec3(99, 99, 99));
        Check("declared pivots win over the rest position", Near(pivots[port], new TowerVec3(120, 10.5, 0.35)));
        var values = new double[4];
        values[carriage] = -10.0;
        values[port] = -35.0;
        values[stbd] = -35.0;
        values[qd] = 40.0;
        var d = new TowerRigid[4];
        TowerKinematics.Compose(tower.Actuators, pivots, values, d);

        double t = -35.0 * TowerKinematics.DegToRad;
        TowerVec3 armPoint = new(120, 30, 0.35);
        TowerVec3 expected = new(110, 10.5 + 19.5 * Math.Cos(t), 0.35 + 19.5 * Math.Sin(t));
        Check("a port arm point swings about its pivot and rides the carriage down", Near(d[port].Apply(armPoint), expected, 1e-9), d[port].Apply(armPoint).ToString());
        Check("the port pivot moves with the carriage only", Near(d[port].Apply(pivots[port]), pivots[port] + new TowerVec3(-10, 0, 0)));
        TowerVec3 stbdPoint = new(120, 30, -0.35);
        TowerVec3 stbdExpected = new(110, 10.5 + 19.5 * Math.Cos(-t), -0.35 + 19.5 * Math.Sin(-t));
        Check("the starboard arm turns about -X, so the same value swings it the other way", Near(d[stbd].Apply(stbdPoint), stbdExpected, 1e-9), d[stbd].Apply(stbdPoint).ToString());
        Check("the two arms close toward each other for the same value", d[port].Apply(armPoint).Z < armPoint.Z && d[stbd].Apply(stbdPoint).Z > stbdPoint.Z);
        Check("the carriage only translates", Near(d[carriage].Apply(armPoint), armPoint + new TowerVec3(-10, 0, 0)) && d[carriage].R == TowerQuat.Identity);
        Check("the arm's orientation is its own hinge, unchanged by the carriage", Near(d[port].R.Rotate(p), TowerQuat.AxisAngle(x, t).Rotate(p)));
        Check("the QD arm does not ride the carriage", Near(d[qd].Apply(pivots[qd]), pivots[qd]));
        Array.Clear(values);
        TowerKinematics.Compose(tower.Actuators, pivots, values, d);
        Check("all values 0 is the rest pose", d.All(r => Near(r.Apply(armPoint), armPoint)));
        var shortD = new TowerRigid[2];
        TowerKinematics.Compose(tower.Actuators, pivots, values, shortD);
        Check("Compose with a short output fills what fits and does not throw", shortD.All(r => Near(r.Apply(armPoint), armPoint)));
    }

    private static void HingeOnHinge()
    {
        // A hinge that rides a hinge: the child's displacement is its own move followed by its parent's.
        var lift = new ActuatorSpec("A", "A", "SA", ActuatorKind.Hinge, new TowerVec3(0, 0, 1), new TowerVec3(0, 0, 0), "", -1, -90, 90, 1, 1, null, 0, "deg");
        var tip = new ActuatorSpec("B", "B", "SB", ActuatorKind.Hinge, new TowerVec3(1, 0, 0), new TowerVec3(0, 4, 0), "A", 0, -90, 90, 1, 1, null, 0, "deg");
        ActuatorSpec[] pair = [lift, tip];
        TowerVec3[] pairPivots = [lift.Pivot!.Value, tip.Pivot!.Value];
        var pairD = new TowerRigid[2];
        TowerKinematics.Compose(pair, pairPivots, [90.0, 90.0], pairD);
        // B turns (0, 5, 0) about X through (0, 4, 0) to (0, 4, 1); A then turns that 90 deg about Z to (-4, 0, 1).
        Check("a hinge on a hinge composes child first, then parent", Near(pairD[1].Apply(new TowerVec3(0, 5, 0)), new TowerVec3(-4, 0, 1), 1e-12), pairD[1].Apply(new TowerVec3(0, 5, 0)).ToString());
    }

    private static TowerVec3 Unit(Random random)
    {
        TowerVec3 v = new(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1);
        double length = v.Length();
        return length < 1e-6 ? new TowerVec3(1, 0, 0) : v * (1.0 / length);
    }

    private static double3 D(TowerVec3 v) => new(v.X, v.Y, v.Z);

    private static double Diff(TowerVec3 a, double3 b) => Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y) + (a.Z - b.Z) * (a.Z - b.Z));
}
