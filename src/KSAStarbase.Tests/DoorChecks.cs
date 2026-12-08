using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>The payload bay doors: the declaration (mod/KSAStarshipDoors.toml), its parse rules, the swing and the motion.</summary>
internal static class DoorChecks
{
    private const string BayPart = "KSAStarship_Prefab_NoseBayA";

    public static void Run()
    {
        Live();
        Rules();
        Motion();
    }

    private static List<DoorSpec> Parse(string text, out List<string> notes)
    {
        var doors = new List<DoorSpec>();
        notes = new List<string>();
        DoorDeclarationFile.Parse(text.Replace("\r", "").Split('\n'), "test.toml", doors, notes);
        return doors;
    }

    private static void Live()
    {
        string path = Path.Combine(AppContext.BaseDirectory, "Live", DoorDeclarationFile.FileName);
        var doors = new List<DoorSpec>();
        var notes = new List<string>();
        DoorDeclarationFile.Parse(File.ReadAllLines(path), "KSAStarship/" + DoorDeclarationFile.FileName, doors, notes);
        Check("the live door file reads with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the live door file has the bay's four doors", doors.Count == 4 && doors.All(d => d.PartId == BayPart), doors.Count.ToString());

        foreach (DoorSpec door in doors)
        {
            // The hinge runs up the ship, just above the heat shield, 65 deg off the lee centreline (part frame -Z) and
            // 4.5 m out; port doors on -Y... KSA's part frame: Blender (x, y, z) -> (x, z, -y), so lee is -Z, port -Y.
            double hingeR = Math.Sqrt(door.Pivot.Y * door.Pivot.Y + door.Pivot.Z * door.Pivot.Z);
            Check($"door {door.Name}: hinge on the hull", Math.Abs(hingeR - 4.5) < 0.05, hingeR.ToString("0.###"));
            Check($"door {door.Name}: hinge on the lee side", door.Pivot.Z < 0.0, door.Pivot.Z.ToString("0.###"));
            Check($"door {door.Name}: port/starboard by name", door.Name.EndsWith("Port") == door.Pivot.Y < 0.0, door.Pivot.Y.ToString("0.###"));
            Check($"door {door.Name}: axis up or down the ship", Math.Abs(Math.Abs(door.Axis.X) - 1.0) < 0.05, door.Axis.ToString());
            Check($"door {door.Name}: two subparts, the skin and its inside", door.Subparts.Length == 2 && door.Subparts[1] == door.Subparts[0] + "Inner");

            // The free edge, on the lee centreline at the hinge's height, must swing up and out: away from the ship's
            // axis and further to the lee, staying on its circle about the hinge.
            double r = hingeR;
            var edge = new TowerVec3(door.Pivot.X, 0.0, -r);
            (TowerVec3 open, _) = DoorMotion.Pose(door, door.OpenDeg, edge, TowerQuat.Identity);
            (TowerVec3 half, _) = DoorMotion.Pose(door, 45.0, edge, TowerQuat.Identity);
            double openR = Math.Sqrt(open.Y * open.Y + open.Z * open.Z);
            Check($"door {door.Name}: opens outward", openR > r + 2.0, openR.ToString("0.##"));
            Check($"door {door.Name}: starts by lifting off to the lee", half.Z < edge.Z, half.ToString());
            Check($"door {door.Name}: stays its distance from the hinge",
                Math.Abs((open - door.Pivot).Length() - (edge - door.Pivot).Length()) < 1e-9);
            (TowerVec3 shut, TowerQuat q) = DoorMotion.Pose(door, 0.0, edge, TowerQuat.Identity);
            Check($"door {door.Name}: closed is the rest pose", (shut - edge).Length() < 1e-12 && Math.Abs(q.W - 1.0) < 1e-12);
        }
    }

    private static void Rules()
    {
        const string good = "format = 1\n[[door]]\npart = \"P\"\nname = \"A\"\nsubparts = \"S1, S2\"\n"
            + "pivotX = 0\npivotY = 1\npivotZ = 2\naxisX = 2\naxisY = 0\naxisZ = 0\nopen = 90\nrate = 5\n";
        List<DoorSpec> doors = Parse(good, out List<string> notes);
        Check("a good door reads", doors.Count == 1 && notes.Count == 0, string.Join(" | ", notes));
        if (doors.Count == 1)
        {
            Check("the axis is made unit", Math.Abs(doors[0].Axis.Length() - 1.0) < 1e-12);
            Check("the subparts are trimmed", doors[0].Subparts.SequenceEqual(new[] { "S1", "S2" }));
        }
        Check("a wrong format reads nothing", Parse(good.Replace("format = 1", "format = 2"), out notes).Count == 0 && notes.Count == 1);
        Check("a door twice is left out", Parse(good + good.Replace("format = 1\n", ""), out notes).Count == 1 && notes.Count == 1);
        Check("open over 180 is refused", Parse(good.Replace("open = 90", "open = 200"), out _).Count == 0);
        Check("a zero rate is refused", Parse(good.Replace("rate = 5", "rate = 0"), out _).Count == 0);
        Check("no axis is refused", Parse(good.Replace("axisX = 2", "axisX = 0"), out _).Count == 0);
        Check("a repeated subpart is refused", Parse(good.Replace("S1, S2", "S1,S1"), out _).Count == 0);
        Check("a quoted number is refused", Parse(good.Replace("rate = 5", "rate = \"5\""), out _).Count == 0);
        Check("an unknown key is a note", Parse(good + "colour = 1\n", out notes).Count == 1 && notes.Count == 1);
    }

    private static void Motion()
    {
        Check("a step moves at the rate", Math.Abs(DoorMotion.Step(0.0, 120.0, 6.0, 120.0, 0.5) - 3.0) < 1e-12);
        Check("a step stops on the target", DoorMotion.Step(118.0, 120.0, 6.0, 120.0, 1.0) == 120.0);
        Check("a step closes too", Math.Abs(DoorMotion.Step(60.0, 0.0, 6.0, 120.0, 1.0) - 54.0) < 1e-12);
        Check("the target is held to the travel", DoorMotion.Step(119.0, 500.0, 6.0, 120.0, 10.0) == 120.0);
        Check("no time, no move", DoorMotion.Step(30.0, 120.0, 6.0, 120.0, 0.0) == 30.0);
        Check("a bad dt moves nothing", DoorMotion.Step(30.0, 120.0, 6.0, 120.0, double.NaN) == 30.0);
        Check("a small move waits for a pose", !DoorMotion.ShouldPose(10.0, 10.005, 120.0));
        Check("the end of travel is posed", DoorMotion.ShouldPose(119.995, 120.0, 120.0));
        Check("a fiftieth of a degree is posed", DoorMotion.ShouldPose(10.0, 10.02, 120.0));
    }
}
