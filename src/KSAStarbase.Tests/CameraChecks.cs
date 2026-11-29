using Brutal.Numerics;
using KSA;
using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>The part camera declaration (mod/KSAStarshipCameras.toml) and its parse rules.</summary>
internal static class CameraChecks
{
    public static void Run()
    {
        Live();
        Rules();
        Basis();
    }

    private static List<CameraMountSpec> Parse(string text, out List<string> notes)
    {
        var mounts = new List<CameraMountSpec>();
        notes = new List<string>();
        CameraDeclarationFile.Parse(text.Replace("\r", "").Split('\n'), "test.toml", mounts, notes);
        return mounts;
    }

    private static void Live()
    {
        string path = Path.Combine(AppContext.BaseDirectory, "Live", CameraDeclarationFile.FileName);
        var mounts = new List<CameraMountSpec>();
        var notes = new List<string>();
        CameraDeclarationFile.Parse(File.ReadAllLines(path), "KSAStarship/" + CameraDeclarationFile.FileName, mounts, notes);
        Check("the live camera file reads with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the live camera file has the three cameras", mounts.Count == 3, mounts.Count.ToString());

        CameraMountSpec? tower = mounts.Find(m => m.PartId == TowerPart);
        Check("the tower camera aims at the carriage", tower is { Aim: not null, AimSubpart: "KSAStarbase_Subpart_Carriage", Subpart: "" });
        if (tower?.Aim is { } aim)
        {
            // The carriage's rest pose in the tower part (KSAStarbaseAssets.xml): its aim point must sit on the booster axis.
            doubleQuat turn = QuaternionEx.CreateFromXyzRadians(new double3(3.1416, 0.0, 1.5708));
            double3 inTower = new double3(120.0, 8.6267, 0.0) + new double3(aim.X, aim.Y, aim.Z).Transform(turn);
            Check("the tower camera's aim point is on the booster axis (tower Y 32)", Math.Abs(inTower.Y - 32.0) < 0.1 && Math.Abs(inTower.Z) < 0.1,
                $"{inTower.X:F2} {inTower.Y:F2} {inTower.Z:F2}");
            Check("the tower camera sits above the carriage's top travel (129 m + 7.6 m of carriage)", tower.Position.X > 136.6 && tower.Position.Y > 11.25);
        }

        CameraMountSpec? skirt = mounts.Find(m => m.PartId == "KSAStarship_Prefab_BodyA");
        Check("the skirt camera is inside the skirt on the belly side towards port, looking aft and in, lee side up", skirt is { Aim: null } s
            && s.Position.Z > 0 && s.Position.Y < 0 && s.Forward.X < 0 && s.Forward.Y > 0 && s.Forward.Z < 0 && s.Up.Z < 0 && Math.Abs(s.Up.X) < 1e-9);
        if (skirt != null)
        {
            TowerVec3 p = skirt.Position;
            double r = Math.Sqrt(p.Y * p.Y + p.Z * p.Z);
            double azimuthFromBellyDeg = Math.Atan2(-p.Y, p.Z) * 180.0 / Math.PI;
            Check("the skirt camera is about 45 deg round from the belly towards port", Math.Abs(azimuthFromBellyDeg - 45.0) < 5.0, azimuthFromBellyDeg.ToString("F1"));
            // Body frame: engine mount plane X -11.85, skirt base -16.5, wall r 4.49, rings at X -12.79 and -14.42 in to r 3.88.
            Check("the skirt camera is inside the skirt, 0.3 m or more below the mount plane", p.X <= -11.85 - 0.3 && p.X > -16.5);
            Check("the skirt camera clears the wall and the rings by 0.15 m or more", r <= 3.88 - 0.15 || (r <= 4.49 - 0.2 && Math.Abs(p.X + 12.79) > 0.3 && Math.Abs(p.X + 14.42) > 0.3), r.ToString("F2"));
            // The engines from the saved Starship (body frame): sea-level at r 0.85, vacuum at r 3.1. Bell radius by
            // depth below the mount: 0.45 m to 1 m deep, then out to 0.65 (SL, 3.1 m long) or 1.15 (RVac, 4.6 m long).
            (double Y, double Z, double Exit, double Length)[] engines =
            [
                (0.0, 0.85, 0.65, 3.1), (0.736, -0.425, 0.65, 3.1), (-0.736, -0.425, 0.65, 3.1),
                (2.685, 1.55, 1.15, 4.6), (-2.685, 1.55, 1.15, 4.6), (0.0, -3.1, 1.15, 4.6),
            ];
            double depth = -11.85 - p.X;
            double worst = engines.Min(e =>
            {
                double bell = depth <= 1.0 ? 0.45 : 0.45 + (e.Exit - 0.45) * Math.Clamp((depth - 1.0) / (e.Length - 1.0), 0.0, 1.0);
                return Math.Sqrt((p.Y - e.Y) * (p.Y - e.Y) + (p.Z - e.Z) * (p.Z - e.Z)) - bell;
            });
            Check("the skirt camera clears every engine bell by 0.3 m or more", worst >= 0.3, worst.ToString("F2"));
            // The sea-level nozzle exits' centre (X -14.95, on the axis) in view: within 35 deg of the look.
            TowerVec3 toNozzles = new(-14.95 - p.X, -p.Y, -p.Z);
            double cos = TowerVec3.Dot(toNozzles, skirt.Forward) / (toNozzles.Length() * skirt.Forward.Length());
            Check("the sea-level nozzles are within 35 deg of the skirt camera's look", cos > Math.Cos(35.0 * Math.PI / 180.0), (Math.Acos(cos) * 180 / Math.PI).ToString("F1"));
        }

        CameraMountSpec? flap = mounts.Find(m => m.PartId == "KSAStarship_Prefab_FlapForwardPortA");
        Check("the flap camera rides the port forward flap subpart, looking along the hinge aft (+Z)", flap is { Subpart: "KSAStarship_Subpart_FlapForwardPort", Aim: null } f
            && f.Forward.Z > 0.9 * new TowerVec3(f.Forward.X, f.Forward.Y, f.Forward.Z).Length());
        if (flap != null)
        {
            // The blade's centre plane: through the hinge (0, 0.08) and the tip (-2.8, 1.7), normal (0.50, 0.87, 0).
            double nx = 0.501, ny = 0.866;
            double off = (flap.Position.X - 0.0) * nx + (flap.Position.Y - 0.08) * ny;
            Check("the flap camera is on the lee face's side, 0.3 m or more off the blade plane", off >= 0.3, off.ToString("F2"));
        }
        Check("every live camera keeps a fov inside the game's range", mounts.All(m => m.FovDeg >= 15 && m.FovDeg <= 120));
    }

    private static void Rules()
    {
        var m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = -1\n", out var notes);
        Check("a minimal camera reads with defaults", m.Count == 1 && notes.Count == 0 && m[0].FovDeg == CameraDeclarationFile.DefaultFovDeg
            && m[0].Width == CameraDeclarationFile.DefaultWidth && m[0].Up == new TowerVec3(1, 0, 0) && m[0].Subpart == "", string.Join(" | ", notes));

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdX = 1\n", out notes);
        Check("a look along the default up (+X) is left out", m.Count == 0 && notes.Any(n => n.Contains("up along fwd")), string.Join(" | ", notes));

        m = Parse("[[camera]]\nname = \"A\"\nfwdZ = 1\n", out notes);
        Check("a camera with no part is left out with a note", m.Count == 0 && notes.Any(n => n.Contains("no part")));

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\n", out notes);
        Check("a camera with neither fwd nor aim is left out", m.Count == 0 && notes.Any(n => n.Contains("neither")));

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = 1\nfov = 170\n", out notes);
        Check("a fov past 120 is clamped with a note", m.Count == 1 && m[0].FovDeg == 120 && notes.Count == 1);

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = 1\nzoom = 2\n", out notes);
        Check("an unknown key is a note, the camera stays", m.Count == 1 && notes.Count == 1 && notes[0].Contains("zoom"));

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = -1\n", out notes);
        Check("a second camera of one part and name is left out", m.Count == 1 && m[0].Forward.Z == 1 && notes.Count == 1);

        m = Parse("format = 2\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = 1\n", out notes);
        Check("a newer format is not read", m.Count == 0 && notes.Count == 1);

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = 1\naimX = 3\naimSubpart = \"S\"\n", out notes);
        Check("aim wins over fwd, with a note", m.Count == 1 && m[0].Aim == new TowerVec3(3, 0, 0) && m[0].AimSubpart == "S" && notes.Count == 1);

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = 1\nwidth = 10\n", out notes);
        Check("a window narrower than 64 px is left out", m.Count == 0 && notes.Count == 1);

        m = Parse("format = 1\n[[camera]]\npart = \"P\"\nname = \"A\"\nfwdZ = \"1\"\n", out notes);
        Check("a quoted number is left out", m.Count == 0 && notes.Count == 1);
    }

    private static void Basis()
    {
        bool ok = CameraDeclarationFile.TryLookBasis(new TowerVec3(0, 0, -2), new TowerVec3(1, 0, 1), out TowerVec3 f, out TowerVec3 u);
        Check("the look basis is unit and square", ok && Near(f.Length(), 1.0, 1e-12) && Near(u.Length(), 1.0, 1e-12) && Near(TowerVec3.Dot(f, u), 0.0, 1e-12)
            && Near(u, new TowerVec3(1, 0, 0), 1e-12));
        Check("an up along the look is refused", !CameraDeclarationFile.TryLookBasis(new TowerVec3(1, 0, 0), new TowerVec3(-3, 0, 0), out _, out _));
        Check("a zero look is refused", !CameraDeclarationFile.TryLookBasis(TowerVec3.Zero, new TowerVec3(1, 0, 0), out _, out _));
        Check("a NaN look is refused", !CameraDeclarationFile.TryLookBasis(new TowerVec3(double.NaN, 0, 0), new TowerVec3(1, 0, 0), out _, out _));
    }
}
