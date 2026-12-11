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
            // Through the game's quaternions, so not against CI's reference assemblies (KinematicsChecks).
            if (Environment.GetEnvironmentVariable("KSASTARBASE_NO_GAME") == "1")
                Console.WriteLine("skip: tower camera aim (KSASTARBASE_NO_GAME=1, built against reference assemblies)");
            else
                TowerAim(aim);
            Check("the tower camera sits above the carriage's top travel (129 m + 7.6 m of carriage)", tower.Position.X > 136.6 && tower.Position.Y > 11.25);
        }

        CameraMountSpec? skirt = mounts.Find(m => m.PartId == "KSAStarship_Prefab_BodyA");
        Check("the skirt camera is inside the skirt on the belly centreline, looking aft and in, ship forward up", skirt is { Aim: null, Subpart: "" } s
            && s.Position.Z > 0 && Math.Abs(s.Position.Y) < 1e-9 && s.Forward.X < 0 && Math.Abs(s.Forward.Y) < 1e-9 && s.Forward.Z < 0 && s.Up.X > 0);
        if (skirt != null)
        {
            TowerVec3 p = skirt.Position;
            double r = Math.Sqrt(p.Y * p.Y + p.Z * p.Z);
            // Body frame: engine mount plane X -11.85, skirt base -16.5, the skirt liner's inner face r 4.46 (outer wall 4.5;
            // 2026-11-29, it was a 15 cm steel wall at r 4.35). The check keeps the older, tighter 4.35 bound.
            Check("the skirt camera is inside the skirt, 0.3 m or more below the mount plane", p.X <= -11.85 - 0.3 && p.X > -16.5);
            Check("the skirt camera clears the skirt's inner wall by 0.4 m or more (room for a thicker wall)", r <= 4.35 - 0.4, r.ToString("F2"));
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

        Check("no camera rides a forward flap any more", !mounts.Any(m => m.PartId.StartsWith("KSAStarship_Prefab_FlapForward") || m.Subpart.StartsWith("KSAStarship_Subpart_FlapForward")));
        CameraMountSpec? flap = mounts.Find(m => m.PartId == "KSAStarship_Prefab_NoseA");
        Check("the forward flap camera is fixed on the nose on the port side, looking aft", flap is { Subpart: "", Aim: null } f
            && f.Position.Y < 0 && f.Forward.X < 0);
        if (flap != null)
        {
            // Nose frame, from the .blend: the port forward flap's hinge runs from (10.387, -3.848, 0.144) aft along
            // (-0.9685, -0.2491, 0.0023); the flap's aftmost point is 3.92 m along it and its root's 2.69 m.
            TowerVec3 p = flap.Position;
            TowerVec3 hinge = new(-0.9685, -0.2491, 0.0023);
            TowerVec3 off = new(p.X - 10.3868, p.Y + 3.8476, p.Z - 0.1442);
            double along = TowerVec3.Dot(off, hinge) / hinge.Length();
            // Folding turns the flap about its hinge, so a point keeps its place along the hinge and its distance from it. In those two the trailing edge is one line at
            // every fold, from the root's aft end (2.69, 0) to the outboard corner (3.92, 2.6): the camera's distance aft of that line is its least to the flap.
            double from = Math.Sqrt(Math.Max(0.0, TowerVec3.Dot(off, off) - along * along));
            double clear = (2.6 * (along - 2.69) - (3.92 - 2.69) * from) / Math.Sqrt(2.6 * 2.6 + (3.92 - 2.69) * (3.92 - 2.69));
            Check("the flap camera is 0.5 m or more aft of the flap's trailing edge at every fold", clear >= 0.5, clear.ToString("F2"));
            Check("the flap camera is just aft of the flap: within 2 m of its root's aft end", along <= 2.69 + 2.0, along.ToString("F2"));
            // The nose is a cylinder r 4.5 below X 6 and tapers to r 4.447 at X 7: 0.2 m or more off it (heat shield tiles 0.04 m).
            double r = Math.Sqrt(p.Y * p.Y + p.Z * p.Z);
            double hull = p.X <= 6.0 ? 4.5 : 4.5 - (p.X - 6.0) * 0.053;
            Check("the flap camera stands 0.25 m or more off the nose (and its tiles), and under 0.6 m", r - hull >= 0.25 && r - hull <= 0.6, (r - hull).ToString("F2"));
            Check("the flap camera is in the nose's cylinder-to-taper stretch (X 5 to 7.5)", p.X > 5.0 && p.X < 7.5, p.X.ToString("F2"));
            // It looks aft down the body (since 2026-11-30): the port aft flap's hinge (body X -10.62, which is nose X -27.12, r 4.5) near the middle of the picture.
            TowerVec3 toAftFlap = new(-27.12 - p.X, -4.5 - p.Y, -p.Z);
            double cos = TowerVec3.Dot(toAftFlap, flap.Forward) / (toAftFlap.Length() * flap.Forward.Length());
            Check("the flap camera looks at the port aft flap, within 5 deg", cos > Math.Cos(5.0 * Math.PI / 180.0), (Math.Acos(cos) * 180 / Math.PI).ToString("F1"));
        }
        Check("every live camera keeps a fov inside the game's range", mounts.All(m => m.FovDeg >= 15 && m.FovDeg <= 120));
    }

    /// <summary>The carriage's rest pose in the tower part (KSAStarbaseAssets.xml): the tower camera's aim point must sit on the booster axis.</summary>
    private static void TowerAim(TowerVec3 aim)
    {
        doubleQuat turn = QuaternionEx.CreateFromXyzRadians(new double3(3.1416, 0.0, 1.5708));
        double3 inTower = new double3(120.0, 8.6267, 0.0) + new double3(aim.X, aim.Y, aim.Z).Transform(turn);
        Check("the tower camera's aim point is on the booster axis (tower Y 32)", Math.Abs(inTower.Y - 32.0) < 0.1 && Math.Abs(inTower.Z) < 0.1,
            $"{inTower.X:F2} {inTower.Y:F2} {inTower.Z:F2}");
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
