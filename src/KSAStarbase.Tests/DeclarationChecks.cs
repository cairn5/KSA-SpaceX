using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The tower declaration: the KSAStarship file read exactly (the fixture copy), the live file read cleanly, riders
// sorted after what they ride, every kind of bad entry left out with its note, and no input that makes the parse throw.
internal static class DeclarationChecks
{
    public static void Run()
    {
        Fixture();
        Strips();
        Live();
        Riders();
        BadEntries();
        Formats();
        NeverThrows();
    }

    private static void Fixture()
    {
        TowerSpec? tower = FixtureTower(out List<string> notes);
        Check("the KSAStarship declaration reads with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the KSAStarship declaration has one tower", tower != null);
        if (tower == null)
            return;
        Check("the tower keeps its part, name, pad and pad-clear height", tower.PartId == TowerPart && tower.Name == "OLIT-1"
            && tower.Pad == "Starbase OLM A" && tower.PadClearM == 150.0 && !tower.Aero);
        Check("the booster axis is 32 m east of the tower root", tower.BoosterAxis is { } axis && Near(axis, new TowerVec3(0.0, 32.0, 0.0)));
        Check("the tower has four actuators", tower.Actuators.Length == 4, tower.Actuators.Length.ToString());
        if (tower.Actuators.Length != 4)
            return;
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), qd = tower.IndexOf("QD");
        Check("every actuator is found by name", carriage >= 0 && port >= 0 && stbd >= 0 && qd >= 0);
        Check("the arms ride the carriage, which comes first", tower.Actuators[port].Parent == carriage && tower.Actuators[stbd].Parent == carriage
            && carriage < port && carriage < stbd && tower.Actuators[carriage].Parent == -1 && tower.Actuators[qd].Parent == -1);
        ActuatorSpec c = tower.Actuators[carriage], p = tower.Actuators[port], s = tower.Actuators[stbd], q = tower.Actuators[qd];
        Check("the carriage translates up with its limits, speeds and display base", c.Kind == ActuatorKind.Translate && Near(c.Axis, new TowerVec3(1, 0, 0))
            && c.Min == -85 && c.Max == 9 && c.Rate == 2 && c.Accel == 2 && c.ContactRate == 1.2 && c.Display(0.0) == 120.0 && c.Unit == "m"
            && c.SubpartId == "KSAStarbase_Subpart_Carriage" && c.Label == "CARRIAGE");
        Check("the port arm hinges about +X through its pivot", p.Kind == ActuatorKind.Hinge && Near(p.Axis, new TowerVec3(1, 0, 0))
            && p.Pivot is { } pp && Near(pp, new TowerVec3(120, 10.5, 0.35)) && p.Min == -68 && p.Max == 0 && p.Display(0.0) == 60.0 && p.ContactRate == 3);
        Check("the starboard arm hinges about -X through its pivot", s.Kind == ActuatorKind.Hinge && Near(s.Axis, new TowerVec3(-1, 0, 0))
            && s.Pivot is { } sp && Near(sp, new TowerVec3(120, 10.5, -0.35)) && s.Label == "STARBOARD ARM" && s.Unit == "deg");
        Check("the QD arm runs 0 to 80 deg and shows -80 at rest", q.Min == 0 && q.Max == 80 && q.Display(0.0) == -80.0 && q.ContactRate == 2
            && q.Pivot is { } qp && Near(qp, new TowerVec3(91, 0.2828, -13.2936)));
        Check("the QD interlock reads", tower.Interlocks.Length == 1 && tower.Interlocks[0] is { } rule && rule.Guard == qd && rule.Blocks == carriage
            && rule.ClearBelow && rule.ClearAt == 5 && rule.From == -34.5 && rule.To == -9.5);
        Check("the five presets read", tower.Presets.Length == 5 && tower.Preset("PARK") != null && tower.Preset("PRE-LAUNCH") != null
            && tower.Preset("LAUNCH") != null && tower.Preset("CLOSE") != null);
        PresetSpec? catchReady = tower.Preset("CATCH-READY");
        Check("CATCH-READY keeps its four values", catchReady != null && catchReady.Values.Length == 4
            && catchReady.Values.Contains((qd, 0.0)) && catchReady.Values.Contains((carriage, -20.0)) && catchReady.Values.Contains((port, -35.0)) && catchReady.Values.Contains((stbd, -35.0)));
        Check("CATCH-READY puts the carriage in the QD band", catchReady != null && tower.Interlocks.Length == 1 && tower.Interlocks[0].InBand(-20.0));
        Check("LAUNCH is the safe rest pose: QD arm retracted, arms open, carriage parked", tower.Preset("LAUNCH") is { } launch && launch.Values.Length == 4
            && launch.Values.All(v => v.Value == 0.0));
        Check("PRE-LAUNCH puts the QD arm out with the carriage parked", tower.Preset("PRE-LAUNCH") is { } pre && pre.Values.Contains((qd, 80.0)) && pre.Values.Contains((carriage, 0.0)));
        Check("CLOSE names only the arms", tower.Preset("CLOSE") is { } close && close.Values.Length == 2 && close.Values.All(v => v.Actuator == port || v.Actuator == stbd));
        Check("the rest pose keeps the interlock (the safe rest pose)", tower.InterlocksAllow(new double[4]));
    }

    /// <summary>
    /// The tower as the next Blender build and Bundle export will write it (2026-11-29, T5): the fixture's four actuators
    /// and the two rail caps (each arm's whole catch rail on its struts), translates down 0.4 m riding each arm, that go back to rest by themselves. The fixture
    /// file itself stays the four-actuator tower the kinematics and limiter checks are written for; the caps' pivots
    /// here stand in for the export's.
    /// </summary>
    internal static readonly string[] RailCapActuators =
    [
        "[[actuator]]", "part = \"KSAStarbase_Prefab_TowerA\"", "name = \"RAILCAP-PORT\"", "label = \"PORT RAIL CAP\"", "subpart = \"KSAStarbase_Subpart_RailCapPort\"",
        "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "pivotX = 120.4", "pivotY = 16.0105", "pivotZ = 21.9945", "rides = \"PORT\"",
        "min = -0.4", "max = 0", "rate = 1", "accel = 1", "displayBase = 0", "unit = \"m\"", "returns = true",
        "[[actuator]]", "part = \"KSAStarbase_Prefab_TowerA\"", "name = \"RAILCAP-STBD\"", "label = \"STARBOARD RAIL CAP\"", "subpart = \"KSAStarbase_Subpart_RailCapStarboard\"",
        "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "pivotX = 120.4", "pivotY = 16.0105", "pivotZ = -21.9945", "rides = \"STBD\"",
        "min = -0.4", "max = 0", "rate = 1", "accel = 1", "displayBase = 0", "unit = \"m\"", "returns = true",
    ];

    private static void Strips()
    {
        string[] lines = FixtureLines().Concat(RailCapActuators).ToArray();
        TowerSpec? tower = ParseOne(lines, "KSAStarship/" + TowerDeclarationFile.FileName, out List<string> notes);
        Check("rail caps: the tower with its two strips reads with no notes, six actuators", tower != null && notes.Count == 0 && tower.Actuators.Length == 6,
            string.Join(" | ", notes));
        if (tower == null || tower.Actuators.Length != 6)
            return;
        int port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), sp = tower.IndexOf("RAILCAP-PORT"), ss = tower.IndexOf("RAILCAP-STBD");
        ActuatorSpec a = tower.Actuators[sp], b = tower.Actuators[ss];
        Check("rail caps: each strip translates up its axis 0.4 m down to 0, riding its own arm, after it", a.Kind == ActuatorKind.Translate && b.Kind == ActuatorKind.Translate
            && a.Parent == port && b.Parent == stbd && sp > port && ss > stbd && a.Min == -0.4 && a.Max == 0.0 && Near(a.Axis, new TowerVec3(1, 0, 0))
            && a.SubpartId == "KSAStarbase_Subpart_RailCapPort" && b.SubpartId == "KSAStarbase_Subpart_RailCapStarboard" && a.Label == "PORT RAIL CAP");
        Check("rail caps: the strips go back to rest by themselves (returns), nothing else does", a.Returns && b.Returns
            && tower.Actuators.Where(x => x != a && x != b).All(x => !x.Returns));
        Check("rail caps: the strips' rest pose keeps the interlock", tower.InterlocksAllow(new double[6]));
        Check("rail caps: a strip names a translate riding its arm", CatchRegistry.RailCapActuatorProblem(tower, "RAILCAP-PORT", "PORT") == ""
            && CatchRegistry.RailCapActuatorProblem(tower, "RAILCAP-STBD", "STBD") == "" && CatchRegistry.RailCapActuatorProblem(tower, "RAILCAP-PORT", "STBD").Contains("does not ride")
            && CatchRegistry.RailCapActuatorProblem(tower, "QD", "PORT").Contains("not a translate") && CatchRegistry.RailCapActuatorProblem(tower, "NOPE", "PORT").Contains("no actuator"));
        var arms = new List<CatchArmsSpec>();
        var points = new List<CatchPointSpec>();
        var armNotes = new List<string>();
        CatchDeclarationFile.Parse(LiveLines(), "live", arms, points, armNotes);
        var regNotes = new List<string>();
        CatchRegistry.Set(arms, points, [tower], regNotes);
        Check("rail caps: with the strips in the tower the live catch arms are kept with no note", CatchRegistry.ArmsOf(TowerPart) != null && regNotes.Count == 0
            && CatchRegistry.IsRailCap(TowerPart, "RAILCAP-PORT") && CatchRegistry.IsRailCap(TowerPart, "RAILCAP-STBD") && !CatchRegistry.IsRailCap(TowerPart, "PORT")
            && !CatchRegistry.IsRailCap(TowerPart, ""), string.Join(" | ", regNotes));
        CatchRegistry.Reset();
        string[] wrong = lines.Select(l => l == "returns = true" ? "returns = 1" : l).ToArray();
        ParseOne(wrong, "Test/" + TowerDeclarationFile.FileName, out List<string> wrongNotes);
        Check("rail caps: a returns that is not true or false leaves the actuator out with a note", wrongNotes.Exists(n => n.Contains("returns '1'")), string.Join(" | ", wrongNotes));
    }

    // The mod's own file as Bundle last wrote it: these hold whatever its numbers become.
    private static void Live()
    {
        TowerSpec? tower = ParseOne(LiveLines(), "KSAStarship/" + TowerDeclarationFile.FileName, out List<string> notes);
        Check("the live mod/KSAStarbaseTowers.toml reads with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the live declaration has the tower part with actuators", tower != null && tower.PartId == TowerPart && tower.Actuators.Length > 0);
        if (tower == null)
            return;
        Check("every live actuator's range holds the rest pose", tower.Actuators.All(a => a.Min <= 0.0 && 0.0 <= a.Max && a.Min < a.Max));
        Check("the live rest pose keeps every interlock", tower.InterlocksAllow(new double[tower.Actuators.Length]));
        Check("every live rider comes after what it rides", tower.Actuators.Select((a, i) => a.Parent < i && (a.Parent >= 0) == (a.Rides.Length > 0)).All(ok => ok));
        Check("every live preset names actuators inside their ranges", tower.Presets.All(p => p.Values.All(v => v.Value >= tower.Actuators[v.Actuator].Min && v.Value <= tower.Actuators[v.Actuator].Max)));
    }

    private static void Riders()
    {
        // A rider declared before what it rides on comes after it, and a chain of riders keeps its order.
        string[] reordered =
        [
            "format = 1",
            "[[tower]]", "part = \"T\"", "name = \"T\"",
            "[[actuator]]", "part = \"T\"", "name = \"TIP\"", "subpart = \"S3\"", "kind = \"hinge\"", "axisX = 0", "axisY = 0", "axisZ = 2",
            "pivotX = 0", "pivotY = 5", "pivotZ = 0", "rides = \"ARM\"", "min = -10", "max = 10", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"ARM\"", "subpart = \"S2\"", "kind = \"hinge\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "pivotX = 0", "pivotY = 1", "pivotZ = 0", "rides = \"LIFT\"", "min = -10", "max = 10", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"LIFT\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "min = 0", "max = 10", "rate = 1",
        ];
        TowerSpec? chain = ParseOne(reordered, "Test/" + TowerDeclarationFile.FileName, out List<string> sortedNotes);
        Check("riders are sorted after what they ride", chain != null && chain.Actuators.Length == 3 && chain.Actuators[0].Name == "LIFT"
            && chain.Actuators[1].Name == "ARM" && chain.Actuators[1].Parent == 0 && chain.Actuators[2].Name == "TIP" && chain.Actuators[2].Parent == 1,
            chain == null ? string.Join(" | ", sortedNotes) : string.Join(",", chain.Actuators.Select(a => $"{a.Name}<{a.Parent}")));
        Check("an axis is made unit length, a translate needs no pivot, and accel defaults to rate", chain != null && Near(chain.Actuators[2].Axis, new TowerVec3(0, 0, 1))
            && chain.Actuators[0].Pivot == null && chain.Actuators[0].Accel == 1 && chain.Actuators[1].Unit == "deg" && chain.Actuators[0].Unit == "m" && sortedNotes.Count == 0,
            string.Join(" | ", sortedNotes));

        // A rider of an actuator that was itself left out is told so, and so is the rider of that rider.
        string[] dropped =
        [
            "format = 1",
            "[[tower]]", "part = \"T\"", "name = \"T\"",
            "[[actuator]]", "part = \"T\"", "name = \"LIFT\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = 0", "max = 10",
            "[[actuator]]", "part = \"T\"", "name = \"ARM\"", "subpart = \"S2\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = 0", "max = 1", "rate = 1", "rides = \"LIFT\"",
            "[[actuator]]", "part = \"T\"", "name = \"TIP\"", "subpart = \"S3\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = 0", "max = 1", "rate = 1", "rides = \"ARM\"",
            "[[actuator]]", "part = \"T\"", "name = \"SELF\"", "subpart = \"S4\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = 0", "max = 1", "rate = 1", "rides = \"SELF\"",
        ];
        TowerSpec? none = ParseOne(dropped, "Test/" + TowerDeclarationFile.FileName, out List<string> droppedNotes);
        string all = string.Join(" | ", droppedNotes);
        Check("riders of a left-out actuator are left out and say why", none != null && none.Actuators.Length == 0
            && droppedNotes.Exists(n => n.Contains("'ARM' is left out because it rides 'LIFT', which is left out"))
            && droppedNotes.Exists(n => n.Contains("'TIP' is left out because it rides 'ARM', which is left out")), all);
        Check("an actuator that rides itself is a loop", droppedNotes.Exists(n => n.Contains("'SELF' is left out because what it rides on rides round in a loop")), all);
        Check("a tower left with no actuator says so", droppedNotes.Exists(n => n.Contains("has no actuator that KSAStarbase can move")), all);
    }

    private static void BadEntries()
    {
        string[] bad =
        [
            "format = 1",
            "colour = \"red\"",
            "[[tower]]", "part = \"T\"", "name = \"T\"", "padClearM = 120", "flavour = 1",
            "[[tower]]", "part = \"T\"", "name = \"Again\"",
            "[[tower]]", "name = \"NoPart\"",
            "[[tower]]", "part = \"Thin\"", "name = \"Thin\"", "boosterAxisX = 1",
            "[[preset]]", "part = \"Thin\"", "name = \"P\"", "values = \"A=0\"",
            "[[mount]]", "part = \"T\"",
            "[[actuator]]", "part = \"T\"", "name = \"GOOD\"", "subpart = \"S0\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"Elsewhere\"", "name = \"X\"",
            "[[actuator]]", "part = \"T\"", "name = \"NORATE\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1",
            "[[actuator]]", "part = \"T\"", "name = \"OFFREST\"", "subpart = \"S2\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = 1", "max = 2", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"NOPIVOT\"", "subpart = \"S3\"", "kind = \"hinge\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"SPIN\"", "subpart = \"S4\"", "kind = \"spin\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"ORPHAN\"", "subpart = \"S5\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1", "rides = \"NOBODY\"",
            "[[actuator]]", "part = \"T\"", "name = \"LOOPA\"", "subpart = \"S6\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1", "rides = \"LOOPB\"",
            "[[actuator]]", "part = \"T\"", "name = \"LOOPB\"", "subpart = \"S7\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1", "rides = \"LOOPA\"",
            "[[actuator]]", "part = \"T\"", "name = \"GOOD\"", "subpart = \"S8\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"ZEROAXIS\"", "subpart = \"S9\"", "kind = \"translate\"", "axisX = 0", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = \"fast\"",
            "[[actuator]]", "part = \"T\"", "name = \"SAMESUB\"", "subpart = \"S0\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[interlock]]", "part = \"T\"", "guard = \"GOOD\"", "blocks = \"GOOD\"", "guardClearMax = 0", "from = 0", "to = 1",
            "[[interlock]]", "part = \"T\"", "guard = \"GOOD\"", "blocks = \"NORATE\"", "guardClearMax = 0", "guardClearMin = 0", "from = 0", "to = 1",
            "[[preset]]", "part = \"T\"", "name = \"FAR\"", "values = \"GOOD=5\"",
            "[[preset]]", "part = \"T\"", "name = \"WHO\"", "values = \"NOBODY=0\"",
            "[[preset]]", "part = \"T\"", "name = \"OK\"", "values = \"GOOD=0.5;\"",
            "[[preset]]", "part = \"T\"", "name = \"OK\"", "values = \"GOOD=0\"",
            "[[preset]]", "part = \"T\"", "name = \"BARE\"", "values = 1",
            "this is not a key",
        ];
        var badTowers = new List<TowerSpec>();
        var badNotes = new List<string>();
        bool threw = false;
        try
        {
            TowerDeclarationFile.Parse(bad, "Bad/" + TowerDeclarationFile.FileName, badTowers, badNotes);
        }
        catch (Exception)
        {
            threw = true;
        }
        Check("a file full of bad entries does not throw", !threw);
        TowerSpec? kept = badTowers.Count == 1 ? badTowers[0] : null;
        Check("the good tower, actuator and preset of a bad file stay", kept != null && kept.PartId == "T" && kept.PadClearM == 120
            && kept.Actuators.Length == 1 && kept.Actuators[0].Name == "GOOD" && kept.Interlocks.Length == 0 && kept.Presets.Length == 1 && kept.Presets[0].Name == "OK"
            && kept.Presets[0].Values.Length == 1 && kept.Presets[0].Values[0] == (0, 0.5),
            kept == null ? $"{badTowers.Count} towers" : $"{kept.Actuators.Length} actuators, {kept.Interlocks.Length} interlocks, {kept.Presets.Length} presets");
        string all = string.Join(" | ", badNotes);
        bool Noted(string text) => badNotes.Exists(n => n.Contains(text, StringComparison.Ordinal));
        Check("a top-level key other than format is a note", Noted(":2: the key 'colour'"), all);
        Check("an unknown key in a kept table is a note", Noted("flavour"), all);
        Check("a second tower for one part is a note", Noted("an earlier [[tower]] in this file declares that part"), all);
        Check("a tower with no part is a note", Noted("a tower is left out, because it has no part"), all);
        Check("a partial booster axis is a note", Noted("only some of boosterAxisX"), all);
        Check("an unknown table is a note", Noted("'[[mount]]' is not one KSAStarbase reads"), all);
        Check("an actuator on an undeclared part is a note", Noted("names the part 'Elsewhere'"), all);
        Check("an actuator with no rate is a note", Noted("'NORATE' is left out because it has no rate"), all);
        Check("a range that leaves out the rest pose is a note", Noted("'OFFREST' is left out because it has a range that does not hold 0"), all);
        Check("a hinge with no pivot is a note", Noted("'NOPIVOT' is left out because it has no pivot"), all);
        Check("an unknown kind is a note", Noted("kind 'spin'"), all);
        Check("riding an actuator that is not there is a note", Noted("'ORPHAN' is left out because it rides 'NOBODY', which this tower has not"), all);
        Check("riding in a loop is a note for each actuator in it", Noted("'LOOPA' is left out because what it rides on rides round in a loop") && Noted("'LOOPB' is left out because what it rides on rides round in a loop"), all);
        Check("a second actuator with one name is a note", Noted("the name of an earlier actuator"), all);
        Check("a second actuator on one subpart is a note", Noted("'SAMESUB' is left out because it has the subpart of an earlier actuator"), all);
        Check("a zero axis and a text rate are one note", badNotes.Count(n => n.Contains("'ZEROAXIS'", StringComparison.Ordinal)) == 1 && Noted("an axis of zero length, rate 'fast'"), all);
        Check("an interlock of an actuator on itself is a note", Noted("the same actuator as guard and blocks"), all);
        Check("an interlock with both clear ends, on a dropped actuator, is a note", Noted("blocks 'NORATE', which is not an actuator of this tower") && Noted("not exactly one of guardClearMax and guardClearMin"), all);
        Check("a preset outside the range is a note", Noted("'FAR' is left out because it has GOOD = 5, outside -1 to 1"), all);
        Check("a preset of an unknown actuator is a note", Noted("a value for 'NOBODY'"), all);
        Check("a second preset with one name is a note", Noted("the preset 'OK' is left out because an earlier preset"), all);
        Check("a preset whose values are not a string is a note", Noted("'BARE' is left out because it has values that are not a string"), all);
        Check("a line that is not key = value is a note", Noted("'this is not a key' is not key = value"), all);
        Check("a tower with a partial axis is left out, and takes its tables with it under one note", !badTowers.Exists(t => t.PartId == "Thin")
            && badNotes.Count(n => n.Contains("'Thin'", StringComparison.Ordinal)) == 1, all);

        // An interlock whose clear end the guard cannot reach, and one whose band lies outside the blocked range.
        string[] rules =
        [
            "format = 1",
            "[[tower]]", "part = \"T\"", "name = \"T\"",
            "[[actuator]]", "part = \"T\"", "name = \"G\"", "subpart = \"S0\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = 0", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"B\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[interlock]]", "part = \"T\"", "guard = \"G\"", "blocks = \"B\"", "guardClearMax = -0.5", "from = 0", "to = 1",
            "[[interlock]]", "part = \"T\"", "guard = \"G\"", "blocks = \"B\"", "guardClearMin = 0.5", "from = 2", "to = 3",
            "[[interlock]]", "part = \"T\"", "guard = \"G\"", "blocks = \"B\"", "guardClearMin = 0.5", "from = 0.5", "to = 0.2",
        ];
        TowerSpec? ruled = ParseOne(rules, "Rules/" + TowerDeclarationFile.FileName, out List<string> ruleNotes);
        string ruleAll = string.Join(" | ", ruleNotes);
        Check("an interlock whose guard cannot reach clear is left out", ruleNotes.Exists(n => n.Contains("a clear range that 'G' cannot reach")), ruleAll);
        Check("an interlock with a band outside the range is kept with a note", ruled != null && ruled.Interlocks.Length == 1 && !ruled.Interlocks[0].ClearBelow
            && ruleNotes.Exists(n => n.Contains("never holds 'B'")), ruleAll);
        Check("an interlock with its band the wrong way round is left out", ruleNotes.Exists(n => n.Contains("a from that is not below its to")), ruleAll);
    }

    private static void Formats()
    {
        var futureTowers = new List<TowerSpec>();
        var futureNotes = new List<string>();
        TowerDeclarationFile.Parse(["format = 2", "[[tower]]", "part = \"Z\"", "name = \"Z\""], "Future/" + TowerDeclarationFile.FileName, futureTowers, futureNotes);
        Check("a later format is ignored with one note", futureTowers.Count == 0 && futureNotes.Count == 1 && futureNotes[0].Contains("format 2"), string.Join(" | ", futureNotes));

        var quotedTowers = new List<TowerSpec>();
        var quotedNotes = new List<string>();
        TowerDeclarationFile.Parse(["format = \"1\"", "[[tower]]", "part = \"Z\"", "name = \"Z\""], "Quoted/" + TowerDeclarationFile.FileName, quotedTowers, quotedNotes);
        Check("a format that is a string is ignored with one note", quotedTowers.Count == 0 && quotedNotes.Count == 1, string.Join(" | ", quotedNotes));

        var bareTowers = new List<TowerSpec>();
        var bareNotes = new List<string>();
        TowerDeclarationFile.Parse(["[[tower]]", "part = \"Z\"", "name = \"Z\""], "Bare/" + TowerDeclarationFile.FileName, bareTowers, bareNotes);
        Check("a file with no format line is read as format 1, with a note", bareTowers.Count == 1 && bareNotes.Exists(n => n.Contains("no 'format = 1' line")), string.Join(" | ", bareNotes));

        // padClearM is kept for a later ascent hook: read, checked and otherwise ignored.
        var clearTowers = new List<TowerSpec>();
        var clearNotes = new List<string>();
        TowerDeclarationFile.Parse(["format = 1", "[[tower]]", "part = \"Z\"", "name = \"Z\"", "padClearM = 0", "[[tower]]", "part = \"Y\"", "name = \"Y\"", "padClearM = \"high\"",
            "[[tower]]", "part = \"X\"", "name = \"X\""], "Clear/" + TowerDeclarationFile.FileName, clearTowers, clearNotes);
        Check("a padClearM of zero or text leaves the tower out, and none is no height", clearTowers.Count == 1 && clearTowers[0].PartId == "X" && clearTowers[0].PadClearM == null
            && clearNotes.Exists(n => n.Contains("a padClearM that is not above zero")) && clearNotes.Exists(n => n.Contains("padClearM 'high', which is not a number")),
            string.Join(" | ", clearNotes));

        // A number past MaxMagnitude is a typo; an axis with large components is still made unit length.
        var hugeTowers = new List<TowerSpec>();
        var hugeNotes = new List<string>();
        TowerDeclarationFile.Parse(["format = 1", "[[tower]]", "part = \"Z\"", "name = \"Z\"",
            "[[actuator]]", "part = \"Z\"", "name = \"HUGE\"", "subpart = \"S0\"", "kind = \"translate\"", "axisX = -1", "axisY = 1e308", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"Z\"", "name = \"BIG\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 0", "axisY = 9e5", "axisZ = 9e5", "min = -1", "max = 1", "rate = 1"],
            "Huge/" + TowerDeclarationFile.FileName, hugeTowers, hugeNotes);
        Check("a number past the largest size leaves its entry out with a note", hugeNotes.Exists(n => n.Contains("'HUGE' is left out") && n.Contains("axisY 1e308, beyond")),
            string.Join(" | ", hugeNotes));
        Check("an axis with large components is made unit length", hugeTowers.Count == 1 && hugeTowers[0].Actuators.Length == 1
            && Near(hugeTowers[0].Actuators[0].Axis, new TowerVec3(0, Math.Sqrt(0.5), Math.Sqrt(0.5))), string.Join(" | ", hugeNotes));

        var empty = new List<TowerSpec>();
        var emptyNotes = new List<string>();
        TowerDeclarationFile.Parse([], "Empty/" + TowerDeclarationFile.FileName, empty, emptyNotes);
        Check("an empty file gives no towers and one note", empty.Count == 0 && emptyNotes.Count == 1);
    }

    // Mangled copies of the real file, and lines of random tokens: the parse must never throw, and whatever it keeps
    // must be a tower the limiter can use.
    private static void NeverThrows()
    {
        string[] fixture = FixtureLines();
        var random = new Random(20261127);
        string[] tokens =
        [
            "[[tower]]", "[[actuator]]", "[[interlock]]", "[[preset]]", "[[", "]]", "[tower]", "=", "\"", "'", "#", "\\", "\\u", ";",
            "part", "name", "kind", "hinge", "translate", "rides", "min", "max", "rate", "accel", "axisX", "axisY", "axisZ", "pivotX",
            "guard", "blocks", "guardClearMax", "guardClearMin", "from", "to", "values", "format", "1", "-0", "1e308", "1e309", "NaN",
            "Infinity", "-45", "0", "\"KSAStarbase_Prefab_TowerA\"", "\"CARRIAGE\"", "\"QD=;=;CARRIAGE\"", "\"CARRIAGE=1e400\"", "\u0000", "é",
        ];
        int threw = 0, broken = 0;
        string firstError = "", firstBroken = "";
        for (int round = 0; round < 3000; round++)
        {
            List<string> lines;
            if (round % 2 == 0)
            {
                lines = new List<string>(fixture);
                int edits = 1 + random.Next(6);
                for (int e = 0; e < edits && lines.Count > 0; e++)
                {
                    int at = random.Next(lines.Count);
                    string line = lines[at];
                    switch (random.Next(6))
                    {
                        case 0: lines.RemoveAt(at); break;
                        case 1: lines.Insert(at, tokens[random.Next(tokens.Length)]); break;
                        case 2: lines[at] = line.Length > 0 ? line.Remove(random.Next(line.Length), 1) : line; break;
                        case 3: lines[at] = line.Insert(random.Next(line.Length + 1), tokens[random.Next(tokens.Length)]); break;
                        case 4: lines.Insert(random.Next(lines.Count), line); break;
                        default: lines[at] = line.Replace("CARRIAGE", tokens[random.Next(tokens.Length)]); break;
                    }
                }
            }
            else
            {
                lines = new List<string>();
                int count = random.Next(40);
                for (int i = 0; i < count; i++)
                {
                    int words = random.Next(5);
                    lines.Add(string.Join(random.Next(2) == 0 ? " " : "", Enumerable.Range(0, words).Select(_ => tokens[random.Next(tokens.Length)])));
                }
            }
            var towers = new List<TowerSpec>();
            var notes = new List<string>();
            try
            {
                TowerDeclarationFile.Parse(lines, "Fuzz/" + TowerDeclarationFile.FileName, towers, notes);
                foreach (TowerSpec tower in towers)
                    if (Unusable(tower) is { } why && broken++ == 0)
                        firstBroken = why + " in: " + string.Join(" / ", lines);
            }
            catch (Exception ex)
            {
                if (threw++ == 0)
                    firstError = ex.ToString();
            }
        }
        Check("3000 mangled declarations never make the parse throw", threw == 0, firstError);
        Check("every tower a mangled declaration keeps is one the limiter can use", broken == 0, $"{broken}: {firstBroken}");
    }

    // What the limiter and the poser count on: ranges holding 0, positive speeds, unit axes, parents first, rules and
    // presets in range. Gives what is wrong, or null.
    private static string? Unusable(TowerSpec tower)
    {
        for (int i = 0; i < tower.Actuators.Length; i++)
        {
            ActuatorSpec a = tower.Actuators[i];
            if (!(a.Min <= 0.0 && a.Max >= 0.0 && a.Min < a.Max) || !double.IsFinite(a.Min) || !double.IsFinite(a.Max))
                return $"{a.Name} range {a.Min} to {a.Max}";
            if (!(a.Rate > 0.0) || !(a.Accel > 0.0) || a.ContactRate is <= 0.0 || !double.IsFinite(a.Rate) || !double.IsFinite(a.Accel)
                || a.ContactRate is double c && !double.IsFinite(c))
                return $"{a.Name} rate {a.Rate} accel {a.Accel} contact {a.ContactRate}";
            if (Math.Abs(a.Axis.Length() - 1.0) > 1e-9)
                return $"{a.Name} axis {a.Axis}";
            if (a.Parent >= i || (a.Parent >= 0) != (a.Rides.Length > 0))
                return $"{a.Name} parent {a.Parent} rides '{a.Rides}'";
            if (a.Kind == ActuatorKind.Hinge && a.Pivot == null)
                return $"{a.Name} hinge with no pivot";
        }
        foreach (InterlockSpec rule in tower.Interlocks)
            if ((uint)rule.Guard >= (uint)tower.Actuators.Length || (uint)rule.Blocks >= (uint)tower.Actuators.Length || rule.Guard == rule.Blocks || !(rule.From < rule.To))
                return $"rule {rule}";
        foreach (PresetSpec preset in tower.Presets)
            foreach ((int index, double value) in preset.Values)
                if ((uint)index >= (uint)tower.Actuators.Length || value < tower.Actuators[index].Min || value > tower.Actuators[index].Max)
                    return $"preset {preset.Name}";
        return null;
    }
}
