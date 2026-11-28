using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The save sidecar: positions only, by actuator name, through the text and back; a bad record is skipped with a note,
// and no text makes the parse throw.
internal static class SaveTextChecks
{
    public static void Run()
    {
        TowerSpec? tower = FixtureTower();
        if (tower == null)
        {
            Check("the fixture tower reads for the save checks", false);
            return;
        }
        RoundTrip(tower);
        BadText();
        NeverThrows();
    }

    private static void RoundTrip(TowerSpec tower)
    {
        var records = new List<TowerSaveRecord>
        {
            new("Starbase \"A\"\nsecond line # not a comment", TowerPart, 0, [("CARRIAGE", -12.5), ("PORT", -20.000000000000004), ("STBD", -20.0), ("QD", 0.1 + 0.2)]),
            new("Other", TowerPart, 1, [("QD", 80.0)]),
        };
        var text = new StringWriter();
        TowerSaveText.Write(text, records);
        var notes = new List<string>();
        // Split on '\n' alone: the writer's line ends are the platform's, and a '\r' left on a line must not matter.
        List<TowerSaveRecord> back = TowerSaveText.Parse(text.ToString().Split('\n'), notes);
        Check("the sidecar reads back with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the sidecar keeps every record and its key, a name with quotes, a line break and a '#' among them", back.Count == 2 && back[0].Vehicle == records[0].Vehicle
            && back[0].Part == TowerPart && back[0].Ordinal == 0 && back[1].Ordinal == 1, back.Count > 0 ? back[0].Vehicle : "none");
        Check("the sidecar keeps every value exactly", back.Count == 2 && back[0].Values.SequenceEqual(records[0].Values) && back[1].Values.SequenceEqual(records[1].Values));
        if (back.Count != 2)
            return;
        double[] saved = TowerSaveText.ByActuator(tower, back[1].Values, notes);
        Check("an actuator the record leaves out is the rest pose on restore", double.IsNaN(saved[tower.IndexOf("CARRIAGE")]) && saved[tower.IndexOf("QD")] == 80.0
            && notes.Count == 0);
        var motion = new TowerMotion(tower.Actuators.Length);
        TowerLimiter.Restore(tower, motion, saved);
        Check("a restored record starts nothing", motion.Current[tower.IndexOf("QD")] == 80.0 && motion.Current[tower.IndexOf("CARRIAGE")] == 0.0
            && motion.Command.SequenceEqual(motion.Current) && !motion.Moving);

        var unknown = new List<string>();
        TowerSaveText.ByActuator(tower, [("WINCH", 1.0)], unknown);
        Check("a name the tower does not know gets a note", unknown.Count == 1 && unknown[0].Contains("WINCH"));

        var empty = new StringWriter();
        TowerSaveText.Write(empty, []);
        var emptyNotes = new List<string>();
        Check("a save with no tower writes a file that reads back empty with no notes", TowerSaveText.Parse(empty.ToString().Split('\n'), emptyNotes).Count == 0 && emptyNotes.Count == 0,
            string.Join(" | ", emptyNotes));
    }

    private static void BadText()
    {
        var badNotes = new List<string>();
        List<TowerSaveRecord> bad = TowerSaveText.Parse(new[]
        {
            "format = 1",
            "[[tower]]", "vehicle = \"A\"", "part = \"P\"", "ordinal = -1", "values = \"QD=1\"",
            "[[tower]]", "vehicle = \"B\"", "part = \"P\"", "ordinal = 0", "values = \"QD=x;PORT=2\"",
            "[[other]]", "key = 1",
        }, badNotes);
        Check("a record without a valid ordinal is skipped, a bad value is left out, another table is noted",
            bad.Count == 1 && bad[0].Vehicle == "B" && bad[0].Values.Count == 1 && bad[0].Values[0] == ("PORT", 2.0) && badNotes.Count == 3, string.Join(" | ", badNotes));

        var unquotedNotes = new List<string>();
        Check("a vehicle that is not a string is skipped", TowerSaveText.Parse(new[] { "format = 1", "[[tower]]", "vehicle = A", "part = \"P\"", "ordinal = 0", "values = \"QD=1\"" }, unquotedNotes).Count == 0
            && unquotedNotes.Count == 1);
        var formatNotes = new List<string>();
        Check("a file of another format restores nothing", TowerSaveText.Parse(new[] { "format = 2", "[[tower]]", "vehicle = \"A\"", "part = \"P\"", "ordinal = 0", "values = \"QD=1\"" }, formatNotes).Count == 0
            && formatNotes.Count == 1);
        var noFormat = new List<string>();
        Check("a file with no format line restores nothing", TowerSaveText.Parse(new[] { "[[tower]]", "vehicle = \"A\"", "part = \"P\"", "ordinal = 0", "values = \"QD=1\"" }, noFormat).Count == 0
            && noFormat.Count == 1);
        var infNotes = new List<string>();
        Check("a value that is not finite is left out", TowerSaveText.ParseValues("QD=Infinity;PORT=NaN;STBD=1e999;CARRIAGE=-3", infNotes) is { Count: 1 } finite && finite[0] == ("CARRIAGE", -3.0)
            && infNotes.Count == 3, string.Join(" | ", infNotes));
    }

    private static void NeverThrows()
    {
        var random = new Random(4242);
        string[] tokens = ["[[tower]]", "[[", "format", "=", "1", "\"", "'", "#", "\\", "vehicle", "part", "ordinal", "values", "\"QD=1;;=;X\"", "-0", "1e999", "\u0000", "é", ";", "\\u00"];
        int threw = 0;
        string firstError = "";
        for (int round = 0; round < 2000; round++)
        {
            var lines = new List<string>();
            int count = random.Next(30);
            for (int i = 0; i < count; i++)
                lines.Add(string.Join(random.Next(2) == 0 ? " " : "", Enumerable.Range(0, random.Next(5)).Select(_ => tokens[random.Next(tokens.Length)])));
            try
            {
                TowerSaveText.Parse(lines, new List<string>());
            }
            catch (Exception ex)
            {
                if (threw++ == 0)
                    firstError = ex.ToString();
            }
        }
        Check("2000 random sidecars never make the parse throw", threw == 0, firstError);
    }
}
