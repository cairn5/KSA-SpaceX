using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The line helpers of the TOML subset: comments, key = value, strings and their escapes, and the quote round trip.
internal static class TomlLineChecks
{
    public static void Run()
    {
        Check("a comment is stripped outside a string", TomlLines.StripComment("a = 1 # note") == "a = 1 ");
        Check("a '#' inside a string is kept", TomlLines.StripComment("a = \"x # y\" # note") == "a = \"x # y\" ");
        Check("an escaped quote does not end a string", TomlLines.StripComment("a = \"x \\\" # y\"") == "a = \"x \\\" # y\"");
        Check("a bare value splits", TomlLines.TrySplit("min = -45", out string k, out string v, out bool q) && k == "min" && v == "-45" && !q);
        Check("a string value splits and is marked quoted", TomlLines.TrySplit("part = \"KSAStarbase_Prefab_TowerA\"", out k, out v, out q) && v == "KSAStarbase_Prefab_TowerA" && q);
        Check("a literal string is taken as it is", TomlLines.TrySplit("p = 'C:\\x'", out _, out v, out q) && v == "C:\\x" && q);
        Check("escapes are undone", TomlLines.TrySplit("s = \"a\\\"b\\\\c\\nd\\te\\rf\\u00e9\"", out _, out v, out _) && v == "a\"b\\c\nd\te\rf\u00e9", v);
        Check("an unclosed string does not split", !TomlLines.TrySplit("s = \"open", out _, out _, out _));
        Check("a bad escape does not split", !TomlLines.TrySplit("s = \"a\\qb\"", out _, out _, out _));
        Check("a short \\u escape does not split", !TomlLines.TrySplit("s = \"\\u12\"", out _, out _, out _) && !TomlLines.TrySplit("s = \"\\u\"", out _, out _, out _));
        Check("a line with no key or value does not split", !TomlLines.TrySplit("= 1", out _, out _, out _) && !TomlLines.TrySplit("a =", out _, out _, out _)
            && !TomlLines.TrySplit("plain", out _, out _, out _));

        string awkward = "Tower \"A\" \\ one\nline\ttab\rcr\u0001end";
        string quoted = TomlLines.Quote(awkward);
        Check("Quote writes one line", !quoted.Contains('\n') && !quoted.Contains('\r') && !quoted.Contains('\u0001'), quoted);
        Check("Quote reads back as it was", TomlLines.TrySplit("vehicle = " + quoted, out _, out v, out q) && q && v == awkward, v);
        Check("a quoted string with a '#' survives the comment strip", TomlLines.TrySplit(TomlLines.StripComment("x = " + TomlLines.Quote("a # b") + " # c"), out _, out v, out _) && v == "a # b", v);
    }
}
