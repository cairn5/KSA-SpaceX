using System.Globalization;
using System.Text;

namespace KSAStarbase;

/// <summary>
/// The line helpers of the small TOML subset that the tower declaration and the save sidecar use: bare keys, and
/// string, number or true/false values, one per line. The same rules as AdvancedFlightComputer's landing site file,
/// copied here so that this mod depends on nothing but the game. Pure, and neither method throws.
/// </summary>
internal static class TomlLines
{
    /// <summary>The line without its comment. A '#' starts a comment only outside a string.</summary>
    public static string StripComment(string line)
    {
        char quote = '\0';
        for (int i = 0; i < line.Length; i++)
        {
            char c = line[i];
            if (quote == '"' && c == '\\')
            {
                i++;
                continue;
            }
            if (quote != '\0')
            {
                if (c == quote)
                    quote = '\0';
                continue;
            }
            if (c is '"' or '\'')
                quote = c;
            else if (c == '#')
                return line.Substring(0, i);
        }
        return line;
    }

    /// <summary>
    /// Splits "key = value". A value in double quotes has its escapes undone (\" \\ \n \t \r \uXXXX), one in single
    /// quotes is taken as it is, and either sets <paramref name="quoted"/>. Returns false for a line that is not
    /// key = value, or whose string does not close.
    /// </summary>
    public static bool TrySplit(string line, out string key, out string value, out bool quoted)
    {
        key = value = "";
        quoted = false;
        int eq = line.IndexOf('=');
        if (eq < 1)
            return false;
        key = line.Substring(0, eq).Trim();
        if (key.Length >= 2 && key[0] == '"' && key[^1] == '"')
            key = key.Substring(1, key.Length - 2);
        string raw = line.Substring(eq + 1).Trim();
        if (key.Length == 0 || raw.Length == 0)
            return false;
        if (raw[0] == '\'')
        {
            if (raw.Length < 2 || raw[^1] != '\'')
                return false;
            value = raw.Substring(1, raw.Length - 2);
            quoted = true;
            return true;
        }
        if (raw[0] != '"')
        {
            value = raw;
            return true;
        }
        if (raw.Length < 2 || raw[^1] != '"')
            return false;
        var text = new StringBuilder();
        for (int i = 1; i < raw.Length - 1; i++)
        {
            char c = raw[i];
            if (c == '"')
                return false;
            if (c != '\\')
            {
                text.Append(c);
                continue;
            }
            if (++i >= raw.Length - 1)
                return false;
            switch (raw[i])
            {
                case '"': text.Append('"'); break;
                case '\\': text.Append('\\'); break;
                case 'n': text.Append('\n'); break;
                case 't': text.Append('\t'); break;
                case 'r': text.Append('\r'); break;
                case 'u':
                    // Four hex digits, all before the closing quote.
                    if (i + 4 > raw.Length - 2
                        || !ushort.TryParse(raw.AsSpan(i + 1, 4), NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture, out ushort code))
                        return false;
                    text.Append((char)code);
                    i += 4;
                    break;
                default: return false;
            }
        }
        value = text.ToString();
        quoted = true;
        return true;
    }

    /// <summary>A string in double quotes that <see cref="TrySplit"/> reads back as it was.</summary>
    public static string Quote(string value)
    {
        var sb = new StringBuilder(value.Length + 2);
        sb.Append('"');
        foreach (char c in value)
        {
            switch (c)
            {
                case '"': sb.Append("\\\""); break;
                case '\\': sb.Append("\\\\"); break;
                case '\n': sb.Append("\\n"); break;
                case '\t': sb.Append("\\t"); break;
                case '\r': sb.Append("\\r"); break;
                default:
                    if (char.IsControl(c))
                        sb.Append("\\u").Append(((int)c).ToString("X4", CultureInfo.InvariantCulture));
                    else
                        sb.Append(c);
                    break;
            }
        }
        return sb.Append('"').ToString();
    }
}
