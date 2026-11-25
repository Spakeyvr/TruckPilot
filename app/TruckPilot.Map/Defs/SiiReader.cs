using System.Globalization;
using System.Text;

namespace TruckPilot.Map.Defs;

/// <summary>One unit of a text SII file: <c>type : name { key: value  key[]: value }</c>.</summary>
public sealed class SiiUnit
{
    public required string Type;
    public required string Name;
    public readonly Dictionary<string, List<string>> Attributes = new(StringComparer.Ordinal);

    public string? Get(string key) => Attributes.TryGetValue(key, out var v) && v.Count > 0 ? v[^1] : null;
    public IReadOnlyList<string> GetAll(string key) => Attributes.TryGetValue(key, out var v) ? v : [];
    public float GetFloat(string key, float fallback = 0) => Get(key) is string s && SiiReader.TryParseFloat(s, out float f) ? f : fallback;
}

/// <summary>
/// Minimal reader for the game's text definition files (SiiNunit). Only what the map data needs:
/// units, scalar and array attributes, comments and @include.
/// </summary>
public static class SiiReader
{
    /// <param name="readInclude">Resolves an @include path (absolute paths start with '/') to file text, or null.</param>
    public static List<SiiUnit> Parse(string text, Func<string, string?>? readInclude = null)
    {
        var units = new List<SiiUnit>();
        ParseInto(text, units, readInclude, 0);
        return units;
    }

    private static void ParseInto(string text, List<SiiUnit> units, Func<string, string?>? readInclude, int includeDepth)
    {
        SiiUnit? current = null;
        SiiUnit? pending = null;        // header seen, waiting for its '{'
        foreach (string raw in text.Split('\n'))
        {
            string line = StripComment(raw).Trim();
            if (line.Length == 0 || line == "SiiNunit") continue;

            if (line.StartsWith("@include", StringComparison.Ordinal))
            {
                int a = line.IndexOf('"'), b = line.LastIndexOf('"');
                if (readInclude != null && includeDepth < 8 && a >= 0 && b > a && readInclude(line[(a + 1)..b]) is string inc)
                    ParseInto(inc, units, readInclude, includeDepth + 1);
                continue;
            }
            if (line == "{")
            {
                if (pending != null) { current = pending; pending = null; units.Add(current); }
                continue;
            }
            if (line == "}") { current = null; pending = null; continue; }

            int colon = line.IndexOf(':');
            if (colon <= 0) continue;
            string left = line[..colon].Trim();
            string right = line[(colon + 1)..].Trim();

            if (current == null)
            {
                // unit header: "type : name" optionally followed by '{' on the same line
                bool open = right.EndsWith('{');
                if (open) right = right[..^1].Trim();
                var unit = new SiiUnit { Type = left, Name = right };
                if (open) { current = unit; units.Add(unit); } else pending = unit;
                continue;
            }

            int bracket = left.IndexOf('[');
            string key = bracket >= 0 ? left[..bracket] : left;
            if (right.Length >= 2 && right[0] == '"' && right[^1] == '"') right = right[1..^1];
            if (!current.Attributes.TryGetValue(key, out var list)) current.Attributes[key] = list = new List<string>();
            list.Add(right);
        }
    }

    private static string StripComment(string line)
    {
        bool quoted = false;
        for (int i = 0; i < line.Length; i++)
        {
            char c = line[i];
            if (c == '"') quoted = !quoted;
            else if (!quoted && (c == '#' || (c == '/' && i + 1 < line.Length && line[i + 1] == '/'))) return line[..i];
        }
        return line;
    }

    /// <summary>Floats are decimal text or, in files the game wrote itself, '&amp;' followed by the IEEE bits in hex.</summary>
    public static bool TryParseFloat(string s, out float value)
    {
        s = s.Trim();
        if (s.StartsWith('&') && uint.TryParse(s.AsSpan(1), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out uint bits))
        {
            value = BitConverter.UInt32BitsToSingle(bits);
            return true;
        }
        return float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out value);
    }

    /// <summary>Parses "(a, b, ...)" tuples.</summary>
    public static float[] ParseTuple(string s)
    {
        var parts = s.Trim().TrimStart('(').TrimEnd(')').Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
        var result = new float[parts.Length];
        for (int i = 0; i < parts.Length; i++) TryParseFloat(parts[i], out result[i]);
        return result;
    }

    public static string Decode(byte[] data)
    {
        // UTF-8, optional BOM
        int skip = data.Length >= 3 && data[0] == 0xEF && data[1] == 0xBB && data[2] == 0xBF ? 3 : 0;
        return Encoding.UTF8.GetString(data, skip, data.Length - skip);
    }
}
