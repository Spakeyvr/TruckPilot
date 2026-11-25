namespace TruckPilot.Map.Scs;

/// <summary>SCS "token": up to 12 characters from [0-9a-z_] packed base-38 into 8 bytes, first character least significant.</summary>
public static class Token
{
    private const string Chars = "\00123456789abcdefghijklmnopqrstuvwxyz_";

    public static string ToString(ulong token)
    {
        Span<char> buf = stackalloc char[13];
        int n = 0;
        while (token != 0 && n < buf.Length)
        {
            buf[n++] = Chars[(int)(token % 38)];
            token /= 38;
        }
        return new string(buf[..n]);
    }

    public static ulong FromString(string text)
    {
        ulong result = 0, mul = 1;
        foreach (char c in text.ToLowerInvariant())
        {
            int idx = Chars.IndexOf(c);
            if (idx <= 0) throw new ArgumentException($"'{c}' is not valid in a token");
            result += mul * (ulong)idx;
            mul *= 38;
        }
        return result;
    }
}
