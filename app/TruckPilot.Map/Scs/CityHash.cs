// CityHash64, version 1.0.3 (the variant SCS archives use for path hashes).
// Own C# implementation of Google's public CityHash algorithm (Copyright (c) 2011 Google, Inc., MIT license).
using System.Buffers.Binary;
using System.Text;

namespace TruckPilot.Map.Scs;

public static class CityHash
{
    private const ulong K0 = 0xc3a5c85c97cb3127UL;
    private const ulong K1 = 0xb492b66fbe98f273UL;
    private const ulong K2 = 0x9ae16a3b2f90404fUL;
    private const ulong K3 = 0xc949d7c7509e6557UL;

    public static ulong Hash64(string s) => Hash64(Encoding.UTF8.GetBytes(s));

    private static ulong Fetch64(ReadOnlySpan<byte> s, int p) => BinaryPrimitives.ReadUInt64LittleEndian(s.Slice(p, 8));
    private static ulong Fetch32(ReadOnlySpan<byte> s, int p) => BinaryPrimitives.ReadUInt32LittleEndian(s.Slice(p, 4));
    private static ulong Rotate(ulong v, int shift) => shift == 0 ? v : (v >> shift) | (v << (64 - shift));
    private static ulong ShiftMix(ulong v) => v ^ (v >> 47);

    private static ulong HashLen16(ulong u, ulong v)
    {
        const ulong kMul = 0x9ddfea08eb382d69UL;
        ulong a = (u ^ v) * kMul;
        a ^= a >> 47;
        ulong b = (v ^ a) * kMul;
        b ^= b >> 47;
        b *= kMul;
        return b;
    }

    private static ulong HashLen0To16(ReadOnlySpan<byte> s)
    {
        int len = s.Length;
        if (len > 8)
        {
            ulong a = Fetch64(s, 0);
            ulong b = Fetch64(s, len - 8);
            return HashLen16(a, Rotate(b + (ulong)len, len)) ^ b;
        }
        if (len >= 4)
        {
            ulong a = Fetch32(s, 0);
            return HashLen16((ulong)len + (a << 3), Fetch32(s, len - 4));
        }
        if (len > 0)
        {
            byte a = s[0], b = s[len >> 1], c = s[len - 1];
            uint y = a + ((uint)b << 8);
            uint z = (uint)len + ((uint)c << 2);
            return ShiftMix(y * K2 ^ z * K3) * K2;
        }
        return K2;
    }

    private static ulong HashLen17To32(ReadOnlySpan<byte> s)
    {
        int len = s.Length;
        ulong a = Fetch64(s, 0) * K1;
        ulong b = Fetch64(s, 8);
        ulong c = Fetch64(s, len - 8) * K2;
        ulong d = Fetch64(s, len - 16) * K0;
        return HashLen16(Rotate(a - b, 43) + Rotate(c, 30) + d, a + Rotate(b ^ K3, 20) - c + (ulong)len);
    }

    private static (ulong First, ulong Second) Weak(ulong w, ulong x, ulong y, ulong z, ulong a, ulong b)
    {
        a += w;
        b = Rotate(b + a + z, 21);
        ulong c = a;
        a += x;
        a += y;
        b += Rotate(a, 44);
        return (a + z, b + c);
    }

    private static (ulong First, ulong Second) Weak(ReadOnlySpan<byte> s, int p, ulong a, ulong b) =>
        Weak(Fetch64(s, p), Fetch64(s, p + 8), Fetch64(s, p + 16), Fetch64(s, p + 24), a, b);

    private static ulong HashLen33To64(ReadOnlySpan<byte> s)
    {
        int len = s.Length;
        ulong z = Fetch64(s, 24);
        ulong a = Fetch64(s, 0) + ((ulong)len + Fetch64(s, len - 16)) * K0;
        ulong b = Rotate(a + z, 52);
        ulong c = Rotate(a, 37);
        a += Fetch64(s, 8);
        c += Rotate(a, 7);
        a += Fetch64(s, 16);
        ulong vf = a + z;
        ulong vs = b + Rotate(a, 31) + c;
        a = Fetch64(s, 16) + Fetch64(s, len - 32);
        z = Fetch64(s, len - 8);
        b = Rotate(a + z, 52);
        c = Rotate(a, 37);
        a += Fetch64(s, len - 24);
        c += Rotate(a, 7);
        a += Fetch64(s, len - 16);
        ulong wf = a + z;
        ulong ws = b + Rotate(a, 31) + c;
        ulong r = ShiftMix((vf + ws) * K2 + (wf + vs) * K0);
        return ShiftMix(r * K0 + vs) * K2;
    }

    public static ulong Hash64(ReadOnlySpan<byte> s)
    {
        int len = s.Length;
        if (len <= 16) return HashLen0To16(s);
        if (len <= 32) return HashLen17To32(s);
        if (len <= 64) return HashLen33To64(s);

        // Over 64 bytes: hash the end first, then loop over 64-byte chunks keeping v, w, x, y, z as state.
        ulong x = Fetch64(s, len - 40);
        ulong y = Fetch64(s, len - 16) + Fetch64(s, len - 56);
        ulong z = HashLen16(Fetch64(s, len - 48) + (ulong)len, Fetch64(s, len - 24));
        var v = Weak(s, len - 64, (ulong)len, z);
        var w = Weak(s, len - 32, y + K1, x);
        x = x * K1 + Fetch64(s, 0);

        int remaining = (len - 1) & ~63;
        int p = 0;
        do
        {
            x = Rotate(x + y + v.First + Fetch64(s, p + 8), 37) * K1;
            y = Rotate(y + v.Second + Fetch64(s, p + 48), 42) * K1;
            x ^= w.Second;
            y += v.First + Fetch64(s, p + 40);
            z = Rotate(z + w.First, 33) * K1;
            v = Weak(s, p, v.Second * K1, x + w.First);
            w = Weak(s, p + 32, z + w.Second, y + Fetch64(s, p + 16));
            (z, x) = (x, z);
            p += 64;
            remaining -= 64;
        } while (remaining != 0);

        return HashLen16(HashLen16(v.First, w.First) + ShiftMix(y) * K1 + z, HashLen16(v.Second, w.Second) + x);
    }
}
