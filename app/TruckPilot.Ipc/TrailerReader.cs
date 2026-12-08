using System.Buffers.Binary;
using System.IO.MemoryMappedFiles;
using System.Numerics;
using System.Text;

namespace TruckPilot.Ipc;

/// <summary>One trailer of the chain as the plugin reports it (tp_trailer_t). Positions in the trailer's own space as
/// the SDK gives them: x right, y up, z backward, meters from the trailer's reference point.</summary>
public sealed record TrailerInfo(bool Connected, bool HasConfig, double X, double Y, double Z, float Heading, float Pitch, float Roll,
    Vector3 Hook, Vector3[] Wheels, string BodyType, string Id);

/// <summary>Everything in the plugin's trailer block (tp_trailers_t).</summary>
public sealed record TrailerSet(uint ConfigSerial, Vector3 TruckHook, string ChainType, TrailerInfo[] Trailers);

/// <summary>
/// Read-only view of the plugin's trailer block (plugin/src/truckpilot_shared.h, tp_trailers_t, 1436 bytes). A plugin
/// from before this block existed never writes it; then <see cref="TryRead"/> returns false.
/// </summary>
public sealed class TrailerReader : IDisposable
{
    public const string Mapping = @"Local\TruckPilot.Trailers.v1";
    public const uint MagicValue = 0x52545054;   // 'TPTR'
    public const uint Layout = 1;
    public const int Size = 1436, TrailerSize = 344, MaxTrailers = 4, MaxWheels = 16;
    private const int TrailersAt = 60;

    private readonly MemoryMappedFile _file;
    private readonly MemoryMappedViewAccessor _view;
    private readonly byte[] _buffer = new byte[Size];

    public TrailerReader()
    {
        _file = MemoryMappedFile.CreateOrOpen(Mapping, Size);
        try { _view = _file.CreateViewAccessor(0, Size, MemoryMappedFileAccess.Read); }
        catch { _file.Dispose(); throw; }
    }

    public bool PluginHasTrailers => _view.ReadUInt32(0) == MagicValue;

    public bool TryRead([System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out TrailerSet? set)
    {
        set = null;
        bool copied = false;
        for (int attempt = 0; attempt < 16 && !copied; attempt++)
        {
            uint s1 = _view.ReadUInt32(8);
            if ((s1 & 1) != 0) { Thread.SpinWait(20); continue; }
            Thread.MemoryBarrier();
            _view.ReadArray(0, _buffer, 0, Size);
            Thread.MemoryBarrier();
            copied = _view.ReadUInt32(8) == s1;
            if (!copied) Thread.SpinWait(20);
        }
        if (!copied) return false;
        set = Parse(_buffer);
        return set != null;
    }

    /// <summary>Reads a copy of the block; null when it is not (yet) a trailer block of this layout.</summary>
    public static TrailerSet? Parse(ReadOnlySpan<byte> b)
    {
        if (b.Length < Size || U32(b, 0) != MagicValue || U32(b, 4) != Layout) return null;
        var trailers = new TrailerInfo[MaxTrailers];
        for (int i = 0; i < MaxTrailers; i++)
        {
            var t = b.Slice(TrailersAt + i * TrailerSize, TrailerSize);
            uint wheelCount = Math.Min(U32(t, 52), MaxWheels);
            var wheels = new Vector3[wheelCount];
            for (int w = 0; w < wheelCount; w++) wheels[w] = V3(t, 56 + w * 12);
            trailers[i] = new TrailerInfo(t[0] != 0, t[1] != 0,
                BinaryPrimitives.ReadDoubleLittleEndian(t[4..]), BinaryPrimitives.ReadDoubleLittleEndian(t[12..]), BinaryPrimitives.ReadDoubleLittleEndian(t[20..]),
                F(t, 28), F(t, 32), F(t, 36), V3(t, 40), wheels, Text(t.Slice(248, 32)), Text(t.Slice(280, 64)));
        }
        return new TrailerSet(U32(b, 12), V3(b, 16), Text(b.Slice(28, 32)), trailers);
    }

    private static uint U32(ReadOnlySpan<byte> b, int at) => BinaryPrimitives.ReadUInt32LittleEndian(b[at..]);
    private static float F(ReadOnlySpan<byte> b, int at) => BinaryPrimitives.ReadSingleLittleEndian(b[at..]);
    private static Vector3 V3(ReadOnlySpan<byte> b, int at) => new(F(b, at), F(b, at + 4), F(b, at + 8));
    private static string Text(ReadOnlySpan<byte> b)
    {
        int n = b.IndexOf((byte)0);
        return Encoding.UTF8.GetString(n < 0 ? b : b[..n]);
    }

    public void Dispose()
    {
        _view.Dispose();
        _file.Dispose();
    }
}
