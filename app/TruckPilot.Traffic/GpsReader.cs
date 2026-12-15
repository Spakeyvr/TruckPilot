using System.Buffers.Binary;

namespace TruckPilot.Traffic;

/// <summary>One ETS2 map node referenced by the in-game GPS navigator.</summary>
public readonly record struct GpsNode(ulong NodeUid, float X, float Y, float Z);

/// <summary>Live snapshot of the game's active GPS route (destination and remaining distance/time).</summary>
public readonly record struct GpsSnapshot(
    bool Ok,
    float NavDistance,
    float NavTime,
    GpsNode[] Destinations,
    string Status)
{
    public bool HasRoute => Ok && NavDistance > 1f && Destinations.Length > 0;
}

/// <summary>
/// Reads the game's active GPS destination node(s) from the memory of the running ETS2 process.
/// Strictly read-only (OpenProcess with VM_READ | QUERY_INFORMATION and ReadProcessMemory, nothing else).
///
/// Works for EVERY route shown on the Route Advisor — custom map waypoints, Freight Market / Cargo Market
/// pickup GPS before attaching a trailer, External Contracts, Quick Jobs, Special Transport, garages,
/// service stations, and fuel stops.
///
/// Path (found on ETS2 1.62.3.3, checked again on 1.62.4.2, Windows x64):
///   code signature of truck.navigation.distance callback -> static pointer to game manager + gps offset (+0x4128)
///   gps + 0x208: dynamic array {vtable, data, count, capacity} of 24-byte entries, entry + 0x08 = MapNode*
///   gps + 0x284: float navDistance, +0x288: float navTime
///   MapNode: int32 fixed-point (1/256 m) x/y/z at +0x00/+0x04/+0x08, uint64 uid at +0x30
///
/// Never throws from Read; fails soft with Ok = false so callers fall back cleanly to JobReader.
/// </summary>
public sealed class GpsReader : IDisposable
{
    private const string DefaultProcessName = "eurotrucks2";
    private const string VerifiedVersionPrefix = "1.62.";

    // Unique signature of the truck.navigation.distance telemetry callback:
    //   sub rsp, 28h / mov rax, [rip+disp32] / test rax, rax / jnz +8 / xorps xmm0, xmm0 / add rsp, 28h / ret /
    //   lea rcx, [rax+gpsOff] / test rcx, rcx / jz -20 / mov rax, [rcx] / lea rdx, [rsp+40h] / call [rax+A0h] /
    //   movss xmm0, [rsp+40h]
    private static readonly byte[] SigBytes =
    {
        0x48, 0x83, 0xEC, 0x28,
        0x48, 0x8B, 0x05, 0, 0, 0, 0,
        0x48, 0x85, 0xC0, 0x75, 0x08,
        0x0F, 0x57, 0xC0, 0x48, 0x83, 0xC4, 0x28, 0xC3,
        0x48, 0x8D, 0x88, 0, 0, 0, 0,
        0x48, 0x85, 0xC9, 0x74, 0xEC,
        0x48, 0x8B, 0x01,
        0x48, 0x8D, 0x54, 0x24, 0x40,
        0xFF, 0x90, 0xA0, 0x00, 0x00, 0x00,
        0xF3, 0x0F, 0x10, 0x44, 0x24, 0x40,
    };

    private static readonly bool[] SigWild =
    {
        false, false, false, false,
        false, false, false, true, true, true, true,
        false, false, false, false, false,
        false, false, false, false, false, false, false, false,
        false, false, false, true, true, true, true,
        false, false, false, false, false,
        false, false, false,
        false, false, false, false, false,
        false, false, false, false, false, false,
        false, false, false, false, false, false,
    };

    private const int SigSlotDispOffset = 7;
    private const int SigSlotInsnEnd = 11;
    private const int SigGpsOffOffset = 27;

    private const int GpsDestArray = 0x208;        // {vtable, data, count, capacity}, 0x18-byte entries
    private const int GpsNavDistance = 0x284;      // float distance (m), +0x288 float time (s)
    private const int EntrySize = 0x18;
    private const int EntryNodePtr = 0x08;
    private const int MaxDestinations = 32;
    private const int MapNodeReadSize = 0x38;      // int32 x,y,z at +0x00..+0x0B; uint64 uid at +0x30

    private readonly string _processName;
    private ProcessMemory? _pm;
    private ulong _staticSlot;
    private uint _gpsOffset;
    private long _nextAttachTick;

    public bool AllowUnverifiedVersion { get; set; }
    public string Status { get; private set; } = "not attached";

    public GpsReader() : this(DefaultProcessName) { }
    public GpsReader(string processName) => _processName = processName;

    public GpsSnapshot Read()
    {
        try
        {
            if (!EnsureAttached()) return new GpsSnapshot(false, 0, 0, [], Status);
            return ReadCore();
        }
        catch (Exception e)
        {
            Status = "gps read failed: " + e.Message;
            return new GpsSnapshot(false, 0, 0, [], Status);
        }
    }

    private bool EnsureAttached()
    {
        if (_pm != null) return true;
        long now = Environment.TickCount64;
        if (now < _nextAttachTick) return false;
        _nextAttachTick = now + 1500;

        ProcessMemory? pm = ProcessMemory.Open(_processName, out string err);
        if (pm == null) { Status = err; return false; }

        bool verified = pm.FileVersion.StartsWith(VerifiedVersionPrefix, StringComparison.Ordinal);
        if (!verified && !AllowUnverifiedVersion)
        {
            Status = $"game version '{pm.FileVersion}' not verified for GPS reader ({VerifiedVersionPrefix}x)";
            pm.Dispose();
            _nextAttachTick = now + 10_000;
            return false;
        }

        if (!FindSignature(pm, out ulong slot, out uint gpsOff, out string sigErr))
        {
            Status = sigErr;
            pm.Dispose();
            _nextAttachTick = now + 10_000;
            return false;
        }

        _pm = pm;
        _staticSlot = slot;
        _gpsOffset = gpsOff;
        return true;
    }

    private void Detach(string status)
    {
        _pm?.Dispose();
        _pm = null;
        _staticSlot = 0;
        _gpsOffset = 0;
        Status = status;
    }

    private static bool FindSignature(ProcessMemory pm, out ulong staticSlot, out uint gpsOffset, out string error)
    {
        staticSlot = 0; gpsOffset = 0; error = "";
        const int chunk = 1 << 20;
        int n = SigBytes.Length;
        byte[] buf = new byte[chunk + n];
        int matches = 0;
        for (int off = 0; off < pm.ModuleSize; off += chunk)
        {
            int len = Math.Min(buf.Length, pm.ModuleSize - off);
            Span<byte> span = buf.AsSpan(0, len);
            if (!pm.Read(pm.ModuleBase + (ulong)off, span))
            {
                span.Clear();
                for (int p = 0; p < len; p += 4096)
                    pm.Read(pm.ModuleBase + (ulong)(off + p), span.Slice(p, Math.Min(4096, len - p)));
            }
            int last = Math.Min(len - n, chunk - 1);
            for (int i = 0; i <= last; i++)
            {
                if (span[i] != 0x48 || span[i + 1] != 0x83 || span[i + 2] != 0xEC || span[i + 3] != 0x28) continue;
                int k = 4;
                for (; k < n; k++)
                    if (!SigWild[k] && span[i + k] != SigBytes[k]) break;
                if (k < n) continue;
                int disp = BinaryPrimitives.ReadInt32LittleEndian(span.Slice(i + SigSlotDispOffset, 4));
                long rva = (long)off + i + SigSlotInsnEnd + disp;
                uint gOff = BinaryPrimitives.ReadUInt32LittleEndian(span.Slice(i + SigGpsOffOffset, 4));
                if (rva <= 0 || rva + 8 > pm.ModuleSize || gOff == 0 || gOff > 0x100000) continue;
                matches++;
                staticSlot = pm.ModuleBase + (ulong)rva;
                gpsOffset = gOff;
            }
        }
        if (matches == 1) return true;
        error = matches == 0
            ? $"GPS signature not found ({pm.FileVersion})"
            : $"GPS signature matched {matches} places ({pm.FileVersion})";
        return false;
    }

    private GpsSnapshot ReadCore()
    {
        ProcessMemory pm = _pm!;
        if (!pm.Read(_staticSlot, out ulong manager))
        {
            Detach(pm.IsAlive ? "cannot read GPS manager" : "game has exited");
            return new GpsSnapshot(false, 0, 0, [], Status);
        }
        if (manager == 0)
        {
            Status = "no map loaded";
            return new GpsSnapshot(true, 0, 0, [], Status);
        }
        if (!ProcessMemory.LooksLikePointer(manager))
        {
            Status = "layout check failed: invalid manager pointer";
            return new GpsSnapshot(false, 0, 0, [], Status);
        }

        ulong gps = manager + _gpsOffset;
        if (!pm.Read(gps, out ulong gpsVtable) || !InModule(pm, gpsVtable))
        {
            if (!pm.IsAlive) { Detach("game has exited"); return new GpsSnapshot(false, 0, 0, [], Status); }
            Status = "layout check failed: GPS vtable";
            return new GpsSnapshot(false, 0, 0, [], Status);
        }

        Span<byte> navPair = stackalloc byte[8];
        if (!pm.Read(gps + GpsNavDistance, navPair))
        {
            Status = "cannot read GPS distance";
            return new GpsSnapshot(false, 0, 0, [], Status);
        }
        float navDist = BinaryPrimitives.ReadSingleLittleEndian(navPair);
        float navTime = BinaryPrimitives.ReadSingleLittleEndian(navPair[4..]);
        if (!float.IsFinite(navDist) || !float.IsFinite(navTime) || navDist < -10f || navDist > 1e8f)
        {
            Status = "layout check failed: invalid GPS distance";
            return new GpsSnapshot(false, 0, 0, [], Status);
        }

        Span<byte> head = stackalloc byte[0x20];
        if (!pm.Read(gps + GpsDestArray, head))
        {
            Status = "cannot read GPS destination array";
            return new GpsSnapshot(false, 0, 0, [], Status);
        }
        ulong arrVt = BinaryPrimitives.ReadUInt64LittleEndian(head);
        ulong data = BinaryPrimitives.ReadUInt64LittleEndian(head[8..]);
        ulong count = BinaryPrimitives.ReadUInt64LittleEndian(head[16..]);
        ulong cap = BinaryPrimitives.ReadUInt64LittleEndian(head[24..]);
        if (!InModule(pm, arrVt) || count > cap || cap > MaxDestinations || (count > 0 && !ProcessMemory.LooksLikePointer(data)))
        {
            Status = "layout check failed: GPS destination array header";
            return new GpsSnapshot(false, 0, 0, [], Status);
        }

        if (count == 0 || navDist <= 1f)
        {
            Status = "ok (no active route)";
            return new GpsSnapshot(true, MathF.Max(0f, navDist), MathF.Max(0f, navTime), [], Status);
        }

        byte[] entries = new byte[(int)count * EntrySize];
        if (!pm.Read(data, entries))
        {
            Status = "cannot read GPS destination entries";
            return new GpsSnapshot(false, 0, 0, [], Status);
        }

        Span<byte> nodeBuf = stackalloc byte[MapNodeReadSize];
        var list = new List<GpsNode>((int)count);
        for (int i = 0; i < (int)count; i++)
        {
            ulong nodePtr = BinaryPrimitives.ReadUInt64LittleEndian(entries.AsSpan(i * EntrySize + EntryNodePtr));
            if (!ProcessMemory.LooksLikePointer(nodePtr)) continue;
            if (!pm.Read(nodePtr, nodeBuf)) continue;
            float x = BinaryPrimitives.ReadInt32LittleEndian(nodeBuf) / 256f;
            float y = BinaryPrimitives.ReadInt32LittleEndian(nodeBuf[4..]) / 256f;
            float z = BinaryPrimitives.ReadInt32LittleEndian(nodeBuf[8..]) / 256f;
            ulong uid = BinaryPrimitives.ReadUInt64LittleEndian(nodeBuf[0x30..]);
            if (uid == 0 || MathF.Abs(x) > 500_000f || MathF.Abs(y) > 20_000f || MathF.Abs(z) > 500_000f) continue;
            list.Add(new GpsNode(uid, x, y, z));
        }

        Status = list.Count > 0 ? $"ok ({list.Count} destination(s), {navDist / 1000f:0.0} km)" : "ok (no valid node)";
        return new GpsSnapshot(true, navDist, navTime, list.ToArray(), Status);
    }

    private static bool InModule(ProcessMemory pm, ulong p) => p >= pm.ModuleBase && p < pm.ModuleBase + (ulong)pm.ModuleSize;

    public void Dispose()
    {
        _pm?.Dispose();
        _pm = null;
    }
}
