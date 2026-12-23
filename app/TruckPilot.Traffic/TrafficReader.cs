using System.Buffers.Binary;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;

namespace TruckPilot.Traffic;

public enum TrafficKind : byte
{
    Unknown = 0,
    Car,
    Van,
    Truck,
    Bus,
    Trailer,
}

/// <summary>One AI traffic vehicle or one of its trailers. World frame is the telemetry frame: x east, y up, z south, meters.</summary>
public struct TrafficVehicle
{
    /// <summary>
    /// Number given by the reader, unique per spawned vehicle for the reader's lifetime. The game keeps its vehicle
    /// objects in a pool and reuses them (same address, new vehicle somewhere else), so the address alone is not an identity.
    /// </summary>
    public uint Id;
    /// <summary>For a trailer: Id of the towing vehicle. 0 for a vehicle.</summary>
    public uint ParentId;
    /// <summary>Address of the game object (reused by the game after despawn).</summary>
    public ulong Address;
    public TrafficKind Kind;
    public bool IsTrailer;
    /// <summary>Number of trailers behind a vehicle; for a trailer its position in the chain (1 = first).</summary>
    public byte TrailerCount;

    /// <summary>Centre of the bounding box (Y is therefore about half the height above the road).</summary>
    public double X, Y, Z;
    /// <summary>
    /// The object's own origin as the game stores it: on the road surface (OriginY matches the lane height of our
    /// map within centimeters), on the vehicle's center line, about one meter behind the front bumper.
    /// </summary>
    public double OriginX, OriginY, OriginZ;

    /// <summary>Rotation quaternion, local to world. Local axes: x right, y up, -z forward.</summary>
    public float Qw, Qx, Qy, Qz;
    /// <summary>Unit forward vector in the map plane (x east, z south).</summary>
    public float ForwardX, ForwardZ;
    /// <summary>Same convention as the telemetry heading: unit range (1.0 = 360 deg), counterclockwise from north; forward = (-sin, -cos).</summary>
    public float Heading;

    /// <summary>m/s, from the game's own value. For a trailer: the speed of its towing vehicle.</summary>
    public float Speed;
    /// <summary>m/s^2, towing vehicle's value for trailers.</summary>
    public float Acceleration;

    /// <summary>Bounding box size in meters (x, y, z of the model's box).</summary>
    public float Width, Height, Length;

    /// <summary>The game's unit name of the vehicle definition, for example "traffic.voltse". Empty for trailers.</summary>
    public string Name;
}

/// <summary>
/// Reads the AI traffic vehicles from the memory of the running game. Strictly read-only
/// (OpenProcess with VM_READ | QUERY_INFORMATION and ReadProcessMemory, nothing else).
///
/// Path (found on ETS2 1.62.3.3, checked again on 1.62.4.2, Windows x64):
///   code signature in eurotrucks2.exe -> static pointer to the traffic manager
///   manager + 0xF0: dynamic array {vtable, data, count, capacity} of 16-byte entries, entry + 0 = vehicle pointer
///   vehicle: placement at +0x28 (float x, y, z; int16 sector x, z; quaternion w, x, y, z), local box at +0x48,
///            physics pointer at +0x238 (float speed at +0x70, acceleration at +0x74), first trailer at +0x418,
///            uint32 at +0x510 that changes whenever the pooled object is reused, unit name text at +0x520 / length at +0x528
///   trailer: same placement and box; next trailer at +0x2F8
/// World x = sector x * 512 + local x, world z = sector z * 512 + local z.
///
/// Never throws from Read; on any problem the list is empty and <see cref="Status"/> says why.
/// One Read costs about 0.05 - 0.2 ms for 30 entries. Not thread-safe: use one reader from one thread.
/// </summary>
public sealed class TrafficReader : IDisposable
{
    // ---- layout (ETS2 1.62) ----
    private const string DefaultProcessName = "eurotrucks2";
    private const string VerifiedVersionPrefix = "1.62.";

    // 48 8b d9 48 8b 0d ?? ?? ?? ?? 48 85 c9 74 ?? 48 8b 83 ?? ?? ?? ?? 48 85 c0
    //   mov rbx, rcx / mov rcx, [rip+disp32] / test rcx, rcx / jz / mov rax, [rbx+imm32] / test rax, rax
    private static readonly byte[] SigBytes =
    {
        0x48, 0x8B, 0xD9, 0x48, 0x8B, 0x0D, 0, 0, 0, 0, 0x48, 0x85, 0xC9, 0x74, 0, 0x48, 0x8B, 0x83, 0, 0, 0, 0, 0x48, 0x85, 0xC0,
    };
    private static readonly bool[] SigWild =
    {
        false, false, false, false, false, false, true, true, true, true, false, false, false, false, true, false, false, false, true, true, true, true, false, false, false,
    };
    private const int SigDispOffset = 6;   // rel32 position inside the match
    private const int SigInsnEnd = 10;     // rip after the mov

    private const int ManagerVehicleArray = 0xF0;  // {vtable, data, count, capacity}
    private const int ArrayEntrySize = 0x10;
    private const int MaxVehicles = 1024;

    private const int ActorPlacement = 0x28;       // float3 pos, int16 cx, int16 cz, float4 quat (w, x, y, z)
    private const int ActorBox = 0x48;             // float3 min, float3 max (local)
    private const int VehiclePhysics = 0x238;
    private const int VehicleDefinition = 0x410;
    private const int VehicleFirstTrailer = 0x418;
    private const int VehicleNameText = 0x520;     // char* of the unit name
    private const int VehicleNameLength = 0x528;   // uint32
    private const int VehicleSpawnKey = 0x510;     // uint32, new value every time the object is reused for another vehicle
    private const int VehicleReadSize = 0x530;
    private const int TrailerNext = 0x2F8;
    private const int TrailerReadSize = 0x300;
    private const int PhysicsSpeed = 0x70;         // float speed, float acceleration
    private const int MaxTrailers = 4;
    private const double SectorSize = 512.0;

    // ---- state ----
    private readonly string _processName;
    private ProcessMemory? _pm;
    private ulong _staticSlot;                     // address of the static pointer inside the module
    private bool _versionVerified;
    private long _nextAttachTick;
    private readonly byte[] _vehBuf = new byte[VehicleReadSize];
    private readonly byte[] _trlBuf = new byte[TrailerReadSize];
    private byte[] _arrayBuf = new byte[64 * ArrayEntrySize];
    private readonly Dictionary<ulong, Known> _known = new();   // by object address, vehicles and trailers
    private long _readCount;
    private uint _nextId = 1;

    /// <summary>What the reader remembers about the vehicle currently living at an address.</summary>
    private struct Known
    {
        public uint Id;
        public uint SpawnKey;       // vehicles: game value; trailers: Id of the towing vehicle
        public ulong Physics, Definition;
        public string Name;
        public double X, Z;
        public long Tick;
    }

    /// <summary>Human-readable state of the last attach / read.</summary>
    public string Status { get; private set; } = "not attached";

    /// <summary>True when the last Read produced a trustworthy list (possibly empty).</summary>
    public bool Ok { get; private set; }

    /// <summary>Game version string of the attached process, empty if not attached.</summary>
    public string GameVersion => _pm?.FileVersion ?? "";

    /// <summary>
    /// The layout was checked on 1.62 only. With false (default) other versions give an empty list and a status;
    /// with true the reader still runs its structure checks and reads if they pass.
    /// </summary>
    public bool AllowUnverifiedVersion { get; set; }

    /// <summary>Address of the static pointer as module offset (for the notes), 0 if not found.</summary>
    public ulong StaticSlotRva => _pm != null && _staticSlot != 0 ? _staticSlot - _pm.ModuleBase : 0;

    public TrafficReader() : this(DefaultProcessName) { }

    /// <summary>Process name without ".exe". Only useful for tests; the layout is the one of eurotrucks2.</summary>
    public TrafficReader(string processName) => _processName = processName;

    /// <summary>Reads all vehicles and trailers. Allocates a new list; see the other overload for the loop version.</summary>
    public List<TrafficVehicle> Read()
    {
        var list = new List<TrafficVehicle>(64);
        Read(list);
        return list;
    }

    /// <summary>Clears <paramref name="into"/> and fills it. Returns the number of entries. Never throws.</summary>
    public int Read(List<TrafficVehicle> into)
    {
        into.Clear();
        Ok = false;
        try
        {
            if (!EnsureAttached()) return 0;
            ReadCore(into);
        }
        catch (Exception e)
        {
            into.Clear();
            Status = "read failed: " + e.Message;
        }
        return into.Count;
    }

    private bool EnsureAttached()
    {
        if (_pm != null) return true;
        long now = Environment.TickCount64;
        if (now < _nextAttachTick) return false;
        _nextAttachTick = now + 1000;

        ProcessMemory? pm = ProcessMemory.Open(_processName, out string err);
        if (pm == null) { Status = err; return false; }

        _versionVerified = pm.FileVersion.StartsWith(VerifiedVersionPrefix, StringComparison.Ordinal);
        if (!_versionVerified && !AllowUnverifiedVersion)
        {
            Status = $"game version '{pm.FileVersion}' is not the checked one ({VerifiedVersionPrefix}x); traffic reading is off";
            pm.Dispose();
            _nextAttachTick = now + 5000;
            return false;
        }

        ulong slot = FindStaticSlot(pm, out string sigError);
        if (slot == 0)
        {
            Status = sigError;
            pm.Dispose();
            _nextAttachTick = now + 5000;
            return false;
        }
        _pm = pm;
        _staticSlot = slot;
        _known.Clear();
        _describedCounts = (-1, -1, -1);
        return true;
    }

    private void Detach(string status)
    {
        _pm?.Dispose();
        _pm = null;
        _staticSlot = 0;
        Status = status;
    }

    /// <summary>Scans the module image for the code that loads the traffic manager pointer. Exactly one match is required.</summary>
    private static ulong FindStaticSlot(ProcessMemory pm, out string error)
    {
        error = "";
        const int chunk = 1 << 20;
        int n = SigBytes.Length;
        byte[] buf = new byte[chunk + n];
        ulong found = 0;
        int matches = 0;
        for (int off = 0; off < pm.ModuleSize; off += chunk)
        {
            int len = Math.Min(buf.Length, pm.ModuleSize - off);
            Span<byte> span = buf.AsSpan(0, len);
            if (!pm.Read(pm.ModuleBase + (ulong)off, span))
            {
                // some pages of the image are not readable; go page by page
                span.Clear();
                for (int p = 0; p < len; p += 4096)
                    pm.Read(pm.ModuleBase + (ulong)(off + p), span.Slice(p, Math.Min(4096, len - p)));
            }
            int last = Math.Min(len - n, chunk - 1);
            for (int i = 0; i <= last; i++)
            {
                if (span[i] != 0x48 || span[i + 1] != 0x8B || span[i + 2] != 0xD9) continue;
                int k = 3;
                for (; k < n; k++)
                    if (!SigWild[k] && span[i + k] != SigBytes[k]) break;
                if (k < n) continue;
                int disp = BinaryPrimitives.ReadInt32LittleEndian(span.Slice(i + SigDispOffset, 4));
                long rva = (long)off + i + SigInsnEnd + disp;
                if (rva <= 0 || rva + 8 > pm.ModuleSize) continue;
                matches++;
                found = pm.ModuleBase + (ulong)rva;
            }
        }
        if (matches == 1) return found;
        error = matches == 0
            ? $"traffic signature not found in the game ({pm.FileVersion}); the layout has changed"
            : $"traffic signature matches {matches} places in the game ({pm.FileVersion}); not safe to use";
        return 0;
    }

    private void ReadCore(List<TrafficVehicle> into)
    {
        ProcessMemory pm = _pm!;
        if (!pm.Read(_staticSlot, out ulong manager))
        {
            Detach(pm.IsAlive ? "cannot read the game's memory" : "game has exited");
            return;
        }
        if (manager == 0) { Status = "no traffic manager (no map loaded)"; return; }
        if (!ProcessMemory.LooksLikePointer(manager)) { Status = "layout check failed: traffic manager pointer is not a pointer"; return; }

        Span<byte> head = stackalloc byte[0x20];
        if (!pm.Read(manager + ManagerVehicleArray, head))
        {
            if (!pm.IsAlive) { Detach("game has exited"); return; }
            Status = "layout check failed: traffic manager not readable";
            return;
        }
        ulong arrayVtable = BinaryPrimitives.ReadUInt64LittleEndian(head);
        ulong data = BinaryPrimitives.ReadUInt64LittleEndian(head[8..]);
        ulong count = BinaryPrimitives.ReadUInt64LittleEndian(head[16..]);
        ulong capacity = BinaryPrimitives.ReadUInt64LittleEndian(head[24..]);
        if (!InModule(pm, arrayVtable) || count > capacity || capacity > MaxVehicles || (count > 0 && !ProcessMemory.LooksLikePointer(data)))
        {
            Status = "layout check failed: vehicle array header does not look right";
            return;
        }
        if (count == 0) { Ok = true; Status = Describe(0, 0, 0); return; }

        int bytes = (int)count * ArrayEntrySize;
        if (_arrayBuf.Length < bytes) _arrayBuf = new byte[Math.Max(bytes, _arrayBuf.Length * 2)];
        if (!pm.Read(data, _arrayBuf.AsSpan(0, bytes)))
        {
            if (!pm.IsAlive) { Detach("game has exited"); return; }
            Status = "vehicle array not readable (changing?)";
            return;
        }

        long tick = Environment.TickCount64;
        _readCount++;
        int vehicles = 0, trailers = 0, rejected = 0;
        for (int i = 0; i < (int)count; i++)
        {
            ulong addr = BinaryPrimitives.ReadUInt64LittleEndian(_arrayBuf.AsSpan(i * ArrayEntrySize));
            if (!ProcessMemory.LooksLikePointer(addr)) { rejected++; continue; }
            if (!ReadVehicle(pm, addr, tick, into, ref trailers)) { rejected++; continue; }
            vehicles++;
        }

        // A list where most entries fail the checks means the layout is not what we think it is.
        if (vehicles == 0 || (rejected > 2 && rejected > vehicles))
        {
            into.Clear();
            Status = $"layout check failed: {rejected} of {count} vehicles do not look like vehicles";
            return;
        }

        if ((_readCount & 0xFF) == 0) Prune(tick);
        Ok = true;
        Status = Describe(vehicles, trailers, rejected);
    }

    private (int, int, int) _describedCounts = (-1, -1, -1);
    private string _described = "";

    private string Describe(int vehicles, int trailers, int rejected)
    {
        // Called on every read; only build a new string when the numbers change.
        if (_describedCounts == (vehicles, trailers, rejected)) return _described;
        _describedCounts = (vehicles, trailers, rejected);
        return _described = BuildDescription(vehicles, trailers, rejected);
    }

    private string BuildDescription(int vehicles, int trailers, int rejected)
    {
        string s = $"ok: {vehicles} vehicles, {trailers} trailers";
        if (rejected > 0) s += $", {rejected} skipped";
        if (!_versionVerified) s += $" (version '{_pm?.FileVersion}' not verified)";
        return s;
    }

    private bool ReadVehicle(ProcessMemory pm, ulong addr, long tick, List<TrafficVehicle> into, ref int trailers)
    {
        Span<byte> b = _vehBuf;
        TrafficVehicle v = default;
        bool known = _known.TryGetValue(addr, out Known k);
        uint spawnKey = 0;
        ulong physics = 0, definition = 0;
        bool sameVehicle = false;
        for (int attempt = 0; ; attempt++)
        {
            if (!pm.Read(addr, b)) return false;
            if (!InModule(pm, BinaryPrimitives.ReadUInt64LittleEndian(b))) return false;
            if (!ParseActor(b, ref v)) return false;
            spawnKey = BinaryPrimitives.ReadUInt32LittleEndian(b[VehicleSpawnKey..]);
            physics = BinaryPrimitives.ReadUInt64LittleEndian(b[VehiclePhysics..]);
            definition = BinaryPrimitives.ReadUInt64LittleEndian(b[VehicleDefinition..]);
            sameVehicle = known && k.SpawnKey == spawnKey && k.Physics == physics && k.Definition == definition;
            if (!sameVehicle) break;
            bool jump = tick - k.Tick < 1000 && (Math.Abs(v.OriginX - k.X) > 100 || Math.Abs(v.OriginZ - k.Z) > 100);
            if (!jump) break;
            // Same vehicle but far from where it was a moment ago. A read can land in the middle of the game moving
            // it across a sector border (local position and sector index are written one after the other): spin briefly and read again.
            // If it is still far away, treat it as a new vehicle.
            if (attempt >= 2) { sameVehicle = false; break; }
            Thread.SpinWait(50);
        }

        if (!sameVehicle)
        {
            k = new Known { Id = _nextId++, SpawnKey = spawnKey, Physics = physics, Definition = definition, Name = ReadName(pm, b) };
        }
        k.X = v.OriginX; k.Z = v.OriginZ; k.Tick = tick;
        _known[addr] = k;

        v.Id = k.Id;
        v.Address = addr;
        v.Name = k.Name;
        if (ProcessMemory.LooksLikePointer(physics) && pm.Read(physics + PhysicsSpeed, out SpeedPair sp)
            && float.IsFinite(sp.Speed) && Math.Abs(sp.Speed) < 120 && float.IsFinite(sp.Acceleration) && Math.Abs(sp.Acceleration) < 100)
        {
            v.Speed = sp.Speed;
            v.Acceleration = sp.Acceleration;
        }
        else
        {
            v.Speed = float.NaN;
        }

        // Trailers (with cycle detection, tractor-proximity check, and sector-border tear retry).
        int slot = into.Count;
        into.Add(v);
        ulong trailer = BinaryPrimitives.ReadUInt64LittleEndian(b[VehicleFirstTrailer..]);
        Span<ulong> seenTrailers = stackalloc ulong[MaxTrailers];
        int n = 0;
        double prevX = v.OriginX, prevZ = v.OriginZ;
        while (n < MaxTrailers && ProcessMemory.LooksLikePointer(trailer))
        {
            bool cycle = false;
            for (int si = 0; si < n; si++) if (seenTrailers[si] == trailer) { cycle = true; break; }
            if (cycle) break;
            seenTrailers[n] = trailer;

            Span<byte> tb = _trlBuf;
            TrafficVehicle t = default;
            bool trKnown = _known.TryGetValue(trailer, out Known tk) && tk.SpawnKey == v.Id;
            bool trOk = false;
            for (int attempt = 0; ; attempt++)
            {
                if (!pm.Read(trailer, tb) || !InModule(pm, BinaryPrimitives.ReadUInt64LittleEndian(tb))) break;
                t = default;
                if (!ParseActor(tb, ref t)) break;
                double dxPrev = t.OriginX - prevX, dzPrev = t.OriginZ - prevZ;
                bool detached = dxPrev * dxPrev + dzPrev * dzPrev > 60.0 * 60.0;
                bool jumped = trKnown && tick - tk.Tick < 1000 && (Math.Abs(t.OriginX - tk.X) > 100 || Math.Abs(t.OriginZ - tk.Z) > 100);
                if (!detached && !jumped) { trOk = true; break; }
                if (attempt >= 2)
                {
                    // Reject detached sector-torn trailer reads rather than teleporting a trailer 512 m into the ego lane.
                    trOk = !detached;
                    if (jumped) trKnown = false;
                    break;
                }
                Thread.SpinWait(50);
            }
            if (!trOk) break;

            n++;
            if (!trKnown) tk = new Known { Id = _nextId++, SpawnKey = v.Id, Name = "" };
            tk.X = t.OriginX; tk.Z = t.OriginZ; tk.Tick = tick;
            _known[trailer] = tk;
            prevX = t.OriginX; prevZ = t.OriginZ;
            t.Id = tk.Id;
            t.Address = trailer;
            t.ParentId = v.Id;
            t.IsTrailer = true;
            t.Kind = TrafficKind.Trailer;
            t.TrailerCount = (byte)n;
            t.Speed = v.Speed;
            t.Acceleration = v.Acceleration;
            t.Name = "";
            into.Add(t);
            trailers++;
            trailer = BinaryPrimitives.ReadUInt64LittleEndian(tb[TrailerNext..]);
        }

        v.TrailerCount = (byte)n;
        v.Kind = Classify(v.Name, v.Width, v.Height, v.Length, n);
        into[slot] = v;
        return true;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct SpeedPair { public float Speed, Acceleration; }

    /// <summary>Placement and box, shared by vehicles and trailers. False if the bytes do not look like one.</summary>
    private static bool ParseActor(ReadOnlySpan<byte> b, ref TrafficVehicle v)
    {
        float lx = ReadF(b, ActorPlacement), ly = ReadF(b, ActorPlacement + 4), lz = ReadF(b, ActorPlacement + 8);
        short cx = BinaryPrimitives.ReadInt16LittleEndian(b[(ActorPlacement + 12)..]);
        short cz = BinaryPrimitives.ReadInt16LittleEndian(b[(ActorPlacement + 14)..]);
        float qw = ReadF(b, ActorPlacement + 16), qx = ReadF(b, ActorPlacement + 20), qy = ReadF(b, ActorPlacement + 24), qz = ReadF(b, ActorPlacement + 28);
        if (!(lx > -1024 && lx < 1536 && lz > -1024 && lz < 1536 && ly > -2000 && ly < 9000)) return false;
        float norm = qw * qw + qx * qx + qy * qy + qz * qz;
        if (!(norm > 0.96f && norm < 1.04f)) return false;

        float minX = ReadF(b, ActorBox), minY = ReadF(b, ActorBox + 4), minZ = ReadF(b, ActorBox + 8);
        float maxX = ReadF(b, ActorBox + 12), maxY = ReadF(b, ActorBox + 16), maxZ = ReadF(b, ActorBox + 20);
        if (!(MathF.Abs(minX) < 50 && MathF.Abs(maxX) < 50 && MathF.Abs(minY) < 50 && MathF.Abs(maxY) < 50 && MathF.Abs(minZ) < 50 && MathF.Abs(maxZ) < 50))
            return false;
        float w = maxX - minX, h = maxY - minY, l = maxZ - minZ;
        if (!(w > 0.2f && w < 8 && h > 0.2f && h < 10 && l > 0.5f && l < 40)) return false;

        v.OriginX = cx * SectorSize + lx;
        v.OriginY = ly;
        v.OriginZ = cz * SectorSize + lz;
        v.Qw = qw; v.Qx = qx; v.Qy = qy; v.Qz = qz;
        v.Width = w; v.Height = h; v.Length = l;

        // Box centre, rotated into the world.
        float mx = (minX + maxX) * 0.5f, my = (minY + maxY) * 0.5f, mz = (minZ + maxZ) * 0.5f;
        Rotate(qw, qx, qy, qz, mx, my, mz, out float rx, out float ry, out float rz);
        v.X = v.OriginX + rx;
        v.Y = v.OriginY + ry;
        v.Z = v.OriginZ + rz;

        // Forward is local -z.
        Rotate(qw, qx, qy, qz, 0, 0, -1, out float fx, out _, out float fz);
        float fl = MathF.Sqrt(fx * fx + fz * fz);
        if (fl < 1e-3f) { fx = 0; fz = -1; fl = 1; }
        v.ForwardX = fx / fl;
        v.ForwardZ = fz / fl;
        float heading = MathF.Atan2(-v.ForwardX, -v.ForwardZ) / (2 * MathF.PI);
        if (heading < 0) heading += 1;
        v.Heading = heading;
        return true;
    }

    private static float ReadF(ReadOnlySpan<byte> b, int offset) => BinaryPrimitives.ReadSingleLittleEndian(b[offset..]);

    /// <summary>v' = q v q^-1 for a unit quaternion (w, x, y, z).</summary>
    private static void Rotate(float w, float x, float y, float z, float vx, float vy, float vz, out float ox, out float oy, out float oz)
    {
        // t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
        float tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
        ox = vx + w * tx + (y * tz - z * ty);
        oy = vy + w * ty + (z * tx - x * tz);
        oz = vz + w * tz + (x * ty - y * tx);
    }

    private static bool InModule(ProcessMemory pm, ulong p) => p >= pm.ModuleBase && p < pm.ModuleBase + (ulong)pm.ModuleSize;

    /// <summary>The unit name of the vehicle, read once per spawned vehicle.</summary>
    private static string ReadName(ProcessMemory pm, ReadOnlySpan<byte> vehicle)
    {
        ulong text = BinaryPrimitives.ReadUInt64LittleEndian(vehicle[VehicleNameText..]);
        uint len = BinaryPrimitives.ReadUInt32LittleEndian(vehicle[VehicleNameLength..]);
        if (text < 0x10000 || text >= 0x7FFF_FFFF_0000 || len == 0 || len > 96) return "";
        Span<byte> raw = stackalloc byte[(int)len];
        if (!pm.Read(text, raw)) return "";
        foreach (byte c in raw)
            if (c < 0x20 || c > 0x7E) return "";
        return Encoding.ASCII.GetString(raw);
    }

    /// <summary>
    /// Kind from the unit name and the box size. The game's own vehicle type is not located, so this is a heuristic:
    /// tractor units are named "...cab_4x2" / "_6x2" / "_6x4" or pull a tall trailer, buses are long single vehicles.
    /// </summary>
    private static TrafficKind Classify(string name, float width, float height, float length, int trailers)
    {
        if (HasAxleSuffix(name)) return TrafficKind.Truck;
        if (trailers > 0 && height > 2.4f) return TrafficKind.Truck;
        if (trailers == 0 && length > 9.5f && height > 2.6f) return TrafficKind.Bus;
        if (height > 2.6f && length > 6.0f && width > 2.35f) return TrafficKind.Truck;
        if (height > 1.85f || length > 5.6f) return TrafficKind.Van;
        return TrafficKind.Car;
    }

    /// <summary>True for names that contain an axle formula such as "_4x2" or "_6x2b".</summary>
    private static bool HasAxleSuffix(string name)
    {
        for (int i = 0; i + 3 < name.Length; i++)
            if (name[i] == '_' && char.IsAsciiDigit(name[i + 1]) && name[i + 2] == 'x' && char.IsAsciiDigit(name[i + 3]))
                return true;
        return false;
    }

    private void Prune(long tick)
    {
        List<ulong>? dead = null;
        foreach (var kv in _known)
            if (tick - kv.Value.Tick > 5000) (dead ??= new List<ulong>()).Add(kv.Key);
        if (dead != null) foreach (ulong key in dead) _known.Remove(key);
    }

    public void Dispose()
    {
        _pm?.Dispose();
        _pm = null;
    }
}
