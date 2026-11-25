using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using TruckPilot.Ipc;
using TruckPilot.Traffic;

namespace TruckPilot.MemScan;

/// <summary>Research helpers: signature scan, hex dump, pointer scan, position scan. All read-only.</summary>
internal static class Research
{
    public static ulong ParseAddr(string s)
    {
        s = s.Trim();
        if (s.StartsWith("0x", StringComparison.OrdinalIgnoreCase)) s = s[2..];
        return ulong.Parse(s, NumberStyles.HexNumber, CultureInfo.InvariantCulture);
    }

    public static byte[] ReadModule(ProcessMemory pm)
    {
        byte[] image = new byte[pm.ModuleSize];
        const int chunk = 1 << 20;
        for (int off = 0; off < image.Length; off += chunk)
        {
            int len = Math.Min(chunk, image.Length - off);
            if (!pm.Read(pm.ModuleBase + (ulong)off, image.AsSpan(off, len)))
            {
                // read page by page so that one unreadable page does not lose the megabyte
                for (int p = off; p < off + len; p += 4096)
                    pm.Read(pm.ModuleBase + (ulong)p, image.AsSpan(p, Math.Min(4096, image.Length - p)));
            }
        }
        return image;
    }

    /// <summary>Pattern like "48 8b d9 48 8b 0d ? ? ? ?"; returns all match offsets.</summary>
    public static List<int> FindPattern(byte[] data, string pattern)
    {
        string[] parts = pattern.Split(' ', StringSplitOptions.RemoveEmptyEntries);
        int n = parts.Length;
        byte[] bytes = new byte[n];
        bool[] wild = new bool[n];
        for (int i = 0; i < n; i++)
        {
            if (parts[i].StartsWith('?')) wild[i] = true;
            else bytes[i] = byte.Parse(parts[i], NumberStyles.HexNumber, CultureInfo.InvariantCulture);
        }
        var hits = new List<int>();
        for (int i = 0; i + n <= data.Length; i++)
        {
            if (data[i] != bytes[0] && !wild[0]) continue;
            int k = 1;
            for (; k < n; k++)
                if (!wild[k] && data[i + k] != bytes[k]) break;
            if (k == n) hits.Add(i);
        }
        return hits;
    }

    public static void Dump(ProcessMemory pm, ulong addr, int len)
    {
        byte[] buf = new byte[len];
        int got = pm.ReadPartial(addr, buf);
        if (got < len && !pm.Read(addr, buf)) Console.WriteLine($"(only {got} of {len} bytes readable)");
        var inv = CultureInfo.InvariantCulture;
        for (int o = 0; o + 8 <= got; o += 8)
        {
            ulong q = BinaryPrimitives.ReadUInt64LittleEndian(buf.AsSpan(o));
            float f0 = BitConverter.ToSingle(buf, o), f1 = BitConverter.ToSingle(buf, o + 4);
            double d = BitConverter.ToDouble(buf, o);
            var sb = new StringBuilder();
            sb.Append(inv, $"+{o:X4}  {q:X16}  ");
            sb.Append(Fmt(f0).PadLeft(14)).Append(Fmt(f1).PadLeft(14));
            sb.Append("  ").Append(Math.Abs(d) > 1e-6 && Math.Abs(d) < 1e9 ? d.ToString("0.###", inv).PadLeft(14) : "".PadLeft(14));
            sb.Append("  ");
            for (int k = 0; k < 8; k++) { byte c = buf[o + k]; sb.Append(c >= 32 && c < 127 ? (char)c : '.'); }
            if (ProcessMemory.LooksLikePointer(q) && q > 0x100000)
            {
                if (q >= pm.ModuleBase && q < pm.ModuleBase + (ulong)pm.ModuleSize) sb.Append(inv, $"  exe+{q - pm.ModuleBase:X}");
                else if (pm.Query(q, out var mi) && mi.State == ProcessMemory.MemCommit) sb.Append("  ->heap");
            }
            Console.WriteLine(sb.ToString());
        }
    }

    private static string Fmt(float f)
    {
        float a = Math.Abs(f);
        if (f == 0) return "0";
        if (float.IsNaN(f) || a < 1e-5f || a > 1e8f) return "";
        return f.ToString("0.####", CultureInfo.InvariantCulture);
    }

    /// <summary>Finds 8-byte aligned values in [lo, hi] in all private memory and in the module image.</summary>
    public static void PointerScan(ProcessMemory pm, ulong lo, ulong hi, int maxHits)
    {
        byte[] buf = new byte[1 << 20];
        int hits = 0;
        long scanned = 0;
        foreach (var r in pm.Regions())
        {
            bool isModule = r.BaseAddress >= pm.ModuleBase && r.BaseAddress < pm.ModuleBase + (ulong)pm.ModuleSize;
            if (r.Type != ProcessMemory.MemPrivate && !isModule) continue;
            for (ulong off = 0; off < r.RegionSize; off += (ulong)buf.Length)
            {
                int len = (int)Math.Min((ulong)buf.Length, r.RegionSize - off);
                if (!pm.Read(r.BaseAddress + off, buf.AsSpan(0, len))) continue;
                scanned += len;
                for (int i = 0; i + 8 <= len; i += 8)
                {
                    ulong v = BinaryPrimitives.ReadUInt64LittleEndian(buf.AsSpan(i));
                    if (v < lo || v > hi) continue;
                    ulong at = r.BaseAddress + off + (ulong)i;
                    string where = isModule ? $"exe+{at - pm.ModuleBase:X}" : "heap";
                    Console.WriteLine($"{at:X}  -> {v:X} (+{v - lo:X})  {where}");
                    if (++hits >= maxHits) { Console.WriteLine("(hit limit)"); return; }
                }
                if ((scanned & ((64L << 20) - 1)) == 0) Thread.Sleep(2); // stay polite to the game
            }
        }
        Console.WriteLine($"{hits} hits, {scanned >> 20} MB scanned");
    }

    /// <summary>
    /// Fallback search that needs no prior knowledge: sector-local float positions (x, y, z, int16 cx, int16 cz) and
    /// plain float / double triples near the truck, kept only if they move at vehicle speed between samples.
    /// </summary>
    public static void PositionScan(ProcessMemory pm, TelemetryReader tel, double radius, int samples, int intervalMs)
    {
        if (!tel.TryRead(out TpTelemetry t0)) { Console.WriteLine("no telemetry"); return; }
        Console.WriteLine($"truck at {t0.PosX:0.0} {t0.PosY:0.0} {t0.PosZ:0.0}, speed {t0.Speed:0.0} m/s");
        var cands = new List<(ulong addr, int kind, double x, double y, double z)>();
        byte[] buf = new byte[(1 << 20) + 32];
        long scanned = 0;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        foreach (var r in pm.Regions())
        {
            if (r.Type != ProcessMemory.MemPrivate) continue;
            if ((r.Protect & 0x04) == 0) continue; // PAGE_READWRITE only
            for (ulong off = 0; off < r.RegionSize; off += 1 << 20)
            {
                int len = (int)Math.Min((ulong)buf.Length, r.RegionSize - off);
                if (!pm.Read(r.BaseAddress + off, buf.AsSpan(0, len)))
                {
                    len = (int)Math.Min(1UL << 20, r.RegionSize - off);
                    if (!pm.Read(r.BaseAddress + off, buf.AsSpan(0, len))) continue;
                }
                scanned += len;
                tel.TryRead(out TpTelemetry t);
                double tx = t.PosX, ty = t.PosY, tz = t.PosZ;
                ReadOnlySpan<byte> s = buf.AsSpan(0, len);
                int limit = Math.Min(len - 24, 1 << 20);
                for (int i = 0; i < limit; i += 4)
                {
                    float fy = BitConverter.ToSingle(s.Slice(i + 4, 4));
                    if (Math.Abs(fy - ty) < 40)
                    {
                        float fx = BitConverter.ToSingle(s.Slice(i, 4)), fz = BitConverter.ToSingle(s.Slice(i + 8, 4));
                        // plain float triple
                        if (Math.Abs(fx - tx) < radius && Math.Abs(fz - tz) < radius)
                            cands.Add((r.BaseAddress + off + (ulong)i, 0, fx, fy, fz));
                        else if (fx >= -1 && fx <= 513 && fz >= -1 && fz <= 513)
                        {
                            short cx = BitConverter.ToInt16(s.Slice(i + 12, 2)), cz = BitConverter.ToInt16(s.Slice(i + 14, 2));
                            double wx = cx * 512.0 + fx, wz = cz * 512.0 + fz;
                            if (Math.Abs(wx - tx) < radius && Math.Abs(wz - tz) < radius)
                                cands.Add((r.BaseAddress + off + (ulong)i, 1, wx, fy, wz));
                        }
                    }
                    if ((i & 7) == 0)
                    {
                        double dy = BitConverter.ToDouble(s.Slice(i + 8, 8));
                        if (Math.Abs(dy - ty) < 40)
                        {
                            double dx = BitConverter.ToDouble(s.Slice(i, 8)), dz = BitConverter.ToDouble(s.Slice(i + 16, 8));
                            if (Math.Abs(dx - tx) < radius && Math.Abs(dz - tz) < radius)
                                cands.Add((r.BaseAddress + off + (ulong)i, 2, dx, dy, dz));
                        }
                    }
                }
                if ((scanned & ((32L << 20) - 1)) == 0) Thread.Sleep(3);
            }
        }
        Console.WriteLine($"{cands.Count} candidates in {scanned >> 20} MB, {sw.ElapsedMilliseconds} ms");

        // Re-sample and keep the ones that move like vehicles.
        var tracks = cands.Select(c => new List<(double t, double x, double y, double z)>()).ToArray();
        var clock = System.Diagnostics.Stopwatch.StartNew();
        Span<byte> small = stackalloc byte[24];
        for (int sIdx = 0; sIdx < samples; sIdx++)
        {
            for (int c = 0; c < cands.Count; c++)
            {
                if (!pm.Read(cands[c].addr, small)) continue;
                double x, y, z;
                if (cands[c].kind == 2) { x = BitConverter.ToDouble(small); y = BitConverter.ToDouble(small[8..]); z = BitConverter.ToDouble(small[16..]); }
                else
                {
                    x = BitConverter.ToSingle(small); y = BitConverter.ToSingle(small[4..]); z = BitConverter.ToSingle(small[8..]);
                    if (cands[c].kind == 1) { x += 512.0 * BitConverter.ToInt16(small[12..]); z += 512.0 * BitConverter.ToInt16(small[14..]); }
                }
                tracks[c].Add((clock.Elapsed.TotalSeconds, x, y, z));
            }
            Thread.Sleep(intervalMs);
        }
        tel.TryRead(out TpTelemetry t1);
        int shown = 0;
        string[] kinds = { "f3", "sec", "d3" };
        for (int c = 0; c < cands.Count && shown < 400; c++)
        {
            var tr = tracks[c];
            if (tr.Count < samples) continue;
            double dt = tr[^1].t - tr[0].t;
            double mx = tr[^1].x - tr[0].x, mz = tr[^1].z - tr[0].z, my = tr[^1].y - tr[0].y;
            double v = Math.Sqrt(mx * mx + mz * mz) / dt;
            if (v < 0.5 || v > 45 || Math.Abs(my) / dt > 5) continue;
            // consistency: every step must go the same way
            bool ok = true;
            for (int k = 1; k < tr.Count; k++)
            {
                double sx = tr[k].x - tr[k - 1].x, sz = tr[k].z - tr[k - 1].z;
                if (sx * mx + sz * mz < 0) { ok = false; break; }
            }
            if (!ok) continue;
            double rx = tr[^1].x - t1.PosX, rz = tr[^1].z - t1.PosZ;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"{cands[c].addr:X}  {kinds[cands[c].kind]}  pos {tr[^1].x:0.0} {tr[^1].y:0.0} {tr[^1].z:0.0}  rel {rx:0.0} {rz:0.0}  dist {Math.Sqrt(rx * rx + rz * rz):0.0}  v {v:0.0}"));
            shown++;
        }
        Console.WriteLine($"{shown} moving candidates shown");
    }
}

/// <summary>Finds fields of the vehicle object that are constant during a vehicle's life and change when the game reuses the object.</summary>
internal static class RespawnProbe
{
    private sealed class Obj
    {
        public byte[] Base = Array.Empty<byte>();
        public bool[] Volatile = Array.Empty<bool>();
        public double X, Z;
        public int Samples;
    }

    public static int Run(string[] args)
    {
        double seconds = args.Length > 1 ? double.Parse(args[1], CultureInfo.InvariantCulture) : 30;
        int size = args.Length > 2 ? (int)Research.ParseAddr(args[2]) : 0x598;
        using ProcessMemory? pm = Program.Attach();
        if (pm == null) return 1;
        using var reader = new TrafficReader();
        var list = new List<TrafficVehicle>();
        var objs = new Dictionary<ulong, Obj>();
        var changeCount = new Dictionary<int, int>();
        var examples = new Dictionary<int, List<string>>();
        int events = 0;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        byte[] buf = new byte[size];
        while (sw.Elapsed.TotalSeconds < seconds)
        {
            reader.Read(list);
            foreach (TrafficVehicle v in list)
            {
                if (v.IsTrailer) continue;
                if (!pm.Read(v.Address, buf)) continue;
                if (!objs.TryGetValue(v.Address, out Obj? o))
                {
                    objs[v.Address] = new Obj { Base = (byte[])buf.Clone(), Volatile = new bool[size / 4], X = v.OriginX, Z = v.OriginZ, Samples = 1 };
                    continue;
                }
                bool jump = Math.Abs(v.OriginX - o.X) > 100 || Math.Abs(v.OriginZ - o.Z) > 100;
                if (jump && o.Samples > 20)
                {
                    events++;
                    for (int i = 0; i < size / 4; i++)
                    {
                        if (o.Volatile[i]) continue;
                        uint a = BitConverter.ToUInt32(o.Base, i * 4), b = BitConverter.ToUInt32(buf, i * 4);
                        if (a == b) continue;
                        changeCount[i * 4] = changeCount.GetValueOrDefault(i * 4) + 1;
                        if (!examples.TryGetValue(i * 4, out var ex)) examples[i * 4] = ex = new List<string>();
                        if (ex.Count < 6) ex.Add($"{a:X8}>{b:X8}");
                    }
                }
                if (jump)
                {
                    o.Base = (byte[])buf.Clone();
                    Array.Clear(o.Volatile);
                    o.Samples = 0;
                }
                else
                {
                    for (int i = 0; i < size / 4; i++)
                        if (!o.Volatile[i] && BitConverter.ToUInt32(o.Base, i * 4) != BitConverter.ToUInt32(buf, i * 4)) o.Volatile[i] = true;
                }
                o.X = v.OriginX; o.Z = v.OriginZ; o.Samples++;
            }
            Thread.Sleep(50);
        }
        Console.WriteLine($"{events} respawn events");
        foreach (var kv in changeCount.OrderBy(k => k.Key))
            Console.WriteLine($"+{kv.Key:X3}  changed in {kv.Value}/{events}  {string.Join(' ', examples[kv.Key])}");
        return 0;
    }
}

internal static class RawList
{
    /// <summary>raw: full addresses of every vehicle with its definition and physics pointers.</summary>
    public static int Run()
    {
        using ProcessMemory? pm = Program.Attach();
        if (pm == null) return 1;
        using var reader = new TrafficReader();
        foreach (TrafficVehicle v in reader.Read())
        {
            if (v.IsTrailer) { Console.WriteLine($"  trailer {v.Address:X}  vt exe+{pm.ReadPtr(v.Address) - pm.ModuleBase:X}  phys {pm.ReadPtr(v.Address + 0x120):X}  {v.Width:0.0} {v.Height:0.0} {v.Length:0.0}"); continue; }
            Console.WriteLine($"{v.Address:X}  vt exe+{pm.ReadPtr(v.Address) - pm.ModuleBase:X}  def {pm.ReadPtr(v.Address + 0x410):X}  phys {pm.ReadPtr(v.Address + 0x238):X}  {v.Kind} {v.Name}");
        }
        Console.WriteLine(reader.Status);
        return 0;
    }
}
