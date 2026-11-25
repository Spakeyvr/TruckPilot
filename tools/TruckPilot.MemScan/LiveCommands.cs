using System.Diagnostics;
using System.Globalization;
using System.Text;
using TruckPilot.Ipc;
using TruckPilot.Traffic;

namespace TruckPilot.MemScan;

/// <summary>Commands that use the finished TrafficReader: live table, one-shot list, and a tracking check.</summary>
internal static class LiveCommands
{
    /// <summary>Position of a vehicle in the truck's frame: ahead (m, + in front), right (m, + to the right).</summary>
    private static (double ahead, double right, double dist, double bearingDeg) Relative(in TpTelemetry t, double x, double z)
    {
        double h = t.Heading * 2 * Math.PI;
        double fx = -Math.Sin(h), fz = -Math.Cos(h);
        double rx = Math.Cos(h), rz = -Math.Sin(h);
        double dx = x - t.PosX, dz = z - t.PosZ;
        double ahead = dx * fx + dz * fz, right = dx * rx + dz * rz;
        return (ahead, right, Math.Sqrt(dx * dx + dz * dz), Math.Atan2(right, ahead) * 180 / Math.PI);
    }

    private static double HeadingDiffDeg(float a, float b)
    {
        double d = (a - b) * 360.0;
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    private static string Table(TrafficReader reader, List<TrafficVehicle> list, bool haveTel, in TpTelemetry t, double maxDist)
    {
        var inv = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.AppendLine(inv, $"traffic: {reader.Status}   game {reader.GameVersion}");
        if (haveTel)
            sb.AppendLine(inv, $"truck: pos {t.PosX:0.0} {t.PosY:0.0} {t.PosZ:0.0}  heading {t.Heading * 360:0.0} deg  speed {t.Speed * 3.6:0} km/h{(t.Paused != 0 ? "  PAUSED" : "")}");
        else
            sb.AppendLine("truck: no telemetry (plugin not loaded?) - showing world positions only");
        sb.AppendLine("  id      kind     dist   bear   ahead   right   km/h  d.hdg   w    h    l   trl  name");
        var rows = new List<(double dist, string line)>();
        foreach (TrafficVehicle v in list)
        {
            var (ahead, right, dist, bearing) = haveTel ? Relative(t, v.X, v.Z) : (0, 0, 0, 0);
            if (haveTel && dist > maxDist) continue;
            string kind = v.IsTrailer ? " trailer" : v.Kind.ToString();
            string speed = float.IsNaN(v.Speed) ? "   ?" : (v.Speed * 3.6).ToString("0", inv).PadLeft(4);
            string dh = haveTel ? HeadingDiffDeg(v.Heading, t.Heading).ToString("0", inv) : (v.Heading * 360).ToString("0", inv);
            string where = haveTel
                ? string.Create(inv, $"{dist,6:0.0} {bearing,6:0} {ahead,7:0.0} {right,7:0.0}")
                : string.Create(inv, $"{v.X,10:0.0} {v.Z,10:0.0}       ");
            rows.Add((dist, string.Create(inv,
                $"  {v.Id,6}  {kind,-8} {where}  {speed}  {dh,5}  {v.Width,4:0.0} {v.Height,4:0.0} {v.Length,5:0.0}  {(v.IsTrailer ? "" : v.TrailerCount.ToString(inv)),2}  {v.Name}")));
        }
        foreach (var r in rows.OrderBy(r => r.dist)) sb.AppendLine(r.line);
        return sb.ToString();
    }

    /// <summary>live [maxDist] [hz] [seconds]: refreshing table of the vehicles around the truck.</summary>
    public static int Live(string[] args)
    {
        double maxDist = args.Length > 1 ? double.Parse(args[1], CultureInfo.InvariantCulture) : 250;
        double hz = args.Length > 2 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 4;
        double seconds = args.Length > 3 ? double.Parse(args[3], CultureInfo.InvariantCulture) : double.MaxValue;
        using var reader = new TrafficReader();
        using var tel = new TelemetryReader();
        var list = new List<TrafficVehicle>();
        var sw = Stopwatch.StartNew();
        bool redirected = Console.IsOutputRedirected;
        while (sw.Elapsed.TotalSeconds < seconds)
        {
            reader.Read(list);
            bool have = tel.TryRead(out TpTelemetry t);
            string text = Table(reader, list, have, t, maxDist);
            if (!redirected) { try { Console.Clear(); } catch (IOException) { } }
            Console.WriteLine(text);
            Thread.Sleep((int)(1000 / hz));
        }
        return 0;
    }

    /// <summary>list [maxDist]: one table, once.</summary>
    public static int List(string[] args)
    {
        double maxDist = args.Length > 1 ? double.Parse(args[1], CultureInfo.InvariantCulture) : 1e9;
        using var reader = new TrafficReader();
        using var tel = new TelemetryReader();
        var list = reader.Read();
        bool have = tel.TryRead(out TpTelemetry t);
        Console.WriteLine(Table(reader, list, have, t, maxDist));
        Console.WriteLine($"static pointer at exe+{reader.StaticSlotRva:X}");
        return reader.Ok ? 0 : 1;
    }

    private sealed class Track
    {
        public double FirstT, LastT;
        public double FirstX, FirstZ, LastX, LastZ, PrevX, PrevZ, PrevT;
        public int Samples;
        public double Path;                 // travelled distance from positions
        public double SpeedIntegral;        // integral of the game's speed value
        public double MaxStep;              // largest jump between two samples (m)
        public double HeadingErrSum; public int HeadingErrN; public double HeadingErrMax;
        public double MinDist = double.MaxValue;
        public string Name = "";
        public TrafficKind Kind;
        public bool IsTrailer;
        public float Length;
    }

    /// <summary>
    /// track [seconds] [hz]: follows every vehicle by id and checks that the data hangs together:
    /// does the position move by what the speed value says, along the forward vector, without jumps.
    /// </summary>
    public static int TrackCheck(string[] args)
    {
        double seconds = args.Length > 1 ? double.Parse(args[1], CultureInfo.InvariantCulture) : 30;
        double hz = args.Length > 2 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 20;
        using var reader = new TrafficReader();
        using var tel = new TelemetryReader();
        var list = new List<TrafficVehicle>();
        var tracks = new Dictionary<uint, Track>();
        var sw = Stopwatch.StartNew();
        long readTicks = 0;
        int reads = 0, failed = 0, pausedSamples = 0;
        int minCount = int.MaxValue, maxCount = 0;
        double truckPath = 0, truckPrevX = 0, truckPrevZ = 0;
        bool truckHave = false;
        while (sw.Elapsed.TotalSeconds < seconds)
        {
            long a = Stopwatch.GetTimestamp();
            reader.Read(list);
            readTicks += Stopwatch.GetTimestamp() - a;
            reads++;
            double now = sw.Elapsed.TotalSeconds;
            if (!reader.Ok) { failed++; Thread.Sleep((int)(1000 / hz)); continue; }
            bool have = tel.TryRead(out TpTelemetry t);
            if (have && t.Paused != 0) pausedSamples++;
            if (have)
            {
                if (truckHave) truckPath += Math.Sqrt(Math.Pow(t.PosX - truckPrevX, 2) + Math.Pow(t.PosZ - truckPrevZ, 2));
                truckPrevX = t.PosX; truckPrevZ = t.PosZ; truckHave = true;
            }
            minCount = Math.Min(minCount, list.Count);
            maxCount = Math.Max(maxCount, list.Count);
            foreach (TrafficVehicle v in list)
            {
                if (!tracks.TryGetValue(v.Id, out Track? tr))
                {
                    tr = new Track { FirstT = now, FirstX = v.X, FirstZ = v.Z, Name = v.Name, Kind = v.Kind, IsTrailer = v.IsTrailer, Length = v.Length };
                    tracks[v.Id] = tr;
                }
                else
                {
                    double dx = v.X - tr.PrevX, dz = v.Z - tr.PrevZ, dt = now - tr.PrevT;
                    double step = Math.Sqrt(dx * dx + dz * dz);
                    tr.Path += step;
                    tr.MaxStep = Math.Max(tr.MaxStep, step);
                    if (!float.IsNaN(v.Speed)) tr.SpeedIntegral += Math.Abs(v.Speed) * dt;
                    if (step > 0.3)
                    {
                        // angle between the movement and the forward vector
                        double cos = (dx * v.ForwardX + dz * v.ForwardZ) / step;
                        double err = Math.Acos(Math.Clamp(cos, -1, 1)) * 180 / Math.PI;
                        tr.HeadingErrSum += err; tr.HeadingErrN++;
                        tr.HeadingErrMax = Math.Max(tr.HeadingErrMax, err);
                    }
                }
                tr.PrevX = v.X; tr.PrevZ = v.Z; tr.PrevT = now;
                tr.LastT = now; tr.LastX = v.X; tr.LastZ = v.Z;
                tr.Samples++;
                if (have)
                {
                    double d = Math.Sqrt(Math.Pow(v.X - t.PosX, 2) + Math.Pow(v.Z - t.PosZ, 2));
                    tr.MinDist = Math.Min(tr.MinDist, d);
                }
            }
            Thread.Sleep((int)(1000 / hz));
        }

        var inv = CultureInfo.InvariantCulture;
        double total = sw.Elapsed.TotalSeconds;
        Console.WriteLine(string.Create(inv, $"{reads} reads in {total:0.0} s, {failed} failed, mean read cost {readTicks * 1000.0 / Stopwatch.Frequency / Math.Max(1, reads):0.000} ms; last status: {reader.Status}"));
        Console.WriteLine(string.Create(inv, $"entries per read: {minCount}..{maxCount}; distinct ids seen: {tracks.Count}; paused samples: {pausedSamples}; truck travelled {truckPath:0} m"));
        Console.WriteLine("  id      kind     seen s  samples  path m  speed*t m  ratio  maxstep m  hdg err mean/max  min dist  name");
        int full = 0, moving = 0, ratioOk = 0, hdgOk = 0;
        foreach (var kv in tracks.OrderBy(k => k.Value.MinDist))
        {
            Track tr = kv.Value;
            double life = tr.LastT - tr.FirstT;
            if (life > total * 0.9) full++;
            double ratio = tr.SpeedIntegral > 1 ? tr.Path / tr.SpeedIntegral : double.NaN;
            double hErr = tr.HeadingErrN > 0 ? tr.HeadingErrSum / tr.HeadingErrN : double.NaN;
            if (tr.Path > 20)
            {
                moving++;
                if (ratio > 0.93 && ratio < 1.07) ratioOk++;
                if (hErr < 5) hdgOk++;
            }
            string kind = tr.IsTrailer ? " trailer" : tr.Kind.ToString();
            Console.WriteLine(string.Create(inv,
                $"  {kv.Key,6}  {kind,-8} {life,6:0.0}  {tr.Samples,7}  {tr.Path,6:0.0}  {tr.SpeedIntegral,9:0.0}  {ratio,5:0.00}  {tr.MaxStep,9:0.00}  {hErr,8:0.0} /{tr.HeadingErrMax,5:0.0}  {tr.MinDist,8:0.0}  {tr.Name}"));
        }
        Console.WriteLine(string.Create(inv, $"summary: {full} of {tracks.Count} ids present for the whole run; of {moving} that moved > 20 m: {ratioOk} have path/speed within 7 %, {hdgOk} move along their forward vector within 5 deg"));
        return 0;
    }
}

/// <summary>selftest: the reader must fail soft. Uses process names that are not the game.</summary>
internal static class SelfTest
{
    public static int Run()
    {
        int bad = 0;
        void Check(string what, TrafficReader r, Func<string, bool> expect)
        {
            int n;
            try { n = r.Read().Count; }
            catch (Exception e) { Console.WriteLine($"FAIL {what}: threw {e.GetType().Name}"); bad++; return; }
            bool ok = n == 0 && !r.Ok && expect(r.Status);
            if (!ok) bad++;
            Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}: {n} entries, Ok={r.Ok}, status \"{r.Status}\"");
        }

        using (var r = new TrafficReader("no_such_process_tp")) Check("game not running", r, s => s.Contains("not running"));
        using (var r = new TrafficReader("explorer")) Check("other version", r, s => s.Contains("not the checked one"));
        using (var r = new TrafficReader("explorer") { AllowUnverifiedVersion = true }) Check("signature missing", r, s => s.Contains("signature"));

        using (var r = new TrafficReader())
        {
            var list = r.Read();
            Console.WriteLine($"real game: {list.Count} entries, Ok={r.Ok}, status \"{r.Status}\"");
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var into = new List<TrafficVehicle>();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 2000; i++) r.Read(into);
            long alloc = GC.GetAllocatedBytesForCurrentThread() - before;
            Console.WriteLine(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"2000 reads back to back: {sw.Elapsed.TotalMilliseconds / 2000:0.000} ms each, {alloc / 2000} bytes allocated per read, last: {r.Status}"));
        }
        return bad == 0 ? 0 : 1;
    }
}
