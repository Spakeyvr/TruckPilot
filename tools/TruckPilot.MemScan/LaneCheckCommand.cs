using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using TruckPilot.Ipc;
using TruckPilot.Map;
using TruckPilot.Map.Defs;
using TruckPilot.Traffic;

namespace TruckPilot.MemScan;

/// <summary>
/// lanecheck [seconds] [maxDist]: independent check of the traffic positions against our own lane map.
/// If the positions and headings are right, traffic must sit near lane centers and face along the lanes.
/// </summary>
internal static class LaneCheckCommand
{
    public static int Run(string[] args)
    {
        double seconds = args.Length > 1 ? double.Parse(args[1], CultureInfo.InvariantCulture) : 20;
        double maxDist = args.Length > 2 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 400;

        string? gameDir = Environment.GetEnvironmentVariable("ETS2_DIR");
        if (gameDir == null)
        {
            using ProcessMemory? pm = Program.Attach();
            if (pm == null) return 1;
            // ...\Euro Truck Simulator 2\bin\win_x64\eurotrucks2.exe
            gameDir = Path.GetFullPath(Path.Combine(Path.GetDirectoryName(pm.ModulePath)!, "..", ".."));
        }
        Console.WriteLine("game folder: " + gameDir);
        var sw = Stopwatch.StartNew();
        var map = new GameMap();
        map.LoadArchive(Path.Combine(gameDir, "base_map.scs"));
        using var defs = new GameDefs(gameDir);
        var lanes = new LaneMap(map, defs);
        Console.WriteLine($"lane map loaded in {sw.ElapsedMilliseconds} ms: {lanes.Lanes.Count} lanes");

        using var reader = new TrafficReader();
        using var tel = new TelemetryReader();
        var list = new List<TrafficVehicle>();
        var offsets = new List<float>();      // distance of the vehicle centre from the nearest lane center
        var angles = new List<float>();       // angle between the vehicle's forward vector and the lane direction
        var heights = new List<float>();      // vehicle origin height minus lane height
        int noLane = 0, samples = 0;
        var truckOffsets = new List<float>();
        sw.Restart();
        while (sw.Elapsed.TotalSeconds < seconds)
        {
            reader.Read(list);
            if (!reader.Ok) { Console.WriteLine(reader.Status); Thread.Sleep(500); continue; }
            bool have = tel.TryRead(out TpTelemetry t);
            if (have)
            {
                double h = t.Heading * 2 * Math.PI;
                var tm = lanes.Locate((float)t.PosX, (float)t.PosZ, new Vector2((float)-Math.Sin(h), (float)-Math.Cos(h)), (float)t.PosY);
                if (tm != null) truckOffsets.Add(tm.Value.Distance);
            }
            foreach (TrafficVehicle v in list)
            {
                if (v.IsTrailer) continue;
                if (have && (Math.Abs(v.X - t.PosX) > maxDist || Math.Abs(v.Z - t.PosZ) > maxDist)) continue;
                samples++;
                var fwd = new Vector2(v.ForwardX, v.ForwardZ);
                LaneMatch? m = lanes.Locate((float)v.X, (float)v.Z, fwd, (float)v.OriginY);
                if (m == null) { noLane++; continue; }
                offsets.Add(m.Value.Distance);
                angles.Add(MathF.Acos(Math.Clamp(Vector2.Dot(fwd, m.Value.Direction), -1, 1)) * 180 / MathF.PI);
                heights.Add((float)v.OriginY - m.Value.Height);
            }
            Thread.Sleep(200);
        }

        static string Stats(List<float> v)
        {
            if (v.Count == 0) return "no data";
            v.Sort();
            return string.Create(CultureInfo.InvariantCulture, $"median {v[v.Count / 2]:0.00}, 90 % {v[(int)(v.Count * 0.9)]:0.00}, 99 % {v[(int)(v.Count * 0.99)]:0.00}, max {v[^1]:0.00}");
        }
        Console.WriteLine($"{samples} vehicle samples within {maxDist:0} m, {noLane} with no lane within 12 m");
        Console.WriteLine("distance from lane center (m):      " + Stats(offsets));
        Console.WriteLine("angle to lane direction (deg):      " + Stats(angles));
        Console.WriteLine("origin height above lane (m):       " + Stats(heights));
        Console.WriteLine("for comparison, our truck (m):      " + Stats(truckOffsets));
        return 0;
    }
}
