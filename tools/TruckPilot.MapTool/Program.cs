using TruckPilot.Map.Scs;

namespace TruckPilot.MapTool;

internal static class Program
{
    private const string DefaultGameDir = @"C:\Program Files (x86)\Steam\steamapps\common\Euro Truck Simulator 2";

    [STAThread]
    private static int Main(string[] args)
    {
        if (args.Length == 0) args = ["live"];
        string gameDir = Environment.GetEnvironmentVariable("ETS2_DIR") ?? DefaultGameDir;
        switch (args[0])
        {
            case "verify-archive": return VerifyArchive(Path.Combine(gameDir, args.Length > 1 ? args[1] : "base_map.scs"));
            case "sectors": return SectorsCommand.Run(gameDir);
            case "live": return LiveCommand.Run(gameDir, args);
            case "lanes-check": return LanesCheckCommand.Run(gameDir, args);
            case "drive-stats": return DriveStatsCommand.Run(args);
            case "lane-sim": return LaneSimCommand.Run(gameDir, args);
            case "nav":
            case "nav-check":
            case "nav-sim":
            case "nav-lane":
            case "nav-stats":
            case "nav-depots": return NavCommand.Run(gameDir, args);
            case "cat":
            {
                // cat <archive> <path> [out file]
                using var a = new HashFsArchive(Path.Combine(gameDir, args[1]));
                var data = a.ReadFile(args[2]);
                if (data == null) { Console.Error.WriteLine("not found"); return 1; }
                if (args.Length > 3) File.WriteAllBytes(args[3], data);
                else { using var o = Console.OpenStandardOutput(); o.Write(data); }
                return 0;
            }
            case "render":
            {
                // render <centerX> <centerZ> <radiusMeters> <out.png> [truckX truckZ headingUnit] [imageSize]
                float F(int i) => float.Parse(args[i], System.Globalization.CultureInfo.InvariantCulture);
                bool truck = args.Length >= 8;
                return RenderCommand.Run(gameDir, F(1), F(2), F(3), args[4], truck ? F(5) : null, truck ? F(6) : null, truck ? F(7) : null,
                    args.Length >= 9 ? int.Parse(args[8]) : 1600);
            }
            case "route-dump":
            {
                // route-dump <x> <y> <z> <headingUnit> [pieces]: the lane pieces lane keeping would follow from there
                float F(int i) => float.Parse(args[i], System.Globalization.CultureInfo.InvariantCulture);
                var lanes = LiveCommand.LoadLanes(gameDir);
                float hd = F(4) * 2 * MathF.PI;
                var fwd = new System.Numerics.Vector2(-MathF.Sin(hd), -MathF.Cos(hd));
                if (lanes.Locate(F(1), F(3), fwd, args[2] == "?" ? null : F(2)) is not { } match) { Console.WriteLine("no lane there"); return 1; }
                var route = new TruckPilot.Core.LaneRoute(lanes, match.Lane);
                var todo = new Queue<TruckPilot.Map.Lane>();
                var lane = match.Lane;
                for (int i = 0; i < (args.Length > 5 ? int.Parse(args[5]) : 14) && lane != null; i++)
                {
                    var a0 = lane.Points[0]; var a1 = lane.Points[^1];
                    var d0 = System.Numerics.Vector2.Normalize(lane.Points[1] - a0); var d1 = System.Numerics.Vector2.Normalize(a1 - lane.Points[^2]);
                    string what = lane.Road is TruckPilot.Map.RoadShape r ? $"road {r.Look?.Token} lane {lane.Slot.Number}/{lane.Slot.Count} with item {lane.Slot.WithItem}" : $"junction {TruckPilot.Map.Scs.Token.ToString(lane.Prefab!.Model)} path {lane.CurveIndex}";
                    Console.WriteLine($"{i,2} {what,-46} {lane.Points.Length,3} pts  from {a0.X:0.0},{a0.Y:0.0} dir {MathF.Atan2(d0.X, -d0.Y) * 180 / MathF.PI:0}  to {a1.X:0.0},{a1.Y:0.0} dir {MathF.Atan2(d1.X, -d1.Y) * 180 / MathF.PI:0}  h {lane.Heights[0]:0.0}..{lane.Heights[^1]:0.0}");
                    if (todo.Count == 0) foreach (var l in route.StraightestOn(lane)) todo.Enqueue(l);
                    lane = todo.TryDequeue(out var following) ? following : null;
                }
                return 0;
            }
            case "angle-replay":
            {
                // angle-replay <autopilot csv>: the truck's angle to its lane along a recorded drive, as recorded and as worked out now
                var lanes = LiveCommand.LoadLanes(gameDir);
                var lines = File.ReadAllLines(args[1]);
                var head = lines[0].Split(',');
                int Col(string n) => Array.IndexOf(head, n);
                int cx = Col("x"), cy = Col("y"), cz = Col("z"), ch = Col("heading_unit"), ce = Col("engaged"), ca = Col("angle_deg"), cc = Col("curvature");
                TruckPilot.Core.LaneRoute? route = null;
                var oldA = new List<float>(); var newA = new List<float>();
                double oldJ = 0, newJ = 0; int n = 0;
                foreach (var line in lines.Skip(1))
                {
                    var f = line.Split(',');
                    float G(int i) => float.Parse(f[i], System.Globalization.CultureInfo.InvariantCulture);
                    if (f[ce] != "1" || MathF.Abs(G(cc)) < 0.002f) { oldA.Clear(); newA.Clear(); continue; }
                    float hd = G(ch) * 2 * MathF.PI;
                    var fwd = new System.Numerics.Vector2(-MathF.Sin(hd), -MathF.Cos(hd));
                    var pos = new System.Numerics.Vector2(G(cx), G(cz));
                    var pose = route?.Track(pos, fwd);
                    if (pose == null)
                    {
                        if (lanes.Locate(pos.X, pos.Y, fwd, G(cy)) is not { } m) { oldA.Clear(); newA.Clear(); continue; }
                        route = new TruckPilot.Core.LaneRoute(lanes, m.Lane);
                        pose = route.Track(pos, fwd);
                        oldA.Clear(); newA.Clear();
                        if (pose == null) continue;
                    }
                    route!.Extend(pose.Value.S, 100f);
                    oldA.Add(G(ca)); newA.Add(pose.Value.Angle * 180 / MathF.PI);
                    if (oldA.Count >= 3)
                    {
                        int k = oldA.Count - 1;
                        oldJ += MathF.Abs(oldA[k] - 2 * oldA[k - 1] + oldA[k - 2]);
                        newJ += MathF.Abs(newA[k] - 2 * newA[k - 1] + newA[k - 2]);
                        n++;
                    }
                }
                Console.WriteLine(FormattableString.Invariant($"{n} samples in bends: jumpiness of the angle to the lane (mean second difference) recorded {oldJ / n:0.000} deg, now {newJ / n:0.000} deg"));
                return 0;
            }
            case "speed-replay":
            {
                // speed-replay <autopilot csv> [set kmh]: what speed control would aim for along a recorded drive
                var lanes = LiveCommand.LoadLanes(gameDir);
                float set = (args.Length > 2 ? float.Parse(args[2], System.Globalization.CultureInfo.InvariantCulture) : 90f) / 3.6f;
                var keeper = new TruckPilot.Core.SpeedKeeper { SetSpeed = set };
                var lines = File.ReadAllLines(args[1]);
                var head = lines[0].Split(',');
                int Col(string n) => Array.IndexOf(head, n);
                int cx = Col("x"), cy = Col("y"), cz = Col("z"), ch = Col("heading_unit"), cv = Col("speed_ms"), ct = Col("t"), ce = Col("engaged"), cg = Col("target_kmh");
                double next = 0; int limited = 0, total = 0;
                foreach (var line in lines.Skip(1))
                {
                    var f = line.Split(',');
                    float G(int i) => float.Parse(f[i], System.Globalization.CultureInfo.InvariantCulture);
                    if (G(ct) < next) continue;
                    next = G(ct) + 1.0;
                    float hd = G(ch) * 2 * MathF.PI;
                    var fwd = new System.Numerics.Vector2(-MathF.Sin(hd), -MathF.Cos(hd));
                    if (lanes.Locate(G(cx), G(cz), fwd, G(cy)) is not { } m) continue;
                    var route = new TruckPilot.Core.LaneRoute(lanes, m.Lane);
                    if (route.Track(new System.Numerics.Vector2(G(cx), G(cz)), fwd) is not { } pose) continue;
                    route.Extend(pose.S, 700f);
                    float v = MathF.Max(G(cv), 5f);
                    var (here, ahead, needed) = keeper.Curves(route, pose.S, v);
                    bool brakes = needed <= -keeper.CurveBraking && ahead < set;
                    float target = MathF.Min(set, here);
                    total++; if (target < set - 0.5f || brakes) limited++;
                    Console.WriteLine(FormattableString.Invariant($"t {G(ct),6:0.0} eng {f[ce]} v {G(cv) * 3.6f,5:0} old target {f[cg],6}  new: here {MathF.Min(here, 99) * 3.6f,5:0} ahead {MathF.Min(ahead, 99) * 3.6f,5:0} needs {needed,5:0.00} m/s2{(brakes ? "  BRAKE" : "")}  curvature {route.CurvatureAt(pose.S, 8f),8:0.0000}"));
                }
                Console.WriteLine($"{limited} of {total} seconds below the set speed or braking for a curve");
                return 0;
            }
            case "ls": return Ls(Path.Combine(gameDir, args[1]), args.Length > 2 ? args[2] : "");
            case "lots-census": return LotsCensus(gameDir);
            default: Console.WriteLine($"unknown command {args[0]}"); return 2;
        }
    }

    /// <summary>Walks every directory listing; each child must resolve through the path hash. Proves the reader + CityHash.</summary>
    private static int VerifyArchive(string path)
    {
        using var a = new HashFsArchive(path);
        Console.WriteLine($"{Path.GetFileName(path)}: {a.EntryCount} entries, salt {a.Salt}");
        int dirs = 0, files = 0, missing = 0;
        var byExt = new SortedDictionary<string, int>();
        var queue = new Queue<string>();
        queue.Enqueue("");
        if (a.ListDirectory("") == null) { Console.WriteLine("FAIL: root directory not found (hash of \"\")"); return 1; }
        while (queue.Count > 0)
        {
            string dir = queue.Dequeue();
            var listing = a.ListDirectory(dir);
            if (listing == null) { missing++; Console.WriteLine($"  missing dir: {dir}"); continue; }
            dirs++;
            foreach (var d in listing.Value.Dirs) queue.Enqueue(dir.Length == 0 ? d : $"{dir}/{d}");
            foreach (var f in listing.Value.Files)
            {
                string full = dir.Length == 0 ? f : $"{dir}/{f}";
                if (!a.Exists(full)) { missing++; if (missing < 10) Console.WriteLine($"  missing file: {full}"); }
                files++;
                string ext = Path.GetExtension(f);
                byExt[ext] = byExt.GetValueOrDefault(ext) + 1;
            }
        }
        Console.WriteLine($"walked {dirs} dirs, {files} files, {missing} unresolved; entries accounted for: {dirs + files}/{a.EntryCount}");
        Console.WriteLine(string.Join("  ", byExt.Select(kv => $"{kv.Key}:{kv.Value}")));
        return missing == 0 && dirs + files == a.EntryCount ? 0 : 1;
    }

    private static int Ls(string archive, string dir)
    {
        using var a = new HashFsArchive(archive);
        var l = a.ListDirectory(dir);
        if (l == null) { Console.WriteLine("not found"); return 1; }
        foreach (var d in l.Value.Dirs) Console.WriteLine($"[{d}]");
        foreach (var f in l.Value.Files) Console.WriteLine(f);
        return 0;
    }

    private static int LotsCensus(string gameDir)
    {
        var map = new TruckPilot.Map.GameMap();
        map.LoadGame(gameDir);
        using var defs = new TruckPilot.Map.Defs.GameDefs(gameDir);
        Console.WriteLine($"MapAreas: {map.MapAreas.Count}");
        foreach (var g in map.MapAreas.GroupBy(a => a.ColorIndex).OrderBy(g => g.Key))
            Console.WriteLine($"  color={g.Key}: {g.Count()} (outline={g.Count(x => x.DrawOutline)}, over={g.Count(x => x.DrawOver)}, secret={g.Count(x => x.Secret)})");
        foreach (var g in map.MapAreas.GroupBy(a => a.Flags).OrderByDescending(g => g.Count()).Take(8))
            Console.WriteLine($"  flags=0x{g.Key:X8}: {g.Count()}");

        int zeroCurve = 0, zeroCurveWithMp = 0, curveWithPoly = 0, totalPolyPts = 0;
        var colBytes = new Dictionary<byte, int>();
        var samples = new List<string>();
        foreach (var pf in map.Prefabs)
        {
            var d = defs.Descriptor(pf.Model);
            if (d == null) continue;
            bool hasPoly = d.MapPoints.Any(m => m.IsPolygon);
            if (d.Curves.Length == 0)
            {
                zeroCurve++;
                if (d.MapPoints.Length > 0) zeroCurveWithMp++;
            }
            else if (hasPoly) curveWithPoly++;
            foreach (var mp in d.MapPoints)
            {
                if (!mp.IsPolygon) continue;
                totalPolyPts++;
                byte cb = (byte)((mp.VisualFlags >> 16) & 0xFF);
                colBytes[cb] = colBytes.GetValueOrDefault(cb) + 1;
            }
            if (samples.Count < 12 && defs.PrefabDescriptorPaths.TryGetValue(pf.Model, out var path)
                && (path.Contains("dealer", StringComparison.OrdinalIgnoreCase)
                    || path.Contains("parking", StringComparison.OrdinalIgnoreCase)
                    || path.Contains("service", StringComparison.OrdinalIgnoreCase)
                    || path.Contains("garage", StringComparison.OrdinalIgnoreCase))
                && pf.NodeUids.Length > 0 && map.Nodes.TryGetValue(pf.NodeUids[0], out var mn))
            {
                samples.Add($"{path} curves={d.Curves.Length} mps={d.MapPoints.Length} at ({mn.Position.X:0.0}, {mn.Position.Y:0.0}, {mn.Position.Z:0.0})");
            }
        }
        Console.WriteLine($"Prefabs zeroCurve={zeroCurve} (withMapPoints={zeroCurveWithMp}), curveWithPoly={curveWithPoly}, polyPts={totalPolyPts}");
        Console.WriteLine("Poly color bytes: " + string.Join(", ", colBytes.OrderByDescending(kv => kv.Value).Take(12).Select(kv => $"0x{kv.Key:X2}:{kv.Value}")));
        var cwpPaths = map.Prefabs
            .Where(pf => defs.Descriptor(pf.Model) is { Curves.Length: > 0 } d && d.MapPoints.Any(m => m.IsPolygon))
            .GroupBy(pf => defs.PrefabDescriptorPaths.GetValueOrDefault(pf.Model, "?"))
            .OrderByDescending(g => g.Count())
            .Take(12);
        Console.WriteLine("Top curveWithPoly prefabs:");
        foreach (var g in cwpPaths) Console.WriteLine($"  {g.Count(),3}x {g.Key}");
        Console.WriteLine("Sample dealer/parking/service/garage prefabs:");
        foreach (var s in samples) Console.WriteLine("  " + s);
        Console.WriteLine("Sample color=0/1 MapAreas:");
        foreach (var a in map.MapAreas.Where(a => a.ColorIndex <= 1 && a.NodeUids.Length >= 3).Take(6))
        {
            var mn = map.Nodes[a.NodeUids[0]];
            Console.WriteLine($"  uid={a.Uid} color={a.ColorIndex} flags=0x{a.Flags:X} pts={a.NodeUids.Length} at ({mn.Position.X:0.0}, {mn.Position.Y:0.0}, {mn.Position.Z:0.0})");
        }
        return 0;
    }
}
