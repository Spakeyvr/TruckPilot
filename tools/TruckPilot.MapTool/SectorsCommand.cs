using TruckPilot.Map;
using TruckPilot.Map.Scs;

namespace TruckPilot.MapTool;

internal static class SectorsCommand
{
    private static readonly Dictionary<int, string> TypeNames = new()
    {
        [1] = "terrain", [2] = "buildings", [3] = "road", [4] = "prefab", [5] = "model", [6] = "company", [7] = "service",
        [8] = "cut plane", [12] = "city", [18] = "map overlay", [19] = "ferry", [22] = "garage", [34] = "trigger",
        [35] = "fuel pump", [36] = "sign", [37] = "bus stop", [38] = "traffic area", [39] = "bezier patch",
        [41] = "trajectory", [42] = "map area", [44] = "curve", [46] = "cutscene", [48] = "visibility area",
    };

    public static int Run(string gameDir)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var map = new GameMap();
        map.LoadArchive(Path.Combine(gameDir, "base_map.scs"));
        Console.WriteLine($"sectors parsed to exact end of file: {map.Sectors.Count}   failed: {map.Failures.Count}   ({sw.ElapsedMilliseconds} ms)");
        foreach (var g in map.Failures.GroupBy(f => System.Text.RegularExpressions.Regex.Match(f.Error, @"previous item was type \d+|unhandled type \d+|runs past|implausible").Value).OrderByDescending(g => g.Count()))
            Console.WriteLine($"  {g.Count()} x [{g.Key}] e.g. {g.First().Error}");

        var counts = new SortedDictionary<int, int>();
        foreach (var s in map.Sectors) foreach (var kv in s.ItemTypeCounts) counts[kv.Key] = counts.GetValueOrDefault(kv.Key) + kv.Value;
        Console.WriteLine("items: " + string.Join(", ", counts.Select(kv => $"{TypeNames.GetValueOrDefault(kv.Key, kv.Key.ToString())} {kv.Value}")));
        Console.WriteLine($"roads {map.Roads.Count}, prefabs {map.Prefabs.Count}, nodes {map.Nodes.Count}");

        // Consistency checks that would fail if field offsets were wrong.
        int roadNodesMissing = map.Roads.Count(r => !map.Nodes.ContainsKey(r.Node0Uid) || !map.Nodes.ContainsKey(r.Node1Uid));
        int prefabNodesMissing = map.Prefabs.Sum(p => p.NodeUids.Count(u => !map.Nodes.ContainsKey(u)));
        int lengthMismatch = 0; double worst = 0;
        foreach (var r in map.Roads)
        {
            if (!map.Nodes.TryGetValue(r.Node0Uid, out var a) || !map.Nodes.TryGetValue(r.Node1Uid, out var b)) continue;
            double len = 0; var prev = a.Position;
            for (int i = 1; i <= 32; i++) { var p = GameMap.RoadPoint(a, b, i / 32f); len += System.Numerics.Vector3.Distance(prev, p); prev = p; }
            double rel = Math.Abs(len - r.Length) / Math.Max(1, r.Length);
            if (rel > 0.02) lengthMismatch++;
            worst = Math.Max(worst, rel);
        }
        Console.WriteLine($"road node references missing: {roadNodesMissing}   prefab node references missing: {prefabNodesMissing}");
        Console.WriteLine($"roads whose spline length differs >2% from the game's cached length: {lengthMismatch} of {map.Roads.Count} (worst {worst:P1})");

        var looks = map.Roads.GroupBy(r => r.RoadLook).OrderByDescending(g => g.Count()).Take(8).Select(g => $"{Token.ToString(g.Key)} x{g.Count()}");
        Console.WriteLine("top road looks: " + string.Join(", ", looks));
        var models = map.Prefabs.GroupBy(p => p.Model).OrderByDescending(g => g.Count()).Take(8).Select(g => $"{Token.ToString(g.Key)} x{g.Count()}");
        Console.WriteLine("top prefab models: " + string.Join(", ", models));
        var xs = map.Nodes.Values.Select(n => n.Position.X); var zs = map.Nodes.Values.Select(n => n.Position.Z);
        Console.WriteLine($"node extent: x {xs.Min():0} .. {xs.Max():0}, z {zs.Min():0} .. {zs.Max():0}");
        return map.Failures.Count == 0 && roadNodesMissing == 0 ? 0 : 1;
    }
}
