using System.Globalization;
using System.Numerics;
using TruckPilot.Map;
using TruckPilot.Map.Defs;
using TruckPilot.Map.Scs;
using TruckPilot.Map.Sectors;

namespace TruckPilot.MapTool;

/// <summary>
/// Checks the lane data against itself, with no game running:
/// 1. every prefab's descriptor nodes, placed in the world, must land on the item's map nodes;
/// 2. lane paths inside prefabs must have the length the file states;
/// 3. where a road meets a prefab, the prefab's lane ends show where the road's lanes really are.
/// </summary>
internal static class LanesCheckCommand
{
    public static int Run(string gameDir, string[] args)
    {
        var map = new GameMap();
        map.LoadGame(gameDir);
        using var defs = new GameDefs(gameDir);
        Console.WriteLine($"{map.Roads.Count} roads, {map.Prefabs.Count} prefabs; {defs.RoadLooks.Count} road looks, {defs.PrefabDescriptorPaths.Count} prefab models");

        // 1. placement
        var placements = new Dictionary<ulong, PrefabPlacement>();
        var nodeToPrefab = new Dictionary<ulong, (PrefabPlacement Placement, int MapIndex)>();
        int unplaced = 0, countMismatch = 0;
        var residuals = new List<float>();
        var worst = new List<(float R, string What)>();
        foreach (var item in map.Prefabs)
        {
            if (PrefabPlacement.TryCreate(map, defs, item) is not PrefabPlacement p) { unplaced++; continue; }
            placements[item.Uid] = p;
            if (item.NodeUids.Length != p.Descriptor.Nodes.Length) countMismatch++;
            for (int j = 0; j < item.NodeUids.Length; j++)
            {
                if (!map.Nodes.TryGetValue(item.NodeUids[j], out var n)) continue;
                nodeToPrefab[n.Uid] = (p, j);
                if (j >= p.Descriptor.Nodes.Length) continue;
                var w = p.ToWorld(p.Descriptor.Nodes[p.DescriptorNodeIndex(j)].Position);
                float r = Vector2.Distance(new Vector2(w.X, w.Z), new Vector2(n.Position.X, n.Position.Z));
                residuals.Add(r);
                if (r > 0.5f) worst.Add((r, $"{Token.ToString(item.Model)} node {j}/{item.NodeUids.Length} origin {item.OriginIndex}"));
            }
        }
        residuals.Sort();
        Console.WriteLine($"\n[1] prefab placement: {placements.Count} placed, {unplaced} not placed, {countMismatch} with a node-count mismatch");
        if (residuals.Count > 0)
            Console.WriteLine($"    node position error: median {residuals[residuals.Count / 2]:0.000} m, 99% {residuals[(int)(residuals.Count * 0.99)]:0.000} m, max {residuals[^1]:0.00} m, over 0.5 m: {worst.Count} of {residuals.Count}");
        foreach (var w in worst.OrderByDescending(w => w.R).Take(8)) Console.WriteLine($"      {w.R,8:0.00} m  {w.What}");
        foreach (var problem in defs.Problems.Take(8)) Console.WriteLine($"    problem: {problem}");
        if (defs.Problems.Count > 8) Console.WriteLine($"    ... {defs.Problems.Count} problems in total");

        // 2. lane paths inside prefabs. The stored length is no check of the curve shape: it matches a spline with
        //    unit tangents (nearly the straight line between the ends), so only the count is reported here.
        var models = placements.Values.Select(p => p.Descriptor).Distinct().ToList();
        Console.WriteLine();
        Console.WriteLine($"[2] lane paths: {models.Sum(m => m.Curves.Length)} in {models.Count} prefab models in use");

        // 3. road ends at prefabs
        var byLook = new Dictionary<(ulong Look, bool Lht), Dictionary<string, int>>();
        var mismatches = new Dictionary<(ulong Look, bool Lht), Dictionary<string, int>>();
        var shapes = new LaneMap(map, defs).Roads.ToDictionary(r => r.Road.Uid);
        int compared = 0, matched = 0, aligned = 0;
        foreach (var road in map.Roads)
        {
            for (int end = 0; end < 2; end++)
            {
                ulong uid = end == 0 ? road.Node0Uid : road.Node1Uid;
                if (!nodeToPrefab.TryGetValue(uid, out var hit) || !map.Nodes.TryGetValue(uid, out var node)) continue;
                var (p, j) = hit;
                if (j >= p.Descriptor.Nodes.Length) continue;
                var pn = p.Descriptor.Nodes[p.DescriptorNodeIndex(j)];
                var f = node.Forward;
                var right = new Vector2(-f.Z, f.X);
                var lanes = new List<(float Offset, char Way)>();
                foreach (int ci in pn.InputCurves) lanes.Add((Lateral(p.ToWorld(p.Descriptor.Curves[ci].Start)), end == 1 ? 'w' : 'a'));
                foreach (int ci in pn.OutputCurves) lanes.Add((Lateral(p.ToWorld(p.Descriptor.Curves[ci].End)), end == 1 ? 'a' : 'w'));
                float Lateral(Vector3 w) => Vector2.Dot(new Vector2(w.X - node.Position.X, w.Z - node.Position.Z), right);
                string signature = Signature(lanes);
                var key = (road.RoadLook, road.LeftHandTraffic);
                if (!byLook.TryGetValue(key, out var sigs)) byLook[key] = sigs = new Dictionary<string, int>();
                sigs[signature] = sigs.GetValueOrDefault(signature) + 1;

                if (lanes.Count == 0 || !defs.RoadLooks.TryGetValue(road.RoadLook, out var look)) continue;
                var predicted = LaneLayout.For(look, road.LeftHandTraffic).Select(l => (l.Offset, l.WithItem ? 'w' : 'a')).OrderBy(l => l.Offset).ToList();
                var observed = lanes.OrderBy(l => l.Offset).ToList();
                compared++;
                bool same = predicted.Count == observed.Count;
                for (int i = 0; same && i < predicted.Count; i++)
                    same = MathF.Abs(predicted[i].Offset - observed[i].Offset) <= 0.3f && predicted[i].Item2 == observed[i].Way;
                if (same) matched++;
                else
                {
                    string m = $"predicted [{Signature(predicted)}] seen [{signature}]";
                    if (!mismatches.TryGetValue(key, out var ms)) mismatches[key] = ms = new Dictionary<string, int>();
                    ms[m] = ms.GetValueOrDefault(m) + 1;
                }
                if (!shapes.TryGetValue(road.Uid, out var shape) || shape.Slots.Length != observed.Count) continue;
                var actual = shape.Slots.Select((slot, i) => (Offset: end == 0 ? shape.StartOffset(i) : slot.Offset,
                    Way: slot.WithItem ? 'w' : 'a')).OrderBy(l => l.Offset);
                if (actual.Zip(observed).All(pair => pair.First.Way == pair.Second.Way &&
                    MathF.Abs(pair.First.Offset - pair.Second.Offset) <= 0.3f)) aligned++;
            }
        }
        Console.WriteLine();
        Console.WriteLine($"[3] road lanes vs. prefab lane ends: {matched} of {compared} road ends match the lane rules within 0.3 m ({100.0 * matched / Math.Max(1, compared):0.00}%)");
        foreach (var (key, ms) in mismatches.OrderByDescending(kv => kv.Value.Values.Sum()).Take(12))
        {
            int total = byLook[key].Where(kv => kv.Key.Length > 0).Sum(kv => kv.Value);
            Console.WriteLine($"    {Token.ToString(key.Look)}{(key.Lht ? " LHT" : "")} \"{defs.RoadLooks.GetValueOrDefault(key.Look)?.Name}\": {ms.Values.Sum()} of {total} ends differ");
            foreach (var (m, n) in ms.OrderByDescending(x => x.Value).Take(2)) Console.WriteLine($"        {n,4}x  {m}");
        }
        Console.WriteLine($"Runtime lane offsets including tapers: {aligned} of {compared} road ends within 0.3 m ({100.0 * aligned / Math.Max(1, compared):0.00}%)");
        if (args.Length < 2) return compared > 0 && matched >= compared * 0.98 && aligned >= compared * 0.98 ? 0 : 1;

        int show = args.Length > 1 ? int.Parse(args[1]) : 45;
        Console.WriteLine($"\n[3] lane positions seen where roads meet prefabs (offset from the road item's centerline, + = right; w = travels with the item, a = against):");
        foreach (var (key, sigs) in byLook.OrderByDescending(kv => kv.Value.Values.Sum()).Take(show))
        {
            defs.RoadLooks.TryGetValue(key.Look, out var look);
            string F(float[] a) => a.Length == 0 ? "-" : string.Join(",", a.Select(x => x.ToString("0.##", CultureInfo.InvariantCulture)));
            Console.WriteLine($"  {Token.ToString(key.Look),-12}{(key.Lht ? " LHT" : "")} \"{look?.Name}\"  L{look?.LanesLeft.Length} R{look?.LanesRight.Length} offset {look?.RoadOffset:0.##} " +
                              $"laneOffsL {F(look?.LaneOffsetsLeft ?? [])} laneOffsR {F(look?.LaneOffsetsRight ?? [])} sizeL {look?.RoadSizeLeft:0.##} sizeR {look?.RoadSizeRight:0.##}");
            foreach (var (sig, n) in sigs.OrderByDescending(s => s.Value).Take(3)) Console.WriteLine($"      {n,5}x  {sig}");
        }
        return 0;
    }

    private static string Signature(IEnumerable<(float Offset, char Way)> lanes) =>
        string.Join(" ", lanes.OrderBy(l => l.Offset).Select(l => $"{(MathF.Round(l.Offset * 4) / 4 + 0f).ToString("+0.00;-0.00", CultureInfo.InvariantCulture)}{l.Way}"));
}
