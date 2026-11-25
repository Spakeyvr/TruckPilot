using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using TruckPilot.Ipc;
using TruckPilot.Map;
using TruckPilot.Map.Scs;

namespace TruckPilot.MapTool;

/// <summary>
/// Route planning checks.
///   nav &lt;x&gt; &lt;y&gt; &lt;z&gt; &lt;headingUnit&gt; &lt;company&gt; &lt;city&gt;   route from a spot to a depot: length, time, maneuvers, lane advice
///   nav live &lt;company&gt; &lt;city&gt;                        the same from where the truck is in the running game
///   nav-check                                          compares with the game: finds the depots whose route length from the
///                                                      truck matches the game's own navigation distance
/// </summary>
internal static class NavCommand
{
    public static int Run(string gameDir, string[] args)
    {
        var lanes = LiveCommand.LoadLanes(gameDir);
        var sw = Stopwatch.StartNew();
        var graph = new LaneGraph(lanes);
        Console.WriteLine($"graph built in {sw.ElapsedMilliseconds} ms: {graph.Next.Sum(x => x.Length)} links, " +
                          $"{graph.Left.Count(x => x >= 0) + graph.Right.Count(x => x >= 0)} side-by-side links, {lanes.Source.Companies.Count} depots");

        if (args[0] == "nav-depots")
        {
            // every depot: can it be found as a destination? (and why not)
            int ok = 0, bad = 0;
            foreach (var g in lanes.Source.Companies.GroupBy(c => (c.Company, c.City)))
            {
                var d = RoutePlan.Find(graph, Token.ToString(g.Key.Company), Token.ToString(g.Key.City));
                if (d != null) { ok++; continue; }
                bad++;
                foreach (var c in g)
                {
                    bool hasPrefab = lanes.PrefabsByUid.TryGetValue(c.PrefabUid, out var pf);
                    bool hasNode = lanes.Source.Nodes.TryGetValue(c.NodeUid, out var nd);
                    string why = !hasPrefab ? "prefab missing" : $"prefab {Token.ToString(pf!.Model)} with {lanes.LanesOf(pf).Count} paths, {pf.NodeUids.Length} nodes";
                    if (hasPrefab)
                        foreach (ulong nu in pf!.NodeUids)
                            if (lanes.Source.Nodes.TryGetValue(nu, out var pn))
                            {
                                var np = new Vector2(pn.Position.X, pn.Position.Z);
                                float nearest = float.MaxValue;
                                foreach (var l in lanes.LanesNear(np.X, np.Y, 30f)) if (l.Drivable && l.Prefab != pf) nearest = MathF.Min(nearest, Vector2.Distance(l.Points[^1], np));
                                why += FormattableString.Invariant($"; node {pn.Position.X:0},{pn.Position.Z:0}: nearest lane end {nearest:0.0} m");
                            }
                    Console.WriteLine($"  {Token.ToString(g.Key.Company)} {Token.ToString(g.Key.City)}: node {(hasNode ? "ok" : "missing")}, {why}");
                }
            }
            Console.WriteLine($"{ok} depots found, {bad} not");
            return 0;
        }
        if (args[0] == "nav-stats")
        {
            int drivable = 0, noNext = 0, noPrev = 0, roadNoNext = 0, prefabNoNext = 0;
            var near = new int[6];
            for (int i = 0; i < lanes.Lanes.Count; i++)
            {
                var l = lanes.Lanes[i];
                if (!l.Drivable) continue;
                drivable++;
                if (graph.Prev[i].Length == 0) noPrev++;
                if (graph.Next[i].Length > 0) continue;
                noNext++;
                if (l.Road != null) roadNoNext++; else prefabNoNext++;
                // how close is the nearest lane start that points roughly the same way?
                var end = l.Points[^1]; var dir = Vector2.Normalize(end - l.Points[^2]);
                float best = float.MaxValue;
                foreach (var c in lanes.LanesNear(end.X, end.Y, 6f))
                {
                    if (ReferenceEquals(c, l) || !c.Drivable || c.Points.Length < 2) continue;
                    if (Vector2.Dot(Vector2.Normalize(c.Points[1] - c.Points[0]), dir) < 0.7f) continue;
                    best = MathF.Min(best, Vector2.Distance(c.Points[0], end));
                }
                near[best < 1 ? 0 : best < 2 ? 1 : best < 3 ? 2 : best < 5 ? 3 : best < 6 ? 4 : 5]++;
            }
            Console.WriteLine($"{drivable} drivable lanes: {noNext} without a continuation ({roadNoNext} road, {prefabNoNext} junction), {noPrev} without a lane before");
            Console.WriteLine($"  nearest same-way lane start from such ends: <1 m {near[0]}, 1-2 m {near[1]}, 2-3 m {near[2]}, 3-5 m {near[3]}, 5-6 m {near[4]}, none {near[5]}");
            return 0;
        }
        Vector3 pos; float heading; float navDistance = 0;
        int a = 1;
        if (args.Length > 1 && args[1] == "live" || args[0] == "nav-check")
        {
            using var reader = new TelemetryReader();
            if (!reader.TryRead(out var t)) { Console.WriteLine("no telemetry (game not running?)"); return 1; }
            pos = new Vector3((float)t.PosX, (float)t.PosY, (float)t.PosZ); heading = t.Heading; navDistance = t.NavigationDistance;
            Console.WriteLine(FormattableString.Invariant($"truck at {pos.X:0.0} {pos.Y:0.0} {pos.Z:0.0} heading {heading:0.0000}, game navigation distance {navDistance / 1000:0.000} km, time {t.NavigationTime / 60:0.0} min"));
            a = args[0] == "nav-check" ? 1 : 2;
        }
        else
        {
            float F(int i) => float.Parse(args[i], CultureInfo.InvariantCulture);
            pos = new Vector3(F(1), F(2), F(3)); heading = F(4); a = 5;
        }
        float hd = heading * 2 * MathF.PI;
        var fwd = new Vector2(-MathF.Sin(hd), -MathF.Cos(hd));
        if (lanes.Locate(pos.X, pos.Z, fwd, pos.Y) is not { } match) { Console.WriteLine("no lane there"); return 1; }
        float along = LaneGraph.Along(match.Lane, new Vector2(pos.X, pos.Z));

        if (args[0] == "nav-check") return Check(graph, match.Lane, along, navDistance);

        if (args[0] == "nav-lane")
        {
            // nav-lane x y z h company city laneIndex: the way ahead from one lane, lane by lane
            var d = RoutePlan.Find(graph, args[a], args[a + 1])!;
            var p = new RoutePlan(graph, d);
            int cur = int.Parse(args[a + 2]); float dist = 0;
            for (int i = 0; i < 120 && cur >= 0; i++)
            {
                var l = lanes.Lanes[cur];
                string W(int k) => k < 0 ? "-" : $"#{k} {Describe(lanes.Lanes[k])} togo {p.ToGo[k]:0.0}";
                Console.WriteLine(FormattableString.Invariant($"{dist,6:0} m  #{cur} {Describe(l)} len {graph.Length[cur]:0} togo {p.ToGo[cur]:0.0} {p.How[cur]}->#{p.Step[cur]}  L {W(graph.Left[cur])}  R {W(graph.Right[cur])}  next [{string.Join(" ", graph.Next[cur].Select(n => $"#{n}:{p.ToGo[n]:0.0}"))}]"));
                dist += graph.Length[cur];
                int nx = -1; float best = float.PositiveInfinity;
                foreach (int n in graph.Next[cur]) if (p.ToGo[n] < best) { best = p.ToGo[n]; nx = n; }
                if (nx < 0 && graph.Next[cur].Length > 0) nx = graph.Next[cur][^1];
                cur = nx;
            }
            return 0;
        }
        if (args[0] == "nav-sim")
        {
            var d = RoutePlan.Find(graph, args[a], args[a + 1]);
            if (d == null) { Console.WriteLine("no such depot"); return 1; }
            var p = new RoutePlan(graph, d);
            float seconds = args.Length > a + 2 ? float.Parse(args[a + 2], CultureInfo.InvariantCulture) : 7200f;
            var startLane = match.Lane;
            float h0 = heading;
            sw.Restart();
            var r = TruckPilot.Core.LaneKeepSim.Run(lanes, match.Closest, match.Height, h0, 20f, seconds, setSpeed: 85f / 3.6f, plan: p);
            Console.WriteLine(FormattableString.Invariant($"simulated {r.Seconds / 60:0.0} min, {r.Meters / 1000:0.00} km in {sw.ElapsedMilliseconds} ms: {(r.Arrived ? "ARRIVED" : "did not arrive: " + r.Ended)}; off route {r.SecondsOffRoute:0} s, max offset {r.MaxOffset:0.00} m, speeds {r.MinSpeed * 3.6f:0}-{r.MaxSpeed * 3.6f:0} km/h"));
            foreach (var e in r.RouteEvents) Console.WriteLine("  " + e);
            foreach (var e in r.LaneChanges) Console.WriteLine("  lane change: " + e);
            Console.WriteLine(FormattableString.Invariant($"end at {r.EndPosition.X:0} {r.EndPosition.Y:0}, depot at {d.Position.X:0} {d.Position.Y:0}"));
            return r.Arrived ? 0 : 1;
        }

        var dest = RoutePlan.Find(graph, args[a], args[a + 1]);
        if (dest == null)
        {
            Console.WriteLine($"no depot of {args[a]} in {args[a + 1]}; some there are:");
            var pairs = lanes.Source.Companies.Select(c => (Company: Token.ToString(c.Company), City: Token.ToString(c.City))).Distinct().ToList();
            foreach (var p in pairs.Where(p => p.City == args[a + 1] || p.Company == args[a]).Concat(pairs.Take(20)).Take(30)) Console.WriteLine($"  {p.Company} {p.City}");
            Console.WriteLine($"  ({pairs.Count} company/city pairs, {pairs.Select(p => p.City).Distinct().Count()} cities)");
            return 1;
        }
        sw.Restart();
        var plan = new RoutePlan(graph, dest);
        Console.WriteLine($"plan to {dest.Company} in {dest.City} ({dest.TargetLanes.Length} entrance lanes, at {dest.Position.X:0} {dest.Position.Y:0}) in {sw.ElapsedMilliseconds} ms, " +
                          $"{plan.ToGo.Count(float.IsFinite)} of {plan.ToGo.Length} lanes can get there");
        {
            // where are the lanes that cannot get there? (by 20 km squares)
            var cells = new Dictionary<(int, int), (int Ok, int Bad)>();
            for (int i = 0; i < lanes.Lanes.Count; i++)
            {
                var l = lanes.Lanes[i]; if (!l.Drivable) continue;
                var key = ((int)MathF.Floor(l.Points[0].X / 20000), (int)MathF.Floor(l.Points[0].Y / 20000));
                var c = cells.GetValueOrDefault(key);
                cells[key] = float.IsFinite(plan.ToGo[i]) ? (c.Ok + 1, c.Bad) : (c.Ok, c.Bad + 1);
            }
            var kinds = new Dictionary<string, (int Ok, int Bad)>();
            for (int i = 0; i < lanes.Lanes.Count; i++)
            {
                var l = lanes.Lanes[i]; if (!l.Drivable) continue;
                var p0 = l.Points[0]; if (p0.X < -20000 || p0.X > 40000 || p0.Y < -20000 || p0.Y > 40000) continue;
                string k = l.Road != null ? $"road with={l.Slot.WithItem} {(l.Road.Road.LeftHandTraffic ? "LHT" : "")} {(l.Slot.Type.Contains("motorway") ? "motorway" : "other")}" : "junction";
                var c = kinds.GetValueOrDefault(k);
                kinds[k] = float.IsFinite(plan.ToGo[i]) ? (c.Ok + 1, c.Bad) : (c.Ok, c.Bad + 1);
            }
            foreach (var kv in kinds) Console.WriteLine($"  kind {kv.Key,-36}: {kv.Value.Ok,6} can, {kv.Value.Bad,6} cannot");
            foreach (var kv in cells.OrderBy(k => k.Key.Item2).ThenBy(k => k.Key.Item1).Where(_ => false))
                Console.WriteLine($"  square {kv.Key.Item1,3} {kv.Key.Item2,3}: {kv.Value.Ok,6} can, {kv.Value.Bad,6} cannot");
        }
        var advice = plan.Advise(match.Lane, along, 1e7f);
        Console.WriteLine(FormattableString.Invariant($"from here: {advice.ToGoMeters / 1000:0.000} km, {advice.ToGoSeconds / 60:0.0} min (on route {advice.OnRoute}); lane change {advice.LaneChange} within {advice.Deadline:0} m; next: {advice.Maneuver} in {advice.ManeuverIn:0} m"));
        // the maneuvers along the whole way
        Walk(plan, match.Lane, along);
        return 0;
    }

    private static void Walk(RoutePlan plan, Lane start, float along)
    {
        var g = plan.Graph; var lanes = g.Map.Lanes;
        int cur = start.Index; float dist = -along; int lines = 0;
        for (int guard = 0; guard < 200000 && cur >= 0; guard++)
        {
            if (plan.IsTarget(lanes[cur])) { Console.WriteLine(FormattableString.Invariant($"{(dist + g.Length[cur]) / 1000,8:0.00} km  arrive")); break; }
            var via = plan.How[cur];
            if (via is Via.Left or Via.Right)
            {
                if (lines++ < 60) Console.WriteLine(FormattableString.Invariant($"{dist / 1000,8:0.00} km  lane change {via.ToString().ToLowerInvariant()} ({Describe(lanes[cur])})"));
                cur = plan.Step[cur]; continue;
            }
            int next = plan.Step[cur];
            if (next >= 0 && g.Next[cur].Length > 1 && lines < 60)
            {
                var adv = plan.Advise(lanes[cur], g.Length[cur] - 1f, 50f);
                if (adv.Maneuver != null && adv.ManeuverIn < 5f) { Console.WriteLine(FormattableString.Invariant($"{(dist + g.Length[cur]) / 1000,8:0.00} km  {adv.Maneuver} -> {Describe(lanes[next])}")); lines++; }
            }
            dist += g.Length[cur];
            cur = next;
        }
    }

    private static string Describe(Lane l) => l.Road is RoadShape r ? $"{r.Look?.Token} {l.Slot.Type.Replace("traffic_lane.", "")} lane {l.Slot.Number + 1}/{l.Slot.Count}" : $"junction {Token.ToString(l.Prefab!.Model)}";

    /// <summary>
    /// Forward search from the truck over the lane graph (fastest by time, as planned), then every depot whose
    /// route distance is within 1.5% of the game's navigation distance. If the job's depot is among them, routes
    /// agree with the game's navigation.
    /// </summary>
    private static int Check(LaneGraph g, Lane start, float along, float navDistance)
    {
        if (navDistance <= 0) { Console.WriteLine("the game shows no route (no job or GPS destination)"); return 1; }
        int n = g.Cost.Length;
        var time = new float[n]; var dist = new float[n];
        Array.Fill(time, float.PositiveInfinity);
        var q = new PriorityQueue<int, float>();
        time[start.Index] = 0; dist[start.Index] = -along; q.Enqueue(start.Index, 0);
        while (q.TryDequeue(out int l, out float tl))
        {
            if (tl > time[l]) continue;
            foreach (int s in g.Next[l]) Relax(s, tl + g.Cost[l], dist[l] + g.Length[l]);
            if (g.Left[l] >= 0) Relax(g.Left[l], tl + LaneGraph.LaneChangeSeconds, dist[l]);
            if (g.Right[l] >= 0) Relax(g.Right[l], tl + LaneGraph.LaneChangeSeconds, dist[l]);
            void Relax(int k, float t, float d) { if (t < time[k]) { time[k] = t; dist[k] = d; q.Enqueue(k, t); } }
        }
        var seen = new HashSet<(ulong, ulong)>();
        var rows = new List<(float Diff, string Text)>();
        foreach (var c in g.Map.Source.Companies)
        {
            if (!seen.Add((c.Company, c.City))) continue;
            var dest = RoutePlan.Find(g, Token.ToString(c.Company), Token.ToString(c.City));
            if (dest == null) continue;
            float best = float.PositiveInfinity, bestT = 0;
            foreach (int t in dest.TargetLanes) if (time[t] < float.PositiveInfinity && (best == float.PositiveInfinity || time[t] < bestT)) { bestT = time[t]; best = dist[t] + g.Length[t]; }
            if (float.IsFinite(best)) rows.Add((MathF.Abs(best - navDistance) / navDistance, FormattableString.Invariant($"{Token.ToString(c.Company)} in {Token.ToString(c.City)}: {best / 1000:0.000} km, {bestT / 60:0.0} min")));
        }
        rows.Sort((x, y) => x.Diff.CompareTo(y.Diff));
        Console.WriteLine($"{rows.Count} depots reachable; closest to the game's {navDistance / 1000:0.000} km:");
        foreach (var r in rows.Take(8)) Console.WriteLine(FormattableString.Invariant($"  {r.Diff * 100,5:0.00}%  {r.Text}"));
        return 0;
    }
}
