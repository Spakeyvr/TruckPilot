using System.Numerics;
using TruckPilot.Map.Scs;
using TruckPilot.Map.Sectors;

namespace TruckPilot.Map;

/// <summary>
/// The lanes as a road graph for route planning: which lanes continue which (the same rule lane keeping uses), and
/// for road lanes the lane next to them on either side going the same way. Building it takes a few seconds for the
/// whole map, so it is made once and shared.
/// </summary>
public sealed class LaneGraph
{
    /// <summary>Time a lane change costs in a route: a little, so routes do not weave between lanes for nothing.</summary>
    public const float LaneChangeSeconds = 4f;

    public readonly LaneMap Map;
    public readonly int[][] Next, Prev;
    /// <summary>The lane to the left / right in the direction of travel (same road, same direction), or -1.</summary>
    public readonly int[] Left, Right;
    /// <summary>Seconds to drive the lane, and its length in meters.</summary>
    public readonly float[] Cost, Length;

    public LaneGraph(LaneMap map)
    {
        Map = map;
        int n = map.Lanes.Count;
        Next = new int[n][]; Prev = new int[n][];
        Left = new int[n]; Right = new int[n];
        Cost = new float[n]; Length = new float[n];
        Array.Fill(Left, -1); Array.Fill(Right, -1);
        var prev = new List<int>[n];
        var buffer = new List<int>(8);
        for (int i = 0; i < n; i++)
        {
            var lane = map.Lanes[i];
            float len = 0;
            for (int k = 1; k < lane.Points.Length; k++) len += Vector2.Distance(lane.Points[k - 1], lane.Points[k]);
            Length[i] = len;
            Cost[i] = len / Speed(lane, len);
            if (lane.Drivable && lane.Road != null)
            {
                Left[i] = map.AdjacentLane(lane, -1)?.Index ?? -1;
                Right[i] = map.AdjacentLane(lane, 1)?.Index ?? -1;
            }
            buffer.Clear();
            if (lane.Drivable && lane.Points.Length >= 2) foreach (var c in Successors(map, lane)) buffer.Add(c.Index);
            Next[i] = buffer.Count == 0 ? [] : buffer.ToArray();
            foreach (int s in Next[i]) (prev[s] ??= new List<int>(2)).Add(i);
        }
        for (int i = 0; i < n; i++) Prev[i] = prev[i]?.ToArray() ?? [];
    }

    /// <summary>The lanes that continue <paramref name="lane"/>: start where it ends, at the same height, pointing the same way.</summary>
    public static IEnumerable<Lane> Successors(LaneMap map, Lane lane)
    {
        var end = lane.Points[^1];
        var endDir = Vector2.Normalize(end - lane.Points[^2]);
        float endHeight = lane.Heights[^1];
        foreach (var c in map.LanesNear(end.X, end.Y, 2f))
        {
            if (ReferenceEquals(c, lane) || !c.Drivable || c.Points.Length < 2) continue;
            if (Vector2.Distance(c.Points[0], end) > 0.75f || MathF.Abs(c.Heights[0] - endHeight) > 3f) continue;
            if (Vector2.Dot(Vector2.Normalize(c.Points[1] - c.Points[0]), endDir) < 0.85f) continue;
            yield return c;
        }
    }

    /// <summary>
    /// The speed a truck can be expected to drive on a lane (m/s), for travel times: from the lane type on roads,
    /// from how sharply the path turns in junctions.
    /// </summary>
    private static float Speed(Lane lane, float length)
    {
        if (lane.Road != null)
        {
            string t = lane.Slot.Type;
            if (t.Contains("motorway")) return 24f;
            if (t.Contains("expressway")) return 21f;
            if (t.Contains("city")) return 12f;
            if (t.Contains("slow")) return 7f;
            if (t.Contains("local")) return 17f;
            return 15f;
        }
        if (lane.Points.Length < 2 || length < 1f) return 15f;
        // Sum incremental segment turn angles so >180 deg loops (cloverleafs) do not wrap in Acos.
        float turn = 0;
        Vector2 prevDir = default;
        bool hasPrev = false;
        for (int k = 0; k + 1 < lane.Points.Length; k++)
        {
            var seg = lane.Points[k + 1] - lane.Points[k];
            float sl = seg.Length();
            if (sl < 1e-3f) continue;
            var dir = seg / sl;
            if (hasPrev) turn += MathF.Acos(Math.Clamp(Vector2.Dot(prevDir, dir), -1, 1));
            prevDir = dir;
            hasPrev = true;
        }
        if (turn < 0.05f) return 20f;
        float radius = length / turn;
        return Math.Clamp(MathF.Sqrt(2.5f * radius), 5f, 22f);
    }

    /// <summary>How far along <paramref name="lane"/> a point is, meters from its start.</summary>
    public static float Along(Lane lane, Vector2 p)
    {
        float best = float.MaxValue, at = 0, s = 0;
        var pts = lane.Points;
        for (int i = 0; i + 1 < pts.Length; i++)
        {
            var ab = pts[i + 1] - pts[i];
            float len = ab.Length();
            if (len < 1e-4f) continue;
            float t = Math.Clamp(Vector2.Dot(p - pts[i], ab) / (len * len), 0, 1);
            float d = Vector2.DistanceSquared(p, pts[i] + ab * t);
            if (d < best) { best = d; at = s + t * len; }
            s += len;
        }
        return at;
    }
}

/// <summary>Where navigation ends: either a company depot or a general GPS point.</summary>
public sealed record Destination(string Company, string City, Vector2 Position, int[] TargetLanes, bool IsDepot = true);

/// <summary>How a lane's best way to the destination begins.</summary>
public enum Via : byte { None, Follow, Left, Right }

/// <summary>What the route asks of the truck from where it is now.</summary>
/// <param name="LaneChange">Lanes to move: negative = to the left, positive = to the right, 0 = stay.</param>
/// <param name="Deadline">Meters from the truck to the last place where that lane change can happen.</param>
/// <param name="ChangeHere">The lane change can be done on the road the truck is on now (it may only be possible further on, e.g. on the exit ramp after a fork).</param>
/// <param name="ToGoMeters">Meters to the destination along the route.</param>
/// <param name="Maneuver">The next point where the route leaves the straight-on way ("Exit right", "Turn left", ...), or null.</param>
/// <param name="ManeuverIn">Meters to that point.</param>
public readonly record struct NavAdvice(bool OnRoute, int LaneChange, float Deadline, float ToGoMeters, float ToGoSeconds, string? Maneuver, float ManeuverIn, bool ChangeHere = false);

/// <summary>
/// The fastest way from every lane of the map to one destination: a backwards Dijkstra from the depot's entrance
/// over the lane graph (travel times, lane changes cost a few seconds). Because every lane gets its time to go,
/// a missed exit or a detour by the driver needs no new planning: the route from wherever the truck is follows
/// from the same table.
/// </summary>
public sealed class RoutePlan
{
    /// <summary>A lane change is asked for only when staying in the lane costs at least this much more time.</summary>
    public const float LaneChangeWorth = 20f;
    /// <summary>
    /// With less road than this left after the current piece on which the change could still be made, a lane change
    /// is made even if the route moves back later.
    /// </summary>
    public const float UrgentRoom = 250f;

    public readonly LaneGraph Graph;
    public readonly Destination Destination;
    public readonly float[] ToGo;          // seconds from the lane's start to the destination
    public readonly Via[] How;
    public readonly int[] Step;            // the lane the best way continues on (successor or neighbor)
    private readonly bool[] _target;

    public RoutePlan(LaneGraph graph, Destination destination)
    {
        Graph = graph;
        Destination = destination;
        int n = graph.Cost.Length;
        ToGo = new float[n]; How = new Via[n]; Step = new int[n]; _target = new bool[n];
        Array.Fill(ToGo, float.PositiveInfinity); Array.Fill(Step, -1);
        var queue = new PriorityQueue<int, float>();
        foreach (int t in destination.TargetLanes) { _target[t] = true; ToGo[t] = graph.Cost[t]; queue.Enqueue(t, ToGo[t]); }
        while (queue.TryDequeue(out int l, out float g))
        {
            if (g > ToGo[l]) continue;
            foreach (int p in graph.Prev[l])
            {
                float c = graph.Cost[p] + g;
                if (c < ToGo[p]) { ToGo[p] = c; How[p] = Via.Follow; Step[p] = l; queue.Enqueue(p, c); }
            }
            // A lane next to this one can change into it.
            int fromLeft = graph.Left[l], fromRight = graph.Right[l];
            if (fromLeft >= 0 && graph.Right[fromLeft] == l) Relax(fromLeft, Via.Right);
            if (fromRight >= 0 && graph.Left[fromRight] == l) Relax(fromRight, Via.Left);
            void Relax(int k, Via via)
            {
                float c = LaneGraph.LaneChangeSeconds + g;
                if (c < ToGo[k]) { ToGo[k] = c; How[k] = via; Step[k] = l; queue.Enqueue(k, c); }
            }
        }
    }

    public bool Reachable(Lane lane) => float.IsFinite(ToGo[lane.Index]);

    /// <summary>Motorway or expressway lane: where Navigate on Autopilot changes lanes by itself (in towns it asks the driver).</summary>
    public static bool IsHighway(Lane lane) => lane.Road is { IsHighway: true } &&
        (lane.Slot.Type.Contains("motorway", StringComparison.OrdinalIgnoreCase) ||
         lane.Slot.Type.Contains("expressway", StringComparison.OrdinalIgnoreCase));

    // A city road can use an expressway lane template. A junction touching a
    // local street is not a motorway interchange, even when entered from a ramp.
    public static bool AllowsNavigation(LaneMap map, Lane lane) => lane.Road != null ? IsHighway(lane)
        : lane.Prefab is { Semaphores: 0 } p && map.VisualOf(p) is
            { IsHighway: true, IsDepotOrYard: false, IsRoundabout: false };

    // The keeper extends hundreds of metres ahead. Check each link, including
    // the outgoing lane, before letting GPS override the straight-on passage.
    public Lane? MotorwaySuccessor(Lane lane)
    {
        if (!AllowsNavigation(Graph.Map, lane)) return null;
        var next = BestSuccessor(lane);
        return next != null && AllowsNavigation(Graph.Map, next) ? next : null;
    }

    // A widening can be encoded as two curves out of the same lane. Keep
    // steering on the through curve until the lane keeper accepts the change.
    public Lane? MotorwayContinuation(Lane lane)
    {
        var next = MotorwaySuccessor(lane);
        return next != null && Crossing(lane, next, entering: false) is { } exit ? exit.Through : next;
    }

    // Only paths ending in adjacent lanes on the SAME road are a lane change.
    // A curved slip road, a dedicated exit and a true fork are just lane keeping.
    public (Lane Through, Lane Target, int Direction, float Length)? Crossing(Lane common, Lane branch, bool entering)
    {
        var options = entering ? Graph.Prev[common.Index] : Graph.Next[common.Index];
        if (options.Length < 2 || branch.Prefab == null || !AllowsNavigation(Graph.Map, common)) return null;
        var (road, length) = RoadBeyond(branch, entering);
        if (road == null || !IsHighway(road)) return null;
        var tangent = Vector2.Normalize(entering ? common.Points[1] - common.Points[0] : common.Points[^1] - common.Points[^2]);
        float Shift(Lane lane)
        {
            var delta = lane.Points[^1] - lane.Points[0];
            return MathF.Abs(tangent.X * delta.Y - tangent.Y * delta.X);
        }
        foreach (int i in options)
        {
            var other = Graph.Map.Lanes[i];
            if (other == branch || other.Prefab != branch.Prefab || Shift(other) + road.Width * 0.5f >= Shift(branch)) continue;
            var (neighbor, throughLength) = RoadBeyond(other, entering);
            if (neighbor == null || neighbor.Road != road.Road || !IsHighway(neighbor)) continue;
            var source = entering ? road : neighbor;
            var target = entering ? neighbor : road;
            int side = Graph.Left[source.Index] == target.Index ? -1 : Graph.Right[source.Index] == target.Index ? 1 : 0;
            if (side != 0) return (other, target, side, entering ? length : throughLength);
        }
        return null;
    }

    private (Lane? Road, float Length) RoadBeyond(Lane lane, bool backwards)
    {
        float length = 0;
        for (int i = 0; i < 32; i++)
        {
            if (lane.Road != null) return (lane, length);
            if (!AllowsNavigation(Graph.Map, lane)) break;
            length += Graph.Length[lane.Index];
            var links = backwards ? Graph.Prev[lane.Index] : Graph.Next[lane.Index];
            if (links.Length != 1) break;
            lane = Graph.Map.Lanes[links[0]];
        }
        return (null, 0);
    }

    // A collector alongside the motorway can rejoin it for almost the same
    // travel time. Don't leave the main carriageway just to merge back into it.
    private int ThroughLane(Lane lane)
    {
        if (lane.Slot.Count < 2 || !IsHighway(lane) || Graph.Next[lane.Index].Length != 1) return 0;
        var next = Graph.Map.Lanes[Graph.Next[lane.Index][0]];
        if (next.Prefab == null || RoadBeyond(next, false).Road is not { Slot.Count: 1 } ramp || !IsHighway(ramp)) return 0;
        int side = lane.Slot.Number == 1 ? 1 : -1;
        int adjacent = side < 0 ? Graph.Left[lane.Index] : Graph.Right[lane.Index];
        if (adjacent < 0 || !float.IsFinite(ToGo[adjacent]) || Graph.Next[adjacent].Length != 1) return 0;
        var parallel = Graph.Map.Lanes[Graph.Next[adjacent][0]];
        if (parallel.Prefab != next.Prefab || RoadBeyond(parallel, false).Road is not { Slot.Count: > 1 } main || !IsHighway(main)) return 0;
        var visited = new HashSet<int>();
        for (int i = ramp.Index; i >= 0 && visited.Count < 64 && How[i] == Via.Follow; i = Step[i])
        {
            if (!AllowsNavigation(Graph.Map, Graph.Map.Lanes[i]) || !visited.Add(i)) break;
        }
        int cur = main.Index;
        for (int i = 0; i < 64 && cur >= 0; i++)
        {
            if (visited.Contains(cur)) return side;
            if (How[cur] != Via.Follow || !AllowsNavigation(Graph.Map, Graph.Map.Lanes[cur])) break;
            cur = Step[cur];
        }
        return 0;
    }

    public bool IsTarget(Lane lane) => _target[lane.Index];

    /// <summary>The successor of a lane that is best for the route (no lane change), or null if none leads there.</summary>
    public Lane? BestSuccessor(Lane lane)
    {
        int best = BestNext(lane.Index);
        return best < 0 ? null : Graph.Map.Lanes[best];
    }

    private int BestNext(int i)
    {
        int best = -1; float bestG = float.PositiveInfinity;
        foreach (int s in Graph.Next[i]) if (ToGo[s] < bestG) { bestG = ToGo[s]; best = s; }
        return best;
    }

    /// <summary>
    /// What to do from a point <paramref name="along"/> meters into <paramref name="lane"/>: walks the way ahead,
    /// staying in lane, to the first place where staying would cost real time (an exit or a turn that only another
    /// lane leads to). Lane changes that save only a little are not asked for.
    /// </summary>
    public NavAdvice Advise(Lane lane, float along, float horizon = 5000f)
    {
        if (!float.IsFinite(ToGo[lane.Index])) return new NavAdvice(false, 0, 0, 0, 0, null, 0);
        var w = Walk(lane.Index, along, horizon, stopAtChange: false);
        float remaining = Graph.Length[lane.Index] - along;
        int side = (w.Change == 0 || w.Deadline > remaining) && remaining > 0 && remaining < horizon ? ThroughLane(lane) : 0;
        if (side != 0)
            return new NavAdvice(true, side, remaining, MathF.Max(0, w.Dist), ToGo[lane.Index], w.Maneuver, w.ManeuverIn, true);
        // Changing now is right only if, from the lane next to this one, the route does not ask to come back (it may
        // need the change only further on, e.g. on an exit ramp after a fork, and both lanes lead there equally well).
        bool here = false;
        if (w.Change != 0)
        {
            int nb = w.Change < 0 ? Graph.Left[lane.Index] : Graph.Right[lane.Index];
            if (nb >= 0 && float.IsFinite(ToGo[nb]))
            {
                var after = Walk(nb, along, horizon, stopAtChange: true);
                // (close to the last place the change is made anyway: a left-then-right sequence is real too)
                here = ToGo[nb] + LaneGraph.LaneChangeSeconds <= ToGo[lane.Index] + 2f && (Math.Sign(after.Change) != -Math.Sign(w.Change) || w.Room < UrgentRoom);
            }
        }
        return new NavAdvice(true, w.Change, w.Deadline, MathF.Max(0, w.Dist), ToGo[lane.Index], w.Maneuver, w.ManeuverIn, here);
    }

    private (int Change, float Deadline, float Dist, string? Maneuver, float ManeuverIn, float Room) Walk(int cur, float along, float horizon, bool stopAtChange)
    {
        float dist = -along;
        float roomL = 0, roomR = 0, room = 0; bool first = true;     // road ahead (after this piece) where a change to either side is possible
        int change = 0; float deadline = 0;
        string? maneuver = null; float maneuverIn = 0;
        int guard = 0;
        var visited = new HashSet<int>();
        while (guard++ < 200000 && visited.Add(cur))
        {
            float len = Graph.Length[cur];
            if (_target[cur]) { dist += len; break; }
            if (!first && change == 0) { if (Graph.Left[cur] >= 0) roomL += len; if (Graph.Right[cur] >= 0) roomR += len; }
            first = false;
            int next = BestNext(cur);
            float stay = next >= 0 ? Graph.Cost[cur] + ToGo[next] : float.PositiveInfinity;
            if (How[cur] is Via.Left or Via.Right && stay - ToGo[cur] > LaneChangeWorth)
            {
                if (change == 0 && dist + len < horizon)
                {
                    // the lanes to move, and the last place: the end of this lane (where the ways part)
                    var via = How[cur]; int k = cur; int count = 0;
                    while (k >= 0 && How[k] == via && count < 6) { count++; k = Step[k]; }
                    change = via == Via.Left ? -count : count;
                    deadline = MathF.Max(0, dist + len);
                    room = via == Via.Left ? roomL : roomR;
                    if (stopAtChange) break;
                }
                // carry on along the lane the route really uses
                int k2 = cur;
                while (How[k2] is Via.Left or Via.Right && Step[k2] >= 0) k2 = Step[k2];
                next = How[k2] == Via.Follow ? Step[k2] : BestNext(k2);
                cur = k2;
                len = Graph.Length[cur];
                if (_target[cur]) { dist += len; break; }
            }
            if (next < 0) { dist += len; break; }
            if (stopAtChange && dist > horizon) break;
            if (maneuver == null && !stopAtChange && Graph.Next[cur].Length > 1)
            {
                var m = Describe(cur, next);
                if (m != null) { maneuver = m; maneuverIn = MathF.Max(0, dist + len); }
            }
            dist += len;
            cur = next;
        }
        return (change, deadline, dist, maneuver, maneuverIn, room);
    }

    /// <summary>Words for leaving the straight-on way at the end of lane <paramref name="from"/>, or null if the route goes straight on.</summary>
    private string? Describe(int from, int chosen)
    {
        var lanes = Graph.Map.Lanes;
        var a = lanes[from];
        static Vector2 SafeDir(Lane l)
        {
            if (l.Points.Length < 2) return new Vector2(0, -1);
            var v = l.Points[^1] - l.Points[^2];
            return v.LengthSquared() > 1e-8f ? Vector2.Normalize(v) : new Vector2(0, -1);
        }
        var dir = SafeDir(a);
        float Heading(Lane l) { var d = SafeDir(l); return MathF.Atan2(dir.X * d.Y - dir.Y * d.X, Vector2.Dot(dir, d)); }
        // A right turn can start with several nearly parallel splines. Measure
        // the chosen passage to its exit, not just the first few metres.
        var branch = lanes[chosen];
        int end = chosen;
        if (branch.Prefab != null)
        {
            for (int i = 0; i < 32; i++)
            {
                int next = BestNext(end);
                if (next < 0 || lanes[next].Prefab != branch.Prefab) break;
                end = next;
            }
        }
        float turn = Heading(lanes[end]);                 // positive = right (y south)
        string side = turn > 0 ? "right" : "left";
        bool highway = AllowsNavigation(Graph.Map, a) && AllowsNavigation(Graph.Map, branch);
        if (!highway && MathF.Abs(turn) >= 0.84f) return $"Turn {side}";
        int straight = Graph.Next[from].MinBy(s => MathF.Abs(Heading(lanes[s])));
        if (straight == chosen) return null;
        if (highway) return $"Exit {side}";
        return $"Keep {side}";
    }

    /// <summary>
    /// The depot of a company in a city: the lanes that lead into its prefab (they end at one of its nodes), and
    /// any lane paths of the prefab itself.
    /// </summary>
    public static Destination? Find(LaneGraph graph, string company, string city)
    {
        var map = graph.Map;
        ulong c, t;
        try { c = Token.FromString(company); t = Token.FromString(city); } catch (ArgumentException) { return null; }
        var targets = new HashSet<int>();
        var where = Vector2.Zero; int found = 0;
        foreach (var item in map.Source.Companies)
        {
            if (item.Company != c || item.City != t) continue;
            if (map.Source.Nodes.TryGetValue(item.NodeUid, out var node)) { where += new Vector2(node.Position.X, node.Position.Z); found++; }
            if (!map.PrefabsByUid.TryGetValue(item.PrefabUid, out var prefab)) continue;
            foreach (var l in map.LanesOf(prefab)) if (l.Drivable) targets.Add(l.Index);
            foreach (ulong nu in prefab.NodeUids)
            {
                if (!map.Source.Nodes.TryGetValue(nu, out var pn)) continue;
                var np = new Vector2(pn.Position.X, pn.Position.Z);
                foreach (var l in map.LanesNear(np.X, np.Y, 3f))
                    if (l.Drivable && l.Prefab != prefab && Vector2.Distance(l.Points[^1], np) < 8f && MathF.Abs(l.Heights[^1] - pn.Position.Y) < 3f)
                        targets.Add(l.Index);
            }
        }
        if (found == 0) return null;
        if (targets.Count == 0)
        {
            // Many depot prefabs are not joined to the road network by their nodes: then the destination is the road
            // in front of the depot, the through lanes passing closest to its entrance.
            foreach (var item in map.Source.Companies)
            {
                if (item.Company != c || item.City != t) continue;
                var spots = new List<Vector3>();
                if (map.Source.Nodes.TryGetValue(item.NodeUid, out var cn)) spots.Add(cn.Position);
                if (map.PrefabsByUid.TryGetValue(item.PrefabUid, out var pf))
                    foreach (ulong nu in pf.NodeUids) if (map.Source.Nodes.TryGetValue(nu, out var pn)) spots.Add(pn.Position);
                foreach (var spot in spots)
                {
                    var sp = new Vector2(spot.X, spot.Z);
                    var near = new List<(int Lane, float D)>();
                    foreach (var l in map.LanesNear(sp.X, sp.Y, 120f))
                    {
                        if (!l.Drivable || graph.Next[l.Index].Length == 0 || graph.Prev[l.Index].Length == 0) continue;
                        float d = float.MaxValue, hAtClosest = l.Heights[0];
                        for (int k = 0; k + 1 < l.Points.Length; k++)
                        {
                            var ab = l.Points[k + 1] - l.Points[k]; float len2 = ab.LengthSquared(); if (len2 < 1e-6f) continue;
                            float u = Math.Clamp(Vector2.Dot(sp - l.Points[k], ab) / len2, 0, 1);
                            float dk = Vector2.Distance(sp, l.Points[k] + ab * u);
                            if (dk < d) { d = dk; hAtClosest = l.Heights[k] + (l.Heights[k + 1] - l.Heights[k]) * u; }
                        }
                        if (d < 120f && MathF.Abs(hAtClosest - spot.Y) < 8f) near.Add((l.Index, d));
                    }
                    if (near.Count == 0) continue;
                    float best = near.Min(x => x.D);
                    foreach (var (ln, d) in near) if (d < best + 12f) targets.Add(ln);
                }
            }
            if (targets.Count == 0) return null;
            // every lane of that road going the same way counts (arriving in the "wrong" lane is still arriving)
            foreach (int ln in targets.ToArray())
            {
                for (int k = graph.Left[ln]; k >= 0 && targets.Add(k); k = graph.Left[k]) { }
                for (int k = graph.Right[ln]; k >= 0 && targets.Add(k); k = graph.Right[k]) { }
            }
        }
        return new Destination(company, city, where / found, targets.ToArray());
    }

    /// <summary>
    /// Resolves any ETS2 map node (from the in-game GPS navigator — custom waypoint, pickup company before
    /// attaching a trailer, gas station, garage, or job destination) into a <see cref="Destination"/>.
    /// If the node belongs to a company depot, reuses that company's depot entrance lanes and identity.
    /// </summary>
    public static Destination? FindAtNode(LaneGraph graph, ulong nodeUid, Vector3 fallbackPos, string fallbackLabel = "GPS destination")
    {
        var map = graph.Map;
        // 1. Check whether this node belongs directly to a company depot (either its company node or one of its prefab's nodes).
        foreach (var item in map.Source.Companies)
        {
            bool hit = item.NodeUid == nodeUid;
            if (!hit && map.PrefabsByUid.TryGetValue(item.PrefabUid, out var pf))
                hit = Array.IndexOf(pf.NodeUids, nodeUid) >= 0;
            if (hit)
            {
                var depot = Find(graph, Token.ToString(item.Company), Token.ToString(item.City));
                if (depot != null) return depot;
            }
        }

        // 2. General map node or world point: find the drivable lanes touching this node or passing closest to it.
        Vector3 spot = map.Source.Nodes.TryGetValue(nodeUid, out var node) ? node.Position : fallbackPos;
        var sp = new Vector2(spot.X, spot.Z);
        var targets = new HashSet<int>();

        // If the node is part of a prefab (service, fuel station, garage, rest stop, toll, intersection), include its lanes first.
        if (node != null)
        {
            foreach (ulong itemUid in (ReadOnlySpan<ulong>)[node.BackwardItemUid, node.ForwardItemUid])
            {
                if (itemUid != 0 && map.PrefabsByUid.TryGetValue(itemUid, out var pf))
                {
                    foreach (var l in map.LanesOf(pf))
                        if (l.Drivable && graph.Prev[l.Index].Length > 0) targets.Add(l.Index);
                }
            }
        }

        // Otherwise pick the closest drivable lanes passing near the pin (first tight 25 m, widening to 140 m for off-road pins).
        if (targets.Count == 0)
        {
            foreach (float radius in (ReadOnlySpan<float>)[25f, 140f])
            {
                var near = new List<(int Lane, float D)>();
                foreach (var l in map.LanesNear(sp.X, sp.Y, radius))
                {
                    if (!l.Drivable || graph.Prev[l.Index].Length == 0) continue;
                    float d = float.MaxValue, hAtClosest = l.Heights[0];
                    for (int k = 0; k + 1 < l.Points.Length; k++)
                    {
                        var ab = l.Points[k + 1] - l.Points[k];
                        float len2 = ab.LengthSquared();
                        if (len2 < 1e-6f) continue;
                        float u = Math.Clamp(Vector2.Dot(sp - l.Points[k], ab) / len2, 0, 1);
                        float dk = Vector2.Distance(sp, l.Points[k] + ab * u);
                        if (dk < d) { d = dk; hAtClosest = l.Heights[k] + (l.Heights[k + 1] - l.Heights[k]) * u; }
                    }
                    if (d < radius && MathF.Abs(hAtClosest - spot.Y) < 8f) near.Add((l.Index, d));
                }
                if (near.Count == 0) continue;
                float best = near.Min(x => x.D);
                float margin = radius <= 30f ? 8f : 14f;
                foreach (var (ln, d) in near) if (d <= best + margin) targets.Add(ln);
                break;
            }
        }

        if (targets.Count == 0) return null;
        foreach (int ln in targets.ToArray())
        {
            for (int k = graph.Left[ln]; k >= 0 && targets.Add(k); k = graph.Left[k]) { }
            for (int k = graph.Right[ln]; k >= 0 && targets.Add(k); k = graph.Right[k]) { }
        }

        // Try to label with the nearest city within 2 km if no company matched.
        string city = "";
        float bestCityDist = 2000f;
        foreach (var c in map.Source.Companies)
        {
            if (!map.Source.Nodes.TryGetValue(c.NodeUid, out var cn)) continue;
            float d = Vector2.Distance(sp, new Vector2(cn.Position.X, cn.Position.Z));
            if (d < bestCityDist) { bestCityDist = d; city = Token.ToString(c.City); }
        }
        return new Destination(fallbackLabel, city, sp, targets.ToArray(), IsDepot: false);
    }

    /// <summary>Fallback for special-transport jobs that have a destination city but no company id.</summary>
    public static Destination? FindCity(LaneGraph graph, string city)
    {
        var map = graph.Map;
        ulong t;
        try { t = Token.FromString(city); } catch (ArgumentException) { return null; }
        var targets = new HashSet<int>();
        var where = Vector2.Zero; int found = 0;
        foreach (var item in map.Source.Companies)
        {
            if (item.City != t) continue;
            var d = Find(graph, Token.ToString(item.Company), city);
            if (d == null) continue;
            where += d.Position; found++;
            foreach (int ln in d.TargetLanes) targets.Add(ln);
        }
        return found > 0 && targets.Count > 0 ? new Destination("", city, where / found, targets.ToArray(), IsDepot: false) : null;
    }
}
