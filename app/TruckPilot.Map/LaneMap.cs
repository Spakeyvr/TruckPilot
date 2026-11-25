using System.Numerics;
using TruckPilot.Map.Defs;
using TruckPilot.Map.Sectors;

namespace TruckPilot.Map;

/// <summary>A road item's centerline with its cross-section. Horizontal plane: x = east, y = south.</summary>
public sealed class RoadShape
{
    public required RoadItem Road;
    public RoadLook? Look;
    public RoadLaneSlot[] Slots = [];
    public required Vector2[] Points;
    public required Vector2[] Normals;     // unit vector to the right of the item's direction at each point
    public required float[] Heights;       // world Y at each point
    public Vector2 Min, Max;

    /// <summary>The centerline moved sideways (positive = right of the item's direction).</summary>
    public Vector2[] Offset(float lateral)
    {
        var result = new Vector2[Points.Length];
        for (int i = 0; i < result.Length; i++) result[i] = Points[i] + Normals[i] * lateral;
        return result;
    }
}

/// <summary>One drivable path: a lane of a road item, or a lane path through a prefab. Points run in the direction of travel.</summary>
public sealed class Lane
{
    public required Vector2[] Points;
    public required float[] Heights;
    public Vector2 Min, Max;
    public bool Drivable = true;

    public RoadShape? Road;                // set for road lanes
    public RoadLaneSlot Slot;
    public PrefabItem? Prefab;             // set for prefab lane paths
    public int CurveIndex = -1;
    /// <summary>Position in <see cref="LaneMap.Lanes"/>.</summary>
    public int Index;
}

/// <param name="SignedOffset">Meters from the lane center; positive = the position is to the right, seen in the lane's direction of travel.</param>
/// <param name="Direction">Unit vector of the lane's direction of travel at the closest point.</param>
public readonly record struct LaneMatch(Lane Lane, float Distance, float SignedOffset, Vector2 Closest, Vector2 Direction, float Height);

/// <summary>Every lane of the map as a polyline, with a grid index: what's near a point, and which lane a vehicle is in.</summary>
public sealed class LaneMap
{
    private const float Cell = 200f;
    private readonly Dictionary<(int, int), List<Lane>> _laneCells = new();
    private readonly Dictionary<(int, int), List<RoadShape>> _roadCells = new();
    public readonly List<RoadShape> Roads = new();
    public readonly List<Lane> Lanes = new();
    public int PrefabsWithoutLanes;
    /// <summary>The map the lanes were made from (nodes, companies).</summary>
    public readonly GameMap Source;
    public readonly Dictionary<ulong, PrefabItem> PrefabsByUid = new();

    public LaneMap(GameMap map, GameDefs defs, float metersPerPoint = 5f)
    {
        Source = map;
        foreach (var p in map.Prefabs) PrefabsByUid[p.Uid] = p;
        var layouts = new Dictionary<(ulong, bool), RoadLaneSlot[]>();
        foreach (var road in map.Roads)
        {
            if (!map.Nodes.TryGetValue(road.Node0Uid, out var a) || !map.Nodes.TryGetValue(road.Node1Uid, out var b)) continue;
            int segments = Math.Clamp((int)MathF.Ceiling(road.Length / metersPerPoint), 2, 200);
            var pts = new Vector2[segments + 1];
            var normals = new Vector2[segments + 1];
            var hs = new float[segments + 1];
            for (int i = 0; i <= segments; i++)
            {
                float t = i / (float)segments;
                var p = GameMap.RoadPoint(a, b, t);
                var d = GameMap.RoadTangent(a, b, t);
                var dir = new Vector2(d.X, d.Z);
                dir = dir.LengthSquared() > 1e-9f ? Vector2.Normalize(dir) : new Vector2(a.Forward.X, a.Forward.Z);
                pts[i] = new Vector2(p.X, p.Z);
                normals[i] = new Vector2(-dir.Y, dir.X);
                hs[i] = p.Y;
            }
            defs.RoadLooks.TryGetValue(road.RoadLook, out var look);
            var key = (road.RoadLook, road.LeftHandTraffic);
            if (!layouts.TryGetValue(key, out var slots)) layouts[key] = slots = look != null ? LaneLayout.For(look, road.LeftHandTraffic) : [];
            var shape = new RoadShape { Road = road, Look = look, Slots = slots, Points = pts, Normals = normals, Heights = hs };
            (shape.Min, shape.Max) = Bounds(pts);
            float reach = slots.Length > 0 ? slots.Max(s => MathF.Abs(s.Offset)) + LaneLayout.LaneWidth : LaneLayout.LaneWidth;
            Roads.Add(shape);
            AddToGrid(_roadCells, shape, shape.Min - new Vector2(reach), shape.Max + new Vector2(reach));

            foreach (var slot in slots)
            {
                var lanePts = shape.Offset(slot.Offset);
                var laneHs = hs;
                if (!slot.WithItem) { Array.Reverse(lanePts); laneHs = hs.Reverse().ToArray(); }
                AddLane(new Lane { Points = lanePts, Heights = laneHs, Road = shape, Slot = slot, Drivable = slot.Drivable });
            }
        }

        foreach (var item in map.Prefabs)
        {
            if (PrefabPlacement.TryCreate(map, defs, item) is not PrefabPlacement p || p.Descriptor.Curves.Length == 0) { PrefabsWithoutLanes++; continue; }
            for (int ci = 0; ci < p.Descriptor.Curves.Length; ci++)
            {
                var c = p.Descriptor.Curves[ci];
                bool straight = Vector3.Dot(c.StartDirection, c.EndDirection) > 0.9999f;
                int segments = straight ? 1 : Math.Clamp((int)MathF.Ceiling(c.Length / 2.5f), 4, 48);
                var pts = new Vector2[segments + 1];
                var hs = new float[segments + 1];
                for (int i = 0; i <= segments; i++)
                {
                    var w = p.ToWorld(c.Point(i / (float)segments));
                    pts[i] = new Vector2(w.X, w.Z);
                    hs[i] = w.Y;
                }
                AddLane(new Lane { Points = pts, Heights = hs, Prefab = item, CurveIndex = ci });
            }
        }
    }

    private void AddLane(Lane lane)
    {
        (lane.Min, lane.Max) = Bounds(lane.Points);
        lane.Index = Lanes.Count;
        Lanes.Add(lane);
        AddToGrid(_laneCells, lane, lane.Min, lane.Max);
        if (lane.Prefab != null)
        {
            if (!_prefabLanes.TryGetValue(lane.Prefab, out var list)) _prefabLanes[lane.Prefab] = list = new List<Lane>();
            list.Add(lane);
        }
    }

    private readonly Dictionary<PrefabItem, List<Lane>> _prefabLanes = new(ReferenceEqualityComparer.Instance);

    /// <summary>All lane paths of one junction piece.</summary>
    public IReadOnlyList<Lane> LanesOf(PrefabItem prefab) => _prefabLanes.TryGetValue(prefab, out var list) ? list : [];

    private static (Vector2 Min, Vector2 Max) Bounds(Vector2[] pts)
    {
        var min = new Vector2(float.MaxValue);
        var max = new Vector2(float.MinValue);
        foreach (var p in pts) { min = Vector2.Min(min, p); max = Vector2.Max(max, p); }
        return (min, max);
    }

    private static int CellOf(float v) => (int)MathF.Floor(v / Cell);

    private static void AddToGrid<T>(Dictionary<(int, int), List<T>> grid, T item, Vector2 min, Vector2 max)
    {
        for (int cx = CellOf(min.X); cx <= CellOf(max.X); cx++)
            for (int cy = CellOf(min.Y); cy <= CellOf(max.Y); cy++)
            {
                if (!grid.TryGetValue((cx, cy), out var list)) grid[(cx, cy)] = list = new List<T>();
                list.Add(item);
            }
    }

    private static IEnumerable<T> Near<T>(Dictionary<(int, int), List<T>> grid, float x, float z, float radius) where T : class
    {
        int x0 = CellOf(x - radius), x1 = CellOf(x + radius), y0 = CellOf(z - radius), y1 = CellOf(z + radius);
        if (x0 == x1 && y0 == y1)
        {
            if (grid.TryGetValue((x0, y0), out var only)) foreach (var s in only) yield return s;
            yield break;
        }
        var seen = new HashSet<T>(ReferenceEqualityComparer.Instance);
        for (int cx = x0; cx <= x1; cx++)
            for (int cy = y0; cy <= y1; cy++)
                if (grid.TryGetValue((cx, cy), out var list))
                    foreach (var s in list)
                        if (seen.Add(s)) yield return s;
    }

    /// <summary>Road items whose grid cells touch the square of the given radius around a point.</summary>
    public IEnumerable<RoadShape> RoadsNear(float x, float z, float radius) => Near(_roadCells, x, z, radius);

    /// <summary>Lanes whose grid cells touch the square of the given radius around a point.</summary>
    public IEnumerable<Lane> LanesNear(float x, float z, float radius) => Near(_laneCells, x, z, radius);

    /// <summary>
    /// The lane a vehicle is in: the closest drivable lane center within <paramref name="radius"/>.
    /// If a heading is given (unit vector, same plane as the points), lanes running more than 60 degrees away
    /// from it are only used when nothing else is in reach. If a height is given, lanes more than
    /// <paramref name="maxHeightDiff"/> above or below it are ignored (bridges over other roads).
    /// </summary>
    public LaneMatch? Locate(float x, float z, Vector2? heading = null, float? height = null, float radius = 12f, float maxHeightDiff = 6f)
    {
        var p = new Vector2(x, z);
        LaneMatch? best = null, bestAnyHeading = null;
        foreach (var lane in LanesNear(x, z, radius))
        {
            if (!lane.Drivable) continue;
            if (x < lane.Min.X - radius || x > lane.Max.X + radius || z < lane.Min.Y - radius || z > lane.Max.Y + radius) continue;
            var pts = lane.Points;
            for (int i = 0; i < pts.Length - 1; i++)
            {
                var ab = pts[i + 1] - pts[i];
                float len2 = ab.LengthSquared();
                if (len2 < 1e-6f) continue;
                float t = Math.Clamp(Vector2.Dot(p - pts[i], ab) / len2, 0, 1);
                var c = pts[i] + ab * t;
                float d = Vector2.Distance(p, c);
                if (d > radius) continue;
                float h = lane.Heights[i] + (lane.Heights[i + 1] - lane.Heights[i]) * t;
                if (height is float hh && MathF.Abs(h - hh) > maxHeightDiff) continue;
                var dir = ab / MathF.Sqrt(len2);
                // 2D cross product with y = south: positive means p is to the right of the direction of travel.
                float cross = dir.X * (p.Y - c.Y) - dir.Y * (p.X - c.X);
                var m = new LaneMatch(lane, d, cross >= 0 ? d : -d, c, dir, h);
                if (bestAnyHeading == null || d < bestAnyHeading.Value.Distance) bestAnyHeading = m;
                if (heading is Vector2 hd && Vector2.Dot(hd, dir) >= 0.5f && (best == null || d < best.Value.Distance)) best = m;
            }
        }
        return best ?? bestAnyHeading;
    }
}
