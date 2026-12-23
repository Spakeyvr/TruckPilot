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
    internal int FirstLaneIndex; // LaneMap adds one lane per slot, in slot order.
    /// <summary>Per-slot lateral offset at Node0 (t = 0) when smoothly tapering from a connected road with a different
    /// median/lane offset (e.g. motorway tunnel portals); null when constant along the road item.</summary>
    public float[]? StartOffsets;
    public required Vector2[] Points;
    public required Vector2[] Normals;     // unit vector to the right of the item's direction at each point
    public required float[] Heights;       // world Y at each point
    public Vector2 Min, Max;
    public bool HasLaneLines = true;
    /// <summary>True for actual unpaved surfaces (dirt, gravel, cobble, mud, sand, quarry); false for paved asphalt even if unmarked.</summary>
    public bool IsUnpaved;
    /// <summary>True when this road item carries motorway or expressway lanes.</summary>
    public bool IsHighway;
    /// <summary>Per-slot lane-line confidence matching <see cref="Slots"/>.</summary>
    public bool[] SlotHasLaneLines = [];

    public bool SlotMarked(int slotIndex) => slotIndex >= 0 && slotIndex < SlotHasLaneLines.Length ? SlotHasLaneLines[slotIndex] : HasLaneLines;

    public float StartOffset(int slotIndex) => StartOffsets != null ? StartOffsets[slotIndex] : Slots[slotIndex].Offset;

    /// <summary>The centerline moved sideways (positive = right of the item's direction).</summary>
    public Vector2[] Offset(float lateral) => Offset(lateral, lateral);

    /// <summary>
    /// The centerline moved sideways, smoothly interpolating from <paramref name="startLateral"/> at Node0 (t = 0)
    /// to <paramref name="endLateral"/> at Node1 (t = 1) with cubic smoothstep (3t² - 2t³), matching how ETS2
    /// blends road_offset transitions between connected road segments.
    /// </summary>
    public Vector2[] Offset(float startLateral, float endLateral)
    {
        var result = new Vector2[Points.Length];
        float delta = endLateral - startLateral;
        if (MathF.Abs(delta) < 1e-4f || Points.Length < 2)
        {
            for (int i = 0; i < result.Length; i++) result[i] = Points[i] + Normals[i] * endLateral;
            return result;
        }
        int last = Points.Length - 1;
        for (int i = 0; i <= last; i++)
        {
            float t = i / (float)last;
            float s = t * t * (3f - 2f * t);
            result[i] = Points[i] + Normals[i] * (startLateral + delta * s);
        }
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
    /// <summary>False on unmarked / dirt / no-lines roads (low visual confidence: cannot engage here, keeps driving if already engaged).</summary>
    public bool HasLaneLines = true;

    public RoadShape? Road;                // set for road lanes
    public RoadLaneSlot Slot;
    public PrefabItem? Prefab;             // set for prefab lane paths
    public int CurveIndex = -1;
    /// <summary>Position in <see cref="LaneMap.Lanes"/>.</summary>
    public int Index;
    /// <summary>Effective lane width in meters (prefab lanes always use standard <see cref="LaneLayout.LaneWidth"/>).</summary>
    public float Width => Road != null && Slot.Width > 0.5f ? Slot.Width : LaneLayout.LaneWidth;
}

/// <param name="SignedOffset">Meters from the lane center; positive = the position is to the right, seen in the lane's direction of travel.</param>
/// <param name="Direction">Unit vector of the lane's direction of travel at the closest point.</param>
public readonly record struct LaneMatch(Lane Lane, float Distance, float SignedOffset, Vector2 Closest, Vector2 Direction, float Height);

/// <summary>A paved parking lot / yard / plaza polygon, or a raised building / grass cutout inside a lot.</summary>
public sealed class PaveArea
{
    public required Vector2[] Points;
    public required float[] Heights;
    public Vector2 Min, Max;
    public float MinHeight, MaxHeight;
    public MapAreaKind Kind;
    public bool IsUnpaved;
    public bool DrawOver;
    public PrefabItem? Prefab;
    public ulong MapAreaUid;
}

/// <summary>Every lane of the map as a polyline, with a grid index: what's near a point, and which lane a vehicle is in.</summary>
public sealed class LaneMap
{
    private const float Cell = 200f;
    private readonly Dictionary<(int, int), List<Lane>> _laneCells = new();
    private readonly Dictionary<(int, int), List<RoadShape>> _roadCells = new();
    private readonly Dictionary<(int, int), List<PaveArea>> _areaCells = new();
    public readonly List<RoadShape> Roads = new();
    public readonly List<Lane> Lanes = new();
    public readonly List<PaveArea> Areas = new();
    public int PrefabsWithoutLanes;
    /// <summary>The map the lanes were made from (nodes, companies).</summary>
    public readonly GameMap Source;
    public readonly Dictionary<ulong, PrefabItem> PrefabsByUid = new();

    public LaneMap(GameMap map, GameDefs defs, float metersPerPoint = 5f)
    {
        Source = map;
        foreach (var p in map.Prefabs) PrefabsByUid[p.Uid] = p;
        var layouts = new Dictionary<(ulong, bool), RoadLaneSlot[]>();
        RoadLaneSlot[] LayoutFor(RoadItem r, out RoadLook? lk)
        {
            defs.RoadLooks.TryGetValue(r.RoadLook, out lk);
            var key = (r.RoadLook, r.LeftHandTraffic);
            if (!layouts.TryGetValue(key, out var sl)) layouts[key] = sl = lk != null ? LaneLayout.For(lk, r.LeftHandTraffic) : [];
            return sl;
        }
        var roadByUid = new Dictionary<ulong, RoadItem>(map.Roads.Count);
        foreach (var r in map.Roads) roadByUid[r.Uid] = r;

        float[]? StartOffsetsFor(RoadItem road, RoadLaneSlot[] slots, MapNode node0)
        {
            if (slots.Length == 0) return null;
            ulong prevUid = node0.BackwardItemUid == road.Uid ? node0.ForwardItemUid : node0.BackwardItemUid;
            if (prevUid == 0 || prevUid == road.Uid || !roadByUid.TryGetValue(prevUid, out var prev)) return null;
            if (prev.Node1Uid != road.Node0Uid || prev.LeftHandTraffic != road.LeftHandTraffic) return null;
            var prevSlots = LayoutFor(prev, out _);
            if (prevSlots.Length == 0) return null;

            static int[] SideIndices(RoadLaneSlot[] sl, bool withItem) => Enumerable.Range(0, sl.Length)
                .Where(i => sl[i].Drivable && sl[i].WithItem == withItem)
                .OrderBy(i => MathF.Abs(sl[i].Offset))
                .ThenBy(i => sl[i].Offset)
                .ToArray();

            var rWith = SideIndices(slots, true); var pWith = SideIndices(prevSlots, true);
            var rAg = SideIndices(slots, false); var pAg = SideIndices(prevSlots, false);
            if (rWith.Length != pWith.Length || rAg.Length != pAg.Length) return null;

            float[]? start = null;
            void MapSide(int[] rIdx, int[] pIdx)
            {
                for (int k = 0; k < rIdx.Length; k++)
                {
                    float from = prevSlots[pIdx[k]].Offset;
                    if (MathF.Abs(from - slots[rIdx[k]].Offset) > 0.05f)
                    {
                        if (start == null)
                        {
                            start = new float[slots.Length];
                            for (int j = 0; j < slots.Length; j++) start[j] = slots[j].Offset;
                        }
                        start[rIdx[k]] = from;
                    }
                }
            }
            MapSide(rWith, pWith);
            MapSide(rAg, pAg);
            return start;
        }

        // Some one-way exits (especially UK ramps) have different lane offsets at
        // each junction. Use only a single unambiguous, direction-matched port.
        float PortOffset(MapNode node, ulong nodeUid, bool atEnd, float nominal)
        {
            if (!PrefabsByUid.TryGetValue(node.ForwardItemUid, out var item) &&
                !PrefabsByUid.TryGetValue(node.BackwardItemUid, out item)) return nominal;
            int j = Array.IndexOf(item.NodeUids, nodeUid);
            if (j < 0 || PrefabPlacement.TryCreate(map, defs, item) is not PrefabPlacement p ||
                j >= p.Descriptor.Nodes.Length) return nominal;
            var port = p.Descriptor.Nodes[p.DescriptorNodeIndex(j)];
            var curves = atEnd ? port.InputCurves : port.OutputCurves;
            if (curves.Length != 1 || port.InputCurves.Length + port.OutputCurves.Length != 1 ||
                (uint)curves[0] >= (uint)p.Descriptor.Curves.Length) return nominal;
            var curve = p.Descriptor.Curves[curves[0]];
            var delta = p.ToWorld(atEnd ? curve.Start : curve.End) - node.Position;
            var f = Vector2.Normalize(new Vector2(node.Forward.X, node.Forward.Z));
            float offset = f.X * delta.Z - f.Y * delta.X;
            float shift = MathF.Abs(offset - nominal);
            return shift is > 0.05f and <= 1.5f && MathF.Abs(delta.Y) < 1f &&
                MathF.Abs(f.X * delta.X + f.Y * delta.Z) < 0.3f ? offset : nominal;
        }

        var nodeMarkedRoads = new HashSet<ulong>();
        var nodePavedRoads = new HashSet<ulong>();
        var nodeAnyRoads = new HashSet<ulong>();
        var nodeHighwayRoads = new HashSet<ulong>();
        var nodeLocalRoads = new HashSet<ulong>();
        foreach (var road in map.Roads)
        {
            if (!map.Nodes.TryGetValue(road.Node0Uid, out var a) || !map.Nodes.TryGetValue(road.Node1Uid, out var b)) continue;
            var slots = LayoutFor(road, out var look);
            var startOffsets = StartOffsetsFor(road, slots, a);
            if (slots.Length == 1 && slots[0].Drivable && slots[0].WithItem && road.Length >= 15f)
            {
                float nominal = slots[0].Offset;
                float start = startOffsets?[0] ?? PortOffset(a, road.Node0Uid, false, nominal);
                float end = PortOffset(b, road.Node1Uid, true, nominal);
                if (start != nominal || end != nominal)
                {
                    // Layouts are cached by road look. Keep corrections local to this road.
                    startOffsets = [start];
                    slots = [slots[0] with { Offset = end }];
                }
            }
            int segments = Math.Clamp((int)MathF.Ceiling(road.Length / metersPerPoint), startOffsets != null ? 8 : 2, 200);
            var pts = new Vector2[segments + 1];
            var normals = new Vector2[segments + 1];
            var hs = new float[segments + 1];
            for (int i = 0; i <= segments; i++)
            {
                float t = i / (float)segments;
                var p = GameMap.RoadPoint(a, b, road.Length, t);
                var d = GameMap.RoadTangent(a, b, road.Length, t);
                var dir = new Vector2(d.X, d.Z);
                dir = dir.LengthSquared() > 1e-9f ? Vector2.Normalize(dir) : new Vector2(a.Forward.X, a.Forward.Z);
                pts[i] = new Vector2(p.X, p.Z);
                normals[i] = new Vector2(-dir.Y, dir.X);
                hs[i] = p.Y;
            }
            var slotMarked = new bool[slots.Length];
            bool anyDrivable = false, anyMarked = false, isHighway = false;
            bool cityOrLocalVariant = (look?.Name.Contains("city", StringComparison.OrdinalIgnoreCase) ?? false)
                || VariantIsLocalOrCity(road.RightLanesVariant)
                || VariantIsLocalOrCity(road.LeftLanesVariant);
            for (int si = 0; si < slots.Length; si++)
            {
                bool m = SlotHasLaneLines(road, look, slots[si]);
                slotMarked[si] = m;
                if (slots[si].Drivable)
                {
                    anyDrivable = true;
                    if (m) anyMarked = true;
                    if (!cityOrLocalVariant
                        && (slots[si].Type.Contains("motorway", StringComparison.OrdinalIgnoreCase)
                            || slots[si].Type.Contains("expressway", StringComparison.OrdinalIgnoreCase)))
                        isHighway = true;
                }
            }
            bool roadMarked = anyDrivable ? anyMarked : (look?.HasLaneLines ?? true);
            bool roadUnpaved = RoadIsUnpaved(road, look);
            if (anyDrivable)
            {
                nodeAnyRoads.Add(road.Node0Uid);
                nodeAnyRoads.Add(road.Node1Uid);
                if (anyMarked) { nodeMarkedRoads.Add(road.Node0Uid); nodeMarkedRoads.Add(road.Node1Uid); }
                if (!roadUnpaved) { nodePavedRoads.Add(road.Node0Uid); nodePavedRoads.Add(road.Node1Uid); }
                if (isHighway) { nodeHighwayRoads.Add(road.Node0Uid); nodeHighwayRoads.Add(road.Node1Uid); }
                else { nodeLocalRoads.Add(road.Node0Uid); nodeLocalRoads.Add(road.Node1Uid); }
            }
            var shape = new RoadShape { Road = road, Look = look, Slots = slots, StartOffsets = startOffsets, Points = pts, Normals = normals, Heights = hs, HasLaneLines = roadMarked, IsUnpaved = roadUnpaved, IsHighway = isHighway, SlotHasLaneLines = slotMarked };
            (shape.Min, shape.Max) = Bounds(pts);
            float reach = LaneLayout.LaneWidth;
            for (int i = 0; i < slots.Length; i++)
                reach = MathF.Max(reach, MathF.Max(MathF.Abs(slots[i].Offset), MathF.Abs(shape.StartOffset(i))) + LaneLayout.LaneWidth);
            Roads.Add(shape);
            AddToGrid(_roadCells, shape, shape.Min - new Vector2(reach), shape.Max + new Vector2(reach));

            shape.FirstLaneIndex = Lanes.Count;
            for (int si = 0; si < slots.Length; si++)
            {
                var slot = slots[si];
                var lanePts = shape.Offset(shape.StartOffset(si), slot.Offset);
                var laneHs = hs;
                if (!slot.WithItem) { Array.Reverse(lanePts); laneHs = hs.Reverse().ToArray(); }
                AddLane(new Lane { Points = lanePts, Heights = laneHs, Road = shape, Slot = slot, Drivable = slot.Drivable, HasLaneLines = slotMarked[si] });
            }
        }

        var companyPrefabs = new HashSet<ulong>(map.Companies.Select(c => c.PrefabUid));
        Lane? FindIncomingRoadLane(Vector2 entryPos, float entryHeight, Vector2 entryDir)
        {
            Lane? best = null;
            float bestD2 = 1.4f * 1.4f;
            foreach (var c in LanesNear(entryPos.X, entryPos.Y, 2.5f))
            {
                if (c.Road == null || !c.Drivable || c.Points.Length < 2) continue;
                float d2 = Vector2.DistanceSquared(c.Points[^1], entryPos);
                if (d2 >= bestD2 || MathF.Abs(c.Heights[^1] - entryHeight) > 3f) continue;
                var seg = c.Points[^1] - c.Points[^2];
                if (seg.LengthSquared() < 1e-6f) continue;
                if (Vector2.Dot(Vector2.Normalize(seg), entryDir) < 0.85f) continue;
                bestD2 = d2;
                best = c;
            }
            return best;
        }

        var descPolys = new Dictionary<PrefabDescriptor, (List<PrefabMapPolygon> Polys, bool[] UsedPts)>(ReferenceEqualityComparer.Instance);
        void AddArea(Vector2[] pts, float[] hs, MapAreaKind kind, bool isUnpaved, bool drawOver, PrefabItem? prefab, ulong areaUid)
        {
            if (pts.Length < 3) return;
            var (min, max) = Bounds(pts);
            if ((max.X - min.X) < 0.4f && (max.Y - min.Y) < 0.4f) return;
            float minH = float.MaxValue, maxH = float.MinValue;
            for (int k = 0; k < hs.Length; k++) { minH = MathF.Min(minH, hs[k]); maxH = MathF.Max(maxH, hs[k]); }
            var area = new PaveArea
            {
                Points = pts, Heights = hs, Min = min, Max = max, MinHeight = minH, MaxHeight = maxH,
                Kind = kind, IsUnpaved = isUnpaved, DrawOver = drawOver, Prefab = prefab, MapAreaUid = areaUid,
            };
            Areas.Add(area);
            AddToGrid(_areaCells, area, min, max);
        }

        foreach (var item in map.Prefabs)
        {
            if (PrefabPlacement.TryCreate(map, defs, item) is not PrefabPlacement p) { PrefabsWithoutLanes++; continue; }
            bool prefabUnpaved = PrefabIsUnpaved(item, defs, nodeAnyRoads, nodePavedRoads);

            // Extract paved lot, building, and grass polygons from .ppd MapPoints for ALL prefabs (including
            // curve-less dealers, garages, service shops, rest stops, and parking lots).
            if (!descPolys.TryGetValue(p.Descriptor, out var polyInfo))
            {
                var extracted = p.Descriptor.ExtractPolygons(out var usedPts);
                descPolys[p.Descriptor] = polyInfo = (extracted, usedPts);
            }
            var polyList = polyInfo.Polys;
            var usedInPoly = polyInfo.UsedPts;
            bool hasLotPoly = false;
            for (int k = 0; k < polyList.Count; k++)
                if (polyList[k].Kind == MapAreaKind.Lot) { hasLotPoly = true; break; }

            int firstArea = Areas.Count;
            if (hasLotPoly)
            {
                foreach (var poly in polyList)
                {
                    var wPts = new Vector2[poly.Points.Length];
                    var wHs = new float[poly.Points.Length];
                    for (int k = 0; k < poly.Points.Length; k++)
                    {
                        var w = p.ToWorld(poly.Points[k]);
                        wPts[k] = new Vector2(w.X, w.Z);
                        wHs[k] = w.Y;
                    }
                    AddArea(wPts, wHs, poly.Kind, prefabUnpaved && poly.Kind == MapAreaKind.Lot, poly.DrawOver, item, 0);
                }
            }

            // On curve-less lot prefabs, also emit non-polygon road-width MapPoint connector segments (including RoadSize 0 = one-way).
            if (p.Descriptor.Curves.Length == 0 && p.Descriptor.MapPoints.Length >= 2)
            {
                int polygonEnd = Areas.Count;
                var mps = p.Descriptor.MapPoints;
                for (int mi = 0; mi < mps.Length; mi++)
                {
                    if (usedInPoly[mi]) continue;
                    var a = mps[mi];
                    int rsA = a.RoadSize;
                    if (rsA == 0xD || rsA == 0xF) continue;
                    foreach (int ni in a.Neighbours)
                    {
                        if (ni <= mi || usedInPoly[ni]) continue;
                        var b = mps[ni];
                        int rsB = b.RoadSize;
                        if (rsB == 0xD || rsB == 0xF) continue;
                        var wa = p.ToWorld(a.Position);
                        var wb = p.ToWorld(b.Position);
                        var pa = new Vector2(wa.X, wa.Z);
                        var pb = new Vector2(wb.X, wb.Z);
                        var delta = pb - pa;
                        float len = delta.Length();
                        if (len < 0.5f) continue;
                        var dir = delta / len;
                        var right = new Vector2(-dir.Y, dir.X);
                        float halfW = rsA == 0 ? 2.6f : rsA == 0xE ? 3.8f : Math.Clamp(rsA, 1, 4) * 2.1f;
                        // A route spoke inside a yard does not widen its perimeter.
                        // Retain links that actually leave the lot for the road.
                        bool inside = false;
                        for (int j = firstArea; j < polygonEnd; j++)
                        {
                            var lot = Areas[j];
                            if (lot.Kind != MapAreaKind.Lot) continue;
                            bool Covered(Vector2 q) => PointInPolygon(q, lot.Points) || DistanceSqToPolygonEdges(q, lot.Points) <= halfW * halfW;
                            if (Covered(pa) && Covered(pb) && PointInPolygon((pa + pb) / 2, lot.Points)) { inside = true; break; }
                        }
                        if (inside) continue;
                        var qPts = new[] { pa - right * halfW, pb - right * halfW, pb + right * halfW, pa + right * halfW };
                        var qHs = new[] { wa.Y, wb.Y, wb.Y, wa.Y };
                        AddArea(qPts, qHs, MapAreaKind.Lot, prefabUnpaved, false, item, 0);
                    }
                }
            }

            if (p.Descriptor.Curves.Length == 0) { PrefabsWithoutLanes++; continue; }
            bool prefabMarked = PrefabHasLaneLines(item, defs, companyPrefabs, nodeAnyRoads, nodeMarkedRoads);
            bool prefabDepot = PrefabIsDepotOrYard(item, defs, companyPrefabs);
            bool touchesHw = false, touchesLocal = false;
            var armKinds = new ArmKind[p.Descriptor.Nodes.Length];
            for (int mi = 0; mi < item.NodeUids.Length; mi++)
            {
                ulong nu = item.NodeUids[mi];
                if (nodeHighwayRoads.Contains(nu)) touchesHw = true;
                if (nodeLocalRoads.Contains(nu)) touchesLocal = true;

                int di = p.DescriptorNodeIndex(mi);
                if (di < 0 || di >= armKinds.Length) continue;
                if (!map.Nodes.TryGetValue(nu, out var mn)) { armKinds[di] = ArmKind.DeadEnd; continue; }
                ulong other = mn.ForwardItemUid == item.Uid ? mn.BackwardItemUid : mn.ForwardItemUid;
                if (other == 0) armKinds[di] = ArmKind.DeadEnd;
                else if (roadByUid.ContainsKey(other)) armKinds[di] = ArmKind.Road;
                else if (PrefabsByUid.TryGetValue(other, out var otherPf))
                {
                    bool otherDepot = PrefabIsDepotOrYard(otherPf, defs, companyPrefabs);
                    bool otherHasCurves = defs.Descriptor(otherPf.Model)?.Curves.Length > 0;
                    armKinds[di] = otherDepot || !otherHasCurves ? ArmKind.Driveway : ArmKind.Road;
                }
                else armKinds[di] = ArmKind.Driveway;
            }
            bool prefabHighway = touchesHw && !touchesLocal;
            _prefabVisuals[item] = PrefabVisual.Build(item, p, prefabHighway, prefabDepot, prefabUnpaved, prefabMarked, armKinds, FindIncomingRoadLane);
            for (int ci = 0; ci < p.Descriptor.Curves.Length; ci++)
            {
                var c = p.Descriptor.Curves[ci];
                // Only collapse to 1 segment if BOTH directions align AND the chord is collinear with them
                // (otherwise S-curves / lateral lane-shifts with parallel ends get flattened into diagonal chords).
                var chord = c.End - c.Start;
                float chordLen = chord.Length();
                bool straight = Vector3.Dot(c.StartDirection, c.EndDirection) > 0.9999f
                             && (chordLen < 1e-3f || Vector3.Dot(chord / chordLen, c.StartDirection) > 0.9999f);
                int segments = straight ? 1 : Math.Clamp((int)MathF.Ceiling(MathF.Max(c.Length, chordLen) / 2.5f), 4, 48);
                var pts = new Vector2[segments + 1];
                var hs = new float[segments + 1];
                for (int i = 0; i <= segments; i++)
                {
                    var w = p.ToWorld(c.Point(i / (float)segments));
                    pts[i] = new Vector2(w.X, w.Z);
                    hs[i] = w.Y;
                }
                AddLane(new Lane { Points = pts, Heights = hs, Prefab = item, CurveIndex = ci, HasLaneLines = prefabMarked });
            }
        }

        // Index sector MapArea items (type 42): color 0/1 = paved lots/plazas, color 2/3 = buildings/grass cutouts
        // (buildings and grass cutouts are only kept when they overlap a paved lot so standalone scenery never clutters streets).
        var pendingCutouts = new List<(Vector2[] Pts, float[] Hs, MapAreaKind Kind, bool DrawOver, ulong Uid)>();
        foreach (var ma in map.MapAreas)
        {
            if (ma.NodeUids.Length < 3 || ma.Secret) continue;
            var pts = new Vector2[ma.NodeUids.Length];
            var hs = new float[ma.NodeUids.Length];
            bool ok = true;
            for (int k = 0; k < ma.NodeUids.Length; k++)
            {
                if (!map.Nodes.TryGetValue(ma.NodeUids[k], out var mn)) { ok = false; break; }
                pts[k] = new Vector2(mn.Position.X, mn.Position.Z);
                hs[k] = mn.Position.Y;
            }
            if (!ok) continue;
            if (ma.ColorIndex <= 1)
            {
                AddArea(pts, hs, MapAreaKind.Lot, isUnpaved: false, ma.DrawOver, prefab: null, ma.Uid);
            }
            else if (ma.ColorIndex is 2 or 3)
            {
                pendingCutouts.Add((pts, hs, ma.ColorIndex == 2 ? MapAreaKind.Building : MapAreaKind.Green, ma.DrawOver, ma.Uid));
            }
        }
        foreach (var c in pendingCutouts)
        {
            var (cMin, cMax) = Bounds(c.Pts);
            float cMinH = float.MaxValue, cMaxH = float.MinValue;
            for (int k = 0; k < c.Hs.Length; k++) { cMinH = MathF.Min(cMinH, c.Hs[k]); cMaxH = MathF.Max(cMaxH, c.Hs[k]); }
            var mid = (cMin + cMax) * 0.5f;
            float r = Vector2.Distance(cMin, cMax) * 0.5f + 2f;
            bool overlapsLot = false;
            foreach (var other in AreasNear(mid.X, mid.Y, r))
            {
                if (other.Kind != MapAreaKind.Lot) continue;
                if (other.Max.X < cMin.X || other.Min.X > cMax.X || other.Max.Y < cMin.Y || other.Min.Y > cMax.Y) continue;
                if (other.MaxHeight < cMinH - 4.5f || other.MinHeight > cMaxH + 4.5f) continue;
                overlapsLot = true;
                break;
            }
            if (overlapsLot)
                AddArea(c.Pts, c.Hs, c.Kind, isUnpaved: false, c.DrawOver, prefab: null, c.Uid);
        }
    }

    private static bool LookIsUnpaved(ulong token)
    {
        if (token == 0) return false;
        string s = Scs.Token.ToString(token);
        return s.Contains("dirt", StringComparison.OrdinalIgnoreCase)
            || s.Contains("gravel", StringComparison.OrdinalIgnoreCase)
            || s.Contains("gravl", StringComparison.OrdinalIgnoreCase)
            || s.Contains("mud", StringComparison.OrdinalIgnoreCase)
            || s.Contains("sand", StringComparison.OrdinalIgnoreCase)
            || s.Contains("dust", StringComparison.OrdinalIgnoreCase)
            || s.Contains("cobble", StringComparison.OrdinalIgnoreCase)
            || s.Contains("unpaved", StringComparison.OrdinalIgnoreCase)
            || s.Contains("quarry", StringComparison.OrdinalIgnoreCase);
    }

    private static bool VariantIsUnpavedOrNonRoad(ulong token)
    {
        if (token == 0) return false;
        string s = Scs.Token.ToString(token);
        return s.Contains("no_asphalt", StringComparison.OrdinalIgnoreCase)
            || s.Contains("parking", StringComparison.OrdinalIgnoreCase)
            || s.Contains("dirt", StringComparison.OrdinalIgnoreCase)
            || s.Contains("gravel", StringComparison.OrdinalIgnoreCase)
            || s.Contains("gravl", StringComparison.OrdinalIgnoreCase)
            || s.Contains("mud", StringComparison.OrdinalIgnoreCase)
            || s.Contains("sand", StringComparison.OrdinalIgnoreCase)
            || s.Contains("dust", StringComparison.OrdinalIgnoreCase)
            || s.Contains("cobble", StringComparison.OrdinalIgnoreCase)
            || s.Contains("unmark", StringComparison.OrdinalIgnoreCase);
    }

    private static bool VariantHasNoLines(ulong token)
    {
        if (token == 0) return false;
        string s = Scs.Token.ToString(token);
        return s.Contains("no_line", StringComparison.OrdinalIgnoreCase)
            || s.Contains("no_lane", StringComparison.OrdinalIgnoreCase)
            || s.Contains("noline", StringComparison.OrdinalIgnoreCase)
            || s.Contains("nolane", StringComparison.OrdinalIgnoreCase);
    }

    private static bool TokenIsUnpaved(ulong token)
    {
        if (token == 0) return false;
        string s = Scs.Token.ToString(token);
        return s.Contains("no_asphalt", StringComparison.OrdinalIgnoreCase)
            || s.Contains("dirt", StringComparison.OrdinalIgnoreCase)
            || s.Contains("gravel", StringComparison.OrdinalIgnoreCase)
            || s.Contains("gravl", StringComparison.OrdinalIgnoreCase)
            || s.Contains("mud", StringComparison.OrdinalIgnoreCase)
            || s.Contains("sand", StringComparison.OrdinalIgnoreCase)
            || s.Contains("dust", StringComparison.OrdinalIgnoreCase)
            || s.Contains("cobble", StringComparison.OrdinalIgnoreCase)
            || s.Contains("unpaved", StringComparison.OrdinalIgnoreCase)
            || s.Contains("quarry", StringComparison.OrdinalIgnoreCase);
    }

    private static bool RoadIsUnpaved(RoadItem road, RoadLook? look)
    {
        if (TokenIsUnpaved(road.RightTemplateLook) || TokenIsUnpaved(road.LeftTemplateLook)
            || TokenIsUnpaved(road.RightTemplateVariant) || TokenIsUnpaved(road.LeftTemplateVariant)
            || TokenIsUnpaved(road.RightLanesVariant) || TokenIsUnpaved(road.LeftLanesVariant))
            return true;
        if (look != null)
        {
            string n = look.Name.ToLowerInvariant();
            if (n.Contains("dirt") || n.Contains("gravel") || n.Contains("gravl") || n.Contains("cobble")
                || n.Contains("unpaved") || n.Contains("quarry") || n.Contains("sand") || n.Contains("mud")
                || n.Contains("ground road"))
                return true;
        }
        return false;
    }

    private static bool PrefabIsUnpaved(PrefabItem item, GameDefs defs, HashSet<ulong> nodeAnyRoads, HashSet<ulong> nodePavedRoads)
    {
        if (TokenIsUnpaved(item.Variant)) return true;
        if (defs.PrefabDescriptorPaths.TryGetValue(item.Model, out string? desc))
        {
            string d = desc.ToLowerInvariant();
            if (d.Contains("dirt") || d.Contains("gravel") || d.Contains("quarry") || d.Contains("mud")
                || d.Contains("sand") || d.Contains("unpaved"))
                return true;
        }
        bool touchesRoad = false, touchesPaved = false;
        foreach (ulong nu in item.NodeUids)
        {
            if (nodeAnyRoads.Contains(nu)) touchesRoad = true;
            if (nodePavedRoads.Contains(nu)) { touchesPaved = true; break; }
        }
        return touchesRoad && !touchesPaved;
    }

    private static bool VariantIsLocalOrCity(ulong token)
    {
        if (token == 0) return false;
        string s = Scs.Token.ToString(token);
        return s.Contains("local", StringComparison.OrdinalIgnoreCase)
            || s.Contains("city", StringComparison.OrdinalIgnoreCase);
    }

    private static bool SlotHasLaneLines(RoadItem road, RoadLook? look, RoadLaneSlot slot)
    {
        if (look != null && !look.HasLaneLines) return false;
        if (slot.Type.Contains("slow_road", StringComparison.OrdinalIgnoreCase)) return false;
        bool useLeft = !slot.WithItem && (look?.HasSeparateLeftTemplate ?? false);
        ulong tmplVar = useLeft ? road.LeftTemplateVariant : road.RightTemplateVariant;
        ulong laneVar = useLeft ? road.LeftLanesVariant : road.RightLanesVariant;
        ulong tmplLook = useLeft ? road.LeftTemplateLook : road.RightTemplateLook;
        if (LookIsUnpaved(tmplLook) || VariantIsUnpavedOrNonRoad(tmplVar) || VariantIsUnpavedOrNonRoad(laneVar))
            return false;
        // On multi-lane roads and motorways/expressways (e.g. template28, ger30, ger19), ETS2 mappers use the
        // "no_lines"/"no_lanes" variant so custom painted lane markings can be overlaid on top. Only treat
        // no_lines/no_lanes as unmarked on longer single-lane-per-direction local roads.
        bool isHighway = slot.Type.Contains("motorway", StringComparison.OrdinalIgnoreCase)
                      || slot.Type.Contains("expressway", StringComparison.OrdinalIgnoreCase);
        if (!isHighway && slot.Count <= 1 && road.Length >= 45f
            && (VariantHasNoLines(tmplVar) || VariantHasNoLines(laneVar)))
            return false;
        return true;
    }

    private static bool PrefabHasLaneLines(PrefabItem item, GameDefs defs, HashSet<ulong> companyPrefabs, HashSet<ulong> nodeAnyRoads, HashSet<ulong> nodeMarkedRoads)
    {
        if (companyPrefabs.Contains(item.Uid)) return false;
        if (defs.PrefabDescriptorPaths.TryGetValue(item.Model, out string? desc))
        {
            string d = desc.ToLowerInvariant();
            if (d.Contains("dirt") || d.Contains("gravel") || d.Contains("quarry") || d.Contains("farm")
                || d.Contains("parking") || d.Contains("garage") || d.Contains("depot") || d.Contains("yard")
                || d.Contains("mud") || d.Contains("sand") || d.Contains("unpaved"))
                return false;
        }
        if (VariantIsUnpavedOrNonRoad(item.Variant)) return false;
        // If connected to roads and NONE of those roads have lane lines (e.g. unmarked dirt/invisible road junction), mark as no lines too.
        bool touchesRoad = false, touchesMarked = false;
        foreach (ulong nu in item.NodeUids)
        {
            if (nodeAnyRoads.Contains(nu)) touchesRoad = true;
            if (nodeMarkedRoads.Contains(nu)) { touchesMarked = true; break; }
        }
        if (touchesRoad && !touchesMarked) return false;
        return true;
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

    private static bool PrefabIsDepotOrYard(PrefabItem item, GameDefs defs, HashSet<ulong> companyPrefabs)
    {
        if (companyPrefabs.Contains(item.Uid)) return true;
        if (defs.PrefabDescriptorPaths.TryGetValue(item.Model, out string? desc))
        {
            string d = desc.ToLowerInvariant();
            if (d.Contains("parking") || d.Contains("garage") || d.Contains("depot") || d.Contains("yard")
                || d.Contains("quarry") || d.Contains("farm") || d.Contains("gas") || d.Contains("fuel")
                || d.Contains("service") || d.Contains("toll") || d.Contains("border"))
                return true;
        }
        return false;
    }

    private readonly Dictionary<PrefabItem, List<Lane>> _prefabLanes = new(ReferenceEqualityComparer.Instance);
    private readonly Dictionary<PrefabItem, PrefabVisual> _prefabVisuals = new(ReferenceEqualityComparer.Instance);

    /// <summary>All lane paths of one junction piece.</summary>
    public IReadOnlyList<Lane> LanesOf(PrefabItem prefab) => _prefabLanes.TryGetValue(prefab, out var list) ? list : [];

    /// <summary>Precomputed visual metadata (arms, roundabout island, stop bars, turn arrows) for one prefab.</summary>
    public PrefabVisual? VisualOf(PrefabItem prefab) => _prefabVisuals.TryGetValue(prefab, out var v) ? v : null;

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

    /// <summary>Paved lot, building, and grass cutout areas whose grid cells touch the square around a point.</summary>
    public IEnumerable<PaveArea> AreasNear(float x, float z, float radius) => Near(_areaCells, x, z, radius);

    /// <summary>True when <paramref name="p"/> lies inside (or within <paramref name="margin"/> m of) a paved lot at matching elevation.</summary>
    public bool IsInsideLot(Vector2 p, float height, float margin = 0f)
    {
        foreach (var area in AreasNear(p.X, p.Y, margin + 4f))
        {
            if (area.Kind != MapAreaKind.Lot) continue;
            if (p.X < area.Min.X - margin || p.X > area.Max.X + margin || p.Y < area.Min.Y - margin || p.Y > area.Max.Y + margin) continue;
            if (height < area.MinHeight - 5.5f || height > area.MaxHeight + 5.5f) continue;
            if (PointInPolygon(p, area.Points)) return true;
            if (margin > 0f && DistanceSqToPolygonEdges(p, area.Points) <= margin * margin) return true;
        }
        return false;
    }

    private static bool PointInPolygon(Vector2 p, Vector2[] poly)
    {
        bool inside = false;
        for (int i = 0, j = poly.Length - 1; i < poly.Length; j = i++)
        {
            var a = poly[i];
            var b = poly[j];
            if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y) + a.X)
                inside = !inside;
        }
        return inside;
    }

    private static float DistanceSqToPolygonEdges(Vector2 p, Vector2[] poly)
    {
        float best = float.MaxValue;
        for (int i = 0, j = poly.Length - 1; i < poly.Length; j = i++)
        {
            var a = poly[j];
            var ab = poly[i] - a;
            float len2 = ab.LengthSquared();
            float t = len2 > 1e-6f ? Math.Clamp(Vector2.Dot(p - a, ab) / len2, 0f, 1f) : 0f;
            float d2 = Vector2.DistanceSquared(p, a + ab * t);
            if (d2 < best) best = d2;
        }
        return best;
    }

    public const float MinAdjacentGap = 2.2f, MaxAdjacentGap = 6.5f;

    /// <summary>
    /// The adjacent drivable lane on the same road going the same way (<paramref name="direction"/>: -1 = left, +1 = right
    /// as the driver sees it), matched by physical lateral separation (same rule as <see cref="LaneGraph"/>).
    /// </summary>
    public Lane? AdjacentLane(Lane lane, int direction)
    {
        if (direction == 0 || lane.Road is not RoadShape road || lane.Points.Length == 0) return null;
        int side = Math.Sign(direction);
        Lane? best = null;
        float bestGap = float.MaxValue;
        for (int i = 0; i < road.Slots.Length; i++)
        {
            var c = Lanes[road.FirstLaneIndex + i];
            if (ReferenceEquals(c, lane) || !ReferenceEquals(c.Road, road) || !c.Drivable || c.Slot.WithItem != lane.Slot.WithItem) continue;
            float d = c.Slot.Offset - lane.Slot.Offset;
            if (!lane.Slot.WithItem) d = -d; // positive = c is to the right in lane's direction of travel
            if (MathF.Sign(d) != side) continue;
            float ad = MathF.Abs(d);
            if (ad < MinAdjacentGap || ad > MaxAdjacentGap || ad >= bestGap) continue;
            bestGap = ad;
            best = c;
        }
        return best;
    }

    /// <summary>
    /// True when there is an adjacent drivable same-direction lane on the given side (<paramref name="direction"/>:
    /// -1 = left, +1 = right as the driver sees it), checking both same-road slots and separate parallel road/prefab lanes.
    /// </summary>
    public bool HasAdjacentLane(Lane lane, Vector2 pos, Vector2 dir, float height, int direction)
    {
        if (direction == 0) return false;
        if (lane.Road != null && AdjacentLane(lane, direction) != null) return true;
        return HasGeometricAdjacentLane(lane, pos, dir, height, direction, sameDirection: true);
    }

    /// <summary>
    /// True when an oncoming (opposite-direction) drivable lane runs directly alongside on the given side
    /// (<paramref name="direction"/>: -1 = left, +1 = right as the driver sees it).
    /// </summary>
    public bool HasOppositeAdjacentLane(Lane lane, Vector2 pos, Vector2 dir, float height, int direction)
    {
        if (direction == 0) return false;
        int side = Math.Sign(direction);
        if (lane.Road is RoadShape road)
        {
            foreach (var slot in road.Slots)
            {
                if (!slot.Drivable || slot.WithItem == lane.Slot.WithItem) continue;
                float d = slot.Offset - lane.Slot.Offset;
                if (!lane.Slot.WithItem) d = -d;
                if (MathF.Sign(d) == side && MathF.Abs(d) >= MinAdjacentGap && MathF.Abs(d) <= MaxAdjacentGap)
                    return true;
            }
        }
        return HasGeometricAdjacentLane(lane, pos, dir, height, direction, sameDirection: false);
    }

    private bool HasGeometricAdjacentLane(Lane lane, Vector2 pos, Vector2 dir, float height, int direction, bool sameDirection)
    {
        int side = Math.Sign(direction);
        foreach (var c in LanesNear(pos.X, pos.Y, MaxAdjacentGap + 2f))
        {
            if (ReferenceEquals(c, lane) || !c.Drivable || c.Points.Length < 2) continue;
            if (pos.X < c.Min.X - MaxAdjacentGap || pos.X > c.Max.X + MaxAdjacentGap || pos.Y < c.Min.Y - MaxAdjacentGap || pos.Y > c.Max.Y + MaxAdjacentGap) continue;
            var pts = c.Points;
            for (int i = 0; i < pts.Length - 1; i++)
            {
                var ab = pts[i + 1] - pts[i];
                float len2 = ab.LengthSquared();
                if (len2 < 1e-6f) continue;
                float t = Math.Clamp(Vector2.Dot(pos - pts[i], ab) / len2, 0f, 1f);
                var closest = pts[i] + ab * t;
                float d2 = Vector2.DistanceSquared(pos, closest);
                if (d2 < MinAdjacentGap * MinAdjacentGap || d2 > MaxAdjacentGap * MaxAdjacentGap) continue;
                float ch = c.Heights[i] + (c.Heights[i + 1] - c.Heights[i]) * t;
                if (MathF.Abs(ch - height) > 3.5f) continue;
                var segDir = ab / MathF.Sqrt(len2);
                float dot = Vector2.Dot(segDir, dir);
                if (sameDirection ? dot < 0.85f : dot > -0.75f) continue;
                // 2D cross product with y = south: positive means closest is to the right of dir.
                float lat = dir.X * (closest.Y - pos.Y) - dir.Y * (closest.X - pos.X);
                if (MathF.Sign(lat) == side && MathF.Abs(lat) >= MinAdjacentGap && MathF.Abs(lat) <= MaxAdjacentGap)
                    return true;
            }
        }
        return false;
    }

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
                // At a segment end the distance can include travel along the lane.
                var m = new LaneMatch(lane, d, cross, c, dir, h);
                if (bestAnyHeading == null || d < bestAnyHeading.Value.Distance) bestAnyHeading = m;
                if (heading is Vector2 hd && Vector2.Dot(hd, dir) >= 0.5f && (best == null || d < best.Value.Distance)) best = m;
            }
        }
        return best ?? bestAnyHeading;
    }
}
