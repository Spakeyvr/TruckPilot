using System.Buffers.Binary;
using System.Numerics;

namespace TruckPilot.Map.Defs;

/// <summary>A connection point of a prefab, in the prefab's own coordinates.</summary>
public sealed class PrefabNode
{
    public Vector3 Position;
    public Vector3 Direction;              // points into the prefab
    public int[] InputCurves = [];         // lane paths that start at this node (traffic entering the prefab)
    public int[] OutputCurves = [];        // lane paths that end at this node (traffic leaving the prefab)
}

/// <summary>One lane path inside a prefab ("navigation curve"), in the prefab's own coordinates.</summary>
public sealed class PrefabCurve
{
    public uint Flags;
    public Vector3 Start, End;
    public Quaternion StartRotation, EndRotation;
    public float Length;
    public int[] Next = [];
    public int[] Previous = [];
    public int SemaphoreId;

    public Vector3 StartDirection => Vector3.Transform(new Vector3(0, 0, -1), StartRotation);
    public Vector3 EndDirection => Vector3.Transform(new Vector3(0, 0, -1), EndRotation);

    /// <summary>
    /// Point on the path: cubic Hermite with tangents of the path's length along the end directions, the same
    /// construction the game uses for roads. (The stored length is nearly the straight-line distance, so it
    /// can't confirm the shape of turning paths; drive recordings through junctions are the check for those.)
    /// </summary>
    public Vector3 Point(float t)
    {
        float t2 = t * t, t3 = t2 * t;
        float h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
        return Start * h00 + StartDirection * (Length * h10) + End * h01 + EndDirection * (Length * h11);
    }
}

/// <summary>Semantic surface category of a map-area or prefab UI-map polygon.</summary>
public enum MapAreaKind : byte { Lot = 0, Building = 1, Green = 2 }

/// <summary>One closed polygon extracted from a prefab's .ppd MapPoints (paved lot, building footprint, or grass island).</summary>
public readonly record struct PrefabMapPolygon(Vector3[] Points, MapAreaKind Kind, bool DrawOver);

/// <summary>One UI-map point inside a prefab (.ppd), forming either paved lot / building / grass polygons or road-width segments.</summary>
public sealed class PrefabMapPoint
{
    public uint VisualFlags;
    public uint NavFlags;
    public Vector3 Position;
    public int[] Neighbours = [];

    /// <summary>Bits 8..11 of VisualFlags: 1..8 = lane preset, 0xD = polygon loop, 0xE = auto road width.</summary>
    public int RoadSize => (int)((VisualFlags >> 8) & 0xFu);
    public bool IsPolygon => RoadSize == 0xD;
    /// <summary>Paved drivable lot/yard surface (light gray/yellow on the in-game map).</summary>
    public bool IsLight => (VisualFlags & 0x00020000u) != 0;
    /// <summary>Building/structure footprint (dark gray on the in-game map).</summary>
    public bool IsDark => (VisualFlags & 0x00040000u) != 0;
    /// <summary>Grass/planter/island footprint (green on the in-game map).</summary>
    public bool IsGreen => (VisualFlags & 0x00080000u) != 0;
    /// <summary>Drawn above base road/lot surfaces.</summary>
    public bool IsRoadOver => (VisualFlags & 0x00010000u) != 0;
}

/// <summary>
/// The parts of a prefab descriptor (.ppd) the driving and visualization code needs: connection nodes, lane paths,
/// and UI-map points (used for parking lots, dealers, service yards, garages, and company depots).
/// The header carries a count and a file offset for every section, so record sizes are checked, not assumed.
/// </summary>
public sealed class PrefabDescriptor
{
    public int Version;
    public PrefabNode[] Nodes = [];
    public PrefabCurve[] Curves = [];
    public PrefabMapPoint[] MapPoints = [];

    private const int NodeSize = 104, CurveSize = 132, MapPointSize = 48;

    public static PrefabDescriptor Parse(byte[] d)
    {
        if (d.Length < 96) throw new InvalidDataException("ppd: file too short");
        uint U(int o) => BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(o));
        int I(int o) => BinaryPrimitives.ReadInt32LittleEndian(d.AsSpan(o));
        float F(int o) => BinaryPrimitives.ReadSingleLittleEndian(d.AsSpan(o));
        Vector3 V(int o) => new(F(o), F(o + 4), F(o + 8));
        Quaternion Q(int o) => new(F(o + 4), F(o + 8), F(o + 12), F(o));     // stored w, x, y, z

        int version = I(0);
        // Versions 0x16..0x19: 11 counts at +0x04..+0x2C, then 12 offsets at +0x30..+0x5C (terrain has 2 counts and 3 offsets).
        if (version < 0x16 || version > 0x19) throw new NotSupportedException($"ppd: unsupported version {version}");
        int nodeCount = I(0x04), curveCount = I(0x08), mapPointCount = I(0x20);
        int nodeOffset = I(0x30), curveOffset = I(0x34), signOffset = I(0x38);
        int mapPointOffset = I(0x50), triggerPointOffset = I(0x54);
        if (nodeCount < 0 || curveCount < 0
            || nodeOffset + (long)nodeCount * NodeSize > d.Length
            || curveOffset + (long)curveCount * CurveSize > d.Length)
            throw new InvalidDataException("ppd: sections exceed file size");
        if (nodeCount > 0 && curveOffset - nodeOffset != nodeCount * NodeSize) throw new InvalidDataException($"ppd: node record size is not {NodeSize}");
        if (curveCount > 0 && signOffset - curveOffset != curveCount * CurveSize) throw new InvalidDataException($"ppd: curve record size is not {CurveSize}");

        // Map points are purely visual (parking lots / yards): if a mod or future patch alters their layout,
        // skip them gracefully instead of rejecting the prefab's driving nodes and curves.
        bool validMapPoints = mapPointCount > 0
            && mapPointOffset >= 0
            && mapPointOffset + (long)mapPointCount * MapPointSize <= d.Length
            && triggerPointOffset - mapPointOffset == mapPointCount * MapPointSize;

        static int[] Used(int[] a) => a.Where(x => x >= 0).ToArray();
        var p = new PrefabDescriptor
        {
            Version = version,
            Nodes = new PrefabNode[nodeCount],
            Curves = new PrefabCurve[curveCount],
            MapPoints = validMapPoints ? new PrefabMapPoint[mapPointCount] : [],
        };
        for (int i = 0; i < nodeCount; i++)
        {
            int o = nodeOffset + i * NodeSize;
            var input = new int[8];
            var output = new int[8];
            for (int k = 0; k < 8; k++) { input[k] = I(o + 40 + k * 4); output[k] = I(o + 72 + k * 4); }
            p.Nodes[i] = new PrefabNode { Position = V(o + 16), Direction = V(o + 28), InputCurves = Used(input), OutputCurves = Used(output) };
        }
        for (int i = 0; i < curveCount; i++)
        {
            int o = curveOffset + i * CurveSize;
            var next = new int[4];
            var prev = new int[4];
            for (int k = 0; k < 4; k++) { next[k] = I(o + 0x4C + k * 4); prev[k] = I(o + 0x5C + k * 4); }
            p.Curves[i] = new PrefabCurve
            {
                Flags = U(o + 8),
                Start = V(o + 0x10), End = V(o + 0x1C),
                StartRotation = Q(o + 0x28), EndRotation = Q(o + 0x38),
                Length = F(o + 0x48),
                Next = Used(next), Previous = Used(prev),
                SemaphoreId = I(o + 0x74),
            };
        }
        if (validMapPoints)
        {
            for (int i = 0; i < mapPointCount; i++)
            {
                int o = mapPointOffset + i * MapPointSize;
                int nc = Math.Clamp(I(o + 0x2C), 0, 6);
                var nbrs = nc > 0 ? new int[nc] : [];
                int valid = 0;
                for (int k = 0; k < nc; k++)
                {
                    int ni = I(o + 0x14 + k * 4);
                    if ((uint)ni < (uint)mapPointCount) nbrs[valid++] = ni;
                }
                if (valid != nc) Array.Resize(ref nbrs, valid);
                p.MapPoints[i] = new PrefabMapPoint
                {
                    VisualFlags = U(o),
                    NavFlags = U(o + 4),
                    Position = V(o + 8),
                    Neighbours = nbrs,
                };
            }
        }
        return p;
    }

    /// <summary>
    /// Extracts closed polygon loops from <see cref="MapPoints"/> and reports which point indices belonged to polygons
    /// so road-segment extraction never duplicates polygon edges. A loop begins at any vertex tagged with
    /// <see cref="PrefabMapPoint.IsPolygon"/> (some prefabs like <c>parking_trucks.ppd</c> only tag one corner
    /// of the loop, so walking follows neighbour links regardless of per-vertex RoadSize).
    /// </summary>
    public List<PrefabMapPolygon> ExtractPolygons(out bool[] usedInPolygons)
    {
        var result = new List<PrefabMapPolygon>();
        int n = MapPoints.Length;
        usedInPolygons = n > 0 ? new bool[n] : [];
        if (n < 3) return result;

        var used = usedInPolygons;
        var loop = new List<int>(16);
        var inLoop = new HashSet<int>();

        for (int start = 0; start < n; start++)
        {
            if (used[start] || !MapPoints[start].IsPolygon || MapPoints[start].Neighbours.Length < 2) continue;

            // Try walking from each neighbour of start in case a corner has a stray branch.
            foreach (int firstStep in MapPoints[start].Neighbours)
            {
                if (used[firstStep]) continue;
                loop.Clear();
                inLoop.Clear();
                loop.Add(start);
                inLoop.Add(start);

                int prev = start, curr = firstStep;
                bool closed = false;
                while (loop.Count < n)
                {
                    loop.Add(curr);
                    inLoop.Add(curr);
                    var nbrs = MapPoints[curr].Neighbours;
                    int next = -1;
                    // Prefer closing back to start once we have at least 3 vertices.
                    if (loop.Count >= 3)
                    {
                        for (int k = 0; k < nbrs.Length; k++)
                            if (nbrs[k] == start) { closed = true; break; }
                        if (closed) break;
                    }
                    // Prefer unvisited degree-2 vertices, then any unvisited vertex not already in the loop.
                    for (int k = 0; k < nbrs.Length; k++)
                    {
                        int cand = nbrs[k];
                        if (cand != prev && !used[cand] && !inLoop.Contains(cand) && MapPoints[cand].Neighbours.Length == 2)
                        { next = cand; break; }
                    }
                    if (next < 0)
                    {
                        for (int k = 0; k < nbrs.Length; k++)
                        {
                            int cand = nbrs[k];
                            if (cand != prev && !used[cand] && !inLoop.Contains(cand)) { next = cand; break; }
                        }
                    }
                    if (next < 0) break;
                    prev = curr;
                    curr = next;
                }

                if (!closed || loop.Count < 3) continue;

                bool isDark = false, isGreen = false, drawOver = false;
                var pts = new Vector3[loop.Count];
                for (int k = 0; k < loop.Count; k++)
                {
                    int idx = loop[k];
                    used[idx] = true;
                    var mp = MapPoints[idx];
                    pts[k] = mp.Position;
                    if (mp.IsPolygon)
                    {
                        if (mp.IsDark) isDark = true;
                        if (mp.IsGreen) isGreen = true;
                        if (mp.IsRoadOver) drawOver = true;
                    }
                }
                var kind = isDark ? MapAreaKind.Building : isGreen ? MapAreaKind.Green : MapAreaKind.Lot;
                result.Add(new PrefabMapPolygon(pts, kind, drawOver));
                break;
            }
        }
        return result;
    }
}
