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

/// <summary>
/// The parts of a prefab descriptor (.ppd) the driving code needs: connection nodes and lane paths.
/// The header carries a count and a file offset for every section, so record sizes are checked, not assumed.
/// </summary>
public sealed class PrefabDescriptor
{
    public int Version;
    public PrefabNode[] Nodes = [];
    public PrefabCurve[] Curves = [];

    private const int NodeSize = 104, CurveSize = 132;

    public static PrefabDescriptor Parse(byte[] d)
    {
        if (d.Length < 96) throw new InvalidDataException("ppd: file too short");
        uint U(int o) => BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(o));
        int I(int o) => BinaryPrimitives.ReadInt32LittleEndian(d.AsSpan(o));
        float F(int o) => BinaryPrimitives.ReadSingleLittleEndian(d.AsSpan(o));
        Vector3 V(int o) => new(F(o), F(o + 4), F(o + 8));
        Quaternion Q(int o) => new(F(o + 4), F(o + 8), F(o + 12), F(o));     // stored w, x, y, z

        int version = I(0);
        // Versions 0x16 and later: 12 counts at +4, then 12 offsets at +48 (0x15 lacks the navigation-node pair).
        if (version < 0x16 || version > 0x19) throw new NotSupportedException($"ppd: unsupported version {version}");
        int nodeCount = I(4), curveCount = I(8);
        int nodeOffset = I(48), curveOffset = I(52), signOffset = I(56);
        if (nodeCount < 0 || curveCount < 0 || nodeOffset + (long)nodeCount * NodeSize > d.Length || curveOffset + (long)curveCount * CurveSize > d.Length)
            throw new InvalidDataException("ppd: sections exceed file size");
        if (nodeCount > 0 && curveOffset - nodeOffset != nodeCount * NodeSize) throw new InvalidDataException($"ppd: node record size is not {NodeSize}");
        if (curveCount > 0 && signOffset - curveOffset != curveCount * CurveSize) throw new InvalidDataException($"ppd: curve record size is not {CurveSize}");

        static int[] Used(int[] a) => a.Where(x => x >= 0).ToArray();
        var p = new PrefabDescriptor { Version = version, Nodes = new PrefabNode[nodeCount], Curves = new PrefabCurve[curveCount] };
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
        return p;
    }
}
