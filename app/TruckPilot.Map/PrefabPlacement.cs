using System.Numerics;
using TruckPilot.Map.Defs;
using TruckPilot.Map.Sectors;

namespace TruckPilot.Map;

/// <summary>
/// Where a prefab sits in the world. A prefab's own coordinates are turned about the vertical axis and moved
/// so that its origin node (index <see cref="PrefabItem.OriginIndex"/> in the descriptor) lands on the map's
/// first node of the item, pointing the same way.
/// </summary>
public readonly struct PrefabPlacement
{
    public readonly PrefabItem Item;
    public readonly PrefabDescriptor Descriptor;
    private readonly Vector3 _localOrigin, _worldOrigin;
    private readonly float _cos, _sin;
    private readonly (Vector3 LocalPos, float DeltaY)[]? _nodeHeightDeltas;

    private PrefabPlacement(PrefabItem item, PrefabDescriptor descriptor, Vector3 localOrigin, Vector3 worldOrigin, float angle, (Vector3 LocalPos, float DeltaY)[]? nodeHeightDeltas)
    {
        Item = item; Descriptor = descriptor; _localOrigin = localOrigin; _worldOrigin = worldOrigin;
        _cos = MathF.Cos(angle); _sin = MathF.Sin(angle);
        _nodeHeightDeltas = nodeHeightDeltas;
    }

    public static PrefabPlacement? TryCreate(GameMap map, GameDefs defs, PrefabItem item)
    {
        var d = defs.Descriptor(item.Model);
        if (d == null || item.NodeUids.Length == 0 || item.OriginIndex >= d.Nodes.Length) return null;
        if (!map.Nodes.TryGetValue(item.NodeUids[0], out var origin)) return null;
        var local = d.Nodes[item.OriginIndex];
        var f = origin.Forward;
        float angle = MathF.Atan2(f.Z, f.X) - MathF.Atan2(local.Direction.Z, local.Direction.X);

        // Compute vertical elevation deltas at each connected map node so sloped/tilted prefabs match
        // their connecting roads' real heights instead of sitting completely flat at origin.Position.Y.
        (Vector3 LocalPos, float DeltaY)[]? deltas = null;
        int n = Math.Min(item.NodeUids.Length, d.Nodes.Length);
        if (n > 1)
        {
            float maxDelta = 0;
            var tmp = new List<(Vector3 LocalPos, float DeltaY)>(n);
            for (int j = 0; j < n; j++)
            {
                if (!map.Nodes.TryGetValue(item.NodeUids[j], out var mn)) continue;
                var dn = d.Nodes[(item.OriginIndex + j) % d.Nodes.Length];
                float flatY = origin.Position.Y + (dn.Position.Y - local.Position.Y);
                float dy = mn.Position.Y - flatY;
                maxDelta = MathF.Max(maxDelta, MathF.Abs(dy));
                tmp.Add((dn.Position, dy));
            }
            if (maxDelta > 0.05f && tmp.Count >= 2) deltas = tmp.ToArray();
        }
        return new PrefabPlacement(item, d, local.Position, origin.Position, angle, deltas);
    }

    public Vector3 ToWorld(Vector3 p)
    {
        var v = p - _localOrigin;
        float y = _worldOrigin.Y + v.Y;
        if (_nodeHeightDeltas is { Length: >= 2 } deltas)
        {
            // 3D inverse-distance weighting over the prefab's connection nodes: exact at every node,
            // smooth across the prefab, and separates overlapping vertical decks on stacked interchanges.
            float wSum = 0, dySum = 0;
            bool exact = false;
            for (int i = 0; i < deltas.Length; i++)
            {
                float d2 = Vector3.DistanceSquared(p, deltas[i].LocalPos);
                if (d2 < 1e-4f) { y += deltas[i].DeltaY; exact = true; break; }
                float w = 1f / d2;
                wSum += w;
                dySum += w * deltas[i].DeltaY;
            }
            if (!exact && wSum > 0) y += dySum / wSum;
        }
        return new Vector3(_worldOrigin.X + v.X * _cos - v.Z * _sin, y, _worldOrigin.Z + v.X * _sin + v.Z * _cos);
    }

    public Vector3 DirectionToWorld(Vector3 v) => new(v.X * _cos - v.Z * _sin, v.Y, v.X * _sin + v.Z * _cos);

    /// <summary>The descriptor node that belongs to the item's map node number <paramref name="mapNodeIndex"/>.</summary>
    public int DescriptorNodeIndex(int mapNodeIndex) => (Item.OriginIndex + mapNodeIndex) % Descriptor.Nodes.Length;
}
