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

    private PrefabPlacement(PrefabItem item, PrefabDescriptor descriptor, Vector3 localOrigin, Vector3 worldOrigin, float angle)
    {
        Item = item; Descriptor = descriptor; _localOrigin = localOrigin; _worldOrigin = worldOrigin;
        _cos = MathF.Cos(angle); _sin = MathF.Sin(angle);
    }

    public static PrefabPlacement? TryCreate(GameMap map, GameDefs defs, PrefabItem item)
    {
        var d = defs.Descriptor(item.Model);
        if (d == null || item.NodeUids.Length == 0 || item.OriginIndex >= d.Nodes.Length) return null;
        if (!map.Nodes.TryGetValue(item.NodeUids[0], out var origin)) return null;
        var local = d.Nodes[item.OriginIndex];
        var f = origin.Forward;
        float angle = MathF.Atan2(f.Z, f.X) - MathF.Atan2(local.Direction.Z, local.Direction.X);
        return new PrefabPlacement(item, d, local.Position, origin.Position, angle);
    }

    public Vector3 ToWorld(Vector3 p)
    {
        var v = p - _localOrigin;
        return new Vector3(_worldOrigin.X + v.X * _cos - v.Z * _sin, _worldOrigin.Y + v.Y, _worldOrigin.Z + v.X * _sin + v.Z * _cos);
    }

    public Vector3 DirectionToWorld(Vector3 v) => new(v.X * _cos - v.Z * _sin, v.Y, v.X * _sin + v.Z * _cos);

    /// <summary>The descriptor node that belongs to the item's map node number <paramref name="mapNodeIndex"/>.</summary>
    public int DescriptorNodeIndex(int mapNodeIndex) => (Item.OriginIndex + mapNodeIndex) % Descriptor.Nodes.Length;
}
