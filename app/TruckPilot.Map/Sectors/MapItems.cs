using System.Numerics;

namespace TruckPilot.Map.Sectors;

/// <summary>A point with position and rotation that items reference. Positions are world coordinates in meters.</summary>
public sealed class MapNode
{
    public ulong Uid;
    public Vector3 Position;       // x = east, y = up, z = south (same frame as telemetry)
    public Quaternion Rotation;
    public ulong BackwardItemUid, ForwardItemUid;
    public uint Flags;

    /// <summary>Unit vector the node points along (the game's forward is -Z rotated by the node rotation).</summary>
    public Vector3 Forward => Vector3.Transform(new Vector3(0, 0, -1), Rotation);
}

public sealed class RoadItem
{
    public ulong Uid;
    public uint Flags, RoadFlags;
    public ulong RoadLook;                         // token: unit name in /def/world/road_look*.sii
    public ulong RightLanesVariant, LeftLanesVariant;
    public ulong RightTemplateVariant, LeftTemplateVariant;
    public ulong RightTemplateLook, LeftTemplateLook;
    public ulong Node0Uid, Node1Uid;               // backward and forward node
    public float Length;

    public bool LeftHandTraffic => (Flags & (1u << 15)) != 0;
    public bool NoAiVehicles => (Flags & (1u << 22)) != 0;
    public bool HiddenInUiMap => (Flags & (1u << 25)) != 0;
    public byte DlcGuard => (byte)(RoadFlags >> 8);
}

public sealed class PrefabItem
{
    public ulong Uid;
    public uint Flags;
    public ulong Model;                            // token: unit name in /def/world/prefab.sii
    public ulong Variant;
    public ulong[] NodeUids = [];                  // node 0 is the origin node
    public ushort OriginIndex;                     // index of the origin node in the prefab's .ppd
    public ulong FerryLinkUid;
    public ulong Semaphores;

    public bool LeftHandTraffic => (Flags & (1u << 22)) != 0;
    public bool NoAiVehicles => (Flags & (1u << 27)) != 0;
}

/// <summary>A company depot: where jobs start and end. Its prefab is the depot itself, attached to the road network.</summary>
public sealed class CompanyItem
{
    public ulong Uid;
    public ulong Company;                          // token: company id as in jobs, e.g. "posped"
    public ulong City;                             // token: city id, e.g. "berlin"
    public ulong PrefabUid;
    public ulong NodeUid;
}

/// <summary>A map-area polygon placed directly in a sector (parking lots, plazas, rest areas, custom yards, buildings).</summary>
public sealed class MapAreaItem
{
    public ulong Uid;
    public uint Flags;
    public ulong[] NodeUids = [];
    public uint ColorIndex;

    public bool DrawOutline => (Flags & 1u) != 0;
    public bool DrawOver => (Flags & 2u) != 0;
    public bool Secret => (Flags & (1u << 16)) != 0;
}

public sealed class Sector
{
    public required string Name;
    public int Version;
    public int ItemCount;
    public readonly Dictionary<int, int> ItemTypeCounts = new();
    public readonly List<RoadItem> Roads = new();
    public readonly List<PrefabItem> Prefabs = new();
    public readonly List<CompanyItem> Companies = new();
    public readonly List<MapAreaItem> MapAreas = new();
    public readonly List<MapNode> Nodes = new();
}
