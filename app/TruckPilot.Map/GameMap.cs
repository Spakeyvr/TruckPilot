using System.Numerics;
using TruckPilot.Map.Scs;
using TruckPilot.Map.Sectors;

namespace TruckPilot.Map;

/// <summary>The road network read straight from the user's installed game files.</summary>
public sealed class GameMap
{
    public const string MapDirectory = "map/europe";

    public readonly List<Sector> Sectors = new();
    public readonly Dictionary<ulong, MapNode> Nodes = new();
    public readonly List<RoadItem> Roads = new();
    public readonly List<PrefabItem> Prefabs = new();
    public readonly List<CompanyItem> Companies = new();
    public readonly List<(string Sector, string Error)> Failures = new();

    /// <summary>Loads every sector of the Europe map from an archive (base_map.scs, or a map DLC).</summary>
    public void LoadArchive(string archivePath)
    {
        using var archive = new HashFsArchive(archivePath);
        var listing = archive.ListDirectory(MapDirectory);
        if (listing == null) return;
        foreach (var file in listing.Value.Files.Where(f => f.EndsWith(".base", StringComparison.OrdinalIgnoreCase)).Order())
        {
            try
            {
                byte[] data = archive.ReadFile($"{MapDirectory}/{file}") ?? throw new InvalidDataException("unreadable");
                var sector = SectorReader.Parse(file, data);
                Sectors.Add(sector);
                Roads.AddRange(sector.Roads);
                Prefabs.AddRange(sector.Prefabs);
                Companies.AddRange(sector.Companies);
                foreach (var n in sector.Nodes) Nodes[n.Uid] = n;
            }
            catch (Exception ex) when (ex is InvalidDataException or NotSupportedException or IndexOutOfRangeException or ArgumentOutOfRangeException or OverflowException)
            {
                Failures.Add((file, ex.Message));
            }
        }
    }

    /// <summary>
    /// Centerline of a road item: a cubic Hermite spline through its two nodes, with tangents of
    /// length |p1 - p0| along each node's forward direction (how the game builds polyline items).
    /// </summary>
    public static Vector3 RoadPoint(MapNode a, MapNode b, float t)
    {
        float d = Vector3.Distance(a.Position, b.Position);
        float t2 = t * t, t3 = t2 * t;
        float h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
        return a.Position * h00 + a.Forward * (d * h10) + b.Position * h01 + b.Forward * (d * h11);
    }

    /// <summary>Derivative of <see cref="RoadPoint"/> with respect to t (points along the road; not normalized).</summary>
    public static Vector3 RoadTangent(MapNode a, MapNode b, float t)
    {
        float d = Vector3.Distance(a.Position, b.Position);
        float t2 = t * t;
        return a.Position * (6 * t2 - 6 * t) + a.Forward * (d * (3 * t2 - 4 * t + 1)) + b.Position * (-6 * t2 + 6 * t) + b.Forward * (d * (3 * t2 - 2 * t));
    }
}
