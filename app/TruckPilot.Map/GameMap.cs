using System.Numerics;
using TruckPilot.Map.Scs;
using TruckPilot.Map.Sectors;

namespace TruckPilot.Map;

/// <summary>The road network read straight from the user's installed game files.</summary>
public sealed class GameMap
{
    public const string MapDirectory = "map/europe";
    private string? _detectedMapDir;

    public readonly List<Sector> Sectors = new();
    public readonly Dictionary<ulong, MapNode> Nodes = new();
    public readonly List<RoadItem> Roads = new();
    public readonly List<PrefabItem> Prefabs = new();
    public readonly List<CompanyItem> Companies = new();
    public readonly List<MapAreaItem> MapAreas = new();
    public readonly List<(string Sector, string Error)> Failures = new();

    private readonly Dictionary<string, Sector> _sectorsByName = new(StringComparer.OrdinalIgnoreCase);

    /// <summary>Loads base_map.scs and any map DLC archives (dlc_*.scs) from the game folder, with DLC sectors overriding base sectors.</summary>
    public void LoadGame(string gameDir)
    {
        string baseMap = Path.Combine(gameDir, "base_map.scs");
        if (File.Exists(baseMap)) LoadArchive(baseMap, rebuild: false);
        foreach (string dlc in Directory.EnumerateFiles(gameDir, "dlc_*.scs").Order(StringComparer.OrdinalIgnoreCase))
        {
            try { LoadArchive(dlc, rebuild: false); }
            catch (Exception ex) when (ex is InvalidDataException or NotSupportedException or IOException) { /* non-map or older-format DLC */ }
        }
        Rebuild();
    }

    /// <summary>Loads every sector of the Europe map from an archive (base_map.scs, or a map DLC).</summary>
    public void LoadArchive(string archivePath) => LoadArchive(archivePath, rebuild: true);

    private void LoadArchive(string archivePath, bool rebuild)
    {
        using var archive = new HashFsArchive(archivePath);
        string? mapDir = FindMapDirectory(archive);
        if (mapDir == null) return;
        var listing = archive.ListDirectory(mapDir);
        if (listing == null) return;
        foreach (var file in listing.Value.Files.Where(f => f.EndsWith(".base", StringComparison.OrdinalIgnoreCase)).Order())
        {
            try
            {
                byte[] data = archive.ReadFile($"{mapDir}/{file}") ?? throw new InvalidDataException("unreadable");
                var sector = SectorReader.Parse(file, data);
                _sectorsByName[file] = sector;
            }
            catch (Exception ex) when (ex is InvalidDataException or NotSupportedException or IndexOutOfRangeException or ArgumentOutOfRangeException or OverflowException)
            {
                Failures.Add((file, ex.Message));
            }
        }
        if (rebuild) Rebuild();
    }

    private string? FindMapDirectory(HashFsArchive archive)
    {
        if (_detectedMapDir != null && archive.ListDirectory(_detectedMapDir) != null) return _detectedMapDir;
        foreach (string candidate in new[] { MapDirectory, "map/usa" })
        {
            if (archive.ListDirectory(candidate) is { Files: var f } && f.Any(x => x.EndsWith(".base", StringComparison.OrdinalIgnoreCase)))
                return _detectedMapDir ??= candidate;
        }
        if (archive.ListDirectory("map") is { Dirs: var dirs })
        {
            foreach (string sub in dirs)
            {
                string path = $"map/{sub}";
                if (archive.ListDirectory(path) is { Files: var f } && f.Any(x => x.EndsWith(".base", StringComparison.OrdinalIgnoreCase)))
                    return _detectedMapDir ??= path;
            }
        }
        return null;
    }

    private void Rebuild()
    {
        Sectors.Clear();
        Nodes.Clear();
        Roads.Clear();
        Prefabs.Clear();
        Companies.Clear();
        MapAreas.Clear();
        var seenRoads = new HashSet<ulong>();
        var seenPrefabs = new HashSet<ulong>();
        var seenCompanies = new HashSet<ulong>();
        var seenAreas = new HashSet<ulong>();
        foreach (var sector in _sectorsByName.Values)
        {
            Sectors.Add(sector);
            foreach (var r in sector.Roads) if (seenRoads.Add(r.Uid)) Roads.Add(r);
            foreach (var p in sector.Prefabs) if (seenPrefabs.Add(p.Uid)) Prefabs.Add(p);
            foreach (var c in sector.Companies) if (seenCompanies.Add(c.Uid)) Companies.Add(c);
            foreach (var a in sector.MapAreas) if (seenAreas.Add(a.Uid)) MapAreas.Add(a);
            foreach (var n in sector.Nodes) Nodes[n.Uid] = n;
        }
    }

    /// <summary>
    /// Scale both Hermite tangents by the stored road length. The straight chord
    /// shortens the handles on tight ramps and pulls both lanes toward the inside.
    /// </summary>
    public static Vector3 RoadPoint(MapNode a, MapNode b, float length, float t)
    {
        float u = 1f - t;
        var delta = b.Position - a.Position;
        float d = length > 0 && float.IsFinite(length) ? length : delta.Length();
        return a.Position + (delta * (t * t * (3f - 2f * t))
            + (a.Forward * u - b.Forward * t) * (d * t * u));
    }

    /// <summary>Derivative of <see cref="RoadPoint"/> with respect to t.</summary>
    public static Vector3 RoadTangent(MapNode a, MapNode b, float length, float t)
    {
        var delta = b.Position - a.Position;
        float d = length > 0 && float.IsFinite(length) ? length : delta.Length();
        return delta * (6f * t * (1f - t)) + a.Forward * (d * (3f * t * t - 4f * t + 1f))
            + b.Forward * (d * t * (3f * t - 2f));
    }
}
