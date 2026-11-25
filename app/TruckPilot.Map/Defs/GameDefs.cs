using TruckPilot.Map.Scs;

namespace TruckPilot.Map.Defs;

/// <summary>Lane layout of a road type, from /def/world/road_look*.sii.</summary>
public sealed class RoadLook
{
    public required string Token;              // what road items store, e.g. "ger11" for unit "road.ger11"
    public string Name = "";
    public string[] LanesLeft = [], LanesRight = [];
    public float[] LaneOffsetsLeft = [], LaneOffsetsRight = [];
    public float RoadOffset;                   // gap between the two directions (median), meters
    public float RoadSizeLeft, RoadSizeRight;  // legacy looks only
    public float ShoulderSpaceLeft, ShoulderSpaceRight;
    public bool IsTemplate;
}

/// <summary>Definitions the map refers to by name: road looks and prefab models with their lane paths.</summary>
public sealed class GameDefs : IDisposable
{
    public readonly Dictionary<ulong, RoadLook> RoadLooks = new();
    public readonly Dictionary<ulong, string> PrefabDescriptorPaths = new();
    public readonly List<string> Problems = new();

    private readonly List<HashFsArchive> _assetArchives = new();
    private readonly Dictionary<ulong, PrefabDescriptor?> _descriptors = new();

    /// <param name="gameDir">The game's install folder (def.scs and base.scs are read from it).</param>
    public GameDefs(string gameDir)
    {
        using (var def = new HashFsArchive(Path.Combine(gameDir, "def.scs")))
        {
            var world = def.ListDirectory("def/world") ?? throw new InvalidDataException("def.scs has no def/world");
            string? Include(string path) => def.ReadFile(path.TrimStart('/')) is byte[] b ? SiiReader.Decode(b) : null;
            foreach (string file in world.Files.Order())
            {
                bool roads = file.StartsWith("road_look.", StringComparison.Ordinal) && file.EndsWith(".sii", StringComparison.Ordinal);
                bool prefabs = file.StartsWith("prefab.", StringComparison.Ordinal) && file.EndsWith(".sii", StringComparison.Ordinal);
                if (!roads && !prefabs) continue;
                byte[] data = def.ReadFile($"def/world/{file}") ?? [];
                foreach (var unit in SiiReader.Parse(SiiReader.Decode(data), Include))
                {
                    if (unit.Type == "road_look" && unit.Name.StartsWith("road.", StringComparison.Ordinal)) AddRoadLook(unit);
                    else if (unit.Type == "prefab_model" && unit.Name.StartsWith("prefab.", StringComparison.Ordinal) && unit.Get("prefab_desc") is string desc)
                        PrefabDescriptorPaths[Token.FromString(unit.Name["prefab.".Length..])] = desc.TrimStart('/');
                }
            }
        }
        foreach (string name in new[] { "base.scs", "base_share.scs" })
        {
            string path = Path.Combine(gameDir, name);
            if (File.Exists(path)) _assetArchives.Add(new HashFsArchive(path));
        }
    }

    private void AddRoadLook(SiiUnit u)
    {
        string token = u.Name["road.".Length..];
        static float[] FirstOfTuples(IReadOnlyList<string> values) => values.Select(v => SiiReader.ParseTuple(v) is { Length: > 0 } t ? t[0] : 0f).ToArray();
        RoadLooks[Token.FromString(token)] = new RoadLook
        {
            Token = token,
            Name = u.Get("name") ?? "",
            LanesLeft = u.GetAll("lanes_left").ToArray(),
            LanesRight = u.GetAll("lanes_right").ToArray(),
            LaneOffsetsLeft = FirstOfTuples(u.GetAll("lane_offsets_left")),
            LaneOffsetsRight = FirstOfTuples(u.GetAll("lane_offsets_right")),
            RoadOffset = u.GetFloat("road_offset"),
            RoadSizeLeft = u.GetFloat("road_size_left"),
            RoadSizeRight = u.GetFloat("road_size_right"),
            ShoulderSpaceLeft = u.GetFloat("shoulder_space_left"),
            ShoulderSpaceRight = u.GetFloat("shoulder_space_right"),
            IsTemplate = u.Get("template_right") != null || u.Get("template_left") != null,
        };
    }

    /// <summary>The lane paths of a prefab model (cached), or null if the model or its descriptor is unknown.</summary>
    public PrefabDescriptor? Descriptor(ulong prefabModel)
    {
        if (_descriptors.TryGetValue(prefabModel, out var cached)) return cached;
        PrefabDescriptor? result = null;
        if (PrefabDescriptorPaths.TryGetValue(prefabModel, out string? path))
        {
            try
            {
                byte[]? data = null;
                foreach (var a in _assetArchives) if ((data = a.ReadFile(path)) != null) break;
                if (data == null) Problems.Add($"{path}: not found in base archives");
                else result = PrefabDescriptor.Parse(data);
            }
            catch (Exception ex) when (ex is InvalidDataException or NotSupportedException or ArgumentOutOfRangeException or IndexOutOfRangeException)
            {
                Problems.Add($"{path}: {ex.Message}");
            }
        }
        else Problems.Add($"prefab model '{Token.ToString(prefabModel)}' has no definition");
        return _descriptors[prefabModel] = result;
    }

    public void Dispose()
    {
        foreach (var a in _assetArchives) a.Dispose();
    }
}
