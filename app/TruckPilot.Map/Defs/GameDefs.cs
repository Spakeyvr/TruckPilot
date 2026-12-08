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
    public int CenterLineLeftStyle = -1, CenterLineRightStyle = -1, OuterLineStyle = -1;
    public bool IsTemplate, HasSeparateLeftTemplate;

    /// <summary>False for dirt/gravel/cobble/invisible/unmarked roads and legacy two-way looks with no lines at all.</summary>
    public bool HasLaneLines
    {
        get
        {
            if (!IsTemplate && LanesLeft.Length > 0 && LanesRight.Length > 0 && CenterLineLeftStyle == 0 && CenterLineRightStyle == 0 && OuterLineStyle == 0)
                return false;
            string n = Name.ToLowerInvariant();
            return !(n.Contains("no center") || n.Contains("no lane") || n.Contains("no_lane") || n.Contains("no line") || n.Contains("no_line")
                  || n.Contains("dirt") || n.Contains("gravel") || n.Contains("gravl") || n.Contains("cobble") || n.Contains("invis")
                  || n.Contains("unpaved") || n.Contains("quarry") || n.Contains("sand") || n.Contains("mud")
                  || n.Contains("ground road") || n.Contains("parking") || n.Contains("yard") || n.Contains("alley")
                  || n.Contains("walkers") || n.Contains("no traffic"));
        }
    }
}

/// <summary>Definitions the map refers to by name: road looks and prefab models with their lane paths.</summary>
public sealed class GameDefs : IDisposable
{
    public readonly Dictionary<ulong, RoadLook> RoadLooks = new();
    public readonly Dictionary<ulong, string> PrefabDescriptorPaths = new();
    public readonly List<string> Problems = new();

    private readonly List<HashFsArchive> _assetArchives = new();
    private readonly Dictionary<ulong, PrefabDescriptor?> _descriptors = new();

    /// <param name="gameDir">The game's install folder (def.scs, base.scs, base_share.scs, and any DLC archives are read from it).</param>
    public GameDefs(string gameDir)
    {
        try
        {
            using var def = new HashFsArchive(Path.Combine(gameDir, "def.scs"));
            if (def.ListDirectory("def/world") == null) throw new InvalidDataException("def.scs has no def/world");

            void LoadWorldDefs(HashFsArchive archive)
            {
                var world = archive.ListDirectory("def/world");
                if (world == null) return;
                string? Include(string path)
                {
                    string normalized = path.Replace('\\', '/');
                    string key = normalized.StartsWith('/') ? normalized.TrimStart('/') : $"def/world/{normalized}";
                    byte[]? b = archive.ReadFile(key) ?? (ReferenceEquals(archive, def) ? null : def.ReadFile(key));
                    return b != null ? SiiReader.Decode(b) : null;
                }
                foreach (string file in world.Value.Files.Order())
                {
                    bool roads = file.StartsWith("road_look.", StringComparison.Ordinal) && file.EndsWith(".sii", StringComparison.Ordinal);
                    bool prefabs = file.StartsWith("prefab.", StringComparison.Ordinal) && file.EndsWith(".sii", StringComparison.Ordinal);
                    if (!roads && !prefabs) continue;
                    byte[] data = archive.ReadFile($"def/world/{file}") ?? [];
                    foreach (var unit in SiiReader.Parse(SiiReader.Decode(data), Include))
                    {
                        if (unit.Type == "road_look" && unit.Name.StartsWith("road.", StringComparison.Ordinal)) AddRoadLook(unit);
                        else if (unit.Type == "prefab_model" && unit.Name.StartsWith("prefab.", StringComparison.Ordinal) && unit.Get("prefab_desc") is string desc)
                            PrefabDescriptorPaths[Token.FromString(unit.Name["prefab.".Length..])] = desc.TrimStart('/');
                    }
                }
            }

            LoadWorldDefs(def);

            // Load DLC world definitions and keep DLC archives that carry prefab descriptors (checked before base archives).
            foreach (string dlcPath in Directory.EnumerateFiles(gameDir, "dlc_*.scs").Order(StringComparer.OrdinalIgnoreCase))
            {
                HashFsArchive? dlc = null;
                try
                {
                    dlc = new HashFsArchive(dlcPath);
                    if (dlc.Exists("def/world")) LoadWorldDefs(dlc);
                    if (dlc.Exists("prefab") || dlc.Exists("prefab2")) { _assetArchives.Add(dlc); dlc = null; }
                }
                catch (Exception ex) when (ex is InvalidDataException or NotSupportedException or IOException) { }
                finally { dlc?.Dispose(); }
            }
            _assetArchives.Reverse(); // later DLCs override earlier ones

            foreach (string name in new[] { "base.scs", "base_share.scs" })
            {
                string path = Path.Combine(gameDir, name);
                if (File.Exists(path)) _assetArchives.Add(new HashFsArchive(path));
            }
        }
        catch
        {
            Dispose();
            throw;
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
            CenterLineLeftStyle = u.Get("center_line_left_style") is string cl && int.TryParse(cl, out int cli) ? cli : -1,
            CenterLineRightStyle = u.Get("center_line_right_style") is string cr && int.TryParse(cr, out int cri) ? cri : -1,
            OuterLineStyle = u.Get("outer_line_style") is string ol && int.TryParse(ol, out int oli) ? oli : -1,
            IsTemplate = u.Get("template_right") != null || u.Get("template_left") != null,
            HasSeparateLeftTemplate = u.Get("template_left") != null,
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
