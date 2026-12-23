using System.Text.Json;
using System.Text.Json.Serialization;
using Microsoft.Win32;

namespace TruckPilot.App;

/// <summary>What a key binding does. The order is the order on the Controls page.</summary>
internal enum BindAction { Engage, SpeedDown, SpeedUp, AllOff, Navigation, WheelMotor }

/// <summary>One binding: a keyboard key (Windows virtual-key code, 0 = none) and/or a button on the wheel (-1 = none).</summary>
internal sealed record Binding(int Key, int WheelButton = -1)
{
    public static readonly Binding None = new(0, -1);
}

internal enum ThemeChoice { System, Dark, Light }
internal enum FollowDistance { Near, Normal, Far }
internal enum RoadSurfaceMode { OffHighway, Always, Off }

/// <summary>
/// Everything the user can set, kept in %LOCALAPPDATA%\TruckPilot\settings.json. Read once at start; the app
/// changes it through <see cref="Update"/>, which saves and tells whoever listens (<see cref="Changed"/>).
/// </summary>
internal sealed class Settings
{
    public ThemeChoice Theme { get; set; } = ThemeChoice.System;
    public RoadSurfaceMode RoadSurfaces { get; set; } = RoadSurfaceMode.Always;
    public Dictionary<BindAction, Binding> Keys { get; set; } = DefaultKeys();
    public bool NavigationOnStart { get; set; } = true;
    public bool RouteLaneChanges { get; set; } = true;
    public bool HandsOnWheelNag { get; set; } = false;
    public int SpeedOffsetKmh { get; set; }
    public FollowDistance Following { get; set; } = FollowDistance.Normal;
    public bool WheelMotorOnStart { get; set; } = true;
    /// <summary>Fraction (0.1..1.0) of the wheel motor's force sent to the device.</summary>
    public float WheelMotorStrength { get; set; } = 1.0f;
    public string SoundPack { get; set; } = "default";
    public float Volume { get; set; } = 0.8f;
    public string? GameFolder { get; set; }
    /// <summary>The first-start setup was finished.</summary>
    public bool SetupDone { get; set; }
    /// <summary>Keep the TruckPilot window above other windows (handy for borderless-windowed single-monitor setups).</summary>
    public bool AlwaysOnTop { get; set; }
    /// <summary>Persisted window placement across launches.</summary>
    public int? WindowX { get; set; }
    public int? WindowY { get; set; }
    public int? WindowWidth { get; set; }
    public int? WindowHeight { get; set; }
    public bool WindowMaximized { get; set; }

    public static Dictionary<BindAction, Binding> DefaultKeys() => new()
    {
        [BindAction.Engage] = new(0x74),      // F5
        [BindAction.SpeedDown] = new(0x75),   // F6
        [BindAction.SpeedUp] = new(0x76),     // F7
        [BindAction.AllOff] = new(0x77),      // F8
        [BindAction.WheelMotor] = new(0x78),  // F9
        [BindAction.Navigation] = new(0x79),  // F10
    };

    public static string Folder => Environment.GetEnvironmentVariable("TRUCKPILOT_DATA") is { Length: > 0 } dir
        ? dir : Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "TruckPilot");
    public static string FilePath => Path.Combine(Folder, "settings.json");

    private static readonly JsonSerializerOptions Json = new()
    {
        WriteIndented = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
        Converters = { new JsonStringEnumConverter() },
        DefaultIgnoreCondition = JsonIgnoreCondition.Never,
    };

    private static volatile Settings? _current;
    private static readonly object Gate = new();

    /// <summary>The settings in use (loaded on first use). Lock-free fast path for the 100 Hz control loop.</summary>
    public static Settings Current => _current ?? Init();

    private static Settings Init()
    {
        lock (Gate) return _current ??= Load();
    }

    /// <summary>Raised on the thread that changed something, after saving.</summary>
    public static event Action? Changed;

    /// <summary>Changes the settings, saves them and lets everyone know.</summary>
    public static void Update(Action<Settings> change)
    {
        Settings updated;
        bool folderChanged;
        lock (Gate)
        {
            var prev = _current ??= Load();
            updated = prev.Clone();
            change(updated);
            folderChanged = !string.Equals(prev.GameFolder, updated.GameFolder, StringComparison.OrdinalIgnoreCase);
            _current = updated;
            Save(updated);
        }
        if (folderChanged) TruckPilot.App.GameFolder.InvalidateCache();
        Changed?.Invoke();
    }

    public Binding KeyFor(BindAction action) => Keys != null && Keys.TryGetValue(action, out var b) && b != null ? b : Binding.None;

    public float TimeGap => Following switch { FollowDistance.Near => 1.6f, FollowDistance.Far => 3.0f, _ => 2.2f };

    private Settings Clone()
    {
        var copy = (Settings)MemberwiseClone();
        copy.Keys = new Dictionary<BindAction, Binding>(Keys);
        return copy;
    }

    private static Settings Load()
    {
        Settings s;
        try
        {
            s = File.Exists(FilePath) ? JsonSerializer.Deserialize<Settings>(File.ReadAllText(FilePath), Json) ?? new Settings() : ImportOld();
        }
        catch (Exception ex)
        {
            Console.WriteLine($"settings.json: {ex.Message}; using the defaults");
            try
            {
                if (File.Exists(FilePath)) File.Copy(FilePath, FilePath + ".bak", overwrite: true);
            }
            catch { }
            s = new Settings();
        }
        s.Keys ??= DefaultKeys();
        foreach (var (action, binding) in DefaultKeys())
            if (!s.Keys.TryGetValue(action, out var existing) || existing == null) s.Keys[action] = binding;
        if (!Enum.IsDefined(s.Theme)) s.Theme = ThemeChoice.System;
        if (!Enum.IsDefined(s.RoadSurfaces)) s.RoadSurfaces = RoadSurfaceMode.OffHighway;
        if (!Enum.IsDefined(s.Following)) s.Following = FollowDistance.Normal;
        s.Volume = float.IsFinite(s.Volume) ? Math.Clamp(s.Volume, 0, 1) : 0.8f;
        s.WheelMotorStrength = float.IsFinite(s.WheelMotorStrength) ? Math.Clamp(s.WheelMotorStrength, 0.1f, 1.0f) : 1.0f;
        s.SpeedOffsetKmh = (int)MathF.Round(Math.Clamp(s.SpeedOffsetKmh, -20, 20) / 5f) * 5;
        if (string.IsNullOrWhiteSpace(s.SoundPack)) s.SoundPack = "default";
        return s;
    }

    /// <summary>First start with this version: take over the sound choice from the old sounds.txt.</summary>
    private static Settings ImportOld()
    {
        var s = new Settings();
        string old = Path.Combine(Folder, "sounds.txt");
        if (!File.Exists(old)) return s;
        foreach (var raw in File.ReadAllLines(old))
        {
            string line = raw.Trim();
            int eq = line.IndexOf('=');
            if (line.StartsWith('#') || eq < 0) continue;
            string key = line[..eq].Trim().ToLowerInvariant(), value = line[(eq + 1)..].Trim().Trim('"');
            if (key == "pack" && value.Length > 0) s.SoundPack = value;
            else if (key == "volume" && float.TryParse(value, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float v)) s.Volume = v;
        }
        return s;
    }

    private static void Save(Settings s)
    {
        try
        {
            Directory.CreateDirectory(Folder);
            string temp = FilePath + ".tmp";
            using (var fs = new FileStream(temp, FileMode.Create, FileAccess.Write, FileShare.None))
            {
                JsonSerializer.Serialize(fs, s, Json);
                fs.Flush(flushToDisk: true);
            }
            File.Move(temp, FilePath, overwrite: true);
        }
        catch (Exception ex) { Console.WriteLine($"settings.json not saved: {ex.Message}"); }
    }

    /// <summary>Whether Windows apps are set to dark (Settings, Personalisation, Colours).</summary>
    public static bool SystemUsesDark()
    {
        try
        {
            using var key = Registry.CurrentUser.OpenSubKey(@"Software\Microsoft\Windows\CurrentVersion\Themes\Personalize");
            return key?.GetValue("AppsUseLightTheme") is int light && light == 0;
        }
        catch { return true; }
    }

    public bool DarkNow => Theme switch { ThemeChoice.Dark => true, ThemeChoice.Light => false, _ => SystemUsesDark() };
}

/// <summary>Finds Euro Truck Simulator 2 on this computer: the folder from the settings, or Steam's libraries.</summary>
internal static class GameFolder
{
    public const string SteamFolderName = "Euro Truck Simulator 2";

    public static bool Looks(string? dir) => dir != null && File.Exists(Path.Combine(dir, "base_map.scs")) && File.Exists(Path.Combine(dir, "def.scs"));

    private static readonly object CacheGate = new();
    private static string? _cachedDir;
    private static long _cachedAtMs;

    public static void InvalidateCache() { lock (CacheGate) { _cachedDir = null; _cachedAtMs = 0; } }

    public static string? Find()
    {
        if (Environment.GetEnvironmentVariable("ETS2_DIR") is { Length: > 0 } env && Looks(env)) return env;
        if (Looks(Settings.Current.GameFolder)) return Settings.Current.GameFolder;
        long now = Environment.TickCount64;
        lock (CacheGate)
        {
            if (_cachedDir != null)
            {
                if (Looks(_cachedDir)) return _cachedDir;
                _cachedDir = null;
                _cachedAtMs = 0;
            }
            // Avoid hitting Registry + libraryfolders.vdf every 1 s when the game isn't installed; retry every 10 s.
            if (_cachedAtMs != 0 && now - _cachedAtMs < 10_000) return _cachedDir;
        }
        string? discovered = null;
        foreach (var library in SteamLibraries())
        {
            string dir = Path.Combine(library, "steamapps", "common", SteamFolderName);
            if (Looks(dir)) { discovered = ActualCase(dir); break; }
        }
        lock (CacheGate) { _cachedDir = discovered; _cachedAtMs = now; }
        return discovered;
    }

    /// <summary>The path as the folders are really spelled (Steam keeps its own path in lower case).</summary>
    private static string ActualCase(string path)
    {
        try
        {
            var full = Path.GetFullPath(path);
            string root = Path.GetPathRoot(full)!.ToUpperInvariant();
            string result = root;
            foreach (var part in full[root.Length..].Split(Path.DirectorySeparatorChar, StringSplitOptions.RemoveEmptyEntries))
            {
                var match = Directory.EnumerateFileSystemEntries(result, part).FirstOrDefault();
                result = match ?? Path.Combine(result, part);
            }
            return result;
        }
        catch { return path; }
    }

    /// <summary>Where the game plugin goes.</summary>
    public static string PluginFolder(string gameDir) => Path.Combine(gameDir, "bin", "win_x64", "plugins");

    /// <summary>Steam's install folder and every library folder listed in its libraryfolders.vdf.</summary>
    public static IEnumerable<string> SteamLibraries()
    {
        var found = new List<string>();
        string? steam = null;
        try
        {
            using var key = Registry.CurrentUser.OpenSubKey(@"Software\Valve\Steam");
            steam = (key?.GetValue("SteamPath") as string)?.Replace('/', '\\');
        }
        catch { }
        if (string.IsNullOrWhiteSpace(steam))
        {
            try
            {
                using var key = Registry.LocalMachine.OpenSubKey(@"SOFTWARE\WOW6432Node\Valve\Steam");
                steam = (key?.GetValue("InstallPath") as string)?.Replace('/', '\\');
            }
            catch { }
        }
        if (string.IsNullOrWhiteSpace(steam)) steam = @"C:\Program Files (x86)\Steam";
        found.Add(steam);
        foreach (string vdf in new[] { Path.Combine(steam, "steamapps", "libraryfolders.vdf"), Path.Combine(steam, "config", "libraryfolders.vdf") })
        {
            try
            {
                if (!File.Exists(vdf)) continue;
                foreach (var line in File.ReadAllLines(vdf))
                {
                    // "path"		"D:\\SteamLibrary"
                    var parts = line.Trim().Split('"', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries).Where(p => p.Length > 0).ToArray();
                    if (parts.Length == 2 && parts[0].Equals("path", StringComparison.OrdinalIgnoreCase))
                        found.Add(parts[1].Replace(@"\\", @"\").Replace('/', '\\'));
                }
            }
            catch { }
        }
        return found.Distinct(StringComparer.OrdinalIgnoreCase);
    }
}
