using System.Net.Http;

namespace TruckPilot.App;

/// <summary>
/// The optional "Tesla" sound pack. The sounds are Tesla's, so TruckPilot does not carry them: when the player picks
/// the pack, it downloads them from Tesla's online owner's manual into Documents\TruckPilot\SoundPacks\Tesla, where
/// it is a sound pack like any other. A Tesla pack that is already there is used as it is.
/// </summary>
internal static class TeslaSounds
{
    public const string PackName = "Tesla";
    private const string Source = "https://service.tesla.com/docs/Public/om_media/";
    private const int MaxBytes = 2 * 1024 * 1024;

    /// <summary>Event names as in pack.json, and the file on Tesla's site. Events not listed use the built-in sound.</summary>
    private static readonly (string Key, string File)[] Files =
    [
        ("engage", "autosteer_enabled.mp3"),
        ("disengage", "autosteer_disabled.mp3"),
        ("takeover_alarm", "autopilot_alert.mp3"),
        ("noa_engage", "noa_enabled.mp3"),
        ("noa_ending", "noa_disabled.mp3"),
    ];

    private static string Folder => Path.Combine(Sounds.PacksFolder, PackName);
    public static bool Installed => File.Exists(Path.Combine(Folder, "pack.json"));

    /// <summary>Downloads the pack. Returns null when it is ready, else what went wrong (for the user).</summary>
    public static async Task<string?> Install()
    {
        if (Installed) return null;
        string temp = Path.Combine(Path.GetTempPath(), "TruckPilot-sounds-" + Guid.NewGuid().ToString("N"));
        try
        {
            Directory.CreateDirectory(temp);
            using (var http = new HttpClient { Timeout = TimeSpan.FromSeconds(20), MaxResponseContentBufferSize = MaxBytes })
                foreach (var (_, file) in Files)
                {
                    string path = Path.Combine(temp, file);
                    await File.WriteAllBytesAsync(path, await http.GetByteArrayAsync(Source + file).ConfigureAwait(false)).ConfigureAwait(false);
                    Sounds.CheckReadable(path);             // not, say, an error page
                }
            Directory.CreateDirectory(Folder);
            foreach (var (_, file) in Files)
            {
                string target = Path.Combine(Folder, file);
                if (!File.Exists(target)) File.Copy(Path.Combine(temp, file), target);
            }
            // Last, because a folder counts as a sound pack once it has a pack.json.
            string sounds = string.Join(",\r\n", Files.Select(f => $"    \"{f.Key}\": \"{f.File}\""));
            await File.WriteAllTextAsync(Path.Combine(Folder, "pack.json"),
                $"{{\r\n  \"name\": \"{PackName}\",\r\n  \"description\": \"Downloaded from Tesla's online owner's manual\",\r\n  \"sounds\": {{\r\n{sounds}\r\n  }}\r\n}}\r\n").ConfigureAwait(false);
            return null;
        }
        catch (Exception ex) when (ex is HttpRequestException or TaskCanceledException)
        {
            Sounds.Log($"Tesla sounds: {ex.Message}");
            return "The Tesla sounds could not be downloaded. Check the internet connection and try again.";
        }
        catch (Exception ex)
        {
            Sounds.Log($"Tesla sounds: {ex.Message}");
            return $"The Tesla sounds could not be set up: {ex.Message}";
        }
        finally
        {
            try { Directory.Delete(temp, recursive: true); } catch { }
        }
    }
}
