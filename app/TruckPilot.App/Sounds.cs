using System.Diagnostics;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.Json;
using NAudio.Vorbis;
using NAudio.Wave;
using NAudio.Wave.SampleProviders;

namespace TruckPilot.App;

/// <summary>Everything TruckPilot can make a sound for.</summary>
internal enum SoundEvent
{
    Engage, Disengage, OverrideDisengage, TakeOver, LaneChangeStart, LaneChangeAbort,
    NoaEngage, NoaEnding, Arrived, TrafficControlStop, Proceed, SpeedSet,
}

/// <summary>
/// The sounds TruckPilot plays. The built-in ones are made right here in code (soft bell-like synth tones; no
/// recorded or third-party audio). A sound pack can replace any of them: a folder in
/// Documents\TruckPilot\SoundPacks\&lt;name&gt;\ with a pack.json naming a .wav, .mp3 or .ogg file per event (see the
/// README.txt written into that folder). Which pack is used and the master volume are in
/// %LOCALAPPDATA%\TruckPilot\sounds.txt. A pack file that is missing or cannot be read falls back to the built-in
/// sound for that event; problems go to %LOCALAPPDATA%\TruckPilot\logs\sounds.log. No sound device: stays silent.
///
/// Playback is one output stream (NAudio WaveOutEvent) fed by a mixer at a fixed format, so sounds can overlap.
/// Every sound is decoded once, converted to that format and kept in memory.
/// </summary>
internal static class Sounds
{
    private const int Rate = 44100;
    private const float MaxSeconds = 20;                    // longer pack files are cut
    private static readonly WaveFormat Format = WaveFormat.CreateIeeeFloatWaveFormat(Rate, 2);

    /// <summary>Event names as written in pack.json, with what each one is for (also used in README.txt).</summary>
    public static readonly (SoundEvent Event, string Key, string About)[] Events =
    [
        (SoundEvent.Engage, "engage", "TruckPilot starts steering"),
        (SoundEvent.Disengage, "disengage", "TruckPilot stops steering (switched off by the driver)"),
        (SoundEvent.OverrideDisengage, "override_disengage", "TruckPilot lets go because the driver steered or braked"),
        (SoundEvent.TakeOver, "takeover_alarm", "urgent: take over the truck now (should be about 1.5 s)"),
        (SoundEvent.LaneChangeStart, "lane_change_start", "a lane change begins"),
        (SoundEvent.LaneChangeAbort, "lane_change_abort", "a lane change is cancelled or refused"),
        (SoundEvent.NoaEngage, "noa_engage", "navigation (route following) starts"),
        (SoundEvent.NoaEnding, "noa_ending", "navigation is about to end"),
        (SoundEvent.Arrived, "arrived", "arrived at the destination"),
        (SoundEvent.TrafficControlStop, "traffic_control_stop", "stopping for a traffic light or stop sign"),
        (SoundEvent.Proceed, "proceed", "going again after a stop"),
        (SoundEvent.SpeedSet, "speed_set", "set speed changed"),
    ];

    private static string AppData => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "TruckPilot");
    public static string SettingsPath => Path.Combine(AppData, "sounds.txt");
    private static string LogPath => Path.Combine(AppData, "logs", "sounds.log");
    /// <summary>Documents\TruckPilot\SoundPacks (or the folder in TRUCKPILOT_SOUNDPACKS, for testing).</summary>
    public static string PacksFolder => Environment.GetEnvironmentVariable("TRUCKPILOT_SOUNDPACKS") is { Length: > 0 } dir
        ? dir : Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "TruckPilot", "SoundPacks");
    private const string ExportName = "default-export";

    private sealed record Clip(float[] Samples, float Volume, int DelayMs, string Source);

    private static readonly object LoadGate = new(), OutputGate = new(), LogGate = new();
    private static volatile Clip?[]? _clips;
    private static float _master = 0.8f;
    private static string _pack = "default";
    private static string? _packOverride;
    private static readonly MixingSampleProvider Mixer = new(Format) { ReadFully = true };
    private static WaveOutEvent? _out;
    private static long _retryAt;
    private static int _warming;
    private static bool _logStarted;
    private static Action<string>? _echo;

    /// <summary>Plays the sound for an autopilot chime; Chime.None only gets the sounds ready (cheap to call often).</summary>
    public static void Play(Chime chime)
    {
        switch (chime)
        {
            case Chime.Engage: Play(SoundEvent.Engage); break;
            case Chime.Disengage: Play(SoundEvent.Disengage); break;
            case Chime.TakeOver: Play(SoundEvent.TakeOver); break;
            case Chime.LaneChange: Play(SoundEvent.LaneChangeStart); break;
            case Chime.NoaEnding: Play(SoundEvent.NoaEnding); break;
            case Chime.Arrived: Play(SoundEvent.Arrived); break;
            case Chime.NoaEngage: Play(SoundEvent.NoaEngage); break;
            case Chime.SpeedSet: Play(SoundEvent.SpeedSet); break;
            default:
                if (_clips == null && Interlocked.Exchange(ref _warming, 1) == 0)
                    ThreadPool.QueueUserWorkItem(_ => { try { Load(); Output(); } catch (Exception ex) { Log($"start: {ex.Message}"); } });
                break;
        }
    }

    /// <summary>Starts the sound for an event and returns at once; sounds may overlap.</summary>
    public static void Play(SoundEvent e)
    {
        if (_clips != null && _out != null) PlayNow(e);
        else ThreadPool.QueueUserWorkItem(_ => PlayNow(e));      // first sound: loading must not hold up the caller
    }

    private static void PlayNow(SoundEvent e)
    {
        try
        {
            var clip = Load()[(int)e];
            if (clip == null || clip.Samples.Length == 0) return;
            float volume = clip.Volume * _master;
            if (volume <= 0 || !Output()) return;
            Mixer.AddMixerInput(new ClipReader(clip.Samples, volume, clip.DelayMs * Rate / 1000 * 2));
        }
        catch (Exception ex) { Log($"playing {e}: {ex.Message}"); }
    }

    /// <summary>Opens the sound device the first time (and again a while after it failed or went away).</summary>
    private static bool Output()
    {
        lock (OutputGate)
        {
            if (_out != null) return true;
            if (Environment.TickCount64 < _retryAt) return false;
            var device = new WaveOutEvent { DesiredLatency = 120, NumberOfBuffers = 3 };
            try
            {
                device.Init(Mixer, convertTo16Bit: true);
                device.PlaybackStopped += (_, a) =>
                {
                    if (a.Exception != null) Log($"sound device stopped: {a.Exception.Message}");
                    bool lost;
                    lock (OutputGate) { lost = _out == device; if (lost) { _out = null; _retryAt = Environment.TickCount64 + 5000; } }
                    if (lost) try { device.Dispose(); } catch { }        // stopped by itself (device gone); else whoever stopped it disposes
                };
                device.Play();
                _out = device;
                return true;
            }
            catch (Exception ex)
            {
                if (_retryAt == 0) Log($"no sound device ({ex.Message}); staying silent");
                _retryAt = Environment.TickCount64 + 10000;
                try { device.Dispose(); } catch { }
                return false;
            }
        }
    }

    // ---------------------------------------------------------------- loading

    private static Clip?[] Load()
    {
        if (_clips is { } ready) return ready;
        lock (LoadGate)
        {
            if (_clips is { } done) return done;
            try { WriteHelpFiles(force: false); } catch (Exception ex) { Log($"could not write the SoundPacks help files: {ex.Message}"); }
            ReadSettings();
            var defaults = BuiltIn();
            var clips = (Clip?[])defaults.Clone();
            string pack = _packOverride ?? _pack;
            if (!string.Equals(pack, "default", StringComparison.OrdinalIgnoreCase) && pack.Length > 0)
            {
                try { LoadPack(Path.Combine(PacksFolder, pack), defaults, clips); }
                catch (Exception ex) { Log($"sound pack '{pack}': {ex.Message}; using the built-in sounds"); clips = (Clip?[])defaults.Clone(); }
            }
            _clips = clips;
            return clips;
        }
    }

    private static void ReadSettings()
    {
        try
        {
            if (!File.Exists(SettingsPath))
            {
                Directory.CreateDirectory(AppData);
                File.WriteAllText(SettingsPath,
                    "# TruckPilot sounds. Restart TruckPilot after changing this file.\r\n" +
                    "# pack   = the name of a folder in Documents\\TruckPilot\\SoundPacks, or default for the built-in sounds\r\n" +
                    "#          (see the README.txt in that folder for how to make a pack)\r\n" +
                    "# volume = master volume, from 0 (silent) to 1 (full)\r\n" +
                    "pack=default\r\nvolume=0.8\r\n");
            }
            foreach (var raw in File.ReadAllLines(SettingsPath))
            {
                string line = raw.Trim();
                if (line.Length == 0 || line[0] == '#') continue;
                int eq = line.IndexOf('=');
                if (eq < 0) continue;
                string key = line[..eq].Trim().ToLowerInvariant(), value = line[(eq + 1)..].Trim().Trim('"');
                if (key == "pack") _pack = value.Length == 0 ? "default" : value;
                else if (key == "volume")
                {
                    if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float v)) _master = Math.Clamp(v, 0, 1);
                    else Log($"sounds.txt: volume '{value}' is not a number, using {_master.ToString(CultureInfo.InvariantCulture)}");
                }
            }
        }
        catch (Exception ex) { Log($"sounds.txt: {ex.Message}; using pack=default, volume=0.8"); }
    }

    private static void LoadPack(string dir, Clip?[] defaults, Clip?[] clips)
    {
        string json = Path.Combine(dir, "pack.json");
        if (!Directory.Exists(dir)) throw new IOException($"folder {dir} not found");
        if (!File.Exists(json)) throw new IOException($"no pack.json in {dir}");
        using var doc = JsonDocument.Parse(File.ReadAllText(json), new JsonDocumentOptions { AllowTrailingCommas = true, CommentHandling = JsonCommentHandling.Skip });
        var root = doc.RootElement;
        if (root.ValueKind != JsonValueKind.Object) throw new FormatException("pack.json must be an object { ... }");
        string name = Path.GetFileName(dir);
        float packVolume = 1;
        if (root.TryGetProperty("volume", out var pv)) packVolume = Volume(pv, $"{name}: volume");

        // the events may be listed under "sounds" or straight in the top level
        var entries = new List<JsonProperty>();
        foreach (var p in root.EnumerateObject())
        {
            if (p.Name == "sounds" && p.Value.ValueKind == JsonValueKind.Object) entries.AddRange(p.Value.EnumerateObject());
            else if (p.Name is not ("volume" or "name" or "author" or "description" or "version" or "sounds")) entries.Add(p);
        }
        for (int i = 0; i < clips.Length; i++)
            if (clips[i] is { } d) clips[i] = d with { Volume = d.Volume * packVolume };

        foreach (var p in entries)
        {
            int index = Array.FindIndex(Events, x => string.Equals(x.Key, p.Name, StringComparison.OrdinalIgnoreCase));
            if (index < 0) { Log($"{name}: unknown event '{p.Name}' ignored (known: {string.Join(", ", Events.Select(x => x.Key))})"); continue; }
            var ev = Events[index];
            string? file; float volume = 1; int delay = 0; bool hasFile = true;
            switch (p.Value.ValueKind)
            {
                case JsonValueKind.String: file = p.Value.GetString(); break;
                case JsonValueKind.Null: file = null; break;
                case JsonValueKind.Object:
                    hasFile = p.Value.TryGetProperty("file", out var f);
                    file = hasFile && f.ValueKind == JsonValueKind.String ? f.GetString() : null;
                    if (p.Value.TryGetProperty("volume", out var v)) volume = Volume(v, $"{name}: {ev.Key}.volume");
                    if (p.Value.TryGetProperty("delay_ms", out var dl))
                    {
                        if (dl.ValueKind == JsonValueKind.Number && dl.TryGetDouble(out double ms)) delay = (int)Math.Clamp(ms, 0, 10000);
                        else Log($"{name}: {ev.Key}.delay_ms is not a number, ignored");
                    }
                    break;
                default: Log($"{name}: {ev.Key} should be a file name or {{ \"file\": ... }}; using the built-in sound"); continue;
            }
            var builtIn = defaults[(int)ev.Event]!;
            if (!hasFile) { clips[(int)ev.Event] = builtIn with { Volume = builtIn.Volume * packVolume * volume, DelayMs = delay }; continue; }
            if (string.IsNullOrWhiteSpace(file)) { clips[(int)ev.Event] = null; continue; }          // "" or null: this event is silent
            try
            {
                clips[(int)ev.Event] = new Clip(Decode(Path.Combine(dir, file)), packVolume * volume, delay, Path.Combine(name, file));
            }
            catch (Exception ex)
            {
                Log($"{name}: {ev.Key}: cannot use '{file}' ({ex.Message}); using the built-in sound");
                clips[(int)ev.Event] = builtIn with { Volume = builtIn.Volume * packVolume, Source = $"built-in (instead of {file})" };
            }
        }
    }

    private static float Volume(JsonElement e, string what)
    {
        if (e.ValueKind == JsonValueKind.Number && e.TryGetDouble(out double v)) return (float)Math.Clamp(v, 0, 1);
        Log($"{what} is not a number from 0 to 1, using 1");
        return 1;
    }

    /// <summary>A .wav, .mp3 or .ogg file as stereo samples at the mixer's rate.</summary>
    private static float[] Decode(string path)
    {
        if (!File.Exists(path)) throw new FileNotFoundException("file not found");
        string ext = Path.GetExtension(path).ToLowerInvariant();
        using WaveStream reader = ext switch
        {
            ".ogg" => new VorbisWaveReader(path),
            ".wav" or ".mp3" => new AudioFileReader(path),
            _ => throw new NotSupportedException("only .wav, .mp3 and .ogg files can be used"),
        };
        var source = (ISampleProvider)reader;
        int channels = source.WaveFormat.Channels, rate = source.WaveFormat.SampleRate;
        if (channels < 1 || rate < 4000) throw new InvalidDataException("unusual audio format");
        var raw = ReadAll(source, (int)(MaxSeconds * rate) * channels);
        if (raw.Length == (int)(MaxSeconds * rate) * channels) Log($"{path}: longer than {MaxSeconds} s, cut short");

        int frames = raw.Length / channels;
        var stereo = new float[frames * 2];
        for (int i = 0; i < frames; i++)
        {
            stereo[2 * i] = raw[i * channels];
            stereo[2 * i + 1] = raw[i * channels + (channels > 1 ? 1 : 0)];
        }
        if (rate == Rate) return stereo;
        var resampled = new WdlResamplingSampleProvider(new ArrayReader(stereo, WaveFormat.CreateIeeeFloatWaveFormat(rate, 2)), Rate);
        return ReadAll(resampled, int.MaxValue);
    }

    private static float[] ReadAll(ISampleProvider source, int max)
    {
        var all = new List<float>();
        var buffer = new float[16384];
        int n;
        while (all.Count < max && (n = source.Read(buffer, 0, Math.Min(buffer.Length, max - all.Count))) > 0)
            all.AddRange(buffer.AsSpan(0, n));
        if (all.Count % source.WaveFormat.Channels != 0) all.RemoveRange(all.Count - all.Count % source.WaveFormat.Channels, all.Count % source.WaveFormat.Channels);
        return all.ToArray();
    }

    private sealed class ArrayReader(float[] samples, WaveFormat format) : ISampleProvider
    {
        private int _pos;
        public WaveFormat WaveFormat => format;
        public int Read(float[] buffer, int offset, int count)
        {
            int n = Math.Min(count, samples.Length - _pos);
            Array.Copy(samples, _pos, buffer, offset, n);
            _pos += n;
            return n;
        }
    }

    /// <summary>One playing sound: silence for the delay, then the samples at a volume. Ends (and leaves the mixer) when done.</summary>
    private sealed class ClipReader(float[] samples, float volume, int delaySamples) : ISampleProvider
    {
        private int _pos = -delaySamples;
        public WaveFormat WaveFormat => Format;
        public int Read(float[] buffer, int offset, int count)
        {
            int n = 0;
            while (n < count && _pos < 0) { buffer[offset + n++] = 0; _pos++; }
            int take = Math.Min(count - n, samples.Length - _pos);
            for (int i = 0; i < take; i++) buffer[offset + n + i] = samples[_pos + i] * volume;
            _pos += take;
            return n + take;
        }
    }

    // ---------------------------------------------------------------- the built-in sounds

    private const double D5 = 587.33, E5 = 659.25, Fs5 = 739.99, G5 = 783.99, A5 = 880, B4 = 493.88, C5 = 523.25,
        G4 = 392, C6 = 1046.5, D6 = 1174.66, E6 = 1318.51, A6 = 1760;

    /// <summary>One note: when it starts, its pitch, how long it rings, loudness, how fast it fades (seconds to about a third).</summary>
    private readonly record struct Note(double At, double Hz, double Length, double Gain = 1, double Decay = 0.25);

    private static Clip?[] BuiltIn()
    {
        var clips = new Clip?[Events.Length];
        void Set(SoundEvent e, float[] mono, double peak) => clips[(int)e] = new Clip(Stereo(mono, peak), 1, 0, "built-in");
        Set(SoundEvent.Engage, Bell(new(0, D5, 0.35), new(0.11, A5, 0.6)), 0.5);
        Set(SoundEvent.Disengage, Bell(new(0, A5, 0.35), new(0.11, D5, 0.6)), 0.5);
        Set(SoundEvent.OverrideDisengage, Bell(new(0, A5, 0.25, 1, 0.12), new(0.08, Fs5, 0.25, 1, 0.12), new(0.16, D5, 0.55, 1, 0.2)), 0.5);
        Set(SoundEvent.TakeOver, Alarm(), 0.62);
        Set(SoundEvent.LaneChangeStart, Bell(new(0, E6, 0.09, 0.8, 0.03), new(0.075, A6, 0.14, 0.6, 0.04)), 0.3);
        Set(SoundEvent.LaneChangeAbort, Bell(new(0, B4, 0.13, 1, 0.05), new(0.15, B4, 0.25, 1, 0.07)), 0.42);
        Set(SoundEvent.NoaEngage, Bell(new(0, D5, 0.4), new(0.09, Fs5, 0.4), new(0.18, A5, 0.4), new(0.27, D6, 0.8, 1, 0.3)), 0.5);
        Set(SoundEvent.NoaEnding, Bell(new(0, E6, 0.25, 1, 0.1), new(0.16, C6, 0.3, 1, 0.12), new(0.42, E6, 0.25, 1, 0.1), new(0.58, C6, 0.5, 1, 0.18)), 0.42);
        Set(SoundEvent.Arrived, Bell(new(0, C5, 1.3, 0.6, 0.5), new(0.12, E5, 1.2, 0.6, 0.5), new(0.24, G5, 1.1, 0.6, 0.45), new(0.36, C6, 1.3, 0.8, 0.45)), 0.5);
        Set(SoundEvent.TrafficControlStop, Bell(new(0, G4, 0.6, 1, 0.22), new(0, D5, 0.6, 0.5, 0.2)), 0.45);
        Set(SoundEvent.Proceed, Bell(new(0, G5, 0.16, 1, 0.07), new(0.07, D6, 0.4, 1, 0.15)), 0.42);
        Set(SoundEvent.SpeedSet, Bell(new Note(0, E6, 0.18, 1, 0.05)), 0.3);
        return clips;
    }

    /// <summary>Soft bell-like notes: a few harmonics that fade faster than the fundamental, a gentle attack, no clicks.</summary>
    private static float[] Bell(params Note[] notes)
    {
        double end = notes.Max(n => n.At + n.Length) + 0.02;
        var buffer = new float[(int)(end * Rate)];
        (double Ratio, double Gain, double DecayScale)[] partials = [(1, 1, 1), (2, 0.28, 0.6), (3, 0.08, 0.4), (4.2, 0.03, 0.25)];
        foreach (var note in notes)
        {
            int start = (int)(note.At * Rate), length = (int)(note.Length * Rate);
            for (int i = 0; i < length && start + i < buffer.Length; i++)
            {
                double t = (double)i / Rate;
                double attack = Math.Min(1, t / 0.006), release = Math.Min(1, (note.Length - t) / 0.025);
                double sum = 0;
                foreach (var (ratio, gain, decayScale) in partials)
                    if (note.Hz * ratio < Rate / 2.2)
                        sum += gain * Math.Exp(-t / (note.Decay * decayScale)) * Math.Sin(2 * Math.PI * note.Hz * ratio * t);
                buffer[start + i] += (float)(sum * note.Gain * attack * release);
            }
        }
        return buffer;
    }

    /// <summary>The take-over alarm: an insistent two-tone pulse repeated for 1.5 s; bright but not a raw square wave.</summary>
    private static float[] Alarm()
    {
        const double cycle = 0.25, pulse = 0.1;
        var buffer = new float[(int)(1.5 * Rate)];
        for (int c = 0; c < 6; c++)
            for (int k = 0; k < 2; k++)
            {
                double hz = k == 0 ? D6 : A5;
                int start = (int)((c * cycle + k * 0.12) * Rate), length = (int)(pulse * Rate);
                for (int i = 0; i < length && start + i < buffer.Length; i++)
                {
                    double t = (double)i / Rate;
                    double env = Math.Min(1, t / 0.004) * Math.Min(1, (pulse - t) / 0.012) * Math.Exp(-t / 0.35);
                    double w = 2 * Math.PI * hz * t;
                    buffer[start + i] += (float)(env * (Math.Sin(w) + 0.25 * Math.Sin(2 * w) + 0.18 * Math.Sin(3 * w)));
                }
            }
        return buffer;
    }

    private static float[] Stereo(float[] mono, double peak)
    {
        float max = mono.Max(MathF.Abs);
        float scale = max > 0 ? (float)(peak / max) : 0;
        var stereo = new float[mono.Length * 2];
        for (int i = 0; i < mono.Length; i++) stereo[2 * i] = stereo[2 * i + 1] = mono[i] * scale;
        return stereo;
    }

    // ---------------------------------------------------------------- help files and the default-export template

    /// <summary>Writes README.txt and the default-export pack into the SoundPacks folder (only what is missing, unless forced).</summary>
    public static void WriteHelpFiles(bool force)
    {
        Directory.CreateDirectory(PacksFolder);
        string readme = Path.Combine(PacksFolder, "README.txt");
        if (force || !File.Exists(readme)) File.WriteAllText(readme, Readme());
        string export = Path.Combine(PacksFolder, ExportName);
        if (!force && Directory.Exists(export)) return;
        Directory.CreateDirectory(export);
        var clips = BuiltIn();
        var json = new StringBuilder("{\r\n  \"name\": \"TruckPilot built-in sounds (exported as a template)\",\r\n  \"volume\": 1.0,\r\n  \"sounds\": {\r\n");
        for (int i = 0; i < Events.Length; i++)
        {
            var (ev, key, _) = Events[i];
            using (var w = new WaveFileWriter(Path.Combine(export, key + ".wav"), new WaveFormat(Rate, 16, 2)))
                w.WriteSamples(clips[(int)ev]!.Samples, 0, clips[(int)ev]!.Samples.Length);
            json.Append($"    \"{key}\": {{ \"file\": \"{key}.wav\", \"volume\": 1.0, \"delay_ms\": 0 }}{(i < Events.Length - 1 ? "," : "")}\r\n");
        }
        json.Append("  }\r\n}\r\n");
        File.WriteAllText(Path.Combine(export, "pack.json"), json.ToString());
    }

    private static string Readme()
    {
        var s = new StringBuilder();
        s.Append("TruckPilot sound packs\r\n======================\r\n\r\n");
        s.Append("Each folder here is a sound pack. To use one, open\r\n    ").Append(SettingsPath).Append("\r\n");
        s.Append("and set   pack=<folder name>   (pack=default = the built-in sounds), and   volume=0.8   for the master\r\n");
        s.Append("volume (0 = silent, 1 = full). Then restart TruckPilot.\r\n\r\n");
        s.Append("Making a pack\r\n-------------\r\n");
        s.Append("1. Copy the folder \"").Append(ExportName).Append("\" (the built-in sounds as .wav files) and give the copy a new name.\r\n");
        s.Append("2. Put your own sound files in it: .wav, .mp3 or .ogg, at most ").Append(MaxSeconds).Append(" seconds each. Short is best.\r\n");
        s.Append("3. Edit pack.json so each event names its file. Example:\r\n\r\n");
        s.Append("    {\r\n      \"name\": \"My pack\",\r\n      \"volume\": 0.9,\r\n      \"sounds\": {\r\n");
        s.Append("        \"engage\": \"my_engage.mp3\",\r\n");
        s.Append("        \"disengage\": { \"file\": \"bye.ogg\", \"volume\": 0.6 },\r\n");
        s.Append("        \"lane_change_start\": { \"file\": \"tick.wav\", \"delay_ms\": 150 },\r\n");
        s.Append("        \"speed_set\": \"\"\r\n      }\r\n    }\r\n\r\n");
        s.Append("   - \"volume\" at the top (optional) is for the whole pack, 0 to 1.\r\n");
        s.Append("   - Per event, either just the file name, or { \"file\": ..., \"volume\": 0 to 1, \"delay_ms\": wait before playing }.\r\n");
        s.Append("   - An empty file name (\"\") makes that event silent.\r\n");
        s.Append("   - Events left out of pack.json, and files that are missing or cannot be read, use the built-in sound.\r\n");
        s.Append("     Problems are written to ").Append(LogPath).Append("\r\n\r\n");
        s.Append("Events\r\n------\r\n");
        foreach (var (_, key, about) in Events) s.Append("    ").Append(key.PadRight(22)).Append(about).Append("\r\n");
        s.Append("\r\nTo try a pack without driving, run in a command prompt:\r\n    TruckPilot.exe --sounds <folder name>\r\n");
        s.Append("It lists the packs found and plays every event once. TruckPilot.exe --sounds export writes this file and\r\n");
        s.Append("the \"").Append(ExportName).Append("\" folder again (overwriting them).\r\n\r\n");
        s.Append("Only use sounds you made yourself or are allowed to use.\r\n");
        return s.ToString();
    }

    // ---------------------------------------------------------------- log and the --sounds test

    private static void Log(string message)
    {
        _echo?.Invoke("  ! " + message);
        Debug.WriteLine("sounds: " + message);
        lock (LogGate)
        {
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(LogPath)!);
                string line = $"{DateTime.Now:yyyy-MM-dd HH:mm:ss} {message}\r\n";
                if (_logStarted) File.AppendAllText(LogPath, line); else File.WriteAllText(LogPath, line);     // a fresh log each run
                _logStarted = true;
            }
            catch { }
        }
    }

    [DllImport("kernel32.dll")] private static extern bool AttachConsole(int processId);

    /// <summary>TruckPilot.exe --sounds [pack | export]: lists the packs and plays every event once, or rewrites the template.</summary>
    public static int RunTest(string[] args)
    {
        if (!Console.IsOutputRedirected) AttachConsole(-1);         // a windowed exe: borrow the console it was started from
        _echo = Console.WriteLine;
        string? arg = args.Length > 1 ? args[1] : null;
        if (string.Equals(arg, "export", StringComparison.OrdinalIgnoreCase))
        {
            WriteHelpFiles(force: true);
            Console.WriteLine($"wrote {Path.Combine(PacksFolder, "README.txt")} and {Path.Combine(PacksFolder, ExportName)}");
            return 0;
        }
        _packOverride = arg;
        var clips = Load();
        Console.WriteLine($"settings: {SettingsPath} (pack={_pack}, volume={_master.ToString(CultureInfo.InvariantCulture)})");
        Console.WriteLine($"sound packs in {PacksFolder}:");
        foreach (var dir in Directory.Exists(PacksFolder) ? Directory.GetDirectories(PacksFolder) : [])
            Console.WriteLine($"  {Path.GetFileName(dir)}{(File.Exists(Path.Combine(dir, "pack.json")) ? "" : "   (no pack.json)")}");
        Console.WriteLine($"playing: {_packOverride ?? _pack}");
        if (!Output()) Console.WriteLine("  (no sound device: nothing will be heard)");
        foreach (var (ev, key, _) in Events)
        {
            var clip = clips[(int)ev];
            Console.WriteLine(clip == null ? $"  {key,-22} silent" :
                FormattableString.Invariant($"  {key,-22} {clip.Source} ({clip.Samples.Length / 2.0 / Rate:0.00} s, volume {clip.Volume * _master:0.00}{(clip.DelayMs > 0 ? $", delay {clip.DelayMs} ms" : "")})"));
            PlayNow(ev);
            double seconds = clip == null ? 0 : clip.DelayMs / 1000.0 + clip.Samples.Length / 2.0 / Rate;
            Thread.Sleep((int)(Math.Max(1.5, seconds + 0.3) * 1000));
        }
        WaveOutEvent? device;
        lock (OutputGate) { device = _out; _out = null; }
        if (device != null)
        {
            using var stopped = new ManualResetEventSlim();
            device.PlaybackStopped += (_, _) => stopped.Set();
            device.Stop();
            stopped.Wait(2000);         // let the playback thread finish before the device is closed
            device.Dispose();
        }
        Console.WriteLine("done");
        return 0;
    }
}
