using System.Numerics;
using TruckPilot.Ipc;

namespace TruckPilot.App;

internal enum TrailerBody { Box, Flat, LowBed, Tank, Dolly }

/// <summary>
/// The shape of one of the truck's own trailers, in its own coordinates: x = right, y = ahead, z = up, meters from
/// the game's reference point of the trailer (which is on the ground, about halfway along a standard trailer).
/// </summary>
/// <param name="Hook">Where it is hitched (kingpin or drawbar eye), meters ahead.</param>
/// <param name="Axles">Where its axles are, meters ahead (negative: behind the reference point).</param>
/// <param name="Deck">Height of the floor or frame top; <paramref name="Tall"/> is the top of the body.</param>
/// <param name="Estimated">Size guessed (no configuration from the plugin): a standard 13.6 m box trailer.</param>
internal sealed record TrailerShape(float Front, float Rear, float HalfWidth, float Deck, float Tall, TrailerBody Body,
    float[] Axles, float WheelRadius, float Hook, bool Estimated)
{
    /// <summary>A standard 13.6 m curtain or box semitrailer. The kingpin sits 5.51 m ahead of the reference point
    /// (measured in the game on 2026-11-25 from where truck and trailer were while turning), 1.3 m behind the front;
    /// three axles 1.31 m apart, the middle one 7.7 m behind the kingpin, as on common European trailers.</summary>
    public static readonly TrailerShape Standard = new(6.81f, -6.8f, 1.275f, 1.15f, 4.0f, TrailerBody.Box, [-0.88f, -2.19f, -3.50f], 0.5f, 5.51f, true);

    public string Key => FormattableString.Invariant($"{Body}:{Front:0.00}:{Rear:0.00}:{HalfWidth:0.00}:{Deck:0.00}:{Tall:0.00}:{WheelRadius:0.00}:{string.Join(",", Axles.Select(a => a.ToString("0.00", System.Globalization.CultureInfo.InvariantCulture)))}");

    /// <summary>Works out the shape from what the game says about the trailer: hitch, wheels and body type.</summary>
    public static TrailerShape From(TrailerInfo t)
    {
        if (!t.HasConfig) return Standard;
        float hook = float.IsFinite(t.Hook.Z) ? -t.Hook.Z : Standard.Hook;
        if (MathF.Abs(hook) < 0.1f) hook = Standard.Hook;
        string name = (t.BodyType + " " + t.Id).ToLowerInvariant();

        // axles: wheels with the same position along the trailer (left and right) are one axle
        var axles = new List<float>();
        float radius = 0, maxWheelX = 0;
        bool hasValidWheels = false;
        foreach (var w in t.Wheels)
        {
            if (!float.IsFinite(w.X) || !float.IsFinite(w.Y) || !float.IsFinite(w.Z)) continue;
            hasValidWheels = true;
            float y = -w.Z;
            if (!axles.Any(a => MathF.Abs(a - y) < 0.2f)) axles.Add(y);
            radius = MathF.Max(radius, w.Y);
            maxWheelX = MathF.Max(maxWheelX, MathF.Abs(w.X));
        }
        axles.Sort((a, b) => b.CompareTo(a));
        radius = radius > 0.25f ? Math.Clamp(radius, 0.3f, 0.65f) : 0.5f;
        float halfWidth = hasValidWheels ? Math.Clamp(maxWheelX + 0.3f, 1.2f, 1.3f) : 1.275f;

        if (name.Contains("dolly"))
        {
            float back = axles.Count > 0 ? axles[^1] - radius - 0.3f : hook - 3f;
            return new TrailerShape(hook, back, 1.15f, 1.05f, 1.15f, TrailerBody.Dolly, axles.ToArray(), radius, hook, false);
        }

        float front = hook + 1.3f;
        float rear;
        if (axles.Count > 0)
        {
            float last = axles[^1];
            rear = last - Math.Clamp(0.33f * (hook - last), 0.8f, 3.2f);
        }
        else rear = hook - 12.3f;
        if (front - rear < 4f) rear = front - 4f;

        var body = TrailerBody.Box; float deck = 1.15f, tall = 4.0f;
        if (Has(name, "tank", "silo", "cement", "bulk")) { body = TrailerBody.Tank; deck = 1.1f; tall = 3.7f; }
        else if (Has(name, "lowbed", "lowload", "low_bed", "low_load", "lowboy")) { body = TrailerBody.LowBed; deck = 0.95f; tall = 0.95f; }
        else if (Has(name, "flat", "log", "timber", "car_tr", "cartr", "platform", "chassis")) { body = TrailerBody.Flat; deck = 1.45f; tall = 1.45f; }
        else if (Has(name, "dump", "tipper", "hopper")) { tall = 3.5f; }
        return new TrailerShape(front, rear, halfWidth, deck, tall, body, axles.ToArray(), radius, hook, false);
    }

    private static bool Has(string s, params string[] words) => words.Any(s.Contains);
}

/// <summary>One of the truck's own trailers, for the screen: where its reference point is and the way it points.</summary>
internal readonly record struct ShownTrailer(Vector2 Position, float Height, Vector2 Forward, TrailerShape Shape);

/// <summary>
/// The truck's own trailers from the game plugin. With a plugin that reports trailer configurations, every hitched
/// trailer with its real hitch and wheels; with an older plugin, only the first trailer's position, drawn as a
/// standard semitrailer.
/// </summary>
internal sealed class TrailerFeed : IDisposable
{
    private readonly TrailerReader? _reader;
    private readonly JobReader? _jobs;
    private readonly object _lock = new();
    private bool _disposed;
    private uint _cachedConfigSerial = uint.MaxValue;
    private TrailerShape[] _cachedShapes = [];
    private ShownTrailer[] _lastDetailed = [];

    public TrailerFeed()
    {
        try { _reader = new TrailerReader(); } catch { _reader = null; }
        try { _jobs = new JobReader(); } catch { _jobs = null; }
    }

    /// <summary>True when the plugin reports trailer configurations (sizes are real, not guessed).</summary>
    public bool Detailed { get; private set; }

    /// <summary>The truck's fifth-wheel hook position in truck space (x right, y up, z backward), or zero if unknown.</summary>
    public Vector3 TruckHook { get; private set; }

    public ShownTrailer[] Read()
    {
        lock (_lock) return ReadLocked();
    }

    public (ShownTrailer[] Trailers, Vector3 TruckHook) ReadWithHook()
    {
        lock (_lock) return (ReadLocked(), TruckHook);
    }

    /// <summary>How far the end of the last trailer is behind the truck's reference point, meters (0 = no trailer).</summary>
    public static float RearBehind(ShownTrailer[] trailers, Vector2 truck, Vector2 forward)
    {
        float most = 0;
        foreach (var t in trailers) most = MathF.Max(most, -Vector2.Dot(t.Position + t.Forward * t.Shape.Rear - truck, forward));
        return most;
    }

    private ShownTrailer[] ReadLocked()
    {
        if (_disposed) return [];
        if (_reader != null && _reader.PluginHasTrailers)
        {
            if (!_reader.TryRead(out var set))
            {
                // Transient seqlock contention: hold last detailed trailers instead of dropping multi-trailers to JobReader.
                return _lastDetailed;
            }
            Detailed = true;
            TruckHook = float.IsFinite(set.TruckHook.X) && float.IsFinite(set.TruckHook.Y) && float.IsFinite(set.TruckHook.Z) ? set.TruckHook : Vector3.Zero;
            if (set.ConfigSerial != _cachedConfigSerial || _cachedShapes.Length != set.Trailers.Length)
            {
                _cachedConfigSerial = set.ConfigSerial;
                _cachedShapes = new TrailerShape[set.Trailers.Length];
                for (int i = 0; i < set.Trailers.Length; i++) _cachedShapes[i] = TrailerShape.From(set.Trailers[i]);
            }
            var list = new List<ShownTrailer>();
            for (int i = 0; i < set.Trailers.Length; i++)
            {
                var t = set.Trailers[i];
                if (!t.Connected || (t.X == 0 && t.Z == 0)) break;           // the chain ends at the first one not hitched
                if (!double.IsFinite(t.X) || !double.IsFinite(t.Y) || !double.IsFinite(t.Z) || !float.IsFinite(t.Heading)) continue;
                list.Add(Shown(t.X, t.Y, t.Z, t.Heading, _cachedShapes[i]));
            }
            return _lastDetailed = list.ToArray();
        }
        Detailed = false;
        if (_jobs != null && _jobs.TryRead(out var job) && job.TrailerConnected != 0 && (job.TrailerX != 0 || job.TrailerZ != 0)
            && double.IsFinite(job.TrailerX) && double.IsFinite(job.TrailerY) && double.IsFinite(job.TrailerZ) && float.IsFinite(job.TrailerHeading))
            return [Shown(job.TrailerX, job.TrailerY, job.TrailerZ, job.TrailerHeading, TrailerShape.Standard)];
        return [];
    }

    private static ShownTrailer Shown(double x, double y, double z, float heading, TrailerShape shape)
    {
        float h = heading * 2 * MathF.PI;
        return new ShownTrailer(new Vector2((float)x, (float)z), (float)y, new Vector2(-MathF.Sin(h), -MathF.Cos(h)), shape);
    }

    public void Dispose()
    {
        lock (_lock)
        {
            if (_disposed) return;
            _disposed = true;
            _reader?.Dispose();
            _jobs?.Dispose();
        }
    }
}
