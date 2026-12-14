using System.Drawing;
using System.Numerics;

namespace TruckPilot.App;

/// <summary>The shapes other road users are drawn as.</summary>
internal enum VehicleKind { Sedan, Hatchback, Suv, Pickup, Van, Bus, Truck, BoxTruck, Trailer }

/// <summary>Another vehicle near the truck, as the screen needs it.</summary>
/// <param name="Position">Center of the vehicle on the map plane (x = east, y = south).</param>
/// <param name="Height">Height of the ground under it.</param>
/// <param name="Forward">Unit vector, the way it points.</param>
/// <param name="Length">Its real size in meters; 0 = unknown, use the model's own.</param>
/// <param name="Blocking">It is in the way of a lane change: drawn red.</param>
/// <param name="Id">Stable per-vehicle identifier from the traffic reader (0 for synthetic/untracked vehicles).</param>
internal readonly record struct ShownVehicle(Vector2 Position, float Height, Vector2 Forward, VehicleKind Kind,
    float Length = 0, float Width = 0, float Tall = 0, float Speed = 0, bool Blocking = false, uint Id = 0);

internal enum Tone : byte { Body, Glass, Tire, Rim, Trim, TailLight, HeadLight }

/// <summary>A flat surface: corners in counter-clockwise order when seen from outside.</summary>
internal readonly record struct ModelFace(Vector3[] Corners, Tone Tone);

/// <summary>
/// One solid piece of a model that bulges outward everywhere (a box, a wedge, a wheel). For such a piece the
/// surfaces facing the viewer never cover each other, so they can simply be painted in any order.
/// </summary>
internal sealed class ModelPart
{
    public readonly List<ModelFace> Faces = new();
    public readonly List<ModelFace> Decals = new();     // windows and lamps painted onto the faces
    public int Layer;                                   // 0 = wheel, 1 = lower body or chassis, 2 = cabin or cargo, 3 = roof fittings
    public int Side;                                    // wheels: -1 = left, +1 = right
    public Vector3 Center;
}

/// <summary>
/// A simple model of a vehicle type, in the vehicle's own coordinates: x = right, y = ahead, z = up, meters,
/// origin on the ground under its middle. Deliberately plain: a few wedges and boxes, like the grey stand-in
/// vehicles on a car's driver-assistance display.
/// </summary>
internal sealed class VehicleModel
{
    public readonly List<ModelPart> Parts = new();
    public float Length, Width, Tall;

    private static readonly Dictionary<VehicleKind, VehicleModel> Cache = new();

    public static VehicleModel Get(VehicleKind kind)
    {
        lock (Cache)
        {
            if (!Cache.TryGetValue(kind, out var model)) Cache[kind] = model = Build(kind);
            return model;
        }
    }

    /// <summary>How much to stretch the model so it has a vehicle's real size (within reason; 0 = size unknown).</summary>
    public Vector3 ScaleFor(float length, float width, float tall)
    {
        static float S(float real, float own, float least) => real > 0.5f ? Math.Clamp(real / own, least, 1.5f) : 1f;
        return new Vector3(S(width, Width, 0.7f), S(length, Length, 0.6f), S(tall, Tall, 0.4f));      // a flat trailer is a low box

    }

    /// <summary>The model that fits a vehicle of this size best, when nothing else is known about it.</summary>
    public static VehicleKind KindFor(float length, float width, float tall, bool hasTrailer = false, bool isTrailer = false)
    {
        if (isTrailer) return VehicleKind.Trailer;
        if (hasTrailer && length > 5f) return VehicleKind.Truck;
        if (length > 10.5f) return tall > 3.45f ? VehicleKind.BoxTruck : VehicleKind.Bus;
        if (length > 6.6f) return VehicleKind.BoxTruck;
        if (tall > 2.9f) return VehicleKind.Truck;
        if (tall > 2.0f) return VehicleKind.Van;
        if (length > 5.2f && tall > 1.7f) return VehicleKind.Pickup;
        if (tall > 1.6f) return VehicleKind.Suv;
        return length < 4.35f ? VehicleKind.Hatchback : VehicleKind.Sedan;
    }

    // ---- building blocks ------------------------------------------------------------------------------------

    private static Vector3 Normal(Vector3[] c) => Vector3.Cross(c[1] - c[0], c[2] - c[0]);
    private static Vector3 Middle(Vector3[] c) { var sum = Vector3.Zero; foreach (var p in c) sum += p; return sum / c.Length; }

    private ModelPart Solid(int layer, params (Tone Tone, Vector3[] Corners)[] faces)
    {
        var part = new ModelPart { Layer = layer };
        var sum = Vector3.Zero; int n = 0;
        foreach (var f in faces) foreach (var p in f.Corners) { sum += p; n++; }
        part.Center = sum / n;
        foreach (var (tone, corners) in faces)
        {
            if (Vector3.Dot(Normal(corners), Middle(corners) - part.Center) < 0) Array.Reverse(corners);
            part.Faces.Add(new ModelFace(corners, tone));
        }
        Parts.Add(part);
        return part;
    }

    /// <summary>A side profile (y ahead, z up; must bulge outward everywhere) pushed out sideways between x0 and x1.</summary>
    private ModelPart Prism(int layer, Tone tone, float x0, float x1, params (float Y, float Z)[] profile)
        => Profile(layer, tone, x0, x1, 0, profile);

    // Narrow the horizontal faces and inset the side profile to form a continuous shoulder.
    private ModelPart Shell(int layer, float width, float bevel, params (float Y, float Z)[] profile)
        => Profile(layer, Tone.Body, -width, width, bevel, profile);

    private ModelPart Profile(int layer, Tone tone, float x0, float x1, float bevel, (float Y, float Z)[] profile)
    {
        var faces = new List<(Tone, Vector3[])>();
        float y0 = profile.Min(p => p.Y), y1 = profile.Max(p => p.Y);
        float z0 = profile.Min(p => p.Z), z1 = profile.Max(p => p.Z);
        Vector3[] Ring(float x, float inset) => profile.Select(p => inset == 0 ? new Vector3(x, p.Y, p.Z) : new Vector3(x,
            p.Y + inset * (y0 + y1 - 2 * p.Y) / (y1 - y0),
            p.Z + inset * (z0 + z1 - 2 * p.Z) / (z1 - z0))).ToArray();
        void Join(Vector3[] a, Vector3[] b)
        {
            for (int i = 0; i < profile.Length; i++)
            {
                int j = (i + 1) % profile.Length;
                faces.Add((tone, [a[i], b[i], b[j], a[j]]));
            }
        }
        var left = Ring(x0, bevel);
        var right = Ring(x1, bevel);
        faces.Add((tone, left));
        faces.Add((tone, right));
        if (bevel > 0)
        {
            var innerL = Ring(x0 + bevel, 0);
            var innerR = Ring(x1 - bevel, 0);
            Join(left, innerL);
            Join(innerL, innerR);
            Join(innerR, right);
        }
        else Join(left, right);
        return Solid(layer, faces.ToArray());
    }

    private ModelPart Box(int layer, Tone tone, float halfWidth, float y0, float y1, float z0, float z1) =>
        Prism(layer, tone, -halfWidth, halfWidth, (y0, z0), (y0, z1), (y1, z1), (y1, z0));

    /// <summary>The part of a car with the windows: a rectangle at the bottom narrowing to a smaller roof. Sides are glass.</summary>
    private ModelPart Cabin(float bottomHalfWidth, float bottomRear, float bottomFront, float z0, float topHalfWidth, float topRear, float topFront, float z1)
    {
        Vector3 B(float sx, float y) => new(sx * bottomHalfWidth, y, z0);
        Vector3 T(float sx, float y) => new(sx * topHalfWidth, y, z1);
        var cabin = Solid(2,
            (Tone.Body, [T(-1, topRear), T(1, topRear), T(1, topFront), T(-1, topFront)]),
            (Tone.Body, [B(-1, bottomRear), B(1, bottomRear), B(1, bottomFront), B(-1, bottomFront)]),
            (Tone.Body, [B(-1, bottomRear), B(1, bottomRear), T(1, topRear), T(-1, topRear)]),
            (Tone.Body, [B(-1, bottomFront), B(1, bottomFront), T(1, topFront), T(-1, topFront)]),
            (Tone.Body, [B(-1, bottomRear), B(-1, bottomFront), T(-1, topFront), T(-1, topRear)]),
            (Tone.Body, [B(1, bottomRear), B(1, bottomFront), T(1, topFront), T(1, topRear)]));
        foreach (int side in new[] { -1, 1 })
        {
            Vector3 Window(float t, float h) => Vector3.Lerp(
                B(side, bottomRear + t * (bottomFront - bottomRear)),
                T(side, topRear + t * (topFront - topRear)), h);
            Decal(cabin, Tone.Glass, Window(0.055f, 0.06f), Window(0.49f, 0.06f),
                Window(0.47f, 0.89f), Window(0.10f, 0.89f));
            Decal(cabin, Tone.Glass, Window(0.53f, 0.06f), Window(0.965f, 0.06f),
                Window(0.94f, 0.89f), Window(0.53f, 0.89f));
        }
        void Windscreen(float bottom, float top)
        {
            Vector3 P(float x, float h) => Vector3.Lerp(B(x, bottom), T(x, top), h);
            Decal(cabin, Tone.Glass, P(-0.91f, 0.06f), P(0.91f, 0.06f), P(0.89f, 0.91f), P(-0.89f, 0.91f));
        }
        Windscreen(bottomRear, topRear);
        Windscreen(bottomFront, topFront);
        return cabin;
    }

    /// <summary>Something painted onto a part: a window, a lamp. Lifted off the surface a little so it stays on top.</summary>
    private static void Decal(ModelPart part, Tone tone, params Vector3[] corners)
    {
        if (Vector3.Dot(Normal(corners), Middle(corners) - part.Center) < 0) Array.Reverse(corners);
        var lift = Vector3.Normalize(Normal(corners)) * 0.02f;
        for (int i = 0; i < corners.Length; i++) corners[i] += lift;
        part.Decals.Add(new ModelFace(corners, tone));
    }

    /// <summary>A lamp or window on a wall across the vehicle (front or back), on both sides or once in the middle.</summary>
    private static void AcrossPair(ModelPart part, Tone tone, float y, float xInner, float xOuter, float z0, float z1)
    {
        foreach (float s in (ReadOnlySpan<float>)[-1f, 1f])
            Decal(part, tone, new Vector3(s * xInner, y, z0), new Vector3(s * xOuter, y, z0), new Vector3(s * xOuter, y, z1), new Vector3(s * xInner, y, z1));
    }

    /// <summary>A window on a sloping or upright front or rear surface that runs from (y0, z0) up to (y1, z1).</summary>
    private static void Screen(ModelPart part, float halfWidth, float y0, float z0, float y1, float z1, float from = 0.08f, float to = 0.92f)
    {
        float ya = y0 + (y1 - y0) * from, za = z0 + (z1 - z0) * from, yb = y0 + (y1 - y0) * to, zb = z0 + (z1 - z0) * to;
        Decal(part, Tone.Glass, new Vector3(-halfWidth, ya, za), new Vector3(halfWidth, ya, za), new Vector3(halfWidth, yb, zb), new Vector3(-halfWidth, yb, zb));
    }

    /// <summary>The same window on both sides of the vehicle.</summary>
    private static void SideWindows(ModelPart part, float x, params (float Y, float Z)[] shape)
    {
        foreach (float s in (ReadOnlySpan<float>)[-1f, 1f]) Decal(part, Tone.Glass, shape.Select(p => new Vector3(s * x, p.Y, p.Z)).ToArray());
    }

    private void Wheels(float y, float radius, float xInner, float xOuter)
    {
        const int n = 16;
        foreach (int side in (ReadOnlySpan<int>)[-1, 1])
        {
            var profile = new (float, float)[n];
            for (int i = 0; i < n; i++) profile[i] = (y + radius * MathF.Cos(i * MathF.Tau / n), radius + radius * MathF.Sin(i * MathF.Tau / n));
            var part = Prism(0, Tone.Tire, side * xInner, side * xOuter, profile);
            part.Side = side;
            void Disc(Tone tone, float size) => Decal(part, tone, profile.Select(p =>
                new Vector3(side * xOuter, y + (p.Item1 - y) * size, radius + (p.Item2 - radius) * size)).ToArray());
            Disc(Tone.Rim, 0.66f);
            Disc(Tone.Trim, 0.44f);
            Disc(Tone.Rim, 0.21f);
        }
    }

    // ---- the models -----------------------------------------------------------------------------------------

    private static readonly Dictionary<string, VehicleModel> OwnTrailers = new();

    /// <summary>One of the truck's own trailers, built to its real size (see <see cref="TrailerShape"/>).</summary>
    public static VehicleModel ForTrailer(TrailerShape t)
    {
        lock (OwnTrailers)
        {
            if (OwnTrailers.TryGetValue(t.Key, out var cached)) return cached;
            if (OwnTrailers.Count > 32) OwnTrailers.Clear();
            var m = new VehicleModel();
            float r = t.WheelRadius, top = MathF.Max(t.Deck, 2 * r + 0.08f);
            float frameW = MathF.Min(1.05f, t.HalfWidth - 0.15f);
            // the running gear: a frame over the wheels, from the last axle to the front of the wheel group
            float wheelFront = t.Axles.Length > 0 ? t.Axles[0] + r + 0.25f : t.Rear + 3f;
            switch (t.Body)
            {
                case TrailerBody.Dolly:
                {
                    var frame = m.Box(1, Tone.Trim, frameW, t.Rear, t.Front - 0.4f, top - 0.35f, top);
                    m.Box(1, Tone.Trim, 0.12f, t.Front - 0.4f, t.Front, top - 0.5f, top - 0.3f);              // drawbar
                    AcrossPair(frame, Tone.TailLight, t.Rear, 0.55f, 0.95f, top - 0.3f, top - 0.08f);
                    break;
                }
                case TrailerBody.Box:
                {
                    float floor = MathF.Max(t.Deck, top);
                    var body = m.Box(2, Tone.Body, t.HalfWidth, t.Rear, t.Front, floor, t.Tall);
                    if (t.Tall > floor + 0.6f) Doors(body, t.Rear, t.HalfWidth, floor, t.Tall);
                    AcrossPair(body, Tone.TailLight, t.Rear, 0.65f, 1.1f, floor + 0.05f, floor + 0.3f);
                    break;
                }
                case TrailerBody.Flat:
                case TrailerBody.LowBed:
                {
                    float deck = MathF.Max(t.Deck, t.Body == TrailerBody.Flat ? top : 0.6f);
                    float rise = t.Body == TrailerBody.LowBed ? MathF.Max(deck, top) : deck;    // a low bed is raised over the wheels and at the gooseneck
                    var bed = m.Box(2, Tone.Body, t.HalfWidth, t.Body == TrailerBody.LowBed ? MathF.Max(t.Rear, wheelFront) : t.Rear,
                        t.Body == TrailerBody.LowBed ? t.Hook - 2.0f : t.Front, deck - 0.22f, deck);
                    if (t.Body == TrailerBody.LowBed)
                    {
                        m.Box(2, Tone.Body, t.HalfWidth, t.Hook - 2.0f, t.Front, 1.15f, 1.5f);                     // gooseneck over the truck
                        if (t.Axles.Length > 0) m.Box(2, Tone.Body, t.HalfWidth, t.Rear, wheelFront, rise - 0.25f, rise);
                    }
                    AcrossPair(bed, Tone.TailLight, t.Rear, 0.7f, 1.15f, deck - 0.2f, deck - 0.04f);
                    // stakes along the sides, so the bed reads as a flatbed and not a slab
                    if (t.Body == TrailerBody.Flat)
                        for (float y = t.Front - 1.0f; y > t.Rear + 0.5f; y -= 2.6f)
                            foreach (float sx in (ReadOnlySpan<float>)[-1f, 1f])
                                m.Prism(2, Tone.Trim, sx * t.HalfWidth - (sx > 0 ? 0.07f : 0f), sx * t.HalfWidth + (sx < 0 ? 0.07f : 0f), (y - 0.05f, deck), (y - 0.05f, deck + 0.9f), (y + 0.05f, deck + 0.9f), (y + 0.05f, deck));
                    break;
                }
                case TrailerBody.Tank:
                {
                    var frame = m.Box(1, Tone.Trim, frameW, t.Rear + 0.2f, t.Front - 0.2f, top - 0.4f, top);
                    float radius = (t.Tall - top) / 2, mid = top + radius;
                    float hw = MathF.Min(t.HalfWidth, radius * 1.1f);
                    const int n = 10;
                    // the tank lies along the trailer: a ring of flat sides, pushed out from the back to the front
                    var faces = new List<(Tone, Vector3[])>();
                    var ring = new (float X, float Z)[n];
                    for (int i = 0; i < n; i++) ring[i] = (hw * MathF.Cos(i * MathF.Tau / n), mid + radius * MathF.Sin(i * MathF.Tau / n));
                    faces.Add((Tone.Body, ring.Select(q => new Vector3(q.X, t.Rear, q.Z)).ToArray()));
                    faces.Add((Tone.Body, ring.Select(q => new Vector3(q.X, t.Front, q.Z)).ToArray()));
                    for (int i = 0; i < n; i++)
                    {
                        var a = ring[i]; var b = ring[(i + 1) % n];
                        faces.Add((Tone.Body, [new Vector3(a.X, t.Rear, a.Z), new Vector3(b.X, t.Rear, b.Z), new Vector3(b.X, t.Front, b.Z), new Vector3(a.X, t.Front, a.Z)]));
                    }
                    m.Solid(2, faces.ToArray());
                    AcrossPair(frame, Tone.TailLight, t.Rear + 0.2f, 0.55f, 0.95f, top - 0.35f, top - 0.1f);
                    break;
                }
            }
            foreach (float y in t.Axles) m.Wheels(y, r, MathF.Max(0.55f, t.HalfWidth - 0.6f), t.HalfWidth);
            var min = new Vector3(float.MaxValue); var max = new Vector3(float.MinValue);
            foreach (var part in m.Parts) foreach (var face in part.Faces) foreach (var q in face.Corners) { min = Vector3.Min(min, q); max = Vector3.Max(max, q); }
            m.Width = max.X - min.X; m.Length = max.Y - min.Y; m.Tall = max.Z;
            OwnTrailers[t.Key] = m;
            return m;
        }
    }

    private static void Bumpers(ModelPart body, float end, float bottom, float width)
    {
        AcrossPair(body, Tone.Trim, -end, 0, width, bottom, bottom + 0.11f);
        AcrossPair(body, Tone.Trim, -end, 0, 0.24f, bottom + 0.15f, bottom + 0.26f);
        AcrossPair(body, Tone.Trim, end, 0, width * 0.74f, bottom + 0.02f, bottom + 0.14f);
    }

    private static void Doors(ModelPart body, float rear, float width, float bottom, float top)
    {
        AcrossPair(body, Tone.Trim, rear, 0, 0.022f, bottom, top);
        AcrossPair(body, Tone.Trim, rear, 0, width, bottom, bottom + 0.08f);
        AcrossPair(body, Tone.Trim, rear, 0, width, top - 0.06f, top);
        AcrossPair(body, Tone.Trim, rear, 0.06f, 0.25f, bottom + 0.41f, bottom + 0.49f);
        if (width > 1)
            AcrossPair(body, Tone.Trim, rear, 0.43f, 0.47f, bottom + 0.08f, top - 0.06f);
    }

    private static VehicleModel Build(VehicleKind kind)
    {
        var m = new VehicleModel();
        switch (kind)
        {
            case VehicleKind.Sedan:
            {
                var body = m.Shell(1, 0.92f, 0.095f, (-2.35f, 0.28f), (-2.35f, 0.74f), (-2.18f, 0.94f), (0.80f, 0.97f), (2.15f, 0.76f), (2.35f, 0.58f), (2.35f, 0.28f));
                var cabin = m.Cabin(0.86f, -1.82f, 0.92f, 0.95f, 0.70f, -0.90f, 0.15f, 1.44f);
                Decal(cabin, Tone.Glass, new(-0.57f,-0.79f,1.44f), new(0.57f,-0.79f,1.44f),
                    new(0.57f,0.06f,1.44f), new(-0.57f,0.06f,1.44f));
                Bumpers(body, 2.35f, 0.28f, 0.8f);
                AcrossPair(body, Tone.TailLight, -2.35f, 0.42f, 0.81f, 0.60f, 0.72f);
                AcrossPair(body, Tone.HeadLight, 2.35f, 0.50f, 0.81f, 0.45f, 0.56f);
                m.Wheels(1.42f, 0.33f, 0.66f, 0.94f); m.Wheels(-1.42f, 0.33f, 0.66f, 0.94f);
                break;
            }
            case VehicleKind.Hatchback:
            {
                var body = m.Shell(1, 0.90f, 0.095f, (-2.08f, 0.28f), (-2.08f, 0.80f), (-1.98f, 0.95f), (0.72f, 0.97f), (1.92f, 0.76f), (2.08f, 0.58f), (2.08f, 0.28f));
                m.Cabin(0.85f, -1.98f, 0.84f, 0.95f, 0.70f, -1.66f, 0.05f, 1.47f);
                m.Box(3, Tone.Body, 0.69f, -1.84f, -1.55f, 1.44f, 1.49f);
                Bumpers(body, 2.08f, 0.28f, 0.8f);
                AcrossPair(body, Tone.TailLight, -2.08f, 0.45f, 0.79f, 0.64f, 0.78f);
                AcrossPair(body, Tone.HeadLight, 2.08f, 0.48f, 0.79f, 0.45f, 0.56f);
                m.Wheels(1.28f, 0.32f, 0.64f, 0.92f); m.Wheels(-1.28f, 0.32f, 0.64f, 0.92f);
                break;
            }
            case VehicleKind.Suv:
            {
                var body = m.Shell(1, 0.97f, 0.095f, (-2.40f, 0.32f), (-2.40f, 0.95f), (-2.30f, 1.10f), (0.95f, 1.12f), (2.20f, 0.92f), (2.40f, 0.70f), (2.40f, 0.32f));
                m.Cabin(0.92f, -2.30f, 1.02f, 1.10f, 0.78f, -1.95f, 0.15f, 1.74f);
                foreach (float x in new[] { -0.65f, 0.65f })
                    m.Prism(3, Tone.Trim, x - 0.035f, x + 0.035f, (-1.88f, 1.74f), (-1.74f, 1.81f), (-0.10f, 1.81f), (0.03f, 1.74f));
                Bumpers(body, 2.4f, 0.32f, 0.8f);
                AcrossPair(body, Tone.TailLight, -2.40f, 0.50f, 0.86f, 0.76f, 0.92f);
                AcrossPair(body, Tone.HeadLight, 2.40f, 0.52f, 0.86f, 0.52f, 0.66f);
                m.Wheels(1.45f, 0.38f, 0.68f, 0.99f); m.Wheels(-1.45f, 0.38f, 0.68f, 0.99f);
                break;
            }
            case VehicleKind.Pickup:
            {
                var body = m.Shell(1, 1.0f, 0.095f, (-2.80f, 0.36f), (-2.80f, 1.08f), (-2.75f, 1.12f), (1.30f, 1.14f), (2.55f, 0.98f), (2.80f, 0.74f), (2.80f, 0.36f));
                m.Cabin(0.95f, -0.55f, 1.38f, 1.12f, 0.80f, -0.35f, 0.55f, 1.84f);
                foreach (float x in new[] { -0.91f, 0.91f })
                    m.Prism(2, Tone.Body, x - 0.07f, x + 0.07f, (-2.72f, 1.09f), (-2.72f, 1.23f), (-0.62f, 1.23f), (-0.62f, 1.09f));
                Decal(body, Tone.Trim, new Vector3(-0.84f, -2.66f, 1.121f), new Vector3(0.84f, -2.66f, 1.121f), new Vector3(0.84f, -0.68f, 1.131f), new Vector3(-0.84f, -0.68f, 1.131f));     // the load bed
                Bumpers(body, 2.8f, 0.36f, 0.8f);
                AcrossPair(body, Tone.TailLight, -2.80f, 0.74f, 0.89f, 0.66f, 1.04f);
                AcrossPair(body, Tone.HeadLight, 2.80f, 0.55f, 0.89f, 0.56f, 0.70f);
                m.Wheels(1.78f, 0.40f, 0.70f, 1.02f); m.Wheels(-1.72f, 0.40f, 0.70f, 1.02f);
                break;
            }
            case VehicleKind.Van:
            {
                var body = m.Shell(1, 1.02f, 0.095f, (-2.95f, 0.34f), (-2.95f, 2.42f), (-2.85f, 2.50f), (1.85f, 2.50f), (2.55f, 1.45f), (2.95f, 0.80f), (2.95f, 0.34f));
                Doors(body, -2.95f, 0.93f, 0.43f, 2.30f);
                AcrossPair(body, Tone.Glass, -2.95f, 0.06f, 0.77f, 1.52f, 2.13f);
                Screen(body, 0.90f, 2.55f, 1.45f, 1.85f, 2.50f);
                SideWindows(body, 1.02f, (1.20f, 1.48f), (2.42f, 1.48f), (1.98f, 2.18f), (1.20f, 2.18f));
                Bumpers(body, 2.95f, 0.34f, 0.8f);
                AcrossPair(body, Tone.TailLight, -2.95f, 0.78f, 0.91f, 0.90f, 1.45f);
                AcrossPair(body, Tone.HeadLight, 2.95f, 0.55f, 0.91f, 0.55f, 0.74f);
                m.Wheels(1.95f, 0.36f, 0.72f, 1.04f); m.Wheels(-1.85f, 0.36f, 0.72f, 1.04f);
                break;
            }
            case VehicleKind.Bus:
            {
                var body = m.Shell(1, 1.27f, 0.095f, (-6.0f, 0.35f), (-6.0f, 3.15f), (-5.85f, 3.30f), (5.30f, 3.30f), (5.85f, 2.90f), (6.0f, 1.90f), (6.0f, 0.35f));
                Screen(body, 1.12f, 6.0f, 1.90f, 5.85f, 2.90f, 0.0f, 1.0f);
                for (int i = 0; i < 7; i++)
                {
                    float y = -5.60f + 1.62f * i;
                    SideWindows(body, 1.27f, (y, 1.55f), (y + 1.52f, 1.55f), (y + 1.52f, 2.75f), (y, 2.75f));
                }
                m.Box(2, Tone.Trim, 0.82f, -3.1f, -0.4f, 3.30f, 3.44f);
                AcrossPair(body, Tone.Glass, -6.0f, 0f, 1.05f, 1.90f, 2.80f);
                Bumpers(body, 6f, 0.35f, 1.12f);
                AcrossPair(body, Tone.TailLight, -6.0f, 0.90f, 1.16f, 0.80f, 1.30f);
                AcrossPair(body, Tone.HeadLight, 6.0f, 0.70f, 1.16f, 0.60f, 0.82f);
                m.Wheels(3.70f, 0.50f, 0.92f, 1.29f); m.Wheels(-3.30f, 0.50f, 0.92f, 1.29f);
                break;
            }
            case VehicleKind.Truck:
            {
                var frame = m.Box(1, Tone.Trim, 1.15f, -2.90f, 1.20f, 0.55f, 1.02f);
                foreach (float x in new[] { -1.01f, 1.01f })
                    m.Prism(1, Tone.Body, x - 0.19f, x + 0.19f, (-1.02f, 0.45f), (-1.02f, 1.16f), (0.42f, 1.16f), (0.42f, 0.45f));
                var cab = m.Shell(2, 1.25f, 0.095f, (0.50f, 0.95f), (0.50f, 3.45f), (0.90f, 3.72f), (2.30f, 3.72f), (2.75f, 3.25f), (2.97f, 1.95f), (3.0f, 0.55f), (1.75f, 0.55f));
                m.Box(2, Tone.Trim, 0.55f, -2.15f, -1.15f, 1.02f, 1.16f);
                AcrossPair(cab, Tone.Trim, 2.99f, 0, 0.78f, 1.06f, 1.77f);
                AcrossPair(cab, Tone.Trim, 0.50f, 0.72f, 0.81f, 1.40f, 3.15f);
                Screen(cab, 1.12f, 2.97f, 1.95f, 2.75f, 3.25f, 0.04f, 0.94f);
                SideWindows(cab, 1.25f, (1.70f, 2.15f), (2.70f, 2.15f), (2.60f, 3.0f), (1.70f, 3.0f));
                AcrossPair(frame, Tone.TailLight, -2.90f, 0.60f, 1.05f, 0.72f, 0.96f);
                AcrossPair(cab, Tone.HeadLight, 3.0f, 0.70f, 1.14f, 0.75f, 0.98f);
                m.Wheels(2.0f, 0.52f, 0.80f, 1.27f); m.Wheels(-1.70f, 0.52f, 0.66f, 1.27f);
                break;
            }
            case VehicleKind.BoxTruck:
            {
                var frame = m.Box(1, Tone.Trim, 1.10f, -4.50f, 2.60f, 0.55f, 1.05f);
                var cab = m.Shell(2, 1.22f, 0.095f, (2.40f, 0.90f), (2.40f, 2.85f), (2.70f, 3.0f), (3.90f, 3.0f), (4.30f, 2.60f), (4.47f, 1.80f), (4.50f, 0.55f), (3.40f, 0.55f));
                var cargo = m.Shell(2, 1.25f, 0.07f, (-4.50f, 1.05f), (-4.50f, 3.70f), (2.25f, 3.70f), (2.25f, 1.05f));
                Doors(cargo, -4.50f, 1.18f, 1.05f, 3.70f);
                AcrossPair(cab, Tone.Trim, 4.49f, 0, 0.75f, 1.05f, 1.60f);
                Screen(cab, 1.08f, 4.47f, 1.80f, 4.30f, 2.60f, 0.04f, 0.96f);
                SideWindows(cab, 1.22f, (3.20f, 1.85f), (4.22f, 1.85f), (4.12f, 2.55f), (3.20f, 2.55f));
                AcrossPair(frame, Tone.TailLight, -4.50f, 0.62f, 1.05f, 0.74f, 0.98f);
                AcrossPair(cab, Tone.HeadLight, 4.50f, 0.68f, 1.11f, 0.72f, 0.94f);
                m.Wheels(3.45f, 0.50f, 0.78f, 1.26f); m.Wheels(-2.60f, 0.50f, 0.66f, 1.26f);
                break;
            }
            case VehicleKind.Trailer:
            {
                var frame = m.Box(1, Tone.Trim, 1.15f, -6.80f, -2.30f, 0.60f, 1.15f);
                var cargo = m.Shell(2, 1.275f, 0.07f, (-6.80f, 1.15f), (-6.80f, 4.0f), (6.80f, 4.0f), (6.80f, 1.15f));
                Doors(cargo, -6.80f, 1.2f, 1.15f, 4.0f);
                m.Box(1, Tone.Trim, 1.14f, -2.35f, 3.82f, 0.50f, 1.15f);
                AcrossPair(frame, Tone.TailLight, -6.80f, 0.62f, 1.08f, 0.78f, 1.02f);
                m.Wheels(-3.20f, 0.50f, 0.70f, 1.29f); m.Wheels(-4.50f, 0.50f, 0.70f, 1.29f); m.Wheels(-5.80f, 0.50f, 0.70f, 1.29f);
                break;
            }
        }
        var min = new Vector3(float.MaxValue); var max = new Vector3(float.MinValue);
        foreach (var part in m.Parts) foreach (var face in part.Faces) foreach (var p in face.Corners) { min = Vector3.Min(min, p); max = Vector3.Max(max, p); }
        m.Width = max.X - min.X; m.Length = max.Y - min.Y; m.Tall = max.Z;
        return m;
    }
}

/// <summary>Paints a <see cref="VehicleModel"/> wherever and however it stands, every frame.</summary>
internal static class VehiclePainter
{
    private static readonly Vector3 Light = Vector3.Normalize(new Vector3(-0.3f, -0.55f, 0.8f));
    private static readonly Color Grey = Color.FromArgb(209, 206, 201), Red = Color.FromArgb(236, 62, 56);
    private static readonly List<(ModelPart Part, float Key)> Order = new();       // drawing happens on one thread
    private static Vector3[] Buffer = new Vector3[16];
    // Faces repeat the same few vertex counts. Reuse the projection arrays on
    // the drawing thread instead of allocating one per visible face per frame.
    private static readonly Dictionary<int, PointF[]> Projected = new();

    /// <param name="origin">Where the model's origin is, in the viewer's ground coordinates (x right, y ahead, z up).</param>
    /// <param name="forward">The way the vehicle points in those coordinates (unit, x and y).</param>
    /// <param name="camera">Where it is looked at from.</param>
    /// <param name="toScreen">Ground coordinates to a point on screen; null when behind the viewer.</param>
    /// <param name="strength">1 = fully shown, towards 0 = fading into the background.</param>
    /// <param name="detail">Near enough to be worth drawing wheels, windows and lamps.</param>
    public static void Draw(Graphics g, VehicleModel model, Vector3 origin, Vector2 forward, Vector3 scale, Vector3 camera,
        Func<Vector3, PointF?> toScreen, bool red, float strength, Color back, bool detail, Color? body = null, float opacity = 1f)
    {
        var paint = red ? Red : body ?? Grey;
        var right = new Vector2(forward.Y, -forward.X);
        Vector3 Place(Vector3 p) => new(
            origin.X + right.X * p.X * scale.X + forward.X * p.Y * scale.Y,
            origin.Y + right.Y * p.X * scale.X + forward.Y * p.Y * scale.Y,
            origin.Z + p.Z * scale.Z);

        // Draw tire barrels below the chassis. Only the exposed outer sidewall
        // and hub sit in front of the body, even on a cab-over truck.
        float nearSide = Vector2.Dot(new Vector2(camera.X - origin.X, camera.Y - origin.Y), right);
        Order.Clear();
        foreach (var part in model.Parts)
        {
            if (part.Layer == 0 && !detail) continue;
            int group = part.Layer;
            Order.Add((part, group * 1e7f - Vector3.DistanceSquared(Place(part.Center), camera)));
        }
        Order.Sort(static (a, b) => a.Key.CompareTo(b.Key));

        using var brush = new SolidBrush(Color.Black);
        using var pen = new Pen(Color.Black, 1f) { LineJoin = System.Drawing.Drawing2D.LineJoin.Round };
        foreach (var (part, _) in Order)
        {
            for (int i = 0; i < part.Faces.Count; i++)
            {
                if (part.Layer == 0 && i == 1) continue; // outer caps painted last
                Fill(part.Faces[i], true);
            }
            if (part.Layer != 0)
                foreach (var face in part.Decals)
                    if (detail || face.Tone is Tone.Glass or Tone.TailLight) Fill(face, false);
        }
        if (detail)
        {
            foreach (var part in model.Parts)
            {
                if (part.Layer != 0 || part.Side * nearSide <= 0) continue;
                Fill(part.Faces[1], true); // outer cap of the tire
                foreach (var face in part.Decals) Fill(face, false);
            }
        }

        void Fill(ModelFace face, bool seal)
        {
            var c = face.Corners;
            if (c.Length > Buffer.Length) Buffer = new Vector3[c.Length];
            for (int i = 0; i < c.Length; i++) Buffer[i] = Place(c[i]);
            var n = Vector3.Cross(Buffer[1] - Buffer[0], Buffer[2] - Buffer[0]);
            if (Vector3.Dot(n, camera - Buffer[0]) <= 0) return;                 // facing away
            if (!Projected.TryGetValue(c.Length, out var pts))
                Projected[c.Length] = pts = new PointF[c.Length];
            for (int i = 0; i < c.Length; i++)
            {
                if (toScreen(Buffer[i]) is not PointF p) return;
                pts[i] = p;
            }
            n = Vector3.Normalize(n);
            float shade = 0.40f + 0.2f * (0.5f + 0.5f * n.Z) + 0.45f * MathF.Max(0, Vector3.Dot(n, Light));
            Color color = face.Tone switch
            {
                Tone.Body => Scale(paint, shade),
                Tone.Glass => Scale(red ? Color.FromArgb(120, 34, 32) : Color.FromArgb(78, 82, 92), 0.6f + 0.4f * shade),
                Tone.Tire => Scale(Color.FromArgb(40, 41, 45), 0.7f + 0.3f * shade),
                Tone.Rim => Color.FromArgb(132, 138, 150),
                Tone.Trim => Scale(red ? Color.FromArgb(150, 44, 40) : Color.FromArgb(96, 100, 108), shade),
                Tone.TailLight => red ? Color.FromArgb(255, 108, 88) : Color.FromArgb(214, 44, 44),
                _ => Color.FromArgb(226, 230, 236),
            };
            if (strength < 0.995f)
                color = Color.FromArgb((int)(back.R + (color.R - back.R) * strength), (int)(back.G + (color.G - back.G) * strength), (int)(back.B + (color.B - back.B) * strength));
            brush.Color = color;
            if (opacity < 0.999f && face.Tone is Tone.Body or Tone.Trim or Tone.Glass)
            {
                // see-through: the face lets what is behind it show, its edges stay crisp
                brush.Color = Color.FromArgb((int)(255 * opacity), color);
                g.FillPolygon(brush, pts);
                if (seal) { pen.Color = Color.FromArgb((int)(255 * MathF.Min(1, opacity + 0.3f)), Scale(color, 1.08f)); g.DrawPolygon(pen, pts); }
                return;
            }
            g.FillPolygon(brush, pts);
            if (seal) { pen.Color = color; g.DrawPolygon(pen, pts); }           // closes the hairline gaps between neighbouring surfaces
        }

        static Color Scale(Color c, float f) => Color.FromArgb((int)Math.Clamp(c.R * f, 0, 255), (int)Math.Clamp(c.G * f, 0, 255), (int)Math.Clamp(c.B * f, 0, 255));
    }
}
