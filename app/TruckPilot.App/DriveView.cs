using System.Drawing;
using System.Drawing.Drawing2D;
using System.Numerics;
using TruckPilot.Map;
using Sectors = TruckPilot.Map.Sectors;

namespace TruckPilot.App;

/// <summary>
/// The driving screen, in the style of a car's driver-assistance display: a dark, empty background with only
/// the lane lines on it, the truck seen from behind and above, and in blue what lane keeping is going to do.
/// Drawn with plain 2D calls: everything on the ground is projected by hand.
/// Coordinates used here are the truck's own: x = right, y = ahead, z = up, origin on the ground under the truck.
/// </summary>
internal sealed class DriveView(LaneMap map) : IDisposable
{
    // Where the picture is taken from: meters behind and above the truck, looking down this many degrees, and how
    // large (focal length per window height) and where (share of the height) the truck is. With a trailer the camera
    // goes further back and higher, so the whole rig is in the picture and the cab shows over the trailer.
    private readonly record struct CameraSetup(float Back, float Up, float PitchDegrees, float Focal, float Center);
    private static readonly CameraSetup Solo = new(23f, 15f, 25f, 1.42f, 0.52f), Towing = TowingCamera();

    /// <summary>The camera with a trailer; TRUCKPILOT_TOWCAM="back,up,pitch,focal,center" tries another (for tuning).</summary>
    private static CameraSetup TowingCamera()
    {
        var v = (Environment.GetEnvironmentVariable("TRUCKPILOT_TOWCAM") ?? "").Split(',');
        if (v.Length == 5 && v.All(x => float.TryParse(x, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out _)))
        {
            float F(int i) => float.Parse(v[i], System.Globalization.CultureInfo.InvariantCulture);
            return new CameraSetup(F(0), F(1), F(2), F(3), F(4));
        }
        return new CameraSetup(28f, 17f, 22f, 1.2f, 0.34f);
    }
    // The trailer is a little see-through, so the cab in front of it (and the lane lines under it) still show.
    private static readonly float? TrailerOpacity = float.TryParse(Environment.GetEnvironmentVariable("TRUCKPILOT_TRAILER_ALPHA"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var a) ? a : null;
    private const float Near = 1.5f, Far = 200f;
    private static readonly Color Blue = Color.FromArgb(34, 126, 255);

    /// <summary>The colours of the picture: dark (the default) or light, following the app's theme.</summary>
    internal sealed record Palette(Color Back, Color Line, Color Text, Color Dim, Color Inactive, Color MessageBack, Color MessageText, Color LaneBand, Color Ghost, Color Trailer, float Shadow, float TrailerOpacity);
    internal static readonly Palette Dark = new(Color.FromArgb(27, 28, 30), Color.FromArgb(106, 109, 116), Color.FromArgb(240, 242, 246), Color.FromArgb(128, 132, 142),
        Color.FromArgb(70, 73, 80), Color.FromArgb(225, 44, 46, 51), Color.FromArgb(240, 242, 246), Color.FromArgb(34, 60, 122), Color.FromArgb(184, 202, 236), Color.FromArgb(222, 226, 233), 1f, 0.6f);
    internal static readonly Palette Light = new(Color.FromArgb(234, 236, 240), Color.FromArgb(160, 165, 174), Color.FromArgb(28, 30, 34), Color.FromArgb(108, 113, 122),
        Color.FromArgb(190, 194, 201), Color.FromArgb(240, 255, 255, 255), Color.FromArgb(28, 30, 34), Color.FromArgb(178, 202, 244), Color.FromArgb(60, 104, 196), Color.FromArgb(196, 202, 212), 0.3f, 0.72f);

    /// <summary>Colours in use; set by the window when the theme changes.</summary>
    public Palette Colors { get; set; } = Dark;
    private Color Back => Colors.Back;
    private Color Line => Colors.Line;
    private static readonly Color Green = Color.FromArgb(34, 197, 94), Amber = Color.FromArgb(255, 176, 48);

    /// <summary>A line of points to draw, each with a visibility weight (0 = hidden, 1 = fully shown).</summary>
    internal sealed class Strip
    {
        public required Vector2[] P;
        public required float[] H, W;
        public bool Dashed;
    }

    private List<Strip> _marks = new();
    private Vector2 _cachedAt = new(float.MaxValue);
    private Vector2[]? _cachedRoute;
    private int _cachedRouteLength;
    private readonly Dictionary<Sectors.PrefabItem, List<Strip>> _prefabMarks = new();

    // the truck's picture, made once per window size
    private readonly TruckMesh _mesh = TruckMesh.BuiltIn();
    private Bitmap? _sprite;
    private Point _spriteOffset;
    private float _spriteFocal;
    private TruckMesh? _spriteMesh;

    // lane change display, eased in and out
    private float _changeShown;
    private readonly List<(int What, float Distance)> _vehicleOrder = new();        // -1 = the truck, -2 - i = trailer i, else a vehicle

    /// <summary>The line about the keys at the bottom.</summary>
    public bool ShowKeyHint = true;

    /// <summary>Show everything at full strength at once instead of easing it in (for single pictures).</summary>
    public bool Instant;

    // per-frame camera
    private Vector2 _pos, _fwd, _right;
    private float _height, _focal, _cx, _cy, _sin, _cos;
    private CameraSetup _camera = Solo, _spriteCamera;

    private Vector3 ToTruck(Vector2 world, float height)
    {
        var d = world - _pos;
        return new Vector3(Vector2.Dot(d, _right), Vector2.Dot(d, _fwd), height - _height);
    }

    /// <summary>Truck coordinates to camera coordinates (x right, y up, z depth).</summary>
    private Vector3 ToCamera(Vector3 p)
    {
        float y = p.Y + _camera.Back, z = p.Z - _camera.Up;
        return new Vector3(p.X, y * _sin + z * _cos, y * _cos - z * _sin);
    }

    private PointF Project(Vector3 c) => new(_cx + _focal * c.X / c.Z, _cy - _focal * c.Y / c.Z);

    private bool ProjectSegment(Vector3 a, Vector3 b, out PointF pa, out PointF pb)
    {
        pa = pb = default;
        if (a.Z < Near && b.Z < Near) return false;
        if (a.Z < Near) a = Vector3.Lerp(a, b, (Near - a.Z) / (b.Z - a.Z));
        if (b.Z < Near) b = Vector3.Lerp(b, a, (Near - b.Z) / (a.Z - b.Z));
        pa = Project(a); pb = Project(b);
        return true;
    }

    /// <summary>How strongly something at this distance from the camera shows: full nearby, gone in the distance.</summary>
    private static float Visibility(float depth)
    {
        float f = Math.Clamp((Far - depth) / (Far - 75f), 0, 1);
        return f * f * (3 - 2 * f);
    }

    private static Color Mix(Color from, Color to, float t) =>
        Color.FromArgb((int)(from.R + (to.R - from.R) * t), (int)(from.G + (to.G - from.G) * t), (int)(from.B + (to.B - from.B) * t));

    public void Draw(Graphics g, int width, int height, DriveState s)
    {
        g.SmoothingMode = SmoothingMode.AntiAlias;
        _pos = s.Position; _fwd = s.Forward; _right = new Vector2(-_fwd.Y, _fwd.X);
        // Ground level of the picture: the lane data under the truck, smoothed. Junction pieces are stored flat, so
        // using the truck's own height would make it seem to float or sink a little on slopes.
        float ground = s.Lane.HasLane && s.RouteHeights.Length == s.RoutePoints.Length && s.RoutePoints.Length > 0 ? s.RouteHeights[NearestRouteIndex(s)] : s.Height;
        _height = MathF.Abs(ground - _height) > 4f ? ground : _height + (ground - _height) * 0.08f;
        _camera = s.Connected && s.Trailers.Length > 0 ? Towing : Solo;
        float pitch = _camera.PitchDegrees * MathF.PI / 180f;
        _sin = MathF.Sin(pitch); _cos = MathF.Cos(pitch);
        _focal = height * _camera.Focal;             // set by the height, so the truck sits at the same place in any window shape
        _cx = width / 2f; _cy = height * _camera.Center;
        g.Clear(Back);

        if (s.Connected)
        {
            RefreshScene(s);
            bool changing = s.Engaged && s.Lane.LaneChange != 0;
            _changeShown = Instant ? (changing ? 1 : 0) : _changeShown + ((changing ? 1f : 0f) - _changeShown) * 0.14f;
            if (_changeShown > 0.02f) DrawLaneBand(g, s);
            foreach (var m in _marks) DrawMark(g, m);
            if (s.Engaged) DrawPath(g, s);
            if (_changeShown > 0.02f) DrawGhost(g, s);
        }
        // The truck, its trailers and the vehicles around it, farthest from the viewer first so nearer ones cover them.
        var camera = new Vector3(0, -_camera.Back, _camera.Up);
        _vehicleOrder.Clear();
        _vehicleOrder.Add((-1, camera.LengthSquared()));
        if (s.Connected)
        {
            for (int i = 0; i < s.Trailers.Length; i++)
            {
                var t = s.Trailers[i];
                var middle = t.Position + t.Forward * ((t.Shape.Front + t.Shape.Rear) / 2);
                _vehicleOrder.Add((-2 - i, Vector3.DistanceSquared(ToTruck(middle, _height + t.Height - s.Height), camera)));
            }
            for (int i = 0; i < s.Vehicles.Length; i++) _vehicleOrder.Add((i, Vector3.DistanceSquared(ToTruck(s.Vehicles[i].Position, s.Vehicles[i].Height), camera)));
        }
        _vehicleOrder.Sort(static (a, b) => b.Distance.CompareTo(a.Distance));
        foreach (var (what, _) in _vehicleOrder)
        {
            if (what == -1) DrawTruck(g, s);
            else if (what <= -2) DrawTrailer(g, s, -2 - what, camera);
            else DrawVehicle(g, s.Vehicles[what], camera);
        }
        if (s.Connected && s.Engaged && s.Signal != 0 && (s.Lane.LaneChange != 0 || s.SignalWaiting)) DrawSignal(g, s);
        DrawHud(g, width, height, s);
    }

    public void Dispose() => _sprite?.Dispose();

    // ---- what to show ---------------------------------------------------------------------------------------

    /// <summary>
    /// Rebuilds the list of lane lines to draw. Only what belongs to the road being driven is shown: pieces
    /// within about 30 m of the route (60 m behind to 260 m ahead of the truck) that are on the same level as
    /// the route there. That keeps the opposite carriageway, ramps and the junction being crossed, and drops
    /// roads passing underneath or overhead and unrelated roads nearby. Pieces fade out between 30 and 45 m.
    /// </summary>
    private void RefreshScene(DriveState s)
    {
        if (Vector2.Distance(_cachedAt, _pos) < 8f && ReferenceEquals(_cachedRoute, s.RoutePoints) && _cachedRouteLength == s.RoutePoints.Length) return;
        _cachedAt = _pos; _cachedRoute = s.RoutePoints; _cachedRouteLength = s.RoutePoints.Length;

        // The corridor: the route around the truck, or just the truck's own spot when it is on no lane.
        Vector2[] corridor; float[] corridorHeights; float full, zero;
        if (s.Lane.HasLane && s.RoutePoints.Length >= 2)
        {
            int nearest = NearestRouteIndex(s);
            int from = nearest, to = nearest; float back = 0, ahead = 0;
            while (from > 0 && back < 60f) { back += Vector2.Distance(s.RoutePoints[from], s.RoutePoints[from - 1]); from--; }
            while (to < s.RoutePoints.Length - 1 && ahead < 260f) { ahead += Vector2.Distance(s.RoutePoints[to], s.RoutePoints[to + 1]); to++; }
            (corridor, corridorHeights) = Resample(s.RoutePoints.AsSpan(from, to - from + 1), s.RouteHeights.AsSpan(from, to - from + 1), 6f);
            full = 30f; zero = 45f;
        }
        else { corridor = [_pos]; corridorHeights = [_height]; full = 90f; zero = 130f; }

        var min = new Vector2(float.MaxValue); var max = new Vector2(float.MinValue);
        foreach (var c in corridor) { min = Vector2.Min(min, c); max = Vector2.Max(max, c); }
        min -= new Vector2(zero); max += new Vector2(zero);
        bool Touches(Vector2 lo, Vector2 hi) => hi.X >= min.X && lo.X <= max.X && hi.Y >= min.Y && lo.Y <= max.Y;

        float[]? Weights(Vector2[] pts, float[] hs)
        {
            var w = new float[pts.Length];
            bool any = false;
            for (int i = 0; i < pts.Length; i++)
            {
                float bestD = float.MaxValue, bestH = 0;
                for (int k = 0; k < corridor.Length; k++)
                {
                    float d = Vector2.DistanceSquared(pts[i], corridor[k]);
                    if (d < bestD) { bestD = d; bestH = corridorHeights[k]; }
                }
                float lateral = Math.Clamp((zero - MathF.Sqrt(bestD)) / (zero - full), 0, 1);
                float level = Math.Clamp((5f - MathF.Abs(hs[i] - bestH)) / 1.5f, 0, 1);
                w[i] = lateral * level;
                any |= w[i] > 0;
            }
            return any ? w : null;
        }

        var marks = new List<Strip>();
        var center = (min + max) / 2;
        float radius = Vector2.Distance(min, max) / 2;
        var prefabs = new HashSet<Sectors.PrefabItem>(ReferenceEqualityComparer.Instance);
        foreach (var lane in map.LanesNear(center.X, center.Y, radius))
        {
            if (!lane.Drivable || !Touches(lane.Min, lane.Max)) continue;
            if (lane.Prefab != null) prefabs.Add(lane.Prefab);
        }

        const float W = LaneLayout.LaneWidth;
        foreach (var road in map.RoadsNear(center.X, center.Y, radius))
        {
            if (!Touches(road.Min - new Vector2(20), road.Max + new Vector2(20))) continue;
            var slots = road.Slots.Where(x => x.Drivable).OrderBy(x => x.Offset).ToList();
            if (slots.Count == 0 || Weights(road.Points, road.Heights) is not float[] w) continue;
            void Line(float lateral, bool dashed) => marks.Add(new Strip { P = road.Offset(lateral), H = road.Heights, W = w, Dashed = dashed });
            Line(slots[0].Offset - W / 2, false);
            Line(slots[^1].Offset + W / 2, false);
            for (int i = 0; i + 1 < slots.Count; i++)
            {
                if (slots[i + 1].Offset - slots[i].Offset > W + 0.3f) { Line(slots[i].Offset + W / 2, false); Line(slots[i + 1].Offset - W / 2, false); }
                else Line((slots[i].Offset + slots[i + 1].Offset) / 2, slots[i].WithItem == slots[i + 1].WithItem);
            }
        }

        if (_prefabMarks.Count > 300) _prefabMarks.Clear();
        foreach (var prefab in prefabs)
        {
            // from all of the junction's paths, not only those near the truck now: the lines are kept for the junction
            if (!_prefabMarks.TryGetValue(prefab, out var lines)) _prefabMarks[prefab] = lines = JunctionLines(map.LanesOf(prefab).Where(l => l.Drivable).ToList());
            foreach (var line in lines)
                if (Weights(line.P, line.H) is float[] w) marks.Add(new Strip { P = line.P, H = line.H, W = w, Dashed = line.Dashed });
        }
        _marks = marks;
        Debug = $"corridor {corridor.Length} pts h {corridorHeights.Min():0.0}..{corridorHeights.Max():0.0}, prefabs {prefabs.Count}, prefab lines {prefabs.Sum(k => _prefabMarks[k].Count)}, marks {marks.Count}";
    }
    public string Debug = "";

    /// <summary>Copies a polyline, adding points so that no piece is longer than <paramref name="maxStep"/> meters.</summary>
    private static (Vector2[] P, float[] H) Resample(ReadOnlySpan<Vector2> pts, ReadOnlySpan<float> hs, float maxStep)
    {
        var p = new List<Vector2>(pts.Length * 2) { pts[0] };
        var h = new List<float>(pts.Length * 2) { hs[0] };
        for (int i = 1; i < pts.Length; i++)
        {
            int parts = Math.Max(1, (int)MathF.Ceiling(Vector2.Distance(pts[i - 1], pts[i]) / maxStep));
            for (int k = 1; k <= parts; k++)
            {
                p.Add(Vector2.Lerp(pts[i - 1], pts[i], k / (float)parts));
                h.Add(hs[i - 1] + (hs[i] - hs[i - 1]) * k / parts);
            }
        }
        return (p.ToArray(), h.ToArray());
    }

    /// <summary>
    /// Lane lines for a junction, worked out from its lane paths (the game files don't describe the paint).
    /// Along each path, a point half a lane to either side is: inside another path's lane (no line there, e.g.
    /// where paths cross or merge), exactly between two parallel paths (a shared line: dashed between lanes going
    /// the same way, solid between opposite directions), or out in the open (the solid edge of the road).
    /// </summary>
    internal static List<Strip> JunctionLines(List<Lane> curves)
    {
        const float half = LaneLayout.LaneWidth / 2;
        var result = new List<Strip>();
        foreach (var a in curves)
        {
            var (pts, hs) = Resample(a.Points, a.Heights, 2f);
            if (pts.Length < 2) continue;
            for (int side = -1; side <= 1; side += 2)
            {
                var run = new List<Vector2>(); var runH = new List<float>(); int runKind = 0;      // 0 none, 1 solid, 2 dashed
                void Flush()
                {
                    if (run.Count >= 2) result.Add(new Strip { P = run.ToArray(), H = runH.ToArray(), W = [], Dashed = runKind == 2 });
                    run = new List<Vector2>(); runH = new List<float>();
                }
                for (int i = 0; i < pts.Length; i++)
                {
                    var dir = Vector2.Normalize(i + 1 < pts.Length ? pts[i + 1] - pts[i] : pts[i] - pts[i - 1]);
                    // judge slightly inside the path's ends, so the paths that continue this one don't count as neighbours
                    var probeBase = i == 0 ? pts[0] + dir * 0.4f : i == pts.Length - 1 ? pts[i] - dir * 0.4f : pts[i];
                    var q = probeBase + new Vector2(-dir.Y, dir.X) * (side * half);
                    float nearest = float.MaxValue, nearestDot = 0; Lane? nearestLane = null;
                    foreach (var b in curves)
                    {
                        if (ReferenceEquals(a, b)) continue;
                        if (q.X < b.Min.X - 3 || q.X > b.Max.X + 3 || q.Y < b.Min.Y - 3 || q.Y > b.Max.Y + 3) continue;
                        var bp = b.Points;
                        for (int k = 0; k + 1 < bp.Length; k++)
                        {
                            var seg = bp[k + 1] - bp[k];
                            float t = Vector2.Dot(q - bp[k], seg) / seg.LengthSquared();
                            if ((k == 0 && t < 0.001f) || (k == bp.Length - 2 && t > 0.999f)) continue;      // beyond that path's end
                            t = Math.Clamp(t, 0, 1);
                            float d = Vector2.Distance(q, bp[k] + seg * t);
                            if (d < nearest) { nearest = d; nearestDot = Vector2.Dot(Vector2.Normalize(seg), dir); nearestLane = b; }
                        }
                    }
                    int kind;
                    if (nearest < 2.0f) kind = 0;
                    else if (nearest <= 2.5f)
                        kind = MathF.Abs(nearestDot) < 0.7f || a.CurveIndex > nearestLane!.CurveIndex ? 0 : nearestDot > 0 ? 2 : 1;      // drawn once, by the lower-numbered path
                    else kind = 1;
                    if (kind != runKind) { Flush(); runKind = kind; }
                    if (kind != 0) { run.Add(pts[i] + new Vector2(-dir.Y, dir.X) * (side * half)); runH.Add(hs[i]); }
                }
                Flush();
            }
        }
        return result;
    }

    // ---- drawing --------------------------------------------------------------------------------------------

    /// <summary>A painted line; dashed lines are 6 m paint, 9 m gap.</summary>
    private void DrawMark(Graphics g, Strip m)
    {
        float along = 0;
        for (int i = 0; i + 1 < m.P.Length; i++)
        {
            var a = m.P[i]; var b = m.P[i + 1];
            float len = Vector2.Distance(a, b);
            float weight = (m.W[i] + m.W[i + 1]) / 2;
            if (weight > 0.02f && len > 0.001f)
            {
                float ha = m.H[i], hb = m.H[i + 1];
                if (!m.Dashed) Paint(g, a, ha, b, hb, weight);
                else
                {
                    float t = 0;
                    while (t < len)
                    {
                        float phase = (along + t) % 15f;
                        float step = MathF.Max(0.01f, phase < 6f ? MathF.Min(6f - phase, len - t) : MathF.Min(15f - phase, len - t));
                        float t1 = MathF.Min(1, (t + step) / len);
                        if (phase < 6f) Paint(g, Vector2.Lerp(a, b, t / len), ha + (hb - ha) * t / len, Vector2.Lerp(a, b, t1), ha + (hb - ha) * t1, weight);
                        t += step;
                    }
                }
            }
            along += len;
        }
    }

    private void Paint(Graphics g, Vector2 a, float ha, Vector2 b, float hb, float weight)
    {
        var ca = ToCamera(ToTruck(a, ha + 0.02f));
        var cb = ToCamera(ToTruck(b, hb + 0.02f));
        float depth = (ca.Z + cb.Z) / 2;
        float strength = weight * Visibility(depth);
        if (MathF.Max(ca.Z, cb.Z) < Near || strength < 0.03f || MathF.Abs(ca.X) > MathF.Max(depth, 0) * 1.6f + 40) return;
        if (!ProjectSegment(ca, cb, out var pa, out var pb)) return;
        using var pen = new Pen(Mix(Back, Line, strength), Math.Clamp(_focal * 0.2f / MathF.Max(depth, Near), 1f, 7f));
        g.DrawLine(pen, pa, pb);
    }

    /// <summary>
    /// The outline on screen of a band lying on the ground along a line of points, <paramref name="halfWidth"/>
    /// to either side of it. Null if nothing of it is in view.
    /// </summary>
    private PointF[]? Ribbon(Vector2[] pts, float[] hs, float halfWidth, float lift)
    {
        if (pts.Length < 2 || hs.Length != pts.Length) return null;
        var left = new List<PointF>(pts.Length * 2);
        var right = new List<PointF>(pts.Length);
        for (int i = 0; i < pts.Length; i++)
        {
            var dir = Vector2.Normalize(i + 1 < pts.Length ? pts[i + 1] - pts[i] : pts[i] - pts[i - 1]);
            var n = new Vector2(-dir.Y, dir.X) * halfWidth;
            var l = ToCamera(ToTruck(pts[i] - n, hs[i] + lift));
            var r = ToCamera(ToTruck(pts[i] + n, hs[i] + lift));
            if (l.Z < Near || r.Z < Near) continue;
            if ((l.Z + r.Z) / 2 > Far) break;
            left.Add(Project(l)); right.Add(Project(r));
        }
        if (left.Count < 2) return null;
        for (int i = right.Count - 1; i >= 0; i--) left.Add(right[i]);
        return left.ToArray();
    }

    /// <summary>Fills a band outline with a color that is strongest at the bottom of the screen and fades out towards its far end.</summary>
    private static void FillFading(Graphics g, PointF[] outline, Color color, float alpha, float solidPart)
    {
        float bottom = float.MinValue, top = float.MaxValue;
        foreach (var p in outline) { bottom = MathF.Max(bottom, p.Y); top = MathF.Min(top, p.Y); }
        if (bottom - top < 2) return;
        using var brush = new LinearGradientBrush(new PointF(0, bottom + 1), new PointF(0, top - 1), color, color) { WrapMode = WrapMode.TileFlipXY };
        int a = (int)Math.Clamp(alpha * 255, 0, 255);
        brush.InterpolationColors = new ColorBlend
        {
            Colors = [Color.FromArgb(a, color), Color.FromArgb(a, color), Color.FromArgb(0, color)],
            Positions = [0f, solidPart, 1f],
        };
        g.FillPolygon(brush, outline);
    }

    /// <summary>The path the truck is going to drive: a narrow blue band that starts under the truck.</summary>
    private void DrawPath(Graphics g, DriveState s)
    {
        if (s.PathPoints.Length > 3 && Ribbon(s.PathPoints[1..], s.PathHeights[1..], 0.36f, 0.03f) is PointF[] outline) FillFading(g, outline, Blue, 1f, 0.55f);     // from the truck's nose on
    }

    /// <summary>During a lane change: the lane the truck is moving into, tinted blue over its whole width.</summary>
    private void DrawLaneBand(Graphics g, DriveState s)
    {
        if (Ribbon(s.LanePoints, s.LaneHeights, LaneLayout.LaneWidth / 2 - 0.14f, 0.01f) is PointF[] outline) FillFading(g, outline, Colors.LaneBand, 0.85f * _changeShown, 0.6f);
    }

    /// <summary>The truck's footprint on the ground (a rectangle with rounded corners), grown by <paramref name="grow"/> meters.</summary>
    private Vector2[] Footprint(float grow)
    {
        var (min, max) = _mesh.Bounds();
        float x0 = min.X - grow, x1 = max.X + grow, y0 = min.Y - grow, y1 = max.Y + grow, r = 0.55f + grow;
        var pts = new List<Vector2>();
        void Corner(float cx, float cy, float from)
        {
            for (int i = 0; i <= 6; i++)
            {
                float a = from + i * MathF.PI / 12;
                pts.Add(new Vector2(cx + r * MathF.Cos(a), cy + r * MathF.Sin(a)));
            }
        }
        Corner(x1 - r, y1 - r, 0); Corner(x0 + r, y1 - r, MathF.PI / 2); Corner(x0 + r, y0 + r, MathF.PI); Corner(x1 - r, y0 + r, 3 * MathF.PI / 2);
        return pts.ToArray();
    }

    /// <summary>During a lane change: the outline of the truck where it is going to be in the new lane.</summary>
    private void DrawGhost(Graphics g, DriveState s)
    {
        const int at = 5;                                     // the lane points start 15 m behind the truck, 3 m apart
        if (s.LanePoints.Length < at + 2) return;
        float strength = _changeShown * Math.Clamp((MathF.Abs(s.Lane.Offset) - 0.4f) / 1.2f, 0, 1);    // gone once the truck has arrived
        if (strength < 0.03f) return;
        var center = s.LanePoints[at];
        var dir = Vector2.Normalize(s.LanePoints[at + 1] - s.LanePoints[at - 1]);
        var side = new Vector2(-dir.Y, dir.X);
        var shape = Footprint(0.05f);
        var screen = new PointF[shape.Length];
        for (int i = 0; i < shape.Length; i++)
        {
            var c = ToCamera(ToTruck(center + side * shape[i].X + dir * shape[i].Y, s.LaneHeights[at] + 0.03f));
            if (c.Z < Near) return;
            screen[i] = Project(c);
        }
        using var fill = new SolidBrush(Color.FromArgb((int)(26 * strength), Colors.Ghost));
        using var pen = new Pen(Color.FromArgb((int)(235 * strength), Colors.Ghost), MathF.Max(2f, _focal * 0.0026f)) { LineJoin = LineJoin.Round };
        g.FillPolygon(fill, screen);
        g.DrawPolygon(pen, screen);
    }

    /// <summary>The green circle with an arrow on the side the truck is going to move to.</summary>
    private void DrawSignal(Graphics g, DriveState s)
    {
        const float W = LaneLayout.LaneWidth;
        int side = s.Signal;
        Vector3 ground;
        if (s.LanePoints.Length >= 8)
        {
            // just outside the lane the truck is moving into, level with the truck's tail
            var p = s.LanePoints[4];
            var dir = Vector2.Normalize(s.LanePoints[5] - s.LanePoints[3]);
            float outward = s.Lane.LaneChange != 0 ? W / 2 + 1.5f : W * 1.5f + 1.5f;
            ground = ToTruck(p + new Vector2(-dir.Y, dir.X) * (side * outward), s.LaneHeights[4]);
        }
        else ground = new Vector3(side * 9f, -3f, 0);
        var c = ToCamera(ground);
        if (c.Z < Near) return;
        var at = Project(c);
        float r = Math.Clamp(_focal * 0.85f / c.Z, 12f, 34f);
        using var disc = new SolidBrush(Green);
        g.FillEllipse(disc, at.X - r, at.Y - r, 2 * r, 2 * r);
        using var pen = new Pen(Color.White, r * 0.2f) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };
        float tip = at.X + side * r * 0.5f, tail = at.X - side * r * 0.5f, head = r * 0.36f;
        g.DrawLine(pen, tail, at.Y, tip, at.Y);
        g.DrawLines(pen, [new PointF(tip - side * head, at.Y - head), new PointF(tip, at.Y), new PointF(tip - side * head, at.Y + head)]);
    }

    private static int NearestRouteIndex(DriveState s)
    {
        int nearest = 0; float best = float.MaxValue;
        for (int i = 0; i < s.RoutePoints.Length; i++)
        {
            float d = Vector2.DistanceSquared(s.RoutePoints[i], s.Position);
            if (d < best) { best = d; nearest = i; }
        }
        return nearest;
    }

    /// <summary>Another vehicle: a plain grey model of its type (red when it is in the way), fading out with distance.</summary>
    private void DrawVehicle(Graphics g, in ShownVehicle v, Vector3 camera)
    {
        var origin = ToTruck(v.Position, v.Height);
        if (MathF.Abs(origin.Z) > 6f) return;                                   // on a road above or below
        var c = ToCamera(origin);
        if (c.Z < Near + 8f || c.Z > Far || MathF.Abs(c.X) > c.Z * 1.3f + 12f) return;
        float strength = Visibility(c.Z);
        if (strength < 0.04f) return;
        var model = VehicleModel.Get(v.Kind);
        var scale = model.ScaleFor(v.Length, v.Width, v.Tall);
        var forward = new Vector2(Vector2.Dot(v.Forward, _right), Vector2.Dot(v.Forward, _fwd));
        var right = new Vector2(forward.Y, -forward.X);

        // shadow: the footprint, a little larger
        float hw = model.Width * scale.X / 2 + 0.25f, hl = model.Length * scale.Y / 2 + 0.25f;
        var shadow = new PointF[4];
        ReadOnlySpan<(float X, float Y)> corners = [(-hw, -hl), (hw, -hl), (hw, hl), (-hw, hl)];
        bool shadowOk = true;
        for (int i = 0; i < 4 && shadowOk; i++)
        {
            var q = ToCamera(new Vector3(origin.X + right.X * corners[i].X + forward.X * corners[i].Y, origin.Y + right.Y * corners[i].X + forward.Y * corners[i].Y, origin.Z + 0.02f));
            if (q.Z < Near) shadowOk = false; else shadow[i] = Project(q);
        }
        if (shadowOk) { using var dark = new SolidBrush(Color.FromArgb((int)(110 * strength * Colors.Shadow), 0, 0, 0)); g.FillPolygon(dark, shadow); }

        VehiclePainter.Draw(g, model, origin, forward, scale, camera,
            p => { var q = ToCamera(p); return q.Z < Near ? null : Project(q); }, v.Blocking, strength, Back, _focal / c.Z > 9f);
    }

    /// <summary>
    /// One of the truck's own trailers, in a lighter paint than traffic: its shadow, its model at its real size, and on
    /// the last one of the chain the blinkers (the truck's own rear lamps are hidden behind it).
    /// </summary>
    private void DrawTrailer(Graphics g, DriveState s, int index, Vector3 camera)
    {
        var t = s.Trailers[index];
        var shape = t.Shape;
        var origin = ToTruck(t.Position, _height + t.Height - s.Height);
        var forward = new Vector2(Vector2.Dot(t.Forward, _right), Vector2.Dot(t.Forward, _fwd));
        if (forward.LengthSquared() < 0.5f) return;
        forward = Vector2.Normalize(forward);
        var right = new Vector2(forward.Y, -forward.X);
        Vector3 At(float x, float y, float z) => new(origin.X + right.X * x + forward.X * y, origin.Y + right.Y * x + forward.Y * y, origin.Z + z);

        var shadow = new PointF[4];
        ReadOnlySpan<(float X, float Y)> corners = [(-shape.HalfWidth - 0.25f, shape.Rear - 0.3f), (shape.HalfWidth + 0.25f, shape.Rear - 0.3f), (shape.HalfWidth + 0.25f, shape.Front + 0.2f), (-shape.HalfWidth - 0.25f, shape.Front + 0.2f)];
        bool shadowOk = true;
        for (int i = 0; i < 4 && shadowOk; i++)
        {
            var q = ToCamera(At(corners[i].X, corners[i].Y, 0.015f));
            if (q.Z < Near) shadowOk = false; else shadow[i] = Project(q);
        }
        if (shadowOk) { using var dark = new SolidBrush(Color.FromArgb((int)(120 * Colors.Shadow), 0, 0, 0)); g.FillPolygon(dark, shadow); }

        VehiclePainter.Draw(g, VehicleModel.ForTrailer(shape), origin, forward, Vector3.One, camera,
            p => { var q = ToCamera(p); return q.Z < Near ? null : Project(q); }, false, 1f, Back, true, Colors.Trailer, TrailerOpacity ?? Colors.TrailerOpacity);

        if (index != s.Trailers.Length - 1 || Environment.TickCount64 / 400 % 2 != 0) return;
        float lamp = shape.Body switch
        {
            TrailerBody.Box => MathF.Max(shape.Deck, 2 * shape.WheelRadius + 0.08f) + 0.17f,
            TrailerBody.Flat or TrailerBody.LowBed => shape.Deck - 0.12f,
            _ => MathF.Max(shape.Deck, 2 * shape.WheelRadius + 0.08f) - 0.22f,
        };
        foreach (int side in (ReadOnlySpan<int>)[-1, 1])
        {
            if (!(side < 0 ? s.LeftBlinker : s.RightBlinker)) continue;
            var c = ToCamera(At(side * (shape.HalfWidth - 0.4f), shape.Rear - 0.03f, lamp));
            if (c.Z < Near) continue;
            var mid = Project(c);
            float glow = _focal * 0.32f / c.Z, core = glow * 0.45f;
            using var halo = new SolidBrush(Color.FromArgb(80, Amber));
            g.FillEllipse(halo, mid.X - glow, mid.Y - glow, 2 * glow, 2 * glow);
            using var brush = new SolidBrush(Amber);
            g.FillEllipse(brush, mid.X - core, mid.Y - core * 0.6f, 2 * core, 1.2f * core);
        }
    }

    /// <summary>The truck: a soft shadow on the ground, the picture of its 3D model, and its rear lamps.</summary>
    private void DrawTruck(Graphics g, DriveState s)
    {
        if (_sprite == null || _spriteFocal != _focal || !ReferenceEquals(_spriteMesh, _mesh) || _spriteCamera != _camera)
        {
            _sprite?.Dispose();
            (_sprite, _spriteOffset) = TruckSprite.Render(_mesh, ToCamera, _focal, new Vector3(0, -_camera.Back, _camera.Up));
            _spriteFocal = _focal; _spriteMesh = _mesh; _spriteCamera = _camera;
        }

        var shape = Footprint(0.5f);
        var shadow = new PointF[shape.Length];
        for (int i = 0; i < shape.Length; i++) shadow[i] = Project(ToCamera(new Vector3(shape[i].X, shape[i].Y, 0.01f)));
        using (var path = new GraphicsPath())
        {
            path.AddPolygon(shadow);
            using var brush = new PathGradientBrush(path) { CenterColor = Color.FromArgb((int)(130 * Colors.Shadow), 0, 0, 0), SurroundColors = [Color.FromArgb(0, 0, 0, 0)], FocusScales = new PointF(0.62f, 0.72f) };
            g.FillPath(brush, path);
        }

        g.DrawImageUnscaled(_sprite, (int)MathF.Round(_cx) + _spriteOffset.X, (int)MathF.Round(_cy) + _spriteOffset.Y);

        bool blinkOn = Environment.TickCount64 / 400 % 2 == 0;
        for (int i = 0; i < _mesh.TailLights.Count; i++)
        {
            var (c, hw, hh) = _mesh.TailLights[i];
            bool blinking = (c.X < 0 ? s.LeftBlinker : s.RightBlinker) && blinkOn;
            ReadOnlySpan<Vector3> quad = [new(c.X - hw, c.Y, c.Z - hh), new(c.X + hw, c.Y, c.Z - hh), new(c.X + hw, c.Y, c.Z + hh), new(c.X - hw, c.Y, c.Z + hh)];
            var lamp = new PointF[4];
            for (int k = 0; k < 4; k++) lamp[k] = Project(ToCamera(quad[k]));
            if (blinking)
            {
                var mid = Project(ToCamera(c));
                float glow = _focal * 0.02f;
                using var halo = new SolidBrush(Color.FromArgb(70, Amber));
                g.FillEllipse(halo, mid.X - glow, mid.Y - glow, 2 * glow, 2 * glow);
            }
            using var brush = new SolidBrush(blinking ? Amber : Color.FromArgb(205, 38, 38));
            g.FillPolygon(brush, lamp);
        }
    }

    private void DrawHud(Graphics g, int width, int height, DriveState s)
    {
        using var huge = new Font("Segoe UI", 44, FontStyle.Bold);
        using var mid = new Font("Segoe UI", 13);
        using var small = new Font("Segoe UI", 10);
        using var white = new SolidBrush(Colors.Text);
        using var dim = new SolidBrush(Colors.Dim);
        var center = new StringFormat { Alignment = StringAlignment.Center };

        if (!s.Connected)
        {
            g.DrawString("Waiting for Euro Truck Simulator 2", mid, white, width / 2f, height * 0.18f, center);
            g.DrawString("Start the game with the TruckPilot plugin and load into the truck.", small, dim, width / 2f, height * 0.18f + 30, center);
            return;
        }

        // Speed, top center; under it what is holding the speed down, if anything
        g.DrawString($"{MathF.Abs(s.Speed) * 3.6f:0}", huge, white, width / 2f, 14, center);
        string unit = !s.Engaged ? "km/h" : s.ThrottleOverride ? "km/h  ·  accelerator" : s.Limiter == TruckPilot.Core.SpeedLimiter.Curve ? "km/h  ·  slowing for a curve"
            : s.Limiter == TruckPilot.Core.SpeedLimiter.Vehicle ? "km/h  ·  following" : "km/h";
        g.DrawString(unit, small, dim, width / 2f, 86, center);

        // Set speed, right of the speed limit: grey while off, blue while it is being held
        if (s.Engaged || s.SetSpeed > 0)
        {
            var box = new RectangleF(width / 2f + 158, 28, 62, 54);
            using var frame = new Pen(s.Engaged ? Blue : Colors.Inactive, 2.5f);
            using var boxPath = new GraphicsPath();
            boxPath.AddArc(box.X, box.Y, 16, 16, 180, 90); boxPath.AddArc(box.Right - 16, box.Y, 16, 16, 270, 90);
            boxPath.AddArc(box.Right - 16, box.Bottom - 16, 16, 16, 0, 90); boxPath.AddArc(box.X, box.Bottom - 16, 16, 16, 90, 90);
            boxPath.CloseFigure();
            g.DrawPath(frame, boxPath);
            using var setFont = new Font("Segoe UI", 16, FontStyle.Bold);
            using var tiny = new Font("Segoe UI", 7.5f, FontStyle.Bold);
            using var ink = new SolidBrush(s.Engaged ? Blue : Colors.Dim);
            g.DrawString("SET", tiny, dim, box.X + box.Width / 2, box.Y + 5, center);
            g.DrawString($"{s.SetSpeed * 3.6f:0}", setFont, ink, box.X + box.Width / 2, box.Y + 18, center);
        }

        // Speed limit sign, right of the speed
        if (s.SpeedLimit > 0)
        {
            var sign = new RectangleF(width / 2f + 92, 28, 54, 54);
            using var red = new Pen(Color.FromArgb(226, 52, 52), 5);
            using var face = new SolidBrush(Color.White);
            using var ink = new SolidBrush(Color.FromArgb(24, 26, 30));
            using var signFont = new Font("Segoe UI", 16, FontStyle.Bold);
            g.FillEllipse(face, sign);
            g.DrawEllipse(red, sign);
            g.DrawString($"{s.SpeedLimit * 3.6f:0}", signFont, ink, sign.X + sign.Width / 2, sign.Y + 13, center);
        }

        // Steering wheel, left of the speed: white on a blue disc = steering, grey = available, dark = not available
        {
            var icon = new RectangleF(width / 2f - 146, 28, 54, 54);
            float mx = icon.X + icon.Width / 2, my = icon.Y + icon.Height / 2;
            if (s.Engaged) { using var disc = new SolidBrush(Blue); g.FillEllipse(disc, icon); }
            var c = s.Engaged ? Color.White : s.CanEngage ? Colors.Dim : Colors.Inactive;
            float r = s.Engaged ? 15.5f : 22f;
            using var pen = new Pen(c, s.Engaged ? 4f : 4.5f) { StartCap = LineCap.Round, EndCap = LineCap.Round };
            g.DrawEllipse(pen, mx - r, my - r, 2 * r, 2 * r);
            g.DrawLine(pen, mx - r + 2, my + 1, mx + r - 2, my + 1);
            g.DrawLine(pen, mx, my + 1, mx, my + r - 2);
            using var hub = new SolidBrush(c);
            g.FillEllipse(hub, mx - r * 0.3f, my - r * 0.3f + 1, r * 0.6f, r * 0.6f);
        }

        // Message line, below the speed
        string message = s.MessageAgeSeconds < 6 && s.Message.Length > 0 ? s.Message
            : s.Engaged ? "" : s.CanEngage ? $"TruckPilot available: press {KeyNames.Describe(Settings.Current.KeyFor(BindAction.Engage))}" : s.Paused ? "Paused" : "";
        if (message.Length > 0)
        {
            bool warn = s.MessageIsWarning && s.MessageAgeSeconds < 6;
            var size = g.MeasureString(message, mid);
            var box = new RectangleF(width / 2f - size.Width / 2 - 18, 118, size.Width + 36, 40);
            using var back = new SolidBrush(warn ? Color.FromArgb(235, 196, 40, 40) : Colors.MessageBack);
            using var path = new GraphicsPath();
            path.AddArc(box.X, box.Y, 20, 20, 180, 90); path.AddArc(box.Right - 20, box.Y, 20, 20, 270, 90);
            path.AddArc(box.Right - 20, box.Bottom - 20, 20, 20, 0, 90); path.AddArc(box.X, box.Bottom - 20, 20, 20, 90, 90);
            path.CloseFigure();
            g.FillPath(back, path);
            using var messageInk = new SolidBrush(warn ? Color.White : Colors.MessageText);
            g.DrawString(message, mid, messageInk, width / 2f, box.Y + 8, center);
        }
        // Navigation, top left: the next thing the route does, and the route itself
        {
            float navWidth = MathF.Max(160, width / 2f - 175), y = 16;
            if (s.Maneuver.Length > 0)
            {
                using var navFont = new Font("Segoe UI", 15, FontStyle.Bold);
                using var navInk = new SolidBrush(s.NoaOn ? Blue : white.Color);
                var box = new RectangleF(16, y, navWidth, 60);
                g.DrawString(s.Maneuver, navFont, navInk, box);
                y += g.MeasureString(s.Maneuver, navFont, (int)navWidth).Height + 2;
            }
            if (s.NavStatus.Length > 0) g.DrawString((s.NoaOn ? "Navigate on Autopilot  ·  " : "") + s.NavStatus, small, dim, new RectangleF(18, y, navWidth, 60));
        }
        if (ShowKeyHint)
        {
            var keys = Settings.Current;
            string K(BindAction a) => KeyNames.Describe(keys.KeyFor(a));
            g.DrawString($"{K(BindAction.Engage)} on / off    {K(BindAction.SpeedDown)} / {K(BindAction.SpeedUp)} set speed    blinker changes lane    brake or steer to take over",
                small, dim, width / 2f, height - 26, center);
        }
        // only problems with reading traffic, not the vehicle count
        if (s.TrafficStatus.Length > 0 && !s.TrafficStatus.StartsWith("traffic:", StringComparison.Ordinal)) g.DrawString(s.TrafficStatus, small, dim, 12, height - 26);
    }
}
