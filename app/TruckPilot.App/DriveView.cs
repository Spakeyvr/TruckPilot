using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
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
internal sealed partial class DriveView(LaneMap map) : IDisposable
{
    // Where the picture is taken from: meters behind and above the truck, looking down this many degrees, and how
    // large (focal length per window height) and where (share of the height) the truck is. With a trailer the camera
    // goes further back and higher, so the whole rig is in the picture and the cab shows over the trailer.
    private readonly record struct CameraSetup(float Back, float Up, float PitchDegrees, float Focal, float Center);
    private static readonly CameraSetup Solo = new(24f, 16f, 23f, 1.32f, 0.49f), Towing = TowingCamera();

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
    internal sealed record Palette(
        Color Back, Color Line, Color Text, Color Dim, Color Inactive, Color MessageBack, Color MessageText,
        Color LaneBand, Color Ghost, Color Trailer, float Shadow, float TrailerOpacity,
        Color Asphalt, Color DirtAsphalt, Color SidewalkTop, Color CurbTop, Color CurbWall, Color CurbShadow,
        Color SurfaceLine, Color StopBar, Color Arrow);
    // Dark palette mimics Tesla FSD night mode: deep pitch-black midnight asphalt, warm lit matte-gray sidewalk
    // blocks dissolving smoothly into midnight Back, sleek luminous curb rims over shaded 3D risers, and crisp white lines.
    internal static readonly Palette Dark = new(
        Color.FromArgb(9, 9, 15), Color.FromArgb(139, 144, 154), Color.FromArgb(240, 242, 246), Color.FromArgb(128, 132, 142),
        Color.FromArgb(70, 73, 80), Color.FromArgb(225, 44, 46, 51), Color.FromArgb(240, 242, 246),
        Color.FromArgb(34, 60, 122), Color.FromArgb(184, 202, 236), Color.FromArgb(222, 226, 233), 1f, 0.84f,
        Asphalt: Color.FromArgb(6, 7, 13), DirtAsphalt: Color.FromArgb(24, 25, 29),
        SidewalkTop: Color.FromArgb(74, 69, 66), CurbTop: Color.FromArgb(163, 156, 148),
        CurbWall: Color.FromArgb(38, 42, 50), CurbShadow: Color.FromArgb(7, 9, 13),
        SurfaceLine: Color.FromArgb(248, 245, 239),
        StopBar: Color.FromArgb(238, 242, 248), Arrow: Color.FromArgb(182, 188, 200));
    // Light palette mimics Tesla FSD day mode: crisp pure-white road, elevated soft cool-gray sidewalk blocks fading
    // outward into airy mist, sunlit curb bevel rim over shaded 3D drop wall, and crisp slate markings.
    internal static readonly Palette Light = new(
        Color.FromArgb(238, 241, 246), Color.FromArgb(160, 165, 174), Color.FromArgb(28, 30, 34), Color.FromArgb(108, 113, 122),
        Color.FromArgb(190, 194, 201), Color.FromArgb(240, 255, 255, 255), Color.FromArgb(28, 30, 34),
        Color.FromArgb(178, 202, 244), Color.FromArgb(60, 104, 196), Color.FromArgb(196, 202, 212), 0.3f, 0.88f,
        Asphalt: Color.FromArgb(252, 253, 255), DirtAsphalt: Color.FromArgb(242, 240, 236),
        SidewalkTop: Color.FromArgb(204, 209, 218), CurbTop: Color.FromArgb(224, 229, 237),
        CurbWall: Color.FromArgb(160, 167, 180), CurbShadow: Color.FromArgb(136, 144, 158),
        SurfaceLine: Color.FromArgb(132, 140, 154),
        StopBar: Color.FromArgb(110, 118, 132), Arrow: Color.FromArgb(154, 162, 176));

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
        public bool Dashed, Taper;
        /// <summary>True on roads with no painted lane lines: drawn noticeably more faded when disengaged to show lower confidence.</summary>
        public bool LowConfidence;
        public bool IsCenterDivider;
        public bool IsMedianEdge;
        public bool IsPrefabOpenEdge;
        public bool IsShortPrefabFragment;
    }

    private List<Strip> _marks = new();
    private Vector2 _cachedAt = new(float.MaxValue);
    private Vector2[]? _cachedRoute;
    private Vector2[] _corridor = [];
    private float[] _corridorHeights = [];
    private int _cachedRouteLength;
    private readonly Dictionary<Sectors.PrefabItem, List<Strip>> _prefabMarks = new();

    // the truck's picture, made once per window size (debounced during live resize / camera ease)
    private readonly TruckMesh _mesh = TruckMesh.BuiltIn();
    private Bitmap? _sprite;
    private Point _spriteOffset;
    private float _spriteFocal;
    private TruckMesh? _spriteMesh;
    private bool _spriteLight;
    private double _spriteDirtyAt;
    private float _lastWantFocal;
    private CameraSetup _lastWantCamera;
    private bool _lastWantLight;

    // cached static footprints & reusable GDI+ objects (zero per-frame Pen / Font / StringFormat leaks)
    private Vector2[]? _shadowFootprint, _ghostFootprint;
    private Bitmap? _topFade, _bottomFade;
    private Color _fadeColor;
    private readonly Pen _roadPen = new(Color.Gray, 1f) { StartCap = LineCap.Round, EndCap = LineCap.Round };
    private readonly StringFormat _centerFmt = new() { Alignment = StringAlignment.Center };
    private readonly StringFormat _hintFmt = new() { Alignment = StringAlignment.Center, Trimming = StringTrimming.EllipsisCharacter, FormatFlags = StringFormatFlags.NoWrap };
    private float _hudFontScale = -1f;
    private Font? _fHuge, _fMid, _fSmall, _fSet, _fTiny, _fSign, _fNav, _fNag;

    // smooth Solo <-> Towing camera easing
    private float _camBlend;
    private bool _camInit;

    // lane change display and normal-Autopilot <-> highway path-planner merge/split animation
    private float _changeShown;
    private int _lastChangeDir;
    private float _pathBlend; // 0 = two blue lane lines, 1 = merged centered blue path planner ribbon
    /// <summary>Optional fixed blend override (0..1) for --snapshot previews of mid-transition frames.</summary>
    public float? OverridePathBlend;
    private readonly List<(int What, float Distance)> _vehicleOrder = new();        // -1 = the truck, -2 - i = trailer i, else a vehicle
    // smoothed truck-local trailer poses (eliminates suspension / frame-boundary jitter in the driving view)
    private readonly List<(Vector2 Pos, Vector2 Fwd, float RelHeight, string Key)> _trailerPoses = new();
    // velocity-compensated smoothed world poses for AI traffic vehicles (eliminates async-read & heading/height jitter with zero steady-state lag)
    private sealed class VehiclePose
    {
        public Vector2 Pos, Fwd, Vel, LastRawPos;
        public float Height;
        public long LastSeenDraw, LastTrafficSeq;
        public double LastRawSimTime;
    }
    private readonly Dictionary<uint, VehiclePose> _vehiclePoses = new();
    private readonly List<(Vector2 Pos, Vector2 Fwd, float Height)> _drawnVehicles = new();
    private readonly List<uint> _staleVehicleIds = new();
    private long _drawTick;
    private double _lastDrawWall, _lastDrawSim;

    /// <summary>The line about the keys at the bottom.</summary>
    public bool ShowKeyHint = true;

    /// <summary>Show everything at full strength at once instead of easing it in (for single pictures).</summary>
    public bool Instant;

    // per-frame followed lane boundaries (used to hide gray markings directly underneath active blue lane lines)
    private Vector2[] _followedLeft = [], _followedRight = [];
    private Vector2 _followedMin, _followedMax;
    private float _followedLeftGrayScale = 1f, _followedRightGrayScale = 1f;
    // per-frame camera
    private Vector2 _pos, _fwd, _right;
    private float _height, _focal, _cx, _cy, _sin, _cos, _screenBottom;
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
        g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
        _pos = s.Position; _fwd = s.Forward; _right = new Vector2(-_fwd.Y, _fwd.X);
        // Ground level of the picture: the exact interpolated route height at the truck's S, tracking smoothly without multi-meter hill lag.
        float ground = s.Lane.HasLane && float.IsFinite(s.RouteGroundHeight) ? s.RouteGroundHeight
            : s.Lane.HasLane && s.RouteHeights.Length == s.RoutePoints.Length && s.RoutePoints.Length > 0 ? s.RouteHeights[RouteIndexFor(s)]
            : s.Height;

        double wallNow = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
        float wallDt = _lastDrawWall > 0 ? Math.Clamp((float)(wallNow - _lastDrawWall), 0.001f, 0.05f) : 0.016f;
        // Match the old 60 Hz response at any display refresh rate.
        _height = Instant || _lastDrawWall == 0 || MathF.Abs(ground - _height) > 2.5f
            ? ground : _height + (ground - _height) * (1f - MathF.Pow(0.65f, wallDt * 60f));
        _lastDrawWall = wallNow;

        float targetCam = s.Connected && s.Trailers.Length > 0 ? 1f : 0f;
        if (Instant || !_camInit) { _camBlend = targetCam; _camInit = true; }
        else _camBlend += (targetCam - _camBlend) * (1f - MathF.Exp(-wallDt / 0.22f));
        if (MathF.Abs(_camBlend - targetCam) < 0.002f) _camBlend = targetCam;
        float cb = _camBlend * _camBlend * (3f - 2f * _camBlend);
        _camera = new CameraSetup(
            Solo.Back + (Towing.Back - Solo.Back) * cb,
            Solo.Up + (Towing.Up - Solo.Up) * cb,
            Solo.PitchDegrees + (Towing.PitchDegrees - Solo.PitchDegrees) * cb,
            Solo.Focal + (Towing.Focal - Solo.Focal) * cb,
            Solo.Center + (Towing.Center - Solo.Center) * cb);

        float pitch = _camera.PitchDegrees * MathF.PI / 180f;
        _sin = MathF.Sin(pitch); _cos = MathF.Cos(pitch);
        _focal = height * _camera.Focal;             // set by the height, so the truck sits at the same place in any window shape
        _cx = width / 2f; _cy = height * _camera.Center; _screenBottom = height;
        g.Clear(Back);

        if (s.Connected)
        {
            UpdateSurfaceBlend(s, wallDt);
            RefreshScene(s);
            bool changing = s.Engaged && s.Lane.LaneChange != 0;
            if (changing) _lastChangeDir = s.Lane.LaneChange;
            _changeShown = Instant ? (changing ? 1 : 0) : _changeShown + ((changing ? 1f : 0f) - _changeShown) * (1f - MathF.Exp(-wallDt / 0.11f));
            if (_changeShown < 0.01f && !changing) _lastChangeDir = 0;

            float pathTarget = s.Engaged && s.ShowPathPlanner ? 1f : 0f;
            if (OverridePathBlend is float ov) _pathBlend = Math.Clamp(ov, 0f, 1f);
            else if (!s.Engaged) _pathBlend = 0f;
            else if (Instant) _pathBlend = pathTarget;
            else
            {
                // Deliberate ~0.70 s linear progress (eased with cubic smoothstep when drawing) so the two blue lines
                // visibly glide together into the path planner and split back out onto the lane lines.
                float step = wallDt / 0.70f;
                _pathBlend = _pathBlend < pathTarget
                    ? MathF.Min(pathTarget, _pathBlend + step)
                    : MathF.Max(pathTarget, _pathBlend - step);
            }

            DrawRoadSurfaces(g, width, height);
            if (_changeShown > 0.02f && !s.TakeOverNow) DrawLaneBand(g, s);
            PrepareFollowedBoundaries(s);
            foreach (var m in _marks) DrawMark(g, m, !s.Engaged && m.LowConfidence);
            DrawIntersectionMarkings(g);
            DrawHorizonFog(g, width, height);
            if (s.Engaged && !s.TakeOverNow) DrawAutopilotGuidance(g, s);
            if (_changeShown > 0.02f && !s.TakeOverNow) DrawGhost(g, s);
        }
        // The truck, its trailers and the vehicles around it, farthest from the viewer first so nearer ones cover them.
        var camera = new Vector3(0, -_camera.Back, _camera.Up);
        _vehicleOrder.Clear();
        _vehicleOrder.Add((-1, camera.LengthSquared()));
        if (s.Connected)
        {
            UpdateTrailerPoses(s, wallDt);
            for (int i = 0; i < _trailerPoses.Count; i++)
            {
                var tp = _trailerPoses[i];
                var shape = s.Trailers[i].Shape;
                var midXY = tp.Pos + tp.Fwd * ((shape.Front + shape.Rear) / 2);
                _vehicleOrder.Add((-2 - i, Vector3.DistanceSquared(new Vector3(midXY.X, midXY.Y, tp.RelHeight), camera)));
            }
            UpdateVehiclePoses(s, wallDt);
            for (int i = 0; i < _drawnVehicles.Count; i++)
            {
                var vp = _drawnVehicles[i];
                _vehicleOrder.Add((i, Vector3.DistanceSquared(ToTruck(vp.Pos, vp.Height), camera)));
            }
        }
        else { _trailerPoses.Clear(); _vehiclePoses.Clear(); _drawnVehicles.Clear(); _lastDrawWall = _lastDrawSim = 0; }
        _vehicleOrder.Sort(static (a, b) => b.Distance.CompareTo(a.Distance));
        foreach (var (what, _) in _vehicleOrder)
        {
            if (what == -1) DrawTruck(g, s);
            else if (what <= -2) DrawTrailer(g, s, -2 - what, camera);
            else DrawVehicle(g, s.Vehicles[what], _drawnVehicles[what], camera);
        }
        if (s.Connected && s.Engaged && s.Signal != 0 && (s.Lane.LaneChange == s.Signal || (s.Lane.LaneChange == 0 && s.SignalWaiting))) DrawSignal(g, s);
        if (s.Connected && s.Engaged && s.NagStage >= 2 && !s.TakeOverNow) DrawNagGlow(g, width, height, s);
        if (s.Connected || !s.TakeOverNow) DrawHud(g, width, height, s);
        if (s.Connected && s.Engaged && s.NagStage > 0 && !s.TakeOverNow) DrawNagCard(g, width, s);
        if (s.TakeOverNow) DrawTakeOverOverlay(g, width, height, s);
    }

    private void DisposeHudFonts()
    {
        _fHuge?.Dispose(); _fMid?.Dispose(); _fSmall?.Dispose(); _fSet?.Dispose();
        _fTiny?.Dispose(); _fSign?.Dispose(); _fNav?.Dispose(); _fNag?.Dispose();
        _fHuge = _fMid = _fSmall = _fSet = _fTiny = _fSign = _fNav = _fNag = null;
        _hudFontScale = -1f;
    }

    private void EnsureHudFonts(float scale)
    {
        if (MathF.Abs(scale - _hudFontScale) < 0.01f && _fHuge != null) return;
        DisposeHudFonts();
        _hudFontScale = scale;
        // GraphicsUnit.Pixel prevents Windows DPI from double-scaling fonts against pixel-laid-out HUD boxes.
        _fHuge = new Font("Segoe UI", 58f * scale, FontStyle.Bold, GraphicsUnit.Pixel);
        _fMid = new Font("Segoe UI", 17.5f * scale, FontStyle.Regular, GraphicsUnit.Pixel);
        _fSmall = new Font("Segoe UI", 13.5f * scale, FontStyle.Regular, GraphicsUnit.Pixel);
        _fSet = new Font("Segoe UI", 21.5f * scale, FontStyle.Bold, GraphicsUnit.Pixel);
        _fTiny = new Font("Segoe UI", 10f * scale, FontStyle.Bold, GraphicsUnit.Pixel);
        _fSign = new Font("Segoe UI", 21.5f * scale, FontStyle.Bold, GraphicsUnit.Pixel);
        _fNav = new Font("Segoe UI", 20f * scale, FontStyle.Bold, GraphicsUnit.Pixel);
        _fNag = new Font("Segoe UI", 16.5f * scale, FontStyle.Bold, GraphicsUnit.Pixel);
    }

    public void Dispose()
    {
        _sprite?.Dispose();
        _topFade?.Dispose();
        _bottomFade?.Dispose();
        _roadPen.Dispose();
        _centerFmt.Dispose();
        _hintFmt.Dispose();
        DisposeHudFonts();
        DisposeRoadSurfaces();
    }

    // ---- what to show ---------------------------------------------------------------------------------------

    // Both road markings and traffic belong to the deck at their own position.
    // A fixed height cut relative to the cab makes traffic disappear on hills.
    private float RoadLevel(Vector2 pt, float h, out float distanceSquared)
    {
        distanceSquared = float.MaxValue;
        float bestH = _height, nearest = float.MaxValue;
        for (int k = 0; k < _corridor.Length; k++)
        {
            float d = Vector2.DistanceSquared(pt, _corridor[k]);
            nearest = MathF.Min(nearest, d);
            if (d >= distanceSquared || MathF.Abs(h - _corridorHeights[k]) >= 5f) continue;
            distanceSquared = d;
            bestH = _corridorHeights[k];
        }
        // Allow a second deck within one sample, never a distant point up the slope.
        if (distanceSquared == float.MaxValue) return 0f;
        if (distanceSquared > nearest && MathF.Sqrt(distanceSquared) > MathF.Sqrt(nearest) + 6f) return 0f;
        return Math.Clamp((5f - MathF.Abs(h - bestH)) / 1.5f, 0, 1);
    }

    /// <summary>
    /// Rebuilds the list of lane lines to draw. Only what belongs to the road being driven is shown: pieces
    /// within about 30 m of the route (60 m behind to 260 m ahead of the truck) that are on the same level as
    /// the route there. That keeps the opposite carriageway, ramps and the junction being crossed, and drops
    /// roads passing underneath or overhead and unrelated roads nearby. Pieces fade out between 30 and 45 m.
    /// </summary>
    private void RefreshScene(DriveState s)
    {
        var surfMode = EffectiveSurfaceMode();
        bool offHw = IsOffHighwayForSurfaces(s);
        if (Vector2.Distance(_cachedAt, _pos) < 8f && ReferenceEquals(_cachedRoute, s.RoutePoints) && _cachedRouteLength == s.RoutePoints.Length
            && _cachedOffHighway == offHw && _cachedSurfaceMode == surfMode) return;
        _cachedAt = _pos; _cachedRoute = s.RoutePoints; _cachedRouteLength = s.RoutePoints.Length;
        _cachedOffHighway = offHw; _cachedSurfaceMode = surfMode;

        // The corridor: the route around the truck, or just the truck's own spot when it is on no lane.
        // Off-highway uses a slightly wider corridor so cross-streets at intersections stretch cleanly across the viewport.
        bool wideCity = surfMode != RoadSurfaceMode.Off && (offHw || surfMode == RoadSurfaceMode.Always);
        Vector2[] corridor; float[] corridorHeights; float full, zero;
        if (s.Lane.HasLane && s.RoutePoints.Length >= 2)
        {
            int nearest = RouteIndexFor(s);
            int from = nearest, to = nearest; float back = 0, ahead = 0;
            while (from > 0 && back < 60f) { back += Vector2.Distance(s.RoutePoints[from], s.RoutePoints[from - 1]); from--; }
            while (to < s.RoutePoints.Length - 1 && ahead < 260f) { ahead += Vector2.Distance(s.RoutePoints[to], s.RoutePoints[to + 1]); to++; }
            (corridor, corridorHeights) = Resample(s.RoutePoints.AsSpan(from, to - from + 1), s.RouteHeights.AsSpan(from, to - from + 1), 6f);
            full = wideCity ? 46f : 30f; zero = wideCity ? 66f : 45f;
        }
        else { corridor = [_pos]; corridorHeights = [_height]; full = 90f; zero = 130f; }
        _corridor = corridor;
        _corridorHeights = corridorHeights;

        var min = new Vector2(float.MaxValue); var max = new Vector2(float.MinValue);
        foreach (var c in corridor) { min = Vector2.Min(min, c); max = Vector2.Max(max, c); }
        min -= new Vector2(zero); max += new Vector2(zero);
        bool Touches(Vector2 lo, Vector2 hi) => hi.X >= min.X && lo.X <= max.X && hi.Y >= min.Y && lo.Y <= max.Y;

        float PointWeight(Vector2 pt, float h)
        {
            float level = RoadLevel(pt, h, out float bestD);
            float lateral = Math.Clamp((zero - MathF.Sqrt(bestD)) / (zero - full), 0, 1);
            return lateral * level;
        }

        float[]? Weights(Vector2[] pts, float[] hs)
        {
            var w = new float[pts.Length];
            bool any = false;
            for (int i = 0; i < pts.Length; i++)
            {
                w[i] = PointWeight(pts[i], hs[i]);
                any |= w[i] > 0;
            }
            return any ? w : null;
        }

        var marks = new List<Strip>();
        var curbGlowPolys = new List<SurfacePoly>();
        var curbRimPolys = new List<SurfacePoly>();
        var asphaltPolys = new List<SurfacePoly>();
        var plateCurbGlowPolys = new List<SurfacePoly>();
        var plateCurbRimPolys = new List<SurfacePoly>();
        var plateAsphaltPolys = new List<SurfacePoly>();
        var aprons = new List<DrivewayApron>();
        var dirtPolys = new List<SurfacePoly>();
        var islandPolys = new List<IslandPoly>();
        var stopBars = new List<StopBar>();
        var turnArrows = new List<LaneArrow>();

        var center = (min + max) / 2;
        float radius = Vector2.Distance(min, max) / 2;
        var prefabs = new HashSet<Sectors.PrefabItem>(ReferenceEqualityComparer.Instance);
        foreach (var lane in map.LanesNear(center.X, center.Y, radius))
        {
            if (!lane.Drivable || !Touches(lane.Min, lane.Max)) continue;
            if (lane.Prefab != null) prefabs.Add(lane.Prefab);
        }

        foreach (var road in map.RoadsNear(center.X, center.Y, radius))
        {
            if (!Touches(road.Min - new Vector2(20), road.Max + new Vector2(20))) continue;
            var ordered = Enumerable.Range(0, road.Slots.Length)
                .Where(i => road.Slots[i].Drivable)
                .OrderBy(i => road.Slots[i].Offset)
                .ToList();
            if (ordered.Count == 0 || Weights(road.Points, road.Heights) is not float[] w) continue;

            AddRoadSurfacePolys(road, ordered, w, curbGlowPolys, curbRimPolys, asphaltPolys, dirtPolys, islandPolys);

            void Line(float startLat, float endLat, bool dashed, bool lowConfidence, bool centerDivider, bool curbSideEdge = false) =>
                marks.Add(new Strip
                {
                    P = road.Offset(startLat, endLat), H = road.Heights, W = w,
                    Dashed = dashed, LowConfidence = lowConfidence,
                    IsCenterDivider = centerDivider, IsMedianEdge = curbSideEdge,
                });
            int first = ordered[0], last = ordered[^1];
            // Match the half-width used by junctions so shoulder lines meet at the port.
            bool split = road.IsHighway && ordered.Count > 1 && !road.IsUnpaved &&
                ordered.All(k => road.Slots[k].WithItem == road.Slots[first].WithItem && road.SlotMarked(k));
            bool insideLeft = road.Slots[first].WithItem != road.Road.LeftHandTraffic;
            float left = road.Slots[first].Width / 2;
            float right = road.Slots[last].Width / 2;
            Line(road.StartOffset(first) - left, road.Slots[first].Offset - left, false, !road.SlotMarked(first), split && insideLeft, !split && !road.IsUnpaved);
            Line(road.StartOffset(last) + right, road.Slots[last].Offset + right, false, !road.SlotMarked(last), split && !insideLeft, !split && !road.IsUnpaved);
            for (int i = 0; i + 1 < ordered.Count; i++)
            {
                int a = ordered[i], b = ordered[i + 1];
                float halfA = road.Slots[a].Width / 2, halfB = road.Slots[b].Width / 2;
                float startA = road.StartOffset(a), startB = road.StartOffset(b);
                float endA = road.Slots[a].Offset, endB = road.Slots[b].Offset;
                float gapEnd = endB - endA - halfA - halfB;
                float gapStart = startB - startA - halfA - halfB;
                if (gapEnd > 0.3f || gapStart > 0.3f)
                {
                    bool divider = road.Slots[a].WithItem != road.Slots[b].WithItem;
                    bool curb = !divider && !road.IsUnpaved && (gapEnd > MaxCompactMedianGap || gapStart > MaxCompactMedianGap || HasCompactMedianIsland(road, a, b));
                    Line(startA + halfA, endA + halfA, false, !road.SlotMarked(a), divider, curb);
                    Line(startB - halfB, endB - halfB, false, !road.SlotMarked(b), divider, curb);
                }
                else
                {
                    bool sameDir = road.Slots[a].WithItem == road.Slots[b].WithItem;
                    Line((startA + startB) / 2, (endA + endB) / 2, sameDir, !road.SlotMarked(a) && !road.SlotMarked(b), !sameDir);
                }
            }
        }

        if (_prefabMarks.Count > 300) _prefabMarks.Clear();
        if (_prefabSurfaces.Count > 300) _prefabSurfaces.Clear();
        if (_lotSurfaces.Count > 1200) _lotSurfaces.Clear();
        foreach (var prefab in prefabs)
        {
            // from all of the junction's paths, not only those near the truck now: the lines are kept for the junction
            var prefabLanes = map.LanesOf(prefab);
            var vis = map.VisualOf(prefab);
            bool prefabLowConf = prefabLanes.Count > 0 && !prefabLanes[0].HasLaneLines;
            bool multiArmJunction = vis != null && !vis.IsHighway && vis.Arms.Length >= 3 && !vis.IsDepotOrYard && !vis.IsMultiLevel;
            bool clearInterior = vis is { HasCompactJunctionPlate: true };

            // A compact intersection has a perimeter built from its road mouths.
            // Offsetting every turn path instead creates forks and false paint.
            if (!clearInterior)
            {
                if (!_prefabMarks.TryGetValue(prefab, out var lines)) _prefabMarks[prefab] = lines = JunctionLines(prefabLanes.Where(l => l.Drivable).ToList(), vis?.IsHighway == true);
                foreach (var line in lines)
                {
                    if (Weights(line.P, line.H) is float[] w)
                    {
                        marks.Add(new Strip
                        {
                            P = line.P, H = line.H, W = w, Dashed = line.Dashed, Taper = line.Taper, LowConfidence = prefabLowConf,
                            IsPrefabOpenEdge = multiArmJunction && line.IsPrefabOpenEdge,
                            IsShortPrefabFragment = multiArmJunction && line.IsShortPrefabFragment,
                        });
                    }
                }
            }

            // In line mode draw the perimeter where surface mode shows raised curbs.
            if (vis != null && vis.PaintedLines.Length > 0)
            {
                foreach (var pl in vis.PaintedLines)
                {
                    bool corner = !pl.IsCenterDivider && !pl.Dashed;
                    if (Weights(pl.Points, pl.Heights) is not float[] w) continue;
                    if (pl.FadeStart || pl.FadeEnd) ApplyEndFade(pl.Points, w, pl.FadeStart, pl.FadeEnd, 3.2f);
                    marks.Add(new Strip
                    {
                        P = pl.Points, H = pl.Heights, W = w,
                        Dashed = pl.Dashed, LowConfidence = prefabLowConf,
                        IsCenterDivider = pl.IsCenterDivider,
                        IsPrefabOpenEdge = corner,
                    });
                }
            }

            if (!_prefabSurfaces.TryGetValue(prefab, out var ps))
                _prefabSurfaces[prefab] = ps = BuildPrefabSurfaceCache(prefabLanes, vis);

            // Only emit prefab surfaces that lie on the corridor's vertical deck & within lateral reach.
            bool PolyInCorridor(SurfacePoly sp)
            {
                if (!Touches(sp.Min, sp.Max)) return false;
                // Check centroid and a few perimeter samples so multi-level decks above/below are dropped cleanly.
                var c = (sp.Min + sp.Max) * 0.5f;
                float ch = sp.H[sp.H.Length / 2];
                if (PointWeight(c, ch) > 0.04f) return true;
                int step = Math.Max(1, sp.P.Length / 6);
                for (int k = 0; k < sp.P.Length; k += step)
                    if (PointWeight(sp.P[k], sp.H[k]) > 0.04f) return true;
                return false;
            }

            bool IslandInCorridor(IslandPoly isl)
            {
                if (!Touches(isl.Min, isl.Max)) return false;
                var c = (isl.Min + isl.Max) * 0.5f;
                float ch = isl.H[isl.H.Length / 2];
                if (PointWeight(c, ch) > 0.04f) return true;
                int step = Math.Max(1, isl.P.Length / 6);
                for (int k = 0; k < isl.P.Length; k += step)
                    if (PointWeight(isl.P[k], isl.H[k]) > 0.04f) return true;
                return false;
            }

            foreach (var sp in ps.CurbGlow) if (PolyInCorridor(sp)) curbGlowPolys.Add(sp);
            foreach (var sp in ps.CurbRim) if (PolyInCorridor(sp)) curbRimPolys.Add(sp);
            foreach (var sp in ps.Asphalt)
            {
                if (!PolyInCorridor(sp)) continue;
                if (sp.IsDirt) dirtPolys.Add(sp); else asphaltPolys.Add(sp);
            }
            if (ps.PlateCurbGlow != null && PolyInCorridor(ps.PlateCurbGlow)) plateCurbGlowPolys.Add(ps.PlateCurbGlow);
            if (ps.PlateCurbRim != null && PolyInCorridor(ps.PlateCurbRim)) plateCurbRimPolys.Add(ps.PlateCurbRim);
            if (ps.PlateAsphalt != null && PolyInCorridor(ps.PlateAsphalt))
            {
                if (ps.PlateAsphalt.IsDirt) dirtPolys.Add(ps.PlateAsphalt); else plateAsphaltPolys.Add(ps.PlateAsphalt);
            }
            foreach (var apron in ps.Aprons)
            {
                var nearMid = (apron.NearLeft + apron.NearRight) * 0.5f;
                if (PointWeight(nearMid, apron.Height) <= 0.04f) continue;
                var farMid = (apron.FarLeft + apron.FarRight) * 0.5f;
                var outVec = farMid - nearMid;
                float len = outVec.Length();
                var outDir = len > 1e-3f ? outVec / len : Vector2.UnitY;
                if (map.IsInsideLot(nearMid + outDir * 1.8f, apron.Height, margin: 1.5f)
                    || map.IsInsideLot(nearMid + outDir * 4.5f, apron.Height, margin: 1.5f))
                {
                    AddDrivewayBridge(apron, outDir, curbGlowPolys, curbRimPolys, asphaltPolys, dirtPolys);
                }
                else
                {
                    aprons.Add(apron);
                }
            }
            foreach (var isl in ps.Islands)
                if (IslandInCorridor(isl)) islandPolys.Add(isl);

            if (vis != null)
            {
                foreach (var bar in vis.StopBars)
                    if (PointWeight((bar.Left + bar.Right) * 0.5f, bar.Height) > 0.08f) stopBars.Add(bar);
                foreach (var arrow in vis.Arrows)
                {
                    if (PointWeight(arrow.Position, arrow.Height) <= 0.08f) continue;
                    var refDir = CorridorDirectionNear(corridor, arrow.Position, _fwd);
                    if (Vector2.Dot(arrow.Direction, refDir) > 0.35f) turnArrows.Add(arrow);
                }
            }
        }
        _marks = marks;
        _curbGlowPolys = curbGlowPolys;
        _curbRimPolys = curbRimPolys;
        _asphaltPolys = asphaltPolys;
        _plateCurbGlowPolys = plateCurbGlowPolys;
        _plateCurbRimPolys = plateCurbRimPolys;
        _plateAsphaltPolys = plateAsphaltPolys;
        _aprons = aprons;
        _dirtPolys = dirtPolys;
        // Paved parking lots, truck dealers, garages, service shops, rest plazas, and building/grass cutouts inside them.
        bool AreaInCorridor(PaveArea area)
        {
            if (!Touches(area.Min, area.Max)) return false;
            float midH = (area.MinHeight + area.MaxHeight) * 0.5f;
            if (_pos.X >= area.Min.X - 25f && _pos.X <= area.Max.X + 25f
                && _pos.Y >= area.Min.Y - 25f && _pos.Y <= area.Max.Y + 25f
                && MathF.Abs(_height - midH) <= 5.5f)
                return true;
            if (PointWeight((area.Min + area.Max) * 0.5f, midH) > 0.04f) return true;
            for (int k = 0; k < area.Points.Length; k++)
                if (PointWeight(area.Points[k], area.Heights[k]) > 0.04f) return true;
            return false;
        }
        _yardPolys.Clear();
        foreach (var area in map.AreasNear(center.X, center.Y, radius))
        {
            if (!AreaInCorridor(area)) continue;
            if (!_lotSurfaces.TryGetValue(area, out var ls)) _lotSurfaces[area] = ls = BuildLotSurfaceCache(area);
            if (ls.Asphalt != null)
            {
                if (ls.Asphalt.IsDirt) dirtPolys.Add(ls.Asphalt);
                else if (area.Prefab != null && map.VisualOf(area.Prefab) == null) _yardPolys.Add(ls.Asphalt);
                else plateAsphaltPolys.Add(ls.Asphalt);
                if (ls.CurbRim != null) plateCurbRimPolys.Add(ls.CurbRim);
                if (ls.CurbGlow != null) plateCurbGlowPolys.Add(ls.CurbGlow);
            }
            if (ls.CutoutIsland != null) islandPolys.Add(ls.CutoutIsland);
        }

        CloseDanglingIslandEnds(islandPolys);
        _islandPolys = islandPolys;
        _stopBars = stopBars;
        _turnArrows = turnArrows;
        Debug = $"corridor {corridor.Length} pts h {corridorHeights.Min():0.0}..{corridorHeights.Max():0.0}, prefabs {prefabs.Count}, asphalt {asphaltPolys.Count}, stops {stopBars.Count}, arrows {turnArrows.Count}, marks {marks.Count}";
    }
    public string Debug = "";

    private static void ApplyEndFade(Vector2[] pts, float[] w, bool fadeStart, bool fadeEnd, float fadeDist)
    {
        if (fadeStart)
        {
            float d = 0f;
            for (int i = 0; i < pts.Length && d < fadeDist; i++)
            {
                if (i > 0) d += Vector2.Distance(pts[i - 1], pts[i]);
                w[i] *= Math.Clamp(d / fadeDist, 0f, 1f);
            }
        }
        if (fadeEnd)
        {
            float d = 0f;
            for (int i = pts.Length - 1; i >= 0 && d < fadeDist; i--)
            {
                if (i + 1 < pts.Length) d += Vector2.Distance(pts[i + 1], pts[i]);
                w[i] *= Math.Clamp(d / fadeDist, 0f, 1f);
            }
        }
    }

    private static Vector2 CorridorDirectionNear(Vector2[] corridor, Vector2 pt, Vector2 fallback)
    {
        if (corridor.Length < 2) return fallback;
        int best = 0;
        float bestD2 = float.MaxValue;
        for (int i = 0; i < corridor.Length; i++)
        {
            float d2 = Vector2.DistanceSquared(corridor[i], pt);
            if (d2 < bestD2) { bestD2 = d2; best = i; }
        }
        int i0 = Math.Max(0, best - 1), i1 = Math.Min(corridor.Length - 1, best + 1);
        var seg = corridor[i1] - corridor[i0];
        return seg.LengthSquared() > 1e-6f ? Vector2.Normalize(seg) : fallback;
    }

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
    internal static List<Strip> JunctionLines(List<Lane> curves, bool highway)
    {
        const float half = LaneLayout.LaneWidth / 2;
        var result = new List<Strip>();
        foreach (var a in curves)
        {
            var (pts, hs) = Resample(a.Points, a.Heights, 2f);
            if (pts.Length < 2) continue;
            for (int side = -1; side <= 1; side += 2)
            {
                var run = new List<Vector2>(); var runH = new List<float>(); int runKind = 0;      // 0 none, 1 solid open edge, 2 dashed same-dir, 3 solid opposite-dir, 4 merge divider
                void Flush()
                {
                    if (run.Count >= 2)
                    {
                        float totalLen = 0;
                        for (int k = 1; k < run.Count; k++) totalLen += Vector2.Distance(run[k - 1], run[k]);
                        result.Add(new Strip
                        {
                            P = run.ToArray(), H = runH.ToArray(), W = [],
                            Dashed = runKind is 2 or 4, Taper = runKind == 4,
                            IsPrefabOpenEdge = runKind == 1,
                            IsShortPrefabFragment = totalLen < 8f,
                        });
                    }
                    run = new List<Vector2>(); runH = new List<float>();
                }
                for (int i = 0; i < pts.Length; i++)
                {
                    var tangent = pts[Math.Min(i + 1, pts.Length - 1)] - pts[Math.Max(0, i - 1)];
                    if (tangent.LengthSquared() < 1e-6f) continue;
                    var dir = Vector2.Normalize(tangent);
                    // judge slightly inside the path's ends, so the paths that continue this one don't count as neighbours
                    var probeBase = i == 0 ? pts[0] + dir * 0.4f : i == pts.Length - 1 ? pts[i] - dir * 0.4f : pts[i];
                    var outward = new Vector2(-dir.Y, dir.X) * side;
                    var edge = pts[i] + outward * half;
                    var q = probeBase + outward * half;
                    bool taper = false;
                    float nearest = float.MaxValue, nearestDot = 0; Lane? nearestLane = null;
                    foreach (var b in curves)
                    {
                        if (ReferenceEquals(a, b)) continue;
                        if (q.X < b.Min.X - 3 || q.X > b.Max.X + 3 || q.Y < b.Min.Y - 3 || q.Y > b.Max.Y + 3) continue;
                        var bp = b.Points;
                        for (int k = 0; k + 1 < bp.Length; k++)
                        {
                            var seg = bp[k + 1] - bp[k];
                            float len2 = seg.LengthSquared();
                            if (len2 < 1e-6f) continue;
                            float t = Vector2.Dot(q - bp[k], seg) / len2;
                            if ((k == 0 && t < 0.001f) || (k == bp.Length - 2 && t > 0.999f)) continue;      // beyond that path's end
                            t = Math.Clamp(t, 0, 1);
                            // Ignore curves on a different vertical deck (multi-level stack interchanges / flyovers).
                            float bh = b.Heights[k] + (b.Heights[k + 1] - b.Heights[k]) * t;
                            if (MathF.Abs(bh - hs[i]) > 3.5f) continue;
                            var delta = bp[k] + seg * t - q;
                            float d = delta.Length();
                            // At a split, two paths can occupy the same lane. Only a
                            // center across this edge can share a painted divider.
                            // On our side keep the outermost edge of the two paths.
                            float lateral = Vector2.Dot(delta, outward);
                            // The auxiliary path converges into the through lane.
                            // Keep the divider on the straight path until the
                            // remaining strip of pavement is too narrow for paint.
                            // Internal segment projections clamp to a vertex. Don't
                            // classify a distant vertex as a lane beside this sample.
                            if (highway && a.Points.Length == 2 && bp.Length > 2 && d <= half + 0.25f &&
                                lateral + half is > 0.55f and < LaneLayout.LaneWidth + 0.20f &&
                                Vector2.Dot(seg, dir) > 0.96f * MathF.Sqrt(len2) &&
                                MathF.Min(MathF.Abs(Vector2.Dot(bp[0] - probeBase, outward)),
                                          MathF.Abs(Vector2.Dot(bp[^1] - probeBase, outward))) < 0.35f)
                            {
                                // The merging path overlaps its own divider by design.
                                // Other paths may still suppress it below.
                                taper = true;
                                continue;
                            }
                            if (highway && lateral < 0)
                            {
                                if (d >= half - 0.01f) continue;
                                d = 0; // inside the neighbouring ribbon
                            }
                            if (d < nearest) { nearest = d; nearestDot = Vector2.Dot(seg / MathF.Sqrt(len2), dir); nearestLane = b; }
                        }
                    }
                    int kind;
                    if (nearest < 2.0f) kind = 0;
                    else if (taper) kind = 4;
                    else if (nearest <= 2.5f)
                    {
                        // Prefer the straight through lane over a curved exit.
                        var other = nearestLane!;
                        bool straight = a.Points.Length == 2, otherStraight = other.Points.Length == 2;
                        bool owns = highway && straight != otherStraight ? straight : a.CurveIndex < other.CurveIndex;
                        kind = MathF.Abs(nearestDot) < 0.7f || !owns ? 0 : nearestDot > 0 ? 2 : 3;
                    }
                    else kind = 1;
                    if (kind != runKind)
                    {
                        if (highway && runKind != 0 && kind != 0)
                        {
                            run.Add(edge);
                            runH.Add(hs[i]);
                        }
                        Flush();
                        runKind = kind;
                    }
                    if (kind != 0) { run.Add(edge); runH.Add(hs[i]); }
                }
                Flush();
            }
        }
        return result;
    }

    // ---- drawing --------------------------------------------------------------------------------------------

    /// <summary>A painted line; dashed lines are 6 m paint, 9 m gap. Faded when low-confidence and disengaged.</summary>
    private void DrawMark(Graphics g, Strip m, bool faded = false)
    {
        float surf = SurfaceStrengthFor();
        float fadeScale = faded ? 0.32f : 1f;
        if (surf > 0.01f)
        {
            // When FSD surfaces are active, replace raw prefab open edges & short scraps with the clean continuous
            // junction lines, and hide redundant inner edge stripes alongside 3D raised concrete median islands.
            if (m.IsPrefabOpenEdge || m.IsShortPrefabFragment || m.IsMedianEdge) fadeScale *= 1f - surf;
        }
        if (fadeScale < 0.03f) return;

        var baseColor = surf > 0.01f ? Mix(Back, Colors.Asphalt, surf) : Back;
        // Divider geometry alone tells us nothing about the paint color.
        var inkColor = surf > 0.01f ? Mix(Line, Colors.SurfaceLine, surf) : Line;
        float widthMeters = m.IsCenterDivider && surf > 0.01f ? 0.16f + 0.02f * surf : 0.16f;

        bool checkFollowed = _followedLeft.Length >= 2 && (_followedLeftGrayScale < 0.99f || _followedRightGrayScale < 0.99f) && StripTouchesFollowed(m);
        float along = 0;
        for (int i = 0; i + 1 < m.P.Length; i++)
        {
            var a = m.P[i]; var b = m.P[i + 1];
            float len = Vector2.Distance(a, b);
            float segFade = checkFollowed ? GrayScaleAt((a + b) * 0.5f) : 1f;
            float weight = (m.W[i] + m.W[i + 1]) / 2 * fadeScale * segFade;
            if (weight > 0.02f && len > 0.001f)
            {
                float ha = m.H[i], hb = m.H[i + 1];
                if (!m.Dashed) Paint(g, a, ha, b, hb, weight, baseColor, inkColor, widthMeters);
                else
                {
                    float t = 0;
                    while (t < len)
                    {
                        float period = m.Taper ? 5f : 15f;
                        float dash = m.Taper ? 2f : 6f;
                        float phase = (along + t) % period;
                        float step = MathF.Max(0.01f, MathF.Min((phase < dash ? dash : period) - phase, len - t));
                        float t1 = MathF.Min(1, (t + step) / len);
                        if (phase < dash) Paint(g, Vector2.Lerp(a, b, t / len), ha + (hb - ha) * t / len, Vector2.Lerp(a, b, t1), ha + (hb - ha) * t1, weight, baseColor, inkColor, widthMeters);
                        t += step;
                    }
                }
            }
            along += len;
        }
    }

    private void Paint(Graphics g, Vector2 a, float ha, Vector2 b, float hb, float weight, Color baseColor, Color inkColor, float widthMeters)
    {
        var ca = ToCamera(ToTruck(a, ha + 0.02f));
        var cb = ToCamera(ToTruck(b, hb + 0.02f));
        float depth = (ca.Z + cb.Z) / 2;
        float strength = weight * Visibility(depth);
        if (MathF.Max(ca.Z, cb.Z) < Near || strength < 0.03f || MathF.Abs(ca.X) > MathF.Max(depth, 0) * 1.6f + 40) return;
        if (!ProjectSegment(ca, cb, out var pa, out var pb)) return;
        if (MathF.Max(pa.X, pb.X) < -5 || MathF.Min(pa.X, pb.X) > 2 * _cx + 5 ||
            MathF.Max(pa.Y, pb.Y) < -5 || MathF.Min(pa.Y, pb.Y) > _screenBottom + 5) return;
        _roadPen.Color = Mix(baseColor, inkColor, strength);
        _roadPen.Width = Math.Clamp(_focal * widthMeters / MathF.Max(depth, Near), 1f, 7f);
        g.DrawLine(_roadPen, pa, pb);
    }

    /// <summary>
    /// The outline on screen of a band lying on the ground along a line of points, <paramref name="halfWidth"/>
    /// to either side of it. Null if nothing of it is in view.
    /// </summary>
    private PointF[]? Ribbon(ReadOnlySpan<Vector2> pts, ReadOnlySpan<float> hs, float halfWidth, float lift)
    {
        if (pts.Length < 2 || hs.Length != pts.Length) return null;
        Span<PointF> edges = pts.Length <= 256 ? stackalloc PointF[pts.Length * 2] : new PointF[pts.Length * 2];
        int count = 0;
        Vector2 lastDir = _fwd;
        for (int i = 0; i < pts.Length; i++)
        {
            var delta = pts[Math.Min(i + 1, pts.Length - 1)] - pts[Math.Max(0, i - 1)];
            if (delta.LengthSquared() < 1e-6f)
            {
                if (i > 0 && (pts[i] - pts[i - 1]).LengthSquared() >= 1e-6f) delta = pts[i] - pts[i - 1];
                else if (i + 1 < pts.Length) continue;
                else delta = lastDir;
            }
            var dir = delta.LengthSquared() >= 1e-6f ? Vector2.Normalize(delta) : lastDir;
            lastDir = dir;
            var n = new Vector2(-dir.Y, dir.X) * halfWidth;
            var l = ToCamera(ToTruck(pts[i] - n, hs[i] + lift));
            var r = ToCamera(ToTruck(pts[i] + n, hs[i] + lift));
            if (!float.IsFinite(l.Z) || !float.IsFinite(r.Z) || l.Z < Near || r.Z < Near) continue;
            if ((l.Z + r.Z) / 2 > Far) break;
            edges[count] = Project(l);
            edges[^(count + 1)] = Project(r);
            count++;
        }
        if (count < 2) return null;
        var outline = new PointF[count * 2];
        edges[..count].CopyTo(outline);
        edges[^count..].CopyTo(outline.AsSpan(count));
        return outline;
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

    /// <summary>
    /// Computes the left and right boundary polylines of the lane Autopilot is currently following so underlying gray
    /// road markings are hidden while the blue lane lines sit on top of them, smoothly revealing as the blue lines
    /// detach and merge into the NoA path planner.
    /// </summary>
    private void PrepareFollowedBoundaries(DriveState s)
    {
        if (!s.Engaged || s.TakeOverNow || s.LanePoints.Length < 2)
        {
            _followedLeft = _followedRight = [];
            _followedLeftGrayScale = _followedRightGrayScale = 1f;
            return;
        }

        float b = Math.Clamp(_pathBlend, 0f, 1f);
        float u = b * b * (3f - 2f * b);
        // Hidden (0) while the two blue lane lines sit on the lane boundaries; smoothly fades back to 1 as they peel inward into NoA.
        float baseGray = Math.Clamp(u * 1.6f, 0f, 1f);
        bool changing = _changeShown > 0.05f && _lastChangeDir != 0;
        int crossedSide = changing ? -_lastChangeDir : 0;
        _followedLeftGrayScale = crossedSide == -1 ? MathF.Min(baseGray, 1f - _changeShown) : baseGray;
        _followedRightGrayScale = crossedSide == 1 ? MathF.Min(baseGray, 1f - _changeShown) : baseGray;

        if (_followedLeftGrayScale >= 0.99f && _followedRightGrayScale >= 0.99f)
        {
            _followedLeft = _followedRight = [];
            return;
        }

        var pts = s.LanePoints;
        float laneHalf = (s.Lane.Lane?.Width ?? LaneLayout.LaneWidth) / 2f;
        var left = new Vector2[pts.Length];
        var right = new Vector2[pts.Length];
        var min = new Vector2(float.MaxValue);
        var max = new Vector2(float.MinValue);
        Vector2 lastDir = _fwd;
        for (int i = 0; i < pts.Length; i++)
        {
            var delta = i + 1 < pts.Length ? pts[i + 1] - pts[i] : pts[i] - pts[i - 1];
            if (delta.LengthSquared() < 1e-6f && i > 0) delta = pts[i] - pts[i - 1];
            var dir = delta.LengthSquared() >= 1e-6f ? Vector2.Normalize(delta) : lastDir;
            lastDir = dir;
            var n = new Vector2(-dir.Y, dir.X) * laneHalf;
            var l = pts[i] - n;
            var r = pts[i] + n;
            left[i] = l;
            right[i] = r;
            min = Vector2.Min(min, Vector2.Min(l, r));
            max = Vector2.Max(max, Vector2.Max(l, r));
        }
        _followedLeft = left;
        _followedRight = right;
        _followedMin = min - new Vector2(1.5f);
        _followedMax = max + new Vector2(1.5f);
    }

    private bool StripTouchesFollowed(Strip m)
    {
        for (int i = 0; i < m.P.Length; i++)
        {
            var p = m.P[i];
            if (p.X >= _followedMin.X && p.X <= _followedMax.X && p.Y >= _followedMin.Y && p.Y <= _followedMax.Y) return true;
        }
        return false;
    }

    private float GrayScaleAt(Vector2 p)
    {
        if (p.X < _followedMin.X || p.X > _followedMax.X || p.Y < _followedMin.Y || p.Y > _followedMax.Y) return 1f;
        const float thresh2 = 0.65f * 0.65f;
        if (_followedLeftGrayScale < 0.99f && NearPolyline(p, _followedLeft, thresh2)) return _followedLeftGrayScale;
        if (_followedRightGrayScale < 0.99f && NearPolyline(p, _followedRight, thresh2)) return _followedRightGrayScale;
        return 1f;
    }

    private static bool NearPolyline(Vector2 p, Vector2[] line, float maxDistSq)
    {
        for (int i = 0; i + 1 < line.Length; i++)
        {
            var ab = line[i + 1] - line[i];
            float len2 = ab.LengthSquared();
            if (len2 < 1e-6f) continue;
            float t = Math.Clamp(Vector2.Dot(p - line[i], ab) / len2, 0f, 1f);
            if (Vector2.DistanceSquared(p, line[i] + ab * t) <= maxDistSq) return true;
        }
        return false;
    }

    /// <summary>
    /// Draws Autopilot's blue guidance with Tesla's merge/split animation:
    /// - Off-highway / normal Autopilot (_pathBlend = 0): two blue lines sitting directly on the left &amp; right
    ///   lane lines being followed.
    /// - Transitioning AP -&gt; NoA (_pathBlend: 0 -&gt; 1): the two blue lines detach (leaving gray lane lines underneath)
    ///   and smoothly glide together into the single centered blue path planner ribbon.
    /// - Transitioning NoA -&gt; AP (_pathBlend: 1 -&gt; 0): the single blue path splits cleanly back into the two lane lines.
    /// - During any lane change: the lane line being crossed is rendered dashed (with clear gaps between dashes).
    /// </summary>
    private void DrawAutopilotGuidance(Graphics g, DriveState s)
    {
        float b = Math.Clamp(_pathBlend, 0f, 1f);
        float u = b * b * (3f - 2f * b); // cubic ease-in-out
        bool changing = _changeShown > 0.05f && _lastChangeDir != 0;
        int crossedSide = changing ? -_lastChangeDir : 0; // -1 = left edge of target lane, +1 = right edge

        // Fully merged NoA path planner (u >= 0.995)
        if (u >= 0.995f)
        {
            if (s.PathPoints.Length > 3 && Ribbon(s.PathPoints.AsSpan(1), s.PathHeights.AsSpan(1), 0.65f, 0.03f) is PointF[] outline)
            {
                if (Ribbon(s.PathPoints.AsSpan(1), s.PathHeights.AsSpan(1), 0.76f, 0.025f) is PointF[] halo)
                    FillFading(g, halo, Blue, 0.20f, 0.42f);
                FillFading(g, outline, Blue, 1f, 0.55f);
            }
            if (changing) DrawCrossedDashedLine(g, s, crossedSide, _changeShown);
            return;
        }

        var lanePts = s.LanePoints;
        var laneHs = s.LaneHeights;
        if (lanePts.Length < 2 || laneHs.Length != lanePts.Length)
        {
            if (s.PathPoints.Length > 3 && Ribbon(s.PathPoints.AsSpan(1), s.PathHeights.AsSpan(1), 0.65f, 0.03f) is PointF[] fallback)
                FillFading(g, fallback, Blue, 1f, 0.55f);
            return;
        }

        int centerIdx = Math.Clamp(s.LaneCenterIndex >= 0 ? s.LaneCenterIndex : 0, 0, lanePts.Length - 1);
        float laneHalf = (s.Lane.Lane?.Width ?? LaneLayout.LaneWidth) / 2f;
        float sep = laneHalf * (1f - u);                              // smoothly glides from ±laneHalf -> 0 (or 0 -> ±laneHalf)
        float coreHalf = 0.105f + (0.65f - 0.105f) * u * u;             // thickens into the 0.65 m path planner as the two lines fuse
        float glowAlpha = 0.18f * (1f - u);
        bool hasPath = s.PathPoints.Length > 3 && s.PathHeights.Length == s.PathPoints.Length;

        // Smoothly pull the rear start of the two lines forward from behind the truck (-15 m) to the truck's nose as u -> 1.
        float startF = (centerIdx + 0.67f) * u;
        int startIdx = Math.Clamp((int)MathF.Floor(startF), 0, Math.Max(0, lanePts.Length - 2));
        float startFrac = startF - startIdx;
        int count = lanePts.Length - startIdx;
        if (count < 2) return;

        var leftPts = new Vector2[count];
        var rightPts = new Vector2[count];
        var baseHs = new float[count];
        Vector2 lastDir = _fwd;

        for (int k = 0; k < count; k++)
        {
            int idx = startIdx + k;
            Vector2 pLane;
            float hLane;
            float distAhead;
            if (k == 0 && startFrac > 0.001f && idx + 1 < lanePts.Length)
            {
                pLane = Vector2.Lerp(lanePts[idx], lanePts[idx + 1], startFrac);
                hLane = laneHs[idx] + (laneHs[idx + 1] - laneHs[idx]) * startFrac;
                distAhead = (idx + startFrac - centerIdx) * 3f;
            }
            else
            {
                pLane = lanePts[idx];
                hLane = laneHs[idx];
                distAhead = (idx - centerIdx) * 3f;
            }

            Vector2 basePt = pLane;
            float baseH = hLane;
            if (hasPath && u > 0.001f)
            {
                float pf = Math.Clamp(distAhead / 2f, 0f, s.PathPoints.Length - 1.001f);
                int pi = (int)pf;
                float frac = pf - pi;
                var pPath = Vector2.Lerp(s.PathPoints[pi], s.PathPoints[pi + 1], frac);
                float hPath = s.PathHeights[pi] + (s.PathHeights[pi + 1] - s.PathHeights[pi]) * frac;
                basePt = Vector2.Lerp(pLane, pPath, u);
                baseH = hLane + (hPath - hLane) * u;
            }

            var delta = lanePts[Math.Min(idx + 1, lanePts.Length - 1)] - lanePts[Math.Max(0, idx - 1)];
            if (delta.LengthSquared() < 1e-6f && idx > 0) delta = lanePts[idx] - lanePts[idx - 1];
            var dir = delta.LengthSquared() >= 1e-6f ? Vector2.Normalize(delta) : lastDir;
            lastDir = dir;
            var n = new Vector2(-dir.Y, dir.X) * sep;
            leftPts[k] = basePt - n;
            rightPts[k] = basePt + n;
            baseHs[k] = baseH;
        }

        // World-anchored start S for dashed crossing lines so dashes stay pinned to the asphalt as the truck moves.
        float startS = s.Lane.S + (startIdx + startFrac - centerIdx) * 3f;

        // Draw left (-1) and right (+1) animating blue lines.
        // If changing lanes while near normal Autopilot (u < 0.35), make the crossed blue lane line itself dashed.
        foreach (int side in (ReadOnlySpan<int>)[-1, 1])
        {
            var edge = side < 0 ? leftPts : rightPts;
            if (changing && side == crossedSide && u < 0.35f)
            {
                DrawDashedRibbon(g, edge, baseHs, startS, coreHalf, glowAlpha, 1f);
            }
            else
            {
                if (glowAlpha > 0.02f && Ribbon(edge, baseHs, 0.24f, 0.025f) is PointF[] glow) FillFading(g, glow, Blue, glowAlpha, 0.55f);
                if (Ribbon(edge, baseHs, coreHalf, 0.030f) is PointF[] core) FillFading(g, core, Blue, 0.96f + 0.04f * u, 0.58f);
            }
        }

        // When mid-to-late in the merge during a lane change, also show the dashed blue crossing line on the crossed boundary.
        if (changing && u >= 0.35f) DrawCrossedDashedLine(g, s, crossedSide, _changeShown * Math.Clamp((u - 0.35f) / 0.25f, 0f, 1f));
    }

    /// <summary>Draws the lane boundary being crossed during a lane change as a glowing dashed blue line (with gaps between).</summary>
    private void DrawCrossedDashedLine(Graphics g, DriveState s, int side, float alpha)
    {
        var pts = s.LanePoints;
        var hs = s.LaneHeights;
        if (alpha < 0.03f || pts.Length < 2 || hs.Length != pts.Length) return;
        float laneHalf = (s.Lane.Lane?.Width ?? LaneLayout.LaneWidth) / 2f;
        var edge = new Vector2[pts.Length];
        Vector2 lastDir = _fwd;
        for (int i = 0; i < pts.Length; i++)
        {
            var delta = pts[Math.Min(i + 1, pts.Length - 1)] - pts[Math.Max(0, i - 1)];
            if (delta.LengthSquared() < 1e-6f && i > 0) delta = pts[i] - pts[i - 1];
            var dir = delta.LengthSquared() >= 1e-6f ? Vector2.Normalize(delta) : lastDir;
            lastDir = dir;
            edge[i] = pts[i] + new Vector2(-dir.Y, dir.X) * (side * laneHalf);
        }
        int centerIdx = Math.Clamp(s.LaneCenterIndex >= 0 ? s.LaneCenterIndex : 0, 0, pts.Length - 1);
        float startS = s.Lane.S - centerIdx * 3f;
        DrawDashedRibbon(g, edge, hs, startS, 0.12f, 0.28f * alpha, alpha);
    }

    /// <summary>Draws a perspective-correct dashed blue ribbon (5.0 m paint, 5.5 m gap) anchored to world distance.</summary>
    private void DrawDashedRibbon(Graphics g, Vector2[] pts, float[] hs, float startS, float coreHalf, float glowAlpha, float alpha)
    {
        const float dashLen = 5.0f, period = 10.5f;
        var runP = new List<Vector2>(8);
        var runH = new List<float>(8);

        void Flush()
        {
            if (runP.Count >= 2)
            {
                var pArr = runP.ToArray();
                var hArr = runH.ToArray();
                var midCam = ToCamera(ToTruck(pArr[pArr.Length / 2], hArr[hArr.Length / 2]));
                float vis = midCam.Z >= Near ? Visibility(midCam.Z) : 0f;
                if (vis > 0.03f)
                {
                    if (glowAlpha > 0.02f && Ribbon(pArr, hArr, coreHalf + 0.12f, 0.025f) is PointF[] glow)
                    {
                        using var gb = new SolidBrush(Color.FromArgb((int)Math.Clamp(glowAlpha * vis * 255, 0, 255), Blue));
                        g.FillPolygon(gb, glow);
                    }
                    if (Ribbon(pArr, hArr, coreHalf, 0.030f) is PointF[] core)
                    {
                        using var cb = new SolidBrush(Color.FromArgb((int)Math.Clamp(0.95f * alpha * vis * 255, 0, 255), Blue));
                        g.FillPolygon(cb, core);
                    }
                }
            }
            runP.Clear();
            runH.Clear();
        }

        // Reduce the route distance once. Adding tiny steps to a large float S
        // can round back onto the same dash boundary and drop a whole segment.
        double along = startS % period;
        for (int i = 0; i + 1 < pts.Length; i++)
        {
            var a = pts[i]; var b = pts[i + 1];
            float ha = hs[i], hb = hs[i + 1];
            float len = Vector2.Distance(a, b);
            if (len < 0.001f) continue;
            float t = 0f;
            while (t < len - 0.001f)
            {
                double phase = ((along + t) % period + period) % period;
                bool painted = phase < dashLen;
                float step = MathF.Min(len - t, MathF.Max(0.001f, (float)((painted ? dashLen : period) - phase)));
                if (painted)
                {
                    float u0 = t / len, u1 = MathF.Min(1f, (t + step) / len);
                    var p0 = Vector2.Lerp(a, b, u0);
                    float h0 = ha + (hb - ha) * u0;
                    if (runP.Count == 0) { runP.Add(p0); runH.Add(h0); }
                    runP.Add(Vector2.Lerp(a, b, u1));
                    runH.Add(ha + (hb - ha) * u1);
                    if (phase + step >= dashLen - 0.002f) Flush();
                }
                else Flush();
                t += step;
            }
            along += len;
        }
        Flush();
    }

    /// <summary>During a lane change: the lane the truck is moving into, tinted blue over its whole width.</summary>
    private void DrawLaneBand(Graphics g, DriveState s)
    {
        float halfWidth = (s.Lane.Lane?.Width ?? LaneLayout.LaneWidth) / 2f;
        if (Ribbon(s.LanePoints, s.LaneHeights, halfWidth - 0.14f, 0.01f) is PointF[] outline) FillFading(g, outline, Colors.LaneBand, 0.85f * _changeShown, 0.6f);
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
        if (s.LanePoints.Length < 2) return;
        int at = Math.Clamp(s.LaneCenterIndex >= 0 ? s.LaneCenterIndex : 5, 0, s.LanePoints.Length - 1);
        float strength = _changeShown * Math.Clamp((MathF.Abs(s.Lane.Offset) - 0.4f) / 1.2f, 0, 1);    // gone once the truck has arrived
        if (strength < 0.03f) return;
        var center = s.LanePoints[at];
        int i0 = Math.Max(0, at - 1), i1 = Math.Min(s.LanePoints.Length - 1, at + 1);
        var delta = s.LanePoints[i1] - s.LanePoints[i0];
        var dir = delta.LengthSquared() >= 1e-6f ? Vector2.Normalize(delta) : s.Forward;
        var side = new Vector2(-dir.Y, dir.X);
        var shape = _ghostFootprint ??= Footprint(0.05f);
        var screen = new PointF[shape.Length];
        for (int i = 0; i < shape.Length; i++)
        {
            var c = ToCamera(ToTruck(center + side * shape[i].X + dir * shape[i].Y, s.LaneHeights[at] + 0.03f));
            if (!float.IsFinite(c.Z) || c.Z < Near) return;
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
        float W = s.Lane.Lane?.Width ?? LaneLayout.LaneWidth;
        int side = s.Signal;
        Vector3 ground;
        if (s.LanePoints.Length >= 2)
        {
            // just outside the lane the truck is moving into, level with the truck's tail
            int at = Math.Clamp((s.LaneCenterIndex >= 0 ? s.LaneCenterIndex : 5) - 1, 0, s.LanePoints.Length - 1);
            var p = s.LanePoints[at];
            int i0 = Math.Max(0, at - 1), i1 = Math.Min(s.LanePoints.Length - 1, at + 1);
            var delta = s.LanePoints[i1] - s.LanePoints[i0];
            var dir = delta.LengthSquared() >= 1e-6f ? Vector2.Normalize(delta) : s.Forward;
            float outward = s.Lane.LaneChange != 0 ? W / 2 + 1.5f : W * 1.5f + 1.5f;
            ground = ToTruck(p + new Vector2(-dir.Y, dir.X) * (side * outward), s.LaneHeights[at]);
        }
        else ground = new Vector3(side * 9f, -3f, 0);
        var c = ToCamera(ground);
        if (!float.IsFinite(c.Z) || c.Z < Near) return;
        var atPt = Project(c);
        float r = Math.Clamp(_focal * 0.85f / c.Z, 12f, 34f);
        using var disc = new SolidBrush(Green);
        g.FillEllipse(disc, atPt.X - r, atPt.Y - r, 2 * r, 2 * r);
        using var pen = new Pen(Color.White, r * 0.2f) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };
        float tip = atPt.X + side * r * 0.5f, tail = atPt.X - side * r * 0.5f, head = r * 0.36f;
        g.DrawLine(pen, tail, atPt.Y, tip, atPt.Y);
        g.DrawLines(pen, [new PointF(tip - side * head, atPt.Y - head), new PointF(tip, atPt.Y), new PointF(tip - side * head, atPt.Y + head)]);
    }

    private static int RouteIndexFor(DriveState s)
    {
        if (s.RouteIndex >= 0 && s.RouteIndex < s.RoutePoints.Length) return s.RouteIndex;
        return NearestRouteIndex(s);
    }

    private static int NearestRouteIndex(DriveState s)
    {
        int nearest = 0; float best = float.MaxValue;
        bool hasHeights = s.RouteHeights.Length == s.RoutePoints.Length;
        for (int i = 0; i < s.RoutePoints.Length; i++)
        {
            float d = Vector2.DistanceSquared(s.RoutePoints[i], s.Position);
            if (hasHeights) { float dh = s.RouteHeights[i] - s.Height; d += dh * dh * 25f; } // prefer same vertical deck on cloverleafs
            if (d < best) { best = d; nearest = i; }
        }
        return nearest;
    }

    /// <summary>
    /// Computes smooth, zero-lag world poses for AI traffic vehicles by compensating for telemetry/traffic frame skew,
    /// advancing each vehicle along its velocity by exact game simulation time, and filtering residual position,
    /// heading, and height jitter.
    /// </summary>
    private void UpdateVehiclePoses(DriveState s, float wallDt)
    {
        _drawTick++;
        _drawnVehicles.Clear();
        if (s.Vehicles.Length == 0) { _vehiclePoses.Clear(); return; }

        float simDt = 0f;
        if (!s.Paused && _lastDrawSim > 0 && s.SimTime > _lastDrawSim && s.SimTime - _lastDrawSim < 0.25)
            simDt = (float)(s.SimTime - _lastDrawSim);
        _lastDrawSim = s.SimTime;

        float trafficAge = !s.Paused && s.SimTime > 0 && s.TrafficSimTime > 0 && Math.Abs(s.SimTime - s.TrafficSimTime) < 0.25
            ? Math.Clamp((float)(s.SimTime - s.TrafficSimTime), -0.04f, 0.08f)
            : 0f;

        float alphaPos = Instant ? 1f : 1f - MathF.Exp(-wallDt / 0.09f);
        float alphaFwd = Instant ? 1f : 1f - MathF.Exp(-wallDt / 0.10f);
        float alphaH = Instant ? 1f : 1f - MathF.Exp(-wallDt / 0.12f);
        float alphaVel = Instant ? 1f : 1f - MathF.Exp(-wallDt / 0.05f);

        for (int i = 0; i < s.Vehicles.Length; i++)
        {
            var v = s.Vehicles[i];
            var rawFwd = v.Forward.LengthSquared() >= 0.25f ? Vector2.Normalize(v.Forward) : new Vector2(0f, -1f);
            bool speedKnown = float.IsFinite(v.Speed) && MathF.Abs(v.Speed) < 100f;
            var measVel = speedKnown ? rawFwd * v.Speed : Vector2.Zero;

            var initTarget = v.Position + measVel * trafficAge;
            if (Instant || v.Id == 0)
            {
                _drawnVehicles.Add((initTarget, rawFwd, v.Height));
                continue;
            }

            if (!_vehiclePoses.TryGetValue(v.Id, out var pose) || Vector2.DistanceSquared(pose.Pos, initTarget) > 36f)
            {
                pose = new VehiclePose
                {
                    Pos = initTarget,
                    Fwd = rawFwd,
                    Vel = measVel,
                    Height = v.Height,
                    LastRawPos = v.Position,
                    LastRawSimTime = s.TrafficSimTime,
                    LastTrafficSeq = s.TrafficSeq,
                    LastSeenDraw = _drawTick,
                };
                _vehiclePoses[v.Id] = pose;
                _drawnVehicles.Add((pose.Pos, pose.Fwd, pose.Height));
                continue;
            }

            bool newTraffic = s.TrafficSeq != pose.LastTrafficSeq;
            if (newTraffic)
            {
                if (!speedKnown)
                {
                    double sampleDt = s.TrafficSimTime - pose.LastRawSimTime;
                    if (sampleDt > 0.005 && sampleDt < 0.25)
                    {
                        var est = (v.Position - pose.LastRawPos) / (float)sampleDt;
                        if (est.LengthSquared() < 3600f) measVel = est;
                        else measVel = pose.Vel;
                    }
                    else measVel = pose.Vel;
                }
                pose.LastRawPos = v.Position;
                pose.LastRawSimTime = s.TrafficSimTime;
                pose.LastTrafficSeq = s.TrafficSeq;
            }
            else if (!speedKnown)
            {
                measVel = pose.Vel;
            }

            pose.Vel = Vector2.Lerp(pose.Vel, measVel, alphaVel);

            // Advance by exact game simulation delta so vehicles stay phase-locked to the truck's frame with zero lag.
            if (simDt > 0f) pose.Pos += pose.Vel * simDt;

            var targetPos = v.Position + pose.Vel * trafficAge;
            pose.Pos = Vector2.Lerp(pose.Pos, targetPos, alphaPos);
            pose.Height += (v.Height - pose.Height) * alphaH;
            if (Vector2.Dot(pose.Fwd, rawFwd) < -0.5f) pose.Fwd = rawFwd;
            else
            {
                var f = Vector2.Lerp(pose.Fwd, rawFwd, alphaFwd);
                pose.Fwd = f.LengthSquared() > 1e-4f ? Vector2.Normalize(f) : rawFwd;
            }
            pose.LastSeenDraw = _drawTick;
            _drawnVehicles.Add((pose.Pos, pose.Fwd, pose.Height));
        }

        // Prune vehicles that have been gone for ~0.25 s (keeps filter state intact across a 1-frame read skip).
        if ((_drawTick & 7) == 0 && _vehiclePoses.Count > s.Vehicles.Length)
        {
            _staleVehicleIds.Clear();
            foreach (var kv in _vehiclePoses)
                if (_drawTick - kv.Value.LastSeenDraw > 15) _staleVehicleIds.Add(kv.Key);
            foreach (var id in _staleVehicleIds) _vehiclePoses.Remove(id);
        }
    }

    /// <summary>Another vehicle: a plain grey model of its type (red when it is in the way), fading out with distance.</summary>
    private void DrawVehicle(Graphics g, in ShownVehicle v, in (Vector2 Pos, Vector2 Fwd, float Height) pose, Vector3 camera)
    {
        var origin = ToTruck(pose.Pos, pose.Height);
        var c = ToCamera(origin);
        if (c.Z < Near + 8f || c.Z > Far || MathF.Abs(c.X) > c.Z * 1.3f + 12f) return;
        // Reject entire vehicles before sorting their faces. Include the roof,
        // trailer overhang and shadow so nearby vehicles enter the view smoothly.
        var model = VehicleModel.Get(v.Kind);
        var scale = model.ScaleFor(v.Length, v.Width, v.Tall);
        float radius = (model.Length * scale.Y + model.Width * scale.X) * 0.5f + 1;
        float farDepth = c.Z + radius * _cos;
        if ((MathF.Abs(c.X) - radius) * _focal > _cx * farDepth ||
            -(c.Y + radius * _sin + model.Tall * scale.Z * _cos) * _focal > (_screenBottom - _cy) * farDepth ||
            (c.Y - radius * _sin) * _focal > _cy * farDepth) return;
        float strength = Visibility(c.Z) * RoadLevel(pose.Pos, pose.Height, out _);
        if (strength < 0.04f) return;
        var forward = new Vector2(Vector2.Dot(pose.Fwd, _right), Vector2.Dot(pose.Fwd, _fwd));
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
            p => { var q = ToCamera(p); return q.Z < Near ? null : Project(q); }, v.Blocking, strength, Back, v.Blocking || _focal / c.Z > 17f);
    }

    /// <summary>
    /// Computes jitter-free truck-local poses for the truck's own trailers: pins the first trailer's kingpin
    /// directly to the truck's fifth wheel when coupled (eliminating longitudinal speed-frame jitter) and
    /// smoothly filters articulation angle and suspension height bounce.
    /// </summary>
    private void UpdateTrailerPoses(DriveState s, float wallDt)
    {
        if (s.Trailers.Length == 0) { _trailerPoses.Clear(); return; }
        if (_trailerPoses.Count != s.Trailers.Length) _trailerPoses.Clear();
        // Truck's fifth-wheel hook in truck-local (x right, y ahead) coordinates.
        var hook = MathF.Abs(s.TruckHook.Z) > 0.1f ? new Vector2(s.TruckHook.X, -s.TruckHook.Z) : new Vector2(0f, -1.56f);
        float alphaFwd = Instant ? 1f : 1f - MathF.Pow(1f - 0.25f, wallDt * 60f);
        float alphaPos = Instant ? 1f : 1f - MathF.Pow(1f - 0.22f, wallDt * 60f);
        float alphaH = Instant ? 1f : 1f - MathF.Pow(1f - 0.14f, wallDt * 60f);

        for (int i = 0; i < s.Trailers.Length; i++)
        {
            var t = s.Trailers[i];
            var shape = t.Shape;
            var raw3 = ToTruck(t.Position, _height + t.Height - s.Height);
            var rawPos = new Vector2(raw3.X, raw3.Y);
            var rawFwd = new Vector2(Vector2.Dot(t.Forward, _right), Vector2.Dot(t.Forward, _fwd));
            rawFwd = rawFwd.LengthSquared() >= 0.25f ? Vector2.Normalize(rawFwd) : new Vector2(0f, 1f);
            float rawH = Math.Clamp(raw3.Z, -1.5f, 1.5f);

            bool havePrev = i < _trailerPoses.Count && _trailerPoses[i].Key == shape.Key
                         && Vector2.DistanceSquared(_trailerPoses[i].Pos, rawPos) < 9f;
            var smoothFwd = havePrev ? Vector2.Lerp(_trailerPoses[i].Fwd, rawFwd, alphaFwd) : rawFwd;
            smoothFwd = smoothFwd.LengthSquared() > 1e-4f ? Vector2.Normalize(smoothFwd) : rawFwd;
            float smoothH = havePrev ? _trailerPoses[i].RelHeight + (rawH - _trailerPoses[i].RelHeight) * alphaH : rawH;

            Vector2 smoothPos;
            if (i == 0 && Vector2.Distance(rawPos + rawFwd * shape.Hook, hook) < 2.2f)
            {
                // Pin kingpin to the truck's fifth wheel: zero longitudinal/lateral jitter at any speed.
                smoothPos = hook - smoothFwd * shape.Hook;
            }
            else
            {
                smoothPos = havePrev ? Vector2.Lerp(_trailerPoses[i].Pos, rawPos, alphaPos) : rawPos;
            }

            var pose = (smoothPos, smoothFwd, smoothH, shape.Key);
            if (i < _trailerPoses.Count) _trailerPoses[i] = pose;
            else _trailerPoses.Add(pose);
        }
    }

    /// <summary>
    /// One of the truck's own trailers, in a lighter paint than traffic: its shadow, its model at its real size, and on
    /// the last one of the chain the blinkers (the truck's own rear lamps are hidden behind it).
    /// </summary>
    private void DrawTrailer(Graphics g, DriveState s, int index, Vector3 camera)
    {
        if (index < 0 || index >= _trailerPoses.Count) return;
        var t = s.Trailers[index];
        var shape = t.Shape;
        var tp = _trailerPoses[index];
        var origin = new Vector3(tp.Pos.X, tp.Pos.Y, tp.RelHeight);
        var forward = tp.Fwd;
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
        bool lightMode = Colors.Back.GetBrightness() >= 0.5f;
        bool wantDiff = _sprite == null || !ReferenceEquals(_spriteMesh, _mesh)
            || MathF.Abs(_spriteFocal - _focal) > 0.5f || _spriteCamera != _camera || _spriteLight != lightMode;
        if (wantDiff)
        {
            double now = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
            bool targetMoved = MathF.Abs(_lastWantFocal - _focal) > 0.5f || _lastWantCamera != _camera || _lastWantLight != lightMode;
            if (targetMoved) { _lastWantFocal = _focal; _lastWantCamera = _camera; _lastWantLight = lightMode; _spriteDirtyAt = now; }
            bool shouldRenderNow = Instant || _sprite == null || !ReferenceEquals(_spriteMesh, _mesh)
                || _spriteLight != lightMode || (now - _spriteDirtyAt >= 0.12);
            if (shouldRenderNow)
            {
                _sprite?.Dispose();
                (_sprite, _spriteOffset) = TruckSprite.Render(_mesh, ToCamera, _focal, new Vector3(0, -_camera.Back, _camera.Up), lightMode);
                _spriteFocal = _focal; _spriteMesh = _mesh; _spriteCamera = _camera; _spriteLight = lightMode;
            }
        }

        var shape = _shadowFootprint ??= Footprint(0.5f);
        var shadow = new PointF[shape.Length];
        for (int i = 0; i < shape.Length; i++) shadow[i] = Project(ToCamera(new Vector3(shape[i].X, shape[i].Y, 0.01f)));
        using (var path = new GraphicsPath())
        {
            path.AddPolygon(shadow);
            using var brush = new PathGradientBrush(path) { CenterColor = Color.FromArgb((int)(130 * Colors.Shadow), 0, 0, 0), SurroundColors = [Color.FromArgb(0, 0, 0, 0)], FocusScales = new PointF(0.62f, 0.72f) };
            g.FillPath(brush, path);
        }

        if (_sprite != null)
        {
            if (MathF.Abs(_spriteFocal - _focal) > 0.5f && _spriteFocal > 1f)
            {
                float ratio = _focal / _spriteFocal;
                var prevInterp = g.InterpolationMode;
                g.InterpolationMode = InterpolationMode.HighQualityBicubic;
                g.DrawImage(_sprite, _cx + _spriteOffset.X * ratio, _cy + _spriteOffset.Y * ratio, _sprite.Width * ratio, _sprite.Height * ratio);
                g.InterpolationMode = prevInterp;
            }
            else
            {
                g.DrawImageUnscaled(_sprite, (int)MathF.Round(_cx) + _spriteOffset.X, (int)MathF.Round(_cy) + _spriteOffset.Y);
            }
        }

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

    private float HudScale(Graphics g, int width, int height)
    {
        float dpiScale = Math.Clamp(g.DpiY / 96f, 0.9f, 2.0f);
        float fitScale = Math.Clamp(MathF.Min(width / 760f, height / 520f), 0.75f, 1.35f);
        return MathF.Min(dpiScale, fitScale * 1.15f);
    }

    private void DrawHud(Graphics g, int width, int height, DriveState s)
    {
        float sc = HudScale(g, width, height);
        EnsureHudFonts(sc);
        var huge = _fHuge!; var mid = _fMid!; var small = _fSmall!;
        using var white = new SolidBrush(Colors.Text);
        using var dim = new SolidBrush(Mix(Colors.Dim, Colors.Text, 0.24f));

        if (!s.Connected)
        {
            g.DrawString("Waiting for Euro Truck Simulator 2", mid, white, width / 2f, height * 0.18f, _centerFmt);
            g.DrawString("Start the game with the TruckPilot plugin and load into the truck.", small, dim, width / 2f, height * 0.18f + 30f * sc, _centerFmt);
            return;
        }

        // Fade the moving scene behind the instruments, including traffic and markings.
        if (_fadeColor != Back)
        {
            _topFade?.Dispose(); _bottomFade?.Dispose();
            _topFade = _bottomFade = null;
            _fadeColor = Back;
        }
        void FadeEdge(ref Bitmap? strip, int extent, bool top)
        {
            if (strip == null || strip.Width != width || strip.Height != extent)
            {
                strip?.Dispose();
                strip = new Bitmap(width, extent, System.Drawing.Imaging.PixelFormat.Format32bppPArgb);
                using var buffer = Graphics.FromImage(strip);
                using var fade = new LinearGradientBrush(new PointF(0, top ? 0 : extent), new PointF(0, top ? extent : 0),
                    Color.FromArgb(244, Back), Color.FromArgb(0, Back))
                {
                    Blend = new Blend { Positions = [0f, 0.5f, 1f], Factors = [0f, 0.11f, 1f] },
                    WrapMode = WrapMode.TileFlipXY
                };
                buffer.FillRectangle(fade, 0, 0, width, extent);
            }
            g.DrawImageUnscaled(strip, 0, top ? 0 : height - extent);
        }
        bool showHints = ShowKeyHint && !s.Engaged && !s.TakeOverNow;
        bool showTrafficWarn = !s.Paused && !s.TrafficOk && s.TrafficStatus.Length > 0 && !s.TrafficStatus.Equals("starting", StringComparison.OrdinalIgnoreCase);
        if (s.NagStage < 2)
        {
            FadeEdge(ref _topFade, (int)(184 * sc), true);
            if (showHints || showTrafficWarn) FadeEdge(ref _bottomFade, (int)((showHints && showTrafficWarn ? 84 : 52) * sc), false);
        }

        // Speed, top center; under it what is holding the speed down, if anything
        g.DrawString($"{MathF.Abs(s.Speed) * 3.6f:0}", huge, white, width / 2f, 14f * sc, _centerFmt);
        string unit = !s.Engaged ? "km/h" : s.ThrottleOverride ? "km/h  ·  accelerator" : s.Limiter == TruckPilot.Core.SpeedLimiter.Stop ? "km/h  ·  slowing for intersection"
            : s.Limiter == TruckPilot.Core.SpeedLimiter.Curve ? "km/h  ·  slowing for a curve"
            : s.Limiter == TruckPilot.Core.SpeedLimiter.Vehicle ? "km/h  ·  following" : "km/h";
        g.DrawString(unit, small, dim, width / 2f, 84f * sc, _centerFmt);

        // Turn signal arrows flanking the speed readout for instant peripheral feedback
        bool blinkPhase = Instant || Environment.TickCount64 / 400 % 2 == 0;
        if (blinkPhase && (s.LeftBlinker || s.RightBlinker))
        {
            using var blinkBrush = new SolidBrush(Green);
            float ay = 55f * sc, aw = 14f * sc, ah = 10f * sc;
            if (s.LeftBlinker)
            {
                float ax = width / 2f - 78f * sc;
                g.FillPolygon(blinkBrush, [new PointF(ax - aw, ay), new PointF(ax, ay - ah), new PointF(ax, ay - ah * 0.42f), new PointF(ax + aw * 0.65f, ay - ah * 0.42f), new PointF(ax + aw * 0.65f, ay + ah * 0.42f), new PointF(ax, ay + ah * 0.42f), new PointF(ax, ay + ah)]);
            }
            if (s.RightBlinker)
            {
                float ax = width / 2f + 78f * sc;
                g.FillPolygon(blinkBrush, [new PointF(ax + aw, ay), new PointF(ax, ay - ah), new PointF(ax, ay - ah * 0.42f), new PointF(ax - aw * 0.65f, ay - ah * 0.42f), new PointF(ax - aw * 0.65f, ay + ah * 0.42f), new PointF(ax, ay + ah * 0.42f), new PointF(ax, ay + ah)]);
            }
        }

        // Set speed, right of the speed limit: grey while off, blue while it is being held
        if (s.Engaged || s.SetSpeed > 0)
        {
            var box = new RectangleF(width / 2f + 162f * sc, 28f * sc, 64f * sc, 54f * sc);
            float arc = 16f * sc;
            using var frame = new Pen(s.Engaged ? Blue : Colors.Inactive, 2.5f * sc);
            using var boxPath = new GraphicsPath();
            boxPath.AddArc(box.X, box.Y, arc, arc, 180, 90); boxPath.AddArc(box.Right - arc, box.Y, arc, arc, 270, 90);
            boxPath.AddArc(box.Right - arc, box.Bottom - arc, arc, arc, 0, 90); boxPath.AddArc(box.X, box.Bottom - arc, arc, arc, 90, 90);
            boxPath.CloseFigure();
            g.DrawPath(frame, boxPath);
            using var ink = new SolidBrush(s.Engaged ? Blue : Colors.Dim);
            g.DrawString("SET", _fTiny!, dim, box.X + box.Width / 2, box.Y + 5f * sc, _centerFmt);
            g.DrawString($"{s.SetSpeed * 3.6f:0}", _fSet!, ink, box.X + box.Width / 2, box.Y + 19f * sc, _centerFmt);
        }

        // Speed limit sign, right of the speed
        if (s.SpeedLimit > 0)
        {
            var sign = new RectangleF(width / 2f + 96f * sc, 28f * sc, 54f * sc, 54f * sc);
            using var red = new Pen(Color.FromArgb(226, 52, 52), 5f * sc);
            using var face = new SolidBrush(Color.White);
            using var ink = new SolidBrush(Color.FromArgb(24, 26, 30));
            g.FillEllipse(face, sign);
            g.DrawEllipse(red, sign);
            g.DrawString($"{s.SpeedLimit * 3.6f:0}", _fSign!, ink, sign.X + sign.Width / 2, sign.Y + 14f * sc, _centerFmt);
        }

        // Steering wheel, left of the speed: white on a blue disc = steering, grey = available, dark = not available
        {
            var icon = new RectangleF(width / 2f - 150f * sc, 28f * sc, 54f * sc, 54f * sc);
            float mx = icon.X + icon.Width / 2, my = icon.Y + icon.Height / 2;
            if (s.Engaged) { using var disc = new SolidBrush(Blue); g.FillEllipse(disc, icon); }
            var c = s.Engaged ? Color.White : s.CanEngage ? Colors.Dim : Colors.Inactive;
            float r = (s.Engaged ? 15.5f : 22f) * sc;
            using var pen = new Pen(c, (s.Engaged ? 4f : 4.5f) * sc) { StartCap = LineCap.Round, EndCap = LineCap.Round };
            g.DrawEllipse(pen, mx - r, my - r, 2 * r, 2 * r);
            g.DrawLine(pen, mx - r + 2f * sc, my + 1f * sc, mx + r - 2f * sc, my + 1f * sc);
            g.DrawLine(pen, mx, my + 1f * sc, mx, my + r - 2f * sc);
            using var hub = new SolidBrush(c);
            g.FillEllipse(hub, mx - r * 0.3f, my - r * 0.3f + 1f * sc, r * 0.6f, r * 0.6f);
        }

        // Message line, below the speed (suppressed while Take Over or Hands-On-Wheel nag prompt is active; fades smoothly in/out)
        bool nagActive = s.Engaged && s.NagStage > 0;
        bool timedMsg = !s.TakeOverNow && !nagActive && s.MessageAgeSeconds < 6 && s.Message.Length > 0;
        string message = s.TakeOverNow || nagActive ? "" : timedMsg ? s.Message
            : s.Paused ? "Game paused" : !s.Engaged && s.CanEngage ? $"Press {KeyNames.Describe(Settings.Current.KeyFor(BindAction.Engage))} to engage" : "";
        if (message.Length > 0)
        {
            float alpha = 1f;
            if (timedMsg && !Instant)
            {
                if (s.MessageAgeSeconds < 0.2) alpha = Math.Clamp((float)(s.MessageAgeSeconds / 0.2), 0f, 1f);
                else if (s.MessageAgeSeconds > 5.4) alpha = Math.Clamp((float)((6.0 - s.MessageAgeSeconds) / 0.6), 0f, 1f);
            }
            bool warn = s.MessageIsWarning && timedMsg;
            float padX = 18f * sc, arc = 20f * sc;
            int maxText = Math.Max(1, width - (int)(4 * padX));
            var size = g.MeasureString(message, mid, maxText, _centerFmt);
            float pillH = MathF.Max(40f * sc, size.Height + 12f * sc);
            var box = new RectangleF(width / 2f - size.Width / 2 - padX, 116f * sc, size.Width + 2 * padX, pillH);
            var baseBack = warn ? Color.FromArgb(235, 196, 40, 40) : Colors.MessageBack;
            using var back = new SolidBrush(Color.FromArgb((int)(baseBack.A * alpha), baseBack));
            using var path = new GraphicsPath();
            path.AddArc(box.X, box.Y, arc, arc, 180, 90); path.AddArc(box.Right - arc, box.Y, arc, arc, 270, 90);
            path.AddArc(box.Right - arc, box.Bottom - arc, arc, arc, 0, 90); path.AddArc(box.X, box.Bottom - arc, arc, arc, 90, 90);
            path.CloseFigure();
            g.FillPath(back, path);
            var baseInk = warn ? Color.White : Colors.MessageText;
            using var messageInk = new SolidBrush(Color.FromArgb((int)(baseInk.A * alpha), baseInk));
            g.DrawString(message, mid, messageInk, new RectangleF((width - maxText) / 2f,
                box.Y + (pillH - size.Height) / 2f, maxText, pillH), _centerFmt);
        }

        // Navigation, top left: the next thing the route does, and the route itself
        {
            float navWidth = MathF.Max(140f * sc, width / 2f - 178f * sc), y = 16f * sc;
            if (s.Maneuver.Length > 0)
            {
                using var navInk = new SolidBrush(s.NoaOn ? Blue : white.Color);
                var box = new RectangleF(16f * sc, y, navWidth, 64f * sc);
                g.DrawString(s.Maneuver, _fNav!, navInk, box);
                y += g.MeasureString(s.Maneuver, _fNav!, (int)navWidth).Height + 2f * sc;
            }
            if (s.NavStatus.Length > 0) g.DrawString((s.NoaOn ? "Navigate on Autopilot  ·  " : "") + s.NavStatus, small, dim, new RectangleF(18f * sc, y, navWidth, 64f * sc));
        }

        // Only surface traffic problems (e.g. unsupported game version), never normal vehicle counts.
        float bottomY = height - 26f * sc;
        if (showHints)
        {
            var keys = Settings.Current;
            string K(BindAction a) => KeyNames.Describe(keys.KeyFor(a));
            string hint = width < 860 * sc
                ? $"{K(BindAction.Engage)} on/off  ·  {K(BindAction.SpeedDown)}/{K(BindAction.SpeedUp)} speed  ·  Signal to change lanes"
                : $"{K(BindAction.Engage)} on/off   ·   {K(BindAction.SpeedDown)} / {K(BindAction.SpeedUp)} set speed   ·   Signal to change lanes   ·   Brake or steer to take over";
            float margin = 64f * sc;
            g.DrawString(hint, small, dim, new RectangleF(margin, bottomY, MathF.Max(100f, width - 2 * margin), 22f * sc), _hintFmt);
        }
        if (showTrafficWarn)
        {
            float warnY = showHints ? bottomY - 22f * sc : bottomY;
            g.DrawString($"Traffic offline: {s.TrafficStatus}", small, dim, 14f * sc, warnY);
        }
    }

    /// <summary>
    /// Tesla-style pulsing blue (escalating to red) top-edge glow during Stages 2 & 3 of the hands-on-wheel reminder.
    /// Drawn behind the HUD speed & icons so the display stays legible while unmistakably catching peripheral vision.
    /// </summary>
    private void DrawNagGlow(Graphics g, int width, int height, DriveState s)
    {
        var accent = s.NagRed ? Color.FromArgb(232, 46, 42) : Blue;
        float freq = s.NagRed ? 2.8f : s.NagStage >= 3 ? 2.1f : 1.15f;
        float pulse = Instant ? 0.85f : 0.25f + 0.75f * (0.5f + 0.5f * MathF.Sin((float)(s.NagAgeSeconds * freq * MathF.Tau)));
        float peak = (s.NagStage >= 3 ? 0.72f : 0.52f) * pulse;
        float glowH = Math.Clamp(height * 0.22f, 110f, 195f);

        // TileFlipXY + padded endpoint avoids GDI+'s 1-pixel wrap seam at the bottom edge of LinearGradientBrush.
        using (var topBrush = new LinearGradientBrush(new PointF(0, -1f), new PointF(0, glowH + 2f), accent, Color.Transparent) { WrapMode = WrapMode.TileFlipXY })
        {
            topBrush.InterpolationColors = new ColorBlend
            {
                Colors = [Color.FromArgb((int)(peak * 255), accent), Color.FromArgb((int)(peak * 110), accent), Color.FromArgb((int)(peak * 24), accent), Color.FromArgb(0, accent)],
                Positions = [0f, 0.36f, 0.72f, 1f],
            };
            g.FillRectangle(topBrush, 0, 0, width, glowH);
        }

        // Crisp glowing top edge bar
        using var edgeBrush = new SolidBrush(Color.FromArgb((int)Math.Clamp(peak * 350, 0, 248), accent));
        g.FillRectangle(edgeBrush, 0, 0, width, 4);
    }

    /// <summary>
    /// Tesla-style floating hands-on-wheel card ("Apply slight turning force to steering wheel") with a mini
    /// 3-spoke steering wheel, gripping hands, and curved turning-force arrows.
    /// </summary>
    private void DrawNagCard(Graphics g, int width, DriveState s)
    {
        float sc = _hudFontScale > 0 ? _hudFontScale : 1f;
        bool dark = Colors.Back.GetBrightness() < 0.5f;
        var accent = s.NagRed ? Color.FromArgb(232, 46, 42) : Blue;
        float freq = s.NagRed ? 2.8f : s.NagStage >= 3 ? 2.1f : 1.15f;
        float pulse = Instant || s.NagStage < 2 ? 1f : 0.65f + 0.35f * (0.5f + 0.5f * MathF.Sin((float)(s.NagAgeSeconds * freq * MathF.Tau)));

        const string text = "Apply slight turning force to steering wheel";
        var font = _fNag!;
        var textSize = g.MeasureString(text, font);
        float iconArea = 42f * sc, padX = 18f * sc, cardH = 50f * sc;
        float cardW = padX + iconArea + textSize.Width + padX;
        var box = new RectangleF(width / 2f - cardW / 2f, 114f * sc, cardW, cardH);

        Color fillColor = s.NagRed
            ? (dark ? Color.FromArgb(238, 62, 24, 26) : Color.FromArgb(248, 255, 242, 242))
            : s.NagStage >= 2
                ? (dark ? Color.FromArgb(238, 24, 38, 62) : Color.FromArgb(248, 240, 247, 255))
                : (dark ? Color.FromArgb(232, 34, 38, 46) : Color.FromArgb(245, 255, 255, 255));
        Color borderColor = Color.FromArgb((int)Math.Clamp((s.NagStage >= 2 ? 225 : 155) * pulse, 90, 255), accent);
        Color inkColor = s.NagRed ? (dark ? Color.FromArgb(255, 224, 224) : Color.FromArgb(196, 28, 26)) : Colors.MessageText;

        using (var path = new GraphicsPath())
        {
            float d = 24f * sc;
            path.AddArc(box.X, box.Y, d, d, 180, 90);
            path.AddArc(box.Right - d, box.Y, d, d, 270, 90);
            path.AddArc(box.Right - d, box.Bottom - d, d, d, 0, 90);
            path.AddArc(box.X, box.Bottom - d, d, d, 90, 90);
            path.CloseFigure();
            using var fill = new SolidBrush(fillColor);
            g.FillPath(fill, path);
            using var border = new Pen(borderColor, (s.NagStage >= 2 ? 2.2f : 1.5f) * sc);
            g.DrawPath(border, path);
        }

        // Mini steering wheel with subtle turning-force wiggle & curved rotation arrows
        float wx = box.X + padX + 16f * sc, wy = box.Y + cardH / 2f, wr = 11.5f * sc;
        float wiggleDeg = Instant || s.NagStage < 2 ? 0f : 7f * MathF.Sin((float)(s.NagAgeSeconds * freq * MathF.Tau));
        var saved = g.Save();
        g.TranslateTransform(wx, wy);
        g.RotateTransform(wiggleDeg);
        using (var wheelPen = new Pen(accent, 2.7f * sc) { StartCap = LineCap.Round, EndCap = LineCap.Round })
        {
            g.DrawEllipse(wheelPen, -wr, -wr, wr * 2, wr * 2);
            g.DrawLine(wheelPen, -wr + 1.5f * sc, 0.8f * sc, wr - 1.5f * sc, 0.8f * sc);
            g.DrawLine(wheelPen, 0, 0.8f * sc, 0, wr - 1.5f * sc);
        }
        using (var hub = new SolidBrush(accent)) g.FillEllipse(hub, -3.2f * sc, -2.4f * sc, 6.4f * sc, 6.4f * sc);
        // Two minimal gripping hands on the 9-and-3 positions of the rim
        using (var handBrush = new SolidBrush(dark ? Color.FromArgb(230, 236, 246) : Color.FromArgb(52, 58, 68)))
        {
            g.FillEllipse(handBrush, -wr - 3.0f * sc, -3.8f * sc, 5.4f * sc, 8.2f * sc);
            g.FillEllipse(handBrush, wr - 2.4f * sc, -3.8f * sc, 5.4f * sc, 8.2f * sc);
        }
        g.Restore(saved);

        // Subtle curved turning arrows above/below the wheel rim
        float ar = wr + 5.2f * sc;
        using (var arrowPen = new Pen(Color.FromArgb(200, accent), 1.5f * sc) { StartCap = LineCap.Round, EndCap = LineCap.Round })
        {
            g.DrawArc(arrowPen, wx - ar, wy - ar, ar * 2, ar * 2, 232, 76);
            // Tiny arrowheads on both ends of the top arc to indicate slight left/right turning force
            g.DrawLine(arrowPen, wx - ar * 0.62f, wy - ar * 0.78f, wx - ar * 0.42f, wy - ar * 0.90f);
            g.DrawLine(arrowPen, wx - ar * 0.62f, wy - ar * 0.78f, wx - ar * 0.48f, wy - ar * 0.62f);
            g.DrawLine(arrowPen, wx + ar * 0.62f, wy - ar * 0.78f, wx + ar * 0.42f, wy - ar * 0.90f);
            g.DrawLine(arrowPen, wx + ar * 0.62f, wy - ar * 0.78f, wx + ar * 0.48f, wy - ar * 0.62f);
        }

        using var ink = new SolidBrush(inkColor);
        g.DrawString(text, font, ink, box.X + padX + iconArea, box.Y + (cardH - textSize.Height) / 2f);
    }

    /// <summary>
    /// Tesla-style "Take Over Immediately" screen: frosted backdrop, red warning triangle, crimson title,
    /// large red 3-spoke steering wheel with hands gripping 9-and-3, and a concise reason underneath.
    /// </summary>
    private void DrawTakeOverOverlay(Graphics g, int width, int height, DriveState s)
    {
        bool dark = Colors.Back.GetBrightness() < 0.5f;
        var veilColor = dark ? Color.FromArgb(212, 22, 24, 28) : Color.FromArgb(218, 232, 234, 238);
        using (var veil = new SolidBrush(veilColor)) g.FillRectangle(veil, 0, 0, width, height);

        float scale = Math.Clamp(MathF.Min(width, height) / 720f, 0.72f, 1.45f);
        float cx = width / 2f;
        float wheelR = 92f * scale;
        float wheelCy = height * 0.49f;
        float pulse = Instant ? 1f : 0.78f + 0.22f * MathF.Sin((float)(s.TakeOverAgeSeconds * 9.0));

        var red = Color.FromArgb(228, 42, 38);
        var redDark = Color.FromArgb(186, 26, 24);
        var redLight = Color.FromArgb(245, 92, 82);

        // 1. Small red warning triangle with exclamation mark at top
        float triY = wheelCy - wheelR - 92f * scale;
        float triH = 26f * scale, triW = 30f * scale;
        PointF[] tri = [new(cx, triY), new(cx + triW / 2, triY + triH), new(cx - triW / 2, triY + triH)];
        using (var triPen = new Pen(red, 2.6f * scale) { LineJoin = LineJoin.Round }) g.DrawPolygon(triPen, tri);
        using (var exclPen = new Pen(red, 2.5f * scale) { StartCap = LineCap.Round, EndCap = LineCap.Round })
            g.DrawLine(exclPen, cx, triY + triH * 0.34f, cx, triY + triH * 0.66f);
        using (var dotBrush = new SolidBrush(red))
            g.FillEllipse(dotBrush, cx - 1.6f * scale, triY + triH * 0.76f, 3.2f * scale, 3.2f * scale);

        // 2. "Take Over Immediately" heading in crimson red (pixel-sized to match scale cleanly at any Windows DPI)
        using (var titleFont = new Font("Segoe UI", 28f * scale, FontStyle.Bold, GraphicsUnit.Pixel))
        using (var titleBrush = new SolidBrush(red))
            g.DrawString("Take Over Immediately", titleFont, titleBrush, cx, triY + triH + 10f * scale, _centerFmt);

        // 3. Soft pulsing red aura behind the wheel
        float glowR = wheelR * (1.28f + 0.08f * pulse);
        using (var gp = new GraphicsPath())
        {
            gp.AddEllipse(cx - glowR, wheelCy - glowR, glowR * 2, glowR * 2);
            using var pgb = new PathGradientBrush(gp)
            {
                CenterColor = Color.FromArgb((int)(56 * pulse), red),
                SurroundColors = [Color.FromArgb(0, red)],
            };
            g.FillPath(pgb, gp);
        }

        // 4. Sculpted red 3-spoke Tesla-style steering wheel
        float rimThick = wheelR * 0.165f;
        // Side and bottom spokes
        using (var spokeBrush = new LinearGradientBrush(
            new RectangleF(cx - wheelR, wheelCy - wheelR, wheelR * 2, wheelR * 2), redLight, redDark, LinearGradientMode.Vertical))
        {
            // Horizontal bar (left & right spokes)
            using var bar = new GraphicsPath();
            float barY0 = wheelCy - wheelR * 0.16f, barY1 = wheelCy + wheelR * 0.14f;
            bar.AddPolygon([
                new PointF(cx - wheelR * 0.92f, barY0 + wheelR * 0.03f),
                new PointF(cx + wheelR * 0.92f, barY0 + wheelR * 0.03f),
                new PointF(cx + wheelR * 0.92f, barY1),
                new PointF(cx - wheelR * 0.92f, barY1),
            ]);
            g.FillPath(spokeBrush, bar);

            // Tapered bottom spoke (with subtle inner slot like a Tesla wheel)
            PointF[] bottomSpoke = [
                new(cx - wheelR * 0.24f, wheelCy + wheelR * 0.10f),
                new(cx + wheelR * 0.24f, wheelCy + wheelR * 0.10f),
                new(cx + wheelR * 0.16f, wheelCy + wheelR * 0.92f),
                new(cx - wheelR * 0.16f, wheelCy + wheelR * 0.92f),
            ];
            g.FillPolygon(spokeBrush, bottomSpoke);
            using var slotBrush = new SolidBrush(veilColor);
            PointF[] slot = [
                new(cx - wheelR * 0.055f, wheelCy + wheelR * 0.44f),
                new(cx + wheelR * 0.055f, wheelCy + wheelR * 0.44f),
                new(cx + wheelR * 0.038f, wheelCy + wheelR * 0.78f),
                new(cx - wheelR * 0.038f, wheelCy + wheelR * 0.78f),
            ];
            g.FillPolygon(slotBrush, slot);
        }

        // Outer rim with 3D vertical shading
        using (var rimBrush = new LinearGradientBrush(
            new RectangleF(cx - wheelR, wheelCy - wheelR, wheelR * 2, wheelR * 2), redLight, redDark, LinearGradientMode.Vertical))
        using (var rimPen = new Pen(rimBrush, rimThick))
            g.DrawEllipse(rimPen, cx - wheelR, wheelCy - wheelR, wheelR * 2, wheelR * 2);

        // Center airbag pad (rounded shield shape)
        using (var hubPath = new GraphicsPath())
        {
            float hw = wheelR * 0.44f, hh = wheelR * 0.34f;
            hubPath.AddBezier(
                new PointF(cx - hw, wheelCy - hh * 0.45f),
                new PointF(cx - hw * 0.45f, wheelCy - hh * 1.15f),
                new PointF(cx + hw * 0.45f, wheelCy - hh * 1.15f),
                new PointF(cx + hw, wheelCy - hh * 0.45f));
            hubPath.AddBezier(
                new PointF(cx + hw, wheelCy - hh * 0.45f),
                new PointF(cx + hw * 1.02f, wheelCy + hh * 0.65f),
                new PointF(cx + hw * 0.40f, wheelCy + hh * 1.08f),
                new PointF(cx, wheelCy + hh * 1.08f));
            hubPath.AddBezier(
                new PointF(cx, wheelCy + hh * 1.08f),
                new PointF(cx - hw * 0.40f, wheelCy + hh * 1.08f),
                new PointF(cx - hw * 1.02f, wheelCy + hh * 0.65f),
                new PointF(cx - hw, wheelCy - hh * 0.45f));
            hubPath.CloseFigure();
            using var hubBrush = new LinearGradientBrush(
                new RectangleF(cx - hw, wheelCy - hh, hw * 2, hh * 2.2f), redLight, red, LinearGradientMode.Vertical);
            g.FillPath(hubBrush, hubPath);
            using var hubEdge = new Pen(redDark, 1.6f * scale);
            g.DrawPath(hubEdge, hubPath);
        }

        // 5. Delicate translucent hands gripping left (9 o'clock) and right (3 o'clock) sides of the rim, fading softly at the wrists
        var handTop = dark ? Color.FromArgb(145, 225, 230, 238) : Color.FromArgb(180, 246, 247, 250);
        var handBottom = Color.FromArgb(0, handTop);
        var handLine = dark ? Color.FromArgb(170, 175, 182, 194) : Color.FromArgb(165, 130, 136, 146);
        foreach (float side in (ReadOnlySpan<float>)[-1f, 1f])
        {
            float rimX = cx + side * wheelR;
            using var handPath = new GraphicsPath();
            // Outer back-of-hand contour sweeping down toward wrist
            handPath.AddBezier(
                new PointF(rimX - side * wheelR * 0.06f, wheelCy - wheelR * 0.23f),
                new PointF(rimX + side * wheelR * 0.16f, wheelCy - wheelR * 0.21f),
                new PointF(rimX + side * wheelR * 0.30f, wheelCy + wheelR * 0.05f),
                new PointF(rimX + side * wheelR * 0.44f, wheelCy + wheelR * 0.48f));
            // Soft bottom wrist edge (drawn only in fill, not outlined)
            handPath.AddLine(
                new PointF(rimX + side * wheelR * 0.44f, wheelCy + wheelR * 0.48f),
                new PointF(rimX + side * wheelR * 0.14f, wheelCy + wheelR * 0.48f));
            // Inner palm/wrist sweeping back up into the thumb gripping the rim
            handPath.AddBezier(
                new PointF(rimX + side * wheelR * 0.14f, wheelCy + wheelR * 0.48f),
                new PointF(rimX + side * wheelR * 0.08f, wheelCy + wheelR * 0.24f),
                new PointF(rimX - side * wheelR * 0.06f, wheelCy + wheelR * 0.22f),
                new PointF(rimX - side * wheelR * 0.13f, wheelCy + wheelR * 0.09f));
            handPath.AddBezier(
                new PointF(rimX - side * wheelR * 0.13f, wheelCy + wheelR * 0.09f),
                new PointF(rimX - side * wheelR * 0.20f, wheelCy - wheelR * 0.02f),
                new PointF(rimX - side * wheelR * 0.16f, wheelCy - wheelR * 0.20f),
                new PointF(rimX - side * wheelR * 0.06f, wheelCy - wheelR * 0.23f));
            handPath.CloseFigure();

            using var hFill = new LinearGradientBrush(
                new PointF(0, wheelCy - wheelR * 0.24f),
                new PointF(0, wheelCy + wheelR * 0.50f),
                handTop, handBottom);
            g.FillPath(hFill, handPath);

            // Fade the outline gently down toward the wrist so there is no hard cut-off line
            using var lineBrush = new LinearGradientBrush(
                new PointF(0, wheelCy - wheelR * 0.24f),
                new PointF(0, wheelCy + wheelR * 0.49f),
                handLine, Color.FromArgb(0, handLine));
            using var hPen = new Pen(lineBrush, 1.5f * scale) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };
            // Outer hand curve
            g.DrawBezier(hPen,
                new PointF(rimX - side * wheelR * 0.06f, wheelCy - wheelR * 0.23f),
                new PointF(rimX + side * wheelR * 0.16f, wheelCy - wheelR * 0.21f),
                new PointF(rimX + side * wheelR * 0.30f, wheelCy + wheelR * 0.05f),
                new PointF(rimX + side * wheelR * 0.44f, wheelCy + wheelR * 0.48f));
            // Thumb & inner wrist curve
            g.DrawBezier(hPen,
                new PointF(rimX - side * wheelR * 0.06f, wheelCy - wheelR * 0.23f),
                new PointF(rimX - side * wheelR * 0.16f, wheelCy - wheelR * 0.20f),
                new PointF(rimX - side * wheelR * 0.20f, wheelCy - wheelR * 0.02f),
                new PointF(rimX - side * wheelR * 0.13f, wheelCy + wheelR * 0.09f));
            g.DrawBezier(hPen,
                new PointF(rimX - side * wheelR * 0.13f, wheelCy + wheelR * 0.09f),
                new PointF(rimX - side * wheelR * 0.06f, wheelCy + wheelR * 0.22f),
                new PointF(rimX + side * wheelR * 0.08f, wheelCy + wheelR * 0.24f),
                new PointF(rimX + side * wheelR * 0.14f, wheelCy + wheelR * 0.48f));
            // Thumb pad detail over the rim
            using var thumbPen = new Pen(Color.FromArgb(135, handLine), 1.3f * scale) { StartCap = LineCap.Round, EndCap = LineCap.Round };
            g.DrawBezier(thumbPen,
                new PointF(rimX - side * wheelR * 0.05f, wheelCy - wheelR * 0.14f),
                new PointF(rimX - side * wheelR * 0.15f, wheelCy - wheelR * 0.05f),
                new PointF(rimX - side * wheelR * 0.12f, wheelCy + wheelR * 0.06f),
                new PointF(rimX + side * wheelR * 0.02f, wheelCy + wheelR * 0.10f));
        }

        // 6. Concise reason subtitle underneath the wheel
        if (s.TakeOverReason.Length > 0)
        {
            using var subFont = new Font("Segoe UI", 18f * scale, FontStyle.Regular, GraphicsUnit.Pixel);
            using var subBrush = new SolidBrush(Colors.Text);
            g.DrawString(s.TakeOverReason, subFont, subBrush, cx, wheelCy + wheelR + 28f * scale, _centerFmt);
        }
    }
}
