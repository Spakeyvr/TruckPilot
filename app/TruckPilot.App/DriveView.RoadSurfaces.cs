using System.Drawing;
using System.Drawing.Drawing2D;
using System.Numerics;
using TruckPilot.Map;
using Sectors = TruckPilot.Map.Sectors;

namespace TruckPilot.App;

internal sealed partial class DriveView
{
    /// <summary>Optional fixed surface mode override for --snapshot previews.</summary>
    public RoadSurfaceMode? OverrideRoadSurfaceMode;

    /// <summary>Optional fixed surface blend (0..1) for --snapshot previews of highway/city transitions.</summary>
    public float? OverrideSurfaceBlend;

    private const float AsphaltGutter = 0.24f;
    private const float CurbLipExtra = 0.26f;
    private const float CurbBevelExtra = 0.68f;
    private const float EndOverlap = 0.35f;

    /// <summary>One world-space polygon for a road carriageway, prefab curve ribbon, junction plate, or island.</summary>
    private sealed class SurfacePoly
    {
        public required Vector2[] P;
        public required float[] H;
        public Vector2 Min, Max;
        public bool IsDirt;
    }

    private sealed class PrefabSurfaceCache
    {
        public required List<SurfacePoly> Asphalt;
        public required List<SurfacePoly> Curb;
        public required List<SurfacePoly> Bevel;
        public SurfacePoly? PlateAsphalt;
        public SurfacePoly? PlateCurb;
        public SurfacePoly? PlateBevel;
        public required List<(SurfacePoly Poly, float Alpha)> Aprons;
        public SurfacePoly? IslandCurb;
        public SurfacePoly? IslandFill;
    }

    private readonly Dictionary<Sectors.PrefabItem, PrefabSurfaceCache> _prefabSurfaces = new(ReferenceEqualityComparer.Instance);
    private List<SurfacePoly> _bevelPolys = new();
    private List<SurfacePoly> _curbPolys = new();
    private List<SurfacePoly> _asphaltPolys = new();
    private List<SurfacePoly> _plateBevelPolys = new();
    private List<SurfacePoly> _plateCurbPolys = new();
    private List<SurfacePoly> _plateAsphaltPolys = new();
    private List<(SurfacePoly Poly, float Alpha)> _apronPolys = new();
    private List<SurfacePoly> _dirtPolys = new();
    private List<SurfacePoly> _islandCurbPolys = new();
    private List<SurfacePoly> _islandFillPolys = new();
    private List<StopBar> _stopBars = new();
    private List<LaneArrow> _turnArrows = new();

    private float _surfaceBlend;
    private bool _surfaceInit;
    private bool _lastKnownHighway;
    private float _noLaneSeconds;
    private bool _cachedOffHighway;
    private RoadSurfaceMode _cachedSurfaceMode;

    // Reusable GDI+ paths, brushes and projection scratch buffers (disposed in Dispose()).
    private readonly GraphicsPath _bevelPath = new(FillMode.Winding);
    private readonly GraphicsPath _curbPath = new(FillMode.Winding);
    private readonly GraphicsPath _asphaltPath = new(FillMode.Winding);
    private readonly GraphicsPath _plateBevelPath = new(FillMode.Winding);
    private readonly GraphicsPath _plateCurbPath = new(FillMode.Winding);
    private readonly GraphicsPath _plateAsphaltPath = new(FillMode.Winding);
    private readonly GraphicsPath _dirtPath = new(FillMode.Winding);
    private readonly GraphicsPath _islandCurbPath = new(FillMode.Winding);
    private readonly GraphicsPath _islandFillPath = new(FillMode.Winding);
    private readonly GraphicsPath _markingPath = new(FillMode.Winding);
    private readonly SolidBrush _surfaceBrush = new(Color.Gray);

    private LinearGradientBrush? _fogBrush;
    private int _fogW, _fogH;
    private float _fogCy, _fogFocal, _fogPitch, _fogAlpha = -1f;
    private Color _fogBack;

    private readonly List<Vector3> _clipIn = new(64);
    private readonly List<Vector3> _clipOut = new(64);
    private readonly List<PointF> _projBuf = new(64);
    private readonly PointF[]?[] _polyPool = new PointF[128][];
    private readonly Vector2[] _stopQuadPts = new Vector2[4];
    private readonly float[] _stopQuadHs = new float[4];
    private readonly Vector2[] _arrowPts = new Vector2[8];
    private readonly float[] _arrowHs = new float[8];

    private void DisposeRoadSurfaces()
    {
        _bevelPath.Dispose();
        _curbPath.Dispose();
        _asphaltPath.Dispose();
        _plateBevelPath.Dispose();
        _plateCurbPath.Dispose();
        _plateAsphaltPath.Dispose();
        _dirtPath.Dispose();
        _islandCurbPath.Dispose();
        _islandFillPath.Dispose();
        _markingPath.Dispose();
        _surfaceBrush.Dispose();
        _fogBrush?.Dispose();
        _fogBrush = null;
    }

    private RoadSurfaceMode EffectiveSurfaceMode() => OverrideRoadSurfaceMode ?? Settings.Current.RoadSurfaces;

    /// <summary>
    /// True when the truck is on a city/local road (off-highway). Relies on <see cref="DriveState.OnHighway"/> across
    /// motorway prefabs so passing an exit ramp never flickers city surfaces on, while still catching city boulevards
    /// whose template defaults to expressway lanes (e.g. Berlin's <c>ger7</c>). Debounces brief lane dropouts on motorways.
    /// </summary>
    private bool IsOffHighwayForSurfaces(DriveState s)
    {
        if (s.Lane.HasLane)
        {
            if (!s.OnHighway) return true;
            // City boulevards with expressway default lanes (marked IsHighway = false via "city"/local_road variant)
            if (s.Lane.Lane?.Road is { IsHighway: false }) return true;
            return false;
        }
        // Brief lane loss on a motorway shouldn't flash city surfaces; fall back to city view after ~1.2 s off any lane.
        return !_lastKnownHighway || _noLaneSeconds >= 1.2f || Instant;
    }

    private void UpdateSurfaceBlend(DriveState s, float wallDt)
    {
        if (s.Lane.HasLane)
        {
            _lastKnownHighway = s.OnHighway && !(s.Lane.Lane?.Road is { IsHighway: false });
            _noLaneSeconds = 0f;
        }
        else
        {
            _noLaneSeconds = MathF.Min(5f, _noLaneSeconds + wallDt);
        }

        var mode = EffectiveSurfaceMode();
        float target = mode switch
        {
            RoadSurfaceMode.Off => 0f,
            RoadSurfaceMode.Always => 1f,
            _ => IsOffHighwayForSurfaces(s) ? 1f : 0f,
        };
        if (OverrideSurfaceBlend is float ov)
        {
            _surfaceBlend = Math.Clamp(ov, 0f, 1f);
            _surfaceInit = true;
            return;
        }
        if (Instant || !_surfaceInit)
        {
            _surfaceBlend = target;
            _surfaceInit = true;
            return;
        }
        float step = wallDt / 0.55f;
        _surfaceBlend = _surfaceBlend < target
            ? MathF.Min(target, _surfaceBlend + step)
            : MathF.Max(target, _surfaceBlend - step);
    }

    private float SurfaceStrengthFor()
    {
        if (_surfaceBlend < 0.01f) return 0f;
        return _surfaceBlend * _surfaceBlend * (3f - 2f * _surfaceBlend);
    }

    // ---- scene surface building (called only inside RefreshScene every ~8 m) --------------------------------

    private static SurfacePoly MakePoly(Vector2[] pts, float[] hs, bool isDirt)
    {
        var min = new Vector2(float.MaxValue);
        var max = new Vector2(float.MinValue);
        for (int i = 0; i < pts.Length; i++) { min = Vector2.Min(min, pts[i]); max = Vector2.Max(max, pts[i]); }
        return new SurfacePoly { P = pts, H = hs, Min = min, Max = max, IsDirt = isDirt };
    }

    /// <summary>
    /// Builds closed world-space polygons for each contiguous drivable carriageway of a road item (preserving center
    /// medians on divided roads) across sub-runs that lie inside the visible corridor.
    /// </summary>
    private static void AddRoadSurfacePolys(
        RoadShape road,
        List<int> ordered,
        float[] weights,
        List<SurfacePoly> bevel,
        List<SurfacePoly> curb,
        List<SurfacePoly> asphalt,
        List<SurfacePoly> dirt)
    {
        int nPts = road.Points.Length;
        if (nPts < 2 || ordered.Count == 0) return;

        // Partition ordered drivable slots into contiguous carriageways (split wherever there is a median gap).
        int gStart = 0;
        while (gStart < ordered.Count)
        {
            int gEnd = gStart;
            while (gEnd + 1 < ordered.Count)
            {
                int a = ordered[gEnd], b = ordered[gEnd + 1];
                float halfA = road.Slots[a].Width / 2f, halfB = road.Slots[b].Width / 2f;
                if (road.Slots[b].Offset - road.Slots[a].Offset > halfA + halfB + 0.3f
                    || road.StartOffset(b) - road.StartOffset(a) > halfA + halfB + 0.3f)
                    break;
                gEnd++;
            }

            int first = ordered[gStart], last = ordered[gEnd];
            bool isDirt = road.IsUnpaved;

            float sL = road.StartOffset(first) - road.Slots[first].Width / 2f;
            float eL = road.Slots[first].Offset - road.Slots[first].Width / 2f;
            float sR = road.StartOffset(last) + road.Slots[last].Width / 2f;
            float eR = road.Slots[last].Offset + road.Slots[last].Width / 2f;

            // Emit contiguous runs of points that pass the corridor + vertical-deck weight gate.
            int i = 0;
            while (i < nPts - 1)
            {
                while (i < nPts - 1 && weights[i] <= 0.04f && weights[i + 1] <= 0.04f) i++;
                if (i >= nPts - 1) break;
                int runStart = Math.Max(0, i - 1);
                while (i < nPts - 1 && (weights[i] > 0.04f || weights[i + 1] > 0.04f)) i++;
                int runEnd = Math.Min(nPts - 1, i);
                if (runEnd - runStart < 1) continue;

                void EmitRibbon(List<SurfacePoly> dest, float extra)
                {
                    var poly = BuildRoadSliceRibbon(road, runStart, runEnd, sL - extra, eL - extra, sR + extra, eR + extra, isDirt);
                    if (poly != null) dest.Add(poly);
                }

                if (isDirt)
                {
                    EmitRibbon(dirt, AsphaltGutter);
                }
                else
                {
                    EmitRibbon(bevel, AsphaltGutter + CurbBevelExtra);
                    EmitRibbon(curb, AsphaltGutter + CurbLipExtra);
                    EmitRibbon(asphalt, AsphaltGutter);
                }
            }

            gStart = gEnd + 1;
        }
    }

    private static SurfacePoly? BuildRoadSliceRibbon(
        RoadShape road, int i0, int i1,
        float startLeft, float endLeft, float startRight, float endRight,
        bool isDirt)
    {
        int count = i1 - i0 + 1;
        if (count < 2) return null;
        int last = road.Points.Length - 1;
        var pts = new Vector2[count * 2];
        var hs = new float[count * 2];
        float dL = endLeft - startLeft, dR = endRight - startRight;

        for (int k = 0; k < count; k++)
        {
            int idx = i0 + k;
            float t = last > 0 ? idx / (float)last : 0f;
            float s = t * t * (3f - 2f * t);
            float latL = startLeft + dL * s;
            float latR = startRight + dR * s;
            var p = road.Points[idx];
            var n = road.Normals[idx];
            var lPt = p + n * latL;
            var rPt = p + n * latR;
            // Extend slightly beyond road item ends so abutting roads and prefab arms overlap with zero seam.
            if (idx == 0)
            {
                var fwd = new Vector2(n.Y, -n.X);
                lPt -= fwd * EndOverlap;
                rPt -= fwd * EndOverlap;
            }
            else if (idx == last)
            {
                var fwd = new Vector2(n.Y, -n.X);
                lPt += fwd * EndOverlap;
                rPt += fwd * EndOverlap;
            }
            pts[k] = lPt;
            hs[k] = road.Heights[idx];
            pts[count * 2 - 1 - k] = rPt;
            hs[count * 2 - 1 - k] = road.Heights[idx];
        }
        return MakePoly(pts, hs, isDirt);
    }

    private static SurfacePoly? BuildCurveRibbon(Vector2[] curvePts, float[] curveHs, float halfWidth, bool isDirt)
    {
        var (pts, hs) = Resample(curvePts, curveHs, 3.0f);
        int n = pts.Length;
        if (n < 2) return null;
        var poly = new Vector2[n * 2];
        var polyH = new float[n * 2];
        Vector2 lastDir = new(0, -1);

        for (int i = 0; i < n; i++)
        {
            Vector2 delta;
            if (i == 0) delta = pts[1] - pts[0];
            else if (i == n - 1) delta = pts[n - 1] - pts[n - 2];
            else delta = pts[i + 1] - pts[i - 1];
            var dir = delta.LengthSquared() >= 1e-6f ? Vector2.Normalize(delta) : lastDir;
            lastDir = dir;
            var right = new Vector2(-dir.Y, dir.X) * halfWidth;
            var p = pts[i];
            if (i == 0) p -= dir * EndOverlap;
            else if (i == n - 1) p += dir * EndOverlap;
            poly[i] = p - right;
            polyH[i] = hs[i];
            poly[n * 2 - 1 - i] = p + right;
            polyH[n * 2 - 1 - i] = hs[i];
        }
        return MakePoly(poly, polyH, isDirt);
    }

    /// <summary>
    /// Builds the smooth rounded junction plate polygon for a compact, well-spaced flat intersection prefab by connecting
    /// each arm's left edge clockwise to the next arm's right edge with a cubic Bézier corner fillet.
    /// </summary>
    private static SurfacePoly? BuildJunctionPlate(PrefabVisual vis, float extra)
    {
        var arms = vis.Arms;
        int n = arms.Length;
        if (n < 3) return null;

        var pts = new List<Vector2>(n * 24);
        var hs = new List<float>(n * 24);

        static (Vector2 RightPt, Vector2 LeftPt) ArmEdges(in PrefabArm arm, float extra)
        {
            var right = new Vector2(-arm.InDir.Y, arm.InDir.X);
            float over = arm.Kind == ArmKind.Road ? EndOverlap : 0f;
            var back = arm.Position - arm.InDir * over;
            return (back + right * (arm.RightEdge + extra), back + right * (arm.LeftEdge - extra));
        }

        for (int i = 0; i < n; i++)
        {
            var a = arms[i];
            var b = arms[(i + 1) % n];
            var (aRight, aLeft) = ArmEdges(a, extra);

            // Walk across arm i's mouth from right edge to left edge.
            pts.Add(aRight); hs.Add(a.Height);
            pts.Add(aLeft); hs.Add(a.Height);

            // Shared smooth cubic Bézier corner fillet (matches painted corner edge lines exactly).
            PrefabVisual.SampleCornerFillet(a, b, extra, EndOverlap, pts, hs, includeEndpoints: false);
        }

        if (pts.Count < 3) return null;
        return MakePoly(pts.ToArray(), hs.ToArray(), vis.IsUnpaved);
    }

    /// <summary>
    /// Builds a 3-band soft fading apron extending outward from a driveway or dead-end arm so side entrances to
    /// gas stations, service shops, and parking yards melt smoothly into the background instead of ending in a flat cut.
    /// </summary>
    private static void AddDrivewayAprons(PrefabVisual vis, List<(SurfacePoly Poly, float Alpha)> dest)
    {
        ReadOnlySpan<(float D0, float D1, float Taper0, float Taper1, float Alpha)> bands =
        [
            (-0.15f, 1.8f, 0.00f, 0.12f, 0.65f),
            (1.75f, 3.6f, 0.12f, 0.35f, 0.34f),
            (3.55f, 5.4f, 0.35f, 0.70f, 0.13f),
        ];

        foreach (var arm in vis.Arms)
        {
            if (arm.Kind == ArmKind.Road) continue;
            var outDir = -arm.InDir;
            var right = new Vector2(-arm.InDir.Y, arm.InDir.X);
            float l = arm.LeftEdge - AsphaltGutter;
            float r = arm.RightEdge + AsphaltGutter;
            float width = r - l;
            if (width < 1.5f) continue;

            foreach (var (d0, d1, t0, t1, alpha) in bands)
            {
                float maxT = width * 0.35f;
                float lt0 = l + MathF.Min(t0, maxT), rt0 = r - MathF.Min(t0, maxT);
                float lt1 = l + MathF.Min(t1, maxT), rt1 = r - MathF.Min(t1, maxT);
                var pts = new[]
                {
                    arm.Position + outDir * d0 + right * lt0,
                    arm.Position + outDir * d1 + right * lt1,
                    arm.Position + outDir * d1 + right * rt1,
                    arm.Position + outDir * d0 + right * rt0,
                };
                var hs = new[] { arm.Height, arm.Height, arm.Height, arm.Height };
                dest.Add((MakePoly(pts, hs, vis.IsUnpaved), alpha));
            }
        }
    }

    private PrefabSurfaceCache BuildPrefabSurfaceCache(IReadOnlyList<Lane> prefabLanes, PrefabVisual? vis)
    {
        var asphalt = new List<SurfacePoly>();
        var curb = new List<SurfacePoly>();
        var bevel = new List<SurfacePoly>();
        var aprons = new List<(SurfacePoly Poly, float Alpha)>();
        bool isDepot = vis?.IsDepotOrYard ?? false;
        bool isRoundabout = vis?.IsRoundabout ?? false;
        bool isDirt = vis?.IsUnpaved ?? false;
        bool curbed = !isDirt && !isDepot;

        const float laneHalf = LaneLayout.LaneWidth / 2f;

        // For compact flat intersections that have a smooth junction plate, rely on the plate itself (plus driveway aprons)
        // so curb lips never protrude across driveway mouths. Other prefabs use swept per-curve ribbons.
        bool useCompactPlate = vis is { HasCompactJunctionPlate: true };
        if (!useCompactPlate)
        {
            foreach (var lane in prefabLanes)
            {
                if (!lane.Drivable || lane.Points.Length < 2) continue;
                if (BuildCurveRibbon(lane.Points, lane.Heights, laneHalf + AsphaltGutter, isDirt) is { } ap)
                    asphalt.Add(ap);
                if (curbed)
                {
                    if (BuildCurveRibbon(lane.Points, lane.Heights, laneHalf + AsphaltGutter + CurbLipExtra, false) is { } cp)
                        curb.Add(cp);
                    if (BuildCurveRibbon(lane.Points, lane.Heights, laneHalf + AsphaltGutter + CurbBevelExtra, false) is { } bp)
                        bevel.Add(bp);
                }
            }
        }

        // Smooth rounded junction plate for compact, well-spaced flat intersections (filled in its own pass so a plate
        // can never cancel overlapping curve ribbons in the winding buffer).
        SurfacePoly? plateA = null, plateC = null, plateB = null;
        if (useCompactPlate && vis != null)
        {
            plateA = BuildJunctionPlate(vis, AsphaltGutter);
            if (curbed)
            {
                plateC = BuildJunctionPlate(vis, AsphaltGutter + CurbLipExtra);
                plateB = BuildJunctionPlate(vis, AsphaltGutter + CurbBevelExtra);
            }
            AddDrivewayAprons(vis, aprons);
        }

        // Roundabout center island cutout (curb ring + raised terrain fill matching Back).
        SurfacePoly? islandCurb = null, islandFill = null;
        if (vis != null && isRoundabout && vis.IslandRing.Length >= 6)
        {
            var ring = vis.IslandRing;
            var center = vis.Center;
            var hs = new float[ring.Length];
            Array.Fill(hs, vis.IslandHeight);
            var curbRing = new Vector2[ring.Length];
            for (int i = 0; i < ring.Length; i++)
            {
                var radial = ring[i] - center;
                float r = radial.Length();
                curbRing[i] = r > 0.1f ? center + radial * ((r + CurbLipExtra) / r) : ring[i];
            }
            islandCurb = MakePoly(curbRing, hs, false);
            islandFill = MakePoly(ring, hs, false);
        }

        return new PrefabSurfaceCache
        {
            Asphalt = asphalt,
            Curb = curb,
            Bevel = bevel,
            PlateAsphalt = plateA,
            PlateCurb = plateC,
            PlateBevel = plateB,
            Aprons = aprons,
            IslandCurb = islandCurb,
            IslandFill = islandFill,
        };
    }

    // ---- camera-space polygon clipping & projection ---------------------------------------------------------

    /// <summary>
    /// Transforms a world polygon into camera space, clips against the near and far planes with Sutherland–Hodgman,
    /// enforces consistent clockwise screen winding (so FillMode.Winding never cancels overlapping ribbons),
    /// and adds the projected polygon to <paramref name="path"/> without per-frame array allocations.
    /// </summary>
    private void AddClippedPolygon(GraphicsPath path, ReadOnlySpan<Vector2> pts, ReadOnlySpan<float> hs, float lift)
    {
        int n = pts.Length;
        if (n < 3) return;
        _clipIn.Clear();
        float minZ = float.MaxValue, maxZ = float.MinValue;
        bool anyLeft = false, anyRight = false;

        for (int i = 0; i < n; i++)
        {
            var c = ToCamera(ToTruck(pts[i], hs[i] + lift));
            _clipIn.Add(c);
            if (c.Z < minZ) minZ = c.Z;
            if (c.Z > maxZ) maxZ = c.Z;
            float bound = MathF.Max(c.Z, Near) * 1.9f + 45f;
            if (c.X > -bound) anyLeft = true;
            if (c.X < bound) anyRight = true;
        }
        if (maxZ < Near || minZ > Far + 25f || !anyLeft || !anyRight) return;

        // Clip against Z >= Near when crossing the near plane.
        var src = _clipIn;
        if (minZ < Near)
        {
            _clipOut.Clear();
            var prev = src[^1];
            bool prevIn = prev.Z >= Near;
            for (int i = 0; i < src.Count; i++)
            {
                var curr = src[i];
                bool currIn = curr.Z >= Near;
                if (currIn != prevIn)
                    _clipOut.Add(Vector3.Lerp(prev, curr, (Near - prev.Z) / (curr.Z - prev.Z)));
                if (currIn) _clipOut.Add(curr);
                prev = curr;
                prevIn = currIn;
            }
            if (_clipOut.Count < 3) return;
            src = _clipOut;
        }

        // Clip against Z <= Far + 20 m so long polygons never stretch infinitely behind the horizon.
        float farClip = Far + 20f;
        if (maxZ > farClip)
        {
            var dst = ReferenceEquals(src, _clipIn) ? _clipOut : _clipIn;
            dst.Clear();
            var prev = src[^1];
            bool prevIn = prev.Z <= farClip;
            for (int i = 0; i < src.Count; i++)
            {
                var curr = src[i];
                bool currIn = curr.Z <= farClip;
                if (currIn != prevIn)
                    dst.Add(Vector3.Lerp(prev, curr, (farClip - prev.Z) / (curr.Z - prev.Z)));
                if (currIn) dst.Add(curr);
                prev = curr;
                prevIn = currIn;
            }
            if (dst.Count < 3) return;
            src = dst;
        }

        _projBuf.Clear();
        for (int i = 0; i < src.Count; i++)
        {
            var p = Project(src[i]);
            if (!float.IsFinite(p.X) || !float.IsFinite(p.Y)) return;
            _projBuf.Add(p);
        }
        int m = _projBuf.Count;
        if (m < 3) return;

        // Enforce consistent positive signed screen area so FillMode.Winding always unions overlapping surfaces.
        float area2 = 0f;
        for (int i = 0, j = m - 1; i < m; j = i++)
            area2 += _projBuf[j].X * _projBuf[i].Y - _projBuf[i].X * _projBuf[j].Y;
        if (MathF.Abs(area2) < 0.5f) return;

        var arr = m < _polyPool.Length ? (_polyPool[m] ??= new PointF[m]) : new PointF[m];
        if (area2 < 0f)
        {
            for (int i = 0; i < m; i++) arr[i] = _projBuf[m - 1 - i];
        }
        else
        {
            for (int i = 0; i < m; i++) arr[i] = _projBuf[i];
        }
        path.AddPolygon(arr);
    }

    // ---- layer rendering ------------------------------------------------------------------------------------

    private void DrawRoadSurfaces(Graphics g)
    {
        float blend = SurfaceStrengthFor();
        if (blend < 0.01f) return;

        static void ResetWinding(GraphicsPath p) { p.Reset(); p.FillMode = FillMode.Winding; }
        ResetWinding(_bevelPath);
        ResetWinding(_curbPath);
        ResetWinding(_asphaltPath);
        ResetWinding(_plateBevelPath);
        ResetWinding(_plateCurbPath);
        ResetWinding(_plateAsphaltPath);
        ResetWinding(_dirtPath);
        ResetWinding(_islandCurbPath);
        ResetWinding(_islandFillPath);

        void Collect(List<SurfacePoly> src, GraphicsPath path, float lift)
        {
            for (int i = 0; i < src.Count; i++)
            {
                var sp = src[i];
                AddClippedPolygon(path, sp.P, sp.H, lift);
            }
        }

        Collect(_bevelPolys, _bevelPath, 0.0f);
        Collect(_plateBevelPolys, _plateBevelPath, 0.0f);
        Collect(_curbPolys, _curbPath, 0.004f);
        Collect(_plateCurbPolys, _plateCurbPath, 0.004f);
        Collect(_asphaltPolys, _asphaltPath, 0.008f);
        Collect(_plateAsphaltPolys, _plateAsphaltPath, 0.008f);
        Collect(_dirtPolys, _dirtPath, 0.006f);
        Collect(_islandCurbPolys, _islandCurbPath, 0.012f);
        Collect(_islandFillPolys, _islandFillPath, 0.015f);

        void FillLayer(GraphicsPath path, Color targetColor)
        {
            if (path.PointCount < 3) return;
            _surfaceBrush.Color = Mix(Back, targetColor, blend);
            g.FillPath(_surfaceBrush, path);
        }

        FillLayer(_dirtPath, Colors.DirtAsphalt);
        FillLayer(_bevelPath, Colors.CurbBevel);
        FillLayer(_plateBevelPath, Colors.CurbBevel);
        FillLayer(_curbPath, Colors.Curb);
        FillLayer(_plateCurbPath, Colors.Curb);
        // Soft fading driveway/dead-end aprons drawn beneath the main asphalt so stubs melt cleanly into Back.
        for (int i = 0; i < _apronPolys.Count; i++)
        {
            var (ap, alpha) = _apronPolys[i];
            _markingPath.Reset();
            _markingPath.FillMode = FillMode.Winding;
            AddClippedPolygon(_markingPath, ap.P, ap.H, 0.005f);
            if (_markingPath.PointCount >= 3)
            {
                _surfaceBrush.Color = Mix(Back, ap.IsDirt ? Colors.DirtAsphalt : Colors.Asphalt, blend * alpha);
                g.FillPath(_surfaceBrush, _markingPath);
            }
        }
        FillLayer(_asphaltPath, Colors.Asphalt);
        FillLayer(_plateAsphaltPath, Colors.Asphalt);
        FillLayer(_islandCurbPath, Colors.Curb);
        if (_islandFillPath.PointCount >= 3)
        {
            _surfaceBrush.Color = Back;
            g.FillPath(_surfaceBrush, _islandFillPath);
        }
    }

    /// <summary>Draws stop bars and lane-direction arrows on intersection approaches, scaled by the active surface blend.</summary>
    private void DrawIntersectionMarkings(Graphics g)
    {
        float blend = SurfaceStrengthFor();
        if (blend < 0.02f) return;
        var baseAsphalt = Mix(Back, Colors.Asphalt, blend);

        // 1. Stop bars (crisp 0.44 m painted transverse bar across signalized approach lanes).
        for (int i = 0; i < _stopBars.Count; i++)
        {
            var bar = _stopBars[i];
            var mid = (bar.Left + bar.Right) * 0.5f;
            var cm = ToCamera(ToTruck(mid, bar.Height + 0.025f));
            if (cm.Z < Near || cm.Z > Far) continue;
            float vis = Visibility(cm.Z) * blend;
            if (vis < 0.04f) continue;

            var span = bar.Right - bar.Left;
            float spanLen = span.Length();
            if (spanLen < 0.5f) continue;
            var along = new Vector2(span.Y, -span.X) / spanLen * 0.22f; // half-thickness along travel direction
            _stopQuadPts[0] = bar.Left - along;
            _stopQuadPts[1] = bar.Right - along;
            _stopQuadPts[2] = bar.Right + along;
            _stopQuadPts[3] = bar.Left + along;
            _stopQuadHs[0] = _stopQuadHs[1] = _stopQuadHs[2] = _stopQuadHs[3] = bar.Height;

            _markingPath.Reset();
            _markingPath.FillMode = FillMode.Winding;
            AddClippedPolygon(_markingPath, _stopQuadPts, _stopQuadHs, 0.024f);
            if (_markingPath.PointCount >= 3)
            {
                _surfaceBrush.Color = Mix(baseAsphalt, Colors.StopBar, vis);
                g.FillPath(_surfaceBrush, _markingPath);
            }
        }

        // 2. Lane turn arrows painted on the approach asphalt.
        for (int i = 0; i < _turnArrows.Count; i++)
        {
            var arrow = _turnArrows[i];
            var cm = ToCamera(ToTruck(arrow.Position, arrow.Height + 0.022f));
            if (cm.Z < Near + 1f || cm.Z > Far * 0.85f) continue;
            float vis = Visibility(cm.Z) * blend;
            if (vis < 0.05f) continue;
            DrawTurnArrow(g, arrow, Mix(baseAsphalt, Colors.Arrow, vis));
        }
    }

    private void DrawTurnArrow(Graphics g, in LaneArrow arrow, Color color)
    {
        var fwd = arrow.Direction;
        var right = new Vector2(-fwd.Y, fwd.X);
        var center = arrow.Position;
        float h = arrow.Height;
        var dirs = arrow.Directions;

        _markingPath.Reset();
        _markingPath.FillMode = FillMode.Winding;
        void AddLocalPoly(ReadOnlySpan<(float X, float Y)> local)
        {
            for (int k = 0; k < local.Length; k++)
            {
                _arrowPts[k] = center + right * local[k].X + fwd * local[k].Y;
                _arrowHs[k] = h;
            }
            AddClippedPolygon(_markingPath, _arrowPts.AsSpan(0, local.Length), _arrowHs.AsSpan(0, local.Length), 0.022f);
        }

        bool straight = (dirs & TurnDirections.Straight) != 0;
        bool left = (dirs & TurnDirections.Left) != 0;
        bool rightTurn = (dirs & TurnDirections.Right) != 0;

        // Shared vertical stem (slightly offset sideways when combined with a single side branch for classic European road-arrow balance).
        float stemX = straight ? (left && !rightTurn ? 0.14f : rightTurn && !left ? -0.14f : 0f)
            : (left && !rightTurn ? 0.22f : rightTurn && !left ? -0.22f : 0f);
        const float sw = 0.17f;

        if (straight)
        {
            // Straight shaft + crisp arrowhead
            AddLocalPoly([
                (stemX - sw, -1.65f), (stemX + sw, -1.65f), (stemX + sw, 0.70f),
                (stemX + 0.56f, 0.58f), (stemX, 1.80f), (stemX - 0.56f, 0.58f), (stemX - sw, 0.70f),
            ]);
        }
        else
        {
            // Base trunk for pure turn or L+R fork
            AddLocalPoly([
                (stemX - sw, -1.65f), (stemX + sw, -1.65f), (stemX + sw, 0.15f), (stemX - sw, 0.15f),
            ]);
        }

        void AddSideBranch(float sign)
        {
            // Beefier angled elbow matching the vertical shaft width for crisp readability at a glance.
            float y0 = straight ? -0.26f : -0.08f;
            float y1 = straight ? 0.44f : 0.64f;
            float xTip = stemX + sign * 1.12f;
            float xNeck = stemX + sign * 0.56f;
            AddLocalPoly([
                (stemX - sign * 0.06f, y0 - 0.18f),
                (stemX - sign * 0.06f, y0 + 0.22f),
                (xNeck, y1 + 0.16f),
                (xNeck - sign * 0.06f, y1 + 0.48f),
                (xTip, y1 + 0.02f),
                (xNeck + sign * 0.04f, y1 - 0.52f),
                (xNeck, y1 - 0.20f),
            ]);
        }

        if (left) AddSideBranch(-1f);
        if (rightTurn) AddSideBranch(1f);

        if (_markingPath.PointCount >= 3)
        {
            _surfaceBrush.Color = color;
            g.FillPath(_surfaceBrush, _markingPath);
        }
    }

    /// <summary>
    /// Soft Tesla-FSD horizon mist blending distant road surfaces and curbs seamlessly into the background color.
    /// Cached and rebuilt only when viewport size, camera setup, theme, or quantized blend changes.
    /// </summary>
    private void DrawHorizonFog(Graphics g, int width, int height)
    {
        float blend = SurfaceStrengthFor();
        if (blend < 0.01f || width <= 0 || height <= 0) return;
        float qBlend = MathF.Round(blend * 24f) / 24f;
        if (qBlend < 0.01f) return;

        float yHorizon = _cy - _focal * (_sin / MathF.Max(_cos, 0.05f));
        var cNearFade = ToCamera(new Vector3(0, 72f - _camera.Back, 0));
        float yFadeEnd = cNearFade.Z > Near ? Project(cNearFade).Y : height * 0.35f;
        float fogBottom = Math.Clamp(yFadeEnd, MathF.Max(height * 0.12f, yHorizon + 30f), height * 0.58f);
        float horizonPos = Math.Clamp(yHorizon / MathF.Max(fogBottom, 1f), 0.05f, 0.72f);

        bool dirty = _fogBrush == null || _fogW != width || _fogH != height
            || MathF.Abs(_fogCy - _cy) > 0.5f || MathF.Abs(_fogFocal - _focal) > 0.5f
            || MathF.Abs(_fogPitch - _camera.PitchDegrees) > 0.05f
            || MathF.Abs(_fogAlpha - qBlend) > 0.001f || _fogBack != Back;

        if (dirty)
        {
            _fogBrush?.Dispose();
            int aMax = (int)Math.Clamp(qBlend * 255f, 0, 255);
            int aMid = (int)Math.Clamp(qBlend * 165f, 0, 255);
            int aSoft = (int)Math.Clamp(qBlend * 48f, 0, 255);
            _fogBrush = new LinearGradientBrush(new PointF(0, -1f), new PointF(0, fogBottom + 1f), Back, Color.Transparent)
            {
                WrapMode = WrapMode.TileFlipXY,
                InterpolationColors = new ColorBlend
                {
                    Colors =
                    [
                        Color.FromArgb(aMax, Back),
                        Color.FromArgb(aMax, Back),
                        Color.FromArgb(aMid, Back),
                        Color.FromArgb(aSoft, Back),
                        Color.FromArgb(0, Back),
                    ],
                    Positions =
                    [
                        0f,
                        horizonPos,
                        horizonPos + (1f - horizonPos) * 0.38f,
                        horizonPos + (1f - horizonPos) * 0.74f,
                        1f,
                    ],
                },
            };
            _fogW = width; _fogH = height; _fogCy = _cy; _fogFocal = _focal;
            _fogPitch = _camera.PitchDegrees; _fogAlpha = qBlend; _fogBack = Back;
        }

        g.FillRectangle(_fogBrush!, 0, 0, width, fogBottom);
    }
}
