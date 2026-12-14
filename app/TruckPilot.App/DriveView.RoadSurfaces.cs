using System.Drawing;
using System.Drawing.Drawing2D;
using System.Numerics;
using TruckPilot.Map;
using TruckPilot.Map.Defs;
using Sectors = TruckPilot.Map.Sectors;

namespace TruckPilot.App;

internal sealed partial class DriveView
{
    /// <summary>Optional fixed surface mode override for --snapshot previews.</summary>
    public RoadSurfaceMode? OverrideRoadSurfaceMode;

    /// <summary>Optional fixed surface blend (0..1) for --snapshot previews of highway/city transitions.</summary>
    public float? OverrideSurfaceBlend;

    private const float AsphaltGutter = 0.20f;
    private const float CurbRimWidth = 0.12f;
    private const float CurbGlowWidth = 0.36f;
    private const float CurbHeight = 0.22f;
    private const float IslandHeight = 0.22f;
    private const float EndOverlap = 0.35f;
    private const float MaxCompactMedianGap = 6.5f;

    /// <summary>One world-space polygon for a road carriageway, prefab curve ribbon, junction plate, or apron.</summary>
    private sealed class SurfacePoly
    {
        public required Vector2[] P;
        public required float[] H;
        public Vector2 Min, Max;
        public bool IsDirt;
    }

    /// <summary>A soft fading driveway/dead-end apron segment melting smoothly from asphalt into the sidewalk plateau.</summary>
    private readonly record struct DrivewayApron(Vector2 NearLeft, Vector2 NearRight, Vector2 FarLeft, Vector2 FarRight, float Height, bool IsDirt);

    /// <summary>One exposed vertical curb wall + rim segment along a lot cutout boundary that genuinely faces drivable asphalt.</summary>
    private readonly record struct IslandWallSpan(Vector2 A, float Ha, Vector2 B, float Hb, Vector2 OutN);

    /// <summary>
    /// A raised 3D island (divided-road median, rounded median nose, roundabout center island, or lot cutout) with
    /// optional open-edge skipping or clipped asphalt-facing wall spans so abutting shapes fuse with zero interior seams.
    /// </summary>
    private sealed class IslandPoly
    {
        public required Vector2[] P;
        public required float[] H;
        public Vector2 Min, Max;
        /// <summary>When true, edge i -> (i+1)%n is an interior joint (no vertical wall or rim highlight drawn).</summary>
        public bool[]? OpenEdges;
        /// <summary>True for parking-lot grass/building cutouts merged seamlessly into the elevated sidewalk plateau.</summary>
        public bool IsCutout;
        /// <summary>For <see cref="IsCutout"/> islands: exact wall/rim spans facing drivable asphalt.</summary>
        public IslandWallSpan[]? CustomWalls;
    }

    private readonly List<SurfacePoly> _yardPolys = new();

    private sealed class LotSurfaceCache
    {
        public SurfacePoly? CurbGlow;
        public SurfacePoly? CurbRim;
        public SurfacePoly? Asphalt;
        public IslandPoly? CutoutIsland;
    }

    private sealed class PrefabSurfaceCache
    {
        public required List<SurfacePoly> CurbGlow;
        public required List<SurfacePoly> CurbRim;
        public required List<SurfacePoly> Asphalt;
        public SurfacePoly? PlateCurbGlow;
        public SurfacePoly? PlateCurbRim;
        public SurfacePoly? PlateAsphalt;
        public required List<DrivewayApron> Aprons;
        public required List<IslandPoly> Islands;
    }

    private readonly Dictionary<Sectors.PrefabItem, PrefabSurfaceCache> _prefabSurfaces = new(ReferenceEqualityComparer.Instance);
    private readonly Dictionary<PaveArea, LotSurfaceCache> _lotSurfaces = new(ReferenceEqualityComparer.Instance);
    private List<SurfacePoly> _curbGlowPolys = new();
    private List<SurfacePoly> _curbRimPolys = new();
    private List<SurfacePoly> _asphaltPolys = new();
    private List<SurfacePoly> _plateCurbGlowPolys = new();
    private List<SurfacePoly> _plateCurbRimPolys = new();
    private List<SurfacePoly> _plateAsphaltPolys = new();
    private List<DrivewayApron> _aprons = new();
    private List<SurfacePoly> _dirtPolys = new();
    private List<IslandPoly> _islandPolys = new();
    private List<StopBar> _stopBars = new();
    private List<LaneArrow> _turnArrows = new();

    private float _surfaceBlend;
    private bool _surfaceInit;
    private bool _lastKnownHighway;
    private float _noLaneSeconds;
    private bool _cachedOffHighway;
    private RoadSurfaceMode _cachedSurfaceMode;

    // Reusable GDI+ paths, brushes and projection scratch buffers (disposed in Dispose()).
    private readonly GraphicsPath _curbPath = new(FillMode.Winding);
    private readonly GraphicsPath _plateCurbPath = new(FillMode.Winding);
    private readonly GraphicsPath _asphaltTopPath = new(FillMode.Winding);
    private readonly GraphicsPath _asphaltPath = new(FillMode.Winding);
    private readonly GraphicsPath _plateAsphaltPath = new(FillMode.Winding);
    private readonly GraphicsPath _dirtPath = new(FillMode.Winding);
    private readonly GraphicsPath _islandShadowPath = new(FillMode.Winding);
    private readonly GraphicsPath _islandTopPath = new(FillMode.Winding);
    private readonly GraphicsPath _markingPath = new(FillMode.Winding);
    private readonly SolidBrush _surfaceBrush = new(Color.Gray);
    private readonly Pen _islandRimPen = new(Color.Gray, 1f) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };

    private Bitmap? _overlayBmp;
    private int[] _fogRow = [], _fogX = [];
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
    private readonly Vector3[] _wallCam = new Vector3[4];

    private void DisposeRoadSurfaces()
    {
        _curbPath.Dispose();
        _plateCurbPath.Dispose();
        _asphaltTopPath.Dispose();
        _asphaltPath.Dispose();
        _plateAsphaltPath.Dispose();
        _dirtPath.Dispose();
        _islandShadowPath.Dispose();
        _islandTopPath.Dispose();
        _markingPath.Dispose();
        _surfaceBrush.Dispose();
        _islandRimPen.Dispose();
        _overlayBmp?.Dispose();
        _overlayBmp = null;
    }

    private RoadSurfaceMode EffectiveSurfaceMode() => OverrideRoadSurfaceMode ?? Settings.Current.RoadSurfaces;

    /// <summary>
    /// True when the truck is on a city/local road (off-highway). Relies on <see cref="DriveState.OnHighway"/> across
    /// motorway prefabs so passing an exit ramp never flickers city surfaces on, while still catching city boulevards
    /// whose template defaults to expressway lanes (e.g. Berlin's <c>ger7</c>). Debounces brief lane dropouts on motorways.
    /// </summary>
    private bool IsOffHighwayForSurfaces(DriveState s)
    {
        if (s.Lane.HasLane) return !s.OnHighway;
        return !_lastKnownHighway || _noLaneSeconds >= 1.2f || Instant || map.IsInsideLot(s.Position, s.Height, margin: 2f);
    }

    private void UpdateSurfaceBlend(DriveState s, float wallDt)
    {
        if (s.Lane.HasLane)
        {
            _lastKnownHighway = s.OnHighway;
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

    private static IslandPoly MakeIsland(Vector2[] pts, float[] hs, bool[]? openEdges = null)
    {
        // Distant map coordinates lose small islands when products are rounded to float.
        double area2 = 0;
        for (int i = 0, j = pts.Length - 1; i < pts.Length; j = i++)
            area2 += (double)pts[j].X * pts[i].Y - (double)pts[i].X * pts[j].Y;
        if (area2 < 0f)
        {
            Array.Reverse(pts);
            Array.Reverse(hs);
            if (openEdges != null)
            {
                var rev = new bool[openEdges.Length];
                int n = openEdges.Length;
                for (int i = 0; i < n; i++) rev[(n - 2 - i + n) % n] = openEdges[i];
                openEdges = rev;
            }
        }
        var min = new Vector2(float.MaxValue);
        var max = new Vector2(float.MinValue);
        for (int i = 0; i < pts.Length; i++) { min = Vector2.Min(min, pts[i]); max = Vector2.Max(max, pts[i]); }
        return new IslandPoly { P = pts, H = hs, Min = min, Max = max, OpenEdges = openEdges };
    }

    private static (Vector2[] Pts, float[] Hs)? CleanClosedPolygon(Vector2[] srcPts, float[] srcHs)
    {
        if (srcPts.Length < 3) return null;
        var pts = new List<Vector2>(srcPts.Length);
        var hs = new List<float>(srcPts.Length);
        for (int i = 0; i < srcPts.Length; i++)
        {
            if (pts.Count > 0 && Vector2.DistanceSquared(pts[^1], srcPts[i]) < 0.15f * 0.15f) continue;
            pts.Add(srcPts[i]);
            hs.Add(srcHs[i]);
        }
        while (pts.Count > 2 && Vector2.DistanceSquared(pts[0], pts[^1]) < 0.15f * 0.15f)
        {
            pts.RemoveAt(pts.Count - 1);
            hs.RemoveAt(hs.Count - 1);
        }
        if (pts.Count < 3) return null;

        // Distant map coordinates lose small islands when products are rounded to float.
        double area2 = 0;
        for (int i = 0, j = pts.Count - 1; i < pts.Count; j = i++)
            area2 += (double)pts[j].X * pts[i].Y - (double)pts[i].X * pts[j].Y;
        if (Math.Abs(area2) < 0.5) return null;
        if (area2 < 0f) { pts.Reverse(); hs.Reverse(); }
        return (pts.ToArray(), hs.ToArray());
    }

    /// <summary>
    /// Expands a canonical CCW (<c>area2 &gt; 0</c>) closed polygon outward by <paramref name="extra"/> meters with
    /// miter clamping so parking lots get crisp uniform 3D curbs without spiking at acute corners.
    /// </summary>
    private static SurfacePoly OffsetClosedPolygon(Vector2[] pts, float[] hs, float extra, bool isDirt)
    {
        int n = pts.Length;
        if (MathF.Abs(extra) < 1e-4f) return MakePoly(pts, hs, isDirt);
        var outPts = new Vector2[n];
        for (int i = 0; i < n; i++)
        {
            var prev = pts[(i - 1 + n) % n];
            var curr = pts[i];
            var next = pts[(i + 1) % n];
            var e0 = curr - prev;
            var e1 = next - curr;
            float l0 = e0.Length(), l1 = e1.Length();
            if (l0 < 1e-4f || l1 < 1e-4f) { outPts[i] = curr; continue; }
            var n0 = new Vector2(e0.Y, -e0.X) / l0;
            var n1 = new Vector2(e1.Y, -e1.X) / l1;
            var b = n0 + n1;
            float bLen = b.Length();
            float denom = Vector2.Dot(b, n1);
            if (bLen > 1e-3f && denom > 0.2f)
            {
                float scale = MathF.Min(extra / denom, extra * 2.2f / bLen);
                outPts[i] = curr + b * scale;
            }
            else
            {
                outPts[i] = curr + n1 * extra;
            }
        }
        return MakePoly(outPts, hs, isDirt);
    }

    private LotSurfaceCache BuildLotSurfaceCache(PaveArea area)
    {
        if (CleanClosedPolygon(area.Points, area.Heights) is not { } clean)
            return new LotSurfaceCache();

        if (area.Kind == MapAreaKind.Lot)
        {
            const float lotOverlap = 0.04f;
            var asphalt = OffsetClosedPolygon(clean.Pts, clean.Hs, lotOverlap, area.IsUnpaved);
            SurfacePoly? rim = null, glow = null;
            if (!area.IsUnpaved && (area.Prefab == null || map.VisualOf(area.Prefab) != null))
            {
                rim = OffsetClosedPolygon(clean.Pts, clean.Hs, lotOverlap + CurbRimWidth, false);
                glow = OffsetClosedPolygon(clean.Pts, clean.Hs, lotOverlap + CurbGlowWidth * 0.72f, false);
            }
            return new LotSurfaceCache { Asphalt = asphalt, CurbRim = rim, CurbGlow = glow };
        }

        return new LotSurfaceCache { CutoutIsland = BuildCutoutIsland(area, clean.Pts, clean.Hs) };
    }

    /// <summary>
    /// Builds and caches one unified raised sidewalk cutout from a parking-lot grass or building footprint using
    /// map-local neighbours (independent of the moving corridor so walls never flicker and work runs once per lot):
    /// measures exact setback to the lot edge on outer perimeter sides so the lot's outer curb rim is buried without
    /// spilling onto adjacent streets, and emits 3D curb walls/rims ONLY along sub-segments facing drivable asphalt.
    /// </summary>
    private IslandPoly? BuildCutoutIsland(PaveArea area, Vector2[] pts, float[] hs)
    {
        int n = pts.Length;
        if (n < 3) return null;

        var aMid = (area.Min + area.Max) * 0.5f;
        float queryR = Vector2.Distance(area.Min, area.Max) * 0.5f + 3f;
        var localLots = new List<PaveArea>();
        var localCutouts = new List<PaveArea>();

        foreach (var other in map.AreasNear(aMid.X, aMid.Y, queryR))
        {
            if (other.MaxHeight < area.MinHeight - 5.5f || other.MinHeight > area.MaxHeight + 5.5f) continue;
            if (other.Kind == MapAreaKind.Lot)
            {
                if (other.Max.X < area.Min.X - 2.0f || other.Min.X > area.Max.X + 2.0f
                    || other.Max.Y < area.Min.Y - 2.0f || other.Min.Y > area.Max.Y + 2.0f) continue;
                localLots.Add(other);
            }
            else if (!ReferenceEquals(other, area))
            {
                if (other.Max.X < area.Min.X - 1.0f || other.Min.X > area.Max.X + 1.0f
                    || other.Max.Y < area.Min.Y - 1.0f || other.Min.Y > area.Max.Y + 1.0f) continue;
                localCutouts.Add(other);
            }
        }
        if (localLots.Count == 0) return null;

        static bool InAny(List<PaveArea> list, Vector2 p, float h)
        {
            for (int i = 0; i < list.Count; i++)
            {
                var a = list[i];
                if (p.X < a.Min.X || p.X > a.Max.X || p.Y < a.Min.Y || p.Y > a.Max.Y) continue;
                if (h < a.MinHeight - 5.5f || h > a.MaxHeight + 5.5f) continue;
                if (PointInPoly2D(p, a.Points)) return true;
            }
            return false;
        }

        const float rimCoverMargin = 0.44f; // covers lotOverlap + CurbRimWidth + CurbGlowWidth*0.72
        var edgeNormals = new Vector2[n];
        var edgeTangents = new Vector2[n];
        var edgeLens = new float[n];
        var edgeCover = new float[n];
        var walls = new List<IslandWallSpan>(16);

        for (int e = 0; e < n; e++)
        {
            int next = (e + 1) % n;
            var a = pts[e];
            var b = pts[next];
            float ha = hs[e], hb = hs[next];
            var edge = b - a;
            float len = edge.Length();
            edgeLens[e] = len;
            if (len < 1e-3f) continue;
            var tang = edge / len;
            var outN = new Vector2(tang.Y, -tang.X);
            edgeTangents[e] = tang;
            edgeNormals[e] = outN;

            int steps = Math.Clamp((int)MathF.Ceiling(len / 0.8f), 1, 80);
            int segStart = -1;
            bool anyDrivable = false, anyOnLot = false, anyNearInLot = false, anyFarInLot = false;
            float maxSetback = 0f;

            for (int s = 0; s < steps; s++)
            {
                float tMid = (s + 0.5f) / steps;
                var mid = a + edge * tMid;
                float hMid = ha + (hb - ha) * tMid;
                bool insideLotAtEdge = InAny(localLots, mid - outN * 0.15f, hMid);
                if (insideLotAtEdge) anyOnLot = true;
                var probeNear = mid + outN * 0.35f;
                var probeFar = mid + outN * 1.40f;
                bool nearInLot = InAny(localLots, probeNear, hMid);
                bool farInLot = InAny(localLots, probeFar, hMid);
                if (nearInLot) anyNearInLot = true;
                if (farInLot) anyFarInLot = true;

                bool drivable = nearInLot && farInLot && !InAny(localCutouts, probeNear, hMid);
                if (drivable)
                {
                    anyDrivable = true;
                    if (segStart < 0) segStart = s;
                }
                else
                {
                    if (nearInLot && !farInLot)
                    {
                        // Measure actual distance to the lot boundary (0.35..1.40 m) so cover never spills past the lot.
                        float lo = 0.35f, hi = 1.40f;
                        for (int it = 0; it < 4; it++)
                        {
                            float m = (lo + hi) * 0.5f;
                            if (InAny(localLots, mid + outN * m, hMid)) lo = m; else hi = m;
                        }
                        if (lo > maxSetback) maxSetback = lo;
                    }
                    if (segStart >= 0)
                    {
                        float t0 = segStart / (float)steps, t1 = s / (float)steps;
                        walls.Add(new IslandWallSpan(a + edge * t0, ha + (hb - ha) * t0, a + edge * t1, ha + (hb - ha) * t1, outN));
                        segStart = -1;
                    }
                }
            }
            if (segStart >= 0)
            {
                float t0 = segStart / (float)steps;
                walls.Add(new IslandWallSpan(a + edge * t0, ha + (hb - ha) * t0, b, hb, outN));
            }

            // Only apply outer rim cover to edges that actually lie on or inset inside a lot boundary (never street-side edges outside all lots).
            if (!anyDrivable && !anyFarInLot && (anyOnLot || anyNearInLot))
                edgeCover[e] = maxSetback + rimCoverMargin;
        }

        // Clamp per-edge cover to half of its shorter adjacent edge so small architectural jogs never self-intersect.
        for (int e = 0; e < n; e++)
        {
            if (edgeCover[e] <= 0f) continue;
            float minAdj = MathF.Min(edgeLens[(e - 1 + n) % n], edgeLens[(e + 1) % n]);
            if (minAdj > 1e-3f) edgeCover[e] = MathF.Min(edgeCover[e], minAdj * 0.5f);
        }

        var capPts = new Vector2[n];
        for (int i = 0; i < n; i++)
        {
            int prevE = (i - 1 + n) % n;
            float c0 = edgeCover[prevE];
            float c1 = edgeCover[i];
            if (c0 > 0f && c1 > 0f)
            {
                // Exact intersection of two offset lines dot(x, n0) = c0 and dot(x, n1) = c1.
                var n0 = edgeNormals[prevE];
                var n1 = edgeNormals[i];
                float det = n0.X * n1.Y - n0.Y * n1.X;
                float maxC = MathF.Max(c0, c1);
                if (MathF.Abs(det) > 0.2f)
                {
                    var off = new Vector2((c0 * n1.Y - n0.Y * c1) / det, (n0.X * c1 - c0 * n1.X) / det);
                    float offLen = off.Length();
                    if (offLen > maxC * 2.2f) off *= (maxC * 2.2f) / offLen;
                    capPts[i] = pts[i] + off;
                }
                else
                {
                    capPts[i] = pts[i] + n1 * maxC;
                }
            }
            else if (c0 > 0f)
            {
                // Slide along curr edge's line (works for both convex and reflex corners without leaving a wedge gap).
                var slide = -edgeTangents[i];
                float d = Vector2.Dot(slide, edgeNormals[prevE]);
                capPts[i] = MathF.Abs(d) > 0.25f ? pts[i] + slide * Math.Clamp(c0 / d, -c0 * 2.0f, c0 * 2.0f) : pts[i];
            }
            else if (c1 > 0f)
            {
                var slide = edgeTangents[prevE];
                float d = Vector2.Dot(slide, edgeNormals[i]);
                capPts[i] = MathF.Abs(d) > 0.25f ? pts[i] + slide * Math.Clamp(c1 / d, -c1 * 2.0f, c1 * 2.0f) : pts[i];
            }
            else
            {
                capPts[i] = pts[i];
            }
        }

        var min = new Vector2(float.MaxValue);
        var max = new Vector2(float.MinValue);
        for (int i = 0; i < n; i++) { min = Vector2.Min(min, capPts[i]); max = Vector2.Max(max, capPts[i]); }
        return new IslandPoly
        {
            P = capPts, H = hs, Min = min, Max = max,
            IsCutout = true, CustomWalls = walls.ToArray(),
        };
    }

    /// <summary>Bridges a street driveway mouth seamlessly into an adjacent paved parking lot with asphalt and side curbs.</summary>
    private static void AddDrivewayBridge(
        in DrivewayApron apron, Vector2 outDir,
        List<SurfacePoly> curbGlow, List<SurfacePoly> curbRim,
        List<SurfacePoly> asphalt, List<SurfacePoly> dirt)
    {
        var span = apron.NearRight - apron.NearLeft;
        float spanLen = span.Length();
        if (spanLen < 1e-3f) return;
        var right = span / spanLen;
        var farL = apron.NearLeft + outDir * 2.2f;
        var farR = apron.NearRight + outDir * 2.2f;
        var hs = new[] { apron.Height, apron.Height, apron.Height, apron.Height };
        var basePoly = MakePoly([apron.NearLeft, farL, farR, apron.NearRight], hs, apron.IsDirt);
        if (apron.IsDirt)
        {
            dirt.Add(basePoly);
            return;
        }
        asphalt.Add(basePoly);
        curbRim.Add(MakePoly([apron.NearLeft - right * CurbRimWidth, farL - right * CurbRimWidth, farR + right * CurbRimWidth, apron.NearRight + right * CurbRimWidth], hs, false));
        curbGlow.Add(MakePoly([apron.NearLeft - right * CurbGlowWidth, farL - right * CurbGlowWidth, farR + right * CurbGlowWidth, apron.NearRight + right * CurbGlowWidth], hs, false));
    }

    /// <summary>
    /// Builds closed world-space road polygons and explicit 3D raised median islands for compact divided roads
    /// (gap 0.55..6.5 m). Wide dividers (> 6.5 m) split into separate carriageways.
    /// </summary>
    private static void AddRoadSurfacePolys(
        RoadShape road,
        List<int> ordered,
        float[] weights,
        List<SurfacePoly> curbGlow,
        List<SurfacePoly> curbRim,
        List<SurfacePoly> asphalt,
        List<SurfacePoly> dirt,
        List<IslandPoly> islands)
    {
        int nPts = road.Points.Length;
        if (nPts < 2 || ordered.Count == 0) return;

        int gStart = 0;
        while (gStart < ordered.Count)
        {
            int gEnd = gStart;
            while (gEnd + 1 < ordered.Count)
            {
                int a = ordered[gEnd], b = ordered[gEnd + 1];
                float halfA = road.Slots[a].Width / 2f, halfB = road.Slots[b].Width / 2f;
                float gapEnd = road.Slots[b].Offset - road.Slots[a].Offset - halfA - halfB;
                float gapStart = road.StartOffset(b) - road.StartOffset(a) - halfA - halfB;
                if (gapEnd > MaxCompactMedianGap || gapStart > MaxCompactMedianGap) break;
                gEnd++;
            }

            int first = ordered[gStart], last = ordered[gEnd];
            bool isDirt = road.IsUnpaved;

            float sL = road.StartOffset(first) - road.Slots[first].Width / 2f;
            float eL = road.Slots[first].Offset - road.Slots[first].Width / 2f;
            float sR = road.StartOffset(last) + road.Slots[last].Width / 2f;
            float eR = road.Slots[last].Offset + road.Slots[last].Width / 2f;

            int i = 0;
            while (i < nPts - 1)
            {
                while (i < nPts - 1 && weights[i] <= 0.04f && weights[i + 1] <= 0.04f) i++;
                if (i >= nPts - 1) break;
                int runStart = Math.Max(0, i - 1);
                while (i < nPts - 1 && (weights[i] > 0.04f || weights[i + 1] > 0.04f)) i++;
                int runEnd = Math.Min(nPts - 1, i);
                if (runEnd - runStart < 1) continue;

                void Emit(List<SurfacePoly> dest, float extra, bool dirtFlag)
                {
                    if (BuildRoadSliceRibbon(road, runStart, runEnd, sL - extra, eL - extra, sR + extra, eR + extra, dirtFlag) is { } poly)
                        dest.Add(poly);
                }

                if (isDirt)
                {
                    Emit(dirt, AsphaltGutter, true);
                }
                else
                {
                    Emit(curbGlow, AsphaltGutter + CurbGlowWidth, false);
                    Emit(curbRim, AsphaltGutter + CurbRimWidth, false);
                    Emit(asphalt, AsphaltGutter, false);

                    for (int m = gStart; m < gEnd; m++)
                    {
                        int a = ordered[m], b = ordered[m + 1];
                        float halfA = road.Slots[a].Width / 2f, halfB = road.Slots[b].Width / 2f;
                        float msL = road.StartOffset(a) + halfA, msR = road.StartOffset(b) - halfB;
                        float meL = road.Slots[a].Offset + halfA, meR = road.Slots[b].Offset - halfB;
                        float minGap = MathF.Min(msR - msL, meR - meL);
                        if (minGap < 0.55f) continue;
                        float inset = MathF.Min(0.22f, minGap * 0.18f);
                        if (BuildRoadMedianIsland(road, runStart, runEnd, msL + inset, meL + inset, msR - inset, meR - inset) is { } med)
                            islands.Add(med);
                    }
                }
            }

            gStart = gEnd + 1;
        }
    }

    /// <summary>True when a pair of adjacent road slots has a compact divided median that gets a raised 3D island.</summary>
    private static bool HasCompactMedianIsland(RoadShape road, int a, int b)
    {
        float halfA = road.Slots[a].Width / 2f, halfB = road.Slots[b].Width / 2f;
        float gapStart = road.StartOffset(b) - road.StartOffset(a) - halfA - halfB;
        float gapEnd = road.Slots[b].Offset - road.Slots[a].Offset - halfA - halfB;
        return MathF.Min(gapStart, gapEnd) >= 0.55f && MathF.Max(gapStart, gapEnd) <= MaxCompactMedianGap;
    }

    /// <summary>
    /// Closes any island edge previously marked open (for joining an abutting median or nose) when no neighboring
    /// island actually meets that edge (e.g. road ends at an uncurbed prefab or non-divided road).
    /// </summary>
    private static void CloseDanglingIslandEnds(List<IslandPoly> islands)
    {
        const float joinDist2 = 1.6f * 1.6f;
        for (int i = 0; i < islands.Count; i++)
        {
            var isl = islands[i];
            if (isl.OpenEdges == null) continue;
            var pts = isl.P;
            int n = pts.Length;
            bool[]? copy = null;
            for (int e = 0; e < n; e++)
            {
                if (!isl.OpenEdges[e]) continue;
                var mid = (pts[e] + pts[(e + 1) % n]) * 0.5f;
                bool joined = false;
                for (int j = 0; j < islands.Count && !joined; j++)
                {
                    if (j == i) continue;
                    var other = islands[j];
                    if (mid.X < other.Min.X - 1.6f || mid.X > other.Max.X + 1.6f
                        || mid.Y < other.Min.Y - 1.6f || mid.Y > other.Max.Y + 1.6f)
                        continue;
                    var opts = other.P;
                    for (int k = 0; k < opts.Length; k++)
                    {
                        if (Vector2.DistanceSquared(mid, opts[k]) <= joinDist2) { joined = true; break; }
                    }
                }
                if (!joined)
                {
                    copy ??= (bool[])isl.OpenEdges.Clone();
                    copy[e] = false;
                }
            }
            if (copy != null)
                islands[i] = new IslandPoly { P = isl.P, H = isl.H, Min = isl.Min, Max = isl.Max, OpenEdges = copy };
        }
    }

    private static bool PointInPoly2D(Vector2 p, Vector2[] poly)
    {
        bool inside = false;
        for (int i = 0, j = poly.Length - 1; i < poly.Length; j = i++)
        {
            var a = poly[i];
            var b = poly[j];
            if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y) + a.X)
                inside = !inside;
        }
        return inside;
    }

    private static IslandPoly? BuildRoadMedianIsland(
        RoadShape road, int i0, int i1,
        float startLeft, float endLeft, float startRight, float endRight)
    {
        int count = i1 - i0 + 1;
        if (count < 2) return null;
        int last = road.Points.Length - 1;
        int total = count * 2;
        var pts = new Vector2[total];
        var hs = new float[total];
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
            pts[total - 1 - k] = rPt;
            hs[total - 1 - k] = road.Heights[idx];
        }

        var open = new bool[total];
        open[count - 1] = i1 == last;
        open[total - 1] = i0 == 0;
        return MakeIsland(pts, hs, open);
    }

    /// <summary>Builds a 3D raised median nose polygon capped with a smooth 12-segment semicircular curb nose.</summary>
    private static IslandPoly? BuildMedianNoseIsland(in MedianNose nose)
    {
        var span = nose.BaseRight - nose.BaseLeft;
        float width = span.Length();
        float radius = width * 0.5f;
        if (radius < 0.18f) return null;
        var right = span / width;
        var mid = (nose.BaseLeft + nose.BaseRight) * 0.5f;
        float straightLen = MathF.Max(0.15f, nose.Reach - radius);

        const int arcSegs = 12;
        var pts = new List<Vector2>(arcSegs + 4);
        var hs = new List<float>(arcSegs + 4);

        pts.Add(nose.BaseLeft - nose.InDir * EndOverlap); hs.Add(nose.Height);
        pts.Add(nose.BaseLeft + nose.InDir * straightLen); hs.Add(nose.Height);

        var arcCenter = mid + nose.InDir * straightLen;
        for (int k = 1; k < arcSegs; k++)
        {
            float ang = k * MathF.PI / arcSegs;
            var q = arcCenter - right * (MathF.Cos(ang) * radius) + nose.InDir * (MathF.Sin(ang) * radius);
            pts.Add(q); hs.Add(nose.Height);
        }

        pts.Add(nose.BaseRight + nose.InDir * straightLen); hs.Add(nose.Height);
        pts.Add(nose.BaseRight - nose.InDir * EndOverlap); hs.Add(nose.Height);

        var open = new bool[pts.Count];
        open[pts.Count - 1] = true;
        return MakeIsland(pts.ToArray(), hs.ToArray(), open);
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

            pts.Add(aRight); hs.Add(a.Height);
            pts.Add(aLeft); hs.Add(a.Height);
            PrefabVisual.SampleCornerFillet(a, b, extra, EndOverlap, pts, hs, includeEndpoints: false);
        }

        if (pts.Count < 3) return null;
        return MakePoly(pts.ToArray(), hs.ToArray(), vis.IsUnpaved);
    }

    private static void AddDrivewayAprons(PrefabVisual vis, List<DrivewayApron> dest)
    {
        foreach (var arm in vis.Arms)
        {
            if (arm.Kind == ArmKind.Road) continue;
            var outDir = -arm.InDir;
            var right = new Vector2(-arm.InDir.Y, arm.InDir.X);
            float l = arm.LeftEdge - AsphaltGutter;
            float r = arm.RightEdge + AsphaltGutter;
            if (r - l < 1.5f) continue;

            var nearL = arm.Position - outDir * 0.45f + right * l;
            var nearR = arm.Position - outDir * 0.45f + right * r;
            var farL = arm.Position + outDir * 7.5f + right * (l + 0.35f);
            var farR = arm.Position + outDir * 7.5f + right * (r - 0.35f);
            dest.Add(new DrivewayApron(nearL, nearR, farL, farR, arm.Height, vis.IsUnpaved));
        }
    }

    private PrefabSurfaceCache BuildPrefabSurfaceCache(IReadOnlyList<Lane> prefabLanes, PrefabVisual? vis)
    {
        var curbGlow = new List<SurfacePoly>();
        var curbRim = new List<SurfacePoly>();
        var asphalt = new List<SurfacePoly>();
        var aprons = new List<DrivewayApron>();
        var islands = new List<IslandPoly>();
        bool isDepot = vis?.IsDepotOrYard ?? false;
        bool isRoundabout = vis?.IsRoundabout ?? false;
        bool isDirt = vis?.IsUnpaved ?? false;
        bool curbed = !isDirt && !isDepot;

        const float laneHalf = LaneLayout.LaneWidth / 2f;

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
                    if (BuildCurveRibbon(lane.Points, lane.Heights, laneHalf + AsphaltGutter + CurbGlowWidth, false) is { } cg)
                        curbGlow.Add(cg);
                    if (BuildCurveRibbon(lane.Points, lane.Heights, laneHalf + AsphaltGutter + CurbRimWidth, false) is { } cr)
                        curbRim.Add(cr);
                }
            }
        }

        SurfacePoly? plateA = null, plateCG = null, plateCR = null;
        if (useCompactPlate && vis != null)
        {
            plateA = BuildJunctionPlate(vis, AsphaltGutter);
            if (curbed)
            {
                plateCG = BuildJunctionPlate(vis, AsphaltGutter + CurbGlowWidth);
                plateCR = BuildJunctionPlate(vis, AsphaltGutter + CurbRimWidth);
            }
            AddDrivewayAprons(vis, aprons);
            if (curbed)
            {
                foreach (var nose in vis.MedianNoses)
                    if (BuildMedianNoseIsland(nose) is { } ni) islands.Add(ni);
            }
        }

        if (vis != null && isRoundabout && vis.IslandRing.Length >= 6)
        {
            var hs = new float[vis.IslandRing.Length];
            Array.Fill(hs, vis.IslandHeight);
            islands.Add(MakeIsland((Vector2[])vis.IslandRing.Clone(), hs));
        }

        return new PrefabSurfaceCache
        {
            CurbGlow = curbGlow,
            CurbRim = curbRim,
            Asphalt = asphalt,
            PlateCurbGlow = plateCG,
            PlateCurbRim = plateCR,
            PlateAsphalt = plateA,
            Aprons = aprons,
            Islands = islands,
        };
    }

    // ---- camera-space polygon clipping & projection ---------------------------------------------------------

    private void AddClippedPolygon(GraphicsPath path, ReadOnlySpan<Vector2> pts, ReadOnlySpan<float> hs, float lift)
    {
        int n = pts.Length;
        if (n < 3) return;
        _clipIn.Clear();
        float minZ = float.MaxValue, maxZ = float.MinValue;
        bool anyLeft = false, anyRight = false, anyAbove = false, anyBelow = false;

        for (int i = 0; i < n; i++)
        {
            var c = ToCamera(ToTruck(pts[i], hs[i] + lift));
            _clipIn.Add(c);
            if (c.Z < minZ) minZ = c.Z;
            if (c.Z > maxZ) maxZ = c.Z;
            float depth = MathF.Max(c.Z, Near);
            float bound = depth * (_cx + 3) / _focal;
            if (c.Y * _focal < (_cy + 3) * depth) anyBelow = true;
            if (-c.Y * _focal < (_screenBottom - _cy + 3) * depth) anyAbove = true;
            if (c.X > -bound) anyLeft = true;
            if (c.X < bound) anyRight = true;
        }
        if (maxZ < Near || minZ > Far + 25f || !anyLeft || !anyRight || !anyAbove || !anyBelow) return;

        AddClippedCameraPoly(path, _clipIn, minZ, maxZ);
    }

    private void AddClippedCameraPoly(GraphicsPath path, List<Vector3> src, float minZ, float maxZ)
    {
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

    private void DrawRoadSurfaces(Graphics g, int width, int height)
    {
        float blend = SurfaceStrengthFor();
        if (blend < 0.01f) return;

        static void ResetWinding(GraphicsPath p) { p.Reset(); p.FillMode = FillMode.Winding; }

        // 1. Uniform elevated sidewalk plateau across the ground plane (zero stair-step banding!).
        //    The smooth radial/horizon vignette drawn in DrawHorizonFog fades the outer/far edges into Back.
        _surfaceBrush.Color = Mix(Back, Colors.SidewalkTop, blend);
        g.FillRectangle(_surfaceBrush, 0, 0, width, height);

        void Collect(List<SurfacePoly> src, GraphicsPath path, float lift)
        {
            for (int i = 0; i < src.Count; i++)
                AddClippedPolygon(path, src[i].P, src[i].H, lift);
        }

        void FillLayer(GraphicsPath path, Color targetColor)
        {
            if (path.PointCount < 3) return;
            _surfaceBrush.Color = Mix(Back, targetColor, blend);
            g.FillPath(_surfaceBrush, path);
        }

        void FillSlice(List<SurfacePoly> roads, List<SurfacePoly> plates, float lift, Color color)
        {
            ResetWinding(_curbPath);
            ResetWinding(_plateCurbPath);
            Collect(roads, _curbPath, lift);
            Collect(plates, _plateCurbPath, lift);
            FillLayer(_curbPath, color);
            FillLayer(_plateCurbPath, color);
        }

        // A depot footprint describes the yard extent, not a surveyed curb
        // or a clear route. Leave its interior unmarked and draw roads over it.
        if (_yardPolys.Count > 0)
        {
            ResetWinding(_dirtPath);
            Collect(_yardPolys, _dirtPath, 0);
            FillLayer(_dirtPath, Colors.Asphalt);
        }

        // 2. Dirt/unpaved roads (flat, no curb).
        ResetWinding(_dirtPath);
        Collect(_dirtPolys, _dirtPath, 0.004f);
        FillLayer(_dirtPath, Colors.DirtAsphalt);

        // 3. True 3D raised curb rim & shaded vertical concrete riser dropping from sidewalk top (+0.22 m) to asphalt (0.00 m).
        //    Clipping the sunken riser & asphalt to the elevated cutout (_asphaltTopPath at +CurbHeight) ensures near-side
        //    curbs of cross streets properly occlude the sunken asphalt behind them instead of disappearing at distance.
        FillSlice(_curbGlowPolys, _plateCurbGlowPolys, CurbHeight, Mix(Colors.SidewalkTop, Colors.CurbTop, 0.28f));
        FillSlice(_curbRimPolys, _plateCurbRimPolys, CurbHeight, Colors.CurbTop);

        ResetWinding(_asphaltTopPath);
        Collect(_asphaltPolys, _asphaltTopPath, CurbHeight);
        Collect(_plateAsphaltPolys, _asphaltTopPath, CurbHeight);

        if (_asphaltTopPath.PointCount >= 3)
        {
            var clipState = g.Save();
            g.SetClip(_asphaltTopPath, CombineMode.Intersect);
            FillSlice(_asphaltPolys, _plateAsphaltPolys, CurbHeight * 0.50f, Colors.CurbWall);
            FillSlice(_asphaltPolys, _plateAsphaltPolys, 0.025f, Colors.CurbShadow);

            // 4. Main drivable road asphalt at z = 0.00 m (deep pitch black in Dark mode, crisp white in Light mode).
            ResetWinding(_asphaltPath);
            ResetWinding(_plateAsphaltPath);
            Collect(_asphaltPolys, _asphaltPath, 0.0f);
            Collect(_plateAsphaltPolys, _plateAsphaltPath, 0.0f);
            FillLayer(_asphaltPath, Colors.Asphalt);
            FillLayer(_plateAsphaltPath, Colors.Asphalt);
            g.Restore(clipState);
        }

        // 5. Smooth linear-gradient driveway/dead-end aprons melting seamlessly from asphalt into SidewalkTop.
        DrawDrivewayAprons(g, blend);

        // 6. True 3D extruded raised islands (divided boulevard medians with semicircular noses & roundabout islands).
        if (_islandPolys.Count > 0) DrawExtrudedIslands(g, blend);
    }

    private void DrawDrivewayAprons(Graphics g, float blend)
    {
        if (_aprons.Count == 0) return;
        var swCol = Mix(Back, Colors.SidewalkTop, blend);
        for (int i = 0; i < _aprons.Count; i++)
        {
            var ap = _aprons[i];
            var nearMid = (ap.NearLeft + ap.NearRight) * 0.5f;
            var farMid = (ap.FarLeft + ap.FarRight) * 0.5f;
            var cNear = ToCamera(ToTruck(nearMid, ap.Height + 0.004f));
            var cFar = ToCamera(ToTruck(farMid, ap.Height + 0.004f));
            if (MathF.Max(cNear.Z, cFar.Z) < Near || MathF.Min(cNear.Z, cFar.Z) > Far) continue;

            _stopQuadPts[0] = ap.NearLeft;
            _stopQuadPts[1] = ap.FarLeft;
            _stopQuadPts[2] = ap.FarRight;
            _stopQuadPts[3] = ap.NearRight;
            _stopQuadHs[0] = _stopQuadHs[1] = _stopQuadHs[2] = _stopQuadHs[3] = ap.Height;

            _markingPath.Reset();
            _markingPath.FillMode = FillMode.Winding;
            AddClippedPolygon(_markingPath, _stopQuadPts, _stopQuadHs, 0.004f);
            if (_markingPath.PointCount < 3) continue;

            if (!ProjectSegment(cNear, cFar, out var pNear, out var pFar)) continue;
            float dx = pFar.X - pNear.X, dy = pFar.Y - pNear.Y;
            float len = MathF.Sqrt(dx * dx + dy * dy);
            if (len < 2f) continue;

            // Project all clipped screen vertices onto the apron axis so perspective corners never extend past the
            // gradient endpoints and mirror back toward dark asphalt under WrapMode.TileFlipXY.
            float ux = dx / len, uy = dy / len;
            float minT = 0f, maxT = len;
            var polyPts = _markingPath.PathPoints;
            for (int k = 0; k < polyPts.Length; k++)
            {
                float t = (polyPts[k].X - pNear.X) * ux + (polyPts[k].Y - pNear.Y) * uy;
                if (t < minT) minT = t;
                if (t > maxT) maxT = t;
            }
            var gStart = new PointF(pNear.X + ux * (minT - 1f), pNear.Y + uy * (minT - 1f));
            var gEnd = new PointF(pNear.X + ux * (maxT + 1f), pNear.Y + uy * (maxT + 1f));

            var rdCol = Mix(Back, ap.IsDirt ? Colors.DirtAsphalt : Colors.Asphalt, blend);
            using var grad = new LinearGradientBrush(gStart, gEnd, rdCol, swCol)
            {
                WrapMode = WrapMode.TileFlipXY,
                InterpolationColors = new ColorBlend
                {
                    Colors = [rdCol, rdCol, swCol, swCol],
                    Positions = [0f, 0.08f, 0.78f, 1f],
                },
            };
            g.FillPath(grad, _markingPath);
        }
    }

    private void DrawExtrudedIslands(Graphics g, float blend)
    {
        static void ResetWinding(GraphicsPath p) { p.Reset(); p.FillMode = FillMode.Winding; }
        var baseAsphalt = Mix(Back, Colors.Asphalt, blend);

        // Ground AO shadow for standalone road medians & roundabout islands (lot cutouts fuse into the sidewalk plateau).
        ResetWinding(_islandShadowPath);
        for (int i = 0; i < _islandPolys.Count; i++)
            if (!_islandPolys[i].IsCutout)
                AddClippedPolygon(_islandShadowPath, _islandPolys[i].P, _islandPolys[i].H, 0.01f);
        if (_islandShadowPath.PointCount >= 3)
        {
            _surfaceBrush.Color = Mix(baseAsphalt, Colors.CurbShadow, 0.78f * blend);
            g.FillPath(_surfaceBrush, _islandShadowPath);
        }

        var camWorld = _pos - _fwd * _camera.Back;
        var lightWorld = Vector2.Normalize(-_right * 0.55f + _fwd * 0.83f);

        void DrawWall(Vector2 a, float ha, Vector2 b, float hb, Vector2 outN)
        {
            var mid = (a + b) * 0.5f;
            if (Vector2.Dot(outN, camWorld - mid) <= 0f) return;

            _wallCam[0] = ToCamera(ToTruck(a, ha + 0.005f));
            _wallCam[1] = ToCamera(ToTruck(b, hb + 0.005f));
            _wallCam[2] = ToCamera(ToTruck(b, hb + IslandHeight));
            _wallCam[3] = ToCamera(ToTruck(a, ha + IslandHeight));

            float minZ = MathF.Min(MathF.Min(_wallCam[0].Z, _wallCam[1].Z), MathF.Min(_wallCam[2].Z, _wallCam[3].Z));
            float maxZ = MathF.Max(MathF.Max(_wallCam[0].Z, _wallCam[1].Z), MathF.Max(_wallCam[2].Z, _wallCam[3].Z));
            if (maxZ < Near || minZ > Far) return;

            _clipIn.Clear();
            _clipIn.Add(_wallCam[0]); _clipIn.Add(_wallCam[1]); _clipIn.Add(_wallCam[2]); _clipIn.Add(_wallCam[3]);
            ResetWinding(_markingPath);
            AddClippedCameraPoly(_markingPath, _clipIn, minZ, maxZ);
            if (_markingPath.PointCount < 3) return;

            float lit = 0.5f + 0.5f * Vector2.Dot(outN, lightWorld);
            var wallCol = Mix(Colors.CurbWall, Colors.CurbTop, 0.12f + 0.34f * lit);
            _surfaceBrush.Color = Mix(baseAsphalt, wallCol, blend);
            g.FillPath(_surfaceBrush, _markingPath);
        }

        for (int i = 0; i < _islandPolys.Count; i++)
        {
            var isl = _islandPolys[i];
            if (isl.CustomWalls is { } spans)
            {
                for (int s = 0; s < spans.Length; s++)
                    DrawWall(spans[s].A, spans[s].Ha, spans[s].B, spans[s].Hb, spans[s].OutN);
                continue;
            }
            var pts = isl.P;
            var hs = isl.H;
            int n = pts.Length;
            if (n < 3) continue;
            for (int e = 0; e < n; e++)
            {
                if (isl.OpenEdges != null && isl.OpenEdges[e]) continue;
                int next = (e + 1) % n;
                var edge = pts[next] - pts[e];
                float len2 = edge.LengthSquared();
                if (len2 < 1e-4f) continue;
                DrawWall(pts[e], hs[e], pts[next], hs[next], new Vector2(edge.Y, -edge.X) / MathF.Sqrt(len2));
            }
        }

        // Unified elevated SidewalkTop plateau cap across all medians, roundabout islands, and lot cutouts.
        ResetWinding(_islandTopPath);
        for (int i = 0; i < _islandPolys.Count; i++)
            AddClippedPolygon(_islandTopPath, _islandPolys[i].P, _islandPolys[i].H, IslandHeight);
        if (_islandTopPath.PointCount >= 3)
        {
            _surfaceBrush.Color = Mix(baseAsphalt, Colors.SidewalkTop, blend);
            g.FillPath(_surfaceBrush, _islandTopPath);
        }

        void DrawRim(Vector2 a, float ha, Vector2 b, float hb)
        {
            var ca = ToCamera(ToTruck(a, ha + IslandHeight + 0.005f));
            var cb = ToCamera(ToTruck(b, hb + IslandHeight + 0.005f));
            float depth = (ca.Z + cb.Z) * 0.5f;
            float vis = Visibility(depth) * blend;
            if (MathF.Max(ca.Z, cb.Z) < Near || vis < 0.05f) return;
            if (!ProjectSegment(ca, cb, out var pa, out var pb)) return;
            _islandRimPen.Color = Mix(Colors.SidewalkTop, Colors.CurbTop, vis);
            _islandRimPen.Width = Math.Clamp(_focal * 0.11f / MathF.Max(depth, Near), 1.0f, 3.0f);
            g.DrawLine(_islandRimPen, pa, pb);
        }

        for (int i = 0; i < _islandPolys.Count; i++)
        {
            var isl = _islandPolys[i];
            if (isl.CustomWalls is { } spans)
            {
                for (int s = 0; s < spans.Length; s++)
                    DrawRim(spans[s].A, spans[s].Ha, spans[s].B, spans[s].Hb);
                continue;
            }
            var pts = isl.P;
            var hs = isl.H;
            int n = pts.Length;
            for (int e = 0; e < n; e++)
            {
                if (isl.OpenEdges != null && isl.OpenEdges[e]) continue;
                int next = (e + 1) % n;
                DrawRim(pts[e], hs[e], pts[next], hs[next]);
            }
        }
    }

    private void DrawIntersectionMarkings(Graphics g)
    {
        float blend = SurfaceStrengthFor();
        if (blend < 0.02f) return;
        var baseAsphalt = Mix(Back, Colors.Asphalt, blend);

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
            var along = new Vector2(span.Y, -span.X) / spanLen * 0.22f;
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

        float stemX = straight ? (left && !rightTurn ? 0.14f : rightTurn && !left ? -0.14f : 0f)
            : (left && !rightTurn ? 0.22f : rightTurn && !left ? -0.22f : 0f);
        const float sw = 0.17f;

        if (straight)
        {
            AddLocalPoly([
                (stemX - sw, -1.65f), (stemX + sw, -1.65f), (stemX + sw, 0.70f),
                (stemX + 0.56f, 0.58f), (stemX, 1.80f), (stemX - 0.56f, 0.58f), (stemX - sw, 0.70f),
            ]);
        }
        else
        {
            AddLocalPoly([
                (stemX - sw, -1.65f), (stemX + sw, -1.65f), (stemX + sw, 0.15f), (stemX - sw, 0.15f),
            ]);
        }

        void AddSideBranch(float sign)
        {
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
    /// Smooth Tesla-FSD elliptical spotlight vignette + horizon mist: keeps the truck, road, and nearby rounded
    /// sidewalk blocks crisp and illuminated while melting the distant horizon and far outer corners seamlessly
    /// into <see cref="Back"/> with zero stair-step banding.
    /// </summary>
    private void DrawHorizonFog(Graphics g, int width, int height)
    {
        float blend = SurfaceStrengthFor();
        if (blend < 0.01f || width <= 0 || height <= 0) return;
        float qBlend = MathF.Round(blend * 24f) / 24f;
        if (qBlend < 0.01f) return;

        float yHorizon = _cy - _focal * (_sin / MathF.Max(_cos, 0.05f));
        var cNearFade = ToCamera(new Vector3(0, 118f - _camera.Back, 0));
        float yFadeEnd = cNearFade.Z > Near ? Project(cNearFade).Y : height * 0.24f;
        float fogBottom = Math.Clamp(yFadeEnd, MathF.Min(height * 0.42f, MathF.Max(height * 0.12f, yHorizon + 32f)), height * 0.42f);
        float horizonPos = Math.Clamp((yHorizon + height * 0.056f) / MathF.Max(fogBottom, 1f), 0.06f, 0.82f);

        bool dirty = _overlayBmp == null || _fogW != width || _fogH != height
            || MathF.Abs(_fogCy - _cy) > 0.5f || MathF.Abs(_fogFocal - _focal) > 0.5f
            || MathF.Abs(_fogPitch - _camera.PitchDegrees) > 0.05f
            || MathF.Abs(_fogAlpha - qBlend) > 0.001f || _fogBack != Back;

        if (dirty)
        {
            // GDI+ radial gradients and scaled alpha blits stall the UI during
            // transitions. Cache a full-size premultiplied layer for a direct blit.
            const System.Drawing.Imaging.PixelFormat format = System.Drawing.Imaging.PixelFormat.Format32bppPArgb;
            if (_overlayBmp == null || _overlayBmp.Width != width || _overlayBmp.Height != height)
            {
                _overlayBmp?.Dispose();
                _overlayBmp = new Bitmap(width, height, format);
                _fogRow = new int[width];
                _fogX = new int[width];
                for (int x = 0; x < width; x++)
                {
                    float dx = ((x + 0.5f) / width - 0.5f) / 0.90f;
                    _fogX[x] = (int)(dx * dx * 4096);
                }
            }

            static float Smooth(float x)
            {
                x = Math.Clamp(x, 0, 1);
                return x * x * (3 - 2 * x);
            }

            Span<int> colors = stackalloc int[256];
            for (int a = 0; a < colors.Length; a++)
                colors[a] = (a << 24) | ((Back.R * a + 127) / 255 << 16) |
                    ((Back.G * a + 127) / 255 << 8) | (Back.B * a + 127) / 255;
            Span<int> radial = stackalloc int[4096];
            for (int i = 0; i < radial.Length; i++)
                radial[i] = (int)(255 * qBlend * Smooth((MathF.Sqrt(i / 4096f) - 0.42f) / 0.32f));

            var bits = _overlayBmp.LockBits(new Rectangle(0, 0, width, height), System.Drawing.Imaging.ImageLockMode.WriteOnly, format);
            try
            {
                for (int y = 0; y < height; y++)
                {
                    float dy = ((y + 0.5f) / height - 0.68f) / 1.15f;
                    int y2 = (int)(dy * dy * 4096);
                    int mist = (int)(255 * qBlend * Smooth((1 - y / fogBottom) / (1 - horizonPos)));
                    for (int x = 0; x < width; x++)
                    {
                        int edge = radial[_fogX[x] + y2];
                        _fogRow[x] = colors[mist + (edge * (255 - mist) + 127) / 255];
                    }
                    System.Runtime.InteropServices.Marshal.Copy(_fogRow, 0, bits.Scan0 + y * bits.Stride, width);
                }
            }
            finally { _overlayBmp.UnlockBits(bits); }

            _fogW = width; _fogH = height; _fogCy = _cy; _fogFocal = _focal;
            _fogPitch = _camera.PitchDegrees; _fogAlpha = qBlend; _fogBack = Back;
        }

        g.DrawImageUnscaled(_overlayBmp!, 0, 0);
    }
}
