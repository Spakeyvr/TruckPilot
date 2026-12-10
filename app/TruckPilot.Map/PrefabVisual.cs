using System.Numerics;
using TruckPilot.Map.Defs;
using TruckPilot.Map.Sectors;

namespace TruckPilot.Map;

/// <summary>Allowed movements out of an intersection approach lane, derived from the prefab's curve graph.</summary>
[Flags]
public enum TurnDirections : byte
{
    None = 0,
    Straight = 1,
    Left = 2,
    Right = 4,
}

/// <summary>What connects to a prefab arm outside the prefab.</summary>
public enum ArmKind : byte
{
    Road = 0,
    Driveway = 1,
    DeadEnd = 2,
}

/// <summary>One connection arm of a prefab in world coordinates, with its lateral span across drivable curves.</summary>
/// <param name="Position">World 2D node position (x = east, y = south).</param>
/// <param name="Height">World elevation at the node.</param>
/// <param name="InDir">Unit 2D vector pointing into the prefab.</param>
/// <param name="LeftEdge">Minimum lateral offset along right-of-InDir (includes outer half-lane).</param>
/// <param name="RightEdge">Maximum lateral offset along right-of-InDir (includes outer half-lane).</param>
/// <param name="Kind">Whether this arm connects to a real road, a depot/gas-station driveway, or a dead end.</param>
/// <param name="NodeIndex">Descriptor node index of this arm.</param>
public readonly record struct PrefabArm(Vector2 Position, float Height, Vector2 InDir, float LeftEdge, float RightEdge, ArmKind Kind, int NodeIndex);

/// <summary>A painted lane or edge line generated directly from a compact junction's geometry.</summary>
public readonly record struct PrefabLine(Vector2[] Points, float[] Heights, bool Dashed, bool IsCenterDivider, bool FadeStart = false, bool FadeEnd = false);

/// <summary>A raised median island nose extending from a divided-road arm into a junction prefab, capped with a rounded semicircle.</summary>
public readonly record struct MedianNose(Vector2 BaseLeft, Vector2 BaseRight, Vector2 InDir, float Reach, float Height);

/// <summary>A painted stop bar at a signalized intersection approach, in world coordinates.</summary>
public readonly record struct StopBar(Vector2 Left, Vector2 Right, float Height);

/// <summary>A painted lane-direction arrow on an intersection approach, in world coordinates.</summary>
public readonly record struct LaneArrow(Vector2 Position, float Height, Vector2 Direction, TurnDirections Directions);

/// <summary>
/// Precomputed visual metadata for one prefab instance: classification (highway / depot / unpaved / multi-level / roundabout),
/// angularly sorted connection arms, continuous painted corner &amp; through-road lines, roundabout island, stop bars, and turn arrows.
/// </summary>
public sealed class PrefabVisual
{
    public int NodeCount;
    public bool IsHighway;
    public bool IsDepotOrYard;
    public bool IsUnpaved;
    public bool IsMultiLevel;
    public bool IsRoundabout;
    public bool HasLaneLines;
    /// <summary>True when this prefab is a compact, well-spaced flat intersection suitable for a rounded junction plate.</summary>
    public bool HasCompactJunctionPlate;
    public Vector2 Center;
    public PrefabArm[] Arms = [];
    public PrefabLine[] PaintedLines = [];
    public MedianNose[] MedianNoses = [];
    public Vector2[] IslandRing = [];
    public float IslandHeight;
    public StopBar[] StopBars = [];
    public LaneArrow[] Arrows = [];

    /// <summary>
    /// Computes the smooth cubic Bézier corner fillet between <paramref name="a"/>'s left edge and <paramref name="b"/>'s
    /// right edge, expanded outward by <paramref name="extra"/> meters. Shared between junction plate surfaces and painted
    /// corner edge lines so paint always tracks the exact curb curve.
    /// </summary>
    public static void SampleCornerFillet(
        in PrefabArm a, in PrefabArm b, float extra, float endOverlap,
        List<Vector2> pts, List<float> hs, bool includeEndpoints)
    {
        var rightA = new Vector2(-a.InDir.Y, a.InDir.X);
        var rightB = new Vector2(-b.InDir.Y, b.InDir.X);
        float overA = a.Kind == ArmKind.Road ? endOverlap : 0f;
        float overB = b.Kind == ArmKind.Road ? endOverlap : 0f;
        var p0 = a.Position - a.InDir * overA + rightA * (a.LeftEdge - extra);
        var p1 = b.Position - b.InDir * overB + rightB * (b.RightEdge + extra);

        if (includeEndpoints) { pts.Add(p0); hs.Add(a.Height); }

        float chord = Vector2.Distance(p0, p1);
        if (chord >= 0.25f)
        {
            var d0 = a.InDir;
            var d1 = b.InDir;
            float det = d0.X * d1.Y - d0.Y * d1.X;
            if (MathF.Abs(det) > 0.14f)
            {
                var dp = p1 - p0;
                float t0 = (dp.X * d1.Y - dp.Y * d1.X) / det;
                float t1 = -(d0.X * dp.Y - d0.Y * dp.X) / det;
                if (t0 > 0.5f && t1 > 0.5f && t0 < chord * 1.45f && t1 < chord * 1.45f)
                {
                    // City intersection curb: straight tangent lead-in up to the corner, then a concentric circular
                    // fillet computed from the base (extra = 0) outline so asphalt, curb rim, and glow keep uniform width.
                    var p0Base = a.Position - a.InDir * overA + rightA * a.LeftEdge;
                    var p1Base = b.Position - b.InDir * overB + rightB * b.RightEdge;
                    var dpBase = p1Base - p0Base;
                    float t0Base = (dpBase.X * d1.Y - dpBase.Y * d1.X) / det;
                    float t1Base = -(d0.X * dpBase.Y - d0.Y * dpBase.X) / det;
                    float minTBase = t0Base > 0.5f && t1Base > 0.5f ? MathF.Min(t0Base, t1Base) : MathF.Min(t0, t1);

                    float cosPhi = Math.Clamp(Vector2.Dot(d0, d1), -0.95f, 0.95f);
                    float tanHalf = MathF.Sqrt((1f - cosPhi) / (1f + cosPhi));
                    float rArcBase = Math.Clamp(minTBase * tanHalf * 0.68f, 2.8f, 8.2f);
                    float rArc = MathF.Max(0.45f, rArcBase - extra);
                    float tLen = MathF.Min(rArc / MathF.Max(tanHalf, 0.25f), MathF.Min(t0, t1) * 0.96f);

                    var corner = p0 + d0 * t0;
                    var f0 = corner - d0 * tLen;
                    var f1 = corner - d1 * tLen;
                    float hF0 = a.Height + (b.Height - a.Height) * Math.Clamp((t0 - tLen) / MathF.Max(t0 + t1, 1f), 0f, 1f);
                    float hF1 = a.Height + (b.Height - a.Height) * Math.Clamp((t0 + tLen) / MathF.Max(t0 + t1, 1f), 0f, 1f);

                    if (t0 - tLen > 0.35f) { pts.Add(f0); hs.Add(hF0); }

                    // Exact circular-arc cubic Bézier handle length for the actual corner sweep angle (pi - phi).
                    float sweep = MathF.PI - MathF.Acos(cosPhi);
                    float effArcR = tLen * tanHalf;
                    float handle = MathF.Min(effArcR * (4f / 3f) * MathF.Tan(sweep * 0.25f), tLen * 0.85f);
                    var cp1 = f0 + d0 * handle;
                    var cp2 = f1 + d1 * handle;
                    float arcLen = Vector2.Distance(f0, f1) * 1.25f;
                    int steps = Math.Clamp((int)MathF.Ceiling(arcLen / 0.55f), 8, 28);
                    for (int k = 1; k < steps; k++)
                    {
                        float u = k / (float)steps;
                        float om = 1f - u;
                        var q = om * om * om * f0
                              + 3f * om * om * u * cp1
                              + 3f * om * u * u * cp2
                              + u * u * u * f1;
                        pts.Add(q);
                        hs.Add(hF0 + (hF1 - hF0) * u);
                    }

                    if (t1 - tLen > 0.35f) { pts.Add(f1); hs.Add(hF1); }
                }
                else
                {
                    EmitSmoothBezier(p0, p1, d0, d1, a.Height, b.Height, chord, pts, hs);
                }
            }
            else
            {
                EmitSmoothBezier(p0, p1, d0, d1, a.Height, b.Height, chord, pts, hs);
            }
        }

        if (includeEndpoints) { pts.Add(p1); hs.Add(b.Height); }
    }

    private static void EmitSmoothBezier(
        Vector2 p0, Vector2 p1, Vector2 d0, Vector2 d1,
        float h0, float h1, float chord, List<Vector2> pts, List<float> hs)
    {
        var cp1 = p0 + d0 * (chord * 0.33f);
        var cp2 = p1 + d1 * (chord * 0.33f);
        int steps = Math.Clamp((int)MathF.Ceiling(chord / 0.65f), 8, 32);
        for (int k = 1; k < steps; k++)
        {
            float u = k / (float)steps;
            float om = 1f - u;
            var q = om * om * om * p0
                  + 3f * om * om * u * cp1
                  + 3f * om * u * u * cp2
                  + u * u * u * p1;
            pts.Add(q);
            hs.Add(h0 + (h1 - h0) * u);
        }
    }

    internal static PrefabVisual Build(
        PrefabItem item,
        PrefabPlacement placement,
        bool isHighway,
        bool isDepotOrYard,
        bool isUnpaved,
        bool hasLaneLines,
        ReadOnlySpan<ArmKind> descriptorArmKinds,
        Func<Vector2, float, Vector2, Lane?> findIncomingRoadLane)
    {
        var desc = placement.Descriptor;
        var vis = new PrefabVisual
        {
            NodeCount = desc.Nodes.Length,
            IsHighway = isHighway,
            IsDepotOrYard = isDepotOrYard,
            IsUnpaved = isUnpaved,
            HasLaneLines = hasLaneLines,
        };

        // Compute world node arms and overall vertical/horizontal span (to distinguish stacked decks from hilly slopes).
        var arms = new List<PrefabArm>(desc.Nodes.Length);
        float minH = float.MaxValue, maxH = float.MinValue;
        var minXY = new Vector2(float.MaxValue);
        var maxXY = new Vector2(float.MinValue);
        const float halfLane = LaneLayout.LaneWidth / 2f;

        for (int ni = 0; ni < desc.Nodes.Length; ni++)
        {
            var dn = desc.Nodes[ni];
            var wp = placement.ToWorld(dn.Position);
            minH = MathF.Min(minH, wp.Y);
            maxH = MathF.Max(maxH, wp.Y);
            var pos = new Vector2(wp.X, wp.Z);
            minXY = Vector2.Min(minXY, pos);
            maxXY = Vector2.Max(maxXY, pos);
            var wd = placement.DirectionToWorld(dn.Direction);
            var inDir = new Vector2(wd.X, wd.Z);
            if (inDir.LengthSquared() < 1e-6f) continue;
            inDir = Vector2.Normalize(inDir);
            var right = new Vector2(-inDir.Y, inDir.X);

            float minLat = float.MaxValue, maxLat = float.MinValue;
            foreach (int ci in dn.InputCurves)
            {
                if (ci < 0 || ci >= desc.Curves.Length) continue;
                var cp = placement.ToWorld(desc.Curves[ci].Start);
                minH = MathF.Min(minH, cp.Y); maxH = MathF.Max(maxH, cp.Y);
                float lat = Vector2.Dot(new Vector2(cp.X, cp.Z) - pos, right);
                minLat = MathF.Min(minLat, lat); maxLat = MathF.Max(maxLat, lat);
            }
            foreach (int ci in dn.OutputCurves)
            {
                if (ci < 0 || ci >= desc.Curves.Length) continue;
                var cp = placement.ToWorld(desc.Curves[ci].End);
                minH = MathF.Min(minH, cp.Y); maxH = MathF.Max(maxH, cp.Y);
                float lat = Vector2.Dot(new Vector2(cp.X, cp.Z) - pos, right);
                minLat = MathF.Min(minLat, lat); maxLat = MathF.Max(maxLat, lat);
            }
            if (minLat <= maxLat)
            {
                var kind = ni < descriptorArmKinds.Length ? descriptorArmKinds[ni] : ArmKind.Road;
                arms.Add(new PrefabArm(pos, wp.Y, inDir, minLat - halfLane, maxLat + halfLane, kind, ni));
            }
        }

        // Allow gently sloped hilly intersections (up to ~10% grade across the prefab), while flagging stacked bridges/decks.
        float horizSpan = arms.Count >= 2 ? Vector2.Distance(minXY, maxXY) : 0f;
        vis.IsMultiLevel = minH < maxH && (maxH - minH) > MathF.Max(3.5f, horizSpan * 0.10f);

        if (arms.Count > 0)
        {
            var sum = Vector2.Zero;
            foreach (var a in arms) sum += a.Position;
            vis.Center = sum / arms.Count;
            // Sort arms in ascending atan2(y - cy, x - cx) order (clockwise in x=east, y=south) so arm[i].LeftEdge
            // always connects smoothly around the corner to arm[i+1].RightEdge.
            arms.Sort((a, b) =>
                MathF.Atan2(a.Position.Y - vis.Center.Y, a.Position.X - vis.Center.X)
                    .CompareTo(MathF.Atan2(b.Position.Y - vis.Center.Y, b.Position.X - vis.Center.X)));
            vis.Arms = arms.ToArray();
        }

        // Roundabout detection: directed cycle in the prefab's Next curve graph on a flat, multi-arm non-depot prefab.
        if (!isHighway && !isDepotOrYard && !vis.IsMultiLevel && arms.Count >= 3)
            TryBuildRoundaboutIsland(desc, placement, vis);

        // Compact junction plate gate: only non-highway, flat, non-depot, non-roundabout intersections whose arms are
        // reasonably compact (<= 34 m from centroid) and well-separated (>= 30 deg apart) so Y-splits/diverges never fill gores.
        if (!isHighway && !isDepotOrYard && !vis.IsMultiLevel && !vis.IsRoundabout && vis.Arms.Length >= 3)
            vis.HasCompactJunctionPlate = ArmsSupportJunctionPlate(vis.Arms, vis.Center);

        // Stop bars (strictly signalized intersections) and turn arrows (strictly multi-lane dedicated assignments).
        if (!isHighway && !isDepotOrYard && !vis.IsMultiLevel && !vis.IsRoundabout && hasLaneLines && vis.Arms.Length >= 3)
        {
            vis.StopBars = BuildStopBars(item, desc, placement);
            vis.Arrows = BuildTurnArrows(desc, placement, findIncomingRoadLane);
        }

        // Continuous painted corner edge lines and through-road center/lane lines on compact marked intersections.
        if (vis.HasCompactJunctionPlate && hasLaneLines)
            vis.PaintedLines = BuildJunctionPaintedLines(vis, desc, placement);

        // Rounded median island noses where divided-road arms enter a compact junction.
        if (vis.HasCompactJunctionPlate)
            vis.MedianNoses = BuildMedianNoses(vis, desc, placement);

        return vis;
    }

    /// <summary>
    /// Detects compact center medians (0.5..6.5 m between opposing carriageways) at each junction arm and marches
    /// inward along <see cref="PrefabArm.InDir"/> until clearing the prefab's turning curves, giving the exact
    /// location of each rounded median curb nose.
    /// </summary>
    private static MedianNose[] BuildMedianNoses(PrefabVisual vis, PrefabDescriptor desc, PrefabPlacement placement)
    {
        var noses = new List<MedianNose>();
        const float halfLane = LaneLayout.LaneWidth / 2f;

        // Pre-sample all prefab curves in 2D once so median clearance checks are fast and accurate.
        var curvePts = new List<Vector2>(desc.Curves.Length * 5);
        for (int ci = 0; ci < desc.Curves.Length; ci++)
        {
            var c = desc.Curves[ci];
            int segs = Math.Clamp((int)MathF.Ceiling(c.Length / 2.5f), 2, 16);
            for (int k = 0; k <= segs; k++)
            {
                var w = placement.ToWorld(c.Point(k / (float)segs));
                curvePts.Add(new Vector2(w.X, w.Z));
            }
        }

        foreach (var arm in vis.Arms)
        {
            if (arm.Kind != ArmKind.Road) continue;
            var slots = ArmLaneSlots(desc, placement, arm);
            if (slots.Count < 2) continue;
            var right = new Vector2(-arm.InDir.Y, arm.InDir.X);

            for (int k = 0; k + 1 < slots.Count; k++)
            {
                float leftInner = slots[k].Lat + halfLane;
                float rightInner = slots[k + 1].Lat - halfLane;
                float gap = rightInner - leftInner;
                if (gap < 0.55f || gap > 6.5f) continue;

                // Inset slightly from lane edge so the raised concrete median sits cleanly inside the asphalt gutter.
                float inset = MathF.Min(0.22f, gap * 0.18f);
                float medL = leftInner + inset;
                float medR = rightInner - inset;
                float medHalf = (medR - medL) * 0.5f;
                if (medHalf < 0.22f) continue;
                float medMid = (medL + medR) * 0.5f;

                // March inward along arm.InDir while the rounded nose stays clear of crossing/turning lane curves.
                float clearRadius = halfLane + medHalf - 0.15f;
                float clearR2 = clearRadius * clearRadius;
                float reach = 0f;
                for (float d = 0.5f; d <= 10f; d += 0.5f)
                {
                    var probe = arm.Position + right * medMid + arm.InDir * d;
                    bool blocked = false;
                    for (int p = 0; p < curvePts.Count; p++)
                    {
                        if (Vector2.DistanceSquared(probe, curvePts[p]) < clearR2) { blocked = true; break; }
                    }
                    if (blocked) break;
                    reach = d;
                }

                // Always give at least a gentle ~0.8 m protruding rounded nose so the median never chops off flat.
                reach = MathF.Max(reach, MathF.Min(medHalf + 0.35f, 1.4f));
                var baseLeft = arm.Position + right * medL;
                var baseRight = arm.Position + right * medR;
                noses.Add(new MedianNose(baseLeft, baseRight, arm.InDir, reach, arm.Height));
            }
        }
        return noses.ToArray();
    }

    private static bool ArmsSupportJunctionPlate(PrefabArm[] arms, Vector2 center)
    {
        float prevAngle = 0f;
        float firstAngle = 0f;
        for (int i = 0; i < arms.Length; i++)
        {
            var d = arms[i].Position - center;
            float dist = d.Length();
            if (dist < 2.0f || dist > 34f) return false;
            float ang = MathF.Atan2(d.Y, d.X);
            if (i == 0) firstAngle = ang;
            else if (ang - prevAngle < 0.52f) return false; // < ~30 deg: acute Y-fork / gore split
            prevAngle = ang;
        }
        return (firstAngle + MathF.Tau - prevAngle) >= 0.52f;
    }

    /// <summary>
    /// Generates clean, unbroken painted lines across compact junctions:
    /// 1) Curved outer edge lines along every corner fillet (joining connecting road edge lines seamlessly).
    /// 2) On unsignalized T-junctions and side-driveway junctions with a clear straight through-road, continuous
    ///    center &amp; lane dividers across the junction (dashed across the side-road opening mouth).
    /// </summary>
    private static PrefabLine[] BuildJunctionPaintedLines(PrefabVisual vis, PrefabDescriptor desc, PrefabPlacement placement)
    {
        var lines = new List<PrefabLine>(vis.Arms.Length + 4);
        var arms = vis.Arms;
        int n = arms.Length;
        const float overlap = 0.35f;

        // 1. Continuous corner edge lines around every pair of adjacent arms.
        var pts = new List<Vector2>(32);
        var hs = new List<float>(32);
        for (int i = 0; i < n; i++)
        {
            var a = arms[i];
            var b = arms[(i + 1) % n];
            pts.Clear(); hs.Clear();
            SampleCornerFillet(a, b, extra: 0f, endOverlap: overlap, pts, hs, includeEndpoints: true);
            if (pts.Count >= 2)
            {
                lines.Add(new PrefabLine(
                    pts.ToArray(), hs.ToArray(),
                    Dashed: false, IsCenterDivider: false,
                    FadeStart: a.Kind != ArmKind.Road,
                    FadeEnd: b.Kind != ArmKind.Road));
            }
        }

        // 2. Through-road center & lane dividers on unsignalized T-junctions or side-driveway junctions.
        // True signalized 4-way crossroads keep an open interior box (standard European & Tesla FSD look).
        int roadArms = 0;
        for (int i = 0; i < n; i++) if (arms[i].Kind == ArmKind.Road) roadArms++;
        bool allowThroughLines = vis.StopBars.Length == 0 && (n == 3 || roadArms <= 3);
        if (!allowThroughLines) return lines.ToArray();

        // Find the straightest opposite pair of Road arms (dot < -0.90).
        int bestA = -1, bestB = -1;
        float bestDot = -0.90f;
        for (int i = 0; i < n; i++)
        {
            if (arms[i].Kind != ArmKind.Road) continue;
            for (int j = i + 1; j < n; j++)
            {
                if (arms[j].Kind != ArmKind.Road) continue;
                float dot = Vector2.Dot(arms[i].InDir, arms[j].InDir);
                if (dot < bestDot) { bestDot = dot; bestA = i; bestB = j; }
            }
        }
        if (bestA < 0) return lines.ToArray();

        var armA = arms[bestA];
        var armB = arms[bestB];
        var lanesA = ArmLaneSlots(desc, placement, armA);
        var lanesB = ArmLaneSlots(desc, placement, armB);
        if (lanesA.Count < 2 || lanesB.Count < 2) return lines.ToArray();

        // Measure the side-arm opening span along the through axis (from armA toward armB) so the center divider
        // switches to dashed across the opening mouth, matching real European side-street paint.
        var axis = armB.Position - armA.Position;
        float axisLen = axis.Length();
        if (axisLen < 2f) return lines.ToArray();
        var axisDir = axis / axisLen;
        float gapStart = axisLen, gapEnd = 0f;
        for (int i = 0; i < n; i++)
        {
            if (i == bestA || i == bestB) continue;
            var s = arms[i];
            var sr = new Vector2(-s.InDir.Y, s.InDir.X);
            var sL = s.Position + sr * s.LeftEdge;
            var sR = s.Position + sr * s.RightEdge;
            float pL = Vector2.Dot(sL - armA.Position, axisDir);
            float pR = Vector2.Dot(sR - armA.Position, axisDir);
            gapStart = MathF.Min(gapStart, MathF.Min(pL, pR) - 2.0f);
            gapEnd = MathF.Max(gapEnd, MathF.Max(pL, pR) + 2.0f);
        }

        // Pair every adjacent lane boundary at armA with the closest matching boundary at armB (mirrored laterally).
        var rightA = new Vector2(-armA.InDir.Y, armA.InDir.X);
        var rightB = new Vector2(-armB.InDir.Y, armB.InDir.X);
        for (int k = 0; k + 1 < lanesA.Count; k++)
        {
            float gapA = lanesA[k + 1].Lat - lanesA[k].Lat;
            if (gapA > LaneLayout.LaneWidth + 0.6f) continue; // median gap, not a shared painted divider
            float divLatA = (lanesA[k].Lat + lanesA[k + 1].Lat) * 0.5f;
            bool centerDiv = lanesA[k].Into != lanesA[k + 1].Into;

            // Find matching boundary at armB (armB's right axis points opposite armA's right axis, so negate offset).
            float targetLatB = -divLatA;
            float bestDiff = 1.6f;
            float divLatB = float.NaN;
            for (int m = 0; m + 1 < lanesB.Count; m++)
            {
                if (lanesB[m + 1].Lat - lanesB[m].Lat > LaneLayout.LaneWidth + 0.6f) continue;
                bool centerB = lanesB[m].Into != lanesB[m + 1].Into;
                if (centerB != centerDiv) continue;
                float cand = (lanesB[m].Lat + lanesB[m + 1].Lat) * 0.5f;
                float diff = MathF.Abs(cand - targetLatB);
                if (diff < bestDiff) { bestDiff = diff; divLatB = cand; }
            }
            if (!float.IsFinite(divLatB)) continue;

            var pStart = armA.Position - armA.InDir * overlap + rightA * divLatA;
            var pEnd = armB.Position - armB.InDir * overlap + rightB * divLatB;
            float span = Vector2.Distance(pStart, pEnd);
            int segs = Math.Clamp((int)MathF.Ceiling(span / 1.5f), 4, 32);
            var curveP = new Vector2[segs + 1];
            var curveH = new float[segs + 1];
            var tanA = armA.InDir * span;
            var tanB = -armB.InDir * span;
            for (int s = 0; s <= segs; s++)
            {
                float t = s / (float)segs;
                float t2 = t * t, t3 = t2 * t;
                float h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
                curveP[s] = pStart * h00 + tanA * h10 + pEnd * h01 + tanB * h11;
                curveH[s] = armA.Height + (armB.Height - armA.Height) * t;
            }

            if (!centerDiv)
            {
                lines.Add(new PrefabLine(curveP, curveH, Dashed: true, IsCenterDivider: false));
            }
            else if (gapStart < gapEnd && gapEnd > 1f && gapStart < axisLen - 1f)
            {
                // Solid on the approaches, dashed right across the side-road opening mouth.
                EmitSplitCenterLine(curveP, curveH, armA.Position, axisDir, gapStart, gapEnd, lines);
            }
            else
            {
                lines.Add(new PrefabLine(curveP, curveH, Dashed: false, IsCenterDivider: true));
            }
        }

        return lines.ToArray();
    }

    private static void EmitSplitCenterLine(
        Vector2[] pts, float[] hs, Vector2 origin, Vector2 axisDir,
        float gapStart, float gapEnd, List<PrefabLine> dest)
    {
        var runP = new List<Vector2>(pts.Length);
        var runH = new List<float>(pts.Length);
        bool runDashed = false;

        void Flush()
        {
            if (runP.Count >= 2)
                dest.Add(new PrefabLine(runP.ToArray(), runH.ToArray(), Dashed: runDashed, IsCenterDivider: !runDashed));
            runP.Clear(); runH.Clear();
        }

        for (int i = 0; i < pts.Length; i++)
        {
            float proj = Vector2.Dot(pts[i] - origin, axisDir);
            bool inGap = proj >= gapStart && proj <= gapEnd;
            if (i == 0)
            {
                runDashed = inGap;
                runP.Add(pts[i]); runH.Add(hs[i]);
            }
            else if (inGap != runDashed)
            {
                // Include transition point in both runs so adjacent solid/dashed segments connect seamlessly.
                runP.Add(pts[i]); runH.Add(hs[i]);
                Flush();
                runDashed = inGap;
                runP.Add(pts[i]); runH.Add(hs[i]);
            }
            else
            {
                runP.Add(pts[i]); runH.Add(hs[i]);
            }
        }
        Flush();
    }

    private static List<(float Lat, bool Into)> ArmLaneSlots(PrefabDescriptor desc, PrefabPlacement placement, PrefabArm arm)
    {
        var slots = new List<(float Lat, bool Into)>();
        if (arm.NodeIndex < 0 || arm.NodeIndex >= desc.Nodes.Length) return slots;
        var dn = desc.Nodes[arm.NodeIndex];
        var right = new Vector2(-arm.InDir.Y, arm.InDir.X);

        void Add(Vector3 localPos, bool into)
        {
            var wp = placement.ToWorld(localPos);
            float lat = Vector2.Dot(new Vector2(wp.X, wp.Z) - arm.Position, right);
            for (int i = 0; i < slots.Count; i++)
                if (MathF.Abs(slots[i].Lat - lat) < 0.8f && slots[i].Into == into) return;
            slots.Add((lat, into));
        }

        foreach (int ci in dn.InputCurves)
            if (ci >= 0 && ci < desc.Curves.Length) Add(desc.Curves[ci].Start, true);
        foreach (int ci in dn.OutputCurves)
            if (ci >= 0 && ci < desc.Curves.Length) Add(desc.Curves[ci].End, false);

        slots.Sort(static (a, b) => a.Lat.CompareTo(b.Lat));
        return slots;
    }

    private static void TryBuildRoundaboutIsland(PrefabDescriptor desc, PrefabPlacement placement, PrefabVisual vis)
    {
        int n = desc.Curves.Length;
        if (n < 3) return;
        // 3-color DFS to mark every curve that lies on a directed cycle.
        var state = new byte[n]; // 0 = unvisited, 1 = on stack, 2 = done
        var stack = new List<int>(n);
        var inCycle = new bool[n];
        bool anyCycle = false;

        void Dfs(int u)
        {
            state[u] = 1;
            stack.Add(u);
            foreach (int v in desc.Curves[u].Next)
            {
                if (v < 0 || v >= n) continue;
                if (state[v] == 1)
                {
                    int idx = stack.LastIndexOf(v);
                    if (idx >= 0)
                    {
                        for (int k = idx; k < stack.Count; k++) { inCycle[stack[k]] = true; anyCycle = true; }
                    }
                }
                else if (state[v] == 0) Dfs(v);
            }
            stack.RemoveAt(stack.Count - 1);
            state[u] = 2;
        }

        for (int i = 0; i < n; i++) if (state[i] == 0) Dfs(i);
        if (!anyCycle) return;

        var ringPts = new List<Vector2>();
        float hSum = 0;
        for (int i = 0; i < n; i++)
        {
            if (!inCycle[i]) continue;
            var c = desc.Curves[i];
            for (int k = 0; k <= 4; k++)
            {
                var w = placement.ToWorld(c.Point(k / 4f));
                ringPts.Add(new Vector2(w.X, w.Z));
                hSum += w.Y;
            }
        }
        if (ringPts.Count < 8) return;

        var center = Vector2.Zero;
        foreach (var p in ringPts) center += p;
        center /= ringPts.Count;
        float islandH = hSum / ringPts.Count;

        float minR = float.MaxValue, maxR = 0;
        foreach (var p in ringPts)
        {
            float r = Vector2.Distance(p, center);
            minR = MathF.Min(minR, r);
            maxR = MathF.Max(maxR, r);
        }
        if (minR < 4.5f || maxR > 65f || maxR / minR > 2.4f) return;

        // Verify connection arms sit outside the circulating ring (rules out gas stations / service bays with internal loops).
        int outsideArms = 0;
        foreach (var arm in vis.Arms)
            if (Vector2.Distance(arm.Position, center) >= minR * 0.9f) outsideArms++;
        if (outsideArms < vis.Arms.Length) return;

        // Sample the inner boundary of the circulating ring in 24 angular bins to build a smooth raised island.
        const int bins = 24;
        var radii = new float[bins];
        Array.Fill(radii, float.MaxValue);
        foreach (var p in ringPts)
        {
            var d = p - center;
            float ang = MathF.Atan2(d.Y, d.X);
            if (ang < 0) ang += MathF.Tau;
            int b = (int)(ang / MathF.Tau * bins) % bins;
            radii[b] = MathF.Min(radii[b], d.Length());
        }
        int filled = 0;
        for (int b = 0; b < bins; b++) if (radii[b] < float.MaxValue) filled++;
        if (filled < bins * 2 / 3) return;

        // Fill any sparse angular bin from its nearest populated neighbours, then subtract half a lane.
        for (int b = 0; b < bins; b++)
        {
            if (radii[b] < float.MaxValue) continue;
            for (int off = 1; off < bins; off++)
            {
                float r1 = radii[(b - off + bins) % bins];
                float r2 = radii[(b + off) % bins];
                if (r1 < float.MaxValue && r2 < float.MaxValue) { radii[b] = (r1 + r2) * 0.5f; break; }
                if (r1 < float.MaxValue) { radii[b] = r1; break; }
                if (r2 < float.MaxValue) { radii[b] = r2; break; }
            }
        }
        const float inset = LaneLayout.LaneWidth / 2f + 0.15f;
        for (int b = 0; b < bins; b++) radii[b] = MathF.Max(1.8f, radii[b] - inset);

        // Two gentle smoothing passes keep the island circular/oval without jagged vertices.
        var smooth = new float[bins];
        for (int pass = 0; pass < 2; pass++)
        {
            for (int b = 0; b < bins; b++)
                smooth[b] = 0.25f * radii[(b - 1 + bins) % bins] + 0.5f * radii[b] + 0.25f * radii[(b + 1) % bins];
            Array.Copy(smooth, radii, bins);
        }

        var poly = new Vector2[bins];
        for (int b = 0; b < bins; b++)
        {
            float ang = (b + 0.5f) * MathF.Tau / bins;
            poly[b] = center + new Vector2(MathF.Cos(ang), MathF.Sin(ang)) * radii[b];
        }
        vis.IsRoundabout = true;
        vis.Center = center;
        vis.IslandRing = poly;
        vis.IslandHeight = islandH;
    }

    private static StopBar[] BuildStopBars(PrefabItem item, PrefabDescriptor desc, PrefabPlacement placement)
    {
        // Only paint stop bars on genuinely signalized intersections (Semaphores == 0 means no traffic light profile active).
        if (item.Semaphores == 0) return [];
        string sem = Scs.Token.ToString(item.Semaphores);
        if (sem.Contains("none", StringComparison.OrdinalIgnoreCase)
            || sem.Contains("empty", StringComparison.OrdinalIgnoreCase)
            || sem.Contains("no_", StringComparison.OrdinalIgnoreCase)
            || sem.Contains("toll", StringComparison.OrdinalIgnoreCase)
            || sem.Contains("crossing", StringComparison.OrdinalIgnoreCase))
            return [];

        // In ETS2 prefabs, SemaphoreId >= 0 sits on the approach curve whose End is the exact physical stop line.
        var raw = new List<(Vector2 Pos, Vector2 Dir, Vector2 Right, float H)>();
        for (int ci = 0; ci < desc.Curves.Length; ci++)
        {
            var c = desc.Curves[ci];
            if (c.SemaphoreId < 0) continue;
            var we = placement.ToWorld(c.End);
            var wd = placement.DirectionToWorld(c.EndDirection);
            var dir = new Vector2(wd.X, wd.Z);
            if (dir.LengthSquared() < 1e-6f) continue;
            dir = Vector2.Normalize(dir);
            var pos = new Vector2(we.X, we.Z);
            // Deduplicate curves that share the exact same stop point (e.g. overlapping turn stubs).
            bool dup = false;
            foreach (var r in raw)
                if (Vector2.DistanceSquared(r.Pos, pos) < 0.8f * 0.8f && Vector2.Dot(r.Dir, dir) > 0.9f) { dup = true; break; }
            if (!dup) raw.Add((pos, dir, new Vector2(-dir.Y, dir.X), we.Y));
        }
        if (raw.Count == 0) return [];

        // Merge collinear adjacent approach lanes into a single continuous stop bar across the carriageway.
        const float halfSpan = LaneLayout.LaneWidth / 2f - 0.28f;
        var used = new bool[raw.Count];
        var bars = new List<StopBar>(raw.Count);
        for (int i = 0; i < raw.Count; i++)
        {
            if (used[i]) continue;
            used[i] = true;
            var seed = raw[i];
            var group = new List<int> { i };
            bool grew = true;
            while (grew)
            {
                grew = false;
                for (int j = 0; j < raw.Count; j++)
                {
                    if (used[j] || Vector2.Dot(seed.Dir, raw[j].Dir) < 0.96f) continue;
                    foreach (int gi in group)
                    {
                        var delta = raw[j].Pos - raw[gi].Pos;
                        float along = MathF.Abs(Vector2.Dot(delta, seed.Dir));
                        float across = MathF.Abs(Vector2.Dot(delta, seed.Right));
                        if (along <= 0.9f && across <= LaneLayout.LaneWidth + 0.8f)
                        {
                            used[j] = true;
                            group.Add(j);
                            grew = true;
                            break;
                        }
                    }
                }
            }

            float minLat = float.MaxValue, maxLat = float.MinValue, hSum = 0;
            foreach (int gi in group)
            {
                float lat = Vector2.Dot(raw[gi].Pos - seed.Pos, seed.Right);
                minLat = MathF.Min(minLat, lat - halfSpan);
                maxLat = MathF.Max(maxLat, lat + halfSpan);
                hSum += raw[gi].H;
            }
            var left = seed.Pos + seed.Right * minLat;
            var right = seed.Pos + seed.Right * maxLat;
            bars.Add(new StopBar(left, right, hSum / group.Count));
        }
        return bars.ToArray();
    }

    private static LaneArrow[] BuildTurnArrows(
        PrefabDescriptor desc,
        PrefabPlacement placement,
        Func<Vector2, float, Vector2, Lane?> findIncomingRoadLane)
    {
        var arrows = new List<LaneArrow>();
        int n = desc.Curves.Length;
        if (n == 0) return [];

        var visited = new bool[n];
        for (int ni = 0; ni < desc.Nodes.Length; ni++)
        {
            var dn = desc.Nodes[ni];
            if (dn.InputCurves.Length == 0) continue;

            // Group input curves that begin in the same incoming lane (within 0.9 m of each other).
            var groups = new List<(Vector2 Start, float Height, Vector2 Dir, List<int> Curves)>();
            foreach (int ci in dn.InputCurves)
            {
                if (ci < 0 || ci >= n) continue;
                var c = desc.Curves[ci];
                var ws = placement.ToWorld(c.Start);
                var wd = placement.DirectionToWorld(c.StartDirection);
                var dir = new Vector2(wd.X, wd.Z);
                if (dir.LengthSquared() < 1e-6f) continue;
                dir = Vector2.Normalize(dir);
                var pos = new Vector2(ws.X, ws.Z);

                int match = -1;
                for (int g = 0; g < groups.Count; g++)
                    if (Vector2.DistanceSquared(groups[g].Start, pos) < 0.9f * 0.9f) { match = g; break; }
                if (match >= 0) groups[match].Curves.Add(ci);
                else groups.Add((pos, ws.Y, dir, new List<int> { ci }));
            }

            // Only paint turn arrows on genuine multi-lane approaches with distinct lane-use assignments
            // (never on single-lane driveways or unsignalized 1-lane town streets).
            if (groups.Count < 2) continue;

            var groupDirs = new TurnDirections[groups.Count];
            bool anyDistinct = false;
            TurnDirections firstDir = TurnDirections.None;
            for (int g = 0; g < groups.Count; g++)
            {
                var grp = groups[g];
                Array.Clear(visited);
                TurnDirections dirs = TurnDirections.None;

                void Walk(int u, int depth)
                {
                    if (depth > 10 || visited[u]) return;
                    visited[u] = true;
                    var c = desc.Curves[u];
                    if (c.Next.Length == 0)
                    {
                        var wd = placement.DirectionToWorld(c.EndDirection);
                        var dOut = new Vector2(wd.X, wd.Z);
                        if (dOut.LengthSquared() < 1e-6f) return;
                        dOut = Vector2.Normalize(dOut);
                        float cross = grp.Dir.X * dOut.Y - grp.Dir.Y * dOut.X; // positive = right (y south)
                        float ang = MathF.Atan2(cross, Vector2.Dot(grp.Dir, dOut));
                        float abs = MathF.Abs(ang);
                        if (abs < 0.56f) dirs |= TurnDirections.Straight;
                        else if (abs < 2.55f) dirs |= ang > 0 ? TurnDirections.Right : TurnDirections.Left;
                        return;
                    }
                    foreach (int nxt in c.Next)
                        if (nxt >= 0 && nxt < n) Walk(nxt, depth + 1);
                }

                foreach (int ci in grp.Curves) Walk(ci, 0);
                groupDirs[g] = dirs;
                if (dirs != TurnDirections.None)
                {
                    if (firstDir == TurnDirections.None) firstDir = dirs;
                    else if (dirs != firstDir) anyDistinct = true;
                }
            }

            if (!anyDistinct) continue;

            for (int g = 0; g < groups.Count; g++)
            {
                var dirs = groupDirs[g];
                if (dirs == TurnDirections.None) continue;
                var grp = groups[g];
                var roadLane = findIncomingRoadLane(grp.Start, grp.Height, grp.Dir);
                if (roadLane == null) continue;
                if (SampleUpstream(roadLane, 8.5f, out var arrowPos, out float arrowH, out var arrowDir))
                    arrows.Add(new LaneArrow(arrowPos, arrowH, arrowDir, dirs));
            }
        }
        return arrows.ToArray();
    }

    private static bool SampleUpstream(Lane lane, float distBack, out Vector2 pos, out float height, out Vector2 dir)
    {
        pos = default; height = 0; dir = default;
        var pts = lane.Points;
        if (pts.Length < 2) return false;
        float acc = 0;
        for (int i = pts.Length - 1; i > 0; i--)
        {
            var seg = pts[i] - pts[i - 1];
            float len = seg.Length();
            if (len < 1e-4f) continue;
            if (acc + len >= distBack)
            {
                float f = (distBack - acc) / len; // 0 at pts[i], 1 at pts[i-1]
                pos = Vector2.Lerp(pts[i], pts[i - 1], f);
                height = lane.Heights[i] + (lane.Heights[i - 1] - lane.Heights[i]) * f;
                dir = seg / len;
                return true;
            }
            acc += len;
        }
        return false;
    }
}
