using System.Numerics;
using TruckPilot.Map;

namespace TruckPilot.Core;

/// <summary>Where a vehicle is relative to its route.</summary>
/// <param name="Offset">Meters from the route line; positive = right of it, seen in the direction of travel.</param>
/// <param name="Angle">Radians between the vehicle's heading and the route's direction; positive = pointing right of it.</param>
/// <param name="S">Distance along the route, meters from its first point.</param>
public readonly record struct RoutePose(float Offset, float Angle, float S, Vector2 Closest, Vector2 Direction, Lane Lane);

/// <summary>
/// The lane centers the truck is going to follow: the lane it is in, then lane after lane as they connect
/// (road lane, junction path, road lane, ...). Where a lane has several continuations, <see cref="Choose"/> picks
/// one (navigation: the way to the destination); without it, or when it has no answer, the straightest is taken.
/// </summary>
public sealed class LaneRoute
{
    private readonly LaneMap _map;
    private readonly List<Vector2> _points = new();
    private readonly List<float> _s = new();
    private readonly List<float> _heights = new();
    private readonly List<Lane> _laneOfPoint = new();
    private int _cursor;            // segment the vehicle was last on
    private bool _tracked;
    private readonly Queue<Lane> _passage = new();  // rest of the way picked through the junction at the end of the route
    private const float MaxPassage = 600f;          // meters; longer ways through a junction are not looked at

    public IReadOnlyList<Vector2> Points => _points;
    /// <summary>World height at each point.</summary>
    public IReadOnlyList<float> Heights => _heights;
    public Lane LastLane => _laneOfPoint[^1];
    public float StartS => _s.Count > 0 ? _s[0] : 0;
    public float Length => _s.Count > 0 ? _s[^1] : 0;
    /// <summary>True if the last lane has no continuation in the map data (end of the road, or a gap).</summary>
    public bool DeadEnd { get; private set; }
    /// <summary>Picks the continuation of a lane (navigation), or returns null to leave it to the straightest-on rule.</summary>
    public Func<Lane, Lane?>? Choose;

    public LaneRoute(LaneMap map, Lane start)
    {
        _map = map;
        Append(start);
    }

    /// <summary>Drops points far behind distance <paramref name="s"/> so long drives do not grow unbounded.</summary>
    public bool TrimBefore(float s, float keepBehind = 150f)
    {
        float cutoff = s - keepBehind;
        int maxDrop = Math.Min(_cursor - 4, _points.Count - 20);
        if (_points.Count < 120 || maxDrop <= 0 || cutoff <= StartS + 200f) return false;
        int i = _s.BinarySearch(cutoff);
        if (i < 0) i = ~i - 1;
        i = Math.Clamp(i, 0, maxDrop);
        if (i <= 0) return false;
        _points.RemoveRange(0, i);
        _s.RemoveRange(0, i);
        _heights.RemoveRange(0, i);
        _laneOfPoint.RemoveRange(0, i);
        _cursor = Math.Max(0, _cursor - i);
        return true;
    }

    /// <summary>Index in <see cref="Points"/> closest to distance <paramref name="s"/>.</summary>
    public int IndexAt(float s)
    {
        if (_s.Count == 0) return 0;
        int i = _s.BinarySearch(s);
        if (i < 0) i = ~i;
        return Math.Clamp(i, 0, _points.Count - 1);
    }

    /// <summary>
    /// True when distance <paramref name="s"/> is on a highway (motorway/expressway), staying true across
    /// motorway interchange prefabs that connect highway road segments so mode/UI never flickers.
    /// </summary>
    public bool IsHighwayAt(float s)
    {
        if (_laneOfPoint.Count == 0) return false;
        int idx = IndexAt(s);
        var cur = _laneOfPoint[idx];
        if (cur.Road != null) return RoutePlan.IsHighway(cur);
        // Inside a prefab: look to the nearest road lane behind and ahead along the route.
        // Staying true when prevHw is true keeps NoA guiding cleanly through motorway exit ramps until reaching the local road.
        bool prevHw = false, hasPrev = false;
        for (int i = idx - 1; i >= 0 && _s[idx] - _s[i] <= 500f; i--)
            if (_laneOfPoint[i].Road != null) { prevHw = RoutePlan.IsHighway(_laneOfPoint[i]); hasPrev = true; break; }
        bool nextHw = false, hasNext = false;
        for (int i = idx + 1; i < _laneOfPoint.Count && _s[i] - _s[idx] <= 500f; i++)
            if (_laneOfPoint[i].Road != null) { nextHw = RoutePlan.IsHighway(_laneOfPoint[i]); hasNext = true; break; }
        if (hasPrev) return prevHw;
        return hasNext && nextHw;
    }

    private static Vector2 SafeNormalize(Vector2 v, Vector2 fallback)
    {
        float len2 = v.LengthSquared();
        return len2 > 1e-10f ? v / MathF.Sqrt(len2) : fallback;
    }

    /// <summary>
    /// Checks whether the route within <paramref name="lookahead"/> meters enters a non-highway intersection
    /// where the truck has to make a sharp turn (e.g. a 90-degree city/country turn). Highway/motorway ramps
    /// are excluded so normal motorway exits still work.
    /// </summary>
    public (bool Found, float Distance, int TurnSign) UpcomingIntersectionTurn(float s, float lookahead)
    {
        if (_points.Count < 3) return default;
        int start = IndexAt(s);
        float maxS = s + lookahead;
        bool onHighway = IsHighwayAt(s);
        int i = start;
        while (i + 1 < _points.Count && _s[i] <= maxS)
        {
            var lane = _laneOfPoint[i];
            if (lane.Road != null)
            {
                onHighway = RoutePlan.IsHighway(lane);
                i++;
                continue;
            }
            // Entering a prefab (junction) chain: measure the cumulative turn across contiguous prefab lanes.
            int chainStart = i;
            float distToTurn = MathF.Max(0f, _s[chainStart] - s);
            float signedTurn = 0f;
            Vector2 prevDir = default;
            bool hasPrev = false;
            if (chainStart > 0)
            {
                var entry = _points[chainStart] - _points[chainStart - 1];
                if (entry.LengthSquared() > 1e-4f) { prevDir = Vector2.Normalize(entry); hasPrev = true; }
            }
            while (i + 1 < _points.Count && _laneOfPoint[i].Prefab != null)
            {
                var seg = _points[i + 1] - _points[i];
                float len = seg.Length();
                if (len > 1e-3f)
                {
                    var dir = seg / len;
                    if (hasPrev)
                    {
                        float cross = prevDir.X * dir.Y - prevDir.Y * dir.X; // positive = right (y south)
                        signedTurn += MathF.Atan2(cross, Vector2.Dot(prevDir, dir));
                    }
                    prevDir = dir;
                    hasPrev = true;
                }
                i++;
            }
            // Check whether the exit road is also a highway; sharp turns off non-highways (>= 48 deg) are intersection turns.
            bool exitHighway = i < _laneOfPoint.Count && _laneOfPoint[i].Road != null && RoutePlan.IsHighway(_laneOfPoint[i]);
            if (!onHighway && !exitHighway && MathF.Abs(signedTurn) >= 0.84f)
                return (true, distToTurn, signedTurn > 0 ? 1 : -1);
        }
        return default;
    }

    private void Append(Lane lane)
    {
        for (int i = 0; i < lane.Points.Length; i++)
        {
            var p = lane.Points[i];
            if (_points.Count > 0)
            {
                float d = Vector2.Distance(_points[^1], p);
                // The joint with the lane before: the same point again, or up to 0.75 m off where pieces do not meet
                // exactly. Kept, such a point would add a tiny piece of route pointing anywhere, even backwards.
                if (d < 0.05f || (i == 0 && d < 0.8f)) continue;
                _s.Add(_s[^1] + d);
            }
            else _s.Add(0);
            _points.Add(p);
            _heights.Add(lane.Heights[i]);
            _laneOfPoint.Add(lane);
        }
    }

    /// <summary>Makes sure the route reaches at least <paramref name="ahead"/> meters past distance <paramref name="s"/>.</summary>
    public void Extend(float s, float ahead)
    {
        int guard = 0;
        while (!DeadEnd && Length - s < ahead && guard++ < 200)
        {
            var next = NextLane();
            if (next == null) { DeadEnd = true; break; }
            Append(next);
        }
    }

    /// <summary>The lane to append after the last one: navigation's choice, else the rest of the way picked through the junction, else the straightest way on.</summary>
    private Lane? NextLane()
    {
        if (Choose?.Invoke(LastLane) is Lane chosen) { _passage.Clear(); return chosen; }
        if (_passage.Count == 0) foreach (var lane in StraightestOn(LastLane)) _passage.Enqueue(lane);
        return _passage.TryDequeue(out var next) ? next : null;
    }

    /// <summary>
    /// The lanes to follow after <paramref name="lane"/>: one road lane, or all the pieces of the way through the next
    /// junction. The way through a junction is judged as a whole, by how far it turns the truck in the end: the first
    /// pieces of a turn and of the way straight on often run in exactly the same direction.
    /// </summary>
    public IReadOnlyList<Lane> StraightestOn(Lane lane)
    {
        if (lane.Points.Length < 2) return [];
        var options = new Dictionary<Lane, List<Lane>>(ReferenceEqualityComparer.Instance);
        var first = Options(lane, options);
        // No junction ahead (a road lane meets the next road), or no choice to make: nothing to search.
        if (first.Count == 0 || first[0].Prefab == null) return first.Count == 0 ? [] : [first[0]];

        List<Lane>? best = null;
        float bestCost = float.MaxValue;
        int budget = 2000;
        var path = new List<Lane>();
        Search(lane, 0f, 0f, 0f);
        return best ?? [first[0]];

        void Search(Lane at, float net, float total, float length)
        {
            foreach (var next in Options(at, options))
            {
                if (budget-- <= 0) return;
                var dir = at.Points[^1] - at.Points[^2];
                // A way ends at the first lane beyond the junction it entered.
                bool leaves = next.Prefab == null || (path.Count > 0 && !ReferenceEquals(next.Prefab, path[0].Prefab));
                if (leaves)
                {
                    var (n, t) = Turn(dir, next.Points[1] - next.Points[0], net, total);
                    Consider(n, t, 0f, next);
                    continue;
                }
                if (path.Contains(next)) continue;
                float nn = net, tt = total, len = length;
                for (int i = 0; i + 1 < next.Points.Length; i++)
                {
                    var seg = next.Points[i + 1] - next.Points[i];
                    float l = seg.Length();
                    if (l < 1e-3f) continue;
                    (nn, tt) = Turn(dir, seg, nn, tt);
                    dir = seg;
                    len += l;
                }
                path.Add(next);
                if (Options(next, options).Count == 0) Consider(nn, tt, 10f);     // ends in the middle of the junction
                else if (len < MaxPassage) Search(next, nn, tt, len);
                path.RemoveAt(path.Count - 1);
            }
        }

        // How far the truck is turned in the end decides; between ways that end up the same, the one with less weaving.
        void Consider(float net, float total, float penalty, Lane? exit = null)
        {
            float cost = MathF.Abs(net) + total * 0.1f + penalty;
            if (cost >= bestCost - 1e-4f) return;
            bestCost = cost;
            best = path.Count > 0 ? [.. path] : [exit!];
        }

        static (float Net, float Total) Turn(Vector2 from, Vector2 to, float net, float total)
        {
            float a = MathF.Atan2(from.X * to.Y - from.Y * to.X, Vector2.Dot(from, to));
            return (net + a, total + MathF.Abs(a));
        }
    }

    /// <summary>The lanes that start where <paramref name="lane"/> ends and point the same way, the straightest first.</summary>
    private List<Lane> Options(Lane lane, Dictionary<Lane, List<Lane>> known)
    {
        if (known.TryGetValue(lane, out var list)) return list;
        var end = lane.Points[^1];
        var endDir = SafeNormalize(end - lane.Points[^2], new Vector2(0, -1));
        float endHeight = lane.Heights[^1];
        var found = new List<(Lane Lane, float Score)>();
        foreach (var c in _map.LanesNear(end.X, end.Y, 2f))
        {
            if (ReferenceEquals(c, lane) || !c.Drivable || c.Points.Length < 2) continue;
            float gap = Vector2.Distance(c.Points[0], end);
            if (gap > 0.75f || MathF.Abs(c.Heights[0] - endHeight) > 3f) continue;
            var startDir = SafeNormalize(c.Points[1] - c.Points[0], endDir);
            if (Vector2.Dot(startDir, endDir) < 0.85f) continue;
            var exitDir = SafeNormalize(c.Points[^1] - c.Points[^2], startDir);
            found.Add((c, (1 - Vector2.Dot(exitDir, endDir)) * 50f + gap));      // straight on beats turning off
        }
        return known[lane] = found.OrderBy(f => f.Score).Select(f => f.Lane).Distinct().ToList();
    }

    /// <summary>
    /// Forgets the route beyond the lane at distance <paramref name="s"/>, so it is picked again from there (after the
    /// destination changed). The lane the vehicle is in, and the one after it, stay.
    /// </summary>
    public void Rechoose(float s)
    {
        int i = _s.BinarySearch(s);
        if (i < 0) i = ~i;
        i = Math.Clamp(i, 0, _points.Count - 1);
        var lane = _laneOfPoint[i];
        int keep = i;
        while (keep + 1 < _points.Count && ReferenceEquals(_laneOfPoint[keep + 1], lane)) keep++;
        // and the next lane too: it may already be under the truck's nose
        if (keep + 1 < _points.Count) { var next = _laneOfPoint[keep + 1]; keep++; while (keep + 1 < _points.Count && ReferenceEquals(_laneOfPoint[keep + 1], next)) keep++; }
        int remove = _points.Count - keep - 1;
        if (remove <= 0) return;
        _points.RemoveRange(keep + 1, remove); _s.RemoveRange(keep + 1, remove); _heights.RemoveRange(keep + 1, remove); _laneOfPoint.RemoveRange(keep + 1, remove);
        _passage.Clear();
        DeadEnd = false;
        _cursor = Math.Min(_cursor, Math.Max(0, _points.Count - 2));
    }

    /// <summary>Point on the route at distance s (clamped to the route).</summary>
    public Vector2 PointAt(float s)
    {
        if (s <= StartS) return _points[0];
        if (s >= Length) return _points[^1];
        int i = _s.BinarySearch(s);
        if (i >= 0) return _points[i];
        i = ~i;                                             // first index with _s > s
        float denom = _s[i] - _s[i - 1];
        float t = denom > 1e-5f ? (s - _s[i - 1]) / denom : 0f;
        return Vector2.Lerp(_points[i - 1], _points[i], t);
    }

    /// <summary>Point, direction and height of the route at distance s (clamped to the route).</summary>
    public (Vector2 Point, Vector2 Direction, float Height) Sample(float s)
    {
        if (_points.Count == 0) return (Vector2.Zero, new Vector2(0, -1), 0f);
        if (_points.Count == 1) return (_points[0], new Vector2(0, -1), _heights[0]);
        s = Math.Clamp(s, StartS, Length);
        int i = _s.BinarySearch(s);
        if (i < 0) i = ~i;
        i = Math.Clamp(i, 1, _points.Count - 1);
        float denom = _s[i] - _s[i - 1];
        float t = denom > 1e-5f ? (s - _s[i - 1]) / denom : 0f;
        return (Vector2.Lerp(_points[i - 1], _points[i], t), SafeNormalize(_points[i] - _points[i - 1], new Vector2(0, -1)), _heights[i - 1] + (_heights[i] - _heights[i - 1]) * t);
    }

    /// <summary>Smoothly interpolated unit direction of the route at distance s (no kinks at polyline vertices).</summary>
    public Vector2 SmoothDirectionAt(float s)
    {
        if (_points.Count < 2) return new Vector2(0, -1);
        s = Math.Clamp(s, StartS, Length);
        int i = _s.BinarySearch(s);
        if (i < 0) i = ~i;
        i = Math.Clamp(i, 1, _points.Count - 1);
        float denom = _s[i] - _s[i - 1];
        float t = denom > 1e-5f ? (s - _s[i - 1]) / denom : 0f;
        var d = Vector2.Lerp(CornerDirection(i - 1), CornerDirection(i), t);
        return d.LengthSquared() > 1e-6f ? Vector2.Normalize(d) : CornerDirection(i);
    }

    /// <summary>
    /// Curvature of the route around distance s, 1/m, positive = bends left. Measured from the smoothly interpolated
    /// tangents <paramref name="window"/> meters behind and ahead of s, which eliminates the periodic sawtooth ripple
    /// that 3-point chord curvature produces across 5 m polyline vertices.
    /// </summary>
    public float CurvatureAt(float s, float window = 8f)
    {
        float half = window * 0.5f;
        float s0 = Math.Clamp(s - half, StartS, Length);
        float s1 = Math.Clamp(s + half, StartS, Length);
        float span = s1 - s0;
        if (span < 1f) return 0;
        var d1 = SmoothDirectionAt(s0);
        var d2 = SmoothDirectionAt(s1);
        float cross = d1.X * d2.Y - d1.Y * d2.X;            // y points south: negative = left turn
        float angle = MathF.Atan2(cross, Vector2.Dot(d1, d2));
        return -angle / span;
    }

    /// <summary>
    /// Road slope (rise / run, positive = uphill) around distance <paramref name="s"/>, weighted slightly forward
    /// so speed control anticipates uphill and downhill transitions before speed drifts.
    /// </summary>
    public float GradeAt(float s, float window = 24f)
    {
        if (_points.Count < 2) return 0f;
        float s0 = Math.Clamp(s - window * 0.25f, StartS, Length);
        float s1 = Math.Clamp(s + window * 0.75f, StartS, Length);
        float span = s1 - s0;
        if (span < 2f) return 0f;
        return Math.Clamp((Sample(s1).Height - Sample(s0).Height) / span, -0.20f, 0.20f);
    }

    /// <summary>Direction of the route at point i: halfway between the pieces before and after it.</summary>
    private Vector2 CornerDirection(int i)
    {
        var fallback = new Vector2(0, -1);
        var before = i > 0 ? SafeNormalize(_points[i] - _points[i - 1], fallback) : SafeNormalize(_points[1] - _points[0], fallback);
        var after = i < _points.Count - 1 ? SafeNormalize(_points[i + 1] - _points[i], before) : before;
        return SafeNormalize(before + after, after);
    }

    /// <summary>
    /// Where some other point is relative to the route, looking only at the stretch between two distances:
    /// distance along the route, distance to the side (+ = right), and the route's direction and height there.
    /// Null if it is farther than <paramref name="maxDistance"/> from that stretch or beyond its ends.
    /// </summary>
    public (float S, float Offset, Vector2 Direction, float Height)? Project(Vector2 p, float sFrom, float sTo, float maxDistance)
    {
        if (_points.Count < 2) return null;
        int lo = _s.BinarySearch(MathF.Max(sFrom, StartS));
        if (lo < 0) lo = ~lo - 1;
        lo = Math.Clamp(lo, 0, _points.Count - 2);
        float best = maxDistance * maxDistance, bestT = 0;
        int bestI = -1, last = lo;
        for (int i = lo; i <= _points.Count - 2 && _s[i] <= sTo; i++)
        {
            var ab = _points[i + 1] - _points[i];
            float len2 = ab.LengthSquared();
            if (len2 < 1e-10f) continue;
            float t = Math.Clamp(Vector2.Dot(p - _points[i], ab) / len2, 0, 1);
            float d = Vector2.DistanceSquared(p, _points[i] + ab * t);
            if (d < best) { best = d; bestI = i; bestT = t; }
            last = i;
        }
        if (bestI < 0 || (bestI == lo && bestT <= 0) || (bestI == last && bestT >= 1)) return null;
        var seg = _points[bestI + 1] - _points[bestI];
        var dir = SafeNormalize(seg, new Vector2(0, -1));
        var closest = _points[bestI] + seg * bestT;
        return (_s[bestI] + seg.Length() * bestT, dir.X * (p.Y - closest.Y) - dir.Y * (p.X - closest.X), dir, _heights[bestI] + (_heights[bestI + 1] - _heights[bestI]) * bestT);
    }

    /// <summary>
    /// Projects a position onto the route near where the vehicle was last time (so it cannot jump to another
    /// part of the route), and moves the cursor along. Returns null if the position is more than
    /// <paramref name="maxDistance"/> from that part of the route.
    /// </summary>
    public RoutePose? Track(Vector2 p, Vector2 forward, float maxDistance = 6f)
    {
        // The first call searches the whole start lane; after that searches a physical distance window around
        // the last cursor (at least 15 m back and 80 m forward) so dense prefab segments or brief frame drops
        // cannot jump past the window, while still preventing jumping onto another loop of a cloverleaf.
        int lo = 0, hi = _points.Count - 2;
        if (_tracked && _points.Count >= 2)
        {
            int c = Math.Clamp(_cursor, 0, _points.Count - 2);
            float cs = _s[c];
            lo = Math.Max(0, c - 4);
            while (lo > 0 && cs - _s[lo] < 15f) lo--;
            hi = Math.Min(_points.Count - 2, c + 16);
            while (hi < _points.Count - 2 && _s[hi] - cs < 80f) hi++;
        }
        float best = float.MaxValue;
        int bestI = -1;
        float bestT = 0;
        for (int i = lo; i <= hi; i++)
        {
            var ab = _points[i + 1] - _points[i];
            float len2 = ab.LengthSquared();
            if (len2 < 1e-10f) continue;
            float t = Math.Clamp(Vector2.Dot(p - _points[i], ab) / len2, 0, 1);
            float d = Vector2.DistanceSquared(p, _points[i] + ab * t);
            if (d < best) { best = d; bestI = i; bestT = t; }
        }
        if (bestI < 0 || best > maxDistance * maxDistance) return null;
        _cursor = bestI;
        _tracked = true;
        var seg = _points[bestI + 1] - _points[bestI];
        var chord = SafeNormalize(seg, new Vector2(0, -1));
        var closest = _points[bestI] + seg * bestT;
        float offset = chord.X * (p.Y - closest.Y) - chord.Y * (p.X - closest.X);
        // The lane is a chain of short straight pieces. Its direction is taken as turning smoothly from one
        // corner to the next (each corner pointing halfway between its two pieces), not as the direction of the
        // piece the truck is on: that one jumps at every corner (about 1 degree in a gentle curve), and each jump
        // went straight into the steering as a small jerk.
        var dir = SafeNormalize(Vector2.Lerp(CornerDirection(bestI), CornerDirection(bestI + 1), bestT), chord);
        float angle = MathF.Atan2(dir.X * forward.Y - dir.Y * forward.X, Vector2.Dot(dir, forward));
        return new RoutePose(offset, angle, _s[bestI] + seg.Length() * bestT, closest, dir, _laneOfPoint[bestI + 1]);    // a segment belongs to the lane of its end point: joint points are stored with the lane before them
    }
}
