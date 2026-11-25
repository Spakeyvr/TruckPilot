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

    public IReadOnlyList<Vector2> Points => _points;
    /// <summary>World height at each point.</summary>
    public IReadOnlyList<float> Heights => _heights;
    public Lane LastLane => _laneOfPoint[^1];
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
            var next = Successor(LastLane);
            if (next == null) { DeadEnd = true; break; }
            Append(next);
        }
    }

    /// <summary>The lane that continues <paramref name="lane"/>: starts where it ends, points the same way; the straightest if there are several.</summary>
    public Lane? Successor(Lane lane)
    {
        if (Choose?.Invoke(lane) is Lane chosen) return chosen;
        var end = lane.Points[^1];
        var endDir = Vector2.Normalize(end - lane.Points[^2]);
        float endHeight = lane.Heights[^1];
        Lane? best = null;
        float bestScore = float.MaxValue;
        foreach (var c in _map.LanesNear(end.X, end.Y, 2f))
        {
            if (ReferenceEquals(c, lane) || !c.Drivable || c.Points.Length < 2) continue;
            float gap = Vector2.Distance(c.Points[0], end);
            if (gap > 0.75f || MathF.Abs(c.Heights[0] - endHeight) > 3f) continue;
            var startDir = Vector2.Normalize(c.Points[1] - c.Points[0]);
            if (Vector2.Dot(startDir, endDir) < 0.85f) continue;
            var exitDir = Vector2.Normalize(c.Points[^1] - c.Points[^2]);
            float score = (1 - Vector2.Dot(exitDir, endDir)) * 50f + gap;      // straight on beats turning off
            if (score < bestScore) { bestScore = score; best = c; }
        }
        return best;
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
        DeadEnd = false;
        _cursor = Math.Min(_cursor, Math.Max(0, _points.Count - 2));
    }

    /// <summary>Point on the route at distance s (clamped to the route).</summary>
    public Vector2 PointAt(float s)
    {
        if (s <= 0) return _points[0];
        if (s >= Length) return _points[^1];
        int i = _s.BinarySearch(s);
        if (i >= 0) return _points[i];
        i = ~i;                                             // first index with _s > s
        float t = (s - _s[i - 1]) / (_s[i] - _s[i - 1]);
        return Vector2.Lerp(_points[i - 1], _points[i], t);
    }

    /// <summary>Point, direction and height of the route at distance s (clamped to the route).</summary>
    public (Vector2 Point, Vector2 Direction, float Height) Sample(float s)
    {
        s = Math.Clamp(s, 0, Length);
        int i = _s.BinarySearch(s);
        if (i < 0) i = ~i;
        i = Math.Clamp(i, 1, _points.Count - 1);
        float t = (s - _s[i - 1]) / (_s[i] - _s[i - 1]);
        return (Vector2.Lerp(_points[i - 1], _points[i], t), Vector2.Normalize(_points[i] - _points[i - 1]), _heights[i - 1] + (_heights[i] - _heights[i - 1]) * t);
    }

    /// <summary>
    /// Curvature of the route around distance s, 1/m, positive = bends left. Measured as the turn between the
    /// chords <paramref name="window"/> meters behind and ahead of s, which smooths the corners of the sampled lanes.
    /// </summary>
    public float CurvatureAt(float s, float window = 8f)
    {
        var a = PointAt(s - window);
        var b = PointAt(s);
        var c = PointAt(s + window);
        var d1 = b - a;
        var d2 = c - b;
        if (d1.LengthSquared() < 1f || d2.LengthSquared() < 1f) return 0;
        float cross = d1.X * d2.Y - d1.Y * d2.X;            // y points south: negative = left turn
        float angle = MathF.Atan2(cross, Vector2.Dot(d1, d2));
        return -angle / ((d1.Length() + d2.Length()) / 2);
    }

    /// <summary>Direction of the route at point i: halfway between the pieces before and after it.</summary>
    private Vector2 CornerDirection(int i)
    {
        var before = i > 0 ? Vector2.Normalize(_points[i] - _points[i - 1]) : Vector2.Normalize(_points[1] - _points[0]);
        var after = i < _points.Count - 1 ? Vector2.Normalize(_points[i + 1] - _points[i]) : before;
        var sum = before + after;
        return sum.LengthSquared() > 1e-6f ? Vector2.Normalize(sum) : after;
    }

    /// <summary>
    /// Where some other point is relative to the route, looking only at the stretch between two distances:
    /// distance along the route, distance to the side (+ = right), and the route's direction and height there.
    /// Null if it is farther than <paramref name="maxDistance"/> from that stretch or beyond its ends.
    /// </summary>
    public (float S, float Offset, Vector2 Direction, float Height)? Project(Vector2 p, float sFrom, float sTo, float maxDistance)
    {
        if (_points.Count < 2) return null;
        int lo = _s.BinarySearch(MathF.Max(sFrom, 0));
        if (lo < 0) lo = ~lo - 1;
        lo = Math.Clamp(lo, 0, _points.Count - 2);
        float best = maxDistance * maxDistance, bestT = 0;
        int bestI = -1, last = lo;
        for (int i = lo; i <= _points.Count - 2 && _s[i] <= sTo; i++)
        {
            var ab = _points[i + 1] - _points[i];
            float t = Math.Clamp(Vector2.Dot(p - _points[i], ab) / ab.LengthSquared(), 0, 1);
            float d = Vector2.DistanceSquared(p, _points[i] + ab * t);
            if (d < best) { best = d; bestI = i; bestT = t; }
            last = i;
        }
        if (bestI < 0 || (bestI == lo && bestT <= 0) || (bestI == last && bestT >= 1)) return null;
        var seg = _points[bestI + 1] - _points[bestI];
        var dir = Vector2.Normalize(seg);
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
        // The first call searches the whole start lane; after that only around the last position.
        int lo = _tracked ? Math.Max(0, _cursor - 2) : 0, hi = _tracked ? Math.Min(_points.Count - 2, _cursor + 12) : _points.Count - 2;
        float best = float.MaxValue;
        int bestI = -1;
        float bestT = 0;
        for (int i = lo; i <= hi; i++)
        {
            var ab = _points[i + 1] - _points[i];
            float t = Math.Clamp(Vector2.Dot(p - _points[i], ab) / ab.LengthSquared(), 0, 1);
            float d = Vector2.DistanceSquared(p, _points[i] + ab * t);
            if (d < best) { best = d; bestI = i; bestT = t; }
        }
        if (bestI < 0 || best > maxDistance * maxDistance) return null;
        _cursor = bestI;
        _tracked = true;
        var seg = _points[bestI + 1] - _points[bestI];
        var chord = Vector2.Normalize(seg);
        var closest = _points[bestI] + seg * bestT;
        float offset = chord.X * (p.Y - closest.Y) - chord.Y * (p.X - closest.X);
        // The lane is a chain of short straight pieces. Its direction is taken as turning smoothly from one
        // corner to the next (each corner pointing halfway between its two pieces), not as the direction of the
        // piece the truck is on: that one jumps at every corner (about 1 degree in a gentle curve), and each jump
        // went straight into the steering as a small jerk.
        var dir = Vector2.Normalize(Vector2.Lerp(CornerDirection(bestI), CornerDirection(bestI + 1), bestT));
        float angle = MathF.Atan2(dir.X * forward.Y - dir.Y * forward.X, Vector2.Dot(dir, forward));
        return new RoutePose(offset, angle, _s[bestI] + seg.Length() * bestT, closest, dir, _laneOfPoint[bestI + 1]);    // a segment belongs to the lane of its end point: joint points are stored with the lane before them
    }
}
