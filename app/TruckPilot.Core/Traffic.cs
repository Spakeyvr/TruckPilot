using System.Numerics;

namespace TruckPilot.Core;

/// <summary>Another vehicle (or a trailer) near the truck.</summary>
/// <param name="Position">Center of the vehicle in the map plane (x = east, y = south).</param>
/// <param name="Height">Height of the ground under it.</param>
/// <param name="Forward">Unit vector, the way it points.</param>
/// <param name="Speed">m/s along its own direction.</param>
public readonly record struct RoadUser(Vector2 Position, float Height, Vector2 Forward, float Speed, float Length, float Width);

/// <summary>What the traffic means for the truck right now. Indices point into the list that was assessed; -1 = none.</summary>
/// <param name="Lead">The nearest vehicle ahead in the truck's way, for speed control.</param>
/// <param name="BlockerLeft">A vehicle that makes a lane change to the left unsafe at this moment.</param>
/// <param name="BlockerRight">The same for the right.</param>
public readonly record struct TrafficPicture(LeadVehicle? Lead, int LeadIndex, int BlockerLeft, int BlockerRight)
{
    public static readonly TrafficPicture Empty = new(null, -1, -1, -1);
    public int Blocker(int direction) => direction < 0 ? BlockerLeft : direction > 0 ? BlockerRight : -1;
}

/// <summary>
/// Works out, from the positions of the vehicles around, which one the truck is following and whether the
/// lanes next to it are free. Everything is measured along the truck's route: how far ahead or behind a vehicle
/// is, and how far to the side of the route's lane.
/// </summary>
public static class TrafficLogic
{
    /// <summary>From the truck's reference point (about the middle of the tractor) to its front bumper.</summary>
    public const float FrontOverhang = 3.0f;
    /// <summary>... and back to the end of a trailer: the least that is assumed, trailer or not. A longer rig (doubles) passes its own length.</summary>
    public const float RearOverhang = 15.5f;
    // Minimum search distance. Fast vehicles may need more room than this.
    public const float RearLookback = 200f;
    /// <summary>Half the width of the strip the truck needs: half a truck plus some air.</summary>
    public const float Corridor = 1.6f;

    private static float RearClearance(float speed, float otherSpeed, float seconds) =>
        4f + 0.3f * MathF.Max(otherSpeed, 0) + MathF.Max(0, otherSpeed - speed) * seconds;

    // The truck can slow down before the next assessment. Keep the road behind it
    // for the fastest, largest actor accepted by TrafficReader (120 m/s, 40 x 8 m).
    internal static float RearHistory(float trailerLength, float seconds) =>
        MathF.Max(RearLookback, RearOverhang + trailerLength + (40f + 8f) / 2 + RearClearance(0, 120f, seconds));

    // The target route starts on the current road piece. Its first point can
    // be ahead of our trailer, so include the approach along its initial tangent.
    public static bool OverlapsLaneChange(LaneRoute route, float s, float rear, RoadUser u)
    {
        float hw = MathF.Max(u.Width, 1f) / 2, hl = MathF.Max(u.Length, 2f) / 2;
        float from = s - rear - 2f - hl, to = s + FrontOverhang + 6f + hl;
        if (route.Project(u.Position, from, to, Corridor + hw, u.Height) is var (us, lat, _, _))
            return us > from && us < to && MathF.Abs(lat) < Corridor + hw;
        if (from >= route.StartS || route.Points.Count < 2) return false;
        var (start, dir, height) = route.Sample(route.StartS);
        var delta = u.Position - start;
        float back = Vector2.Dot(delta, dir);
        return back <= 0f && route.StartS + back > from && MathF.Abs(u.Height - height) <= 4f &&
            MathF.Abs(dir.X * delta.Y - dir.Y * delta.X) < Corridor + hw;
    }

    /// <param name="s">Where the truck is along the route.</param>
    /// <param name="offset">How far the truck is from the route's lane center right now (+ = right).</param>
    /// <param name="speed">The truck's speed, m/s.</param>
    /// <param name="rearOverhang">From the truck's reference point back to the end of its last trailer (at least <see cref="RearOverhang"/>).</param>
    /// <param name="leftOffset">Physical lateral offset to the left adjacent lane (negative), or null to use -laneWidth.</param>
    /// <param name="rightOffset">Physical lateral offset to the right adjacent lane (positive), or null to use +laneWidth.</param>
    /// <param name="laneChangeSeconds">Time the truck needs to finish moving over.</param>
    public static TrafficPicture Assess(LaneRoute route, float s, float offset, float speed, IReadOnlyList<RoadUser> users, float laneWidth = 4.5f, float rearOverhang = RearOverhang, float? leftOffset = null, float? rightOffset = null, float laneChangeSeconds = LaneKeeper.DefaultLaneChangeSeconds)
    {
        if (route.Points.Count < 2) return TrafficPicture.Empty;
        laneWidth = MathF.Max(laneWidth, 2.5f);
        rearOverhang = MathF.Max(rearOverhang, RearOverhang);
        float leftCenter = leftOffset ?? -laneWidth;
        float rightCenter = rightOffset ?? laneWidth;
        float maxLat = MathF.Max(MathF.Abs(leftCenter), MathF.Abs(rightCenter)) + laneWidth * 1.2f;
        var (startPt, startDir, startHeight) = route.Sample(route.StartS);

        LeadVehicle? lead = null;
        int leadIndex = -1;
        Span<int> blocker = [-1, -1];
        Span<float> blockerDistance = [float.MaxValue, float.MaxValue];
        for (int i = 0; i < users.Count; i++)
        {
            var u = users[i];
            bool speedKnown = float.IsFinite(u.Speed);
            float half = MathF.Max(u.Length, 2f) / 2, rawHalfWidth = MathF.Max(u.Width, 1f) / 2;
            // Until projected, bound the closing speed and the body's extent along the lane.
            float clearanceBehind = speedKnown ? RearClearance(speed, MathF.Abs(u.Speed), laneChangeSeconds) : 40f;
            float from = s - MathF.Max(RearLookback, rearOverhang + half + rawHalfWidth + clearanceBehind);
            float us, lateral, height;
            Vector2 direction;
            if (route.Project(u.Position, from, s + 280f, maxLat, u.Height) is var (ps, plat, pdir, ph))
            {
                us = ps; lateral = plat; direction = pdir; height = ph;
            }
            else if (from <= route.StartS)
            {
                // Fallback behind a freshly started route (e.g. just engaged or started a lane change near s = 0)
                // so fast-approaching rear traffic is not dropped.
                var rel = u.Position - startPt;
                float back = Vector2.Dot(rel, startDir);
                if (back > 0.5f || route.StartS + back < from) continue;
                lateral = startDir.X * rel.Y - startDir.Y * rel.X;
                if (MathF.Abs(lateral) > maxLat) continue;
                us = route.StartS + back;
                direction = startDir;
                height = startHeight;
            }
            else continue;

            if (MathF.Abs(u.Height - height) > 4f) continue;                        // on a bridge above, or a road below
            float along = Vector2.Dot(u.Forward, direction);
            float v = speedKnown ? u.Speed * along : 0f;                            // conservative 0 if speed could not be read
            // Account for yaw swing when a vehicle/trailer is turning across the lane (never shrink below rawHalfWidth).
            float sinYaw = MathF.Sqrt(MathF.Max(0f, 1f - Math.Clamp(along, -1f, 1f) * Math.Clamp(along, -1f, 1f)));
            float halfWidth = MathF.Max(rawHalfWidth, MathF.Min(rawHalfWidth + half * sinYaw * 0.7f, MathF.Max(rawHalfWidth, half)));
            float halfLength = MathF.Max(rawHalfWidth, half * MathF.Abs(along) + rawHalfWidth * sinYaw);
            float gapAhead = us - halfLength - (s + FrontOverhang);                 // free road between our front and its rear
            float gapBehind = s - rearOverhang - (us + halfLength);                 // ... between its front and our rear

            // In the way: its body reaches into the strip the truck is going to drive along (the middle of the
            // route's lane), or the strip straight ahead of where the truck is right now (extended during a lane change).
            float currentLaneLookahead = MathF.Max(40f, speed * 3.5f);
            bool inTarget = MathF.Abs(lateral) - halfWidth < Corridor;
            bool inCurrent = gapAhead < currentLaneLookahead && MathF.Abs(lateral - offset) - halfWidth < Corridor;
            if ((inTarget || inCurrent) && us > s - 1f && us + halfLength > s + FrontOverhang - 0.5f)
            {
                bool followable = along > 0.3f;
                // Also brake for crossing, turning, sideways, or oncoming obstacles in either the target lane or current lane.
                bool inTargetTight = MathF.Abs(lateral) - halfWidth < Corridor * 0.85f;
                bool inCurrentTight = MathF.Abs(lateral - offset) - halfWidth < Corridor * 0.85f;
                bool obstacle = !followable && gapAhead < MathF.Max(60f, speed * 4f) && (inTargetTight || (MathF.Abs(offset) > 1.2f && inCurrentTight));
                if (followable || obstacle)
                {
                    float gap = MathF.Max(gapAhead, 0.1f);
                    float leadV = followable ? MathF.Max(0f, v) : 0f;
                    if (lead is not LeadVehicle l || gap < l.Gap) { lead = new LeadVehicle(gap, leadV); leadIndex = i; }
                }
            }

            // Lanes next to the truck: who is in the strip the truck would move into?
            for (int k = 0; k < 2; k++)
            {
                float laneCenter = k == 0 ? leftCenter : rightCenter;
                if (MathF.Abs(lateral - laneCenter) - halfWidth >= Corridor) continue;
                bool blocks; float distance;
                if (gapAhead >= 0)
                {
                    distance = gapAhead;
                    // Treat an unreadable speed as stopped. Keep the extra clearance for
                    // unknown or opposing traffic even when we're moving slowly.
                    float clearance = 5f + 0.3f * speed + MathF.Max(0, speed - v) * laneChangeSeconds;
                    if (!speedKnown || along <= 0.3f) clearance = MathF.Max(clearance, 60f);
                    blocks = gapAhead < clearance;
                }
                else if (gapBehind >= 0)
                {
                    distance = gapBehind;
                    blocks = gapBehind < (speedKnown ? RearClearance(speed, v, laneChangeSeconds) : 40f);
                }
                else { distance = 0; blocks = true; }                                                       // alongside
                if (blocks && distance < blockerDistance[k]) { blockerDistance[k] = distance; blocker[k] = i; }
            }
        }
        return new TrafficPicture(lead, leadIndex, blocker[0], blocker[1]);
    }
}
