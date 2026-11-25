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
    /// <summary>Half the width of the strip the truck needs: half a truck plus some air.</summary>
    public const float Corridor = 1.6f;

    /// <param name="s">Where the truck is along the route.</param>
    /// <param name="offset">How far the truck is from the route's lane center right now (+ = right).</param>
    /// <param name="speed">The truck's speed, m/s.</param>
    /// <param name="rearOverhang">From the truck's reference point back to the end of its last trailer (at least <see cref="RearOverhang"/>).</param>
    public static TrafficPicture Assess(LaneRoute route, float s, float offset, float speed, IReadOnlyList<RoadUser> users, float laneWidth = 4.5f, float rearOverhang = RearOverhang)
    {
        rearOverhang = MathF.Max(rearOverhang, RearOverhang);
        LeadVehicle? lead = null;
        int leadIndex = -1;
        Span<int> blocker = [-1, -1];
        Span<float> blockerDistance = [float.MaxValue, float.MaxValue];
        for (int i = 0; i < users.Count; i++)
        {
            var u = users[i];
            if (route.Project(u.Position, s - 70f, s + 280f, laneWidth * 2.2f) is not var (us, lateral, direction, height)) continue;
            if (MathF.Abs(u.Height - height) > 4f) continue;                        // on a bridge above, or a road below
            float along = Vector2.Dot(u.Forward, direction);
            float v = u.Speed * along;                                              // its speed along our route
            float half = MathF.Max(u.Length, 2f) / 2, halfWidth = MathF.Max(u.Width, 1f) / 2;
            float gapAhead = us - half - (s + FrontOverhang);                       // free road between our front and its rear
            float gapBehind = s - rearOverhang - (us + half);                       // ... between its front and our rear

            // In the way: its body reaches into the strip the truck is going to drive along (the middle of the
            // route's lane), or, close by, the strip straight ahead of where the truck is now.
            bool inWay = MathF.Abs(lateral) - halfWidth < Corridor || (gapAhead < 40f && MathF.Abs(lateral - offset) - halfWidth < Corridor);
            if (inWay && along > 0.3f && us > s + 1f)
            {
                float gap = MathF.Max(gapAhead, 0.1f);
                if (lead is not LeadVehicle l || gap < l.Gap) { lead = new LeadVehicle(gap, v); leadIndex = i; }
            }

            // Lanes next to the truck: who is in the strip the truck would move into?
            for (int k = 0; k < 2; k++)
            {
                int side = k == 0 ? -1 : 1;
                if (MathF.Abs(lateral - side * laneWidth) - halfWidth >= Corridor) continue;
                bool blocks; float distance;
                if (gapAhead >= 0)
                {
                    distance = gapAhead;
                    blocks = along > 0.3f ? gapAhead < 5f + 0.3f * speed + MathF.Max(0, speed - v) * 3f : gapAhead < 60f;
                }
                else if (gapBehind >= 0)
                {
                    distance = gapBehind;
                    blocks = gapBehind < 4f + 0.3f * MathF.Max(v, 0) + MathF.Max(0, v - speed) * 4f;       // more room for one catching up
                }
                else { distance = 0; blocks = true; }                                                       // alongside
                if (blocks && distance < blockerDistance[k]) { blockerDistance[k] = distance; blocker[k] = i; }
            }
        }
        return new TrafficPicture(lead, leadIndex, blocker[0], blocker[1]);
    }
}
