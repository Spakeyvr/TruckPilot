using TruckPilot.Map.Defs;

namespace TruckPilot.Map;

/// <summary>One lane of a road item's cross-section.</summary>
/// <param name="Offset">Lane center, meters from the item's centerline; positive = right of the item's direction (node 0 to node 1).</param>
/// <param name="WithItem">True if traffic in this lane travels in the item's direction.</param>
/// <param name="Type">Lane type from the road look, e.g. "traffic_lane.road.motorway".</param>
/// <param name="Number">1 = leftmost lane of its direction as the driver sees it.</param>
/// <param name="Count">Number of lanes in this direction.</param>
public readonly record struct RoadLaneSlot(float Offset, bool WithItem, string Type, int Number, int Count, float Width = LaneLayout.LaneWidth)
{
    /// <summary>Lanes for road vehicles (not tram or train tracks, not "no vehicles" filler lanes).</summary>
    public bool Drivable => Type.StartsWith("traffic_lane.road", StringComparison.Ordinal) || Type.StartsWith("traffic_lane.slow_road", StringComparison.Ordinal);
}

/// <summary>
/// Where the lanes of a road look are. The rules were derived from the game data itself: wherever a road meets a
/// prefab, the prefab's lane paths start exactly on the road's lanes (see the MapTool's lanes-check command, which
/// verifies these rules on every such connection).
///  - Two-way looks: lane i (0 = next to the middle) is centered at road_offset + 2.25 + 4.5 i (+ its lane offset) on each side.
///  - One-way looks with n lanes: the lanes are packed left to right starting at -4.5 * ceil(n / 2).
///  - Left-hand traffic mirrors everything.
/// </summary>
public static class LaneLayout
{
    public const float LaneWidth = 4.5f;

    public static RoadLaneSlot[] For(RoadLook look, bool leftHandTraffic)
    {
        string[] with = look.LanesRight, against = look.LanesLeft;
        float[] withOffsets = look.LaneOffsetsRight, againstOffsets = look.LaneOffsetsLeft;
        if (leftHandTraffic) { (with, against) = (against, with); (withOffsets, againstOffsets) = (againstOffsets, withOffsets); }
        float mirror = leftHandTraffic ? -1 : 1;
        static float At(float[] a, int i) => i < a.Length ? a[i] : 0;

        var slots = new List<RoadLaneSlot>(with.Length + against.Length);
        if (against.Length == 0)
        {
            int n = with.Length;
            float first = -LaneWidth * ((n + 1) / 2) + LaneWidth / 2;
            for (int i = 0; i < n; i++)
                slots.Add(new RoadLaneSlot(mirror * (first + LaneWidth * i + At(withOffsets, i)), true, with[i], leftHandTraffic ? n - i : i + 1, n));
        }
        else
        {
            for (int i = 0; i < with.Length; i++)
                slots.Add(new RoadLaneSlot(mirror * (look.RoadOffset + LaneWidth / 2 + LaneWidth * i + At(withOffsets, i)), true, with[i], leftHandTraffic ? with.Length - i : i + 1, with.Length));
            for (int i = 0; i < against.Length; i++)
                slots.Add(new RoadLaneSlot(-mirror * (look.RoadOffset + LaneWidth / 2 + LaneWidth * i + At(againstOffsets, i)), false, against[i], leftHandTraffic ? against.Length - i : i + 1, against.Length));
        }

        // Compute effective per-lane width among drivable slots only (ignoring overlapping tram/rail/no_vehicles slots).
        var ordered = slots.Select((s, idx) => (s, idx)).Where(x => x.s.Drivable).OrderBy(x => x.s.Offset).ToArray();
        if (ordered.Length > 1)
        {
            for (int k = 0; k < ordered.Length; k++)
            {
                float minGap = LaneWidth;
                if (k > 0) minGap = MathF.Min(minGap, ordered[k].s.Offset - ordered[k - 1].s.Offset);
                if (k + 1 < ordered.Length) minGap = MathF.Min(minGap, ordered[k + 1].s.Offset - ordered[k].s.Offset);
                float width = Math.Clamp(minGap, 2.5f, LaneWidth);
                if (MathF.Abs(width - LaneWidth) > 0.05f)
                    slots[ordered[k].idx] = slots[ordered[k].idx] with { Width = width };
            }
        }
        return slots.ToArray();
    }
}
