using System.Numerics;
using TruckPilot.Map;

namespace TruckPilot.Core;

/// <summary>Result of one simulated drive.</summary>
public sealed class LaneKeepSimResult
{
    public float Seconds, Meters;
    public float MaxOffset, RmsOffset;               // after the settling period
    public float MaxSteering, MaxSteeringRate, MaxLateralAcceleration;
    public float LearnedGain;
    public float MinSpeed = float.MaxValue, MaxSpeed, EndSpeed, MaxBrake;
    public float BrakeSeconds, LateMinSpeed = float.MaxValue, LateMaxSpeed, MaxThrottleBrakeOverlap, SteeringJitter;
    public float MinGap = float.MaxValue, EndGap;     // free road to the vehicle ahead, when there is one
    public float SecondsFollowing;
    public List<string> LaneChanges = new();
    /// <summary>With a route: reached the destination, seconds spent off the route, and the lanes driven (for checking the route was followed).</summary>
    public bool Arrived;
    public float SecondsOffRoute;
    public List<string> RouteEvents = new();
    public string? Ended;                             // why the drive stopped early, if it did
    public Vector2 EndPosition;
    public List<Vector2> Trace = new();
    public List<(float Seconds, float Meters, string Where, float Offset)> Worst = new();
}

/// <summary>
/// Drives a simple truck model along the real lane map under lane keeping, without the game.
/// The model: steering reaches the wheels after a delay, the truck's turning follows with a lag, and the truck
/// turns by (gain * steering) per meter. Gain, delay and lag can be set away from what the controller
/// assumes, to check that it still holds the lane with a truck it knows imperfectly.
/// </summary>
public static class LaneKeepSim
{
    private static string Where(Lane l) => l.Road is RoadShape r ? $"{r.Look?.Token} {l.Slot.Type} {l.Slot.Number}/{l.Slot.Count} off {l.Slot.Offset:0.0} with {l.Slot.WithItem}" : $"junction {TruckPilot.Map.Scs.Token.ToString(l.Prefab!.Model)} path {l.CurveIndex}";

    public static LaneKeepSimResult Run(LaneMap map, Vector2 start, float height, float headingUnit, float speed, float seconds,
        float startOffset = 0f, float truckGain = 0.188f, float delay = 0.045f, float lag = 0.20f, float settle = 12f,
        (float Time, int Direction)[]? laneChanges = null, float setSpeed = 0, (float Gap, Func<float, float> Speed)? lead = null, Action<string>? trace = null, RoutePlan? plan = null)
    {
        const float dt = 0.01f;
        var result = new LaneKeepSimResult();
        var keeper = new LaneKeeper(map);
        float heading = headingUnit * 2 * MathF.PI;                     // radians, counterclockwise from north
        Vector2 Forward() => new(-MathF.Sin(heading), -MathF.Cos(heading));
        var pos = start + new Vector2(-Forward().Y, Forward().X) * startOffset;

        var pipeline = new Queue<float>();
        for (int i = 0; i < (int)MathF.Round(delay / dt); i++) pipeline.Enqueue(0);
        float curvature = 0, lastSteering = 0, lastSteering2 = 0, applied = 0;
        double jitterSum = 0; int jitterN = 0;
        double sumSq = 0; int n = 0;
        float worstInWindow = 0; string worstWhere = ""; float windowStart = 0;
        int pending = 0;
        // With a set speed the truck's speed is no longer fixed: speed control works the pedals of a simple truck
        // (1.4 m/s2 at full throttle, 7 m/s2 at full brake, rolling and air drag, pedals acting with a 0.4 s lag).
        SpeedKeeper? cruise = setSpeed > 0 ? new SpeedKeeper { SetSpeed = setSpeed } : null;
        float throttle = 0, brake = 0;
        // A vehicle ahead in the same lane (a 4.6 m car), if asked for: it starts this far ahead and drives the speed given for each moment.
        const float leadLength = 4.6f, leadWidth = 1.85f;
        float leadS = float.NaN;

        if (plan != null) keeper.RouteChooser = plan.BestSuccessor;
        NavAdvice advice = default; float adviceAt = -1; int routeChange = 0; float routeChangeSince = 0; string lastManeuver = "", lastAdviceKey = "";
        var o = keeper.Update(pos, height, Forward(), speed, dt);
        if (!keeper.TryEngage(o)) { result.Ended = "could not engage at the start position"; result.EndPosition = pos; return result; }

        for (float t = 0; t < seconds; t += dt)
        {
            o = keeper.Update(pos, o.Lane?.Heights[0] ?? height, Forward(), speed, dt, speed * curvature, applied);
            if (!keeper.Engaged)
            {
                result.Ended = (keeper.DisengageReason ?? "disengaged") + $" (offset {o.Offset:0.00} m, angle {o.Angle * 180 / MathF.PI:0.0} deg, lane curvature {o.Curvature:0.0000}, speed {speed * 3.6f:0} km/h, on {(o.Lane?.Road is RoadShape rs ? "road " + rs.Look?.Token : o.Lane?.Prefab != null ? "junction " + TruckPilot.Map.Scs.Token.ToString(o.Lane.Prefab.Model) + " path " + o.Lane.CurveIndex : "?")})";
                break;
            }
            // A request stays on, like a blinker left on, until the change can start (or 20 s have passed).
            if (pending < (laneChanges?.Length ?? 0) && t >= laneChanges![pending].Time)
            {
                var (time, direction) = laneChanges[pending];
                var answer = keeper.RequestLaneChange(direction, pos, Forward());
                bool wait = answer is LaneChangeResult.InJunction or LaneChangeResult.Busy or LaneChangeResult.TooSlow or LaneChangeResult.LaneEndsSoon or LaneChangeResult.BendAhead && t < time + 20f;
                if (!wait)
                {
                    result.LaneChanges.Add($"{time:0}s {(direction < 0 ? "left" : "right")} from lane {o.Lane?.Slot.Number}/{o.Lane?.Slot.Count}: {answer} at {t:0.0}s");
                    pending++;
                }
            }
            // With a route: the lane changes it needs, as Navigate on Autopilot does them (see Autopilot), and arriving.
            if (plan != null && t - adviceAt >= 0.2f && o.Lane is Lane here)
            {
                adviceAt = t;
                advice = plan.Advise(here, LaneGraph.Along(here, pos));
                if (!advice.OnRoute) result.SecondsOffRoute += 0.2f;
                if (advice.Maneuver != null && advice.ManeuverIn < 60f && advice.Maneuver + here.Index != lastManeuver)
                {
                    lastManeuver = advice.Maneuver + here.Index;
                    result.RouteEvents.Add(FormattableString.Invariant($"{t,6:0.0}s {result.Meters / 1000,6:0.00} km  {advice.Maneuver} ahead, {advice.ToGoMeters / 1000:0.00} km to go"));
                }
                if (advice.OnRoute && advice.ToGoMeters < 40f) { result.Arrived = true; result.Ended = "arrived"; break; }
                string key = $"{here.Index} {advice.LaneChange} {advice.ChangeHere}";
                if (key != lastAdviceKey)
                {
                    lastAdviceKey = key;
                    result.RouteEvents.Add(FormattableString.Invariant($"{t,6:0.0}s {result.Meters / 1000,6:0.00} km    on {Where(here)} #{here.Index} [{plan.How[here.Index]}->#{plan.Step[here.Index]} togo {plan.ToGo[here.Index]:0}s] change {advice.LaneChange} here {advice.ChangeHere} deadline {advice.Deadline:0} m, {advice.ToGoMeters:0} m to go"));
                }
                int want = advice.OnRoute ? Math.Sign(advice.LaneChange) : 0;
                float leadDistance = Math.Clamp(speed * 45f, 250f, 1500f) * Math.Max(1, Math.Abs(advice.LaneChange));
                if (want != 0 && advice.ChangeHere && advice.Deadline < leadDistance && !keeper.ChangingLanes && RoutePlan.IsHighway(here))
                {
                    if (routeChange != want) { routeChange = want; routeChangeSince = t; }
                    var answer = keeper.RequestLaneChange(want, pos, Forward());
                    if (answer == LaneChangeResult.Started || t - routeChangeSince > 30f)
                    {
                        result.RouteEvents.Add(FormattableString.Invariant($"{t,6:0.0}s {result.Meters / 1000,6:0.00} km  route lane change {(want < 0 ? "left" : "right")}: {answer} ({advice.Deadline:0} m before the last place) from {Where(here)} #{here.Index} [{plan.How[here.Index]} -> #{plan.Step[here.Index]}]"));
                        routeChange = 0;
                    }
                }
                else routeChange = 0;
            }
            if (keeper.TakeCompletedLaneChange() != 0) result.LaneChanges.Add($"   done at {t:0.0}s in lane {o.Lane?.Slot.Number}/{o.Lane?.Slot.Count}, {MathF.Abs(o.Offset):0.00} m from its center");

            if (cruise != null)
            {
                LeadVehicle? ahead = null;
                if (lead is var (startGap, leadSpeed) && keeper.Route is LaneRoute route)
                {
                    if (float.IsNaN(leadS)) leadS = o.S + TrafficLogic.FrontOverhang + startGap + leadLength / 2;
                    leadS += MathF.Max(0, leadSpeed(t)) * dt;
                    route.Extend(leadS, 30f);
                    var (p, d, h) = route.Sample(leadS);
                    var picture = TrafficLogic.Assess(route, o.S, o.Offset, speed, [new RoadUser(p, h, d, MathF.Max(0, leadSpeed(t)), leadLength, leadWidth)]);
                    ahead = picture.Lead;
                    float gap = leadS - leadLength / 2 - (o.S + TrafficLogic.FrontOverhang);
                    result.MinGap = MathF.Min(result.MinGap, gap); result.EndGap = gap;
                    if (ahead != null) result.SecondsFollowing += dt;
                }
                var want = cruise.Update(speed, dt, keeper.Route, o.S, ahead);
                throttle += (want.Throttle - throttle) * (1 - MathF.Exp(-dt / 0.4f));
                brake += (want.Brake - brake) * (1 - MathF.Exp(-dt / 0.4f));
                speed = MathF.Max(0, speed + (1.4f * throttle - 14f * brake - 0.12f - 0.00035f * speed * speed) * dt);
                if (want.Brake > 0.005f && t > settle) result.BrakeSeconds += dt;
                if (trace != null && (int)(t / 0.5f) != (int)((t - dt) / 0.5f)) trace(FormattableString.Invariant($"{t,6:0.0} s {o.S,7:0} v {speed * 3.6f,5:0.0} tgt {want.Target * 3.6f,6:0.0} {want.Limiter,-8} want {want.WantedAcceleration,5:0.00} thr {want.Throttle:0.00} brk {want.Brake:0.00} curvT {o.Curvature:0.0000} lat {curvature * speed * speed:0.00} off {o.Offset - o.Reference:0.00} lane {o.Lane?.Slot.Number}"));
                if (t > 60f) { result.LateMinSpeed = MathF.Min(result.LateMinSpeed, speed); result.LateMaxSpeed = MathF.Max(result.LateMaxSpeed, speed); }
                result.MaxThrottleBrakeOverlap = MathF.Max(result.MaxThrottleBrakeOverlap, MathF.Min(want.Throttle, want.Brake));
                result.MinSpeed = MathF.Min(result.MinSpeed, speed); result.MaxSpeed = MathF.Max(result.MaxSpeed, speed); result.MaxBrake = MathF.Max(result.MaxBrake, want.Brake);
            }
            if (t > settle) { jitterSum += MathF.Abs(o.Steering - 2 * lastSteering + lastSteering2); jitterN++; }
            lastSteering2 = lastSteering;
            pipeline.Enqueue(o.Steering);
            applied = pipeline.Dequeue();
            curvature += (truckGain * applied - curvature) * (lag > 0 ? 1 - MathF.Exp(-dt / lag) : 1);
            heading += speed * curvature * dt;
            pos += Forward() * (speed * dt);

            result.Seconds = t;
            result.Meters += speed * dt;
            result.MaxSteering = MathF.Max(result.MaxSteering, MathF.Abs(o.Steering));
            result.MaxSteeringRate = MathF.Max(result.MaxSteeringRate, MathF.Abs(o.Steering - lastSteering) / dt);
            result.MaxLateralAcceleration = MathF.Max(result.MaxLateralAcceleration, MathF.Abs(curvature) * speed * speed);
            lastSteering = o.Steering;
            if (t >= settle)
            {
                float a = MathF.Abs(o.Offset - o.Reference);
                result.MaxOffset = MathF.Max(result.MaxOffset, a);
                sumSq += a * a; n++;
                if (a > worstInWindow)
                {
                    worstInWindow = a;
                    worstWhere = o.Lane?.Road is RoadShape r ? $"road {r.Look?.Token}" : $"junction {TruckPilot.Map.Scs.Token.ToString(o.Lane!.Prefab!.Model)} path {o.Lane.CurveIndex}";
                }
            }
            if (t - windowStart >= 20f)
            {
                if (worstInWindow > 0) result.Worst.Add((t, result.Meters, worstWhere, worstInWindow));
                worstInWindow = 0; windowStart = t;
            }
            if ((int)(t / dt) % 20 == 0) result.Trace.Add(pos);
        }
        result.RmsOffset = n > 0 ? (float)Math.Sqrt(sumSq / n) : 0;
        result.EndPosition = pos;
        result.LearnedGain = keeper.SteeringGain;
        result.EndSpeed = speed;
        result.SteeringJitter = jitterN > 0 ? (float)(jitterSum / jitterN) : 0;
        return result;
    }
}
