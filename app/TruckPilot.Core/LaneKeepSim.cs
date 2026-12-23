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
    public int BrakeOnsets, BrakeChatter;             // BrakeChatter: brake re-engaging within 1.0 s of releasing (pumping)
    public float MaxCurveTargetJump;
    public float CurveOutsideMax, CurveInsideMean;    // lateral offset in bends without a curb-side lane (+ = outside / safe-inside)
    public float OncomingCurveInsideMax;              // max inward offset toward an adjacent oncoming lane in bends
    public float RightLaneCurveMaxOffset;             // |offset| in bends while a lane exists to the right
    public float MinGap = float.MaxValue, EndGap;     // free road to the vehicle ahead, when there is one
    public float SecondsFollowing;
    public List<string> LaneChanges = new();
    public List<float> LaneChangeDurations = new();
    /// <summary>With a route: reached the destination, seconds spent off the route, and the lanes driven (for checking the route was followed).</summary>
    public bool Arrived;
    public float SecondsOffRoute;
    public List<string> RouteEvents = new();
    public string? Ended;                             // why the drive stopped early, if it did
    public string? StopReason;                        // with stopAtTrouble: why the truck was brought to a stop in its lane
    public float EndRouteAhead;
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
        (float Time, int Direction)[]? laneChanges = null, float setSpeed = 0, (float Gap, Func<float, float> Speed)? lead = null, Action<string>? trace = null, RoutePlan? plan = null, Func<Lane, Lane?>? chooser = null,
        float gameFps = 0f, float throttleAccel = 1.4f, float coastDrag = 0.12f, float aeroDrag = 0.00035f, Func<float, float>? gradeOverride = null,
        float trailerLength = 0f, float physicsGradeBias = 0f, bool stopAtTrouble = false)
    {
        const float dt = 0.01f;
        var result = new LaneKeepSimResult();
        var keeper = new LaneKeeper(map) { StopInsteadOfHandBack = stopAtTrouble };
        float heading = headingUnit * 2 * MathF.PI;                     // radians, counterclockwise from north
        Vector2 ForwardOf(float hd) => new(-MathF.Sin(hd), -MathF.Cos(hd));
        Vector2 Forward() => ForwardOf(heading);
        var pos = start + new Vector2(-Forward().Y, Forward().X) * startOffset;

        bool asyncFrames = gameFps > 0f;
        double framePeriod = asyncFrames ? 1.0 / gameFps : dt;
        var pipeline = new Queue<float>();
        int delaySteps = (int)MathF.Round(delay / (float)framePeriod);
        for (int i = 0; i < delaySteps; i++) pipeline.Enqueue(0);
        float curvature = 0, lastSteering = 0, lastSteering2 = 0, applied = 0;
        double jitterSum = 0; int jitterN = 0;
        double sumSq = 0; int n = 0;
        double curveInsideSum = 0; int curveInsideN = 0;
        bool wasBraking = false;
        float lastBrakeRelease = -100f;
        bool prevWasCurve = false;
        float prevCurveTarget = 0f;
        float simGrade = 0f;
        float worstInWindow = 0; string worstWhere = ""; float windowStart = 0;
        int pending = 0;
        float changeStart = float.NaN;
        // With a set speed the truck's speed is no longer fixed: speed control works the pedals of a simple truck
        // (1.4 m/s2 at full throttle, 7 m/s2 at full brake, rolling and air drag, pedals acting with a 0.4 s lag).
        SpeedKeeper? cruise = setSpeed > 0 ? new SpeedKeeper { SetSpeed = setSpeed } : null;
        float throttle = 0, brake = 0;
        // A vehicle ahead in the same lane (a 4.6 m car), if asked for: it starts this far ahead and drives the speed given for each moment.
        const float leadLength = 4.6f, leadWidth = 1.85f;
        float leadS = float.NaN;

        // Asynchronous game-frame state when gameFps > 0 (a 100 Hz control loop reading frames produced at gameFps).
        var frameClock = asyncFrames ? new FrameClock() : null;
        double gameTime = 0, nextGameFrame = framePeriod;
        ulong pubFrame = 1, pubSimUs = 0;
        Vector2 pubPos = pos, pubForward = Forward();
        float pubSpeed = speed, pubYawRate = 0, pubApplied = 0, pubLeadS = float.NaN;
        float cmdSteer = 0, cmdThrottle = 0, cmdBrake = 0;

        if (chooser != null) keeper.RouteChooser = chooser;
        else if (plan != null) keeper.RouteChooser = lane => plan.MotorwayContinuation(lane) ?? plan.BestSuccessor(lane);
        NavAdvice advice = default; float adviceAt = -1; int routeChange = 0; float routeChangeSince = 0; string lastManeuver = "", lastAdviceKey = "";
        frameClock?.Step(pubFrame, pubSimUs);
        var o = keeper.Update(pos, height, Forward(), speed, asyncFrames ? 0f : dt, trailerLength: trailerLength);
        if (!keeper.TryEngage(o)) { result.Ended = "could not engage at the start position"; result.EndPosition = pos; return result; }

        int totalTicks = (int)MathF.Ceiling(seconds / dt);
        for (int tick = 0; tick < totalTicks; tick++)
        {
            float t = tick * dt;
            float ctrlDt = dt;
            float speedDt = -1f;
            Vector2 readPos = pos, readForward = Forward();
            float readSpeed = speed, readYawRate = speed * curvature, readApplied = applied, readLeadS = leadS;

            if (asyncFrames)
            {
                while (nextGameFrame <= t + 1e-9)
                {
                    float fdt = (float)framePeriod;
                    gameTime = nextGameFrame;
                    nextGameFrame += framePeriod;
                    pipeline.Enqueue(cmdSteer);
                    applied = pipeline.Dequeue();
                    curvature += (truckGain * applied - curvature) * (lag > 0 ? 1 - MathF.Exp(-fdt / lag) : 1);
                    heading += speed * curvature * fdt;
                    var fwd = ForwardOf(heading);
                    pos += fwd * (speed * fdt);
                    if (cruise != null)
                    {
                        throttle += (cmdThrottle - throttle) * (1 - MathF.Exp(-fdt / 0.4f));
                        brake += (cmdBrake - brake) * (1 - MathF.Exp(-fdt / 0.4f));
                        float g = (gradeOverride != null ? gradeOverride((float)gameTime) : simGrade) + physicsGradeBias;
                        speed = MathF.Max(0, speed + (throttleAccel * throttle - 14f * brake - coastDrag - aeroDrag * speed * speed - 9.81f * g) * fdt);
                        if (lead is var (_, leadSpeedFn) && !float.IsNaN(leadS))
                            leadS += MathF.Max(0, leadSpeedFn((float)gameTime)) * fdt;
                    }
                    pubFrame++;
                    pubSimUs = (ulong)Math.Round(gameTime * 1e6);
                    pubPos = pos;
                    pubForward = fwd;
                    pubSpeed = speed;
                    pubYawRate = speed * curvature;
                    pubApplied = applied;
                    pubLeadS = leadS;
                    result.Meters += speed * fdt;
                    result.MaxLateralAcceleration = MathF.Max(result.MaxLateralAcceleration, MathF.Abs(curvature) * speed * speed);
                }
                var step = frameClock!.Step(pubFrame, pubSimUs);
                ctrlDt = step.ControllerDt;
                speedDt = step.SpeedDt;
                readPos = pubPos; readForward = pubForward; readSpeed = pubSpeed;
                readYawRate = pubYawRate; readApplied = pubApplied; readLeadS = pubLeadS;
            }

            float readHeight = keeper.Route != null ? keeper.Route.Sample(o.S).Height : (o.Lane?.Heights[0] ?? height);
            o = keeper.Update(readPos, readHeight, readForward, readSpeed, ctrlDt, readYawRate, readApplied, learnDt: asyncFrames ? ctrlDt : -1f, trailerLength: trailerLength);
            if (!keeper.Engaged)
            {
                result.Ended = (keeper.DisengageReason ?? "disengaged") + $" (offset {o.Offset:0.00} m, angle {o.Angle * 180 / MathF.PI:0.0} deg, lane curvature {o.Curvature:0.0000}, speed {readSpeed * 3.6f:0} km/h, on {(o.Lane?.Road is RoadShape rs ? "road " + rs.Look?.Token : o.Lane?.Prefab != null ? "junction " + TruckPilot.Map.Scs.Token.ToString(o.Lane.Prefab.Model) + " path " + o.Lane.CurveIndex : "?")})";
                break;
            }
            result.StopReason ??= keeper.TakeStopReason();
            result.EndRouteAhead = o.RouteAhead;
            // A request stays on, like a blinker left on, until the change can start (or 20 s have passed).
            if (pending < (laneChanges?.Length ?? 0) && t >= laneChanges![pending].Time)
            {
                var (time, direction) = laneChanges[pending];
                var answer = keeper.RequestLaneChange(direction, readPos, readForward);
                bool wait = answer is LaneChangeResult.InJunction or LaneChangeResult.Busy or LaneChangeResult.TooSlow or LaneChangeResult.LaneEndsSoon or LaneChangeResult.BendAhead && t < time + 20f;
                if (!wait)
                {
                    if (answer == LaneChangeResult.Started) changeStart = t;
                    result.LaneChanges.Add($"{time:0}s {(direction < 0 ? "left" : "right")} from lane {o.Lane?.Slot.Number}/{o.Lane?.Slot.Count}: {answer} at {t:0.0}s");
                    pending++;
                }
            }
            // With a route: the lane changes it needs, as Navigate on Autopilot does them (see Autopilot), and arriving.
            var upcoming = plan != null && !keeper.ChangingLanes ? keeper.Route?.NextMotorwayChange(plan, o.S) : null;
            if (plan != null && t - adviceAt >= 0.2f && o.Lane is Lane here)
            {
                adviceAt = t;
                advice = plan.Advise(here, LaneGraph.Along(here, readPos));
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
                var crossing = upcoming is { } move && move.Due(readSpeed, keeper.LaneChangeSeconds) ? upcoming : null;
                int want = advice.OnRoute ? crossing?.Direction ?? Math.Sign(advice.LaneChange) : 0;
                float leadDistance = Math.Clamp(readSpeed * 45f, 250f, 1500f) * Math.Max(1, Math.Abs(advice.LaneChange));
                if (want != 0 && !keeper.ChangingLanes && (crossing != null || (advice.ChangeHere && advice.Deadline < leadDistance
                    && advice.Deadline > readSpeed * keeper.LaneChangeSeconds && RoutePlan.IsHighway(here))))
                {
                    if (routeChange != want) { routeChange = want; routeChangeSince = t; }
                    var answer = keeper.RequestLaneChange(want, readPos, readForward, crossing);
                    if (answer == LaneChangeResult.Started || t - routeChangeSince > 30f)
                    {
                        if (answer == LaneChangeResult.Started) changeStart = t;
                        result.RouteEvents.Add(FormattableString.Invariant($"{t,6:0.0}s {result.Meters / 1000,6:0.00} km  route lane change {(want < 0 ? "left" : "right")}: {answer} ({crossing?.EndsIn ?? advice.Deadline:0} m before the last place) from {Where(here)} #{here.Index} [{plan.How[here.Index]} -> #{plan.Step[here.Index]}]"));
                        routeChange = 0;
                    }
                }
                else routeChange = 0;
            }
            if (keeper.TakeCompletedLaneChange() != 0)
            {
                if (!float.IsNaN(changeStart)) { result.LaneChangeDurations.Add(t - changeStart); changeStart = float.NaN; }
                result.LaneChanges.Add($"   done at {t:0.0}s in lane {o.Lane?.Slot.Number}/{o.Lane?.Slot.Count}, {MathF.Abs(o.Offset):0.00} m from its center");
            }

            if (cruise != null)
            {
                LeadVehicle? ahead = null;
                if (lead is var (startGap, leadSpeed) && keeper.Route is LaneRoute route)
                {
                    if (float.IsNaN(leadS)) { leadS = o.S + TrafficLogic.FrontOverhang + startGap + leadLength / 2; pubLeadS = readLeadS = leadS; }
                    if (!asyncFrames) { leadS += MathF.Max(0, leadSpeed(t)) * dt; readLeadS = leadS; }
                    route.Extend(readLeadS, 30f);
                    var (p, d, h) = route.Sample(readLeadS);
                    var picture = TrafficLogic.Assess(route, o.S, o.Offset, readSpeed, [new RoadUser(p, h, d, MathF.Max(0, leadSpeed(t)), leadLength, leadWidth)]);
                    ahead = picture.Lead;
                    float gap = readLeadS - leadLength / 2 - (o.S + TrafficLogic.FrontOverhang);
                    result.MinGap = MathF.Min(result.MinGap, gap); result.EndGap = gap;
                    if (ahead != null) result.SecondsFollowing += dt;
                }
                simGrade = gradeOverride != null ? gradeOverride(t) : (keeper.Route != null ? keeper.Route.GradeAt(o.S, 16f) : 0f);
                var want = cruise.Update(readSpeed, ctrlDt, keeper.Route, o.S, ahead, speedDt: speedDt, stopDistance: result.StopReason != null ? MathF.Max(0f, o.RouteAhead - 5f) : null, forceStop: result.StopReason != null, grade: gradeOverride != null ? simGrade : null, crossing: upcoming);
                if (asyncFrames) { cmdThrottle = want.Throttle; cmdBrake = want.Brake; }
                else
                {
                    throttle += (want.Throttle - throttle) * (1 - MathF.Exp(-dt / 0.4f));
                    brake += (want.Brake - brake) * (1 - MathF.Exp(-dt / 0.4f));
                    speed = MathF.Max(0, speed + (throttleAccel * throttle - 14f * brake - coastDrag - aeroDrag * speed * speed - 9.81f * (simGrade + physicsGradeBias)) * dt);
                }
                bool isBraking = want.Brake > 0.005f;
                if (isBraking && t > settle)
                {
                    result.BrakeSeconds += dt;
                    if (!wasBraking)
                    {
                        result.BrakeOnsets++;
                        if (t - lastBrakeRelease < 1.0f) result.BrakeChatter++;
                    }
                }
                else if (!isBraking && wasBraking)
                {
                    lastBrakeRelease = t;
                }
                wasBraking = isBraking;
                if (want.Limiter == SpeedLimiter.Curve && t > settle)
                {
                    if (prevWasCurve) result.MaxCurveTargetJump = MathF.Max(result.MaxCurveTargetJump, MathF.Abs(want.Target - prevCurveTarget));
                    prevWasCurve = true;
                    prevCurveTarget = want.Target;
                }
                else prevWasCurve = false;
                if (trace != null && (int)(t / 0.5f) != (int)((t - dt) / 0.5f)) trace(FormattableString.Invariant($"{t,6:0.0} s {o.S,7:0} v {readSpeed * 3.6f,5:0.0} tgt {want.Target * 3.6f,6:0.0} {want.Limiter,-8} want {want.WantedAcceleration,5:0.00} thr {want.Throttle:0.00} brk {want.Brake:0.00} curvT {o.Curvature:0.0000} lat {curvature * readSpeed * readSpeed:0.00} off {o.Offset - o.Reference:0.00} lane {o.Lane?.Slot.Number}"));
                if (t > 60f) { result.LateMinSpeed = MathF.Min(result.LateMinSpeed, readSpeed); result.LateMaxSpeed = MathF.Max(result.LateMaxSpeed, readSpeed); }
                result.MaxThrottleBrakeOverlap = MathF.Max(result.MaxThrottleBrakeOverlap, MathF.Min(want.Throttle, want.Brake));
                result.MinSpeed = MathF.Min(result.MinSpeed, readSpeed); result.MaxSpeed = MathF.Max(result.MaxSpeed, readSpeed); result.MaxBrake = MathF.Max(result.MaxBrake, want.Brake);
            }
            if (t > settle) { jitterSum += MathF.Abs(o.Steering - 2 * lastSteering + lastSteering2); jitterN++; }
            lastSteering2 = lastSteering;
            if (asyncFrames) cmdSteer = o.Steering;
            else
            {
                pipeline.Enqueue(o.Steering);
                applied = pipeline.Dequeue();
                curvature += (truckGain * applied - curvature) * (lag > 0 ? 1 - MathF.Exp(-dt / lag) : 1);
                heading += speed * curvature * dt;
                pos += Forward() * (speed * dt);
                result.Meters += speed * dt;
                result.MaxLateralAcceleration = MathF.Max(result.MaxLateralAcceleration, MathF.Abs(curvature) * speed * speed);
            }

            result.Seconds = t;
            result.MaxSteering = MathF.Max(result.MaxSteering, MathF.Abs(o.Steering));
            result.MaxSteeringRate = MathF.Max(result.MaxSteeringRate, MathF.Abs(o.Steering - lastSteering) / dt);
            lastSteering = o.Steering;
            if (t >= settle)
            {
                float a = MathF.Abs(o.Offset - o.Reference);
                result.MaxOffset = MathF.Max(result.MaxOffset, a);
                sumSq += a * a; n++;
                if (o.LaneChange == 0 && MathF.Abs(o.Curvature) > 0.0025f && o.Lane != null)
                {
                    int curbSide = (o.Lane.Road?.Road.LeftHandTraffic ?? false) ? -1 : 1;
                    bool hasCurbLane = map.HasAdjacentLane(o.Lane, readPos, readForward, readHeight, curbSide);
                    if (hasCurbLane)
                        result.RightLaneCurveMaxOffset = MathF.Max(result.RightLaneCurveMaxOffset, MathF.Abs(o.Offset));
                    else
                    {
                        float outOff = o.Offset * MathF.Sign(o.Curvature); // + = outside of bend
                        result.CurveOutsideMax = MathF.Max(result.CurveOutsideMax, outOff);
                        int insideDir = o.Curvature > 0 ? -1 : 1;
                        if (map.HasOppositeAdjacentLane(o.Lane, readPos, readForward, readHeight, insideDir))
                            result.OncomingCurveInsideMax = MathF.Max(result.OncomingCurveInsideMax, -outOff);
                        else
                        {
                            curveInsideSum += -outOff;
                            curveInsideN++;
                        }
                    }
                }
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
            if (tick % 20 == 0) result.Trace.Add(pos);
        }
        result.RmsOffset = n > 0 ? (float)Math.Sqrt(sumSq / n) : 0;
        result.CurveInsideMean = curveInsideN > 0 ? (float)(curveInsideSum / curveInsideN) : 0f;
        result.EndPosition = pos;
        result.LearnedGain = keeper.SteeringGain;
        result.EndSpeed = speed;
        result.SteeringJitter = jitterN > 0 ? (float)(jitterSum / jitterN) : 0;
        return result;
    }

    /// <summary>
    /// Runs SpeedKeeper in a 100 Hz control loop fed by game frames at <paramref name="gameFps"/> via <see cref="FrameClock"/>,
    /// returning how many seconds brake output takes to ramp from 0 to 0.30 after a sudden stopped vehicle appears ahead.
    /// </summary>
    public static float MeasureBrakeBuildUp(float gameFps)
    {
        const float dt = 0.01f;
        const float speed = 22f;
        var cruise = new SpeedKeeper { SetSpeed = speed };
        var clock = new FrameClock();
        double framePeriod = 1.0 / gameFps;
        double gameTime = 0, nextGameFrame = framePeriod;
        ulong pubFrame = 1, pubSimUs = 0;
        clock.Step(pubFrame, pubSimUs);
        cruise.Update(speed, 0f, null, 0f, speedDt: 0f);

        const float triggerAt = 0.51f;
        float brakeStartedAt = float.NaN;
        for (int tick = 1; tick <= 300; tick++)
        {
            float t = tick * dt;
            while (nextGameFrame <= t + 1e-9)
            {
                gameTime = nextGameFrame;
                nextGameFrame += framePeriod;
                pubFrame++;
                pubSimUs = (ulong)Math.Round(gameTime * 1e6);
            }
            var step = clock.Step(pubFrame, pubSimUs);
            LeadVehicle? lead = t >= triggerAt ? new LeadVehicle(30f, 0f) : null;
            var o = cruise.Update(speed, step.ControllerDt, null, 0f, lead, speedDt: step.SpeedDt);
            if (t >= triggerAt && float.IsNaN(brakeStartedAt) && o.Brake > 0.005f) brakeStartedAt = t;
            if (!float.IsNaN(brakeStartedAt) && o.Brake >= 0.30f) return t - triggerAt;
        }
        return float.NaN;
    }
}
