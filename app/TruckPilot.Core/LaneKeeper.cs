using System.Numerics;
using TruckPilot.Map;

namespace TruckPilot.Core;

/// <summary>What lane keeping knows and wants in one control tick.</summary>
public readonly record struct LaneKeepOutput(
    bool HasLane,           // the truck is on a known lane
    float Offset,           // m, + = right of the lane center
    float Angle,            // rad, + = pointing right of the lane
    float Curvature,        // 1/m of the lane ahead, + = left
    float Steering,         // -1..1, + = left; 0 unless engaged
    float RouteAhead,       // m of known route in front of the truck
    Lane? Lane)
{
    /// <summary>Where the truck should be right now, m from the lane center (not 0 only during a lane change).</summary>
    public float Reference { get; init; }
    /// <summary>-1 = changing to the left lane, +1 = to the right lane, 0 = keeping the lane.</summary>
    public int LaneChange { get; init; }
    public float LaneChangeProgress { get; init; }
    /// <summary>Distance along the route, m.</summary>
    public float S { get; init; }
}

public enum LaneChangeResult { Started, NotEngaged, Busy, TooSlow, InJunction, NoLaneThere, LaneEndsSoon, BendAhead }

/// <summary>
/// Keeps the truck on the center of its lane.
///
/// Steering is the curvature the truck should drive, divided by how much curvature one unit of steering gives:
///   curvature = lane curvature a moment ahead (feed-forward) + k1 * offset + k2 * heading error + ki * sum of offset
/// The feedback gains are set so the truck returns to the lane center like a well-damped spring with the same
/// settling time at every speed. The sum term removes a steady offset (a truck that pulls to one side).
/// How much the truck turns per unit of steering is learned while driving, from the turn rate the game reports,
/// so a different truck, trailer or load does not need its own tuning.
/// </summary>
public sealed class LaneKeeper(LaneMap map)
{
    /// <summary>
    /// Curvature (1/m) per unit of steering input. Starts at the value measured in-game with the user's truck
    /// (0.188 at 80 km/h) and is then corrected from the measured turn rate while lane keeping is on.
    /// </summary>
    public float SteeringGain = 0.188f;
    public bool LearnSteeringGain = true;
    /// <summary>How fast the truck returns to the lane center, rad/s (0.90 = crisp curve tracking without wobble or lateral spikes).</summary>
    public float Stiffness = 0.90f;
    public float Damping = 1.05f;
    /// <summary>Strength of the term that removes a steady offset, relative to the spring.</summary>
    public float IntegralRatio = 0.25f;
    /// <summary>The lane's curvature is read this many seconds ahead, to make up for steering, filter and vehicle lag.</summary>
    public float PreviewSeconds = 0.34f;
    public float MaxLateralAcceleration = 4.5f;     // m/s^2, comfort and rollover limit for the commanded curve
    public float MaxSteering = 0.85f;
    public float MaxSteeringRate = 0.45f;           // per second at highway speed (smooth, no sudden wheel flicks)
    public float LowSpeedMaxSteeringRate = 1.1f;    // per second at <= 10 m/s for tight turns & roundabouts
    private const float EngageRampSeconds = 0.75f;  // gently ramps steering authority & rate on engage so the wheel glides smoothly to center without drifting wide
    private const float Backlash = 0.0005f;         // ignores changes smaller than this, so noise can't dither the wheel

    /// <summary>Beyond these the truck is not "in the lane" any more: lane keeping must not engage, and hands back if engaged.</summary>
    public const float MaxOffset = 2.6f, MaxAngle = 0.50f;

    public LaneRoute? Route { get; private set; }
    /// <summary>Navigation: picks which way the route goes where lanes part (null = straight on).</summary>
    public Func<Lane, Lane?>? RouteChooser
    {
        get => _chooser;
        set
        {
            _chooser = value;
            if (Route == null) return;
            Route.Choose = value;
            Route.Rechoose(_pose.S);
            // Traffic and curve preview use this route again before the next steering tick.
            Route.Extend(_pose.S, PreviewDistance(_speed));
        }
    }
    private Func<Lane, Lane?>? _chooser;
    /// <summary>True while a lane change is under way.</summary>
    public bool ChangingLanes => _changeDirection != 0;
    public int LaneChangeDirection => _changeDirection;
    public bool AbortingLaneChange => _abortingChange;
    public float CurrentSteering => _steering;
    public float CurrentS => _pose.S;
    public float CurrentOffset => _pose.Offset;
    public Lane? CurrentLane => _pose.Lane;
    public bool Engaged { get; private set; }
    public string? DisengageReason { get; private set; }
    /// <summary>
    /// With true, a lane that ends or a truck far off its lane does not switch lane keeping off: it goes on steering as
    /// well as it can and reports why through <see cref="TakeStopReason"/>, so the truck can be stopped under control.
    /// </summary>
    public bool StopInsteadOfHandBack { get; set; }
    private const float LaneEndBraking = 2.5f;      // m/s^2, how hard the truck may have to brake to stop before the lane's end
    private const float BlindSteeringRate = 0.3f;   // per second
    private string? _stopReason;
    private float _blindSteering, _blindTarget;
    private float _steering, _integral, _xFiltered, _yFiltered, _curvFiltered, _prevCurv, _curvRate, _engageTime;
    // Smooth human-like curve apex bias (+ = right): gently hugs the inside of curves when no lane exists on the curb side.
    private float _curveBias, _curveBiasRate, _curveBiasTarget;
    private const float CurveBiasOmega = 1.4f;
    // Speed-bucketed gain estimates (low ~10 m/s, high ~22 m/s) so slow city/ramp turns don't corrupt highway gain.
    private double _sxxLow, _sxyLow, _sxxHigh, _sxyHigh;
    private float _gainLow = 0.188f, _gainHigh = 0.188f;

    // lane change: the truck is already assigned to the new lane, and the place it should be slides from where it
    // was (about one lane width off) to the new lane's center along a smooth S-shaped curve.
    public const float DefaultLaneChangeSeconds = 5.5f;
    public float LaneChangeSeconds = DefaultLaneChangeSeconds;
    private int _changeDirection, _completedChange;
    private bool _abortingChange;
    private float _changeFrom, _changeTime, _changeDuration = DefaultLaneChangeSeconds;
    private Lane? _changeOriginLane;
    private LaneRoute? _changeOriginRoute;
    private RoutePose _pose;
    private float _error, _errorRate, _speed;
    private static float PreviewDistance(float speed) => MathF.Max(360f, speed * speed * 1.15f + 60f);

    /// <summary>Can lane keeping be switched on right now?</summary>
    public static bool CanEngage(in LaneKeepOutput o) => o.HasLane && MathF.Abs(o.Offset) <= 1.8f && MathF.Abs(o.Angle) <= 0.2f && o.RouteAhead > 30f;

    /// <param name="currentSteering">Steering the truck has right now; lane keeping starts from it, so engaging in a curve doesn't jerk.</param>
    public bool TryEngage(in LaneKeepOutput last, float currentSteering = 0)
    {
        if (!CanEngage(last)) return false;
        Engaged = true;
        DisengageReason = _stopReason = null;
        _steering = Math.Clamp(currentSteering, -MaxSteering, MaxSteering);
        _integral = 0;
        _curveBias = _curveBiasRate = _curveBiasTarget = 0;
        _xFiltered = _yFiltered = 0;
        _curvFiltered = last.Curvature;
        _prevCurv = last.Curvature;
        _curvRate = 0;
        _engageTime = 0;
        return true;
    }

    public void Disengage(string reason)
    {
        if (Engaged) DisengageReason = reason;
        Engaged = false;
        _steering = 0;
        _integral = 0;
        _curveBias = _curveBiasRate = _curveBiasTarget = 0;
        _curvRate = 0;
        _changeDirection = 0;
        _completedChange = 0;
        _abortingChange = false;
        _changeOriginLane = null;
        _changeOriginRoute = null;
        _xFiltered = _yFiltered = 0;
        _engageTime = 0;
    }

    /// <summary>Why the truck has to be stopped (see <see cref="StopInsteadOfHandBack"/>), reported once; otherwise null.</summary>
    public string? TakeStopReason() { string? r = _stopReason; _stopReason = null; return r; }

    /// <summary>Steering while the truck stops without a lane to follow: goes over to the bend the last known lane had, and stays there.</summary>
    public float SteerBlind(float dt)
    {
        float step = BlindSteeringRate * (float.IsFinite(dt) ? Math.Clamp(dt, 0f, 0.1f) : 0f);
        return _blindSteering += Math.Clamp(_blindTarget - _blindSteering, -step, step);
    }

    private void LoseLane()
    {
        if (StopInsteadOfHandBack) _stopReason ??= "lost the lane";
        Disengage("lost the lane");
    }

    /// <summary>The direction of a lane change that has just finished (-1 or +1), reported once; otherwise 0.</summary>
    public int TakeCompletedLaneChange() { int c = _completedChange; _completedChange = 0; return c; }

    /// <summary>The lane next to the one the truck is in (-1 = left, +1 = right, as the driver sees it), if the road has one.</summary>
    public Lane? AdjacentLane(int direction) => Route != null && _pose.Lane != null ? map.AdjacentLane(_pose.Lane, direction) : null;

    public int LaneChangeBlocker(TrafficPicture traffic, int direction, MotorwayChange? crossing) =>
        crossing?.Direction == direction || AdjacentLane(direction) != null ? traffic.Blocker(direction) : -1;

    /// <summary>Lateral distance (m, positive = right) to the adjacent lane on the given side, or null if none.</summary>
    public float? AdjacentLaneOffset(int direction)
    {
        if (_pose.Lane?.Road == null || AdjacentLane(direction) is not Lane nb) return null;
        float d = nb.Slot.Offset - _pose.Lane.Slot.Offset;
        return _pose.Lane.Slot.WithItem ? d : -d;
    }

    /// <summary>Aborts an early lane change back into the original lane (e.g. if a vehicle cuts into the target lane).</summary>
    public bool TryAbortLaneChange(Vector2 position, Vector2 forward)
    {
        if (!Engaged || _changeDirection == 0 || _abortingChange || _changeTime > _changeDuration * 0.45f) return false;
        Lane? back = AdjacentLane(-_changeDirection) ?? _changeOriginLane;
        if (back == null) return false;
        var route = _changeOriginRoute ?? new LaneRoute(map, back) { Choose = _chooser };
        // Extend before Track when falling back to _changeOriginLane in case the truck already crossed onto the next lane piece.
        route.Extend(0f, MathF.Max(320f, _speed * _speed + 60f));
        if (route.Track(position, forward, 7f) is not RoutePose pose) return false;
        route.Extend(pose.S, MathF.Max(320f, _speed * _speed + 60f));
        if (route.Length - pose.S < MathF.Max(25f, _speed * 2.5f)) return false;
        Route = route;
        _pose = pose;
        _changeOriginLane = null;
        _changeOriginRoute = null;
        _abortingChange = true;
        _changeDirection = -_changeDirection;
        _changeFrom = pose.Offset;
        _changeDuration = Math.Clamp(MathF.Abs(pose.Offset) / 1.5f, 1.4f, 3.5f);
        _changeTime = 0;
        _integral = 0;
        return true;
    }

    /// <summary>Starts a change into the next lane. <paramref name="direction"/>: -1 = left, +1 = right.</summary>
    public LaneChangeResult RequestLaneChange(int direction, Vector2 position, Vector2 forward, MotorwayChange? crossing = null)
    {
        if (!Engaged || Route == null) return LaneChangeResult.NotEngaged;
        if (_changeDirection != 0) return LaneChangeResult.Busy;
        if (_speed < 8f) return LaneChangeResult.TooSlow;
        if (crossing is { } pending && (pending.Direction != direction || pending.OpensIn > 0)) return LaneChangeResult.InJunction;
        LaneRoute route;
        if (crossing is { Merge: false } exit)
            route = Route.IntoOpening(exit, _pose.S);
        else
        {
            if (_pose.Lane?.Road == null) return LaneChangeResult.InJunction;
            if (AdjacentLane(direction) is not Lane target) return LaneChangeResult.NoLaneThere;
            if (crossing is { } merge && target != merge.Target) return LaneChangeResult.InJunction;
            route = new LaneRoute(map, target) { Choose = _chooser };
        }
        if (route.Track(position, forward, 7f) is not RoutePose pose) return LaneChangeResult.NoLaneThere;
        float duration = LaneChangeSeconds;
        if (crossing is { } change)
        {
            if (-direction * pose.Offset < 2f) return LaneChangeResult.NoLaneThere;
            duration = MathF.Min(duration, (change.EndsIn - 4f) / _speed);
            if (duration < 3f) return LaneChangeResult.LaneEndsSoon;
        }
        float needed = _speed * duration + 60f;
        route.Extend(pose.S, Math.Max(needed, MathF.Max(320f, _speed * _speed + 60f)));
        if (route.Length - pose.S < needed) return LaneChangeResult.LaneEndsSoon;
        // Not into a sharp bend (a junction right behind the end of the road): the change would still be under way there.
        for (float d = 0; d <= (crossing == null ? needed : _speed * duration); d += 5f)
        {
            if (MathF.Abs(route.CurvatureAt(pose.S + d, 8f)) * _speed * _speed <= 2.0f) continue;
            if (crossing == null || (d - 4f) / _speed < 3f) return LaneChangeResult.BendAhead;
            duration = (d - 4f) / _speed;
            break;
        }
        _changeOriginLane = _pose.Lane;
        _changeOriginRoute = crossing != null ? Route : null;
        _abortingChange = false;
        Route = route;
        _pose = pose;
        _changeDirection = direction;
        _changeFrom = pose.Offset;
        _changeDuration = duration;
        _changeTime = 0;
        _integral = 0;
        return LaneChangeResult.Started;
    }

    /// <summary>Where the truck should be <paramref name="time"/> seconds into a lane change, m from the new lane's center, with its first two rates of change.</summary>
    private (float Offset, float Rate, float Acceleration) ChangeReference(float time)
    {
        if (_changeDirection == 0) return (0, 0, 0);
        float T = MathF.Max(0.5f, _changeDuration), u = Math.Clamp(time / T, 0, 1), u2 = u * u, u3 = u2 * u;
        float smooth = 10 * u3 - 15 * u3 * u + 6 * u3 * u2;         // 0 to 1 with no jerk at either end
        float rate = (30 * u2 - 60 * u3 + 30 * u2 * u2) / T;
        float acceleration = (60 * u - 180 * u2 + 120 * u3) / (T * T);
        return (_changeFrom * (1 - smooth), -_changeFrom * rate, -_changeFrom * acceleration);
    }

    /// <summary>
    /// Where the truck is expected to be <paramref name="secondsAhead"/> from now, m from the route line (+ = right):
    /// the lane-change curve, plus today's error dying away the way the controller removes it. Used to draw the path.
    /// </summary>
    public float PredictOffset(float secondsAhead)
    {
        float w = Stiffness, t = secondsAhead;
        float error = (_error + (_errorRate + w * _error) * t) * MathF.Exp(-w * t);
        float bErr = _curveBias - _curveBiasTarget;
        float predBias = _curveBiasTarget + (bErr + (_curveBiasRate + CurveBiasOmega * bErr) * t) * MathF.Exp(-CurveBiasOmega * t);
        return ChangeReference(_changeTime + t).Offset + predBias + error;
    }

    /// <param name="position">Truck position in the map plane (x = east, y = south).</param>
    /// <param name="forward">Unit vector the truck points along, same plane.</param>
    /// <param name="speed">m/s.</param>
    /// <param name="dt">Seconds since the last call.</param>
    /// <param name="yawRate">Measured turn rate, rad/s, positive = turning left.</param>
    /// <param name="totalSteering">Steering the truck is getting right now (driver's wheel plus ours), positive = left.</param>
    /// <param name="slipAngle">Velocity direction minus chassis heading, rad (+ = moving right of nose). Removes wheelbase/tire slip drift in curves.</param>
    /// <param name="trailerLength">Approximate coupled trailer length behind the tractor (m, 0 if bobtail); reduces inside curve bias to account for trailer off-tracking.</param>
    public LaneKeepOutput Update(Vector2 position, float height, Vector2 forward, float speed, float dt, float yawRate = 0, float totalSteering = 0, float learnDt = -1f, float slipAngle = 0f, float trailerLength = 0f)
    {
        // While engaged the truck sticks to its route. While not, the route follows wherever the driver goes.
        RoutePose? pose = Route?.Track(position, forward);
        bool relocate = pose == null || (!Engaged && (MathF.Abs(pose.Value.Offset) > LaneLayout.LaneWidth / 2 || MathF.Abs(pose.Value.Angle) > 1f));
        if (relocate)
        {
            if (Engaged && pose == null) LoseLane();
            if (!Engaged)
            {
                Route = map.Locate(position.X, position.Y, forward, height) is LaneMatch m ? new LaneRoute(map, m.Lane) { Choose = _chooser } : null;
                pose = Route?.Track(position, forward);
            }
        }
        if (Route == null || pose is not RoutePose p) return new LaneKeepOutput(false, 0, 0, 0, 0, 0, null);
        _pose = p;

        float v = MathF.Abs(speed);
        _speed = v;
        Route.Extend(p.S, PreviewDistance(v));
        Route.TrimBefore(p.S, TrafficLogic.RearHistory(trailerLength, LaneChangeSeconds));
        float ahead = Route.Length - p.S;
        float curvWindow = Math.Clamp(v * 0.35f, 3.5f, 8f);
        float curvature = Route.CurvatureAt(p.S + v * PreviewSeconds, curvWindow);

        float vGain = MathF.Max(v, 5f);
        float stepDt = float.IsFinite(dt) && dt > 0 ? Math.Clamp(dt, 0f, 0.1f) : 0f;
        if (_changeDirection != 0) _changeTime += stepDt;
        var changeRef = ChangeReference(_changeTime);
        int changing = _changeDirection;
        float progress = changing != 0 ? Math.Clamp(_changeTime / MathF.Max(0.5f, _changeDuration), 0, 1) : 0;
        if (changing != 0 && progress >= 1) { if (!_abortingChange) _completedChange = changing; _changeDirection = 0; _abortingChange = false; _changeOriginLane = null; _changeOriginRoute = null; }

        // Human-like curve positioning: hug the inside of bends slightly unless there is a lane on the curb side
        // (right in RHT, left in LHT — where a driver sticks to the middle) or a lane change is active.
        // Looks ~1.4 s ahead to compensate for the 2nd-order filter's settling lag so S-bends release before exit,
        // never biases into an oncoming lane, and scales down for trailer off-tracking.
        float targetBias = 0f;
        if (Engaged && changing == 0 && v > 5f)
        {
            int curbSide = (p.Lane.Road?.Road.LeftHandTraffic ?? false) ? -1 : 1;
            bool hasCurbSideLane = map.HasAdjacentLane(p.Lane, p.Closest, p.Direction, height, curbSide);
            if (!hasCurbSideLane)
            {
                float look = Math.Clamp(v * (2f / CurveBiasOmega), 12f, 42f);
                float biasCurv = 0.15f * Route.CurvatureAt(p.S, 12f)
                               + 0.45f * Route.CurvatureAt(p.S + look * 0.5f, 12f)
                               + 0.40f * Route.CurvatureAt(p.S + look, 12f);
                float absCurv = MathF.Abs(biasCurv);
                float kMag = MathF.Max(0f, absCurv - 0.0008f);
                if (kMag > 0f)
                {
                    int insideDir = biasCurv > 0f ? -1 : 1; // left bend -> inside is left (-1); right bend -> inside is right (+1)
                    float frac = kMag / (kMag + 0.0045f);
                    float laneMargin = Math.Clamp((p.Lane.Width - 2.9f) * 0.25f, 0.08f, 0.36f);
                    float maxBias;
                    if (insideDir == curbSide)
                    {
                        // Inside is the shoulder/curb side (no lane there).
                        maxBias = laneMargin;
                    }
                    else if (map.HasOppositeAdjacentLane(p.Lane, p.Closest, p.Direction, height, insideDir))
                    {
                        // Never hug toward an oncoming traffic lane on a two-way road.
                        maxBias = 0f;
                    }
                    else
                    {
                        // Inside is the non-curb side on a divided/one-way road; leave extra room if a passing lane exists there.
                        bool hasInnerSameLane = map.HasAdjacentLane(p.Lane, p.Closest, p.Direction, height, insideDir);
                        maxBias = laneMargin * (hasInnerSameLane ? 0.50f : 0.80f);
                    }
                    // Account for trailer inward off-tracking (~0.5 * L_eff^2 * |k|): with a trailer attached, reduce bias
                    // smoothly and drop to 0 on tight bends (< ~60 m radius) so the trailer rear never clips the inner curb.
                    float trailerScale = 1f;
                    if (trailerLength > 1f)
                    {
                        float effL = Math.Clamp(trailerLength * 0.60f, 3.5f, 8.5f);
                        float offtrack = 0.5f * effL * effL * absCurv;
                        float radiusFade = Math.Clamp((0.017f - absCurv) / 0.007f, 0f, 1f);
                        trailerScale = Math.Clamp(1f - offtrack / MathF.Max(laneMargin * 1.6f, 0.25f), 0f, 1f) * radiusFade;
                    }
                    else
                    {
                        trailerScale = 1f / (1f + MathF.Max(0f, absCurv - 0.025f) * 20f);
                    }
                    targetBias = insideDir * maxBias * frac * trailerScale;
                }
            }
        }
        _curveBiasTarget = targetBias;
        float biasAccel = 0f;
        if (Engaged && stepDt > 0f)
        {
            biasAccel = Math.Clamp(CurveBiasOmega * CurveBiasOmega * (targetBias - _curveBias) - 2f * CurveBiasOmega * _curveBiasRate, -0.45f, 0.45f);
            _curveBiasRate = Math.Clamp(_curveBiasRate + biasAccel * stepDt, -0.35f, 0.35f);
            _curveBias = Math.Clamp(_curveBias + _curveBiasRate * stepDt, -0.40f, 0.40f);
        }
        else if (!Engaged)
        {
            _curveBias = _curveBiasRate = 0f;
        }

        float reference = changeRef.Offset + _curveBias;
        float referenceRate = changeRef.Rate + _curveBiasRate;
        float referenceAcceleration = changeRef.Acceleration + biasAccel;
        float error = p.Offset - reference;                 // distance from where the truck should be right now
        float slip = float.IsFinite(slipAngle) ? Math.Clamp(slipAngle, -0.18f, 0.18f) : 0f;
        float angle = p.Angle + slip - referenceRate / vGain; // actual travel direction away from where it should go
        if (!float.IsFinite(error) || !float.IsFinite(angle) || !float.IsFinite(curvature))
        {
            if (Engaged) LoseLane();
            return new LaneKeepOutput(false, 0, 0, 0, 0, 0, null);
        }
        _error = error; _errorRate = vGain * angle;

        if (Engaged)
        {
            float endMargin = MathF.Max(15f, v * 1.5f);
            if (StopInsteadOfHandBack) endMargin = MathF.Max(endMargin, v * v / (2f * LaneEndBraking) + 5f);
            string? trouble = MathF.Abs(error) > MaxOffset ? "too far from the lane center"
                : MathF.Abs(angle) > MaxAngle ? "pointing away from the lane"
                : ahead < endMargin ? "the lane ends" : null;
            if (trouble != null)
            {
                if (StopInsteadOfHandBack) _stopReason ??= trouble;
                else Disengage(trouble);
            }
        }
        if (!Engaged) return new LaneKeepOutput(true, p.Offset, p.Angle, curvature, 0, ahead, p.Lane) { S = p.S };

        if (LearnSteeringGain) Learn(v, yawRate, totalSteering, learnDt < 0 ? stepDt : learnDt);

        _engageTime += stepDt;
        float engageRamp = Math.Clamp(_engageTime / EngageRampSeconds, 0f, 1f);
        float engageEase = engageRamp * engageRamp * (3f - 2f * engageRamp);
        if (stepDt > 0)
        {
            _curvFiltered += (curvature - _curvFiltered) * (1f - MathF.Exp(-stepDt / 0.06f));
            float instCurvRate = (_curvFiltered - _prevCurv) / stepDt;
            _curvRate += (instCurvRate - _curvRate) * (1f - MathF.Exp(-stepDt / 0.25f));
            _prevCurv = _curvFiltered;
        }

        float k1 = Stiffness * Stiffness / (vGain * vGain);
        float k2 = 2 * Damping * Stiffness / vGain;
        float ki = IntegralRatio * Stiffness * k1;
        // Gently ramp lateral centering gain right after engaging so an off-center engage glides smoothly without drifting wide.
        float centerScale = 0.55f + 0.45f * engageEase;
        float maxCurvature = MaxLateralAcceleration / (vGain * vGain);
        // _integral is stored directly in curvature units (1/m) so slowing down for a curve never amplifies stale trim.
        // Stay active in steady bends (removing steady understeer/gain mismatch) while gating buildup on curvature rate
        // (entry/exit transitions) and bleeding quickly only when error opposes stored trim (S-bend sign reversals).
        float rawUnsat = _curvFiltered - referenceAcceleration / (vGain * vGain) + k1 * centerScale * error + k2 * angle + _integral;
        bool saturated = MathF.Abs(rawUnsat) >= maxCurvature || MathF.Abs(rawUnsat / SteeringGain) >= MaxSteering;
        bool windingUp = saturated && MathF.Sign(error) == MathF.Sign(rawUnsat);
        if (stepDt > 0 && _changeDirection == 0 && v > 5f)
        {
            bool opposing = _integral != 0f && MathF.Sign(error) != MathF.Sign(_integral);
            bool reversingBend = MathF.Abs(_curvRate) > 0.004f && _integral != 0f && MathF.Sign(_curvRate) != MathF.Sign(_integral);
            float leakTau = opposing || reversingBend ? 2.0f : 30f;
            _integral *= MathF.Exp(-stepDt / leakTau);
            if (!windingUp && MathF.Abs(error) < 1.5f && engageRamp > 0.5f)
            {
                float steadyW = 1f / (1f + MathF.Pow(MathF.Abs(_curvRate) / 0.004f, 2f));
                _integral = Math.Clamp(_integral + ki * error * steadyW * stepDt, -0.0020f, 0.0020f);
            }
        }
        float wanted = _curvFiltered - referenceAcceleration / (vGain * vGain) + k1 * centerScale * error + k2 * angle + _integral;
        wanted = Math.Clamp(wanted, -maxCurvature, maxCurvature);
        float raw = Math.Clamp(wanted / SteeringGain, -MaxSteering, MaxSteering);
        if (!float.IsFinite(raw)) raw = 0f;

        float target = Math.Clamp(_steering, raw - Backlash, raw + Backlash);
        float normalRate = LowSpeedMaxSteeringRate + (MaxSteeringRate - LowSpeedMaxSteeringRate) * Math.Clamp((v - 10f) / 10f, 0f, 1f);
        // Start with a calm slew rate on engage and smoothly open up to full rate over EngageRampSeconds.
        float rateLimit = 0.22f + (normalRate - 0.22f) * engageEase;
        float maxStep = rateLimit * stepDt;
        _steering += Math.Clamp(target - _steering, -maxStep, maxStep);
        if (!float.IsFinite(_steering)) _steering = 0f;
        _blindSteering = _steering;
        _blindTarget = Math.Clamp(_curvFiltered / SteeringGain, -MaxSteering, MaxSteering);
        return new LaneKeepOutput(true, p.Offset, p.Angle, _curvFiltered, _steering, ahead, p.Lane) { Reference = reference, LaneChange = changing, LaneChangeProgress = progress, S = p.S };
    }

    /// <summary>
    /// Corrects <see cref="SteeringGain"/> from what the truck actually does: turn rate = gain * speed * steering.
    /// Uses speed-weighted low/high buckets so slow junction/city turns do not corrupt the highway gain.
    /// </summary>
    private void Learn(float v, float yawRate, float totalSteering, float dt)
    {
        float hiW = Math.Clamp((v - 10f) / 12f, 0f, 1f);
        if (v < 8f || dt <= 0 || !float.IsFinite(yawRate) || !float.IsFinite(totalSteering))
        {
            if (v < 8f && dt > 0)
            {
                float decay = MathF.Exp(-dt / 0.5f);
                _xFiltered *= decay;
                _yFiltered *= decay;
            }
            SteeringGain = _gainLow + (_gainHigh - _gainLow) * hiW;
            return;
        }
        float a = 1 - MathF.Exp(-dt / 0.5f);
        _xFiltered += (v * totalSteering - _xFiltered) * a;
        _yFiltered += (yawRate - _yFiltered) * a;
        if (MathF.Abs(_xFiltered) >= 0.12f)                 // less than about 0.03 deg/s per unit: not turning enough
        {
            const double prior = 0.015;
            double forget = Math.Exp(-dt / 15.0);
            double x2 = _xFiltered * _xFiltered * dt;
            double xy = _xFiltered * _yFiltered * dt;
            if (hiW > 0.05f)
            {
                _sxxHigh = _sxxHigh * Math.Pow(forget, hiW) + x2 * hiW;
                _sxyHigh = _sxyHigh * Math.Pow(forget, hiW) + xy * hiW;
                _gainHigh = Math.Clamp((float)((_sxyHigh + prior * 0.188) / (_sxxHigh + prior)), 0.08f, 0.40f);
            }
            float loW = 1f - hiW;
            if (loW > 0.05f)
            {
                _sxxLow = _sxxLow * Math.Pow(forget, loW) + x2 * loW;
                _sxyLow = _sxyLow * Math.Pow(forget, loW) + xy * loW;
                _gainLow = Math.Clamp((float)((_sxyLow + prior * 0.188) / (_sxxLow + prior)), 0.08f, 0.40f);
            }
        }
        SteeringGain = _gainLow + (_gainHigh - _gainLow) * hiW;
    }
}
