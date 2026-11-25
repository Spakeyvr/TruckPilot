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
    /// <summary>How fast the truck returns to the lane center, rad/s (0.8 = settles in about 5 s).</summary>
    public float Stiffness = 0.8f;
    public float Damping = 1.0f;
    /// <summary>Strength of the term that removes a steady offset, relative to the spring.</summary>
    public float IntegralRatio = 0.25f;
    /// <summary>The lane's curvature is read this many seconds ahead, to make up for steering and vehicle lag.</summary>
    public float PreviewSeconds = 0.3f;
    public float MaxLateralAcceleration = 4.5f;     // m/s^2, comfort and rollover limit for the commanded curve
    public float MaxSteering = 0.6f;
    public float MaxSteeringRate = 0.6f;            // per second
    private const float Backlash = 0.0005f;         // ignores changes smaller than this, so noise can't dither the wheel

    /// <summary>Beyond these the truck is not "in the lane" any more: lane keeping must not engage, and hands back if engaged.</summary>
    public const float MaxOffset = 2.6f, MaxAngle = 0.35f;

    public LaneRoute? Route { get; private set; }
    /// <summary>Navigation: picks which way the route goes where lanes part (null = straight on).</summary>
    public Func<Lane, Lane?>? RouteChooser
    {
        get => _chooser;
        set { _chooser = value; if (Route != null) { Route.Choose = value; Route.Rechoose(_pose.S); } }
    }
    private Func<Lane, Lane?>? _chooser;
    /// <summary>True while a lane change is under way.</summary>
    public bool ChangingLanes => _changeDirection != 0;
    public bool Engaged { get; private set; }
    public string? DisengageReason { get; private set; }
    private float _steering, _integral, _xFiltered, _yFiltered;
    private double _sxx, _sxy;

    // lane change: the truck is already assigned to the new lane, and the place it should be slides from where it
    // was (about one lane width off) to the new lane's center along a smooth S-shaped curve.
    public float LaneChangeSeconds = 5.5f;
    private int _changeDirection, _completedChange;
    private float _changeFrom, _changeTime;
    private RoutePose _pose;
    private float _error, _errorRate, _speed;

    /// <summary>Can lane keeping be switched on right now?</summary>
    public static bool CanEngage(in LaneKeepOutput o) => o.HasLane && MathF.Abs(o.Offset) <= 1.8f && MathF.Abs(o.Angle) <= 0.2f && o.RouteAhead > 30f;

    /// <param name="currentSteering">Steering the truck has right now; lane keeping starts from it, so engaging in a curve doesn't jerk.</param>
    public bool TryEngage(in LaneKeepOutput last, float currentSteering = 0)
    {
        if (!CanEngage(last)) return false;
        Engaged = true;
        DisengageReason = null;
        _steering = Math.Clamp(currentSteering, -MaxSteering, MaxSteering);
        _integral = 0;
        return true;
    }

    public void Disengage(string reason)
    {
        if (Engaged) DisengageReason = reason;
        Engaged = false;
        _steering = 0;
        _changeDirection = 0;
    }

    /// <summary>The direction of a lane change that has just finished (-1 or +1), reported once; otherwise 0.</summary>
    public int TakeCompletedLaneChange() { int c = _completedChange; _completedChange = 0; return c; }

    /// <summary>The lane next to the one the truck is in (-1 = left, +1 = right, as the driver sees it), if the road has one.</summary>
    public Lane? AdjacentLane(int direction)
    {
        if (Route == null || _pose.Lane?.Road is not RoadShape road) return null;
        var slot = _pose.Lane.Slot;
        foreach (var l in map.LanesNear(_pose.Closest.X, _pose.Closest.Y, 10f))
            if (ReferenceEquals(l.Road, road) && l.Drivable && l.Slot.WithItem == slot.WithItem && l.Slot.Number == slot.Number + direction) return l;
        return null;
    }

    /// <summary>Starts a change into the next lane. <paramref name="direction"/>: -1 = left, +1 = right.</summary>
    public LaneChangeResult RequestLaneChange(int direction, Vector2 position, Vector2 forward)
    {
        if (!Engaged || Route == null) return LaneChangeResult.NotEngaged;
        if (_changeDirection != 0) return LaneChangeResult.Busy;
        if (_speed < 8f) return LaneChangeResult.TooSlow;
        if (_pose.Lane?.Road == null) return LaneChangeResult.InJunction;
        if (AdjacentLane(direction) is not Lane target) return LaneChangeResult.NoLaneThere;
        var route = new LaneRoute(map, target) { Choose = _chooser };
        if (route.Track(position, forward, 7f) is not RoutePose pose) return LaneChangeResult.NoLaneThere;
        float needed = _speed * LaneChangeSeconds + 60f;
        route.Extend(pose.S, needed);
        if (route.Length - pose.S < needed) return LaneChangeResult.LaneEndsSoon;
        // Not into a sharp bend (a junction right behind the end of the road): the change would still be under way there.
        for (float d = 0; d <= needed; d += 5f)
            if (MathF.Abs(route.CurvatureAt(pose.S + d, 8f)) * _speed * _speed > 2.0f) return LaneChangeResult.BendAhead;
        Route = route;
        _pose = pose;
        _changeDirection = direction;
        _changeFrom = pose.Offset;
        _changeTime = 0;
        _integral = 0;
        return LaneChangeResult.Started;
    }

    /// <summary>Where the truck should be <paramref name="time"/> seconds into a lane change, m from the new lane's center, with its first two rates of change.</summary>
    private (float Offset, float Rate, float Acceleration) ChangeReference(float time)
    {
        if (_changeDirection == 0) return (0, 0, 0);
        float T = LaneChangeSeconds, u = Math.Clamp(time / T, 0, 1), u2 = u * u, u3 = u2 * u;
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
        return ChangeReference(_changeTime + t).Offset + error;
    }

    /// <param name="position">Truck position in the map plane (x = east, y = south).</param>
    /// <param name="forward">Unit vector the truck points along, same plane.</param>
    /// <param name="speed">m/s.</param>
    /// <param name="dt">Seconds since the last call.</param>
    /// <param name="yawRate">Measured turn rate, rad/s, positive = turning left.</param>
    /// <param name="totalSteering">Steering the truck is getting right now (driver's wheel plus ours), positive = left.</param>
    public LaneKeepOutput Update(Vector2 position, float height, Vector2 forward, float speed, float dt, float yawRate = 0, float totalSteering = 0)
    {
        // While engaged the truck sticks to its route. While not, the route follows wherever the driver goes.
        RoutePose? pose = Route?.Track(position, forward);
        bool relocate = pose == null || (!Engaged && (MathF.Abs(pose.Value.Offset) > LaneLayout.LaneWidth / 2 || MathF.Abs(pose.Value.Angle) > 1f));
        if (relocate)
        {
            if (Engaged && pose == null) Disengage("lost the lane");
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
        Route.Extend(p.S, MathF.Max(320f, v * 8f));      // also what the driving view shows ahead
        float ahead = Route.Length - p.S;
        float curvature = Route.CurvatureAt(p.S + v * PreviewSeconds);

        float vGain = MathF.Max(v, 5f);
        if (_changeDirection != 0) _changeTime += dt;
        var (reference, referenceRate, referenceAcceleration) = ChangeReference(_changeTime);
        int changing = _changeDirection;
        float progress = changing != 0 ? Math.Clamp(_changeTime / LaneChangeSeconds, 0, 1) : 0;
        if (changing != 0 && progress >= 1) { _completedChange = changing; _changeDirection = 0; }
        float error = p.Offset - reference;                 // distance from where the truck should be right now
        float angle = p.Angle - referenceRate / vGain;      // and how far it points away from where it should point
        _error = error; _errorRate = vGain * angle;

        if (Engaged)
        {
            if (MathF.Abs(error) > MaxOffset) Disengage("too far from the lane center");
            else if (MathF.Abs(angle) > MaxAngle) Disengage("pointing away from the lane");
            else if (ahead < MathF.Max(15f, v * 1.5f)) Disengage("the lane ends");
        }
        if (!Engaged) return new LaneKeepOutput(true, p.Offset, p.Angle, curvature, 0, ahead, p.Lane) { S = p.S };

        if (LearnSteeringGain) Learn(v, yawRate, totalSteering, dt);

        float k1 = Stiffness * Stiffness / (vGain * vGain);
        float k2 = 2 * Damping * Stiffness / vGain;
        float ki = IntegralRatio * Stiffness * k1;
        // The sum only builds up while the truck is close to settled, and is capped at what 1.5 m of offset would command.
        if (MathF.Abs(error) < 1.5f && v > 5f) _integral = Math.Clamp(_integral + error * dt, -1.5f * k1 / ki, 1.5f * k1 / ki);
        float wanted = curvature - referenceAcceleration / (vGain * vGain) + k1 * error + k2 * angle + ki * _integral;
        float maxCurvature = MaxLateralAcceleration / (vGain * vGain);
        wanted = Math.Clamp(wanted, -maxCurvature, maxCurvature);
        float raw = Math.Clamp(wanted / SteeringGain, -MaxSteering, MaxSteering);

        float target = Math.Clamp(_steering, raw - Backlash, raw + Backlash);
        float maxStep = MaxSteeringRate * Math.Clamp(dt, 0, 0.05f);
        _steering += Math.Clamp(target - _steering, -maxStep, maxStep);
        return new LaneKeepOutput(true, p.Offset, p.Angle, curvature, _steering, ahead, p.Lane) { Reference = reference, LaneChange = changing, LaneChangeProgress = progress, S = p.S };
    }

    /// <summary>
    /// Corrects <see cref="SteeringGain"/> from what the truck actually does: turn rate = gain * speed * steering.
    /// Both sides are smoothed the same way (which hides the short delay between them) and only clear turning
    /// counts, so straight-line noise teaches nothing. Old evidence fades, so the value can follow a new trailer.
    /// </summary>
    private void Learn(float v, float yawRate, float totalSteering, float dt)
    {
        if (v < 8f || dt <= 0) return;
        float a = 1 - MathF.Exp(-dt / 0.5f);
        _xFiltered += (v * totalSteering - _xFiltered) * a;
        _yFiltered += (yawRate - _yFiltered) * a;
        if (MathF.Abs(_xFiltered) < 0.12f) return;          // less than about 0.03 deg/s per unit: not turning enough
        double forget = Math.Exp(-dt / 30.0);
        _sxx = _sxx * forget + _xFiltered * _xFiltered * dt;
        _sxy = _sxy * forget + _xFiltered * _yFiltered * dt;
        // Prior worth a few seconds of turning keeps the first samples from swinging the value.
        const double prior = 0.05;
        SteeringGain = Math.Clamp((float)((_sxy + prior * 0.188) / (_sxx + prior)), 0.08f, 0.40f);
    }
}
