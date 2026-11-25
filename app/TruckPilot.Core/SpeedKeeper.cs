namespace TruckPilot.Core;

/// <summary>A vehicle ahead in the truck's lane.</summary>
/// <param name="Gap">Free distance to it, meters (front of the truck to its rear).</param>
/// <param name="Speed">Its speed along the road, m/s.</param>
public readonly record struct LeadVehicle(float Gap, float Speed);

public enum SpeedLimiter { SetSpeed, Curve, Vehicle }

/// <summary>What speed control wants this moment.</summary>
/// <param name="Throttle">0..1, added to the driver's pedal.</param>
/// <param name="Brake">0..1.</param>
/// <param name="Target">The speed it is steering towards right now, m/s.</param>
/// <param name="Limiter">What sets that speed.</param>
public readonly record struct SpeedOutput(float Throttle, float Brake, float Target, SpeedLimiter Limiter, float WantedAcceleration);

/// <summary>
/// Traffic-aware cruise control: holds the set speed, slows down for curves that need it, and keeps a time gap
/// to a vehicle ahead when one is known.
///
/// It first decides an acceleration, then works the pedals the way a driver does: the throttle alone holds and
/// trims the speed (a part that follows the speed error plus a slowly learned part that ends up being the
/// throttle the road and load need), small overshoots are simply coasted off, and the brake is only used when
/// clearly more deceleration is wanted than lifting off gives. Throttle and brake are never used against each
/// other. The numbers come from a drive recording of 2026-11-25 (ETS2 1.62, Scania S, no trailer):
/// acceleration is about 1.5 m/s2 per unit of throttle above the holding throttle (0.2 at 80 km/h), lifting off
/// gives -0.3 to -0.4 m/s2, and the brake gives about 15 m/s2 per unit.
/// </summary>
public sealed class SpeedKeeper
{
    public float SetSpeed;                              // m/s
    /// <summary>
    /// Sideways acceleration accepted in bends: the driver's own typical value in the recordings (3.4 m/s2, so 90 km/h in
    /// any bend wider than 185 m), and less in tight junction bends (2.8 below 35 m radius), where the bend's shape
    /// from the map is least exact and the truck's path overshoots most.
    /// </summary>
    public float MaxLateralAcceleration = 3.4f, TightBendLateralAcceleration = 2.8f;
    /// <summary>Braking for a curve starts when this much deceleration is needed to arrive at the right speed.</summary>
    public float CurveBraking = 1.1f;
    public float MaxAcceleration = 1.0f, MaxDeceleration = 3.5f;
    public float TimeGap = 2.2f, StandstillGap = 5f;    // distance kept to a vehicle ahead: gap = standstill + time * speed
    public float SpeedGain = 0.4f;                      // wanted acceleration per m/s of speed error
    public float AccelerationPerThrottle = 1.5f, AccelerationPerBrake = 15f, CoastDeceleration = 0.4f;

    // Learned: the throttle that holds the speed. Air drag makes it grow with speed, so what is learned is its size
    // at 80 km/h, and it is scaled to other speeds by HoldShape.
    private float _hold = 0.2f;
    private static float HoldShape(float speed) => 0.35f + 0.65f * (speed / 22f) * (speed / 22f);
    private float _brakeTrim;                           // learned while braking: correction to the brake
    private float _acceleration, _lastSpeed;
    private float _throttle, _brake;
    private bool _started, _braking, _curveBraking;

    public void Reset()
    {
        // _hold is kept: what the truck needs to hold its speed does not change between switching on and off
        _brakeTrim = _acceleration = _throttle = _brake = 0;
        _started = _braking = _curveBraking = false;
    }

    /// <summary>Curvature of the route for speed purposes: the middle of three readings 4 m apart, so a kink at a single joint between lane pieces does not count.</summary>
    private static float Bend(LaneRoute route, float s)
    {
        float a = MathF.Abs(route.CurvatureAt(s - 4f, 8f)), b = MathF.Abs(route.CurvatureAt(s, 8f)), c = MathF.Abs(route.CurvatureAt(s + 4f, 8f));
        return MathF.Max(MathF.Min(a, b), MathF.Min(MathF.Max(a, b), c));       // the middle one of the three
    }

    private float SpeedFor(float bend)
    {
        if (bend < 0.0005f) return float.MaxValue;
        float tight = Math.Clamp((bend - 0.01f) / 0.019f, 0, 1);
        return MathF.Sqrt((MaxLateralAcceleration + (TightBendLateralAcceleration - MaxLateralAcceleration) * tight) / bend);
    }

    /// <summary>
    /// What the curves ahead ask for: the speed allowed where the truck is now, and for the most demanding curve
    /// further on, its speed and the deceleration needed from now to arrive at it (a little early).
    /// </summary>
    public (float Here, float Ahead, float Needed) Curves(LaneRoute route, float s, float speed)
    {
        float here = float.MaxValue, ahead = float.MaxValue, needed = 0;
        float horizon = speed * speed / (2 * 0.5f) + 40f;                       // far enough to see anything worth 0.5 m/s2
        for (float d = 0; d <= horizon; d += 5f)
        {
            float allowed = SpeedFor(Bend(route, s + d));
            if (d <= MathF.Max(12f, speed * 0.8f)) { here = MathF.Min(here, allowed); continue; }
            if (allowed >= speed) continue;
            float a = (allowed * allowed - speed * speed) / (2 * MathF.Max(d - 10f, 4f));
            if (a < needed) { needed = a; ahead = allowed; }
        }
        return (here, ahead, needed);
    }

    /// <param name="throttleOverride">The driver is pressing the accelerator: never brake against it.</param>
    public SpeedOutput Update(float speed, float dt, LaneRoute? route, float s, LeadVehicle? lead = null, bool throttleOverride = false)
    {
        if (!_started) { _lastSpeed = speed; _started = true; }
        _acceleration += ((speed - _lastSpeed) / MathF.Max(dt, 0.001f) - _acceleration) * (1 - MathF.Exp(-dt / 0.3f));
        _lastSpeed = speed;

        // 1. The speed to hold, and the acceleration towards it.
        float target = SetSpeed;
        var limiter = SpeedLimiter.SetSpeed;
        float curveNeeded = 0, curveAhead = float.MaxValue;
        if (route != null)
        {
            var (here, ahead, needed) = Curves(route, s, speed);
            if (here < target) { target = here; limiter = SpeedLimiter.Curve; }
            curveNeeded = needed; curveAhead = ahead;
        }
        float wanted = Math.Clamp(SpeedGain * (target - speed), -1.5f, MaxAcceleration);

        // 2. A curve further on: nothing until it is time to brake, then as much as arriving at its speed needs.
        _curveBraking = curveNeeded <= (_curveBraking ? -0.5f * CurveBraking : -CurveBraking) && curveAhead < target;
        if (_curveBraking)
        {
            wanted = MathF.Min(wanted, MathF.Max(curveNeeded, -2.5f));
            target = curveAhead; limiter = SpeedLimiter.Curve;
        }
        else if (curveNeeded < -0.6f * CurveBraking && curveAhead < target) wanted = MathF.Min(wanted, 0);        // about to brake: no more accelerating

        // 3. A vehicle ahead.
        if (lead is LeadVehicle l)
        {
            float gapWanted = StandstillGap + TimeGap * speed;
            float follow = 0.10f * (l.Gap - gapWanted) + 0.55f * (l.Speed - speed);
            // never closer than what braking in time can still handle
            float closing = speed - l.Speed;
            if (closing > 0 && l.Gap > StandstillGap) follow = MathF.Min(follow, -closing * closing / (2 * (l.Gap - StandstillGap * 0.6f)) * 1.15f + 0.3f);
            if (l.Gap < StandstillGap && l.Speed < 0.5f) follow = MathF.Min(follow, -1.5f);
            follow = Math.Clamp(follow, -MaxDeceleration, MaxAcceleration);
            if (follow < wanted) { wanted = follow; limiter = SpeedLimiter.Vehicle; target = MathF.Min(target, MathF.Max(0, l.Speed)); }
        }

        // 4. The pedals.
        // Brake only when clearly more is wanted than lifting off gives, and stay on it until that is over.
        _braking = wanted < (_braking ? -(CoastDeceleration + 0.05f) : -(CoastDeceleration + 0.25f));
        float throttle = 0, brake = 0;
        if (_braking)
        {
            // learn what this truck's brake really does (load, trailer), within limits
            if (_brake > 0.02f) _brakeTrim = Math.Clamp(_brakeTrim + 0.02f * (_acceleration - wanted) * dt, -0.05f, 0.10f);
            brake = Math.Clamp((-wanted - CoastDeceleration) / AccelerationPerBrake + _brakeTrim, 0.01f, 0.7f);
        }
        else
        {
            _brakeTrim *= MathF.Exp(-dt / 20f);
            float shape = HoldShape(speed);
            throttle = Math.Clamp(_hold * shape + wanted / AccelerationPerThrottle, 0, 1);
            // The holding throttle follows what is left of the speed error near the target (hills, load, speed).
            float error = target - speed;
            bool near = limiter == SpeedLimiter.SetSpeed && MathF.Abs(error) < 2.5f && !throttleOverride;
            bool pushing = (throttle >= 1 && error > 0) || (throttle <= 0 && error < 0);
            if (near && !pushing) _hold = Math.Clamp(_hold + 0.04f * error * dt / shape, 0.02f, 0.9f);
        }
        if (speed < 0.3f && wanted <= 0) { brake = 0.3f; throttle = 0; }       // hold at a standstill
        if (throttleOverride) { brake = 0; throttle = 0; }

        // no jerks, and never both pedals
        _throttle += Math.Clamp(throttle - _throttle, -2.5f * dt, 1.0f * dt);
        _brake += Math.Clamp(brake - _brake, -1.5f * dt, (wanted < -2f ? 2.5f : 0.8f) * dt);
        if (brake > 0) _throttle = MathF.Min(_throttle, MathF.Max(0, _throttle - 6f * dt));
        return new SpeedOutput(_brake > 0.005f ? 0 : _throttle, _throttle > 0.02f && brake <= 0 ? 0 : _brake, target, limiter, wanted);
    }
}
