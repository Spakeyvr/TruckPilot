namespace TruckPilot.Core;

/// <summary>A vehicle ahead in the truck's lane.</summary>
/// <param name="Gap">Free distance to it, meters (front of the truck to its rear).</param>
/// <param name="Speed">Its speed along the road, m/s.</param>
public readonly record struct LeadVehicle(float Gap, float Speed);

public enum SpeedLimiter { SetSpeed, Curve, Vehicle, Stop }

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
    public float MaxAcceleration = 1.0f, MaxDeceleration = 5.5f;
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
    private bool _started, _braking, _curveBraking, _standstillHold;

    public void Reset()
    {
        // _hold is kept: what the truck needs to hold its speed does not change between switching on and off
        _brakeTrim = _acceleration = _throttle = _brake = 0;
        _started = _braking = _curveBraking = _standstillHold = false;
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
        float horizon = MathF.Min(MathF.Max(0f, route.Length - s), speed * speed / (2 * 0.5f) + 40f); // far enough to see anything worth 0.5 m/s2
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
    /// <param name="speedDt">Actual simulation delta for acceleration estimation (0 on duplicate frames, NaN after a hitch to resync without spiking).</param>
    /// <param name="stopDistance">Optional distance (m) to a required stop (e.g. intersection turn ahead); null when not stopping.</param>
    /// <param name="forceStop">True during active Take Over stopping: decelerates firmly to 0 m/s and holds the brake until the driver takes over.</param>
    /// <param name="gameCruiseControl">True while the game's own cruise control is active: keep braking normally, but send no throttle and pause throttle learning.</param>
    public SpeedOutput Update(float speed, float dt, LaneRoute? route, float s, LeadVehicle? lead = null, bool throttleOverride = false, float speedDt = -1f, float? stopDistance = null, bool forceStop = false, bool gameCruiseControl = false)
    {
        float stepDt = float.IsFinite(dt) && dt > 0f ? Math.Clamp(dt, 0f, 0.1f) : 0f;
        if (!_started || float.IsNaN(speedDt)) { _lastSpeed = speed; _started = true; }
        else
        {
            float accDt = speedDt < 0f ? stepDt : speedDt;
            if (accDt > 0.0005f)
            {
                _acceleration += ((speed - _lastSpeed) / accDt - _acceleration) * (1 - MathF.Exp(-accDt / 0.3f));
                _lastSpeed = speed;
            }
        }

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
        float minWanted = limiter == SpeedLimiter.Curve ? -2.8f : -1.5f;
        float wanted = Math.Clamp(SpeedGain * (target - speed), minWanted, MaxAcceleration);

        // 2. A curve further on: nothing until it is time to brake, then as much as arriving at its speed needs.
        _curveBraking = curveNeeded <= (_curveBraking ? -0.5f * CurveBraking : -CurveBraking) && curveAhead < target;
        if (_curveBraking)
        {
            wanted = MathF.Min(wanted, MathF.Max(curveNeeded, -2.8f));
            target = curveAhead; limiter = SpeedLimiter.Curve;
        }
        else if (curveNeeded < -0.6f * CurveBraking && curveAhead < target) wanted = MathF.Min(wanted, 0);        // about to brake: no more accelerating

        // 3. A vehicle ahead.
        float leadGap = float.MaxValue, leadSpeedActual = float.MaxValue;
        if (lead is LeadVehicle l)
        {
            float leadSpeed = float.IsFinite(l.Speed) ? MathF.Max(0, l.Speed) : 0f;
            float gap = float.IsFinite(l.Gap) ? MathF.Max(l.Gap, 0.1f) : 0.1f;
            leadGap = gap; leadSpeedActual = leadSpeed;
            float gapWanted = StandstillGap + TimeGap * speed;
            // Attenuate linear closing damping far beyond gapWanted so long-range approaches use the smooth kinematic decel curve.
            float excess = MathF.Max(0f, gap - gapWanted);
            float relVelGain = 0.55f / (1f + excess / 25f);
            float follow = 0.10f * (gap - gapWanted) + relVelGain * (leadSpeed - speed);
            // Never closer than what braking in time can still handle (with no dead zone inside StandstillGap).
            float closing = speed - leadSpeed;
            if (closing > 0)
            {
                float stopRoom = gap - StandstillGap * 0.6f;
                if (stopRoom <= 0.5f) follow = -MaxDeceleration;
                else
                {
                    float neededDecel = -closing * closing / (2 * stopRoom) * 1.15f;
                    if (gap < gapWanted || neededDecel < -0.4f) follow = MathF.Min(follow, neededDecel);
                }
            }
            if (gap < StandstillGap && (closing > -0.2f || leadSpeed < 0.5f)) follow = MathF.Min(follow, -MathF.Max(1.5f, MathF.Max(0f, closing) * 1.2f));
            follow = Math.Clamp(follow, -MaxDeceleration, MaxAcceleration);
            if (follow < wanted) { wanted = follow; limiter = SpeedLimiter.Vehicle; target = MathF.Min(target, leadSpeed); }
        }

        // 3b. Planned stop (approaching an intersection turn, or bringing the truck to a full stop while waiting for driver takeover).
        if (stopDistance is float sd)
        {
            float room = MathF.Max(0f, sd);
            float vPos = MathF.Max(0f, speed);
            if (forceStop)
            {
                float stopWanted;
                if (vPos < 0.35f) stopWanted = -2.5f;
                else if (room <= 1.0f) stopWanted = -MathF.Min(MaxDeceleration, MathF.Max(2.8f, vPos * 1.4f));
                else
                {
                    float needed = -(vPos * vPos) / (2f * room) * 1.15f;
                    stopWanted = Math.Clamp(MathF.Min(needed, -1.6f), -MaxDeceleration, -0.8f);
                }
                if (stopWanted < wanted) { wanted = stopWanted; limiter = SpeedLimiter.Stop; target = 0f; }
            }
            else if (vPos > 0.5f)
            {
                float needed = room <= 1.0f ? -MaxDeceleration : -(vPos * vPos) / (2f * room) * 1.10f;
                if (needed <= -1.3f)
                {
                    float approach = Math.Clamp(needed, -3.8f, -0.6f);
                    if (approach < wanted) { wanted = approach; limiter = SpeedLimiter.Stop; target = 0f; }
                }
                else if (needed <= -0.8f)
                {
                    wanted = MathF.Min(wanted, 0f);
                }
            }
        }

        // 4. The pedals.
        // speedDt < 0 means caller didn't supply a separate game-frame delta (e.g. offline sim), so use dt;
        // 0 means duplicate frame and NaN means hitch, both of which freeze pedal integration.
        float pedalDt = speedDt < 0f ? stepDt : (speedDt > 0.0005f ? Math.Clamp(speedDt, 0f, 0.1f) : 0f);
        // Brake only when clearly more is wanted than lifting off gives, and stay on it until that is over.
        _braking = wanted < (_braking ? -(CoastDeceleration + 0.05f) : -(CoastDeceleration + 0.25f));
        float throttle = 0, brake = 0;
        if (_braking)
        {
            // Learn what this truck's brake really does (heavy load / trailer) while actually decelerating (never at standstill or under throttle override).
            if (pedalDt > 0 && _brake > 0.02f && speed > 2.0f && !throttleOverride) _brakeTrim = Math.Clamp(_brakeTrim + 0.06f * (_acceleration - wanted) * pedalDt, -0.08f, 0.35f);
            // Cap at 0.85 so the driver's own brake press always has headroom below InputBrake = 1.0 to trigger takeover.
            brake = Math.Clamp((-wanted - CoastDeceleration) / AccelerationPerBrake + _brakeTrim, 0.01f, 0.85f);
        }
        else
        {
            if (pedalDt > 0) _brakeTrim *= MathF.Exp(-pedalDt / 120f);
            if (!gameCruiseControl)
            {
                float shape = HoldShape(speed);
                throttle = Math.Clamp(_hold * shape + wanted / AccelerationPerThrottle, 0, 1);
                // The holding throttle follows what is left of the speed error near the target (hills, load, speed).
                float error = target - speed;
                bool near = limiter == SpeedLimiter.SetSpeed && MathF.Abs(error) < 2.5f && !throttleOverride;
                bool pushing = (throttle >= 1 && error > 0) || (throttle <= 0 && error < 0);
                if (pedalDt > 0 && near && !pushing) _hold = Math.Clamp(_hold + 0.04f * error * pedalDt / shape, 0.02f, 0.9f);
            }
        }
        // Standstill hold with hysteresis: stay braked behind stopped traffic or during a takeover stop until released.
        if (forceStop && speed < 0.5f)
            _standstillHold = true;
        else if (throttleOverride || speed >= 0.6f || (lead == null && !forceStop && wanted > 0.1f) || (lead != null && !forceStop && leadGap > StandstillGap + 1.5f && leadSpeedActual > 0.5f))
            _standstillHold = false;
        else if (speed < 0.3f && (wanted <= 0 || (lead != null && leadGap <= StandstillGap + 0.5f && leadSpeedActual < 0.5f)))
            _standstillHold = true;
        if (_standstillHold) { brake = MathF.Max(brake, forceStop ? 0.48f : 0.35f); throttle = 0; }
        if (gameCruiseControl) { throttle = 0; _throttle = 0; }
        if (throttleOverride && !forceStop) { brake = 0; throttle = 0; _brake = 0; }

        // no jerks, and never both pedals
        if (pedalDt > 0)
        {
            _throttle += Math.Clamp(throttle - _throttle, -2.5f * pedalDt, 1.0f * pedalDt);
            float brakeUpRate = wanted < -3f ? 4.5f : wanted < -2f ? 2.5f : 0.8f;
            _brake += Math.Clamp(brake - _brake, -1.5f * pedalDt, brakeUpRate * pedalDt);
            if (brake > 0) _throttle = MathF.Min(_throttle, MathF.Max(0, _throttle - 6f * pedalDt));
        }
        return new SpeedOutput(_brake > 0.005f ? 0 : _throttle, _throttle > 0.02f && brake <= 0 ? 0 : _brake, target, limiter, wanted);
    }
}
