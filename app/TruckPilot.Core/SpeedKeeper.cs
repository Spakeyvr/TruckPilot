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
    /// Sideways acceleration accepted in bends: comfortable 3.15 m/s2 on sweeping bends (still full 85-90 km/h on
    /// motorway curves wider than ~195 m), tapering to 2.6 m/s2 in tight junction/ramp bends where the bend's
    /// map geometry is least exact and trailers off-track most.
    /// </summary>
    public float MaxLateralAcceleration = 3.15f, TightBendLateralAcceleration = 2.6f;
    /// <summary>Maximum comfortable deceleration for tight bends/ramps (m/s2); light bends use coasting deceleration so they glide smoothly without braking.</summary>
    public float CurveBraking = 1.05f;
    public float MaxAcceleration = 1.0f, MaxDeceleration = 5.5f;
    public float TimeGap = 2.2f, StandstillGap = 5f;    // distance kept to a vehicle ahead: gap = standstill + time * speed
    public float SpeedGain = 0.50f;                     // wanted acceleration per m/s of speed error
    public float AccelerationPerThrottle = 1.4f, AccelerationPerBrake = 15f, CoastDeceleration = 0.28f;

    // Learned vehicle properties (kept across Reset):
    // - _hold: flat-road holding throttle at 80 km/h, scaled to other speeds by HoldShape
    // - _coast: flat-road coasting deceleration normalized at 80 km/h (m/s2), scaled by CoastShape (~0.34 empty vs ~0.14 loaded)
    // - _accelGain: acceleration per unit throttle above hold (m/s2), ~1.5 empty vs ~0.5 loaded trailer
    private float _hold = 0.2f;
    private float _coast = 0.28f;
    private float _accelGain = 1.4f;
    private static float HoldShape(float speed) => 0.35f + 0.65f * (speed / 22f) * (speed / 22f);
    private static float CoastShape(float speed) => 0.40f + 0.60f * (speed / 22f) * (speed / 22f);
    private float _brakeTrim, _accelTrim;               // closed-loop pedal trims for load/hills/gears
    private float _acceleration, _lastSpeed, _grade;
    private float _throttle, _brake, _coastTime, _powerTime, _brakeTime;
    private float _curveTarget = float.MaxValue, _curveSlope;
    private bool _started, _braking, _standstillHold, _gradeInit;
    private SpeedOutput _lastOutput;

    public void Reset()
    {
        // _hold, _coast and _accelGain are kept: the truck and load don't change between switching on and off
        _brakeTrim = _accelTrim = _acceleration = _lastSpeed = _throttle = _brake = _grade = 0;
        _coastTime = _powerTime = _brakeTime = _curveSlope = 0;
        _curveTarget = float.MaxValue;
        _started = _braking = _standstillHold = _gradeInit = false;
        _lastOutput = default;
    }

    // Consecutive scans share nearly the entire 4 m grid. Cache only geometry,
    // never the speed envelope (which depends on load, speed and distance).
    private readonly (float S, float Bend)[] _bends = new (float, float)[512];
    private LaneRoute? _bendRoute;
    private int _bendVersion;

    private float GridCurvature(LaneRoute route, float s)
    {
        ref var entry = ref _bends[(int)(s / 4f) & (_bends.Length - 1)];
        if (entry.S != s) entry = (s, MathF.Abs(route.CurvatureAt(s, 8f)));
        return entry.Bend;
    }

    private float Bend(LaneRoute route, float s)
    {
        float a = GridCurvature(route, s - 4f), b = GridCurvature(route, s), c = GridCurvature(route, s + 4f);
        return MathF.Max(MathF.Min(a, b), MathF.Min(MathF.Max(a, b), c));       // the middle one of the three
    }

    private float SpeedFor(float bend)
    {
        if (bend < 0.0005f) return float.MaxValue;
        float tight = Math.Clamp((bend - 0.01f) / 0.019f, 0, 1);
        return MathF.Sqrt((MaxLateralAcceleration + (TightBendLateralAcceleration - MaxLateralAcceleration) * tight) / bend);
    }

    /// <summary>
    /// Continuous curve speed envelope ahead of distance <paramref name="s"/>:
    /// - Here: the smooth speed envelope right now so every bend ahead can be reached at comfortable deceleration
    ///   (pure coasting for light curves, steady deceleration for tight ramps, no on/off braking cliff).
    /// - Ahead: the apex speed of the most demanding upcoming curve.
    /// - Needed: the kinematic deceleration needed from current <paramref name="speed"/> to arrive at that curve.
    /// </summary>
    public (float Here, float Ahead, float Needed) Curves(LaneRoute route, float s, float speed)
    {
        var (envelope, ahead, needed, _) = ScanCurves(route, s, speed);
        return (envelope, ahead, needed);
    }

    private (float Envelope, float Ahead, float Needed, float EnvelopeSlope) ScanCurves(LaneRoute route, float s, float speed)
    {
        if (_bendRoute != route || _bendVersion != route.GeometryVersion)
        {
            _bendRoute = route;
            _bendVersion = route.GeometryVersion;
            Array.Fill(_bends, (float.NaN, 0f));
        }
        float envelope = float.MaxValue, ahead = float.MaxValue, needed = 0f, slope = 0f;
        float vLook = MathF.Max(speed, SetSpeed);
        // Match light-curve deceleration to this truck's actual coasting deceleration on flat road so light bends glide
        // smoothly by lifting off (and brake gently on downhills), while tight bends ramp up to CurveBraking.
        float lightDecel = Math.Clamp(_coast * CoastShape(vLook) + 0.08f, 0.24f, 0.44f);
        float horizon = MathF.Min(MathF.Max(0f, route.Length - s), vLook * vLook / (2f * lightDecel) + 40f);
        // Sample on a route-fixed 4 m grid so advancing s never causes grid-aliasing ripple in the envelope;
        // include a short trailing window (-6 m) so the truck clears the apex before accelerating hard.
        float sEnd = s + horizon;
        float pStart = MathF.Floor(MathF.Max(route.StartS, s - 6f) / 4f) * 4f;
        for (float p = pStart; p <= sEnd; p += 4f)
        {
            float d = p - s;
            float bend = Bend(route, p);
            float allowed = SpeedFor(bend);
            if (d <= 12f)
            {
                if (allowed < envelope) { envelope = allowed; slope = 0f; }
                continue;
            }
            float tight = Math.Clamp((bend - 0.008f) / 0.012f, 0f, 1f);
            float comfDecel = lightDecel + (CurveBraking - lightDecel) * tight;
            float room = d - 12f; // continuous at d = 12 m (room = 0 -> vAllow = allowed)
            float vAllow = MathF.Sqrt(allowed * allowed + 2f * comfDecel * room);
            if (vAllow < envelope)
            {
                envelope = vAllow;
                // Exact analytical d(vAllow)/dt as room shrinks at rate -speed, fading smoothly to 0 over d = 18..12 m.
                float fade = Math.Clamp(room / 6f, 0f, 1f);
                slope = vAllow > 0.5f ? -comfDecel * MathF.Min(speed / vAllow, 1.3f) * fade : 0f;
            }
            if (allowed >= speed) continue;
            float a = (allowed * allowed - speed * speed) / (2f * MathF.Max(room, 4f));
            if (a < needed) { needed = a; ahead = allowed; }
        }
        return (envelope, ahead, needed, slope);
    }

    /// <param name="throttleOverride">The driver is pressing the accelerator: never brake against it.</param>
    /// <param name="speedDt">Actual simulation delta for acceleration estimation (0 on duplicate frames, NaN after a hitch to resync without spiking).</param>
    /// <param name="stopDistance">Optional distance (m) to a required stop (e.g. intersection turn ahead); null when not stopping.</param>
    /// <param name="forceStop">True during active Take Over stopping: decelerates firmly to 0 m/s and holds the brake until the driver takes over.</param>
    /// <param name="gameCruiseControl">True while the game's own cruise control is active: keep braking normally, but send no throttle and pause throttle learning.</param>
    /// <param name="grade">Optional road slope override (rise / run, + = uphill); when null, read from <paramref name="route"/>.</param>
    /// <param name="trafficKnown">An unavailable traffic feed cannot clear a standstill hold behind a vehicle.</param>
    public SpeedOutput Update(float speed, float dt, LaneRoute? route, float s, LeadVehicle? lead = null, bool throttleOverride = false, float speedDt = -1f, float? stopDistance = null, bool forceStop = false, bool gameCruiseControl = false, float? grade = null, bool trafficKnown = true, MotorwayChange? crossing = null)
    {
        float stepDt = float.IsFinite(dt) && dt > 0f ? Math.Clamp(dt, 0f, 0.1f) : 0f;
        // speedDt < 0 means caller didn't supply a separate game-frame delta (e.g. offline sim), so use dt;
        // 0 means duplicate frame and NaN means hitch, both of which freeze pedal integration.
        float pedalDt = speedDt < 0f ? stepDt : (speedDt > 0.0005f ? Math.Clamp(speedDt, 0f, 0.1f) : 0f);
        // A repeated frame must not reset learning timers, change brake hysteresis
        // or skip the curve filter. Driver input still takes priority between frames.
        if (pedalDt == 0)
        {
            if (float.IsNaN(speedDt)) _lastSpeed = speed;
            if (gameCruiseControl || throttleOverride || forceStop)
            {
                _throttle = 0;
                _lastOutput = _lastOutput with { Throttle = 0 };
            }
            if (throttleOverride && !forceStop)
            {
                _brake = 0;
                _lastOutput = _lastOutput with { Brake = 0 };
            }
            return _lastOutput;
        }
        if (!_started) { _lastSpeed = speed; _started = true; }
        else
        {
            float accDt = speedDt < 0f ? stepDt : speedDt;
            if (accDt > 0.0005f)
            {
                _acceleration += ((speed - _lastSpeed) / accDt - _acceleration) * (1 - MathF.Exp(-accDt / 0.3f));
                _lastSpeed = speed;
            }
        }

        // Road grade (rise/run, + = uphill), smoothly filtered to reject tiny joint height steps.
        float rawGrade = grade ?? (route != null ? route.GradeAt(s) : 0f);
        if (!float.IsFinite(rawGrade)) rawGrade = 0f;
        rawGrade = Math.Clamp(rawGrade, -0.20f, 0.20f);
        if (!_gradeInit) { _grade = rawGrade; _gradeInit = true; }
        else _grade += (rawGrade - _grade) * (1f - MathF.Exp(-pedalDt / 0.25f));

        // 1. The speed to hold, and the smooth continuous curve speed envelope ahead.
        float target = SetSpeed;
        var limiter = SpeedLimiter.SetSpeed;
        float curveNeeded = 0f, curveAhead = float.MaxValue, curveSlope = 0f;
        if (route != null)
        {
            var (envelope, ahead, needed, envSlope) = ScanCurves(route, s, speed);
            curveNeeded = needed;
            curveAhead = ahead;
            curveSlope = envSlope;
            float rawCurve = MathF.Min(SetSpeed, envelope);
            if (crossing is { } change) rawCurve = MathF.Min(rawCurve, change.ApproachSpeed(CurveBraking));
            if (_curveTarget > SetSpeed) _curveTarget = SetSpeed;
            if (rawCurve < _curveTarget)
            {
                float alpha = 1f - MathF.Exp(-pedalDt / 0.12f);
                _curveTarget += (rawCurve - _curveTarget) * alpha;
            }
            else
            {
                _curveTarget = MathF.Min(rawCurve, _curveTarget + 2.8f * pedalDt);
            }
            if (_curveTarget < target - 0.05f) { target = _curveTarget; limiter = SpeedLimiter.Curve; }
            _curveSlope += (curveSlope - _curveSlope) * (1f - MathF.Exp(-pedalDt / 0.15f));
        }
        else
        {
            _curveTarget = float.MaxValue;
            _curveSlope = 0f;
        }
        float minWanted = limiter == SpeedLimiter.Curve ? -2.8f : -1.5f;
        // 2. Smooth analytical feed-forward along a descending curve envelope once speed meets the envelope, so speed
        //    rides right on the curve ramp with one smooth deceleration and zero brake-gas pumping.
        float curveFf = 0f;
        if (limiter == SpeedLimiter.Curve && _curveSlope < -0.05f)
        {
            float approachBlend = Math.Clamp((speed - (target - 1.5f)) / 1.5f, 0f, 1f);
            curveFf = _curveSlope * approachBlend;
        }
        float wanted = Math.Clamp(curveFf + SpeedGain * (target - speed), minWanted, MaxAcceleration);
        // Emergency safeguard if a tight bend suddenly appears closer than the comfortable envelope (e.g. lane change onto exit ramp).
        if (limiter == SpeedLimiter.Curve && curveNeeded < -CurveBraking && curveAhead < speed)
            wanted = MathF.Min(wanted, MathF.Max(curveNeeded * 1.05f, -2.8f));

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
        if (forceStop || stopDistance.HasValue)
        {
            // A reminder can escalate between distance checks. Begin the gentle stop immediately.
            float room = MathF.Max(0f, stopDistance ?? float.PositiveInfinity);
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

        // 4. The pedals (grade-aware: accounts for gravity along hills and adapts to empty vs heavy loaded trucks).
        float gradeDrag = 9.81f * _grade;                   // + = uphill resistance, - = downhill push
        float coastShape = CoastShape(speed);
        float coastHere = _coast * coastShape;              // flat-road coasting deceleration at current speed
        float coastAccel = -coastHere - gradeDrag;          // net acceleration when completely off both pedals
        float brakeNeed = coastAccel - wanted;              // extra deceleration needed beyond coasting
        // Fallback if grade data is absent/stale and the truck still gains speed while coasting above target:
        if (_throttle < 0.01f && speed > target + 0.35f && _acceleration > wanted + 0.20f)
            brakeNeed = MathF.Max(brakeNeed, _acceleration - wanted - 0.08f);

        // Brake only when clearly more deceleration is wanted than coasting on this slope provides, and hold smoothly until done.
        bool canBrake = limiter != SpeedLimiter.SetSpeed || speed > target + 0.20f || _braking;
        _braking = canBrake && brakeNeed > (_braking ? 0.05f : 0.25f) && wanted < (_braking ? 0.05f : -0.05f);
        float throttle = 0, brake = 0;
        // Detect likely transmission gear shift (high throttle commanded, yet engine delivers near-zero net torque).
        bool shifting = _throttle > 0.40f && _brake < 0.005f && speed > 4f && _acceleration + gradeDrag < 0.02f;
        if (_braking)
        {
            _brakeTime += pedalDt;
            // Learn what this truck's brake really does (heavy load / trailer) only after brake + acceleration filter lag has settled.
            if (_brakeTime > 0.55f && _brake > 0.02f && speed > 2.0f && !throttleOverride)
                _brakeTrim = Math.Clamp(_brakeTrim + 0.05f * (_acceleration - wanted) * pedalDt, -0.08f, 0.35f);
            _accelTrim *= MathF.Exp(-pedalDt / 0.45f);
            // Cap at 0.85 so the driver's own brake press always has headroom below InputBrake = 1.0 to trigger takeover.
            brake = Math.Clamp(MathF.Max(0f, brakeNeed) / AccelerationPerBrake + _brakeTrim, 0.01f, 0.85f);
        }
        else
        {
            _brakeTime = 0f;
            _brakeTrim *= MathF.Exp(-pedalDt / 120f);
            if (!gameCruiseControl)
            {
                float shape = HoldShape(speed);
                float baseThrottle = _hold * shape;
                float netDemand = wanted + gradeDrag;
                // Blend _accelTrim smoothly across netDemand in [-0.15, +0.15] so throttle never jumps at zero demand.
                float trimBlend = Math.Clamp((netDemand + 0.15f) / 0.30f, 0f, 1f);
                if (netDemand >= 0f)
                    throttle = Math.Clamp(baseThrottle + netDemand / _accelGain + _accelTrim * trimBlend, 0f, 1f);
                else
                    throttle = Math.Clamp(baseThrottle * Math.Clamp(1f + netDemand / MathF.Max(coastHere, 0.12f), 0f, 1f) + _accelTrim * trimBlend, 0f, 1f);
                // Never press throttle while meaningfully above target on a downhill.
                if (wanted < -0.15f && speed > target + 0.30f && _grade < -0.008f) throttle = 0f;

                float error = target - speed;
                if (!throttleOverride)
                {
                    // Flat-road holding throttle owns steady cruising on near-flat roads so hills never corrupt it.
                    bool nearFlat = limiter == SpeedLimiter.SetSpeed && MathF.Abs(_grade) < 0.015f && MathF.Abs(error) < 2.0f;
                    bool pushingHold = (throttle >= 1f && error > 0f) || (throttle <= 0f && error < 0f);
                    if (nearFlat && !pushingHold && !shifting) _hold = Math.Clamp(_hold + 0.04f * error * pedalDt / shape, 0.02f, 0.75f);

                    // Fast closed-loop acceleration trim handles hills / heavy loads / transitions; freeze during flat steady cruise
                    // (so it doesn't fight _hold) and during gear shifts, and decay smoothly when lifting off.
                    bool flatSteady = nearFlat && MathF.Abs(error) < 0.8f;
                    if (flatSteady)
                    {
                        _accelTrim *= MathF.Exp(-pedalDt / 1.5f);
                    }
                    else if (netDemand > 0.02f && speed > 3f && !shifting)
                    {
                        float accErr = wanted - _acceleration;
                        bool pushingAcc = (throttle >= 0.999f && accErr > 0f) || (throttle <= 0.001f && accErr < 0f);
                        if (!pushingAcc) _accelTrim = Math.Clamp(_accelTrim + 0.18f * accErr * pedalDt, -0.20f, 0.45f);
                    }
                    else if (netDemand <= 0.02f)
                    {
                        _accelTrim *= MathF.Exp(-pedalDt / 0.45f);
                    }
                }
            }
        }

        // Learn actual flat-road coasting deceleration (normalized to 80 km/h) and throttle acceleration gain for this load.
        if (!throttleOverride && !gameCruiseControl && !shifting && speed > 6f)
        {
            if (_throttle < 0.01f && _brake < 0.005f)
            {
                _coastTime += pedalDt;
                if (_coastTime > 0.45f)
                {
                    float normCoast = Math.Clamp(-(_acceleration + gradeDrag) / coastShape, 0.08f, 0.55f);
                    _coast += (normCoast - _coast) * (1f - MathF.Exp(-pedalDt / 3.0f));
                }
            }
            else _coastTime = 0f;

            if (_throttle > 0.25f && _brake < 0.005f)
            {
                _powerTime += pedalDt;
                if (_powerTime > 0.60f)
                {
                    float dThr = _throttle - _hold * HoldShape(speed);
                    float engineA = _acceleration + gradeDrag;
                    if (dThr > 0.20f && engineA > 0.08f)
                        _accelGain += (Math.Clamp(engineA / dThr, 0.35f, 2.5f) - _accelGain) * (1f - MathF.Exp(-pedalDt / 4.0f));
                }
            }
            else _powerTime = 0f;
        }
        else { _coastTime = 0f; _powerTime = 0f; }
        // Standstill hold with hysteresis: stay braked behind stopped traffic or during a takeover stop until released.
        bool clearToMove = trafficKnown && (lead == null ? wanted > 0.1f : leadGap > StandstillGap + 1.5f && leadSpeedActual > 0.5f);
        if (forceStop && speed < 0.5f)
            _standstillHold = true;
        else if (throttleOverride || speed >= 0.6f || (!forceStop && clearToMove))
            _standstillHold = false;
        else if (speed < 0.3f && (wanted <= 0 || (lead != null && leadGap <= StandstillGap + 0.5f && leadSpeedActual < 0.5f)))
            _standstillHold = true;
        if (_standstillHold) { brake = MathF.Max(brake, forceStop ? 0.48f : 0.35f); throttle = 0; }
        if (gameCruiseControl || forceStop) { throttle = 0; _throttle = 0; }
        if (throttleOverride && !forceStop) { brake = throttle = _brake = _throttle = 0; }

        float brakeUpRate = wanted < -3f ? 4.5f : wanted < -2f ? 2.5f : 0.8f;
        _brake += Math.Clamp(brake - _brake, -1.5f * pedalDt, brakeUpRate * pedalDt);
        // Start the throttle ramp at zero after brake release. Building throttle
        // behind the brake would cut the release ramp short and cause a lurch.
        if (_brake > 0) _throttle = 0;
        else _throttle += Math.Clamp(throttle - _throttle, -2.5f * pedalDt, 1.0f * pedalDt);
        return _lastOutput = new SpeedOutput(_throttle, _brake, target, limiter, wanted);
    }
}
