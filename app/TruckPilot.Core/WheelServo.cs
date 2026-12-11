namespace TruckPilot.Core;

/// <summary>
/// Smooth position servo for a force feedback steering wheel, plus takeover detection while the servo holds the wheel.
///
/// The target follows the truck's steering through a critically damped 2nd-order trajectory (limited in both speed and
/// acceleration) so rapid low-speed steering changes and reversals never excite gear backlash or actuator rate limits.
/// Damping acts on relative velocity (wheel velocity minus target velocity) so turning smoothly at full speed does not
/// fight itself and build up large tracking error.
/// </summary>
public sealed class WheelServo
{
    public const float Stiffness = 10.0f;           // firm holding detent that stays stable across light gear and belt wheels
    public const float Damping = 0.30f;             // damps wheel ringing without crossing -180 deg phase under USB FFB latency
    public const float VelocityFeedforward = 0.85f; // removes damping drag during smooth turns while keeping gentle end-of-move settling
    public const float Creep = 1.5f;                // removes static friction when stationary; bleeds when moving or reversing
    public const float MaxCreep = 0.14f;
    public const float MaxForce = 0.48f;
    public const float ForceRate = 35f;             // fast enough to brake overshoots without rate-limit oscillation
    private const float TargetTau = 0.060f;         // 2nd-order reference time constant (~2.7 Hz cutoff, kills 8-9 Hz jitter)
    private const float EngageRampSeconds = 0.8f;
    private const float ForceRampSeconds = 0.5f;

    private bool _active;
    private float _elapsed;
    private float _creep;

    public float Target { get; private set; } = float.NaN;
    public float TargetVelocity { get; private set; }
    public float Force { get; private set; }

    public void Reset()
    {
        _active = false;
        _elapsed = 0f;
        _creep = 0f;
        Target = float.NaN;
        TargetVelocity = 0f;
        Force = 0f;
    }

    /// <summary>Advances one control step (typically 250 Hz) and returns the unscaled force command (-1..1).</summary>
    public float Step(float rawTarget, float position, float velocity, float dt, float initialForce = 0f)
    {
        rawTarget = Math.Clamp(float.IsFinite(rawTarget) ? rawTarget : 0f, -1f, 1f);
        if (!float.IsFinite(position)) position = 0f;
        if (!float.IsFinite(velocity)) velocity = 0f;
        dt = Math.Clamp(float.IsFinite(dt) ? dt : 0.004f, 0.0005f, 0.05f);

        if (!_active || float.IsNaN(Target))
        {
            // Start smoothly from the wheel's actual physical position and current torque so engage never kicks.
            _active = true;
            _elapsed = 0f;
            _creep = 0f;
            Target = position;
            TargetVelocity = 0f;
            Force = float.IsFinite(initialForce) ? Math.Clamp(initialForce, -MaxForce, MaxForce) : 0f;
        }
        else
        {
            _elapsed += dt;
        }

        float ramp = Math.Clamp(_elapsed / EngageRampSeconds, 0f, 1f);
        float maxSpeed = 0.14f + 0.46f * ramp;
        float maxAccel = 0.80f + 1.00f * ramp;

        float omega = 1f / TargetTau;
        float accel = omega * omega * (rawTarget - Target) - 2f * omega * TargetVelocity;
        accel = Math.Clamp(accel, -maxAccel, maxAccel);
        TargetVelocity = Math.Clamp(TargetVelocity + accel * dt, -maxSpeed, maxSpeed);
        Target += TargetVelocity * dt;
        if (Target >= 1f) { Target = 1f; if (TargetVelocity > 0f) TargetVelocity = 0f; }
        else if (Target <= -1f) { Target = -1f; if (TargetVelocity < 0f) TargetVelocity = 0f; }

        float error = Target - position;
        // Only integrate creep against static friction when nearly still; bleed quickly if error reverses so it never kicks back.
        if (_creep * error < 0f)
            _creep *= MathF.Exp(-dt / 0.08f);
        else if (MathF.Abs(velocity) < 0.08f)
            _creep = Math.Clamp(_creep + Creep * error * dt, -MaxCreep, MaxCreep);
        else
            _creep *= MathF.Exp(-dt / 0.25f);

        float relVelocity = velocity - VelocityFeedforward * TargetVelocity;
        float forceCap = 0.24f + (MaxForce - 0.24f) * Math.Clamp(_elapsed / ForceRampSeconds, 0f, 1f);
        float wanted = Math.Clamp(Stiffness * error + _creep - Damping * relVelocity, -forceCap, forceCap);
        Force += Math.Clamp(wanted - Force, -ForceRate * dt, ForceRate * dt);
        if (!float.IsFinite(Force)) Force = 0f;
        return Force;
    }

    /// <summary>
    /// Simulates the servo and <see cref="ServoTakeoverDetector"/> across light gear wheels, belt wheels, and direct-drive
    /// wheels with USB FFB latency, noisy tight-turn targets, fast reversals, and real human hand takeovers.
    /// </summary>
    public static (List<string> Problems, string Summary) SelfCheck()
    {
        var problems = new List<string>();
        int cases = 0;
        float worstOsc = 0f, worstErr = 0f;

        // Wheels from strong direct-drive (accel 100) and light geared (PXN-V10 / G29: accel 45-67) to belt and heavy rim (accel 12).
        (string Name, float J, float Delay, float Visc, float Friction)[] wheels =
        [
            ("strong dd",   0.010f, 0.008f, 0.05f, 0.010f),
            ("light gear",  0.015f, 0.022f, 0.08f, 0.015f),
            ("pxn-v10",     0.022f, 0.018f, 0.08f, 0.015f),
            ("belt",        0.050f, 0.018f, 0.06f, 0.020f),
            ("heavy rim",   0.080f, 0.016f, 0.12f, 0.020f),
        ];

        foreach (var w in wheels)
        {
            foreach (string sc in (ReadOnlySpan<string>)["noisy_hold", "fast_reversal"])
            {
                cases++;
                var (maxErr, lateOsc, disAt) = Simulate(w.J, w.Delay, w.Visc, w.Friction, sc, strength: 1f);
                worstErr = MathF.Max(worstErr, maxErr);
                worstOsc = MathF.Max(worstOsc, lateOsc);
                if (disAt >= 0f) problems.Add(FormattableString.Invariant($"{w.Name} ({sc}): false takeover at {disAt:0.00} s (maxErr {maxErr:0.000}, lateOsc {lateOsc:0.000})"));
                if (lateOsc > 0.005f) problems.Add(FormattableString.Invariant($"{w.Name} ({sc}): oscillated with amplitude {lateOsc:0.000}"));
            }

            foreach (float strength in (ReadOnlySpan<float>)[1.0f, 0.5f])
            {
                cases++;
                var (_, _, twistAt) = Simulate(w.J, w.Delay, w.Visc, w.Friction, "hand_twist", strength);
                if (twistAt < 0f || twistAt - 1.2f > 0.35f)
                    problems.Add(FormattableString.Invariant($"{w.Name} (hand twist, strength {strength:0.0}): detected at {(twistAt < 0 ? "never" : $"{(twistAt - 1.2f) * 1000:0} ms")}"));

                cases++;
                var (_, _, holdAt) = Simulate(w.J, w.Delay, w.Visc, w.Friction, "hand_hold", strength);
                if (holdAt < 0f || holdAt - 1.2f > 0.45f)
                    problems.Add(FormattableString.Invariant($"{w.Name} (hand hold in turn, strength {strength:0.0}): detected at {(holdAt < 0 ? "never" : $"{(holdAt - 1.2f) * 1000:0} ms")}"));
            }
        }
        return (problems, FormattableString.Invariant($"{cases} cases across {wheels.Length} wheel models (max steady osc {worstOsc:0.0000}, max track err {worstErr:0.000})"));
    }

    private static (float MaxErr, float LateOsc, float DisengageAt) Simulate(float j, float delay, float visc, float friction, string scenario, float strength)
    {
        const float dt = 0.004f;
        int steps = (int)(3.0f / dt);
        int delaySteps = Math.Max(1, (int)MathF.Round(delay / dt));
        var pipe = new Queue<float>(new float[delaySteps]);
        var servo = new WheelServo();
        var detector = new ServoTakeoverDetector();

        float x = 0f, v = 0f, velEst = 0f, lastX = 0f;
        float maxErr = 0f, lateMin = float.MaxValue, lateMax = float.MinValue;
        float disengageAt = -1f;

        for (int k = 0; k < steps; k++)
        {
            float t = k * dt;
            float rawTarget = scenario switch
            {
                "noisy_hold" => MathF.Min(0.25f, 0.35f * MathF.Max(0f, t - 0.1f)) + (t > 0.6f ? 0.015f * MathF.Sin(MathF.Tau * 8.5f * t) : 0f),
                "fast_reversal" => t < 0.2f ? 0f : t < 0.6f ? 0.27f * (t - 0.2f) / 0.4f : t < 0.75f ? 0.27f - 0.17f * (t - 0.6f) / 0.15f : t < 0.90f ? 0.10f + 0.13f * (t - 0.75f) / 0.15f : 0.23f,
                "hand_twist" => 0f,
                "hand_hold" => t < 1.2f ? 0f : MathF.Min(0.25f, 0.40f * (t - 1.2f)),
                _ => 0f,
            };

            float instV = (x - lastX) / dt;
            velEst += (instV - velEst) * (1f - MathF.Exp(-dt / 0.010f));
            lastX = x;

            float f = servo.Step(rawTarget, x, velEst, dt);
            float err = servo.Target - x;
            pipe.Enqueue(f * strength);
            float applied = pipe.Dequeue();

            float ext = scenario switch
            {
                "hand_twist" when t >= 1.2f => -0.25f,
                "hand_hold" when t >= 1.2f => -40f * x - 2f * v,
                _ => 0f,
            };
            float net = applied + ext - visc * v;
            float a;
            if (MathF.Abs(v) < 1e-3f)
            {
                if (MathF.Abs(net) <= friction) { a = 0f; v = 0f; }
                else a = (net - MathF.CopySign(friction, net)) / j;
            }
            else a = (net - MathF.CopySign(friction, v)) / j;
            v += a * dt;
            x = Math.Clamp(x + v * dt, -1f, 1f);

            if (t > 0.2f) maxErr = MathF.Max(maxErr, MathF.Abs(err));
            if (t > 1.5f) { lateMin = MathF.Min(lateMin, x); lateMax = MathF.Max(lateMax, x); }

            // 100 Hz control tick check (every 10-12 ms).
            if (k % 3 == 0 && t > 0.2f && disengageAt < 0f)
            {
                bool settled = t > 0.9f;
                if (detector.Update(settled, t, err, err, f, velEst, servo.TargetVelocity, 0.012f))
                    disengageAt = t;
            }
        }
        float lateOsc = lateMax > lateMin ? (lateMax - lateMin) * 0.5f : 0f;
        return (maxErr, lateOsc, disengageAt);
    }
}

/// <summary>
/// Detects when the driver intentionally twists or holds the steering wheel against <see cref="WheelServo"/>.
/// Requires a consistent error direction across the hold window and scales tracking thresholds with the motor's
/// recent target speed so fast turns and steering reversals never trigger false disengages.
/// </summary>
public sealed class ServoTakeoverDetector
{
    public const float TorqueForce = 0.16f;         // sustained motor resistance against a hand (~6-7 deg twist at Stiffness = 10)
    public const float TorqueError = 0.013f;        // ~6 deg on a 900 deg wheel
    public const float AngleError = 0.020f;         // ~9 deg resisting the motor
    public const float HardAngleError = 0.045f;     // ~20 deg firm deliberate turn (always overrides quickly)
    public const int HoldTicks = 8;                 // 80 ms consistent-direction hold (rejects brief oscillation peaks)
    public const int FastHoldTicks = 5;             // 50 ms for large deliberate deflection

    private int _holdCount;
    private int _holdSign;
    private float _recentTargetSpeed;

    public void Reset()
    {
        _holdCount = 0;
        _holdSign = 0;
        _recentTargetSpeed = 0f;
    }

    public bool Update(bool settled, double engagedAge, float trackErr, float directErr, float wheelForce, float wheelVel, float targetVel, float dt)
    {
        float absTvel = float.IsFinite(targetVel) ? MathF.Abs(targetVel) : 0f;
        _recentTargetSpeed = MathF.Max(absTvel, _recentTargetSpeed * MathF.Exp(-dt / 0.35f));

        int errSign = MathF.Sign(trackErr);
        if (errSign == 0)
        {
            _holdCount = 0;
            _holdSign = 0;
            return false;
        }

        bool resistingMotor = MathF.Sign(wheelVel) != errSign || MathF.Abs(wheelVel) < 0.12f;
        float errMag = MathF.Abs(trackErr);
        float angleMag = !float.IsNaN(directErr) ? MathF.Abs(directErr) : errMag;
        float slewMargin = 0.035f * _recentTargetSpeed;

        bool torqueHold = settled && resistingMotor
            && MathF.Abs(wheelForce) >= TorqueForce
            && errMag >= TorqueError + 0.020f * _recentTargetSpeed
            && MathF.Sign(wheelForce) == errSign;
        bool angleHold = settled && resistingMotor && angleMag > AngleError + slewMargin;
        bool hardHold = settled && angleMag > HardAngleError + slewMargin;
        bool earlyOverride = !settled && engagedAge > 0.15 && resistingMotor && angleMag > HardAngleError;

        if (torqueHold || angleHold || hardHold || earlyOverride)
        {
            if (errSign == _holdSign) _holdCount++;
            else { _holdSign = errSign; _holdCount = 1; }
            int needed = (hardHold || earlyOverride) ? FastHoldTicks : HoldTicks;
            return _holdCount >= needed;
        }

        _holdCount = 0;
        _holdSign = 0;
        return false;
    }
}
