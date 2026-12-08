namespace TruckPilot.Core;

public enum MotorTestState { Waiting, Testing, Failed, Done }

/// <summary>
/// Finds out which way a positive force turns a force feedback wheel, with three light pushes: one way, then twice
/// the other way. Each push starts on a wheel at rest, grows slowly and ends as soon as the wheel has moved a little,
/// so a strong wheel gets no more force than it needs. Wheels with little friction keep rolling after a push (a PXN
/// V10 does, for half a second), so the next push waits until the wheel has stopped.
///
/// All three have to give the same answer. Two of them are the same way because a hand that wiggles the wheel goes
/// back and forth, and would pass a test of one push each way.
/// </summary>
public sealed class MotorDirectionTest
{
    private const float MaxForce = 0.15f;           // of the wheel's maximum
    private const float ForceRate = 0.5f;           // per second
    private const float MinMove = 0.005f;           // a push has worked: about 2 degrees on a 900 degree wheel
    private const float MaxMove = 0.10f;            // far more than these pushes cause: a hand is turning the wheel
    private const double MinPushSeconds = 0.03;     // moved sooner than any push could: a hand again
    private const double MaxPushSeconds = 0.6, MaxRollSeconds = 2.0;
    private const float StillMove = 0.0015f;        // at rest: moved less than this ...
    private const double StillSeconds = 0.15;       // ... for this long
    private const double RetrySeconds = 15;
    private static readonly int[] Pushes = [1, -1, -1];

    private int _push, _answer;                     // pushes finished, and what they said so far
    private bool _started, _pushing;
    private double _since, _restSince, _retryAt = double.NegativeInfinity;
    private float _origin, _from, _restAt = float.NaN;

    public MotorTestState State { get; private set; }
    /// <summary>The result once <see cref="State"/> is Done: +1 or -1.</summary>
    public int Sign { get; private set; }

    /// <summary>Starts over (the wait after a failed test stays).</summary>
    public void Reset()
    {
        _push = _answer = Sign = 0;
        _started = _pushing = false;
        _restAt = float.NaN;
        State = MotorTestState.Waiting;
    }

    /// <summary>Call for every reading of the wheel (position -1..1). Returns the force to apply, -1..1 of the wheel's maximum.</summary>
    public float Step(double now, float x)
    {
        if (State == MotorTestState.Done) return 0;
        if (now < _retryAt) { State = MotorTestState.Failed; return 0; }

        if (float.IsNaN(_restAt) || MathF.Abs(x - _restAt) > StillMove) { _restAt = x; _restSince = now; }
        bool still = now - _restSince >= StillSeconds;

        if (!_started)
        {
            State = MotorTestState.Waiting;
            if (!still) return 0;
            _started = true;
            _origin = x;
            Push(now, x);
        }
        State = MotorTestState.Testing;
        if (MathF.Abs(x - _origin) > MaxMove) return Fail(now);

        if (!_pushing)
        {
            if (!still) return now - _since > MaxRollSeconds ? Fail(now) : 0;
            Push(now, x);
        }
        double pushed = now - _since;
        float moved = x - _from;
        if (MathF.Abs(moved) < MinMove)
            return pushed > MaxPushSeconds ? Fail(now) : Pushes[_push] * MathF.Min(MaxForce, ForceRate * (float)pushed);

        int answer = MathF.Sign(moved) * Pushes[_push];
        if (pushed < MinPushSeconds || (_push > 0 && answer != _answer)) return Fail(now);
        _answer = answer;
        _pushing = false;
        _since = _restSince = now;
        _restAt = x;
        if (++_push == Pushes.Length) { Sign = answer; State = MotorTestState.Done; }
        return 0;
    }

    private void Push(double now, float x) { _pushing = true; _since = now; _from = x; }

    private float Fail(double now)
    {
        Reset();
        _retryAt = now + RetrySeconds;
        State = MotorTestState.Failed;
        return 0;
    }

    /// <summary>Runs the test on simulated wheels, without hardware. Returns what went wrong, if anything, and a summary.</summary>
    public static (List<string> Problems, string Summary) SelfCheck()
    {
        var problems = new List<string>();
        int wheels = 0, hands = 0;
        double slowest = 0;
        float furthest = 0;

        // Left alone, every wheel has to give the right answer: from heavy to very strong, stiff or almost free of
        // friction, with some delay. The PXN V10 in the drive logs has accel 17-40 and starts to move at 1-2 % force.
        foreach (float accel in (ReadOnlySpan<float>)[10, 17, 20, 30, 40, 100, 300])
            foreach (float friction in (ReadOnlySpan<float>)[0.01f, 0.015f, 0.02f, 0.05f, 0.10f])
                foreach (float damping in (ReadOnlySpan<float>)[0.3f, 1.3f, 3f])
                    foreach (int delay in (ReadOnlySpan<int>)[0, 3, 7])       // steps of 4 ms
                        foreach (int sign in (ReadOnlySpan<int>)[-1, 1])
                        {
                            var (found, seconds, reach) = Simulate(accel, friction, damping, delay, sign);
                            wheels++;
                            slowest = Math.Max(slowest, seconds);
                            furthest = MathF.Max(furthest, reach);
                            if (found != sign) problems.Add(FormattableString.Invariant($"wheel with accel {accel}, friction {friction}, damping {damping}, delay {delay * 4} ms, sign {sign}: found {found}"));
                        }

        // Held or turned by hand, whatever the motor does, there is nothing to find.
        void Hand(string name, Func<double, float> at)
        {
            hands++;
            var test = new MotorDirectionTest();
            for (double t = 0; t < 60; t += 0.004) test.Step(t, MathF.Round(at(t) / 0.0004f) * 0.0004f);
            if (test.Sign != 0) problems.Add($"{name}: found {test.Sign}");
        }
        Hand("held still", _ => 0.02f);
        foreach (float v in (ReadOnlySpan<float>)[0.005f, 0.02f, 0.1f, 0.4f]) Hand($"turned steadily at {v}", t => (float)(v * t));
        foreach (float size in (ReadOnlySpan<float>)[0.004f, 0.01f, 0.02f, 0.05f, 0.09f])
            foreach (float period in (ReadOnlySpan<float>)[0.4f, 0.7f, 1f, 1.5f, 2f, 3f, 5f])
                for (int phase = 0; phase < 8; phase++)
                {
                    double start = phase * Math.PI / 4;
                    Hand(FormattableString.Invariant($"wiggled by {size} every {period} s, phase {phase}"), t => (float)(size * Math.Sin(start + t * Math.Tau / period)));
                }
        return (problems, FormattableString.Invariant($"{wheels} simulated wheels (slowest {slowest:0.0} s, moved at most {furthest:0.000}), {hands} cases of a hand on the wheel"));
    }

    /// <summary>A wheel with Coulomb friction: accel = acceleration at full force, friction = the force it starts to move at.</summary>
    private static (int Sign, double Seconds, float Reach) Simulate(float accel, float friction, float damping, int delay, int sign)
    {
        const int sub = 8;
        const float h = 0.004f / sub;
        var test = new MotorDirectionTest();
        var pipeline = new Queue<float>(new float[delay]);
        float x = 0, v = 0, reach = 0;
        for (int i = 0; i < 2500; i++)
        {
            pipeline.Enqueue(test.Step(i * 0.004, MathF.Round(x / 0.0004f) * 0.0004f));
            if (test.State == MotorTestState.Done) return (test.Sign, i * 0.004, reach);
            float push = accel * sign * pipeline.Dequeue(), drag = accel * friction;
            for (int k = 0; k < sub; k++)
            {
                if (v == 0 && MathF.Abs(push) <= drag) break;
                int way = v != 0 ? MathF.Sign(v) : MathF.Sign(push);
                float next = v + (push - damping * v - drag * way) * h;
                v = v * next < 0 && MathF.Abs(push) <= drag ? 0 : next;
                x += v * h;
            }
            reach = MathF.Max(reach, MathF.Abs(x));
        }
        return (0, 10, reach);
    }
}
