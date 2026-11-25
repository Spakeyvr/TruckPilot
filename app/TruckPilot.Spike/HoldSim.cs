using TruckPilot.Ipc;

namespace TruckPilot.Spike;

/// <summary>
/// Offline check of HeadingHold against a simple kinematic truck: 60 Hz physics, ~43 ms input delay
/// (measured in-game), ~30 ms game steering smoothing (measured), and noisy yaw. Not exact game
/// physics: it only checks for oscillation and twitching before an in-game test.
/// </summary>
internal static class HoldSim
{
    public static int Run()
    {
        bool allOk = true;
        foreach (var (speedKmh, maxWheelRad, wheelbase) in new[] { (50f, 0.6f, 3.8f), (80f, 0.6f, 3.8f), (90f, 0.7f, 3.4f), (60f, 0.5f, 4.5f) })
            allOk &= RunCase(speedKmh, maxWheelRad, wheelbase);
        Console.WriteLine(allOk ? "SIM OK" : "SIM PROBLEMS");
        return allOk ? 0 : 1;
    }

    private static bool RunCase(float speedKmh, float maxWheelRad, float wheelbase)
    {
        var rng = new Random(1);
        var hold = new HeadingHold();
        float v = speedKmh / 3.6f;
        double heading = 0.2;                       // unit range
        float effective = 0f;
        var delayLine = new Queue<float>(Enumerable.Repeat(0f, 3)); // ~3 physics frames ≈ 43-50 ms
        ulong simUs = 1_000_000;
        var t = new TpTelemetry { Speed = v, Heading = (float)heading, PausedSimulationTimeUs = simUs };
        hold.Engage(t, 0);
        heading += 3.0 / 360.0;                     // disturbance: truck now 3 deg off target
        double nowMs = 0, physMs = 0;
        float cmd = 0, prevCmd = 0, maxErrAfter8s = 0, sumAbsDelta = 0; int signFlips = 0;
        // Zigzag detector: a reversal only counts if the wheel swung back by more than MinSwing
        // (0.001 = about 0.45 deg of a 900 deg wheel), i.e. something a driver could see.
        const float MinSwing = 0.001f;
        float extreme = 0; int dir = 0; float maxSwing = 0;

        for (int tick = 0; tick < 2000; tick++)     // 20 s at 100 Hz
        {
            nowMs += 10;
            while (physMs + 1000.0 / 60 <= nowMs)   // 60 Hz physics
            {
                physMs += 1000.0 / 60;
                delayLine.Enqueue(cmd);
                float delayed = delayLine.Dequeue();
                effective += (delayed - effective) * 0.45f;          // game smoothing ~30 ms
                double yawRate = v / wheelbase * Math.Tan(effective * maxWheelRad); // rad/s
                yawRate += (rng.NextDouble() - 0.5) * 0.004;         // chassis wobble
                heading += yawRate / (2 * Math.PI) / 60.0;
                simUs += 16_667;
                t.Heading = (float)(heading - Math.Floor(heading));
                t.PausedSimulationTimeUs = simUs;
                t.AngVelY = (float)(yawRate / (2 * Math.PI) + (rng.NextDouble() - 0.5) * 0.01); // raw: much noisier
            }
            cmd = hold.Update(t, nowMs);
            float d = cmd - prevCmd; prevCmd = cmd;
            sumAbsDelta += MathF.Abs(d);
            if (dir >= 0 && cmd > extreme) extreme = cmd;
            else if (dir <= 0 && cmd < extreme) extreme = cmd;
            if (dir == 0) { if (MathF.Abs(cmd) > MinSwing) { dir = MathF.Sign(cmd); extreme = cmd; } }
            else if ((extreme - cmd) * dir > MinSwing)
            {
                if (nowMs > 3000) { signFlips++; maxSwing = MathF.Max(maxSwing, (extreme - cmd) * dir); } // ignore the initial correction
                dir = -dir; extreme = cmd;
            }
            if (nowMs > 8000) maxErrAfter8s = MathF.Max(maxErrAfter8s, MathF.Abs(hold.LastErrRad) * 180 / MathF.PI);
        }

        bool settled = maxErrAfter8s < 0.3f;
        bool calm = signFlips <= 4;                 // visible wheel reversals between 3 s and 20 s
        Console.WriteLine($"{speedKmh,3} km/h  lock {maxWheelRad:0.0} rad  L {wheelbase:0.0} m :  error after 8 s <= {maxErrAfter8s:0.00} deg {(settled ? "ok" : "NOT SETTLED")}" +
                          $"   visible reversals {signFlips,3} (max swing {maxSwing:0.0000}) {(calm ? "ok" : "JITTERY")}   total wheel travel {sumAbsDelta:0.000}");
        return settled && calm;
    }
}
