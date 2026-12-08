using System.Globalization;
using System.Numerics;
using TruckPilot.Core;
using TruckPilot.Map;

namespace TruckPilot.MapTool;

/// <summary>
/// lane-sim [x y z headingUnit [km/h [seconds]]]: simulated lane keeping on the real map, with the controller's
/// idea of the truck right and wrong. Defaults to the motorway of the first recorded test drive.
/// </summary>
internal static class LaneSimCommand
{
    public static int Run(string gameDir, string[] args)
    {
        float F(int i, float fallback) => args.Length > i ? float.Parse(args[i], CultureInfo.InvariantCulture) : fallback;
        var start = new Vector2(F(1, 16001.56f), F(3, 21596.03f));
        float height = F(2, 6.8f), heading = F(4, 0.8055f), kmh = F(5, 85f), seconds = F(6, 600f);
        var lanes = LiveCommand.LoadLanes(gameDir);

        var cases = new (string Name, float Offset, float Gain, float Delay, float Lag)[]
        {
            ("truck as measured, starts 1.2 m right", 1.2f, 0.188f, 0.045f, 0.20f),
            ("truck as measured, starts 1.2 m left", -1.2f, 0.188f, 0.045f, 0.20f),
            ("truck turns 30% less than assumed", 0.5f, 0.132f, 0.045f, 0.20f),
            ("truck turns 30% more than assumed", 0.5f, 0.244f, 0.045f, 0.20f),
            ("slow truck: 120 ms delay, 0.4 s lag", 0.5f, 0.188f, 0.120f, 0.40f),
        };
        bool ok = true;
        LaneKeepSimResult? first = null;
        foreach (var c in cases)
        {
            var r = LaneKeepSim.Run(lanes, start, height, heading, kmh / 3.6f, seconds, c.Offset, c.Gain, c.Delay, c.Lag);
            first ??= r;
            bool pass = r.MaxOffset < 0.6f && r.Meters > 1000 && r.SteeringJitter < 0.00012f;
            ok &= pass;
            Console.WriteLine($"{(pass ? "PASS" : "FAIL")}  {c.Name,-40} {r.Meters / 1000,5:0.0} km  max offset {r.MaxOffset:0.00} m  rms {r.RmsOffset:0.00} m  " +
                              $"jitter {r.SteeringJitter * 1e5:0.0}e-5  max steering {r.MaxSteering:0.000} ({r.MaxSteeringRate:0.00}/s)  max lateral {r.MaxLateralAcceleration:0.0} m/s2  gain {c.Gain:0.000} learned {r.LearnedGain:0.000}  " +
                              $"ended: {r.Ended ?? "time up"} at x {r.EndPosition.X:0} z {r.EndPosition.Y:0}");
        }
        {
            var r = LaneKeepSim.Run(lanes, start, height, heading, kmh / 3.6f, 150f, 0.3f, laneChanges: [(20f, -1), (40f, 1), (60f, -1), (61f, -1), (85f, 1), (110f, -1), (130f, 1)]);
            bool pass = r.MaxOffset < 0.6f && r.Ended == null && r.LaneChanges.Count(c => c.Contains("done")) >= 3;
            ok &= pass;
            Console.WriteLine($"{(pass ? "PASS" : "FAIL")}  lane changes on request: max distance from the planned path {r.MaxOffset:0.00} m, max lateral {r.MaxLateralAcceleration:0.0} m/s2, ended: {r.Ended ?? "time up"}");
            foreach (string c in r.LaneChanges) Console.WriteLine("      " + c);
        }
        {
            // Speed control on, and a lane change to the right that leads onto an exit ramp: it has to slow down for the ramp by itself.
            // The ramp forks about evenly; the right branch is the one with the tight loop.
            Lane? RightBranch(Lane lane) => Vector2.Distance(lane.Points[^1], new Vector2(17533f, 21194f)) > 3f ? null
                : LaneGraph.Successors(lanes, lane).MaxBy(c => { var a = lane.Points[^1] - lane.Points[^2]; var b = c.Points[^1] - c.Points[^2]; return MathF.Atan2(a.X * b.Y - a.Y * b.X, Vector2.Dot(a, b)); });
            var r = LaneKeepSim.Run(lanes, start, height, heading, kmh / 3.6f, 110f, 0.3f, laneChanges: [(45f, 1)], chooser: RightBranch, setSpeed: kmh / 3.6f, trace: Environment.GetEnvironmentVariable("TP_TRACE") == "1" ? Console.WriteLine : null);
            bool pass = r.MaxOffset < 0.6f && r.Ended == null && r.MaxLateralAcceleration < 3.8f && r.MaxSpeed < kmh / 3.6f + 1.5f && r.MinSpeed < 50f / 3.6f && r.MaxThrottleBrakeOverlap < 0.01f;
            ok &= pass;
            Console.WriteLine($"{(pass ? "PASS" : "FAIL")}  speed control, taking an exit: speed {r.MinSpeed * 3.6f:0}-{r.MaxSpeed * 3.6f:0} km/h (set {kmh:0}), end {r.EndSpeed * 3.6f:0}, max lateral {r.MaxLateralAcceleration:0.0} m/s2, max brake {r.MaxBrake:0.00}, max offset {r.MaxOffset:0.00} m, ended: {r.Ended ?? "time up"} after {r.Seconds:0} s at x {r.EndPosition.X:0.0} z {r.EndPosition.Y:0.0}");
            foreach (string c in r.LaneChanges) Console.WriteLine("      " + c);
            // And on the plain motorway it should simply hold the set speed.
            var m = LaneKeepSim.Run(lanes, start, height, heading, 60f / 3.6f, 200f, 0.3f, setSpeed: kmh / 3.6f);
            bool hold = m.Ended == null && MathF.Abs(m.EndSpeed - kmh / 3.6f) < 1.0f && m.MaxSpeed < kmh / 3.6f + 1.0f && m.MaxOffset < 0.6f
                        && m.LateMaxSpeed - m.LateMinSpeed < 2.5f / 3.6f && m.BrakeSeconds < 0.5f;
            ok &= hold;
            Console.WriteLine($"{(hold ? "PASS" : "FAIL")}  speed control, motorway from 60 km/h: reaches {m.EndSpeed * 3.6f:0.0} km/h (set {kmh:0}), highest {m.MaxSpeed * 3.6f:0.0}, after 60 s {m.LateMinSpeed * 3.6f:0.0}-{m.LateMaxSpeed * 3.6f:0.0}, braked {m.BrakeSeconds:0.0} s, max offset {m.MaxOffset:0.00} m, ended: {m.Ended ?? "time up"}");
        }
        {
            // A car ahead: 120 m in front doing 60 km/h; after a minute it brakes to a stop, waits, and drives off at 70.
            float set = kmh / 3.6f;
            float Car(float t) => t < 60 ? 60 / 3.6f : t < 75 ? MathF.Max(0, 60 / 3.6f - 2.5f * (t - 60)) : t < 90 ? 0 : MathF.Min(70 / 3.6f, 1.2f * (t - 90));
            var r = LaneKeepSim.Run(lanes, start, height, heading, set, 150f, 0.3f, setSpeed: set, lead: (120f, Car), trace: Environment.GetEnvironmentVariable("TP_TRACE") == "2" ? Console.WriteLine : null);
            float wanted = 5f + 2.2f * r.EndSpeed;
            bool pass = r.Ended == null && r.MinGap > 2.5f && r.MinSpeed < 0.3f && r.MaxBrake < 0.6f && MathF.Abs(r.EndSpeed - 70 / 3.6f) < 1.5f && MathF.Abs(r.EndGap - wanted) < 0.35f * wanted && r.MaxOffset < 0.6f;
            ok &= pass;
            Console.WriteLine($"{(pass ? "PASS" : "FAIL")}  following a car that stops and drives off: smallest gap {r.MinGap:0.0} m, lowest speed {r.MinSpeed * 3.6f:0} km/h, end {r.EndSpeed * 3.6f:0} km/h with {r.EndGap:0} m gap (wanted {wanted:0}), max brake {r.MaxBrake:0.00}, followed for {r.SecondsFollowing:0} s, ended: {r.Ended ?? "time up"}");

            // A car standing in the lane, first seen 160 m ahead at full speed.
            var q = LaneKeepSim.Run(lanes, start, height, heading, set, 60f, 0.3f, setSpeed: set, lead: (160f, _ => 0f));
            bool stop = q.Ended == null && q.MinGap > 2.0f && q.EndSpeed < 0.3f && q.EndGap < 12f;
            ok &= stop;
            Console.WriteLine($"{(stop ? "PASS" : "FAIL")}  stopping behind a standing car seen at 160 m: stops {q.EndGap:0.0} m behind it (smallest gap {q.MinGap:0.0} m), max brake {q.MaxBrake:0.00}, end speed {q.EndSpeed * 3.6f:0.0} km/h, ended: {q.Ended ?? "time up"}");
        }
        {
            // Regression test (A1): 100 Hz control loop fed by game frames at 30, 60 and 144 fps.
            // Lane changes must stay at 5.5 s +/- 0.3 s and brake build-up must agree across frame rates within one frame.
            float[] rates = [30f, 60f, 144f];
            float[] brakeTimes = new float[rates.Length];
            for (int i = 0; i < rates.Length; i++)
            {
                float fps = rates[i];
                var r = LaneKeepSim.Run(lanes, start, height, heading, kmh / 3.6f, 70f, 0.3f, laneChanges: [(20f, -1), (40f, 1)], gameFps: fps);
                bool lcOk = r.Ended == null && r.MaxOffset < 0.6f && r.LaneChangeDurations.Count == 2
                            && r.LaneChangeDurations.All(d => MathF.Abs(d - 5.5f) <= 0.3f);
                brakeTimes[i] = LaneKeepSim.MeasureBrakeBuildUp(fps);
                ok &= lcOk && float.IsFinite(brakeTimes[i]);
                string durs = string.Join(", ", r.LaneChangeDurations.Select(d => $"{d:0.00}s"));
                Console.WriteLine($"{(lcOk ? "PASS" : "FAIL")}  100 Hz loop at {fps,3:0} fps: lane changes [{durs}], max offset {r.MaxOffset:0.00} m, brake build-up {brakeTimes[i] * 1000:0} ms, ended: {r.Ended ?? "time up"}");
            }
            float spread = brakeTimes.Max() - brakeTimes.Min();
            float oneFrame = 1f / rates.Min();
            bool brakeOk = brakeTimes.All(float.IsFinite) && spread <= oneFrame;
            ok &= brakeOk;
            Console.WriteLine($"{(brakeOk ? "PASS" : "FAIL")}  brake build-up spread across 30/60/144 fps: {spread * 1000:0} ms (limit {oneFrame * 1000:0} ms)");
        }
        {
            // Regression test (B1): with game cruise control active, SpeedKeeper sends no throttle but still brakes for slower traffic.
            var sk = new SpeedKeeper { SetSpeed = 23.6f };
            SpeedOutput clear = default, slowed = default;
            for (int i = 0; i < 30; i++) clear = sk.Update(20f, 0.01f, null, 0f, lead: null, gameCruiseControl: true);
            for (int i = 0; i < 30; i++) slowed = sk.Update(23.6f, 0.01f, null, 0f, lead: new LeadVehicle(25f, 10f), gameCruiseControl: true);
            bool ccOk = clear.Throttle == 0f && clear.Brake == 0f && slowed.Throttle == 0f && slowed.Brake > 0.1f;
            ok &= ccOk;
            Console.WriteLine($"{(ccOk ? "PASS" : "FAIL")}  braking with game cruise control on: clear (thr {clear.Throttle:0.00} brk {clear.Brake:0.00}), slower lead (thr {slowed.Throttle:0.00} brk {slowed.Brake:0.00})");
        }
        {
            // The wheel motor's direction test, on simulated wheels: always right when left alone, never fooled by a hand.
            var (problems, summary) = MotorDirectionTest.SelfCheck();
            ok &= problems.Count == 0;
            Console.WriteLine($"{(problems.Count == 0 ? "PASS" : "FAIL")}  wheel motor direction: {summary}");
            foreach (string p in problems.Take(10)) Console.WriteLine($"         {p}");
        }
        {
            // Intersections: goes straight on where it can (even if a turn starts in the same direction), and still sees a real turn coming.
            (bool Found, float Distance, int TurnSign) Turn(float x, float z, float headingUnit)
            {
                float h = headingUnit * 2 * MathF.PI;
                var fwd = new Vector2(-MathF.Sin(h), -MathF.Cos(h));
                if (lanes.Locate(x, z, fwd, 37.7f) is not { } match) return (false, -1f, 0);
                var route = new LaneRoute(lanes, match.Lane);
                if (route.Track(new Vector2(x, z), fwd) is not RoutePose pose) return (false, -1f, 0);
                route.Extend(pose.S, 320f);
                return route.UpcomingIntersectionTurn(pose.S, 100f);
            }
            var straight = Turn(-11845f, -1875.4f, 0.66894f);
            var forced = Turn(-11950.5f, -1989.8f, 0.42319f);
            bool junctionsOk = !straight.Found && straight.Distance >= 0 && forced.Found;
            ok &= junctionsOk;
            Console.WriteLine($"{(junctionsOk ? "PASS" : "FAIL")}  intersections: {(straight.Found ? "turns" : "straight on")} where straight on is possible, {(forced.Found ? "sees the turn" : "misses the turn")} where it is not");
        }
        if (first != null)
        {
            Console.WriteLine("largest offset per 20 s of the first drive:");
            foreach (var w in first.Worst.OrderByDescending(w => w.Offset).Take(8)) Console.WriteLine($"   {w.Offset:0.00} m at {w.Meters / 1000:0.0} km on {w.Where}");
        }
        Console.WriteLine(ok ? "LANE SIM OK" : "LANE SIM FAILED");
        return ok ? 0 : 1;
    }
}
