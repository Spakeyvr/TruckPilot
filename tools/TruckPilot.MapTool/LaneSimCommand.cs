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
            // And on the plain motorway it should simply hold the set speed cleanly (flat check: no brake pumping).
            var m = LaneKeepSim.Run(lanes, start, height, heading, 60f / 3.6f, 200f, 0.3f, setSpeed: kmh / 3.6f, gradeOverride: _ => 0f);
            bool hold = m.Ended == null && MathF.Abs(m.EndSpeed - kmh / 3.6f) < 1.0f && m.MaxSpeed < kmh / 3.6f + 1.0f && m.MaxOffset < 0.6f
                        && m.LateMaxSpeed - m.LateMinSpeed < 2.5f / 3.6f && m.BrakeSeconds < 0.5f;
            ok &= hold;
            Console.WriteLine($"{(hold ? "PASS" : "FAIL")}  speed control, motorway from 60 km/h: reaches {m.EndSpeed * 3.6f:0.0} km/h (set {kmh:0}), highest {m.MaxSpeed * 3.6f:0.0}, after 60 s {m.LateMinSpeed * 3.6f:0.0}-{m.LateMaxSpeed * 3.6f:0.0}, braked {m.BrakeSeconds:0.0} s, max offset {m.MaxOffset:0.00} m, ended: {m.Ended ?? "time up"}");
            // Same motorway WITH real map elevations (uphill/downhill grades): stays within +/-1.5 km/h of set speed.
            var mh = LaneKeepSim.Run(lanes, start, height, heading, 60f / 3.6f, 200f, 0.3f, setSpeed: kmh / 3.6f);
            bool holdHills = mh.Ended == null && MathF.Abs(mh.EndSpeed - kmh / 3.6f) < 1.0f && mh.MaxSpeed < kmh / 3.6f + 1.0f && mh.MaxOffset < 0.6f
                             && mh.LateMaxSpeed - mh.LateMinSpeed < 2.5f / 3.6f && mh.BrakeOnsets <= 3;
            ok &= holdHills;
            Console.WriteLine($"{(holdHills ? "PASS" : "FAIL")}  speed control, motorway with map hills: reaches {mh.EndSpeed * 3.6f:0.0} km/h (set {kmh:0}), after 60 s {mh.LateMinSpeed * 3.6f:0.0}-{mh.LateMaxSpeed * 3.6f:0.0}, brake onsets {mh.BrakeOnsets}, max offset {mh.MaxOffset:0.00} m, ended: {mh.Ended ?? "time up"}");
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
            // Wheel servo stability & takeover detection: no oscillation or false disengages on noisy tight turns / fast reversals,
            // while real hand twists and holds still disengage promptly across wheel types and motor strength settings.
            var (problems, summary) = WheelServo.SelfCheck();
            ok &= problems.Count == 0;
            Console.WriteLine($"{(problems.Count == 0 ? "PASS" : "FAIL")}  wheel servo & takeover: {summary}");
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
        {
            // Curve positioning & smooth curve speed on a real winding single-lane country road (road look5 1/1 from drive log):
            // no lane to the right -> gently hugs the inside of curb-side bends, stays centered away from oncoming traffic on left bends,
            // scales back inside bias with a long trailer, and takes curves without drifting outside, jittering, or brake-pumping;
            // on a multi-lane motorway with a lane to the right -> sticks closely to the lane center.
            var country = LaneKeepSim.Run(lanes, new Vector2(15454.24f, 7342.02f), 92.62f, 0.50213f, 62f / 3.6f, 90f, 0f, setSpeed: 85f / 3.6f, settle: 6f, trace: Environment.GetEnvironmentVariable("TP_TRACE") == "3" ? Console.WriteLine : null);
            var countryTrailer = LaneKeepSim.Run(lanes, new Vector2(15454.24f, 7342.02f), 92.62f, 0.50213f, 62f / 3.6f, 90f, 0f, setSpeed: 85f / 3.6f, settle: 6f, trailerLength: 13.6f);
            var leftLane = LaneKeepSim.Run(lanes, start, height, heading, kmh / 3.6f, 200f, 0f, laneChanges: [(10f, -1)]);
            bool insideOk = country.Ended == null && country.CurveInsideMean > 0.08f && country.OncomingCurveInsideMax < 0.22f && country.CurveOutsideMax < 0.25f && country.SteeringJitter < 0.00012f;
            bool trailerOk = countryTrailer.Ended == null && countryTrailer.CurveInsideMean < country.CurveInsideMean && countryTrailer.CurveOutsideMax < 0.25f && countryTrailer.SteeringJitter < 0.00012f;
            bool centerOk = leftLane.Ended == null && leftLane.RightLaneCurveMaxOffset < 0.30f && leftLane.SteeringJitter < 0.00012f;
            bool curveSpeedOk = country.Ended == null && country.MaxCurveTargetJump < 0.6f && country.BrakeOnsets <= 12 && country.BrakeChatter <= 1 && country.MaxLateralAcceleration < 3.4f && country.MaxThrottleBrakeOverlap < 0.01f;
            ok &= insideOk && trailerOk && centerOk && curveSpeedOk;
            Console.WriteLine($"{(insideOk ? "PASS" : "FAIL")}  curve positioning (no right lane, winding road): mean inside {country.CurveInsideMean:+0.00;-0.00} m, max toward oncoming {country.OncomingCurveInsideMax:+0.00;-0.00} m, max outside {country.CurveOutsideMax:+0.00;-0.00} m, jitter {country.SteeringJitter * 1e5:0.0}e-5");
            Console.WriteLine($"{(trailerOk ? "PASS" : "FAIL")}  curve positioning (13.6 m trailer, winding road): mean inside {countryTrailer.CurveInsideMean:+0.00;-0.00} m, max outside {countryTrailer.CurveOutsideMax:+0.00;-0.00} m, jitter {countryTrailer.SteeringJitter * 1e5:0.0}e-5");
            Console.WriteLine($"{(centerOk ? "PASS" : "FAIL")}  curve positioning (lane to right, motorway): max |offset| in bends {leftLane.RightLaneCurveMaxOffset:0.00} m, jitter {leftLane.SteeringJitter * 1e5:0.0}e-5");
            Console.WriteLine($"{(curveSpeedOk ? "PASS" : "FAIL")}  winding road curve speed: speed {country.MinSpeed * 3.6f:0}-{country.MaxSpeed * 3.6f:0} km/h, max lat {country.MaxLateralAcceleration:0.0} m/s2, target max jump {country.MaxCurveTargetJump * 3.6f:0.0} km/h, brake onsets {country.BrakeOnsets} (chatter {country.BrakeChatter}), max brake {country.MaxBrake:0.00}");
        }
        {
            // Hills (uphill -> crest -> downhill) for both light truck and heavy loaded trailer:
            // tight speed control on uphills, no crest overshoot, smooth downhill speed holding without brake pumping.
            static float HillProfile(float t) => t < 20f ? 0f : t < 55f ? 0.045f : t < 65f ? 0.045f - 0.010f * (t - 55f) : t < 110f ? -0.055f : 0f;
            float set = 80f / 3.6f;
            var light = LaneKeepSim.Run(lanes, start, height, heading, set, 130f, 0f, setSpeed: set, gradeOverride: HillProfile);
            bool lightOk = light.Ended == null && light.MinSpeed > 75f / 3.6f && light.MaxSpeed < 83f / 3.6f && light.BrakeOnsets <= 3 && light.MaxThrottleBrakeOverlap < 0.01f;
            ok &= lightOk;
            Console.WriteLine($"{(lightOk ? "PASS" : "FAIL")}  hills (+4.5% -> -5.5%, empty truck): speed {light.MinSpeed * 3.6f:0.0}-{light.MaxSpeed * 3.6f:0.0} km/h (set 80), brake onsets {light.BrakeOnsets}, max brake {light.MaxBrake:0.00}");

            // Heavy loaded trailer (~0.72 m/s2 max flat throttle accel, low coast drag): adapts gain and holds downhill cleanly.
            var heavy = LaneKeepSim.Run(lanes, start, height, heading, set, 130f, 0f, setSpeed: set, throttleAccel: 0.72f, coastDrag: 0.06f, aeroDrag: 0.00022f, gradeOverride: HillProfile);
            bool heavyOk = heavy.Ended == null && heavy.MinSpeed > 66f / 3.6f && heavy.MaxSpeed < 83.5f / 3.6f && heavy.BrakeOnsets <= 3 && heavy.MaxThrottleBrakeOverlap < 0.01f;
            ok &= heavyOk;
            Console.WriteLine($"{(heavyOk ? "PASS" : "FAIL")}  hills (+4.5% -> -5.5%, heavy trailer): speed {heavy.MinSpeed * 3.6f:0.0}-{heavy.MaxSpeed * 3.6f:0.0} km/h (set 80), brake onsets {heavy.BrakeOnsets}, max brake {heavy.MaxBrake:0.00}");

            // Mismatched map grade (real slope is 1.5% steeper downhill than map reports): closed-loop control still holds speed cleanly.
            var mismatched = LaneKeepSim.Run(lanes, start, height, heading, set, 130f, 0f, setSpeed: set, gradeOverride: HillProfile, physicsGradeBias: -0.015f);
            bool mismatchOk = mismatched.Ended == null && mismatched.MinSpeed > 75f / 3.6f && mismatched.MaxSpeed < 84f / 3.6f && mismatched.BrakeOnsets <= 3 && mismatched.MaxThrottleBrakeOverlap < 0.01f;
            ok &= mismatchOk;
            Console.WriteLine($"{(mismatchOk ? "PASS" : "FAIL")}  hills (mismatched map grade -1.5% bias): speed {mismatched.MinSpeed * 3.6f:0.0}-{mismatched.MaxSpeed * 3.6f:0.0} km/h (set 80), brake onsets {mismatched.BrakeOnsets}, max brake {mismatched.MaxBrake:0.00}");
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
