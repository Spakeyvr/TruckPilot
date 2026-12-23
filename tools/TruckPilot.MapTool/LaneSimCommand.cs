using System.Globalization;
using System.Numerics;
using TruckPilot.Core;
using TruckPilot.Ipc;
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
        // The upper deck passes directly under the test point in plan view.
        // The lower deck is 0.5 m away laterally and carries the actual lead.
        var crossing = new LaneRoute(lanes, new Lane
        {
            Points = [new(0, -20), new(0, 20), new(-20, 20), new(-20, 0), new(20, 0)],
            Heights = [10, 10, 5, 0, 0]
        });
        var car = new RoadUser(new(0, 0.5f), 0, Vector2.UnitX, 10, 4, 2);
        bool ok = TrafficLogic.Assess(crossing, 85, 0, 15, [car]).LeadIndex == 0
            && TrafficLogic.Assess(crossing, 85, 0, 15, [car with { Height = 10 }]).LeadIndex == -1
            && crossing.Project(car.Position, 85, 95, 3, 0) == null;
        Console.WriteLine($"{(ok ? "PASS" : "FAIL")}  traffic on overlapping decks and projection limits");
        {
            var sample = new TpTelemetry { PosZ = 10, Speed = 12 };
            bool valid = sample.HasDrivingData && !default(TpTelemetry).HasDrivingData
                && !(sample with { InputSteering = float.NaN }).HasDrivingData
                && !(sample with { PosX = double.PositiveInfinity }).HasDrivingData
                && !(sample with { Speed = float.NaN }).HasDrivingData;
            ok &= valid;
            Console.WriteLine($"{(valid ? "PASS" : "FAIL")}  invalid telemetry rejected before driver input filtering");
        }
        {
            // Recorded 2026-12-14. The ger31 city approach uses an expressway
            // lane template. GPS used to take the right turn through mod_ger_75.
            static Vector2 Dir(float h) => new(-MathF.Sin(h * MathF.Tau), -MathF.Cos(h * MathF.Tau));
            Lane At(float x, float y, float z, float h) => lanes.Locate(x, z, Dir(h), y)!.Value.Lane;
            var approach = At(18349.83f, 38.36f, 20173.57f, 0.6348f);
            var destLane = At(18310.87f, 49.76f, 20520f, 0.49465f);
            var graph = new LaneGraph(lanes);
            bool cityOk = RoutePlan.FindCity(graph, "berlin") is { IsDepot: false };
            ok &= cityOk;
            Console.WriteLine($"{(cityOk ? "PASS" : "FAIL")}  city-only destinations keep lane keeping on arrival");
            var plan = new RoutePlan(graph, new Destination("", "", destLane.Points[0], [destLane.Index], false));
            var pos = new Vector2(18349.83f, 20173.57f);
            var advice = plan.Advise(approach, LaneGraph.Along(approach, pos));
            var junction = plan.BestSuccessor(approach)!;
            var raw = new LaneRoute(lanes, approach) { Choose = plan.BestSuccessor };
            var safe = new LaneRoute(lanes, approach) { Choose = plan.MotorwaySuccessor };
            float at = safe.Track(pos, Dir(0.6348f))!.Value.S;
            raw.Extend(at, 120);
            safe.Extend(at, 120);
            var motorway = At(17639.10f, 45.13f, 19451.89f, 0.50284f);
            var exit = plan.Advise(motorway, 0);
            bool localOk = !safe.IsHighwayAt(at) && plan.MotorwaySuccessor(approach) == null
                && plan.MotorwaySuccessor(junction) == null && advice.Maneuver == "Turn right"
                && advice.ManeuverIn is > 15 and < 35 && raw.UpcomingIntersectionTurn(at, 50).Found
                && !safe.UpcomingIntersectionTurn(at, 50).Found
                && Vector2.Distance(raw.PointAt(at + 55), safe.PointAt(at + 55)) > 15;
            var split = plan.MotorwaySuccessor(motorway);
            bool motorwayOk = RoutePlan.IsHighway(motorway) && exit.Maneuver == "Exit right"
                && split != null && graph.Next[split.Index].Length > 1
                && plan.MotorwaySuccessor(split) is Lane ramp && ramp == plan.BestSuccessor(split);
            ok &= localOk && motorwayOk;
            Console.WriteLine($"{(localOk && motorwayOk ? "PASS" : "FAIL")}  NoA: motorway {exit.Maneuver} ({motorwayOk}), city {advice.Maneuver} in {advice.ManeuverIn:0.0} m ({localOk}), turn detected {raw.UpcomingIntersectionTurn(at, 50).Found}, straight {(!safe.UpcomingIntersectionTurn(at, 50).Found)}");

            // The outside lane takes a parallel collector for 1.2 km, then
            // rejoins the same motorway. A through trip should move left once.
            var onward = At(11756.33f, 76.56f, 15357.43f, 0.26210f);
            var main = new RoutePlan(graph, new Destination("", "", onward.Points[0], [onward.Index], false));
            var outer = At(13010.82f, 73.62f, 14649.94f, 0.25436f);
            var stay = main.Advise(outer, LaneGraph.Along(outer, new(13010.82f, 14649.94f)));
            var viaMain = LaneKeepSim.Run(lanes, new(13010.82f, 14649.94f), 73.62f, 0.25436f, 16.1f, 40,
                setSpeed: 85 / 3.6f, plan: main, chooser: main.MotorwayContinuation, gameFps: 60, settle: 1);
            bool through = stay is { LaneChange: -1, ChangeHere: true } && viaMain.Ended == null
                && viaMain.LaneChangeDurations is [> 5.4f and < 5.6f] && viaMain.MaxOffset < 0.6f;
            ok &= through;
            Console.WriteLine($"{(through ? "PASS" : "FAIL")}  move left to stay on the motorway instead of taking the parallel slip road");

            // The separate ramp has no lane to change into until just before
            // the merge. Its single-lane bends should never trigger a blinker.
            var entryLane = At(12194.04f, 78.05f, 15030.52f, 0.35070f);
            var entry = new LaneRoute(lanes, entryLane) { Choose = main.MotorwayContinuation };
            entry.Extend(0, 360);
            var join = entry.NextMotorwayChange(main, 0);
            var viaRamp = LaneKeepSim.Run(lanes, new(12194.04f, 15030.52f), 78.05f, 0.35070f, 20, 18,
                setSpeed: 85 / 3.6f, plan: main, chooser: main.MotorwayContinuation, gameFps: 60, settle: 1);
            bool merging = join is { Direction: -1, Merge: true } m && !m.Due(20, 5.5f)
                && entry.NextMotorwayChange(main, m.OpensIn - 15) is { } close && close.Due(20, 5.5f)
                && viaRamp.Ended == null && viaRamp.LaneChangeDurations is [>= 3 and <= 5.6f] && viaRamp.MaxOffset < 0.6f;
            ok &= merging;
            Console.WriteLine($"{(merging ? "PASS" : "FAIL")}  wait for the merge lane, then complete one controlled change to the left");

            var offRamp = At(14765.86f, 64.05f, 13531.82f, 0.76106f);
            var leave = new RoutePlan(graph, new Destination("", "", offRamp.Points[0], [offRamp.Index], false));
            var exitLane = At(14508.53f, 63.19f, 13557.53f, 0.755f);
            var highway = new LaneRoute(lanes, exitLane) { Choose = leave.MotorwayContinuation };
            highway.Extend(0, 360);
            var open = highway.NextMotorwayChange(leave, 0);
            var leaving = LaneKeepSim.Run(lanes, new(14508.53f, 13557.53f), 63.19f, 0.755f, 20, 16,
                setSpeed: 85 / 3.6f, plan: leave, chooser: leave.MotorwayContinuation, gameFps: 60, settle: 1);
            bool exitOk = open is { Direction: 1, Merge: false } && leaving.LaneChangeDurations is [>= 3 and <= 5.6f]
                && leaving.MaxOffset < 0.6f && raw.NextMotorwayChange(plan, at) == null;
            ok &= exitOk;
            Console.WriteLine($"{(exitOk ? "PASS" : "FAIL")}  cross into an opening exit lane with a controlled lane change");

            var keeper = new LaneKeeper(lanes) { RouteChooser = leave.MotorwayContinuation };
            var o = keeper.Update(new(14508.53f, 13557.53f), 63.19f, Dir(0.755f), 20, 0.02f);
            bool gaps = keeper.TryEngage(o);
            var original = keeper.Route!;
            var opening = original.NextMotorwayChange(leave, o.S)!.Value;
            // Get to the opening without taking the exit spline. A car in the
            // new lane blocks the request even though we are inside a prefab.
            float startS = o.S;
            for (float d = 0; d < opening.OpensIn + 2; d += 0.5f)
            {
                var (p, f, y) = original.Sample(startS + d);
                o = keeper.Update(p, y, f, 20, 0.025f);
            }
            var (point, along, ground) = original.Sample(o.S);
            var turn = original.NextMotorwayChange(leave, o.S);
            var adjacent = car with { Position = point + 4.5f * new Vector2(-along.Y, along.X), Height = ground, Forward = along, Speed = 20 };
            var traffic = TrafficLogic.Assess(original, o.S, 0, 20, [adjacent]);
            gaps &= turn is { OpensIn: <= 0, Direction: 1 } && keeper.LaneChangeBlocker(traffic, 1, turn) == 0
                && keeper.LaneChangeBlocker(TrafficPicture.Empty, 1, turn) == -1 && !keeper.ChangingLanes
                && turn.Value.StopBeforeMerge(true) == null
                && join!.Value.StopBeforeMerge(true) is > 0
                && keeper.RequestLaneChange(1, point, along, turn) == LaneChangeResult.Started
                && keeper.ChangingLanes && keeper.CurrentOffset < -3f
                && TrafficLogic.OverlapsLaneChange(keeper.Route!, keeper.CurrentS, 15, adjacent)
                && keeper.TryAbortLaneChange(point, along) && keeper.Route == original && keeper.AbortingLaneChange;
            ok &= gaps;
            Console.WriteLine($"{(gaps ? "PASS" : "FAIL")}  blocked exit waits on the through lane, cut-in aborts, blocked merge has stopping room");

            // Recorded at 170.44 s and 171.68 s. Waiting for the 1.2 s NoA
            // handoff left just 5 m to the taper and commanded a stop on a clear road.
            var rejoin = At(6868.22f, 41.78f, 15480.31f, 0.06651f);
            var beyond = At(6818.26f, 41.79f, 15378.89f, 0.06944f);
            var resume = new RoutePlan(graph, new Destination("", "", beyond.Points[^1], [beyond.Index], false));
            var approachRoute = new LaneRoute(lanes, rejoin);
            approachRoute.Extend(0, 360);
            var atEngage = approachRoute.NextMotorwayChange(resume, LaneGraph.Along(rejoin, new(6868.22f, 15480.31f)));
            var late = approachRoute.NextMotorwayChange(resume, LaneGraph.Along(rejoin, new(6856.92f, 15454.88f)));
            var replay = LaneKeepSim.Run(lanes, new(6868.22f, 15480.31f), 41.78f, 0.06651f, 23.15f, 8,
                setSpeed: 85 / 3.6f, plan: resume, chooser: resume.MotorwayContinuation, gameFps: 60, settle: 0.5f);
            bool clearMerge = atEngage is { Merge: true, Direction: -1 } early && early.CanRequest(false, 23.15f, 5.5f)
                && early.StopBeforeMerge(false) == null && late is { TargetIn: > 4 and < 6 } nearEnd
                && nearEnd.StopBeforeMerge(false) == null && nearEnd.StopBeforeMerge(true) != null
                && replay.LaneChangeDurations is [>= 3 and < 4] && replay.MaxBrake < 0.05f && replay.MinSpeed > 22;
            ok &= clearMerge;
            Console.WriteLine($"{(clearMerge ? "PASS" : "FAIL")}  re-engage on clear acceleration lane without a takeover stop (peak brake {replay.MaxBrake:0.000})");
        }
        var target = new LaneRoute(lanes, new Lane { Points = [new(0, 0), new(50, 0)], Heights = [0, 0] });
        var rearCar = car with { Position = new(-6, 0) };
        bool overlap = TrafficLogic.OverlapsLaneChange(target, 2, 15, rearCar)
            && !TrafficLogic.OverlapsLaneChange(target, 2, 15, rearCar with { Height = 8 })
            && !TrafficLogic.OverlapsLaneChange(target, 2, 15, rearCar with { Position = new(-6, 4) })
            && TrafficLogic.OverlapsLaneChange(target, 2, 15, car with { Position = new(18, 0), Length = 16 })
            && !TrafficLogic.OverlapsLaneChange(target, 2, 15, car with { Position = new(18, 0) });
        ok &= overlap;
        Console.WriteLine($"{(overlap ? "PASS" : "FAIL")}  lane-change overlap at route start and long trailer clearance");
        {
            var straight = new LaneRoute(lanes, new Lane { Points = [new(0, 0), new(500, 0)], Heights = [0, 0] });
            // Both closing cars reach the truck or trailer after the early-abort window, before completion.
            int Blocker(float x, float speed) => TrafficLogic.Assess(straight, 200, 0, 20,
                [car with { Position = new(x, -4.5f), Speed = speed }], rearOverhang: 25).BlockerLeft;
            bool safe = Blocker(255, 10) == 0 && Blocker(68, 40) == 0
                && Blocker(255, 20) == -1 && Blocker(68, 20) == -1
                && Blocker(350, 10) == -1 && Blocker(150, float.NaN) == 0
                && Blocker(300, float.NaN) == 0 && Blocker(300, 0) == 0;
            // A car 201 m behind reaches the trailer in 4.35 s. Check both the
            // approach before a freshly started route and an existing route.
            int Rear(float s, float behind, float seconds) => TrafficLogic.Assess(straight, s, 0, 8,
                [car with { Position = new(s - behind, -4.5f), Speed = 48 }], rearOverhang: 25, laneChangeSeconds: seconds).BlockerLeft;
            foreach (float s in new[] { 100f, 300f })
                safe &= Rear(s, 201, 5.5f) == 0 && Rear(s, 201, 3) == -1
                    && Rear(s, 270, 5.5f) == -1 && Rear(s, 270, 7) == 0;
            ok &= safe;
            Console.WriteLine($"{(safe ? "PASS" : "FAIL")}  lane changes check closing traffic through completion");
        }
        var caseStart = start;
        if (args.Length == 1)
        {
            // Zürich ger2a ramp, 2026-12-14. The chord-based spline misplaced
            // the stopped truck by 5.08 m. Check a world anchor independently
            // of the controller, which can follow even a misplaced path well.
            var stop = lanes.Locate(-4296.63f, 18795.07f, -Vector2.UnitY, 39.48f);
            var ramp = LaneKeepSim.Run(lanes, new(-4398.09f, 18893.65f), 43.8f, 0.828f, 15.7f, 24f,
                settle: 1f, setSpeed: 85f / 3.6f, trailerLength: 13.6f);
            bool rampOk = stop is { Distance: < 1.5f } && stop.Value.Lane.Road?.Look?.Token == "ger2a"
                && ramp.Ended == null && ramp.Meters > 250f && ramp.MaxOffset < 0.6f;
            ok &= rampOk;
            Console.WriteLine($"{(rampOk ? "PASS" : "FAIL")}  Zurich ramp check: recorded stop {stop?.Distance:0.00} m from center, simulated max offset {ramp.MaxOffset:0.00} m over {ramp.Meters:0} m");

            // Zürich at_1400f -> ger16 -> at_1400l. An auxiliary lane opens
            // and closes on the right while the truck continues straight.
            var through = LaneKeepSim.Run(lanes, new(-5362.9f, 18130f), 46.33f, 0.15441f,
                85f / 3.6f, 7f, settle: 0f, trailerLength: 13.6f);
            bool throughOk = through.Ended == null && through.Meters > 145f && through.MaxOffset < 0.25f;
            ok &= throughOk;
            Console.WriteLine($"{(throughOk ? "PASS" : "FAIL")}  Zurich through lane at merge: {through.MaxOffset:0.00} m max over {through.Meters:0} m");

            // Apply the test offsets from lane center. The recorded motorway
            // position itself is already 0.85 m to the right of center.
            var forward = new Vector2(-MathF.Sin(heading * MathF.Tau), -MathF.Cos(heading * MathF.Tau));
            caseStart = lanes.Locate(start.X, start.Y, forward, height)?.Closest ?? start;
        }
        LaneKeepSimResult? first = null;
        foreach (var c in cases)
        {
            var r = LaneKeepSim.Run(lanes, caseStart, height, heading, kmh / 3.6f, seconds, c.Offset, c.Gain, c.Delay, c.Lag);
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
            // Same game frames, with extra polling between them. Neither learning nor curve
            // smoothing should depend on how often the control loop sees a repeated frame.
            var once = new SpeedKeeper { SetSpeed = 25 };
            var polled = new SpeedKeeper { SetSpeed = 25 };
            float delta = 0;
            for (int i = 0; i < 400; i++)
            {
                float v = 12 + i * 0.02f;
                var route = i < 300 ? null : crossing;
                var a = once.Update(v, 0.03f, route, 5);
                var b = polled.Update(v, 0.03f, route, 5);
                var repeat = polled.Update(v, 0, route, 5, speedDt: 0);
                delta = MathF.Max(delta, MathF.Abs(a.Throttle - b.Throttle));
                delta = MathF.Max(delta, MathF.Abs(a.Brake - b.Brake));
                delta = MathF.Max(delta, MathF.Abs(a.Target - repeat.Target));
            }
            bool stable = delta < 1e-5f;
            ok &= stable;
            Console.WriteLine($"{(stable ? "PASS" : "FAIL")}  duplicate frames preserve pedal learning and curve target (max difference {delta:0.00000})");
        }
        {
            var sk = new SpeedKeeper { SetSpeed = 25 };
            for (int i = 0; i < 150; i++) sk.Update(10, 0.01f, null, 0);
            var lift = sk.Update(10, 0, null, 0, throttleOverride: true, speedDt: 0);
            bool released = lift.Throttle == 0 && lift.Brake == 0;
            ok &= released;
            Console.WriteLine($"{(released ? "PASS" : "FAIL")}  driver accelerator immediately releases both assisted pedals");
        }
        {
            var sk = new SpeedKeeper { SetSpeed = 25 };
            var route = new LaneRoute(lanes, new Lane { Points = [new(0, 0), new(40, 0)], Heights = [0, 0] });
            var straight = sk.Curves(route, 0, 20);
            route.Extend(0, 80);
            bool wasDeadEnd = route.DeadEnd;
            route.Choose = _ => new Lane { Points = [new(40, 0), new(40, 50)], Heights = [0, 0] };
            route.Rechoose(0);
            route.Extend(0, 80);
            var turn = sk.Curves(route, 0, 20);
            bool updated = wasDeadEnd && turn.Here < straight.Here && turn == new SpeedKeeper { SetSpeed = 25 }.Curves(route, 0, 20)
                && sk.Curves(crossing, 0, 20) == new SpeedKeeper { SetSpeed = 25 }.Curves(crossing, 0, 20);
            ok &= updated;
            Console.WriteLine($"{(updated ? "PASS" : "FAIL")}  curve preview updates after route extension and replacement");
        }
        {
            bool smooth = true;
            foreach (float dt in new[] { 1f / 30, 1f / 60, 0.01f })
            {
                var sk = new SpeedKeeper { SetSpeed = 22 };
                SpeedOutput last = default;
                for (int i = 0; i < 100; i++) last = sk.Update(0, dt, null, 0, new LeadVehicle(4, 0));
                smooth &= last.Brake >= 0.34f && last.Throttle == 0;
                for (int i = 0; i < 100; i++)
                {
                    last = sk.Update(0, dt, null, 0, trafficKnown: false);
                    smooth &= last.Brake >= 0.34f && last.Throttle == 0;
                }
                for (int i = 0; i < 100; i++)
                {
                    var next = sk.Update(0, dt, null, 0, new LeadVehicle(10, 3));
                    smooth &= next.Throttle * next.Brake == 0 && last.Brake - next.Brake <= 1.5f * dt + 1e-5f
                        && next.Throttle - last.Throttle <= dt + 1e-5f;
                    last = next;
                }
                smooth &= last.Throttle > 0 && last.Brake == 0;
            }
            ok &= smooth;
            Console.WriteLine($"{(smooth ? "PASS" : "FAIL")}  standstill hold survives traffic outage and releases smoothly when the lead moves");
        }
        {
            var sk = new SpeedKeeper { SetSpeed = 25 };
            for (int i = 0; i < 100; i++) sk.Update(15, 0.01f, null, 0);
            // The reminder can expire after the intersection scan, without a stop distance.
            var stop = sk.Update(15, 0.01f, null, 0, forceStop: true);
            bool stopping = stop.Throttle == 0 && stop.Brake > 0 && stop.Limiter == SpeedLimiter.Stop;
            ok &= stopping;
            Console.WriteLine($"{(stopping ? "PASS" : "FAIL")}  takeover immediately cuts power and brakes without a distance");
        }
        {
            var pedal = new AcceleratorTakeover();
            pedal.Begin(alreadyPressed: false);
            // At 30 fps one frame of old throttle can be read three or four times.
            bool deliberate = !pedal.Update(true, 0.03, 0.9f, 0.15f)
                && !pedal.Update(false, 0.04, 0.9f, 0.15f) && !pedal.Update(false, 0.05, 0.9f, 0.15f)
                && !pedal.Update(true, 0.07, 0, 0);
            pedal.Begin(alreadyPressed: true);
            deliberate &= !pedal.Update(true, 1, 0.5f, 0) && !pedal.Update(true, 2.49, 0.5f, 0)
                && !pedal.Update(false, 2.5, 0.5f, 0) && pedal.Update(true, 2.51, 0.5f, 0);
            pedal.Begin(alreadyPressed: true);
            deliberate &= !pedal.Update(true, 3, 0, 0) && !pedal.Update(true, 3.03, 0.5f, 0)
                && !pedal.Update(true, 3.07, 0.5f, 0) && pedal.Update(true, 3.10, 0.5f, 0);
            ok &= deliberate;
            Console.WriteLine($"{(deliberate ? "PASS" : "FAIL")}  accelerator takeover needs fresh frames and respects a held pedal");
        }
        {
            // Traffic drops out while the game is still seeing the initial navigation press.
            var cancel = new BlinkerCancel();
            cancel.Request(-1, 10);
            bool separate = cancel.Update(0, 10, -1, true) == 0 && cancel.Update(0.01, 10, -1, false) == 0
                && cancel.Update(0.03, 11, -1, true) == 0 && cancel.Update(0.06, 12, -1, false) == -1
                && cancel.Update(0.07, 12, -1, false) == -1 && cancel.Update(0.09, 13, 0, true) == 0 && !cancel.Pending;
            cancel.Request(1, 14);
            separate &= cancel.Update(0.12, 14, 1, true) == 0 && cancel.Update(0.15, 15, 0, false) == 0 && !cancel.Pending
                && !cancel.CanSignalAgain(0.2) && cancel.CanSignalAgain(0.6);
            ok &= separate;
            Console.WriteLine($"{(separate ? "PASS" : "FAIL")}  blinker cancellation waits for release and respects game auto-cancel");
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
        if (first is { Trace.Count: > 120 } && first.Ended?.StartsWith("the lane ends", StringComparison.Ordinal) == true)
        {
            // "Take over immediately": up to the place where the first drive ran out of lane, the truck has to stop by itself in time.
            Vector2 a = first.Trace[^120], d = Vector2.Normalize(first.Trace[^119] - a);
            var at = lanes.Locate(a.X, a.Y, d)!.Value;
            var r = LaneKeepSim.Run(lanes, at.Closest, at.Height, MathF.Atan2(-d.X, -d.Y) / MathF.Tau, kmh / 3.6f, 60f, setSpeed: kmh / 3.6f, stopAtTrouble: true);
            bool pass = r.Ended == null && r.StopReason == "the lane ends" && r.EndSpeed < 0.1f && r.EndRouteAhead > 1f && r.MaxOffset < 0.6f && r.MaxBrake < 0.5f;
            ok &= pass;
            Console.WriteLine($"{(pass ? "PASS" : "FAIL")}  take over alert where the lane ends: stops {r.EndRouteAhead:0.0} m before the end, max brake {r.MaxBrake:0.00}, max offset {r.MaxOffset:0.00} m, reason: {r.StopReason ?? "none"}, ended: {r.Ended ?? "time up"}");
        }
        {
            var problems = HazardSwitch.SelfCheck();
            ok &= problems.Count == 0;
            Console.WriteLine($"{(problems.Count == 0 ? "PASS" : "FAIL")}  hazard lights: on once, off again only if TruckPilot switched them on");
            foreach (string p in problems) Console.WriteLine($"         {p}");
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
