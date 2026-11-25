using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Runtime.InteropServices;
using TruckPilot.Core;
using TruckPilot.Ipc;
using TruckPilot.Map;
using TruckPilot.Map.Scs;

namespace TruckPilot.App;

/// <summary>Everything the screen needs for one frame. Copied out of the control loop under a lock.</summary>
internal sealed class DriveState
{
    public bool Connected, Paused, Engaged, CanEngage;
    public Vector2 Position;            // map plane: x = east, y = south
    public float Height;
    public Vector2 Forward = new(0, -1);
    public float Speed, SpeedLimit;     // m/s
    public bool LeftBlinker, RightBlinker;
    public LaneKeepOutput Lane;
    public Vector2[] RoutePoints = [];
    public float[] RouteHeights = [];
    public string Message = "";
    public bool MessageIsWarning;
    public double MessageAgeSeconds;
    public float SteeringGain;

    /// <summary>Where the truck is going to drive, starting at the truck (only while lane keeping is on).</summary>
    public Vector2[] PathPoints = [];
    public float[] PathHeights = [];
    /// <summary>Center of the lane the truck is assigned to, from a little behind the truck to well ahead. During a lane change this is the lane it is moving into.</summary>
    public Vector2[] LanePoints = [];
    public float[] LaneHeights = [];
    /// <summary>The blinker the driver has set: -1 = left, +1 = right, 0 = none (or hazards).</summary>
    public int Signal;
    /// <summary>True while the blinker asks for a lane change that cannot start yet.</summary>
    public bool SignalWaiting;

    /// <summary>Speed control: the set speed and the speed it is aiming for right now (m/s), and what limits it.</summary>
    public float SetSpeed, TargetSpeed;
    public SpeedLimiter Limiter;
    public bool ThrottleOverride;
    public string WheelStatus = "";

    /// <summary>Other vehicles near the truck.</summary>
    public ShownVehicle[] Vehicles = [];
    /// <summary>The truck's own trailers, the one hitched to the truck first.</summary>
    public ShownTrailer[] Trailers = [];
    public string TrafficStatus = "";

    /// <summary>Navigation: a line about the route, the next maneuver ("Exit right in 1.2 km"), and whether TruckPilot follows the route.</summary>
    public string NavStatus = "", Maneuver = "";
    public bool NoaOn;
}

internal enum Chime { None, Engage, Disengage, TakeOver, LaneChange, NoaEnding, Arrived, NoaEngage, SpeedSet }

/// <summary>
/// The control loop: reads the truck's state from the game plugin 100 times a second, runs lane keeping and speed
/// control and sends steering, throttle and brake back. F5 switches it on and off, F6 / F7 lower and raise the set
/// speed, F8 always switches everything off. Like the real thing it hands back the moment the driver brakes or
/// turns the wheel; pressing the accelerator only overrides the speed for as long as it is pressed.
/// </summary>
internal sealed class Autopilot : IDisposable
{
    private const float BrakeThreshold = 0.05f;
    // Taking over with the wheel. With a force feedback wheel and hands off, the game's own feedback also turns
    // the wheel, against whatever the truck is steering: on 2026-11-25 it crept to about 0.9 times the steering
    // with the opposite sign, at up to 0.03 per second, and that ended a lane change halfway. A hand moves the
    // wheel faster or further than that. So a takeover is either a quick movement (against where the wheel was a
    // third of a second ago) or a large one (against where it was when engaging), and both limits grow by however
    // much the truck's own steering has changed over the same time. The wheel reading is smoothed first, because
    // subtracting our own steering from the game's total leaves short spikes whenever the steering changes.
    private const float QuickOverride = 0.02f;       // about 9 deg on a 900 deg wheel
    private const float LargeOverride = 0.07f;       // about 30 deg
    private const float QuickSeconds = 0.3f;
    private const int OverrideTicks = 4;             // ... held for 40 ms
    // While the wheel's motor holds the wheel at the truck's steering, taking over is simply holding the wheel
    // away from where the motor wants it: this far (about 18 deg on a 900 deg wheel) for a tenth of a second.
    private const float ServoOverride = 0.04f;
    private const int ServoOverrideTicks = 10;
    private const float PedalThreshold = 0.05f;
    private const float SpeedStep = 5f / 3.6f;       // F6 / F7

    private readonly LaneKeeper _keeper;
    private readonly SharedMemoryLink _link = new();
    private readonly Thread _thread;
    private readonly object _gate = new();
    private readonly Stopwatch _clock = Stopwatch.StartNew();
    private readonly DriveLog _log = new();
    private volatile bool _quit;

    // control-loop state
    private TpTelemetry _t;
    private bool _valid;
    private ulong _lastFrame;
    private double _lastFrameChange;
    private float _lastHeading, _yawRate;
    private ulong _lastSimUs;
    private float _wheelAtEngage, _wheelFiltered, _wheelBaseline, _command;
    private float _steerAtEngage, _steerBaseline;
    private const float FadeSeconds = 0.3f;
    private LaneRoute? _routeCached;
    private Vector2[] _routePoints = [];
    private float[] _routeHeights = [];
    private int _overrideCount;
    private LaneKeepOutput _out;
    private string _message = "";
    private bool _warning;
    private double _messageAt;
    private Chime _pendingChime;
    private bool _toggleRequested, _killRequested;
    private int _signal, _signalHandled;         // blinker lever now, and the direction already dealt with while it stays on
    private bool _signalWaiting;
    private int _cancelBlinker;                  // blinker to switch off after a finished lane change
    private double _cancelBlinkerUntil;

    // speed control
    private readonly SpeedKeeper _cruise = new();
    private SpeedOutput _speedOut;
    private float _speedBase, _speedOffset;      // set speed = base (the speed limit while one is known) + the driver's offset
    private int _speedSteps;                     // F6 / F7 presses not yet applied
    private bool _throttleOverride;
    private float _throttleCommand, _brakeCommand;
    // The driver's pedals are what the game reports minus what we sent. While our own pedal value is changing the two
    // are a frame apart and the difference is not zero, so the limits grow with how fast ours is changing.
    private float _throttleBaseline, _brakeBaseline;
    private int _brakeCount;
    private double _throttleOverrideUntil;
    // other traffic
    private readonly TrafficFeed _traffic = new();
    private readonly TrailerFeed _trailers = new();
    private float _rigRear;                      // end of the last trailer, meters behind the truck's reference point
    private double _rigReadAt;
    private TrafficFeed.Snapshot _feed;
    private TrafficPicture _picture = TrafficPicture.Empty;
    private uint _blockerId;                     // the vehicle a wanted lane change is waiting for
    private bool _waitingForTraffic;

    // the physical wheel
    private WheelFeedback? _wheel;
    private double _engagedAt;
    private int _servoOverrideCount;
    private double _frozenWindowAt;              // check that the game still sees the wheel while our motor holds it
    private float _frozenDirect, _frozenGame;
    private int _frozenCount;

    private readonly bool _observeOnly;

    // Navigate on Autopilot: follows the route to the job's destination and changes lanes for it by itself
    private readonly NavigationService _nav;
    private bool _noaEnabled = Settings.Current.NavigationOnStart;     // the navigation key switches it
    /// <summary>While the Controls page waits for a new key, the bindings do nothing.</summary>
    public volatile bool HotkeysPaused;
    private RoutePlan? _planUsed;
    private NavAdvice _advice;
    private double _adviceAt;
    private int _noaSignal;                      // the blinker TruckPilot set for a route lane change
    private int _noaPress;
    private double _noaPressUntil, _noaHoldUntil;
    private bool _arrivalWarned;
    private int _cityLaneHint;

    /// <param name="observeOnly">Only watch (for a single picture): never write anything to the game.</param>
    public Autopilot(LaneMap map, bool observeOnly = false)
    {
        _observeOnly = observeOnly;
        _keeper = new LaneKeeper(map);
        _nav = new NavigationService(map);
        _feed = _traffic.Latest;
        _thread = new Thread(Loop) { IsBackground = true, Name = "control", Priority = ThreadPriority.AboveNormal };
        _thread.Start();
    }

    public void RequestToggle() { lock (_gate) _toggleRequested = true; }
    public void RequestKill() { lock (_gate) _killRequested = true; }

    /// <summary>Gives it a window to register the steering wheel's force feedback with; without one the wheel is left alone.</summary>
    public void AttachWindow(IntPtr window) { lock (_gate) _wheel ??= new WheelFeedback(window) { Enabled = Settings.Current.WheelMotorOnStart }; }

    /// <summary>The wheel, once a window was attached (for its name and buttons).</summary>
    public WheelFeedback? Wheel { get { lock (_gate) return _wheel; } }

    /// <summary>Returns the chime to play since the last call, once.</summary>
    public Chime TakeChime() { lock (_gate) { var c = _pendingChime; _pendingChime = Chime.None; return c; } }

    public DriveState Snapshot()
    {
        lock (_gate)
        {
            float h = _t.Heading * 2 * MathF.PI;
            var state = new DriveState
            {
                Connected = _valid, Paused = _valid && _t.Paused != 0, Engaged = _keeper.Engaged, CanEngage = LaneKeeper.CanEngage(_out) && _t.Speed > 3f,
                Position = new Vector2((float)_t.PosX, (float)_t.PosZ), Height = (float)_t.PosY,
                Forward = new Vector2(-MathF.Sin(h), -MathF.Cos(h)),
                Speed = _t.Speed, SpeedLimit = _t.NavigationSpeedLimit,
                LeftBlinker = _t.LBlinker != 0, RightBlinker = _t.RBlinker != 0,
                Lane = _out,
                RoutePoints = _routePoints, RouteHeights = _routeHeights,
                Message = _message, MessageIsWarning = _warning, MessageAgeSeconds = _clock.Elapsed.TotalSeconds - _messageAt,
                SteeringGain = _keeper.SteeringGain,
                Signal = _signal, SignalWaiting = _signalWaiting,
                SetSpeed = _cruise.SetSpeed, TargetSpeed = _speedOut.Target, Limiter = _speedOut.Limiter, ThrottleOverride = _throttleOverride,
                WheelStatus = _wheel?.Status ?? "",
                Vehicles = _feed.Shown, TrafficStatus = _feed.Status, Trailers = _valid ? _trailers.Read() : [],
                NavStatus = NavLine(), Maneuver = ManeuverLine(), NoaOn = _keeper.Engaged && _planUsed != null,
            };
            if (_blockerId != 0)
            {
                int at = Array.IndexOf(_feed.Ids, _blockerId);
                if (at >= 0) { state.Vehicles = (ShownVehicle[])_feed.Shown.Clone(); state.Vehicles[at] = state.Vehicles[at] with { Blocking = true }; }
            }
            FillPath(state, _keeper);
            return state;
        }
    }

    /// <summary>Adds the planned path and the assigned lane's center line to a state, for the screen.</summary>
    public static void FillPath(DriveState state, LaneKeeper keeper)
    {
        var o = state.Lane;
        if (keeper.Route is not LaneRoute route || !o.HasLane) return;
        float v = MathF.Max(MathF.Abs(state.Speed), 5f);
        if (keeper.Engaged)
        {
            // The planned path: the lane center, shifted by where the truck is expected to be relative to it
            // (its distance from the center now, dying away; during a lane change the S-curve across).
            int n = (int)(MathF.Min(MathF.Max(90f, v * 6f), o.RouteAhead) / 2f) + 1;
            state.PathPoints = new Vector2[n]; state.PathHeights = new float[n];
            for (int i = 0; i < n; i++)
            {
                float y = i * 2f;
                var (p, d, height) = route.Sample(o.S + y);
                state.PathPoints[i] = p + new Vector2(-d.Y, d.X) * keeper.PredictOffset(y / v);
                state.PathHeights[i] = height;
            }
        }
        int m = (int)((15f + MathF.Min(170f, o.RouteAhead)) / 3f) + 1;
        state.LanePoints = new Vector2[m]; state.LaneHeights = new float[m];
        for (int i = 0; i < m; i++) (state.LanePoints[i], _, state.LaneHeights[i]) = route.Sample(o.S - 15f + i * 3f);
    }

    private static string Km(float meters) => meters >= 1000 ? $"{meters / 1000:0.0} km" : $"{MathF.Round(meters / 50) * 50:0} m";

    private string NavLine()
    {
        if (!_noaEnabled) return $"Navigation off ({KeyNames.Describe(Settings.Current.KeyFor(BindAction.Navigation))})";
        string s = _nav.Status;
        if (_planUsed != null && _advice.OnRoute) s += $"  ·  {Km(_advice.ToGoMeters)}";
        else if (_planUsed != null && _out.HasLane) s += "  ·  off the route";
        return s;
    }

    private string ManeuverLine()
    {
        if (_planUsed == null || !_advice.OnRoute) return "";
        if (_advice.ToGoMeters < 1500) return $"Destination in {Km(_advice.ToGoMeters)}";
        if (_advice.LaneChange != 0 && _advice.Deadline < 3000) return $"Get in the {(_advice.LaneChange < 0 ? "left" : "right")} lane within {Km(_advice.Deadline)}";
        if (_advice.Maneuver != null && _advice.ManeuverIn < 5000) return $"{_advice.Maneuver} in {Km(_advice.ManeuverIn)}";
        return "";
    }

    private void Say(string message, bool warning, Chime chime)
    {
        _message = message; _warning = warning; _messageAt = _clock.Elapsed.TotalSeconds;
        if (chime != Chime.None) _pendingChime = chime;
    }

    private void Loop()
    {
        timeBeginPeriod(1);
        const double period = 0.010;
        double next = _clock.Elapsed.TotalSeconds, last = next;
        bool f5Was = false, f6Was = false, f7Was = false, f8Was = false, f9Was = false, f10Was = false;
        while (!_quit)
        {
            double now = _clock.Elapsed.TotalSeconds;
            if (now < next) { Thread.Sleep(1); continue; }
            next += period;
            if (now - next > 0.1) next = now;
            float dt = (float)Math.Clamp(now - last, 0.001, 0.05);
            last = now;

            // The key bindings (Controls page): a keyboard key, read whichever window has the focus, or a wheel button.
            var settings = Settings.Current;
            var wheel = _wheel;
            bool Down(BindAction action)
            {
                if (HotkeysPaused) return false;
                var b = settings.KeyFor(action);
                return (b.Key != 0 && (GetAsyncKeyState(b.Key) & 0x8000) != 0) || (b.WheelButton >= 0 && wheel != null && wheel.Button(b.WheelButton));
            }
            bool f5 = Down(BindAction.Engage), f8 = Down(BindAction.AllOff);
            bool f6 = Down(BindAction.SpeedDown), f7 = Down(BindAction.SpeedUp), f9 = Down(BindAction.WheelMotor);
            bool f10 = Down(BindAction.Navigation);
            TpControl control;
            lock (_gate)
            {
                if (f5 && !f5Was && !_observeOnly) _toggleRequested = true;
                if (f8 && !f8Was) _killRequested = true;
                if (f6 && !f6Was) _speedSteps--;
                if (f7 && !f7Was) _speedSteps++;
                if (f9 && !f9Was && _wheel is WheelFeedback w && !_observeOnly) { w.Enabled = !w.Enabled; Say(w.Enabled ? "Wheel motor on" : "Wheel motor off", false, Chime.None); }
                if (f10 && !f10Was && !_observeOnly) { _noaEnabled = !_noaEnabled; Say(_noaEnabled ? "Navigation on: following the route" : "Navigation off: straight on at junctions", false, Chime.None); }
                control = Tick(now, dt);
            }
            f5Was = f5; f6Was = f6; f7Was = f7; f8Was = f8; f9Was = f9; f10Was = f10;
            if (!_observeOnly) _link.WriteControl(control);
        }
        if (!_observeOnly) _link.WriteControl(new TpControl { Enable = false });
        _wheel?.Release();
        timeEndPeriod(1);
    }

    private TpControl Tick(double now, float dt)
    {
        _valid = _link.TryReadTelemetry(out var t) && (t.PosX != 0 || t.PosZ != 0);
        if (_valid)
        {
            _t = t;
            if (t.FrameCounter != _lastFrame) { _lastFrame = t.FrameCounter; _lastFrameChange = now; }
        }
        bool live = _valid && t.Paused == 0 && now - _lastFrameChange < 0.5;
        bool toggle = _toggleRequested, kill = _killRequested;
        _toggleRequested = _killRequested = false;

        if (!_valid)
        {
            if (_keeper.Engaged) { _keeper.Disengage("lost the game"); Say("Lane keeping off: lost contact with the game", true, Chime.TakeOver); }
            _out = default;
            _command = _throttleCommand = _brakeCommand = 0;
            _wheel?.Release();
            return new TpControl { Enable = false };
        }

        // Turn rate from the heading over the game's own clock: smoother than the raw angular velocity.
        if (t.PausedSimulationTimeUs != _lastSimUs)
        {
            float simDt = (t.PausedSimulationTimeUs - _lastSimUs) / 1e6f;
            if (simDt > 0 && simDt < 0.25f)
            {
                float d = t.Heading - _lastHeading;
                d -= MathF.Round(d);
                _yawRate += (d * 2 * MathF.PI / simDt - _yawRate) * (1 - MathF.Exp(-simDt / 0.10f));
            }
            _lastHeading = t.Heading;
            _lastSimUs = t.PausedSimulationTimeUs;
        }

        float h = t.Heading * 2 * MathF.PI;
        var forward = new Vector2(-MathF.Sin(h), -MathF.Cos(h));
        var position = new Vector2((float)t.PosX, (float)t.PosZ);
        float playerWheel = t.InputSteering - t.SentSteering;       // input.steering includes what we sent
        _wheelFiltered += (playerWheel - _wheelFiltered) * (1 - MathF.Exp(-dt / 0.15f));
        float playerBrake = t.InputBrake - t.SentAbackward, playerThrottle = t.InputThrottle - t.SentAforward;     // the pedals alone, as with the wheel
        _brakeBaseline += (_brakeCommand - _brakeBaseline) * (1 - MathF.Exp(-dt / 0.15f));
        _throttleBaseline += (_throttleCommand - _throttleBaseline) * (1 - MathF.Exp(-dt / 0.15f));
        bool brakePressed = playerBrake > BrakeThreshold + 1.5f * MathF.Abs(_brakeCommand - _brakeBaseline);
        _brakeCount = brakePressed ? _brakeCount + 1 : 0;
        bool braking = _brakeCount >= 3;                                        // 30 ms
        if (playerThrottle > PedalThreshold + 1.5f * MathF.Abs(_throttleCommand - _throttleBaseline)) _throttleOverrideUntil = now + 0.3;

        bool wasEngaged = _keeper.Engaged;
        if (wasEngaged)
        {
            _wheelBaseline += (_wheelFiltered - _wheelBaseline) * (1 - MathF.Exp(-dt / QuickSeconds));
            _steerBaseline += (_out.Steering - _steerBaseline) * (1 - MathF.Exp(-dt / QuickSeconds));
            bool turned = MathF.Abs(_wheelFiltered - _wheelBaseline) > QuickOverride + MathF.Abs(_out.Steering - _steerBaseline)
                       || MathF.Abs(_wheelFiltered - _wheelAtEngage) > LargeOverride + MathF.Abs(_out.Steering - _steerAtEngage);
            _overrideCount = turned ? _overrideCount + 1 : 0;
            // With our motor moving the wheel the rule above cannot be used (the motor itself moves the wheel quickly).
            // Then a takeover is the wheel being held away from where the motor wants it, read from the wheel itself
            // (so it works even if the game should not see the wheel at that moment), after a moment for the wheel
            // to get there. The first time, the motor gives the wheel one short push to learn its direction.
            bool motor = _wheel?.Servoing == true || _wheel?.Probing == true;
            if (_wheel?.Probing == true) _engagedAt = now;
            float direct = _wheel?.Steering ?? float.NaN;
            bool held = motor && _wheel!.Servoing && now - _engagedAt > 1.0 && !float.IsNaN(direct)
                        && MathF.Abs(direct - _out.Steering) > ServoOverride + MathF.Abs(_out.Steering - _steerBaseline);
            _servoOverrideCount = held ? _servoOverrideCount + 1 : 0;
            if (motor)
            {
                _overrideCount = _servoOverrideCount >= ServoOverrideTicks ? OverrideTicks : 0;
                _wheelBaseline = _wheelAtEngage = _wheelFiltered; _steerAtEngage = _out.Steering;       // so the first rule starts afresh if the motor lets go

                // Safety net: if the wheel moves but the game's own reading of it stands still, the game has lost the
                // wheel to us. Then the motor is given up for good, so the wheel and pedals reach the game again.
                if (now - _frozenWindowAt >= 0.5 && !float.IsNaN(direct))
                {
                    bool frozen = _frozenWindowAt > 0 && MathF.Abs(direct - _frozenDirect) > 0.03f && MathF.Abs(_wheelFiltered - _frozenGame) < 0.003f;
                    _frozenCount = frozen ? _frozenCount + 1 : 0;
                    _frozenWindowAt = now; _frozenDirect = direct; _frozenGame = _wheelFiltered;
                    if (_frozenCount >= 2)
                    {
                        _wheel!.Fault("the game stopped seeing the wheel while TruckPilot held it");
                        Say("Wheel motor switched off: the game lost the wheel", true, Chime.None);
                    }
                }
            }
            else { _frozenWindowAt = 0; _frozenCount = 0; }
            if (kill) { _keeper.Disengage("F8"); Say("TruckPilot off", false, Chime.Disengage); }
            else if (toggle) { _keeper.Disengage("F5"); Say("TruckPilot off", false, Chime.Disengage); }
            else if (!live) { _keeper.Disengage("paused"); Say("TruckPilot off: game paused", false, Chime.Disengage); }
            else if (braking) { _keeper.Disengage("brake"); Say("TruckPilot off: brake pressed", false, Chime.Disengage); }
            else if (_overrideCount >= OverrideTicks) { _keeper.Disengage("wheel"); Say("TruckPilot off: you turned the wheel", false, Chime.Disengage); }
            else if (t.Speed < -0.5f) { _keeper.Disengage("reverse"); Say("TruckPilot off: reversing", false, Chime.Disengage); }
        }

        // Navigation: the plan to the destination decides which way the route goes where lanes part.
        var plan = _noaEnabled ? _nav.Plan : null;
        if (!ReferenceEquals(plan, _planUsed))
        {
            _planUsed = plan;
            _keeper.RouteChooser = plan == null ? null : plan.BestSuccessor;
            _arrivalWarned = false;
            _advice = default;
        }

        _out = _keeper.Update(position, (float)t.PosY, forward, t.Speed, dt, _yawRate, t.EffectiveSteering);

        if (now - _adviceAt > 0.2)
        {
            _adviceAt = now;
            _advice = plan != null && _out.HasLane && _out.Lane is Lane here ? plan.Advise(here, LaneGraph.Along(here, position)) : default;
        }

        // Copy of the route for the screen, renewed only when the route changes or grows.
        var route = _keeper.Route;
        if (!ReferenceEquals(route, _routeCached) || (route != null && route.Points.Count != _routePoints.Length))
        {
            _routeCached = route;
            _routePoints = route?.Points.ToArray() ?? [];
            _routeHeights = route?.Heights.ToArray() ?? [];
        }

        // Other traffic: which vehicle is ahead in our way, and are the lanes next to us free? Only from a list
        // read within the last half second; without one the truck drives as if alone and the driver has to look.
        _feed = _traffic.Latest;
        bool trafficKnown = _feed.Ok && Environment.TickCount64 - _feed.AtMs < 500;
        if (_clock.Elapsed.TotalSeconds - _rigReadAt > 0.5)
        {
            _rigReadAt = _clock.Elapsed.TotalSeconds;
            _rigRear = TrailerFeed.RearBehind(_trailers.Read(), position, forward);
        }
        _picture = trafficKnown && _out.HasLane && _keeper.Route is LaneRoute lanes ? TrafficLogic.Assess(lanes, _out.S, _out.Offset, t.Speed, _feed.Users, rearOverhang: _rigRear + 1.5f) : TrafficPicture.Empty;
        _blockerId = 0;

        // Blinker = lane change, one lane per blinker use, as on the real thing. If it cannot start yet (junction,
        // lane about to end) the request waits for as long as the blinker stays on.
        _signal = t.LBlinker != 0 && t.RBlinker == 0 ? -1 : t.RBlinker != 0 && t.LBlinker == 0 ? 1 : 0;
        if (_signal == 0 || !_keeper.Engaged) _signalHandled = _keeper.Engaged ? 0 : _signal;   // a blinker already on when engaging asks for nothing
        _signalWaiting = false;
        if (_signal == 0) _log.Note("");
        bool waitingForTraffic = false;
        if (_keeper.Engaged && _signal != 0 && _signal != _signalHandled && _picture.Blocker(_signal) is int blocker and >= 0 && _keeper.AdjacentLane(_signal) != null)
        {
            // Someone is there, or coming up fast: wait with the blinker on, and show that vehicle in red.
            _signalWaiting = waitingForTraffic = true;
            _blockerId = _feed.Ids[blocker];
            _log.Note($"blinker {(_signal < 0 ? "left" : "right")}: waiting for a vehicle");
            if (!_waitingForTraffic) Say("Waiting for the lane to be free", false, Chime.None);
        }
        else if (_keeper.Engaged && _signal != 0 && _signal != _signalHandled)
        {
            var answer = _keeper.RequestLaneChange(_signal, position, forward);
            if (answer == LaneChangeResult.Started || answer == LaneChangeResult.NoLaneThere) _signalHandled = _signal;
            else _signalWaiting = true;
            _log.Note($"blinker {(_signal < 0 ? "left" : "right")}: {answer}");
        }
        _waitingForTraffic = waitingForTraffic;
        int finished = _keeper.TakeCompletedLaneChange();
        if (finished != 0 && _signal == finished) { _cancelBlinker = finished; _cancelBlinkerUntil = now + 0.15; }

        // Navigate on Autopilot: a lane change the route needs is done like the driver's own, by switching the
        // blinker on (so the same traffic checks apply and the game shows it). Started when the last place for it is
        // within about 45 seconds of driving per lane to cross (at least 250 m, at most 1.5 km).
        {
            int want = _keeper.Engaged && _planUsed != null && _advice.OnRoute ? Math.Sign(_advice.LaneChange) : 0;
            float lead = Math.Clamp(t.Speed * 45f, 250f, 1500f) * Math.Max(1, Math.Abs(_advice.LaneChange));
            bool due = want != 0 && _advice.ChangeHere && _advice.Deadline < lead;
            // In towns the driver changes lanes (blinker as always); TruckPilot only says which lane the route needs.
            if (due && _out.Lane is Lane cur && (!RoutePlan.IsHighway(cur) || !Settings.Current.RouteLaneChanges))
            {
                if (_cityLaneHint != want) { _cityLaneHint = want; Say($"Route: change to the {(want < 0 ? "left" : "right")} lane (blinker)", false, Chime.LaneChange); }
                due = false;
            }
            else if (want == 0) _cityLaneHint = 0;
            if (now >= _noaHoldUntil && now > _cancelBlinkerUntil + 0.4 && !_keeper.ChangingLanes)
            {
                if (_noaSignal == 0 && due && _signal == 0)
                {
                    _noaSignal = want; NoaPress(want, now);
                    Say($"Moving {(want < 0 ? "left" : "right")} for the route", false, Chime.LaneChange);
                    _log.Note($"route: lane change {(want < 0 ? "left" : "right")}, {_advice.Deadline:0} m left");
                }
                else if (_noaSignal != 0 && _signal == _noaSignal && want != _noaSignal) { NoaPress(_noaSignal, now); _noaSignal = 0; }    // no longer needed
                else if (_noaSignal != 0 && _signal != _noaSignal) _noaSignal = 0;          // done (blinker off again) or the driver changed it
            }

            if (_keeper.Engaged && _planUsed != null && _advice.OnRoute)
            {
                if (_advice.ToGoMeters < 400 && !_arrivalWarned) { _arrivalWarned = true; Say("Destination ahead: get ready to take over", false, Chime.NoaEnding); }
                if (_advice.ToGoMeters < 40) { _keeper.Disengage("arrived"); Say("Destination reached: TruckPilot off", false, Chime.Arrived); }
            }
            if (_advice.ToGoMeters > 800) _arrivalWarned = false;
        }

        if (wasEngaged && !_keeper.Engaged && _keeper.DisengageReason is "lost the lane" or "too far from the lane center" or "pointing away from the lane" or "the lane ends")
            Say($"TAKE OVER: {_keeper.DisengageReason}", true, Chime.TakeOver);

        if (!wasEngaged && toggle && !kill)
        {
            if (!live) Say("Not available: game is paused", false, Chime.None);
            else if (t.Speed < 3f) Say("Not available: drive forward first", false, Chime.None);
            else if (braking) Say("Not available: release the brake", false, Chime.None);
            else if (_keeper.TryEngage(_out, t.EffectiveSteering))
            {
                _wheelAtEngage = _wheelBaseline = _wheelFiltered = playerWheel;
                _steerAtEngage = _steerBaseline = t.EffectiveSteering;
                _overrideCount = _servoOverrideCount = 0;
                _engagedAt = now;
                // Set speed: the speed limit if one is known, or the current speed if that is higher or no limit is known.
                float limit = t.NavigationSpeedLimit;
                _speedBase = limit > 1f ? limit : t.Speed;
                // above the limit by the offset from the settings, or the current speed if that is higher
                _speedOffset = MathF.Max(limit > 1f ? Settings.Current.SpeedOffsetKmh / 3.6f : 0, MathF.Round((t.Speed - _speedBase) * 3.6f) / 3.6f);
                _speedSteps = 0;
                _cruise.Reset();
                Say(_planUsed != null ? "Navigate on Autopilot on" : "TruckPilot on", false, _planUsed != null ? Chime.NoaEngage : Chime.Engage);
            }
            else Say(_out.HasLane ? "Not available: center the truck in a lane first" : "Not available: no lane found here", false, Chime.None);
        }

        // The keeper decides the total steering the truck should get. The driver's wheel is still connected and
        // added by the game, so whatever small angle it rests at is taken off again here.
        // After handing back, our share fades out over about a third of a second instead of dropping at once, so the
        // truck doesn't twitch in a curve and there is a moment to take hold of the wheel (which may not be where the
        // truck's steering is). F8 is the exception: it cuts everything immediately.
        // Speed: hold the set speed (it follows the speed limit, plus what the driver added or took off with F6 / F7),
        // slower where a curve or a vehicle ahead asks for it. The accelerator overrides it without switching anything off.
        if (_keeper.Engaged)
        {
            if (t.NavigationSpeedLimit > 1f) _speedBase = t.NavigationSpeedLimit;
            if (_speedSteps != 0) _pendingChime = Chime.SpeedSet;
            _speedOffset += _speedSteps * SpeedStep;
            _cruise.SetSpeed = Math.Clamp(_speedBase + _speedOffset, 30f / 3.6f, 130f / 3.6f);
            _speedOffset = _cruise.SetSpeed - _speedBase;
            _throttleOverride = now < _throttleOverrideUntil;
            _cruise.TimeGap = Settings.Current.TimeGap;
            _speedOut = _cruise.Update(t.Speed, dt, _keeper.Route, _out.S, _picture.Lead, _throttleOverride);
            _throttleCommand = _speedOut.Throttle; _brakeCommand = _speedOut.Brake;
        }
        else { _throttleCommand = _brakeCommand = 0; _throttleOverride = false; _speedOut = default; }
        _speedSteps = 0;

        // The physical wheel: while steering, its motor is asked to show the truck's steering; otherwise it is left
        // alone, and what the driver does with it teaches how wheel position and the game's steering value relate.
        if (_keeper.Engaged) _wheel?.Drive(_out.Steering, t.Speed);
        else
        {
            _wheel?.Drive(null, t.Speed);
            if (live && _command == 0 && MathF.Abs(t.Speed) > 1f) _wheel?.Observe(t.InputSteering);
        }

        // While TruckPilot holds the wheel it reads the wheel itself, 250 times a second and with no lag: subtracting that
        // gives the truck exactly the steering wanted. Otherwise the game's reading, smoothed (see above).
        float wheelNow = _wheel is { Holding: true } w2 && !float.IsNaN(w2.Steering) ? w2.Steering : _wheelFiltered;
        if (_keeper.Engaged) _command = _out.Steering - wheelNow;
        else if (kill) _command = 0;
        else
        {
            _command *= MathF.Exp(-dt / FadeSeconds);
            if (MathF.Abs(_command) < 0.0005f) _command = 0;
        }
        _log.Add(now, t, _keeper, _out, _command, playerWheel, _yawRate);
        _log.AddExtra(_cruise.SetSpeed, _speedOut, _throttleCommand, _brakeCommand, playerThrottle, playerBrake, _wheel, _picture, trafficKnown ? _feed.Users.Length : -1, t.NavigationDistance, _planUsed != null ? _advice : null);

        // After a finished lane change the blinker is switched off again with a short press of its key.
        var buttons = TpButtons.None;
        if (_cancelBlinker != 0)
        {
            if (now < _cancelBlinkerUntil && _keeper.Engaged) buttons = _cancelBlinker < 0 ? TpButtons.LBlinker : TpButtons.RBlinker;
            else _cancelBlinker = 0;
        }
        if (_noaPress != 0)
        {
            if (now < _noaPressUntil && _keeper.Engaged) buttons |= _noaPress < 0 ? TpButtons.LBlinker : TpButtons.RBlinker;
            else _noaPress = 0;
        }
        return new TpControl { Enable = _keeper.Engaged || _command != 0 || buttons != TpButtons.None, Steering = _command, Aforward = _throttleCommand, Abackward = _brakeCommand, Buttons = buttons };
    }

    /// <summary>A short press of a blinker key (TruckPilot's own blinker use for the route).</summary>
    private void NoaPress(int direction, double now) { _noaPress = direction; _noaPressUntil = now + 0.15; _noaHoldUntil = now + 2.5; }

    public void Dispose()
    {
        _quit = true;
        _thread.Join(500);
        _nav.Dispose();
        _wheel?.Dispose();
        _traffic.Dispose();
        _trailers.Dispose();
        _link.Dispose();
        _log.Dispose();
    }

    [DllImport("user32.dll")] private static extern short GetAsyncKeyState(int vKey);
    [DllImport("winmm.dll")] private static extern uint timeBeginPeriod(uint ms);
    [DllImport("winmm.dll")] private static extern uint timeEndPeriod(uint ms);
}

/// <summary>
/// Records every drive at 20 Hz to %LOCALAPPDATA%\TruckPilot\logs\autopilot_*.csv: where the truck was, what lane
/// keeping saw and what it sent. Problems reported from the game can then be looked at afterwards.
/// </summary>
internal sealed class DriveLog : IDisposable
{
    public static string Folder => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "TruckPilot", "logs");
    private StreamWriter? _writer;
    private double _last = -1;
    private int _rows;
    private string _note = "", _lastNote = "";

    /// <summary>Speed control and wheel motor values for the row being written this tick (call right after Add).</summary>
    public void AddExtra(float setSpeed, in SpeedOutput speed, float throttle, float brake, float playerThrottle, float playerBrake, WheelFeedback? wheel, in TrafficPicture traffic, int vehicles, float gameNavMeters, NavAdvice? nav)
    {
        if (!_pendingRow) return;
        _pendingRow = false;
        _writer!.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"{_row},{setSpeed * 3.6f:0.0},{speed.Target * 3.6f:0.0},{speed.Limiter},{speed.WantedAcceleration:0.00},{throttle:0.000},{brake:0.000},{playerThrottle:0.000},{playerBrake:0.000},{wheel?.Position ?? float.NaN:0.0000},{wheel?.TargetPosition ?? float.NaN:0.0000},{wheel?.Force ?? 0:0.000},{wheel?.Status},{vehicles},{(traffic.Lead is LeadVehicle l ? l.Gap : -1):0.0},{(traffic.Lead is LeadVehicle m ? m.Speed * 3.6f : -1):0.0},{(traffic.BlockerLeft >= 0 ? 1 : 0)},{(traffic.BlockerRight >= 0 ? 1 : 0)},{gameNavMeters:0},{(nav is NavAdvice a ? a.ToGoMeters : -1):0},{(nav is NavAdvice b ? b.LaneChange : 0)},{(nav is NavAdvice c ? c.Deadline : -1):0},{nav?.Maneuver}"));
        if (++_rows % 40 == 0) _writer.Flush();
    }
    private bool _pendingRow;
    private string _row = "";

    /// <summary>A remark for the next row (written once per change of text).</summary>
    public void Note(string note) { if (note != _lastNote) { _note = note; _lastNote = note; } }

    public void Add(double now, in TpTelemetry t, LaneKeeper keeper, in LaneKeepOutput o, float command, float playerWheel, float yawRate)
    {
        if (t.Paused != 0 || (MathF.Abs(t.Speed) < 0.5f && !keeper.Engaged) || now - _last < 0.05) return;
        _last = now;
        if (_writer == null)
        {
            Directory.CreateDirectory(Folder);
            var stream = new FileStream(Path.Combine(Folder, $"autopilot_{DateTime.Now:yyyyMMdd_HHmmss}.csv"), FileMode.Create, FileAccess.Write, FileShare.ReadWrite);
            _writer = new StreamWriter(stream);
            _writer.WriteLine("t,x,y,z,heading_unit,speed_ms,engaged,has_lane,offset_m,angle_deg,curvature,steering_wanted,command,sent,input_steering,effective_steering,player_wheel,yaw_rate,gain,brake,route_ahead,lane,reason,reference_m,lane_change,note,set_kmh,target_kmh,limiter,wanted_accel,throttle_cmd,brake_cmd,player_throttle,player_brake,wheel_pos,wheel_target,wheel_force,wheel_status,vehicles,lead_gap_m,lead_kmh,blocked_left,blocked_right,game_nav_m,route_nav_m,route_lane_change,route_deadline_m,route_maneuver");
        }
        string lane = o.Lane == null ? "" : o.Lane.Road is RoadShape r ? $"road {r.Look?.Token} {o.Lane.Slot.Number}/{o.Lane.Slot.Count}" : $"prefab {Token.ToString(o.Lane.Prefab!.Model)} {o.Lane.CurveIndex}";
        _row = string.Create(CultureInfo.InvariantCulture,
            $"{now:0.00},{t.PosX:0.00},{t.PosY:0.00},{t.PosZ:0.00},{t.Heading:0.00000},{t.Speed:0.00},{(keeper.Engaged ? 1 : 0)},{(o.HasLane ? 1 : 0)},{o.Offset:0.000},{o.Angle * 180 / MathF.PI:0.00},{o.Curvature:0.00000},{o.Steering:0.0000},{command:0.0000},{t.SentSteering:0.0000},{t.InputSteering:0.0000},{t.EffectiveSteering:0.0000},{playerWheel:0.0000},{yawRate:0.0000},{keeper.SteeringGain:0.0000},{t.InputBrake:0.00},{o.RouteAhead:0},{lane},{(keeper.Engaged ? "" : keeper.DisengageReason)},{o.Reference:0.000},{o.LaneChange},{_note}");
        _note = "";
        _pendingRow = true;
    }

    public void Dispose() => _writer?.Dispose();
}
