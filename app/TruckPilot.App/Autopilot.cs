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
    public int RouteIndex = -1;
    public float RouteGroundHeight = float.NaN;
    public int LaneCenterIndex = -1;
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
    public double SimTime;              // game simulation clock (seconds), advances only on new game frames
    public long TrafficSeq;             // increments on each completed TrafficFeed read
    public double TrafficSimTime;       // game simulation clock when Vehicles was captured
    /// <summary>The truck's own trailers, the one hitched to the truck first.</summary>
    public ShownTrailer[] Trailers = [];
    /// <summary>The truck's fifth-wheel hook position in truck space (x right, y up, z backward), or zero if unknown.</summary>
    public Vector3 TruckHook;
    public string TrafficStatus = "";
    public bool TrafficOk;

    /// <summary>Navigation: a line about the route, the next maneuver ("Exit right in 1.2 km"), and whether TruckPilot follows the route.</summary>
    public string NavStatus = "", Maneuver = "";
    public bool NoaOn;
    /// <summary>True on motorway/expressway; ShowPathPlanner transitions smoothly from blue lane lines to the single blue path ribbon.</summary>
    public bool OnHighway, ShowPathPlanner;
    public float ManualTurnIn = float.PositiveInfinity, LeadGap = float.PositiveInfinity;

    /// <summary>Full-screen Tesla-style "Take Over Immediately" alert (e.g. intersection turn ahead or urgent disengage).</summary>
    public bool TakeOverNow;
    public string TakeOverReason = "";
    public double TakeOverAgeSeconds;

    /// <summary>Tesla-style hands-on-wheel reminder: 0 = off, 1 = calm prompt, 2 = pulsing blue glow, 3 = urgent glow + chime.</summary>
    public int NagStage;
    public bool NagRed;
    public double NagAgeSeconds;
}

internal enum Chime { None, Engage, Disengage, TakeOver, NoaEnding, Arrived, NoaEngage, NagBeep }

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
    // Tesla-style hands-on-wheel nag timing and light torque detection (well below takeover breakaway).
    private const float NagIntervalHighway = 26f;
    private const float NagIntervalRoad = 18f;
    private const float NagStage2After = 8f;
    private const float NagStage3After = 16f;
    private const float NagRedAfter = 20f;
    private const float NagStrikeoutAfter = 24f;
    private const float NagTorqueForce = 0.065f;     // light one-hand pressure against the motor (~2 deg+ twist at Stiffness = 10)
    private const float NagTorqueError = 0.0040f;
    private const int NagTorqueTicks = 6;            // held for 60 ms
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
    private bool _hasGoodTelemetry;
    private double _lastGoodTelemetryAt = -10;
    private readonly FrameClock _frameClock = new();
    private double _lastFrameChange;
    private float _lastHeading, _yawRate, _slipAngle;
    private double _lastPosX, _lastPosZ;
    private bool _hasHeading, _hasPos;
    private float _wheelAtEngage, _wheelAtTakeOver, _wheelFiltered, _wheelBaseline, _command;
    private float _steerAtEngage, _steerBaseline;
    private const float FadeSeconds = 0.25f;
    private const float TakeoverFadeSeconds = 0.10f;
    private bool _takeoverFade;
    private LaneRoute? _routeCached;
    private Vector2[] _routePoints = [];
    private float[] _routeHeights = [];
    private int _routeVersion;
    private int _overrideCount;
    private readonly AcceleratorTakeover _acceleratorTakeover = new();
    private LaneKeepOutput _out;
    private string _message = "";
    private bool _warning;
    private double _messageAt;
    private double _takeOverAt, _takeOverUntil, _takeOverLastAlarmAt;
    // The alert brings the truck to a stop in its lane and holds it there until the driver takes over.
    private bool _takeOverStopping;
    private bool _takeOverAtIntersection;        // stopped for a turn, not for a problem: no hazard lights
    private float? _mergeStopS;
    private bool _takeOverStopped;
    private readonly HazardSwitch _hazards = new();
    private string _takeOverReason = "";
    private float _nagProgress, _nagOverdue;
    private int _handsOnTicks, _nagStage;
    private bool _nagRed;
    private double _nagStartedAt, _nagLastBeepAt;
    private Chime _pendingChime;
    private bool _stopTakeOverAudio;
    private bool _toggleRequested, _killRequested;
    private int _signal, _signalHandled;         // blinker lever now, and the direction already dealt with while it stays on
    private bool _signalWaiting;
    private readonly BlinkerCancel _cancelBlinker = new();

    // speed control
    private readonly SpeedKeeper _cruise = new();
    private SpeedOutput _speedOut;
    private float _speedBase, _speedOffset;      // set speed = base (the speed limit while one is known) + the driver's offset
    private float _lastSpeedLimit;
    private int _speedSteps;                     // F6 / F7 presses not yet applied
    private bool _throttleOverride;
    private float _throttleCommand, _brakeCommand;
    private double _cancelCruiseUntil;
    private double _nextCancelCruiseAt;
    private int _cancelCruiseAttempts;
    private bool _cruiseWarned;
    // The driver's pedals are what the game reports minus what we sent. While our own pedal value is changing the two
    // are a frame apart and the difference is not zero, so the limits grow with how fast ours is changing.
    private float _throttleBaseline, _brakeBaseline;
    private int _brakeCount;
    private double _throttleOverrideUntil;
    // other traffic
    private readonly TrafficFeed _traffic = new();
    private readonly TrailerFeed _trailers = new();
    private ShownTrailer[] _latestTrailers = [];
    private Vector3 _truckHook;
    private float _rigRear;                      // end of the last trailer, meters behind the truck's reference point
    private double _rigReadAt;
    private TrafficFeed.Snapshot _feed;
    private TrafficPicture _picture = TrafficPicture.Empty;
    private uint _blockerId;                     // the vehicle a wanted lane change is waiting for
    private bool _waitingForTraffic;

    // the physical wheel
    private volatile WheelFeedback? _wheel;
    private IntPtr _lastFgHwnd;
    private bool _lastFgAllowed;
    private double _engagedAt;
    private double _servoStartedAt = -1;
    private bool _servoSettled;
    private readonly ServoTakeoverDetector _servoTakeover = new();
    private double _frozenWindowAt;              // check that the game still sees the wheel while our motor holds it
    private float _frozenDirect, _frozenGame;
    private int _frozenCount;
    private double _wheelMismatchSince;

    private readonly bool _observeOnly;
    private readonly Queue<double> _tickErrorTimes = new();
    private bool _faultLocked;
    private double _lastFaultLogAt = -100;

    // Navigate on Autopilot: follows the route to the job's destination and changes lanes for it by itself
    private readonly NavigationService _nav;
    private bool _noaEnabled = Settings.Current.NavigationOnStart;     // the navigation key switches it
    private bool _lastNavSetting = Settings.Current.NavigationOnStart;
    /// <summary>While the Controls page waits for a new key, the bindings do nothing.</summary>
    public volatile bool HotkeysPaused;
    private RoutePlan? _planUsed;
    private DestinationKey? _reachedDestination;
    private NavAdvice _advice;

    private readonly record struct DestinationKey(string Company, string City, float X, float Y, bool IsDepot)
    {
        public static DestinationKey Of(Destination d) => new(d.Company, d.City, MathF.Round(d.Position.X, 1), MathF.Round(d.Position.Y, 1), d.IsDepot);
    }
    private double _adviceAt;
    private bool _noaActive;                     // true only after smoothly transitioning into NoA on a highway
    private float _highwayStableSeconds;         // continuous engaged time on a highway (gates the normal -> NoA/path-planner transition)
    private RoutePlan? _steeringPlan;
    private int _noaSignal;                      // the blinker TruckPilot set for a route lane change
    private int _noaPress;
    private double _noaPressUntil, _noaHoldUntil, _noaSuppressedUntil;
    private bool _arrivalWarned;
    private int _cityLaneHint;

    /// <param name="observeOnly">Only watch (for a single picture): never write anything to the game.</param>
    public Autopilot(LaneMap map, bool observeOnly = false)
    {
        _observeOnly = observeOnly;
        _keeper = new LaneKeeper(map) { StopInsteadOfHandBack = true };
        _nav = new NavigationService(map);
        _feed = _traffic.Latest;
        Settings.Changed += OnSettingsChanged;
        _thread = new Thread(Loop) { IsBackground = true, Name = "control", Priority = ThreadPriority.AboveNormal };
        _thread.Start();
    }

    private void OnSettingsChanged()
    {
        bool want = Settings.Current.NavigationOnStart;
        lock (_gate)
        {
            if (want != _lastNavSetting) { _lastNavSetting = want; _noaEnabled = want; }
        }
    }

    public void RequestToggle() { lock (_gate) _toggleRequested = true; }
    public void RequestKill() { lock (_gate) _killRequested = true; }

    /// <summary>Gives it a window to register the steering wheel's force feedback with; without one the wheel is left alone.</summary>
    public void AttachWindow(IntPtr window) { lock (_gate) _wheel ??= new WheelFeedback(window) { Enabled = Settings.Current.WheelMotorOnStart }; }

    /// <summary>The wheel, once a window was attached (for its name and buttons).</summary>
    public WheelFeedback? Wheel { get { lock (_gate) return _wheel; } }

    /// <summary>Returns the chime to play since the last call, once.</summary>
    public Chime TakeChime() { lock (_gate) { var c = _pendingChime; _pendingChime = Chime.None; return c; } }

    /// <summary>True once when active takeover/nag alarm audio should be silenced immediately.</summary>
    public bool TakeStopAlerts() { lock (_gate) { bool s = _stopTakeOverAudio; _stopTakeOverAudio = false; return s; } }

    public (bool Connected, bool Paused, bool Engaged) Status
    {
        get { lock (_gate) return (_valid, _valid && _t.Paused != 0, _keeper.Engaged || _takeOverStopping); }
    }

    public DriveState Snapshot()
    {
        lock (_gate)
        {
            float h = _t.Heading * 2 * MathF.PI;
            double now = _clock.Elapsed.TotalSeconds;
            bool hasLaneLines = _out.Lane?.HasLaneLines ?? false;
            bool onHighway = _out.HasLane && _keeper.Route is LaneRoute rHw && rHw.IsHighwayAt(_out.S);
            var manualTurn = UpcomingIntersectionTurnInfo(180f);
            bool intersectionAhead = manualTurn is { Distance: <= 22f };
            bool active = _keeper.Engaged || _takeOverStopping;
            var feed = _traffic.Latest;
            bool fresh = feed.Fresh;
            var state = new DriveState
            {
                Connected = _valid, Paused = _valid && _t.Paused != 0, Engaged = active,
                CanEngage = !_faultLocked && _valid && _t.Paused == 0 && _clock.Elapsed.TotalSeconds - _lastFrameChange < 0.5
                    && LaneKeeper.CanEngage(_out) && hasLaneLines && _t.Speed >= 3f && _t.Gear >= 0
                    && _t.InputDeviceActive != 0 && _t.ParkingBrake == 0 && _t.EngineEnabled != 0 && _brakeCount < 3 && !intersectionAhead,
                Position = new Vector2((float)_t.PosX, (float)_t.PosZ), Height = (float)_t.PosY,
                Forward = new Vector2(-MathF.Sin(h), -MathF.Cos(h)),
                Speed = _t.Speed, SpeedLimit = _t.NavigationSpeedLimit,
                LeftBlinker = _t.LBlinker != 0, RightBlinker = _t.RBlinker != 0,
                Lane = _out,
                RoutePoints = _routePoints, RouteHeights = _routeHeights,
                Message = _message, MessageIsWarning = _warning, MessageAgeSeconds = now - _messageAt,
                SteeringGain = _keeper.SteeringGain,
                Signal = _signal, SignalWaiting = _signalWaiting,
                SetSpeed = _cruise.SetSpeed, TargetSpeed = _speedOut.Target, Limiter = _speedOut.Limiter, ThrottleOverride = _throttleOverride,
                WheelStatus = _wheel?.Status ?? "",
                Vehicles = fresh ? feed.Shown : [], TrafficOk = fresh,
                TrafficStatus = feed.Ok && !fresh ? "No recent update" : feed.Status,
                SimTime = _t.PausedSimulationTimeUs / 1e6,
                TrafficSeq = feed.Seq, TrafficSimTime = feed.SimTimeSeconds,
                Trailers = _valid ? _latestTrailers : [], TruckHook = _valid ? _truckHook : Vector3.Zero,
                NavStatus = NavLine(), Maneuver = ManeuverLine(),
                NoaOn = _keeper.Engaged && !_takeOverStopping && _noaActive,
                OnHighway = onHighway,
                ManualTurnIn = manualTurn?.Distance ?? float.PositiveInfinity,
                LeadGap = fresh && _feed.Fresh && _picture.Lead is LeadVehicle lead ? lead.Gap : float.PositiveInfinity,
                ShowPathPlanner = _keeper.Engaged && !_takeOverStopping && _noaActive,
                TakeOverNow = _takeOverStopping || (now < _takeOverUntil && !_keeper.Engaged),
                TakeOverReason = _takeOverReason,
                TakeOverAgeSeconds = now - _takeOverAt,
                NagStage = _keeper.Engaged && !_takeOverStopping ? _nagStage : 0,
                NagRed = _keeper.Engaged && !_takeOverStopping && _nagRed,
                NagAgeSeconds = _nagStage > 0 ? now - _nagStartedAt : 0,
            };
            if (fresh && _blockerId != 0)
            {
                int at = Array.IndexOf(feed.Ids, _blockerId);
                if (at >= 0) { state.Vehicles = (ShownVehicle[])feed.Shown.Clone(); state.Vehicles[at] = state.Vehicles[at] with { Blocking = true }; }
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
        float s = Math.Clamp(o.S, route.StartS, route.Length);
        state.RouteIndex = route.IndexAt(s);
        state.RouteGroundHeight = route.Sample(s).Height;
        float v = MathF.Max(MathF.Abs(state.Speed), 5f);
        // Never paint a promise of steering across an intersection requiring the driver.
        float guidance = Math.Clamp(state.ManualTurnIn - 5f, 0, MathF.Max(0, route.Length - s));
        if (keeper.Engaged)
        {
            // The planned path: the lane center, shifted by where the truck is expected to be relative to it
            // (its distance from the center now, dying away; during a lane change the S-curve across).
            float pathEnd = MathF.Min(guidance, MathF.Max(90f, v * 6f));
            if (state.ShowPathPlanner) pathEnd = MathF.Min(pathEnd, state.LeadGap + TrafficLogic.FrontOverhang);
            int n = (int)MathF.Ceiling(pathEnd / 2f) + 1;
            state.PathPoints = new Vector2[n]; state.PathHeights = new float[n];
            for (int i = 0; i < n; i++)
            {
                float y = MathF.Min(i * 2f, pathEnd);
                var (p, d, height) = route.Sample(s + y);
                state.PathPoints[i] = p + new Vector2(-d.Y, d.X) * keeper.PredictOffset(y / v);
                state.PathHeights[i] = height;
            }
        }
        // Anchor the 3 m grid at the truck. Rounding a clipped rear span shifts
        // the lane-change ghost and the path blend by up to half a sample.
        int behind = Math.Min(5, (int)((s - route.StartS) / 3f));
        float ahead = MathF.Min(170f, guidance);
        int m = behind + 1 + (int)MathF.Ceiling(ahead / 3f);
        state.LanePoints = new Vector2[m]; state.LaneHeights = new float[m];
        for (int i = 0; i < m; i++)
        {
            float sampleS = s + MathF.Min(ahead, (i - behind) * 3f);
            (state.LanePoints[i], _, state.LaneHeights[i]) = route.Sample(sampleS);
        }
        state.LaneCenterIndex = behind;
    }

    private static string Km(float meters) => meters >= 1000 ? $"{meters / 1000:0.0} km" : $"{MathF.Round(meters / 50) * 50:0} m";

    private string NavLine()
    {
        if (!_noaEnabled) return $"Navigation off ({KeyNames.Describe(Settings.Current.KeyFor(BindAction.Navigation))})";
        if (_planUsed == null && _nav.Plan != null && _reachedDestination != null) return "Destination reached: following the road";
        string s = _nav.Status;
        if (_planUsed != null && _advice.OnRoute) s += $"  ·  {Km(_advice.ToGoMeters)}";
        else if (_planUsed != null && _out.HasLane) s += "  ·  off the route";
        return s;
    }

    private string ManeuverLine()
    {
        if (_planUsed == null || !_advice.OnRoute) return "";
        if (_advice.Maneuver is "Turn left" or "Turn right" && _advice.ManeuverIn < 500)
        {
            string distance = _advice.ManeuverIn < 5 ? "now" : $"in {MathF.Max(5, MathF.Round(_advice.ManeuverIn / 5) * 5):0} m";
            return $"{_advice.Maneuver} manually {distance}";
        }
        if (_advice.ToGoMeters < 1500) return $"Destination in {Km(_advice.ToGoMeters)}";
        if (_advice.LaneChange != 0 && _advice.Deadline < 3000) return $"Get in the {(_advice.LaneChange < 0 ? "left" : "right")} lane within {Km(_advice.Deadline)}";
        if (_advice.Maneuver != null && _advice.ManeuverIn < 5000) return $"{_advice.Maneuver} in {Km(_advice.ManeuverIn)}";
        return "";
    }

    private static int ChimePriority(Chime c) => c switch
    {
        Chime.TakeOver => 7,
        Chime.Disengage => 6,
        Chime.Arrived => 5,
        Chime.NoaEnding => 4,
        Chime.Engage => 3,
        Chime.NoaEngage => 2,
        Chime.NagBeep => 1,
        _ => 0,
    };

    private void QueueChime(Chime chime)
    {
        if (chime != Chime.None && ChimePriority(chime) >= ChimePriority(_pendingChime))
            _pendingChime = chime;
    }

    private void Say(string message, bool warning, Chime chime)
    {
        _message = message; _warning = warning; _messageAt = _clock.Elapsed.TotalSeconds;
        QueueChime(chime);
    }

    private void TriggerTakeOver(double now, string reason)
    {
        _takeOverAt = now;
        _takeOverUntil = now + 5.0;
        _takeOverLastAlarmAt = now;
        _takeOverReason = reason;
        _wheelAtTakeOver = _wheelFiltered;
        Say($"TAKE OVER: {reason}", true, Chime.TakeOver);
    }

    /// <summary>
    /// Shows the alert while TruckPilot goes on steering and brakes to a standstill, as Autopilot does when nobody answers.
    /// It ends only when the driver takes over.
    /// </summary>
    private void BeginTakeOverStop(double now, string reason, bool atIntersection, bool throttlePressed)
    {
        _mergeStopS = null;
        _takeOverStopping = true;
        _takeOverAtIntersection = atIntersection;
        _takeOverStopped = false;
        _takeOverAt = now;
        _takeOverLastAlarmAt = now;
        _takeOverUntil = 0;
        _takeOverReason = char.ToUpperInvariant(reason[0]) + reason[1..];
        _wheelAtTakeOver = _wheelFiltered;
        _acceleratorTakeover.Begin(throttlePressed);
        _noaActive = false;
        _log.Event($"take over: {reason}");
        QueueChime(Chime.TakeOver);
    }

    private void DismissTakeOver()
    {
        bool hadAlert = _takeOverStopping || _takeOverUntil > 0;
        _takeOverStopping = false;
        _takeOverUntil = 0;
        _takeOverReason = "";
        if (hadAlert)
        {
            _stopTakeOverAudio = true;
            if (_pendingChime is Chime.TakeOver or Chime.NagBeep) _pendingChime = Chime.None;
        }
    }

    private void ClearEngagedAuxState()
    {
        _noaActive = false;
        _highwayStableSeconds = 0f;
        _noaSignal = 0;
        _noaPress = 0;
        _noaPressUntil = 0;
        _cancelBlinker.Reset();
        _cancelCruiseUntil = 0;
        _nextCancelCruiseAt = 0;
        _cancelCruiseAttempts = 0;
        _cruiseWarned = false;
        _nagProgress = 0f;
        _nagOverdue = 0f;
        _handsOnTicks = 0;
        _nagStage = 0;
        _nagRed = false;
        _servoStartedAt = -1;
        _servoTakeover.Reset();
    }

    /// <summary>Returns the reason and distance (m) if the truck is approaching a non-highway intersection where it must turn.</summary>
    private (string Reason, float Distance)? UpcomingIntersectionTurnInfo(float lookahead)
    {
        if (!_out.HasLane) return null;
        (string Reason, float Distance)? best = null;
        if (_planUsed != null && _advice.OnRoute && _advice.Maneuver != null
            && _advice.Maneuver.StartsWith("Turn ", StringComparison.Ordinal) && _advice.ManeuverIn < lookahead)
            best = ($"{_advice.Maneuver} ahead — take over", _advice.ManeuverIn);
        if (_keeper.Route is LaneRoute rt && rt.UpcomingIntersectionTurn(_out.S, lookahead) is { Found: true } turn)
        {
            if (best == null || turn.Distance < best.Value.Distance)
                best = ($"Intersection {(turn.TurnSign < 0 ? "left" : "right")} turn ahead — take over", turn.Distance);
        }
        return best;
    }

    private bool IsGameOrSelfForeground()
    {
        IntPtr fg = GetForegroundWindow();
        if (fg == IntPtr.Zero) return false;
        if (fg == _lastFgHwnd) return _lastFgAllowed;
        _lastFgHwnd = fg;
        _lastFgAllowed = false;
        try
        {
            GetWindowThreadProcessId(fg, out uint pid);
            if (pid == 0) return false;
            if (pid == (uint)Environment.ProcessId) { _lastFgAllowed = true; return true; }
            using var p = Process.GetProcessById((int)pid);
            string name = p.ProcessName;
            _lastFgAllowed = name.Equals("eurotrucks2", StringComparison.OrdinalIgnoreCase)
                          || name.Equals("amtrucks", StringComparison.OrdinalIgnoreCase);
        }
        catch (Exception) { _lastFgAllowed = false; }
        return _lastFgAllowed;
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

            // The key bindings (Controls page): keyboard keys only when ETS2/ATS or TruckPilot is focused and no modifier
            // (Ctrl/Alt/Shift) is held, so shortcuts like Alt+F10 or browser F5 don't misfire; wheel buttons always work.
            var settings = Settings.Current;
            var wheel = _wheel;
            bool paused = HotkeysPaused || KeyChip.IsCapturingOrCoolingDown;
            bool fgAllowed = !paused && IsGameOrSelfForeground();
            bool noMod = (GetAsyncKeyState(0x10) & 0x8000) == 0   // VK_SHIFT
                      && (GetAsyncKeyState(0x11) & 0x8000) == 0   // VK_CONTROL
                      && (GetAsyncKeyState(0x12) & 0x8000) == 0;  // VK_MENU (Alt)
            bool Down(BindAction action)
            {
                if (paused) return false;
                var b = settings.KeyFor(action);
                bool kbOk = fgAllowed && (action == BindAction.AllOff || noMod);
                return (kbOk && b.Key != 0 && (GetAsyncKeyState(b.Key) & 0x8000) != 0)
                    || (b.WheelButton >= 0 && wheel != null && wheel.Button(b.WheelButton));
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
                try
                {
                    control = Tick(now, dt);
                }
                catch (Exception ex)
                {
                    control = HandleTickError(now, ex);
                }
            }
            f5Was = f5; f6Was = f6; f7Was = f7; f8Was = f8; f9Was = f9; f10Was = f10;
            if (!_observeOnly) _link.WriteControl(control);
        }
        if (!_observeOnly) _link.WriteControl(new TpControl { Enable = false });
        _wheel?.Release();
        timeEndPeriod(1);
    }

    private TpControl HandleTickError(double now, Exception ex)
    {
        while (_tickErrorTimes.Count > 0 && now - _tickErrorTimes.Peek() > 10.0) _tickErrorTimes.Dequeue();
        _tickErrorTimes.Enqueue(now);
        bool justLocked = !_faultLocked && _tickErrorTimes.Count >= 3;
        if (justLocked) _faultLocked = true;
        if (!_faultLocked || justLocked || now - _lastFaultLogAt >= 5.0)
        {
            CrashLog.Write("control-tick", ex);
            _lastFaultLogAt = now;
        }

        bool wasActive = _keeper.Engaged || _takeOverStopping;
        bool kill = _killRequested, toggle = _toggleRequested;
        _killRequested = _toggleRequested = false;

        _keeper.Disengage("control error");
        _takeOverStopping = false;
        ClearEngagedAuxState();
        _command = _throttleCommand = _brakeCommand = 0;
        _out = default;
        _speedOut = default;
        _throttleOverride = false;
        _speedSteps = 0;
        try { _wheel?.Release(); } catch { }

        if (wasActive)
            TriggerTakeOver(now, _faultLocked ? "Control error — restart TruckPilot" : "Control error");
        else if (kill)
        {
            DismissTakeOver();
            Say("TruckPilot off", false, Chime.Disengage);
        }
        else if (justLocked || (toggle && _faultLocked))
            Say("Control error: restart TruckPilot to engage again", true, Chime.None);

        return new TpControl { Enable = false };
    }

    private TpControl Tick(double now, float dt)
    {
        bool readOk = _link.TryReadTelemetry(out var t) && t.HasDrivingData;
        FrameStep frame = default;
        if (readOk)
        {
            _valid = true;
            _hasGoodTelemetry = true;
            _lastGoodTelemetryAt = now;
            _t = t;
            frame = _frameClock.Step(t.FrameCounter, t.PausedSimulationTimeUs);
            if (frame.NewFrame)
            {
                _lastFrameChange = now;
                // Wake traffic reader and read trailers on the exact same game frame as truck telemetry to avoid frame-skew jitter.
                _traffic.NotifyFrame(t.PausedSimulationTimeUs);
                (_latestTrailers, _truckHook) = _trailers.ReadWithHook();
            }
        }
        else if (_hasGoodTelemetry && now - _lastGoodTelemetryAt < 0.15)
        {
            // Brief telemetry read miss within the 150 ms grace period: keep running on the last good snapshot as a duplicate frame.
            _valid = true;
            t = _t;
            frame = default;
        }
        else
        {
            _valid = false;
            _hasGoodTelemetry = false;
        }
        // The mapping survives a game crash while we hold it open. An unchanged, unpaused
        // frame means lost contact, even when every seqlock read still succeeds.
        if (_valid && t.Paused == 0 && now - _lastFrameChange >= 0.5) _valid = false;
        bool live = _valid && t.Paused == 0;
        bool toggle = _toggleRequested, kill = _killRequested;
        _toggleRequested = _killRequested = false;

        if (!_valid)
        {
            if (_keeper.Engaged || _takeOverStopping)
            {
                _takeOverStopping = false;
                _keeper.Disengage("lost the game");
                ClearEngagedAuxState();
                TriggerTakeOver(now, "Lost contact with the game");
            }
            if ((toggle || kill) && now < _takeOverUntil) DismissTakeOver();
            _speedSteps = 0;
            _out = default;
            _latestTrailers = [];
            _command = _throttleCommand = _brakeCommand = 0;
            _slipAngle = 0;
            _yawRate = 0;
            _hasHeading = false;
            _hasPos = false;
            _wheel?.Release();
            return new TpControl { Enable = false };
        }

        // Turn rate and true travel-direction slip angle of (PosX, PosZ) over the game's own clock.
        // Measuring slip from the actual displacement of world_placement (against midpoint heading) instead of
        // local_linear_velocity avoids the ~1 m CG-to-origin offset in ETS2 that over-compensated slip and
        // pushed the truck toward the outside of every curve.
        if (frame.SimDt > 0 && _hasHeading && _hasPos)
        {
            float d = t.Heading - _lastHeading;
            d -= MathF.Round(d);
            _yawRate += (d * 2 * MathF.PI / frame.SimDt - _yawRate) * (1 - MathF.Exp(-frame.SimDt / 0.10f));
            double dx = t.PosX - _lastPosX, dz = t.PosZ - _lastPosZ;
            double ds = Math.Sqrt(dx * dx + dz * dz);
            float speedAbsFrame = MathF.Abs(t.Speed);
            if (t.Speed > 3f && ds > 0.02 && ds < MathF.Max(speedAbsFrame, 5f) * frame.SimDt * 2.5f + 1.0f)
            {
                float midH = (_lastHeading + 0.5f * d) * 2f * MathF.PI;
                double fx = -Math.Sin(midH), fz = -Math.Cos(midH);
                double rx = -fz, rz = fx; // right of midpoint heading (x = east, z = south)
                double vFwd = dx * fx + dz * fz;
                double vRight = dx * rx + dz * rz;
                if (vFwd > 0.02)
                {
                    float rawSlip = Math.Clamp((float)Math.Atan2(vRight, vFwd), -0.18f, 0.18f) * Math.Clamp((t.Speed - 3f) / 3f, 0f, 1f);
                    // 0.22 s filter suppresses ETS2's 8-9 Hz low-speed chassis/axle vibration in tight turns that
                    // otherwise fed a sawtooth into LaneKeeper and excited wheel-servo ringing.
                    _slipAngle += (rawSlip - _slipAngle) * (1f - MathF.Exp(-frame.SimDt / 0.22f));
                }
            }
            else if (t.Speed <= 3f)
            {
                _slipAngle = 0f;
            }
            _lastHeading = t.Heading;
            _lastPosX = t.PosX;
            _lastPosZ = t.PosZ;
        }
        else if (frame.Hitch || !_hasHeading || !_hasPos)
        {
            _lastHeading = t.Heading;
            _lastPosX = t.PosX;
            _lastPosZ = t.PosZ;
            _hasHeading = true;
            _hasPos = true;
            if (t.Speed <= 3f) _slipAngle = 0f;
        }

        float h = t.Heading * 2 * MathF.PI;
        var forward = new Vector2(-MathF.Sin(h), -MathF.Cos(h));
        var position = new Vector2((float)t.PosX, (float)t.PosZ);

        float playerWheel = t.InputSteering - t.SentSteering;       // input.steering includes what we sent
        _wheelFiltered += (playerWheel - _wheelFiltered) * (1 - MathF.Exp(-dt / 0.15f));
        float playerBrake = t.InputBrake - t.SentAbackward, playerThrottle = t.InputThrottle - t.SentAforward;     // the pedals alone, as with the wheel
        _brakeBaseline += (_brakeCommand - _brakeBaseline) * (1 - MathF.Exp(-dt / 0.15f));
        _throttleBaseline += (_throttleCommand - _throttleBaseline) * (1 - MathF.Exp(-dt / 0.15f));
        // Cap the rate-of-change margin and detect saturated InputBrake so pressing the brake during hard automatic braking still disengages immediately.
        float brakeMargin = MathF.Min(0.12f, 0.8f * MathF.Abs(_brakeCommand - _brakeBaseline));
        bool brakePressed = playerBrake > BrakeThreshold + brakeMargin || (t.InputBrake >= 0.98f && _brakeCommand < 0.92f);
        _brakeCount = brakePressed ? _brakeCount + 1 : 0;
        bool braking = _brakeCount >= 3;                                        // 30 ms
        float throttleMargin = MathF.Min(0.15f, 0.8f * MathF.Abs(_throttleCommand - _throttleBaseline));
        bool throttlePressed = playerThrottle > AcceleratorTakeover.PressThreshold + throttleMargin;
        if (throttlePressed) _throttleOverrideUntil = now + 0.3;
        bool throttleTakeover = _takeOverStopping && _acceleratorTakeover.Update(frame.NewFrame, now, playerThrottle, throttleMargin);

        bool wasEngaged = _keeper.Engaged;
        bool wasActive = wasEngaged || _takeOverStopping;
        bool immediateCut = false;
        var wheelState = _wheel?.Current ?? new WheelFeedback.WheelState(float.NaN, 0, 0, float.NaN, 0, false, false, false, float.NaN, float.NaN);
        if (wasActive)
        {
            _wheelBaseline += (_wheelFiltered - _wheelBaseline) * (1 - MathF.Exp(-dt / QuickSeconds));
            _steerBaseline += (_out.Steering - _steerBaseline) * (1 - MathF.Exp(-dt / QuickSeconds));
            bool turned = MathF.Abs(_wheelFiltered - _wheelBaseline) > QuickOverride + MathF.Abs(_out.Steering - _steerBaseline)
                       || MathF.Abs(_wheelFiltered - _wheelAtEngage) > LargeOverride + MathF.Min(0.15f, MathF.Abs(_out.Steering - _steerAtEngage));
            _overrideCount = turned ? _overrideCount + 1 : 0;
            // With our motor moving the wheel the rule above cannot be used (the motor itself moves the wheel quickly).
            // Compare against the motor's smooth trajectory target and target speed so normal servo slewing and tight-turn
            // reversals never cause false "you turned the wheel" disengages.
            bool motor = wheelState.Servoing || wheelState.Probing;
            if (wheelState.Probing) { _engagedAt = now; _servoSettled = false; _servoTakeover.Reset(); }
            float direct = wheelState.Steering;
            float servoTargetSteer = !float.IsNaN(wheelState.TargetSteering) ? wheelState.TargetSteering : _out.Steering;
            if (motor && wheelState.Servoing)
            {
                if (_servoStartedAt < 0) _servoStartedAt = now;
                if (!_servoSettled && ((now - _engagedAt > 0.65 && MathF.Abs(wheelState.TrackingError) < 0.008f && MathF.Abs(wheelState.Velocity) < 0.08f) || now - _engagedAt > 1.1))
                    _servoSettled = true;
            }
            else { _servoSettled = false; _servoStartedAt = -1; _servoTakeover.Reset(); }

            bool servoTakeover = motor && wheelState.Servoing && _servoTakeover.Update(
                _servoSettled, now - _engagedAt, wheelState.TrackingError,
                !float.IsNaN(direct) ? direct - servoTargetSteer : float.NaN,
                wheelState.Force, wheelState.Velocity, wheelState.TargetVelocity, dt);
            if (motor)
            {
                _overrideCount = servoTakeover ? OverrideTicks : 0;
                _wheelBaseline = _wheelAtEngage = _wheelFiltered; _steerAtEngage = _out.Steering;       // so the first rule starts afresh if the motor lets go

                // Safety net: if the wheel actively moves away from what the game sees while the game's reading stays
                // frozen (Exclusive DirectInput stole the wheel), fault the motor quickly so steering is never zeroed out.
                if (!float.IsNaN(direct))
                {
                    bool mismatch = wheelState.Servoing && _frozenWindowAt > 0
                        && MathF.Abs(direct - _frozenDirect) > 0.03f
                        && MathF.Abs(direct - _wheelFiltered) > 0.12f
                        && MathF.Abs(_wheelFiltered - _frozenGame) < 0.005f;
                    if (mismatch)
                    {
                        if (_wheelMismatchSince == 0) _wheelMismatchSince = now;
                        else if (now - _wheelMismatchSince > 0.35)
                        {
                            _wheel?.Fault("the game stopped seeing the wheel while TruckPilot held it");
                            Say("Wheel motor switched off: the game lost the wheel", true, Chime.None);
                            _wheelMismatchSince = 0;
                        }
                    }
                    else _wheelMismatchSince = 0;

                    if (now - _frozenWindowAt >= 0.5)
                    {
                        bool frozen = _frozenWindowAt > 0 && MathF.Abs(direct - _frozenDirect) > 0.03f && MathF.Abs(_wheelFiltered - _frozenGame) < 0.003f;
                        _frozenCount = frozen ? _frozenCount + 1 : 0;
                        _frozenWindowAt = now; _frozenDirect = direct; _frozenGame = _wheelFiltered;
                        if (_frozenCount >= 2)
                        {
                            _wheel?.Fault("the game stopped seeing the wheel while TruckPilot held it");
                            Say("Wheel motor switched off: the game lost the wheel", true, Chime.None);
                        }
                    }
                }
            }
            else { _frozenWindowAt = 0; _frozenCount = 0; _wheelMismatchSince = 0; }
            if (kill) { DismissTakeOver(); _keeper.Disengage("F8"); immediateCut = true; Say("TruckPilot off", false, Chime.Disengage); }
            else if (toggle) { DismissTakeOver(); _keeper.Disengage("F5"); _takeoverFade = false; Say("TruckPilot off", false, Chime.Disengage); }
            else if (!live) { DismissTakeOver(); _keeper.Disengage("paused"); immediateCut = true; Say("TruckPilot off: game paused", false, Chime.Disengage); }
            else if (t.InputDeviceActive == 0) { _takeOverStopping = false; _keeper.Disengage("input inactive"); immediateCut = true; TriggerTakeOver(now, "Game input device is inactive"); }
            else if (t.ParkingBrake != 0) { DismissTakeOver(); _keeper.Disengage("parking brake"); immediateCut = true; Say("TruckPilot off: parking brake on", false, Chime.Disengage); }
            else if (t.EngineEnabled == 0) { DismissTakeOver(); _keeper.Disengage("engine off"); immediateCut = true; Say("TruckPilot off: engine off", false, Chime.Disengage); }
            else if (braking) { DismissTakeOver(); _keeper.Disengage("brake"); _takeoverFade = true; Say("TruckPilot off: brake pressed", false, Chime.Disengage); }
            else if (_overrideCount >= OverrideTicks)
            {
                // Runaway protection: if takeover fires within 1.5 s of the motor starting to steer while the wheel moves
                // away from its target, treat the motor direction as unknown so it releases and re-tests on next engage.
                if (wheelState.Servoing && _servoStartedAt >= 0 && now - _servoStartedAt <= 1.5
                    && wheelState.TrackingError * wheelState.Velocity < -0.0002f)
                    _wheel?.ResetDirection();
                DismissTakeOver(); _keeper.Disengage("wheel"); _takeoverFade = true; Say("TruckPilot off: you turned the wheel", false, Chime.Disengage);
            }
            else if (throttleTakeover) { DismissTakeOver(); _keeper.Disengage("throttle"); _takeoverFade = true; Say("TruckPilot off: accelerator pressed", false, Chime.Disengage); }
            else if (t.Gear < 0 || t.Speed < -0.5f) { DismissTakeOver(); _keeper.Disengage("reverse"); immediateCut = true; Say("TruckPilot off: reversing", false, Chime.Disengage); }
            if (!_keeper.Engaged && !_takeOverStopping) ClearEngagedAuxState();
        }
        else if (now < _takeOverUntil)
        {
            // Even after an urgent disengaged takeover alert, taking over (wheel/brake/F5/F8) clears the overlay, stops the alarm, and plays disengage.
            bool wheelMoved = MathF.Abs(_wheelFiltered - _wheelAtTakeOver) > 0.035f;
            if (kill || toggle || braking || wheelMoved)
            {
                DismissTakeOver();
                Say("TruckPilot off", false, Chime.Disengage);
                toggle = false;
            }
        }

        // Advance lane keeping by elapsed game time on new frames only, freezing across duplicate frames and hitches.
        float trailerLen = _latestTrailers.Length > 0 ? MathF.Max(0f, _rigRear - 3f) : 0f;
        _out = _keeper.Update(position, (float)t.PosY, forward, t.Speed, frame.ControllerDt, _yawRate, t.EffectiveSteering, learnDt: frame.ControllerDt, slipAngle: _slipAngle, trailerLength: trailerLen);
        if (_keeper.TakeStopReason() is string trouble && wasEngaged && !_takeOverStopping)
        {
            bool junction = _out.Lane?.Prefab != null && !(_keeper.Route is LaneRoute at && at.IsHighwayAt(_out.S));
            BeginTakeOverStop(now, trouble, junction, throttlePressed);
        }
        if (_takeOverStopping && !_keeper.Engaged)
        {
            // Stopping without a lane to follow: back into lane keeping if there is one again, else hold the last bend.
            float blind = _keeper.SteerBlind(frame.ControllerDt);
            _out = _out with { Steering = _keeper.TryEngage(_out, blind) ? _keeper.CurrentSteering : blind };
        }

        // Navigation: the plan to the destination guides forks only on highways (Navigate on Autopilot is highway-only).
        var navPlan = _nav.Plan;
        if (_reachedDestination is { } reached)
        {
            if (navPlan != null && DestinationKey.Of(navPlan.Destination) != reached)
                _reachedDestination = null; // genuinely new destination works straight away
            else if (navPlan == null && Vector2.Distance(position, new Vector2(reached.X, reached.Y)) > 250f)
                _reachedDestination = null; // cleared and moved away
        }
        var plan = _noaEnabled && navPlan != null && (_reachedDestination == null || DestinationKey.Of(navPlan.Destination) != _reachedDestination.Value)
            ? navPlan
            : null;
        bool onHighway = _out.HasLane && _keeper.Route is LaneRoute hwRoute && hwRoute.IsHighwayAt(_out.S);
        if (!ReferenceEquals(plan, _planUsed))
        {
            _planUsed = plan;
            _arrivalWarned = false;
            _advice = default;
            _adviceAt = double.NegativeInfinity;
            _noaActive = false;
        }

        if (now - _adviceAt > 0.2 || (_advice.Maneuver is "Turn left" or "Turn right" && _advice.ManeuverIn < 120 && now - _adviceAt > 0.05))
        {
            _adviceAt = now;
            _advice = plan != null && _out.HasLane && _out.Lane is Lane here ? plan.Advise(here, LaneGraph.Along(here, position)) : default;
        }

        // Smooth handoff between normal Autopilot and highway-only Navigate on Autopilot.
        if (_keeper.Engaged && !_takeOverStopping)
        {
            _highwayStableSeconds = onHighway ? _highwayStableSeconds + dt : 0f;
            bool noaEligible = onHighway && _planUsed != null && _advice.OnRoute;
            if (!_noaActive && noaEligible && _highwayStableSeconds >= 1.2f)
            {
                _noaActive = true;
                Say("Navigate on Autopilot active", false, Chime.NoaEngage);
            }
            else if (_noaActive && !noaEligible)
            {
                _noaActive = false;
                if (_planUsed != null && !onHighway) Say("Navigate on Autopilot ended", false, Chime.NoaEnding);
            }
        }
        else { _noaActive = false; _highwayStableSeconds = 0f; }

        var steeringPlan = _noaActive ? plan : null;
        if (!ReferenceEquals(steeringPlan, _steeringPlan))
        {
            _steeringPlan = steeringPlan;
            _keeper.RouteChooser = steeringPlan == null ? null : steeringPlan.MotorwayContinuation;
        }

        void SyncRouteCache()
        {
            var r = _keeper.Route;
            if (!ReferenceEquals(r, _routeCached) || (r != null && r.GeometryVersion != _routeVersion))
            {
                _routeCached = r;
                _routePoints = r?.Points.ToArray() ?? [];
                _routeHeights = r?.Heights.ToArray() ?? [];
                _routeVersion = r?.GeometryVersion ?? 0;
            }
        }
        SyncRouteCache();

        // Other traffic: which vehicle is ahead in our way, and are the lanes next to us free? Only from a list
        // read within the last half second; without one the truck drives as if alone and the driver has to look.
        _feed = _traffic.Latest;
        bool trafficKnown = _feed.Fresh;
        if (_clock.Elapsed.TotalSeconds - _rigReadAt > 0.5)
        {
            _rigReadAt = _clock.Elapsed.TotalSeconds;
            _rigRear = TrailerFeed.RearBehind(_latestTrailers, position, forward);
        }
        void AssessTraffic()
        {
            float laneW = _out.Lane?.Width ?? LaneLayout.LaneWidth;
            _picture = trafficKnown && _out.HasLane && _keeper.Route is LaneRoute lanes
                ? TrafficLogic.Assess(lanes, _out.S, _out.Offset, t.Speed, _feed.Users, laneWidth: laneW, rearOverhang: _rigRear + 1.5f,
                    leftOffset: _keeper.AdjacentLaneOffset(-1), rightOffset: _keeper.AdjacentLaneOffset(1),
                    laneChangeSeconds: _keeper.LaneChangeSeconds)
                : TrafficPicture.Empty;
        }
        AssessTraffic();
        _blockerId = 0;

        // Blinker state now (read before abort check so an abort can cancel the active blinker cleanly).
        _signal = t.LBlinker != 0 && t.RBlinker == 0 ? -1 : t.RBlinker != 0 && t.LBlinker == 0 ? 1 : 0;
        void CancelBlinker()
        {
            _noaPress = 0;
            _cancelBlinker.Request(_signal, t.FrameCounter);
        }

        // Abort an early lane change if a vehicle cuts closely into the target lane before we've crossed the line.
        if (_keeper.Engaged && _keeper.ChangingLanes && !_keeper.AbortingLaneChange && _out.LaneChangeProgress < 0.45f && trafficKnown && _keeper.Route is LaneRoute activeRoute)
        {
            float abortRear = _latestTrailers.Length > 0 ? MathF.Max(_rigRear, 4f) : (_trailers.Detailed ? 4f : TrafficLogic.RearOverhang);
            bool targetBlocked = false;
            for (int i = 0; i < _feed.Users.Length; i++)
            {
                if (!TrafficLogic.OverlapsLaneChange(activeRoute, _out.S, abortRear, _feed.Users[i])) continue;
                targetBlocked = true;
                _blockerId = _feed.Ids[i];
                break;
            }
            if (targetBlocked && _keeper.TryAbortLaneChange(position, forward))
            {
                _out = _out with
                {
                    S = _keeper.CurrentS, Offset = _keeper.CurrentOffset, Lane = _keeper.CurrentLane,
                    RouteAhead = (_keeper.Route?.Length ?? 0) - _keeper.CurrentS,
                    LaneChange = _keeper.LaneChangeDirection, LaneChangeProgress = 0,
                };
                if (_signal != 0) CancelBlinker();
                _noaSignal = 0;
                SyncRouteCache();
                AssessTraffic();
                Say("Lane change aborted: vehicle in target lane", true, Chime.None);
            }
        }

        // Blinker = lane change, one lane per blinker use, as on the real thing. If it cannot start yet (junction,
        // lane about to end) the request waits for as long as the blinker stays on.
        if (_signal == 0 || !_keeper.Engaged) _signalHandled = _keeper.Engaged ? 0 : _signal;   // a blinker already on when engaging asks for nothing
        _signalWaiting = false;
        if (_signal == 0) _log.Note("");
        bool waitingForTraffic = false;
        bool mayChangeLanes = _keeper.Engaged && !_takeOverStopping;
        // A navigation blinker may have waited for a gap. Recheck the route and the
        // driver's settings before treating that blinker as a lane-change request.
        bool routeAvailable = mayChangeLanes && onHighway && _planUsed != null && _advice.OnRoute;
        var upcoming = routeAvailable && !_keeper.ChangingLanes && _keeper.Route is LaneRoute path
            ? path.NextMotorwayChange(_planUsed!, _out.S) : null;
        var crossing = upcoming is { } move && move.CanRequest(_noaActive, t.Speed, _keeper.LaneChangeSeconds) ? upcoming : null;
        int want = trafficKnown && routeAvailable ? crossing?.Direction ?? (_noaActive ? Math.Sign(_advice.LaneChange) : 0) : 0;
        float lead = Math.Clamp(t.Speed * 45f, 250f, 1500f) * Math.Max(1, Math.Abs(_advice.LaneChange));
        bool due = want != 0 && (crossing != null || (_advice.ChangeHere && _advice.Deadline < lead
            && _advice.Deadline > t.Speed * _keeper.LaneChangeSeconds));
        bool automatic = due && (crossing != null || (_out.Lane is Lane cur && RoutePlan.IsHighway(cur))) && Settings.Current.RouteLaneChanges;
        if (_noaSignal != 0 && !_keeper.ChangingLanes && (!automatic || want != _noaSignal))
        {
            _noaPress = 0;
            if (_signal == _noaSignal)
            {
                _signalHandled = _signal;
                CancelBlinker();
                _noaSignal = 0;
            }
            else if (now >= _noaHoldUntil) _noaSignal = 0;
        }
        var requested = crossing?.Direction == _signal ? crossing : null;
        if (mayChangeLanes && _signal != 0 && _signal != _signalHandled && !trafficKnown)
        {
            // An empty picture during an outage isn't clearance. Require a new
            // request so a forgotten blinker can't cause a delayed lane change.
            _signalHandled = _signal;
            Say("Traffic offline. Change lanes manually.", true, Chime.None);
        }
        else if (mayChangeLanes && _signal != 0 && _signal != _signalHandled
            && _keeper.LaneChangeBlocker(_picture, _signal, requested) is int blocker and >= 0)
        {
            // Someone is there, or coming up fast: wait with the blinker on, and show that vehicle in red.
            _signalWaiting = waitingForTraffic = true;
            _blockerId = _feed.Ids[blocker];
            _log.Note($"blinker {(_signal < 0 ? "left" : "right")}: waiting for a vehicle");
            if (!_waitingForTraffic) Say("Waiting for the lane to be free", false, Chime.None);
        }
        else if (mayChangeLanes && _signal != 0 && _signal != _signalHandled)
        {
            var answer = _keeper.RequestLaneChange(_signal, position, forward, requested);
            if (answer == LaneChangeResult.Started)
            {
                _signalHandled = _signal;
                // Keep _out (S, Offset, Lane, RouteAhead), _routePoints, and traffic synchronized with the target route immediately.
                _out = _out with
                {
                    S = _keeper.CurrentS, Offset = _keeper.CurrentOffset, Lane = _keeper.CurrentLane,
                    RouteAhead = (_keeper.Route?.Length ?? 0) - _keeper.CurrentS,
                    LaneChange = _signal, LaneChangeProgress = 0,
                };
                SyncRouteCache();
                AssessTraffic();
            }
            else if (answer == LaneChangeResult.NoLaneThere) _signalHandled = _signal;
            else _signalWaiting = true;
            _log.Note($"blinker {(_signal < 0 ? "left" : "right")}: {answer}");
        }
        _waitingForTraffic = waitingForTraffic;
        int finished = _keeper.TakeCompletedLaneChange();
        if (finished != 0)
        {
            if (_signal == finished) CancelBlinker();
            if (_noaSignal == finished) _noaSignal = 0; // clear so our own auto-cancel is not mistaken for a manual cancel
        }

        // Navigate on Autopilot (highway-only): a lane change the route needs is done like the driver's own, by switching
        // the blinker on (so the same traffic checks apply and the game shows it). Active only once transitioned to NoA on a highway.
        {
            if (due && !automatic)
            {
                if (_cityLaneHint != want) { _cityLaneHint = want; Say($"Route: change to the {(want < 0 ? "left" : "right")} lane (blinker)", false, Chime.None); }
            }
            else if (want == 0) _cityLaneHint = 0;
            if (_keeper.Engaged && now >= _noaHoldUntil && _cancelBlinker.CanSignalAgain(now) && !_keeper.ChangingLanes)
            {
                if (_noaSignal == 0 && automatic && _signal == 0 && t.HazardWarning == 0 && now >= _noaSuppressedUntil)
                {
                    _noaSignal = want; NoaPress(want, now);
                    Say($"Moving {(want < 0 ? "left" : "right")} for the route", false, Chime.None);
                    _log.Note($"route: lane change {(want < 0 ? "left" : "right")}, {crossing?.EndsIn ?? _advice.Deadline:0} m left");
                }
                else if (_noaSignal != 0 && _signal != _noaSignal)
                {
                    // If the driver manually cancelled NoA's blinker before the lane change happened, respect it for 15 s.
                    if (finished == 0 && _signal == 0 && want == _noaSignal) _noaSuppressedUntil = now + 15.0;
                    _noaSignal = 0;
                }
            }

            if (_keeper.Engaged && !_takeOverStopping && _planUsed != null && _advice.OnRoute)
            {
                // Only disengage on arrival at a company depot off the highway; custom GPS pins and highway points end
                // navigation and stay in normal Autopilot so a waypoint never switches steering off at highway speed.
                bool disengageOnArrival = _planUsed.Destination.IsDepot && !onHighway;
                float directDestDist = Vector2.Distance(position, _planUsed.Destination.Position);
                if (disengageOnArrival && _advice.ToGoMeters < 400 && !_arrivalWarned) { _arrivalWarned = true; Say("Destination ahead: get ready to take over", false, Chime.NoaEnding); }
                if (_advice.ToGoMeters < 40 || (directDestDist < 55f && _advice.ToGoMeters < 180f))
                {
                    _reachedDestination = DestinationKey.Of(_planUsed.Destination);
                    _planUsed = null;
                    _steeringPlan = null;
                    _keeper.RouteChooser = null;
                    _advice = default;
                    _noaActive = false;
                    _arrivalWarned = false;
                    if (disengageOnArrival)
                    {
                        _keeper.Disengage("arrived");
                        ClearEngagedAuxState();
                        Say("Destination reached: TruckPilot off", false, Chime.Arrived);
                    }
                    else
                    {
                        // Cancel the route blinker on the next tick.
                        if (_noaSignal != 0 && _signal == _noaSignal) _signalHandled = _signal;
                        Say("Destination reached: following the road", false, Chime.Arrived);
                    }
                }
            }
            if (_advice.ToGoMeters > 800) _arrivalWarned = false;
        }

        // Intersections where the truck has to turn: smoothly slow down as the intersection approaches, and when close
        // trigger the "Take Over Immediately" alert while continuing to steer in lane and braking to a complete stop
        // until the driver takes over. Alerts for other reasons stop the truck the same way, only more gently.
        float? stopDistance = null;
        float speedAbs = MathF.Abs(t.Speed);
        if (_keeper.Engaged || _takeOverStopping)
        {
            float approachHorizon = Math.Clamp(speedAbs * speedAbs / 2.6f + 22f, 40f, 115f);
            var upcomingTurn = UpcomingIntersectionTurnInfo(approachHorizon);
            // A missed exit continues straight. On an entry the lane ends:
            // leave room to stop if the gap never opens.
            if (!_keeper.ChangingLanes && upcoming is { Merge: true } merge
                && merge.StopBeforeMerge(!trafficKnown || _picture.Blocker(merge.Direction) >= 0) is float room)
            {
                if (room < approachHorizon) stopDistance = room;
                if (room <= speedAbs * speedAbs / 5f + 4f)
                {
                    BeginTakeOverStop(now, "Unable to merge", atIntersection: false, throttlePressed);
                    _mergeStopS = _out.S + room;
                }
            }
            if (!_takeOverStopping && _keeper.Engaged && upcomingTurn is var (turnReason, turnDist))
            {
                stopDistance = MathF.Min(stopDistance ?? float.MaxValue, MathF.Max(0f, turnDist - 5f));
                float triggerDist = Math.Clamp(speedAbs * 2.0f, 16f, 30f);
                if (turnDist <= triggerDist) BeginTakeOverStop(now, turnReason, atIntersection: true, throttlePressed);
            }
            else if (_takeOverStopping)
            {
                if (_takeOverAtIntersection) stopDistance = upcomingTurn is { } ut ? MathF.Max(0f, ut.Distance - 4f) : 0f;
                else if (_mergeStopS is float stopS) stopDistance = MathF.Max(0, stopS - _out.S);
                else if (!_keeper.Engaged) stopDistance = speedAbs * speedAbs / 5f;         // no lane to follow: firmly
                else
                {
                    // Gently, but before the lane ends and before any turn.
                    stopDistance = MathF.Max(0f, _out.RouteAhead - 5f);
                    if (upcomingTurn is { } ahead) stopDistance = MathF.Min(stopDistance.Value, MathF.Max(0f, ahead.Distance - 4f));
                }
                if (speedAbs < 0.4f && !_takeOverStopped)
                {
                    _takeOverStopped = true;
                    _takeOverReason = _takeOverAtIntersection ? "Stopped at intersection — take over to continue" : "Stopped — take over to continue";
                }
                double alarmInterval = Math.Clamp(Sounds.DurationSeconds(SoundEvent.TakeOver) + 0.35, 1.8, 4.0);
                if (now - _takeOverLastAlarmAt >= alarmInterval)
                {
                    _takeOverLastAlarmAt = now;
                    QueueChime(Chime.TakeOver);
                }
            }
        }

        // Optional Tesla-style hands-on-wheel reminder ("Apply slight turning force to steering wheel").
        if (_keeper.Engaged && !_takeOverStopping && Settings.Current.HandsOnWheelNag)
        {
            bool servoOn = wheelState.Servoing && _servoSettled;
            float wForce = wheelState.Force;
            float wErr = wheelState.TrackingError;
            float wVel = wheelState.Velocity;
            bool servoLightTorque = servoOn
                && MathF.Abs(wForce) >= NagTorqueForce
                && MathF.Abs(wErr) >= NagTorqueError
                && MathF.Sign(wForce) == MathF.Sign(wErr)
                && (MathF.Sign(wVel) != MathF.Sign(wErr) || MathF.Abs(wVel) < 0.06f);
            bool nonServoNudge = !(wheelState.Servoing || wheelState.Probing)
                && MathF.Abs(_wheelFiltered - _wheelBaseline) > 0.004f + 0.3f * MathF.Abs(_out.Steering - _steerBaseline);
            _handsOnTicks = (servoLightTorque || nonServoNudge) ? _handsOnTicks + 1 : 0;
            bool manualInput = _speedSteps != 0 || (_signal != 0 && _signal != _noaSignal);
            if (_handsOnTicks >= NagTorqueTicks || manualInput)
            {
                _nagProgress = 0f;
                _nagOverdue = 0f;
                _nagStage = 0;
                _nagRed = false;
            }
            else if (live && t.Speed > 3f)
            {
                // Integrate normalized progress so transitioning off a highway never jumps +8 s into instant strikeout.
                if (_nagProgress < 1f)
                {
                    float interval = onHighway ? NagIntervalHighway : NagIntervalRoad;
                    _nagProgress = MathF.Min(1f, _nagProgress + dt / interval);
                    _nagStage = 0;
                    _nagRed = false;
                }
                else
                {
                    _nagOverdue += dt;
                    if (_nagOverdue >= NagStrikeoutAfter)
                    {
                        BeginTakeOverStop(now, "Hands not detected on steering wheel", atIntersection: false, throttlePressed);
                    }
                    else
                    {
                        int nextStage = _nagOverdue >= NagStage3After ? 3 : _nagOverdue >= NagStage2After ? 2 : 1;
                        if (_nagStage == 0) _nagStartedAt = now;
                        if (nextStage == 3 && (_nagStage < 3 || now - _nagLastBeepAt >= 2.8))
                        {
                            QueueChime(Chime.NagBeep);
                            _nagLastBeepAt = now;
                        }
                        _nagStage = nextStage;
                        _nagRed = _nagOverdue >= NagRedAfter;
                    }
                }
            }
        }
        else { _nagProgress = 0f; _nagOverdue = 0f; _handsOnTicks = 0; _nagStage = 0; _nagRed = false; }

        if (!wasActive && toggle && !kill)
        {
            if (_faultLocked) Say("Not available: control error, restart TruckPilot", true, Chime.None);
            else if (!live) Say("Not available: game is paused", false, Chime.None);
            else if (t.InputDeviceActive == 0) Say("Not available: game input device is inactive", true, Chime.None);
            else if (t.ParkingBrake != 0) Say("Not available: release the parking brake", false, Chime.None);
            else if (t.EngineEnabled == 0) Say("Not available: start the engine first", false, Chime.None);
            else if (t.Gear < 0 || t.Speed < 3f) Say("Not available: drive forward first", false, Chime.None);
            else if (braking) Say("Not available: release the brake", false, Chime.None);
            else if (UpcomingIntersectionTurnInfo(22f) != null) Say("Not available: intersection turn ahead", false, Chime.None);
            else if (_out.HasLane && _out.Lane is { HasLaneLines: false }) Say("Not available: no lane lines detected", false, Chime.None);
            else if (_keeper.TryEngage(_out, t.EffectiveSteering))
            {
                // Update _out.Steering immediately so this engage tick doesn't counter-steer with 0 - wheelNow.
                _out = _out with { Steering = _keeper.CurrentSteering };
                DismissTakeOver();
                ClearEngagedAuxState();
                _wheelAtEngage = _wheelBaseline = _wheelFiltered = playerWheel;
                _steerAtEngage = _steerBaseline = _out.Steering;
                _overrideCount = 0;
                _servoTakeover.Reset();
                _engagedAt = now;
                _servoStartedAt = -1;
                _servoSettled = false;
                _takeoverFade = false;
                // Set speed: the speed limit if one is known, or the current speed if that is higher or no limit is known.
                float limit = t.NavigationSpeedLimit;
                _lastSpeedLimit = limit > 1f ? limit : 0f;
                _speedBase = limit > 1f ? limit : t.Speed;
                // above the limit by the offset from the settings, or the current speed if that is higher
                _speedOffset = MathF.Max(limit > 1f ? Settings.Current.SpeedOffsetKmh / 3.6f : 0, MathF.Round((t.Speed - _speedBase) * 3.6f) / 3.6f);
                _speedSteps = 0;
                _cruise.Reset();
                // Always engage as normal Autopilot with the normal engage sound; on highways with a route, NoA activates
                // smoothly afterwards and plays Chime.NoaEngage at that transition.
                Say("TruckPilot on", false, Chime.Engage);
            }
            else Say(_out.HasLane ? "Not available: center the truck in a lane first" : "Not available: no lane found here", false, Chime.None);
        }

        // The keeper decides the total steering the truck should get. The driver's wheel is still connected and
        // added by the game, so whatever small angle it rests at is taken off again here.
        // After handing back, our share fades out smoothly instead of dropping at once (crisp on takeover, instant on emergency/F8).
        // Speed: hold the set speed (it follows the speed limit, plus what the driver added or took off with F6 / F7),
        // slower where a curve or a vehicle ahead asks for it. The accelerator overrides it without switching anything off.
        if (_keeper.Engaged || _takeOverStopping)
        {
            if (t.NavigationSpeedLimit > 1f)
            {
                float cfgOffset = Settings.Current.SpeedOffsetKmh / 3.6f;
                if (_lastSpeedLimit <= 1f)
                {
                    // Transitioning from unknown speed limit to a known zone: adopt configured offset (without dropping below current speed).
                    _speedOffset = MathF.Max(cfgOffset, MathF.Min(_speedOffset, _speedBase + _speedOffset - t.NavigationSpeedLimit));
                }
                else if (t.NavigationSpeedLimit < _lastSpeedLimit - 1f)
                {
                    // Entering a lower speed-limit zone: drop carried-over excess speeding offset back to configured offset.
                    _speedOffset = MathF.Min(_speedOffset, MathF.Max(cfgOffset, 0f));
                }
                else if (t.NavigationSpeedLimit > _lastSpeedLimit + 1f && _speedOffset > cfgOffset)
                {
                    // Entering a higher speed-limit zone while carrying excess offset: don't jump higher than max(prevSet, newLimit + cfgOffset).
                    float prevSet = _speedBase + _speedOffset;
                    float desiredSet = MathF.Max(prevSet, t.NavigationSpeedLimit + cfgOffset);
                    _speedOffset = desiredSet - t.NavigationSpeedLimit;
                }
                _speedBase = t.NavigationSpeedLimit;
                _lastSpeedLimit = t.NavigationSpeedLimit;
            }
            _speedOffset += _speedSteps * SpeedStep;
            _cruise.SetSpeed = Math.Clamp(_speedBase + _speedOffset, 15f / 3.6f, 130f / 3.6f);
            _speedOffset = _cruise.SetSpeed - _speedBase;
            _throttleOverride = !_takeOverStopping && now < _throttleOverrideUntil;
            bool gameCruise = t.CruiseControl > 0.5f;
            if (_keeper.Engaged && gameCruise)
            {
                // Cancel the game's cruise control (up to 3 short presses ~1 s apart), then ask the driver if it stays on.
                if (_cancelCruiseUntil == 0)
                {
                    if (_cancelCruiseAttempts < 3 && now >= _nextCancelCruiseAt)
                    {
                        _cancelCruiseUntil = now + 0.15;
                        _nextCancelCruiseAt = now + 1.0;
                        _cancelCruiseAttempts++;
                    }
                    else if (_cancelCruiseAttempts >= 3 && !_cruiseWarned && now >= _nextCancelCruiseAt)
                    {
                        _cruiseWarned = true;
                        Say("Switch off the game's cruise control", true, Chime.None);
                    }
                }
            }
            else if (!gameCruise)
            {
                _cancelCruiseUntil = 0;
                _nextCancelCruiseAt = 0;
                _cancelCruiseAttempts = 0;
                _cruiseWarned = false;
            }
            _cruise.TimeGap = Settings.Current.TimeGap;
            _speedOut = _cruise.Update(t.Speed, frame.ControllerDt, _keeper.Route, _out.S, _picture.Lead, _throttleOverride,
                speedDt: frame.SpeedDt, stopDistance: stopDistance, forceStop: _takeOverStopping, gameCruiseControl: gameCruise, trafficKnown: trafficKnown,
                crossing: upcoming);
            _throttleCommand = _speedOut.Throttle; _brakeCommand = _speedOut.Brake;
        }
        else { _throttleCommand = _brakeCommand = 0; _throttleOverride = false; _speedOut = default; }
        _speedSteps = 0;

        // The physical wheel: while steering, its motor is asked to show the truck's steering; otherwise it is left
        // alone, and what the driver does with it teaches how wheel position and the game's steering value relate.
        bool steering = _keeper.Engaged || _takeOverStopping;
        if (steering) _wheel?.Drive(_out.Steering, t.Speed);
        else
        {
            _wheel?.Drive(null, t.Speed);
            if (live && _command == 0 && MathF.Abs(t.Speed) > 1f) _wheel?.Observe(t.InputSteering);
        }

        // While TruckPilot holds the wheel AND the game is actively seeing it, subtract direct wheel position (zero lag).
        // If the game appears frozen/mismatched with the physical wheel, fall back to _wheelFiltered so we never zero out steering.
        bool directTrusted = wheelState.Holding && !float.IsNaN(wheelState.Steering) && _frozenCount == 0 && _wheelMismatchSince == 0;
        float wheelNow = directTrusted ? wheelState.Steering : _wheelFiltered;
        if (steering) _command = _out.Steering - wheelNow;
        else if (kill || immediateCut) _command = 0;
        else
        {
            float tau = _takeoverFade ? TakeoverFadeSeconds : FadeSeconds;
            _command *= MathF.Exp(-dt / tau);
            if (MathF.Abs(_command) < 0.0005f) _command = 0;
        }
        if (!_observeOnly)
        {
            _log.Add(now, t, _keeper, _out, _command, playerWheel, _yawRate);
            _log.AddExtra(_cruise.SetSpeed, _speedOut, _throttleCommand, _brakeCommand, playerThrottle, playerBrake, _wheel, _picture, trafficKnown ? _feed.Users.Length : -1, t.NavigationDistance, _planUsed != null ? _advice : null);
        }

        // After a finished lane change the blinker is switched off again with a short press of its key,
        // stopping immediately if ETS2's own auto-cancel already turned it off (so we never toggle it back on).
        var buttons = TpButtons.None;
        bool blinkerDown = ((TpButtons)t.SentButtons & (TpButtons.LBlinker | TpButtons.RBlinker)) != 0;
        int cancel = _cancelBlinker.Update(now, t.FrameCounter, _keeper.Engaged ? _signal : 0, blinkerDown);
        if (cancel != 0) buttons = cancel < 0 ? TpButtons.LBlinker : TpButtons.RBlinker;
        if (_noaPress != 0)
        {
            if (now < _noaPressUntil && _keeper.Engaged) buttons |= _noaPress < 0 ? TpButtons.LBlinker : TpButtons.RBlinker;
            else _noaPress = 0;
        }
        if (_cancelCruiseUntil > 0)
        {
            if (now < _cancelCruiseUntil && _keeper.Engaged && t.CruiseControl > 0.5f) buttons |= TpButtons.CruiseControl;
            else _cancelCruiseUntil = 0;
        }
        // Hazard lights once the truck stands after an alert (not at intersections), off again when the driver takes over.
        if (live && _hazards.Update(now, _takeOverStopping && _takeOverStopped && !_takeOverAtIntersection, t.HazardWarning != 0))
            buttons |= TpButtons.Hazard;
        return new TpControl { Enable = _keeper.Engaged || _takeOverStopping || _command != 0 || _brakeCommand != 0 || buttons != TpButtons.None, Steering = _command, Aforward = _throttleCommand, Abackward = _brakeCommand, Buttons = buttons };
    }

    /// <summary>A short press of a blinker key (TruckPilot's own blinker use for the route).</summary>
    private void NoaPress(int direction, double now) { _noaPress = direction; _noaPressUntil = now + 0.15; _noaHoldUntil = now + 2.5; }

    /// <summary>Stops the control loop and releases the steering wheel motor synchronously before the window closes.</summary>
    public void ReleaseWheel()
    {
        _quit = true;
        _thread.Join(300);
        WheelFeedback? w;
        lock (_gate) w = _wheel;
        w?.ReleaseNow();
    }

    public void Dispose()
    {
        Settings.Changed -= OnSettingsChanged;
        _quit = true;
        _thread.Join(500);
        _wheel?.Dispose();
        _nav.Dispose();
        _traffic.Dispose();
        _trailers.Dispose();
        _link.Dispose();
        _log.Dispose();
    }

    [DllImport("user32.dll")] private static extern short GetAsyncKeyState(int vKey);
    [DllImport("user32.dll")] private static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] private static extern uint GetWindowThreadProcessId(IntPtr hWnd, out uint lpdwProcessId);
    [DllImport("winmm.dll")] private static extern uint timeBeginPeriod(uint ms);
    [DllImport("winmm.dll")] private static extern uint timeEndPeriod(uint ms);
}

/// <summary>
/// Records every drive at 20 Hz to %LOCALAPPDATA%\TruckPilot\logs\autopilot_*.csv: where the truck was, what lane
/// keeping saw and what it sent. Problems reported from the game can then be looked at afterwards.
/// </summary>
internal sealed class DriveLog : IDisposable
{
    public static string Folder => Path.Combine(Settings.Folder, "logs");
    private StreamWriter? _writer;
    private double _last = -1;
    private int _rows;
    private string _note = "", _lastNote = "", _event = "";
    private bool _disabled;

    /// <summary>Speed control and wheel motor values for the row being written this tick (call right after Add).</summary>
    public void AddExtra(float setSpeed, in SpeedOutput speed, float throttle, float brake, float playerThrottle, float playerBrake, WheelFeedback? wheel, in TrafficPicture traffic, int vehicles, float gameNavMeters, NavAdvice? nav)
    {
        if (_disabled || !_pendingRow) return;
        _pendingRow = false;
        if (_writer == null) return;
        try
        {
            _writer.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"{_row},{setSpeed * 3.6f:0.0},{speed.Target * 3.6f:0.0},{speed.Limiter},{speed.WantedAcceleration:0.00},{throttle:0.000},{brake:0.000},{playerThrottle:0.000},{playerBrake:0.000},{wheel?.Position ?? float.NaN:0.0000},{wheel?.TargetPosition ?? float.NaN:0.0000},{wheel?.Force ?? 0:0.000},{DriveCsv.Field(wheel?.Status)},{vehicles},{(traffic.Lead is LeadVehicle l ? l.Gap : -1):0.0},{(traffic.Lead is LeadVehicle m ? m.Speed * 3.6f : -1):0.0},{(traffic.BlockerLeft >= 0 ? 1 : 0)},{(traffic.BlockerRight >= 0 ? 1 : 0)},{gameNavMeters:0},{(nav is NavAdvice a ? a.ToGoMeters : -1):0},{(nav is NavAdvice b ? b.LaneChange : 0)},{(nav is NavAdvice c ? c.Deadline : -1):0},{DriveCsv.Field(nav?.Maneuver)}"));
            if (++_rows % 40 == 0) _writer.Flush();
        }
        catch { Disable(); }
    }
    private bool _pendingRow;
    private string _row = "";

    /// <summary>Something that happened; goes into the next row whatever else is noted.</summary>
    public void Event(string text) => _event = text;

    /// <summary>A remark for the next row (written once per change of text).</summary>
    public void Note(string note) { if (note != _lastNote) { _note = note; _lastNote = note; } }

    public void Add(double now, in TpTelemetry t, LaneKeeper keeper, in LaneKeepOutput o, float command, float playerWheel, float yawRate)
    {
        if (_disabled || t.Paused != 0 || (MathF.Abs(t.Speed) < 0.5f && !keeper.Engaged) || now - _last < 0.05) return;
        _last = now;
        if (_writer == null)
        {
            try
            {
                string folder = Folder;
                Directory.CreateDirectory(folder);
                string path = Path.Combine(folder, FormattableString.Invariant($"autopilot_{DateTime.Now:yyyyMMdd_HHmmss_fff}.csv"));
                var stream = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.Read);
                _writer = new StreamWriter(stream);
                _writer.WriteLine("t,x,y,z,heading_unit,speed_ms,engaged,has_lane,offset_m,angle_deg,curvature,steering_wanted,command,sent,input_steering,effective_steering,player_wheel,yaw_rate,gain,brake,route_ahead,lane,reason,reference_m,lane_change,note,set_kmh,target_kmh,limiter,wanted_accel,throttle_cmd,brake_cmd,player_throttle,player_brake,wheel_pos,wheel_target,wheel_force,wheel_status,vehicles,lead_gap_m,lead_kmh,blocked_left,blocked_right,game_nav_m,route_nav_m,route_lane_change,route_deadline_m,route_maneuver");
                ThreadPool.QueueUserWorkItem(_ => PruneOldLogs(folder, path));
            }
            catch { Disable(); return; }
        }
        string lane = o.Lane == null ? "" : o.Lane.Road is RoadShape r ? $"road {r.Look?.Token} {o.Lane.Slot.Number}/{o.Lane.Slot.Count}" : $"prefab {Token.ToString(o.Lane.Prefab!.Model)} {o.Lane.CurveIndex}";
        _row = string.Create(CultureInfo.InvariantCulture,
            $"{now:0.00},{t.PosX:0.00},{t.PosY:0.00},{t.PosZ:0.00},{t.Heading:0.00000},{t.Speed:0.00},{(keeper.Engaged ? 1 : 0)},{(o.HasLane ? 1 : 0)},{o.Offset:0.000},{o.Angle * 180 / MathF.PI:0.00},{o.Curvature:0.00000},{o.Steering:0.0000},{command:0.0000},{t.SentSteering:0.0000},{t.InputSteering:0.0000},{t.EffectiveSteering:0.0000},{playerWheel:0.0000},{yawRate:0.0000},{keeper.SteeringGain:0.0000},{t.InputBrake:0.00},{o.RouteAhead:0},{DriveCsv.Field(lane)},{DriveCsv.Field((keeper.Engaged ? "" : keeper.DisengageReason))},{o.Reference:0.000},{o.LaneChange},{DriveCsv.Field(_event.Length > 0 ? _event : _note)}");
        _note = _event = "";
        _pendingRow = true;
    }

    // Include older logs with second precision. Leave renamed recordings and exports alone.
    internal static IEnumerable<FileInfo> Recordings(string folder)
    {
        var logs = new DirectoryInfo(folder);
        // Apply the same redirection checks to automatic pruning as to uninstall.
        if (logs.Attributes.HasFlag(FileAttributes.ReparsePoint)
            || logs.Parent?.Attributes.HasFlag(FileAttributes.ReparsePoint) == true) yield break;
        foreach (var file in logs.EnumerateFiles("autopilot_*.csv"))
        {
            var stamp = Path.GetFileNameWithoutExtension(file.Name).AsSpan("autopilot_".Length);
            if (DateTime.TryParseExact(stamp, stamp.Length == 15 ? "yyyyMMdd_HHmmss" : "yyyyMMdd_HHmmss_fff",
                CultureInfo.InvariantCulture, DateTimeStyles.None, out _)) yield return file;
        }
    }

    internal static void PruneOldLogs(string folder, string currentPath, long maxTotalBytes = 250L * 1024 * 1024)
    {
        try
        {
            string currentFull = Path.GetFullPath(currentPath);
            var files = Recordings(folder)
                .Select(f => { try { return (Info: f, Size: f.Length, Time: f.LastWriteTimeUtc); } catch { return (Info: f, Size: -1L, Time: DateTime.MinValue); } })
                .Where(x => x.Size >= 0)
                .OrderBy(x => x.Time)
                .ThenBy(x => x.Info.Name, StringComparer.OrdinalIgnoreCase)
                .ToList();

            long total = 0;
            foreach (var f in files) total += f.Size;
            foreach (var f in files)
            {
                if (total < maxTotalBytes) break;
                if (string.Equals(Path.GetFullPath(f.Info.FullName), currentFull, StringComparison.OrdinalIgnoreCase)) continue;
                try
                {
                    f.Info.Delete();
                    total -= f.Size;
                }
                catch { }
            }
        }
        catch { }
    }

    private void Disable()
    {
        _disabled = true;
        _pendingRow = false;
        try { _writer?.Dispose(); } catch { }
        _writer = null;
    }

    public void Dispose()
    {
        try { _writer?.Dispose(); } catch { }
        _writer = null;
    }
}
