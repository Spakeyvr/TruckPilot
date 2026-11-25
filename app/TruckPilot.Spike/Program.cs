// TruckPilot Phase 0 spike: live telemetry + plugin control tests.
//
// Console keys (this window focused):
//   Space    master enable on/off      Left/Right  manual steering offset   Up/Down  throttle
//   B        brake 0 / 0.3             Z           zero manual outputs
//   1 / 2    pulse left / right blinker
//   3 / 4 / 5  pulse cruise control / adaptive cruise mode / game lane assist
//   T        automatic steering step test (run it while PARKED, engine on, hands off the wheel)
//   H        heading hold on/off       I           invert steering sign
//   [ / ]    heading-hold Kp -/+       ; / '       heading-hold Kd -/+
//   Q / Esc  quit (sends neutral)
// Global hotkeys (work while ETS2 has focus; both keys are unbound in your profile):
//   F5       heading hold on/off       F8          KILL SWITCH: master enable off + everything zero

using System.Diagnostics;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Text;

using TruckPilot.Ipc;

namespace TruckPilot.Spike;

internal static class Program
{
    private static readonly object Gate = new();
    private static volatile bool _quit;

    // --- state shared between UI and control thread (guarded by Gate) ---
    private static bool _enable;
    private static float _manualSteer, _manualThrottle, _manualBrake;
    private static TpButtons _pulseButtons;
    private static long _pulseUntilMs;
    private static float _steerSign = 1f;
    private static readonly HeadingHold Hold = new();
    private static readonly HoldRecorder Recorder = new();
    private static bool _holdWasActive;
    private static StepTest? _stepTest;
    private static string _status = "Ready.";
    private static TpTelemetry _lastTelemetry;
    private static bool _telemetryValid;
    private static ulong _lastFrame;
    private static long _lastFrameChangeMs;
    private static double _controlHz;

    private static readonly Stopwatch Clock = Stopwatch.StartNew();

    private static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "--sim") return HoldSim.Run();
        if (args.Length > 0 && args[0] == "--layout")
        {
            foreach (var f in new[] { "FrameCounter", "Paused", "PosX", "Heading", "Speed", "AngVelY", "InputSteering", "EffectiveSteering", "CruiseControl", "Gear", "LBlinker", "NavigationDistance", "SentSteering", "SentButtons" })
                Console.WriteLine($"{f}={Marshal.OffsetOf<TpTelemetry>(f)}");
            Console.WriteLine($"size={System.Runtime.CompilerServices.Unsafe.SizeOf<TpTelemetry>()}");
            return 0;
        }

        Console.OutputEncoding = Encoding.UTF8;
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;
        Console.CursorVisible = false;
        Console.Clear();

        using var link = new SharedMemoryLink();
        Native.timeBeginPeriod(1);
        var control = new Thread(() => ControlLoop(link)) { IsBackground = true, Name = "control", Priority = ThreadPriority.AboveNormal };
        control.Start();

        bool f5Was = false, f8Was = false;
        while (!_quit)
        {
            HandleConsoleKeys();

            bool f5 = Native.IsDown(Native.VK_F5), f8 = Native.IsDown(Native.VK_F8);
            if (f8 && !f8Was) KillSwitch("F8 kill switch");
            if (f5 && !f5Was) ToggleHeadingHold();
            f5Was = f5; f8Was = f8;

            Draw();
            Thread.Sleep(50);
        }

        control.Join(500);
        Native.timeEndPeriod(1);
        Console.CursorVisible = true;
        Console.WriteLine();
        Console.WriteLine("Neutral values sent. Bye.");
        return 0;
    }

    // ------------------------------------------------------------------------------------
    private static void ControlLoop(SharedMemoryLink link)
    {
        const double periodMs = 10.0; // 100 Hz
        double next = Clock.Elapsed.TotalMilliseconds;
        long ticks = 0; double hzWindowStart = next;

        while (!_quit)
        {
            double now = Clock.Elapsed.TotalMilliseconds;
            if (now < next) { Thread.Sleep(1); continue; }
            next += periodMs;
            if (now - next > 100) next = now; // fell far behind (debugger, sleep): resync

            bool valid = link.TryReadTelemetry(out var t);
            TpControl c;
            lock (Gate)
            {
                _telemetryValid = valid;
                if (valid)
                {
                    _lastTelemetry = t;
                    if (t.FrameCounter != _lastFrame) { _lastFrame = t.FrameCounter; _lastFrameChangeMs = (long)now; }
                }
                bool gameLive = valid && t.Paused == 0 && (now - _lastFrameChangeMs) < 500;

                // Safety: brake, wheel override, divergence or pause disengages heading hold (like Tesla).
                if (Hold.Active)
                {
                    if (!gameLive) { Hold.Active = false; _status = "Heading hold OFF: game paused / no telemetry."; }
                    else if (t.InputBrake > 0.05f && _manualBrake == 0f) { Hold.Active = false; _status = "Heading hold OFF: brake pedal."; }
                    else if (Hold.OverrideDetected(t)) { Hold.Active = false; _status = $"Heading hold OFF: you turned the wheel (moved {Hold.LastWheelDelta:+0.000;-0.000})."; }
                    else if (MathF.Abs(Hold.LastErrRad) > HeadingHold.MaxErrRad) { Hold.Active = false; _status = $"Heading hold OFF: TAKE OVER, heading error {Hold.LastErrRad * 180 / MathF.PI:0.0} deg is growing."; }
                }

                float steer = _manualSteer;
                if (Hold.Active && valid)
                {
                    float holdOut = Hold.Update(t, now);
                    steer += _steerSign * holdOut;
                    Recorder.Add(now, t, Hold, holdOut);
                }
                if (_holdWasActive && !Hold.Active)
                {
                    var path = Recorder.SaveAndReset(_status);
                    if (path != null) _status += $"\nRecording saved: {path}";
                }
                _holdWasActive = Hold.Active;
                if (_stepTest != null)
                {
                    steer = _steerSign * _stepTest.Command(now);
                    if (valid) _stepTest.Record(now, t, steer);
                    if (_stepTest.Finished(now))
                    {
                        _status = _stepTest.Analyze();
                        _stepTest = null;
                    }
                }

                var buttons = now < _pulseUntilMs ? _pulseButtons : TpButtons.None;
                c = new TpControl
                {
                    Enable = _enable,
                    Steering = steer,
                    Aforward = _manualThrottle,
                    Abackward = _manualBrake,
                    Buttons = buttons,
                };
            }
            link.WriteControl(c);

            ticks++;
            if (now - hzWindowStart >= 1000) { _controlHz = ticks * 1000.0 / (now - hzWindowStart); ticks = 0; hzWindowStart = now; }
        }
        link.WriteControl(new TpControl { Enable = false });
    }

    // ------------------------------------------------------------------------------------
    private static void HandleConsoleKeys()
    {
        while (Console.KeyAvailable)
        {
            var k = Console.ReadKey(true);
            lock (Gate)
            {
                switch (k.Key)
                {
                    case ConsoleKey.Spacebar:
                        _enable = !_enable;
                        _status = _enable ? "Master ENABLE on: plugin outputs are live." : "Master enable off.";
                        break;
                    case ConsoleKey.LeftArrow: _manualSteer = Math.Clamp(_manualSteer + 0.01f, -1, 1); break;  // CCW positive = left
                    case ConsoleKey.RightArrow: _manualSteer = Math.Clamp(_manualSteer - 0.01f, -1, 1); break;
                    case ConsoleKey.UpArrow: _manualThrottle = Math.Clamp(_manualThrottle + 0.05f, 0, 1); break;
                    case ConsoleKey.DownArrow: _manualThrottle = Math.Clamp(_manualThrottle - 0.05f, 0, 1); break;
                    case ConsoleKey.B: _manualBrake = _manualBrake > 0 ? 0 : 0.3f; break;
                    case ConsoleKey.Z: _manualSteer = _manualThrottle = _manualBrake = 0; _status = "Manual outputs zeroed."; break;
                    case ConsoleKey.D1: Pulse(TpButtons.LBlinker, "left blinker"); break;
                    case ConsoleKey.D2: Pulse(TpButtons.RBlinker, "right blinker"); break;
                    case ConsoleKey.D3: Pulse(TpButtons.CruiseControl, "cruise control"); break;
                    case ConsoleKey.D4: Pulse(TpButtons.AccMode, "adaptive cruise mode"); break;
                    case ConsoleKey.D5: Pulse(TpButtons.LaneAssist, "game lane assist"); break;
                    case ConsoleKey.T:
                        if (!_enable) { _status = "Turn master enable on (Space) first."; break; }
                        Hold.Active = false;
                        _stepTest = new StepTest(Clock.Elapsed.TotalMilliseconds);
                        _status = "Step test starting in 5 s. Park, engine on, HANDS OFF the wheel. You can switch to the game.";
                        break;
                    case ConsoleKey.H: ToggleHeadingHoldLocked(); break;
                    case ConsoleKey.I: _steerSign = -_steerSign; _status = $"Steering sign is now {(_steerSign > 0 ? "+" : "-")}"; break;
                    case ConsoleKey.Oem4: Hold.Kp = Math.Max(0, Hold.Kp - 0.05f); break;   // [
                    case ConsoleKey.Oem6: Hold.Kp += 0.05f; break;                          // ]
                    case ConsoleKey.Oem1: Hold.Kd = Math.Max(0, Hold.Kd - 0.05f); break;   // ;
                    case ConsoleKey.Oem7: Hold.Kd += 0.05f; break;                          // '
                    case ConsoleKey.Q:
                    case ConsoleKey.Escape:
                        _enable = false; _quit = true; break;
                }
            }
        }
    }

    private static void Pulse(TpButtons b, string name)
    {
        if (!_enable) { _status = "Turn master enable on (Space) first."; return; }
        _pulseButtons = b;
        _pulseUntilMs = (long)Clock.Elapsed.TotalMilliseconds + 150;
        _status = $"Pressed {name} (150 ms).";
    }

    private static void KillSwitch(string why)
    {
        lock (Gate)
        {
            _enable = false;
            Hold.Active = false;
            _stepTest = null;
            _manualSteer = _manualThrottle = _manualBrake = 0;
            _status = $"{why}: everything off.";
        }
    }

    private static void ToggleHeadingHold() { lock (Gate) ToggleHeadingHoldLocked(); }

    private static void ToggleHeadingHoldLocked()
    {
        if (Hold.Active) { Hold.Active = false; _status = "Heading hold OFF."; return; }
        if (!_telemetryValid || _lastTelemetry.Paused != 0) { _status = "No live telemetry: is the game running with the plugin?"; return; }
        if (Math.Abs(_lastTelemetry.Speed) < 3f) { _status = "Heading hold needs > 10 km/h."; return; }
        _enable = true;
        Hold.Engage(_lastTelemetry, Clock.Elapsed.TotalMilliseconds);
        _status = $"Heading hold ON: keeping heading {Hold.TargetDeg:0.0} deg. Brake or F5/F8 to stop.";
    }

    // ------------------------------------------------------------------------------------
    private static void Draw()
    {
        TpTelemetry t; bool valid; string status; bool enable; float ms, mt, mb, sign; bool hold; double hz;
        long sinceFrame;
        lock (Gate)
        {
            t = _lastTelemetry; valid = _telemetryValid; status = _status; enable = _enable;
            ms = _manualSteer; mt = _manualThrottle; mb = _manualBrake; sign = _steerSign; hold = Hold.Active; hz = _controlHz;
            sinceFrame = (long)Clock.Elapsed.TotalMilliseconds - _lastFrameChangeMs;
        }

        var sb = new StringBuilder();
        sb.AppendLine("TruckPilot Phase 0 spike                                   F8 = kill switch   Q = quit");
        sb.AppendLine(new string('-', 88));
        if (!valid)
        {
            sb.AppendLine("Plugin: NOT CONNECTED. Start ETS2 with truckpilot.dll in bin\\win_x64\\plugins.");
        }
        else
        {
            string live = t.Paused != 0 ? "PAUSED / menu" : (sinceFrame > 500 ? "no new frames" : "LIVE");
            sb.AppendLine($"Plugin: connected  game telemetry v{t.GameVersionMajor}.{t.GameVersionMinor}  state: {live}  frame {t.FrameCounter}");
            sb.AppendLine($"Input device active: {Yes(t.InputDeviceActive)}   control link ok: {Yes(t.ControlLinkOk)}   control loop: {hz:0} Hz");
            sb.AppendLine();
            sb.AppendLine($"Position   x {t.PosX,11:0.00}  y {t.PosY,8:0.00}  z {t.PosZ,11:0.00}   heading {t.Heading * 360,6:0.0} deg");
            sb.AppendLine($"Speed      {t.Speed * 3.6,6:0.0} km/h   cruise {(t.CruiseControl > 0 ? $"{t.CruiseControl * 3.6:0} km/h" : "off"),-9}  limit {(t.NavigationSpeedLimit > 0 ? $"{t.NavigationSpeedLimit * 3.6:0} km/h" : "-"),-9}");
            sb.AppendLine($"Yaw rate   {t.AngVelY * 360,6:0.0} deg/s   gear {t.DisplayedGear,3}   rpm {t.EngineRpm,5:0}   nav {t.NavigationDistance / 1000,6:0.0} km");
            sb.AppendLine($"Blinkers   L {Yes(t.LBlinker)} R {Yes(t.RBlinker)}   lamps L {Yes(t.LightLBlinker)} R {Yes(t.LightRBlinker)}   parking brake {Yes(t.ParkingBrake)}");
            sb.AppendLine();
            sb.AppendLine("               steering   throttle   brake");
            sb.AppendLine($"input          {t.InputSteering,8:0.000}   {t.InputThrottle,8:0.000}   {t.InputBrake,6:0.000}");
            sb.AppendLine($"effective      {t.EffectiveSteering,8:0.000}   {t.EffectiveThrottle,8:0.000}   {t.EffectiveBrake,6:0.000}");
            sb.AppendLine($"plugin sent    {t.SentSteering,8:0.000}   {t.SentAforward,8:0.000}   {t.SentAbackward,6:0.000}   buttons 0x{t.SentButtons:X2}");
            sb.AppendLine($"your wheel     {HeadingHold.PlayerWheel(t),8:0.000}   (input minus plugin; used for override detection)");
        }
        sb.AppendLine();
        sb.AppendLine($"MASTER ENABLE: {(enable ? "ON " : "off")}   manual steer {ms:+0.00;-0.00; 0.00}  throttle {mt:0.00}  brake {mb:0.00}   sign {(sign > 0 ? "+" : "-")}");
        sb.AppendLine($"Heading hold: {(hold ? "ON " : "off")}   Kp {Hold.Kp:0.00}  Kd {Hold.Kd:0.00}   error {Hold.LastErrRad * 180 / MathF.PI,5:0.0} deg   wheel moved {Hold.LastWheelDelta,6:+0.000;-0.000} (limit {HeadingHold.OverrideThreshold:0.00})");
        sb.AppendLine();
        sb.AppendLine("Keys: Space enable | arrows steer/throttle | B brake | Z zero | 1/2 blinkers | 3 cruise | 4 ACC | 5 lane assist");
        sb.AppendLine("      T step test | H heading hold | I invert sign | [ ] Kp | ; ' Kd | F5 hold (in game) | F8 kill (in game)");
        sb.AppendLine(new string('-', 88));
        foreach (var line in status.Split('\n')) sb.AppendLine(line);

        int width = Math.Max(20, Console.WindowWidth - 1);
        var lines = sb.ToString().Split('\n');
        Console.SetCursorPosition(0, 0);
        var outSb = new StringBuilder();
        foreach (var l in lines) { var s = l.TrimEnd('\r'); outSb.AppendLine(s.Length > width ? s[..width] : s.PadRight(width)); }
        for (int i = 0; i < 4; i++) outSb.AppendLine(new string(' ', width)); // wipe leftovers
        Console.Write(outSb.ToString());
    }

    private static string Yes(byte b) => b != 0 ? "yes" : "no ";
}

/// <summary>
/// Phase 0 demo controller: keeps the heading the truck had when engaged. This is NOT lane keeping
/// (no map yet), so on a straight road it drifts slowly sideways. It's only meant to prove closed-loop
/// steering through the plugin works.
/// </summary>
internal sealed class HeadingHold
{
    public bool Active;
    public float Kp = 0.30f;   // steering per radian of heading error
    public float Kd = 0.15f;   // steering per rad/s of (filtered) yaw rate
    public const float MaxSteer = 0.12f;
    public const float MaxErrRad = 0.14f;         // ~8 deg: if the error gets this big, something is wrong. Hand back.
    public const float MaxSlewPerSec = 0.25f;     // steering output may change at most this much per second (no twitching)
    public const float YawFilterTau = 0.10f;      // s, low-pass on the yaw rate used for damping
    public const float Backlash = 0.0005f;        // output ignores changes smaller than this (~0.2 deg on a 900 deg wheel)
    // Override: hands-off wheel noise measured in-game = 0.0004, so 0.02 (~9 deg on a 900 deg wheel) is
    // well clear of noise but quick to trigger. It must persist 40 ms so a single odd frame can't trip it.
    public const float OverrideThreshold = 0.02f;
    private const int OverrideTicks = 4;

    private float _target; // unit range heading
    private float _wheelAtEngage;
    private int _overrideCount;
    private float _lastHeading;
    private ulong _lastSimUs;
    private float _yawRateFilt;
    private float _out;
    private double _lastUpdateMs;

    public float TargetDeg => _target * 360f;
    public float LastErrRad { get; private set; }
    public float LastWheelDelta { get; private set; }
    public float LastYawRate => _yawRateFilt;
    public float LastRaw { get; private set; }

    /// <summary>The player's own wheel position: input.steering includes our plugin input, so subtract it.</summary>
    public static float PlayerWheel(in TpTelemetry t) => t.InputSteering - t.SentSteering;

    public void Engage(in TpTelemetry t, double nowMs)
    {
        _target = t.Heading;
        _wheelAtEngage = PlayerWheel(t);
        _overrideCount = 0;
        LastErrRad = 0;
        _lastHeading = t.Heading;
        _lastSimUs = t.PausedSimulationTimeUs;
        _yawRateFilt = t.AngVelY * 2f * MathF.PI;
        _out = 0;
        _lastUpdateMs = nowMs;
        Active = true;
    }

    public bool OverrideDetected(in TpTelemetry t)
    {
        LastWheelDelta = PlayerWheel(t) - _wheelAtEngage;
        _overrideCount = MathF.Abs(LastWheelDelta) > OverrideThreshold ? _overrideCount + 1 : 0;
        return _overrideCount >= OverrideTicks;
    }

    private static float WrapUnit(float a) => a - MathF.Round(a); // to -0.5..0.5

    public float Update(in TpTelemetry t, double nowMs)
    {
        // Yaw rate from the (smooth) heading and the game's own simulation clock, only when a new
        // physics frame arrived. Smoother than the raw angular velocity, which includes chassis wobble.
        if (t.PausedSimulationTimeUs != _lastSimUs)
        {
            float dt = (t.PausedSimulationTimeUs - _lastSimUs) / 1e6f;
            if (dt > 0 && dt < 0.25f)
            {
                float rate = WrapUnit(t.Heading - _lastHeading) * 2f * MathF.PI / dt; // rad/s, CCW positive
                float a = 1f - MathF.Exp(-dt / YawFilterTau);
                _yawRateFilt += (rate - _yawRateFilt) * a;
            }
            _lastHeading = t.Heading;
            _lastSimUs = t.PausedSimulationTimeUs;
        }

        float errRad = WrapUnit(_target - t.Heading) * 2f * MathF.PI;
        LastErrRad = errRad;
        // Scale down at higher speed: the same steering angle turns faster when going faster.
        float speedScale = Math.Clamp(15f / Math.Max(5f, Math.Abs(t.Speed)), 0.4f, 1.5f);
        float raw = Math.Clamp((Kp * errRad - Kd * _yawRateFilt) * speedScale, -MaxSteer, MaxSteer);
        LastRaw = raw;

        // Backlash band: the output only moves once the wanted value is more than Backlash away from
        // it, so sensor noise can't make the wheel dither back and forth.
        float wanted = Math.Clamp(_out, raw - Backlash, raw + Backlash);

        // Slew-rate limit: smooth, human-like wheel motion.
        float dtOut = (float)Math.Clamp((nowMs - _lastUpdateMs) / 1000.0, 0, 0.05);
        _lastUpdateMs = nowMs;
        float maxStep = MaxSlewPerSec * dtOut;
        _out += Math.Clamp(wanted - _out, -maxStep, maxStep);
        return _out;
    }
}

/// <summary>Records every control tick while heading hold is on, saved as CSV when it disengages.</summary>
internal sealed class HoldRecorder
{
    private readonly List<string> _rows = new();
    private double _startMs = -1;

    public void Add(double nowMs, in TpTelemetry t, HeadingHold h, float steerOut)
    {
        if (_startMs < 0) _startMs = nowMs;
        if (_rows.Count > 60_000) return; // ~10 min cap
        _rows.Add(FormattableString.Invariant(
            $"{nowMs - _startMs:0},{t.PausedSimulationTimeUs},{t.Speed:0.00},{h.LastErrRad * 180 / MathF.PI:0.000},{h.LastYawRate * 180 / MathF.PI:0.000},{t.AngVelY * 360:0.000},{h.LastRaw:0.0000},{steerOut:0.0000},{t.SentSteering:0.0000},{t.InputSteering:0.0000},{t.EffectiveSteering:0.0000},{HeadingHold.PlayerWheel(t):0.0000},{h.LastWheelDelta:0.0000}"));
    }

    public string? SaveAndReset(string reason)
    {
        if (_rows.Count == 0) { _startMs = -1; return null; }
        string dir = Path.Combine(AppContext.BaseDirectory, "logs");
        Directory.CreateDirectory(dir);
        string path = Path.Combine(dir, $"hold_{DateTime.Now:yyyyMMdd_HHmmss}.csv");
        using (var w = new StreamWriter(path))
        {
            w.WriteLine($"# disengage reason: {reason}");
            w.WriteLine("t_ms,sim_us,speed_ms,err_deg,yaw_filt_dps,yaw_raw_dps,raw_cmd,out_cmd,plugin_sent,input_steering,effective_steering,player_wheel,wheel_delta");
            foreach (var r in _rows) w.WriteLine(r);
        }
        _rows.Clear();
        _startMs = -1;
        return path;
    }
}

/// <summary>
/// Automatic steering step test: 5 s countdown, then 0 / +A / 0 / -A / 0, and measures the
/// steering sign, latency, and whether the semantical steering shows up in truck.input.steering.
/// </summary>
internal sealed class StepTest
{
    private const float Amp = 0.10f;
    private readonly double _start;
    private readonly List<(double t, float cmd, float input, float eff, float sent, float speed)> _rows = new();
    // timeline (ms after countdown): 0-1000 zero, 1000-3000 +A, 3000-5000 zero, 5000-7000 -A, 7000-8000 zero
    private const double Countdown = 5000, Total = 8000;

    public StepTest(double nowMs) { _start = nowMs; }

    private double Rel(double now) => now - _start - Countdown;

    public float Command(double now)
    {
        double r = Rel(now);
        if (r < 1000) return 0;
        if (r < 3000) return Amp;
        if (r < 5000) return 0;
        if (r < 7000) return -Amp;
        return 0;
    }

    public void Record(double now, in TpTelemetry t, float cmd)
    {
        double r = Rel(now);
        if (r >= 0) _rows.Add((r, cmd, t.InputSteering, t.EffectiveSteering, t.SentSteering, t.Speed));
    }

    public bool Finished(double now) => Rel(now) >= Total;

    public string Analyze()
    {
        string dir = Path.Combine(AppContext.BaseDirectory, "logs");
        Directory.CreateDirectory(dir);
        string stamp = DateTime.Now.ToString("yyyyMMdd_HHmmss");
        string csv = Path.Combine(dir, $"step_test_{stamp}.csv");
        using (var w = new StreamWriter(csv))
        {
            w.WriteLine("t_ms,cmd,input_steering,effective_steering,plugin_sent,speed_ms");
            foreach (var r in _rows) w.WriteLine(FormattableString.Invariant($"{r.t:0},{r.cmd:0.0000},{r.input:0.0000},{r.eff:0.0000},{r.sent:0.0000},{r.speed:0.00}"));
        }

        if (_rows.Count < 100) return $"Step test: too few samples ({_rows.Count}). Was the game running and unpaused? Log: {csv}";

        float Mean(Func<(double t, float cmd, float input, float eff, float sent, float speed), float> f, double from, double to)
        {
            var sel = _rows.Where(r => r.t >= from && r.t < to).Select(f).ToList();
            return sel.Count == 0 ? 0 : sel.Average();
        }

        float baseEff = Mean(r => r.eff, 300, 1000), baseIn = Mean(r => r.input, 300, 1000);
        float plusEff = Mean(r => r.eff, 2200, 3000), minusEff = Mean(r => r.eff, 6200, 7000);
        float plusIn = Mean(r => r.input, 2200, 3000);
        float dPlus = plusEff - baseEff, dMinus = minusEff - baseEff;

        // latency: first sample after the +step where effective moved half way
        double? latency = null;
        foreach (var r in _rows.Where(r => r.t >= 1000 && r.t < 3000))
            if (Math.Abs(r.eff - baseEff) >= Math.Abs(dPlus) * 0.5f && Math.Abs(dPlus) > 0.005f) { latency = r.t - 1000; break; }

        var sb = new StringBuilder();
        sb.AppendLine($"STEP TEST RESULT (command +/-{Amp:0.00})  log: {csv}");
        sb.AppendLine($"  effective steering change: + step {dPlus:+0.000;-0.000}, - step {dMinus:+0.000;-0.000}");
        if (Math.Abs(dPlus) < 0.01f && Math.Abs(dMinus) < 0.01f)
            sb.AppendLine("  => NO EFFECT. The semantical steering input didn't reach the truck. (Is 'Input device active' yes?)");
        else
        {
            bool sameSign = dPlus > 0;
            sb.AppendLine($"  => steering WORKS. Sign: {(sameSign ? "positive command = counterclockwise (left), as expected" : "INVERTED (press I)")}");
            sb.AppendLine($"  => gain: effective/command = {Math.Abs(dPlus) / Amp:0.00}   half-way latency: {(latency.HasValue ? $"{latency:0} ms" : "n/a")}");
        }
        sb.AppendLine($"  truck.input.steering moved by {plusIn - baseIn:+0.000;-0.000} during + step " +
                      $"({(Math.Abs(plusIn - baseIn) > 0.02f ? "plugin input IS included in input.steering" : "plugin input NOT included in input.steering")})");
        return sb.ToString();
    }
}

internal static class Native
{
    public const int VK_F5 = 0x74, VK_F8 = 0x77;
    [DllImport("user32.dll")] private static extern short GetAsyncKeyState(int vKey);
    [DllImport("winmm.dll")] public static extern uint timeBeginPeriod(uint ms);
    [DllImport("winmm.dll")] public static extern uint timeEndPeriod(uint ms);
    public static bool IsDown(int vk) => (GetAsyncKeyState(vk) & 0x8000) != 0;
}
