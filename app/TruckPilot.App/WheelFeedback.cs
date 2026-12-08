using System.Diagnostics;
using System.Globalization;
using Vortice.DirectInput;

namespace TruckPilot.App;

/// <summary>
/// Turns the physical steering wheel along with the truck, through the wheel's force feedback motor.
///
/// While TruckPilot steers, this pushes the wheel towards the angle that matches the truck's steering, so the
/// wheel in the driver's hands shows what the truck is doing, and holding it back is felt as resistance (and is
/// how the driver takes over).
///
/// Using the motor means taking the wheel over from the game, and the game does not set its own force feedback up
/// again when it gets the wheel back (found 2026-11-25: the wheel was left in its stiff power-on state). So once
/// TruckPilot has used the motor it keeps the wheel until it is closed or F9 is pressed, and while not steering
/// gives it a plain driving feel itself: a centering spring that firms up with speed, plus some damping. Until
/// TruckPilot steers for the first time the wheel is not touched and the game's own force feedback is as always.
///
/// The wheel is read directly (250 times a second) so the push can follow the wheel's real position without
/// the game's delay. Two things are learned from the wheel itself and remembered in
/// %LOCALAPPDATA%\TruckPilot\wheel.txt: how the wheel's position maps to the game's steering value (from
/// watching both while the driver steers), and which way a positive force turns this wheel (from one short,
/// light push the first time).
/// </summary>
internal sealed class WheelFeedback : IDisposable
{
    private const float Stiffness = 17f;        // firm Tesla-like holding detent without underdamped ringing
    private const float Damping = 0.80f;        // critically damped so the wheel never overshoots or oscillates on moves
    private const float Creep = 2.5f;           // gently removes steady static friction without winding up during turns
    private const float MaxForce = 0.50f;       // firm, unmistakable breakaway force (still easy to overpower with one hand)
    private const float ForceRate = 10f;        // smooth torque build-up without harsh kicks on engage or corner entry
    // The driving feel while TruckPilot holds the wheel but is not steering (force per unit of steering value):
    private const float FeelStandstill = 0.25f, FeelAtSpeed = 0.9f, FeelSpeed = 20f, FeelDamping = 0.12f, FeelMaxForce = 0.3f;

    private static string SettingsPath => Path.Combine(Settings.Folder, "wheel.txt");

    private readonly IntPtr _window;
    private readonly Thread _thread;
    private readonly object _gate = new();
    private readonly Stopwatch _clock = Stopwatch.StartNew();
    private volatile bool _quit;

    // what the control loop asks for
    private float _targetWheel;                 // game steering value the wheel should show
    private double _targetAt = -10;
    private bool _wanted;
    private float _speed;                       // the truck's speed, for the driving feel
    private bool _keep;                         // keep holding the wheel (with the driving feel) while not steering
    private bool _hadMotor;                     // the wheel was taken from the game at some point
    private float _feelStrength = 1f;           // from wheel.txt: feel_strength

    // learned: game steering = _slope * wheel position + _offset; positive force moves the wheel by _forceSign
    private double _n, _sx, _sy, _sxx, _sxy, _syy;
    private float _slope, _offset;
    private bool _calibrated;
    private int _forceSign;
    private Guid _savedProductGuid;
    private Guid _productGuid;
    private double _savedAt;

    private enum ProbeStage { Idle, Push1, Pause, Push2 }

    internal readonly record struct WheelState(
        float Position, float Velocity, float Force, float TargetPosition,
        bool Servoing, bool Holding, bool Probing, float Steering, float TargetSteering)
    {
        public float TrackingError => Servoing && !float.IsNaN(Position) && !float.IsNaN(TargetPosition) ? TargetPosition - Position : 0f;
    }

    private readonly object _stateGate = new();
    private WheelState _state = new(float.NaN, 0, 0, float.NaN, false, false, false, float.NaN, float.NaN);
    public WheelState Current { get { lock (_stateGate) return _state; } }

    /// <summary>Wheel position as the device reports it, -1..1 over its whole travel; NaN while no wheel is read.</summary>
    public float Position => Current.Position;
    /// <summary>Smoothed wheel angular velocity (device units per second).</summary>
    public float Velocity => Current.Velocity;
    /// <summary>Force being applied, -1..1 of the wheel's maximum, positive = towards higher positions.</summary>
    public float Force => Current.Force;
    /// <summary>Wheel position the motor is steering towards (device units); NaN when it is not.</summary>
    public float TargetPosition => Current.TargetPosition;
    /// <summary>TargetPosition - Position while servoing (device units: ~0.01 = 4.5 deg on a 900 deg wheel); 0 when not servoing.</summary>
    public float TrackingError => Current.TrackingError;
    /// <summary>True while the motor is actively holding the wheel at the truck's steering.</summary>
    public bool Servoing => Current.Servoing;
    /// <summary>True while TruckPilot holds the wheel (steering it or giving it the driving feel).</summary>
    public bool Holding => Current.Holding;
    public string Status { get; private set; } = "looking for a force feedback wheel";
    /// <summary>True during the one short push that finds out which way the motor turns the wheel.</summary>
    public bool Probing => Current.Probing;
    /// <summary>The wheel's position as the steering value the game makes of it (as learned); NaN while unknown.</summary>
    public float Steering => Current.Steering;
    /// <summary>The motor's ramped steering target in game-steering units; NaN when not servoing or uncalibrated.</summary>
    public float TargetSteering => Current.TargetSteering;
    /// <summary>Switch for the driver: off = never touch the wheel's motor.</summary>
    public bool Enabled { get => _enabled; set => _enabled = value; }
    private volatile bool _enabled = true;
    private volatile string? _fault;

    /// <summary>Stops using the motor until TruckPilot is restarted, with the reason shown as status.</summary>
    public void Fault(string why) => _fault = why;
    /// <summary>Forgets the learned motor direction so the motor releases immediately and repeats the direction test on next engage.</summary>
    public void ResetDirection() { lock (_gate) _forceSign = 0; }
    public string DeviceName { get; private set; } = "";
    private volatile bool[] _buttons = [];
    /// <summary>Whether a button on the wheel is held right now (false while the wheel is not being read).</summary>
    public bool Button(int index) { var b = _buttons; return index >= 0 && index < b.Length && b[index]; }
    /// <summary>The first button held right now, or -1.</summary>
    public int AnyButton() { var b = _buttons; return Array.IndexOf(b, true); }

    public WheelFeedback(IntPtr window)
    {
        _window = window;
        Load();
        _thread = new Thread(Loop) { IsBackground = true, Name = "wheel" };
        _thread.Start();
    }

    /// <summary>
    /// Tells it what the game currently reads from the wheel (the driver's steering value), while TruckPilot is
    /// not steering. From many such pairs it learns how wheel position and steering value relate.
    /// </summary>
    public void Observe(float gameWheel)
    {
        float x = Position;
        if (float.IsNaN(x)) return;
        lock (_gate)
        {
            const double keep = 0.9995;                     // adapts over ~14 s at 100 Hz if sensitivity or lock angle changes
            _n = _n * keep + 1; _sx = _sx * keep + x; _sy = _sy * keep + gameWheel; _sxx = _sxx * keep + (double)x * x; _sxy = _sxy * keep + (double)x * gameWheel; _syy = _syy * keep + (double)gameWheel * gameWheel;
            if (_n < 300) return;
            double meanX = _sx / _n, meanY = _sy / _n, variance = _sxx / _n - meanX * meanX;
            if (variance < 1e-4) return;                    // the wheel has to have moved (about +-5 degrees) to tell anything
            double covariance = _sxy / _n - meanX * meanY, varianceY = _syy / _n - meanY * meanY;
            double slope = covariance / variance;
            if (Math.Abs(slope) is < 0.2 or > 5) return;
            if (covariance * covariance < 0.9 * variance * varianceY) return;      // the two have to move together: otherwise this is not the steering axis
            _slope = (float)slope; _offset = (float)(meanY - slope * meanX); _calibrated = true;
            if (_clock.Elapsed.TotalSeconds - _savedAt > 30) { _savedAt = _clock.Elapsed.TotalSeconds; Save(); }
        }
    }

    /// <summary>
    /// Called every control tick: the steering value the wheel should show while TruckPilot steers, or null when it
    /// does not (then a wheel already held keeps the driving feel for the given speed).
    /// </summary>
    public void Drive(float? gameWheelTarget, float speed)
    {
        lock (_gate)
        {
            _wanted = gameWheelTarget.HasValue;
            if (gameWheelTarget is float w) _targetWheel = w;
            _targetAt = _clock.Elapsed.TotalSeconds;
            _speed = MathF.Abs(speed);
            _keep = true;
        }
    }

    /// <summary>Gives the wheel back to the game (no game, TruckPilot closing).</summary>
    public void Release() { lock (_gate) { _wanted = false; _keep = false; } }

    /// <summary>
    /// Synchronously releases the force feedback motor before the window closes so the wheel's actuators are cleanly
    /// cleared and the game is never blocked by Exclusive priority when focus returns to it.
    /// </summary>
    public void ReleaseNow(int timeoutMs = 300)
    {
        Release();
        var deadline = Environment.TickCount64 + timeoutMs;
        while (Holding && Environment.TickCount64 < deadline) Thread.Sleep(4);
    }

    private void Loop()
    {
        IDirectInput8? input = null;
        IDirectInputDevice8? reader = null, motor = null;
        IDirectInputEffect? effect = null;
        EffectParameters? parameters = null;
        var cf = new ConstantForce();
        var state = new JoystickState();
        bool[]? buttonsA = null, buttonsB = null;
        bool useButtonsA = true;
        double nextSearch = 0, motorRetryAt = 0, probeStart = -1, probeRetryAt = 0, last = _clock.Elapsed.TotalSeconds, servoStart = -1;
        float probeFrom = 0, probePauseFrom = 0, probeMove1 = 0, lastX = float.NaN, velocity = 0, creep = 0, force = 0, servoTarget = float.NaN;
        float axisMin = 0f, axisSpan = 65535f;
        int probeDir = 1;
        var probeStage = ProbeStage.Idle;
        bool servoing = false;
        float targetPos = float.NaN;
        Guid deviceId = default;

        void Publish(float pos, float vel, float f, float tgt, bool srv, bool hld, bool prb, bool cal, float slp, float off)
        {
            float st = cal && !float.IsNaN(pos) ? slp * pos + off : float.NaN;
            float tst = cal && srv && !float.IsNaN(tgt) ? slp * tgt + off : float.NaN;
            lock (_stateGate) _state = new WheelState(pos, vel, f, tgt, srv, hld, prb, st, tst);
        }

        void ReleaseMotor()
        {
            try
            {
                if (effect != null && parameters != null)
                {
                    cf.Magnitude = 0;
                    parameters.Parameters = cf;
                    effect.SetParameters(parameters, EffectParameterFlags.TypeSpecificParameters | EffectParameterFlags.NoRestart);
                }
            }
            catch (Exception) { }
            try { effect?.Stop(); } catch (Exception) { }
            try { effect?.Unload(); } catch (Exception) { }
            try { effect?.Dispose(); } catch (Exception) { }
            try { motor?.SendForceFeedbackCommand(ForceFeedbackCommand.StopAll); } catch (Exception) { }
            try { motor?.SendForceFeedbackCommand(ForceFeedbackCommand.SetActuatorsOff); } catch (Exception) { }
            try { motor?.Unacquire(); } catch (Exception) { }
            try { if (motor != null) motor.Properties.AutoCenter = false; } catch (Exception) { }
            try { motor?.Dispose(); } catch (Exception) { }
            effect = null; motor = null; parameters = null;
            force = 0; creep = 0; servoing = false; targetPos = float.NaN; probeStart = -1; probeStage = ProbeStage.Idle; probeMove1 = 0; servoStart = -1; servoTarget = float.NaN;
            bool cal; float slp, off;
            lock (_gate) { cal = _calibrated; slp = _slope; off = _offset; }
            Publish(lastX, velocity, 0, float.NaN, false, false, false, cal, slp, off);
        }

        void SendMagnitude(int magnitude)
        {
            cf.Magnitude = Math.Clamp(magnitude, -10000, 10000);
            parameters!.Parameters = cf;
            effect!.SetParameters(parameters, EffectParameterFlags.TypeSpecificParameters | EffectParameterFlags.NoRestart);
        }

        void SetForce(float wanted, float dt, float limit = MaxForce)
        {
            if (!float.IsFinite(wanted)) wanted = 0f;
            if (!float.IsFinite(limit) || limit < 0f) limit = MaxForce;
            int sign;
            lock (_gate) sign = _forceSign;
            if (sign == 0)
            {
                force = 0f;
                SendMagnitude(0);
                return;
            }
            force += Math.Clamp(Math.Clamp(wanted, -limit, limit) - force, -ForceRate * dt, ForceRate * dt);
            if (!float.IsFinite(force)) force = 0f;
            // Scale only the hardware magnitude; published Force stays unscaled for Autopilot's takeover/nag checks.
            float strength = Math.Clamp(Settings.Current.WheelMotorStrength, 0.1f, 1.0f);
            SendMagnitude((int)(force * sign * strength * 10000));
        }

        while (!_quit)
        {
            Thread.Sleep(4);
            double now = _clock.Elapsed.TotalSeconds;
            float dt = (float)Math.Clamp(now - last, 0.001, 0.05);
            last = now;
            try
            {
                if (reader == null)
                {
                    if (now < nextSearch) continue;
                    nextSearch = now + 3;
                    input ??= DInput.DirectInput8Create();
                    var ffbDevices = input.GetDevices(DeviceClass.GameControl, DeviceEnumerationFlags.ForceFeedback);
                    // Only accept dedicated steering wheels (DeviceType.Driving, or known wheel names); never fall back to gamepads.
                    static bool LooksLikeWheel(DeviceInstance d) =>
                        d.Type == DeviceType.Driving
                        || d.ProductName.Contains("wheel", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("steering", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("driving force", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("dfgt", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g25", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g27", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g29", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g920", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g923", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("thrustmaster", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t128", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t150", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t248", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t300", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t500", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t818", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("tx racing", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("ts-pc", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("ts-xw", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t-gt", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("fanatec", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("csl dd", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("clubsport", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("podium", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("moza", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("simucube", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("simagic", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("asetek", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("cammus", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("vrs directforce", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("accuforce", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("hori", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("pxn", StringComparison.OrdinalIgnoreCase);
                    var found = ffbDevices.FirstOrDefault(d => d.Type == DeviceType.Driving)
                             ?? ffbDevices.FirstOrDefault(LooksLikeWheel);
                    if (found == null) { Status = "no force feedback wheel found"; continue; }
                    deviceId = found.InstanceGuid; DeviceName = found.ProductName;
                    var prodGuid = found.ProductGuid;
                    lock (_gate)
                    {
                        bool savedMismatch = _savedProductGuid != Guid.Empty && _savedProductGuid != prodGuid;
                        bool sessionSwitch = _productGuid != Guid.Empty && _productGuid != prodGuid;
                        if (savedMismatch || sessionSwitch)
                        {
                            _calibrated = false;
                            _slope = _offset = 0f;
                            _n = _sx = _sy = _sxx = _sxy = _syy = 0;
                            _forceSign = 0;
                        }
                        _productGuid = prodGuid;
                        if (_savedProductGuid == Guid.Empty || savedMismatch) _savedProductGuid = prodGuid;
                    }
                    reader = input.CreateDevice(deviceId);
                    reader.SetDataFormat<RawJoystickState>();
                    reader.SetCooperativeLevel(_window, CooperativeLevel.NonExclusive | CooperativeLevel.Background);
                    try { reader.Properties.Range = new InputRange(0, 65535); } catch (Exception) { }
                    axisMin = 0f; axisSpan = 65535f;
                    try
                    {
                        var r = reader.GetObjectPropertiesByName("X").Range;
                        if (r.Maximum > r.Minimum) { axisMin = r.Minimum; axisSpan = r.Maximum - r.Minimum; }
                    }
                    catch (Exception) { }
                    reader.Acquire().CheckError();
                    Status = $"{DeviceName}: reading";
                }
                reader.Poll();
                reader.GetCurrentJoystickState(ref state);
                var srcButtons = state.Buttons;
                if (buttonsA == null || buttonsA.Length != srcButtons.Length)
                {
                    buttonsA = new bool[srcButtons.Length];
                    buttonsB = new bool[srcButtons.Length];
                }
                var dstButtons = useButtonsA ? buttonsA : buttonsB!;
                useButtonsA = !useButtonsA;
                Array.Copy(srcButtons, dstButtons, srcButtons.Length);
                _buttons = dstButtons;
                float x = Math.Clamp((state.X - axisMin) / axisSpan * 2f - 1f, -1f, 1f);
                if (!float.IsNaN(lastX)) velocity += ((x - lastX) / dt - velocity) * (1 - MathF.Exp(-dt / 0.02f));
                lastX = x;

                bool wanted, calibrated, keep; float targetWheel, slope, offset, speed;
                lock (_gate)
                {
                    bool allowed = _enabled && _fault == null;
                    wanted = _wanted && now - _targetAt < 0.2 && allowed;
                    keep = _keep && now - _targetAt < 0.5 && allowed && _forceSign != 0;
                    calibrated = _calibrated; targetWheel = _targetWheel; slope = _slope; offset = _offset; speed = _speed;
                }
                if (!calibrated || (!wanted && !(keep && motor != null)))
                {
                    if (motor != null) ReleaseMotor();
                    else Publish(x, velocity, 0, float.NaN, false, false, false, calibrated, slope, offset);
                    string back = _hadMotor ? " (if the wheel feels stiff now: move the game's force feedback strength slider once, or restart the game)" : "";
                    Status = _fault is string fault ? $"{DeviceName}: motor off, {fault}{back}" : !_enabled ? $"{DeviceName}: motor off{back}" : calibrated ? $"{DeviceName}: ready{back}" : $"{DeviceName}: learning the wheel (steer a little while driving yourself)";
                    continue;
                }

                if (motor == null)
                {
                    if (now < motorRetryAt)
                    {
                        Publish(x, velocity, 0, float.NaN, false, false, false, calibrated, slope, offset);
                        continue;
                    }
                    try
                    {
                        motor = input!.CreateDevice(deviceId);
                        motor.SetDataFormat<RawJoystickState>();
                        motor.SetCooperativeLevel(_window, CooperativeLevel.Exclusive | CooperativeLevel.Background);
                        try { motor.Properties.AutoCenter = false; } catch (Exception) { }      // the wheel's own centering spring would fight the motor
                        motor.Acquire().CheckError();
                        try { motor.SendForceFeedbackCommand(ForceFeedbackCommand.SetActuatorsOn); } catch (Exception) { }
                        cf.Magnitude = 0;
                        parameters = new EffectParameters
                        {
                            Flags = EffectFlags.Cartesian | EffectFlags.ObjectOffsets, Duration = -1, Gain = 10000, SamplePeriod = 0, StartDelay = 0,
                            TriggerButton = -1, TriggerRepeatInterval = 0, Axes = [0], Directions = [1], Parameters = cf,
                        };
                        effect = motor.CreateEffect(EffectGuid.ConstantForce, parameters);
                        effect.Start(1, EffectPlayFlags.None).CheckError();
                        _hadMotor = true;
                        force = 0; creep = 0;
                    }
                    catch (Exception ex)
                    {
                        // Keep the non-exclusive reader alive so wheel position and button bindings continue working.
                        ReleaseMotor();
                        motorRetryAt = now + 5;
                        Status = $"{DeviceName}: motor unavailable ({ex.Message})";
                        Publish(x, velocity, 0, float.NaN, false, false, false, calibrated, slope, offset);
                        continue;
                    }
                }
                if (!wanted)
                {
                    probeStage = ProbeStage.Idle; probeStart = -1; probeMove1 = 0;
                    int signNow;
                    lock (_gate) signNow = _forceSign;
                    if (signNow == 0) { ReleaseMotor(); continue; }
                    // Driving feel: a spring towards the center that firms up with speed, and some damping.
                    float center = Math.Clamp(-offset / slope, -1, 1);
                    float stiffness = (FeelStandstill + (FeelAtSpeed - FeelStandstill) * Math.Clamp(speed / FeelSpeed, 0, 1)) * MathF.Abs(slope) * _feelStrength;
                    SetForce(stiffness * (center - x) - FeelDamping * _feelStrength * velocity, dt, FeelMaxForce * _feelStrength);
                    creep = 0; servoing = false; targetPos = float.NaN; servoStart = -1; servoTarget = float.NaN;
                    Publish(x, velocity, force, float.NaN, false, true, false, calibrated, slope, offset);
                    Status = $"{DeviceName}: TruckPilot's wheel feel ({KeyNames.Describe(Settings.Current.KeyFor(BindAction.WheelMotor))} gives the wheel back to the game)";
                    continue;
                }

                int forceSign;
                lock (_gate) forceSign = _forceSign;
                if (forceSign == 0)
                {
                    // Two-way direction test: wait until nearly still, push one way (0.15 s), pause (0.15 s), push the
                    // opposite way (0.15 s). Accept only if both pushes clearly moved the wheel in opposite directions,
                    // and abort immediately if movement is much larger than a light push (e.g. driver turning the wheel).
                    const float StillVelocity = 0.04f;
                    const float ProbePushForce = 0.15f;
                    const double ProbePushSeconds = 0.15;
                    const double ProbePauseSeconds = 0.15;
                    const float MinProbeMove = 0.004f;
                    const float MaxProbeMove = 0.12f;

                    void AbortProbe()
                    {
                        force = 0f;
                        SendMagnitude(0);
                        probeStage = ProbeStage.Idle;
                        probeStart = -1;
                        probeMove1 = 0f;
                        probeRetryAt = now + 15;
                        Publish(x, velocity, 0, float.NaN, false, true, false, calibrated, slope, offset);
                        Status = $"{DeviceName}: could not tell the motor's direction yet (wheel held still)";
                    }

                    if (now < probeRetryAt)
                    {
                        force = 0f;
                        SendMagnitude(0);
                        probeStage = ProbeStage.Idle;
                        Publish(x, velocity, 0, float.NaN, false, true, false, calibrated, slope, offset);
                        Status = $"{DeviceName}: could not tell the motor's direction yet (wheel held still)";
                        continue;
                    }

                    if (probeStage == ProbeStage.Idle)
                    {
                        force = 0f;
                        SendMagnitude(0);
                        if (MathF.Abs(velocity) >= StillVelocity)
                        {
                            Publish(x, velocity, 0, float.NaN, false, true, false, calibrated, slope, offset);
                            Status = $"{DeviceName}: waiting for the wheel to be still";
                            continue;
                        }
                        probeDir = x > 0.4f ? -1 : 1;
                        probeFrom = x;
                        probeMove1 = 0f;
                        probeStart = now;
                        probeStage = ProbeStage.Push1;
                    }

                    float strength = Math.Clamp(Settings.Current.WheelMotorStrength, 0.1f, 1.0f);
                    if (probeStage == ProbeStage.Push1)
                    {
                        float moved1 = x - probeFrom;
                        if (MathF.Abs(moved1) > MaxProbeMove) { AbortProbe(); continue; }
                        if (now - probeStart < ProbePushSeconds)
                        {
                            force = ProbePushForce * probeDir;
                            SendMagnitude((int)(force * strength * 10000));
                            Publish(x, velocity, force, float.NaN, false, true, true, calibrated, slope, offset);
                            Status = $"{DeviceName}: finding the motor's direction";
                            continue;
                        }
                        force = 0f;
                        SendMagnitude(0);
                        if (MathF.Abs(moved1) < MinProbeMove) { AbortProbe(); continue; }
                        probeMove1 = moved1;
                        probePauseFrom = x;
                        probeStart = now;
                        probeStage = ProbeStage.Pause;
                        Publish(x, velocity, 0, float.NaN, false, true, true, calibrated, slope, offset);
                        continue;
                    }

                    if (probeStage == ProbeStage.Pause)
                    {
                        force = 0f;
                        SendMagnitude(0);
                        if (MathF.Abs(x - probePauseFrom) > MaxProbeMove) { AbortProbe(); continue; }
                        if (now - probeStart < ProbePauseSeconds)
                        {
                            Publish(x, velocity, 0, float.NaN, false, true, true, calibrated, slope, offset);
                            Status = $"{DeviceName}: finding the motor's direction";
                            continue;
                        }
                        probeFrom = x;
                        probeStart = now;
                        probeStage = ProbeStage.Push2;
                    }

                    if (probeStage == ProbeStage.Push2)
                    {
                        float moved2 = x - probeFrom;
                        if (MathF.Abs(moved2) > MaxProbeMove) { AbortProbe(); continue; }
                        if (now - probeStart < ProbePushSeconds)
                        {
                            force = -ProbePushForce * probeDir;
                            SendMagnitude((int)(force * strength * 10000));
                            Publish(x, velocity, force, float.NaN, false, true, true, calibrated, slope, offset);
                            Status = $"{DeviceName}: finding the motor's direction";
                            continue;
                        }
                        force = 0f;
                        SendMagnitude(0);
                        probeStage = ProbeStage.Idle;
                        probeStart = -1;
                        int sign1 = MathF.Sign(probeMove1 * probeDir);
                        int sign2 = MathF.Sign(moved2 * -probeDir);
                        if (MathF.Abs(probeMove1) >= MinProbeMove && MathF.Abs(moved2) >= MinProbeMove && sign1 != 0 && sign1 == sign2)
                            lock (_gate) _forceSign = sign1;
                        else
                            probeRetryAt = now + 15;
                        Publish(x, velocity, 0, float.NaN, false, true, false, calibrated, slope, offset);
                        continue;
                    }
                }

                float rawTarget = Math.Clamp((targetWheel - offset) / slope, -1, 1);
                if (!servoing || float.IsNaN(servoTarget))
                {
                    // Start smoothly from the wheel's actual physical position so engaging never kicks or rings the wheel.
                    servoTarget = x;
                    servoStart = now;
                    creep = 0;
                }
                float ramp = Math.Clamp((float)(now - servoStart) / 0.8f, 0f, 1f);
                float maxTargetSpeed = (0.14f + 0.46f * ramp) * dt;
                float blended = servoTarget + (rawTarget - servoTarget) * (1f - MathF.Exp(-dt / 0.025f));
                servoTarget += Math.Clamp(blended - servoTarget, -maxTargetSpeed, maxTargetSpeed);

                float error = servoTarget - x;
                creep = Math.Clamp(creep + Creep * error * dt, -0.22f, 0.22f);
                // Gently cap max force during the first 0.5 s of engage so initial pickup feels calm, then open to full detent.
                float forceCap = 0.24f + (MaxForce - 0.24f) * Math.Clamp((float)(now - servoStart) / 0.5f, 0f, 1f);
                SetForce(Stiffness * error + creep - Damping * velocity, dt, forceCap);
                targetPos = servoTarget;
                servoing = true;
                Publish(x, velocity, force, targetPos, true, true, false, calibrated, slope, offset);
                Status = $"{DeviceName}: turning the wheel";
            }
            catch (Exception e)
            {
                // unplugged, taken by another program, or refused: drop everything and look again in a few seconds
                Status = $"wheel: {e.Message}";
                ReleaseMotor();
                try { reader?.Unacquire(); reader?.Dispose(); } catch (Exception) { }
                reader = null; velocity = 0; lastX = float.NaN; _buttons = [];
                Publish(float.NaN, 0, 0, float.NaN, false, false, false, false, 0, 0);
                nextSearch = now + 3;
            }
        }
        ReleaseMotor();
        try { reader?.Unacquire(); reader?.Dispose(); input?.Dispose(); } catch (Exception) { }
    }

    private void Load()
    {
        try
        {
            foreach (string line in File.ReadAllLines(SettingsPath))
            {
                string[] p = line.Split('=', 2);
                if (p.Length != 2) continue;
                if (p[0] == "slope") _slope = float.Parse(p[1], CultureInfo.InvariantCulture);
                else if (p[0] == "offset") _offset = float.Parse(p[1], CultureInfo.InvariantCulture);
                // Intentionally ignore any saved force_sign: motor direction is always re-tested on the first engage after startup.
                else if (p[0] == "feel_strength") _feelStrength = Math.Clamp(float.Parse(p[1], CultureInfo.InvariantCulture), 0.2f, 2.5f);
                else if (p[0] == "product_guid" && Guid.TryParse(p[1], out var guid)) _savedProductGuid = guid;
            }
            _calibrated = MathF.Abs(_slope) is >= 0.2f and <= 5f;
        }
        catch (Exception e) when (e is IOException or FormatException or UnauthorizedAccessException) { }
    }

    private void Save()
    {
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(SettingsPath)!);
            var lines = new List<string>
            {
                "# Learned by TruckPilot from the steering wheel. Delete this file to learn again. feel_strength (0.2 - 2.5) sets how firm the wheel feels while TruckPilot holds it but is not steering.",
            };
            if (_productGuid != Guid.Empty) lines.Add($"product_guid={_productGuid}");
            lines.Add(string.Create(CultureInfo.InvariantCulture, $"slope={_slope:0.00000}"));
            lines.Add(string.Create(CultureInfo.InvariantCulture, $"offset={_offset:0.00000}"));
            lines.Add(string.Create(CultureInfo.InvariantCulture, $"feel_strength={_feelStrength:0.00}"));
            File.WriteAllLines(SettingsPath, lines);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { }
    }

    public void Dispose()
    {
        _quit = true;
        _thread.Join(500);
    }
}
