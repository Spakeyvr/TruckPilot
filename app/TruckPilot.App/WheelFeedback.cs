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

    private static string SettingsPath => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "TruckPilot", "wheel.txt");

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
    private double _savedAt;

    /// <summary>Wheel position as the device reports it, -1..1 over its whole travel; NaN while no wheel is read.</summary>
    public float Position { get; private set; } = float.NaN;
    /// <summary>Smoothed wheel angular velocity (device units per second).</summary>
    public float Velocity { get; private set; }
    /// <summary>Force being applied, -1..1 of the wheel's maximum, positive = towards higher positions.</summary>
    public float Force { get; private set; }
    /// <summary>Wheel position the motor is steering towards (device units); NaN when it is not.</summary>
    public float TargetPosition { get; private set; } = float.NaN;
    /// <summary>TargetPosition - Position while servoing (device units: ~0.01 = 4.5 deg on a 900 deg wheel); 0 when not servoing.</summary>
    public float TrackingError => Servoing && !float.IsNaN(Position) && !float.IsNaN(TargetPosition) ? TargetPosition - Position : 0f;
    /// <summary>True while the motor is actively holding the wheel at the truck's steering.</summary>
    public bool Servoing { get; private set; }
    /// <summary>True while TruckPilot holds the wheel (steering it or giving it the driving feel).</summary>
    public bool Holding { get; private set; }
    public string Status { get; private set; } = "looking for a force feedback wheel";
    /// <summary>True during the one short push that finds out which way the motor turns the wheel.</summary>
    public bool Probing { get; private set; }
    /// <summary>The wheel's position as the steering value the game makes of it (as learned); NaN while unknown.</summary>
    public float Steering => _calibrated && !float.IsNaN(Position) ? _slope * Position + _offset : float.NaN;
    /// <summary>Switch for the driver: off = never touch the wheel's motor.</summary>
    public bool Enabled { get => _enabled; set => _enabled = value; }
    private volatile bool _enabled = true;
    private volatile string? _fault;

    /// <summary>Stops using the motor until TruckPilot is restarted, with the reason shown as status.</summary>
    public void Fault(string why) => _fault = why;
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
        var state = new JoystickState();
        double nextSearch = 0, probeStart = -1, probeRetryAt = 0, last = _clock.Elapsed.TotalSeconds, servoStart = -1;
        float probeFrom = 0, lastX = float.NaN, velocity = 0, creep = 0, force = 0, servoTarget = float.NaN;
        Guid deviceId = default;

        void ReleaseMotor()
        {
            try
            {
                if (effect != null && parameters != null)
                {
                    parameters.Parameters = new ConstantForce { Magnitude = 0 };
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
            force = 0; creep = 0; Force = 0; Servoing = false; Probing = false; Holding = false; TargetPosition = float.NaN; probeStart = -1; servoStart = -1; servoTarget = float.NaN;
        }

        void SetForce(float wanted, float dt, float limit = MaxForce)
        {
            force += Math.Clamp(Math.Clamp(wanted, -limit, limit) - force, -ForceRate * dt, ForceRate * dt);
            parameters!.Parameters = new ConstantForce { Magnitude = (int)(force * _forceSignOrOne * 10000) };
            effect!.SetParameters(parameters, EffectParameterFlags.TypeSpecificParameters | EffectParameterFlags.NoRestart);
            Force = force;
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
                    // Prefer dedicated steering wheels (DeviceType.Driving, or known wheel names) over rumble gamepads.
                    static bool LooksLikeWheel(DeviceInstance d) =>
                        d.Type == DeviceType.Driving
                        || d.ProductName.Contains("wheel", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g29", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g920", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("g923", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t300", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t150", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("t248", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("fanatec", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("moza", StringComparison.OrdinalIgnoreCase)
                        || d.ProductName.Contains("simucube", StringComparison.OrdinalIgnoreCase);
                    var found = ffbDevices.FirstOrDefault(d => d.Type == DeviceType.Driving)
                             ?? ffbDevices.FirstOrDefault(LooksLikeWheel)
                             ?? ffbDevices.FirstOrDefault();
                    if (found == null) { Status = "no force feedback wheel found"; continue; }
                    deviceId = found.InstanceGuid; DeviceName = found.ProductName;
                    reader = input.CreateDevice(deviceId);
                    reader.SetDataFormat<RawJoystickState>();
                    reader.SetCooperativeLevel(_window, CooperativeLevel.NonExclusive | CooperativeLevel.Background);
                    reader.Acquire().CheckError();
                    Status = $"{DeviceName}: reading";
                }
                reader.Poll();
                reader.GetCurrentJoystickState(ref state);
                _buttons = (bool[])state.Buttons.Clone();
                float x = (state.X - 32767.5f) / 32767.5f;
                if (!float.IsNaN(lastX)) velocity += ((x - lastX) / dt - velocity) * (1 - MathF.Exp(-dt / 0.02f));
                lastX = x;
                Position = x;
                Velocity = velocity;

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
                    string back = _hadMotor ? " (if the wheel feels stiff now: move the game's force feedback strength slider once, or restart the game)" : "";
                    Status = _fault is string fault ? $"{DeviceName}: motor off, {fault}{back}" : !_enabled ? $"{DeviceName}: motor off{back}" : calibrated ? $"{DeviceName}: ready{back}" : $"{DeviceName}: learning the wheel (steer a little while driving yourself)";
                    continue;
                }

                if (motor == null)
                {
                    motor = input!.CreateDevice(deviceId);
                    motor.SetDataFormat<RawJoystickState>();
                    motor.SetCooperativeLevel(_window, CooperativeLevel.Exclusive | CooperativeLevel.Background);
                    try { motor.Properties.AutoCenter = false; } catch (Exception) { }      // the wheel's own centering spring would fight the motor
                    motor.Acquire().CheckError();
                    try { motor.SendForceFeedbackCommand(ForceFeedbackCommand.SetActuatorsOn); } catch (Exception) { }
                    _hadMotor = true;
                    parameters = new EffectParameters
                    {
                        Flags = EffectFlags.Cartesian | EffectFlags.ObjectOffsets, Duration = -1, Gain = 10000, SamplePeriod = 0, StartDelay = 0,
                        TriggerButton = -1, TriggerRepeatInterval = 0, Axes = [0], Directions = [1], Parameters = new ConstantForce { Magnitude = 0 },
                    };
                    effect = motor.CreateEffect(EffectGuid.ConstantForce, parameters);
                    effect.Start(1, EffectPlayFlags.None).CheckError();
                    force = 0; creep = 0;
                }
                Holding = true;

                if (!wanted)
                {
                    // Driving feel: a spring towards the center that firms up with speed, and some damping.
                    float center = Math.Clamp(-offset / slope, -1, 1);
                    float stiffness = (FeelStandstill + (FeelAtSpeed - FeelStandstill) * Math.Clamp(speed / FeelSpeed, 0, 1)) * MathF.Abs(slope) * _feelStrength;
                    SetForce(stiffness * (center - x) - FeelDamping * _feelStrength * velocity, dt, FeelMaxForce * _feelStrength);
                    creep = 0; Servoing = false; TargetPosition = float.NaN; servoStart = -1; servoTarget = float.NaN;
                    Status = $"{DeviceName}: TruckPilot's wheel feel (F9 gives the wheel back to the game)";
                    continue;
                }

                if (_forceSign == 0)
                {
                    // Which way does a positive force turn this wheel? One light push for 0.15 s, then look.
                    if (now < probeRetryAt) { Probing = false; SetForce(0, dt); Status = $"{DeviceName}: could not tell the motor's direction yet (wheel held still)"; continue; }
                    if (probeStart < 0) { probeStart = now; probeFrom = x; }
                    Probing = true;
                    if (now - probeStart < 0.15) { force = 0.15f; parameters!.Parameters = new ConstantForce { Magnitude = 1500 }; effect!.SetParameters(parameters, EffectParameterFlags.TypeSpecificParameters | EffectParameterFlags.NoRestart); Force = force; Status = $"{DeviceName}: finding the motor's direction"; continue; }
                    float moved = x - probeFrom;
                    force = 0; SetForce(0, dt);
                    probeStart = -1; Probing = false;
                    if (MathF.Abs(moved) > 0.002f) { lock (_gate) { _forceSign = moved > 0 ? 1 : -1; Save(); } }
                    else probeRetryAt = now + 15;
                    continue;
                }

                float rawTarget = Math.Clamp((targetWheel - offset) / slope, -1, 1);
                if (!Servoing || float.IsNaN(servoTarget))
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
                TargetPosition = servoTarget;
                Servoing = true;
                Status = $"{DeviceName}: turning the wheel";
            }
            catch (Exception e)
            {
                // unplugged, taken by another program, or refused: drop everything and look again in a few seconds
                Status = $"wheel: {e.Message}";
                ReleaseMotor();
                try { reader?.Unacquire(); reader?.Dispose(); } catch (Exception) { }
                reader = null; Position = float.NaN; Velocity = 0; lastX = float.NaN;
                nextSearch = now + 3;
            }
        }
        ReleaseMotor();
        try { reader?.Unacquire(); reader?.Dispose(); input?.Dispose(); } catch (Exception) { }
    }

    private int _forceSignOrOne => _forceSign == 0 ? 1 : _forceSign;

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
                else if (p[0] == "force_sign") _forceSign = Math.Sign(int.Parse(p[1], CultureInfo.InvariantCulture));
                else if (p[0] == "feel_strength") _feelStrength = Math.Clamp(float.Parse(p[1], CultureInfo.InvariantCulture), 0.2f, 2.5f);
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
            File.WriteAllLines(SettingsPath,
            [
                "# Learned by TruckPilot from the steering wheel. Delete this file to learn again. feel_strength (0.2 - 2.5) sets how firm the wheel feels while TruckPilot holds it but is not steering.",
                string.Create(CultureInfo.InvariantCulture, $"slope={_slope:0.00000}"),
                string.Create(CultureInfo.InvariantCulture, $"offset={_offset:0.00000}"),
                $"force_sign={_forceSign}",
                string.Create(CultureInfo.InvariantCulture, $"feel_strength={_feelStrength:0.00}"),
            ]);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { }
    }

    public void Dispose()
    {
        _quit = true;
        _thread.Join(500);
    }
}
