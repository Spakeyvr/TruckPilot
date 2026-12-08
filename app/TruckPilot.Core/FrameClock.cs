namespace TruckPilot.Core;

/// <summary>Result of one control tick's game-frame and simulation-clock check.</summary>
/// <param name="NewFrame">True when a fresh game frame arrived on this tick.</param>
/// <param name="SimDt">Elapsed game simulation time since the last frame, in seconds (0 on duplicate frames, pause, or hitch).</param>
/// <param name="ControllerDt">Time step for controllers (SimDt on normal new frames, 0 on duplicate frames or hitches).</param>
/// <param name="SpeedDt">Delta for SpeedKeeper acceleration estimation (SimDt on normal new frames, 0 on duplicate frames, NaN on a hitch).</param>
/// <param name="Hitch">True when the simulation clock jumped backward or forward by at least 0.25 s.</param>
public readonly record struct FrameStep(bool NewFrame, float SimDt, float ControllerDt, float SpeedDt, bool Hitch);

/// <summary>
/// Tracks the game's frame counter and simulation clock across 100 Hz control ticks so controllers
/// advance by real elapsed game time on new frames, stay frozen on duplicate frames, and skip hitches.
/// </summary>
public sealed class FrameClock
{
    private const float MaxRawSimDt = 0.25f;
    private ulong _lastFrame;
    private ulong _lastSimUs;
    private bool _hasFrame;
    private bool _hasSimTime;

    public void Reset()
    {
        _lastFrame = 0;
        _lastSimUs = 0;
        _hasFrame = false;
        _hasSimTime = false;
    }

    public FrameStep Step(ulong frameCounter, ulong simTimeUs)
    {
        bool newFrame = !_hasFrame || frameCounter != _lastFrame;
        if (newFrame)
        {
            _lastFrame = frameCounter;
            _hasFrame = true;
        }

        float simDt = 0f;
        bool hitch = false;
        if (!_hasSimTime)
        {
            _lastSimUs = simTimeUs;
            _hasSimTime = true;
        }
        else if (simTimeUs != _lastSimUs)
        {
            if (simTimeUs > _lastSimUs)
            {
                float rawSimDt = (simTimeUs - _lastSimUs) / 1e6f;
                if (rawSimDt < MaxRawSimDt) simDt = rawSimDt;
                else hitch = true;
            }
            else hitch = true;
            _lastSimUs = simTimeUs;
        }

        float controllerDt = newFrame && !hitch ? simDt : 0f;
        float speedDt = hitch ? float.NaN : controllerDt;
        return new FrameStep(newFrame, simDt, controllerDt, speedDt, hitch);
    }
}
