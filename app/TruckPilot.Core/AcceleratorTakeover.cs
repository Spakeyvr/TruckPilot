namespace TruckPilot.Core;

/// <summary>Recognizes a deliberate accelerator press during a controlled stop.</summary>
public sealed class AcceleratorTakeover
{
    public const float PressThreshold = 0.05f;
    private bool _armed;
    private int _samples;
    private double? _heldSince;

    public void Begin(bool alreadyPressed)
    {
        _armed = !alreadyPressed;
        _samples = 0;
        _heldSince = null;
    }

    public bool Update(bool newFrame, double now, float playerThrottle, float margin)
    {
        // Cutting power can leave one frame of our old throttle in the game's input.
        // The 100 Hz loop may read that same frame several times.
        if (!newFrame) return false;
        if (playerThrottle <= PressThreshold + margin) _armed = true;
        if (playerThrottle <= 0.16f + margin)
        {
            _samples = 0;
            _heldSince = null;
            return false;
        }
        if (_armed) return ++_samples >= 3;

        // A pedal already down at the alert needs a continuous hold or a release and new press.
        _heldSince ??= now;
        return now - _heldSince.Value >= 1.5;
    }
}
