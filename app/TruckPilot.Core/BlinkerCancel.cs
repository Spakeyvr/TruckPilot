namespace TruckPilot.Core;

/// <summary>Switches off a blinker with a separate press of its toggle key.</summary>
public sealed class BlinkerCancel
{
    private int _direction;
    private ulong _releaseFrame;
    private double _pressUntil;
    public bool Pending => _direction != 0;
    public bool CanSignalAgain(double now) => !Pending && now > _pressUntil + 0.4;

    public void Reset()
    {
        _direction = 0;
        _pressUntil = 0;
    }

    public void Request(int direction, ulong frame)
    {
        _direction = direction;
        _releaseFrame = frame;
        _pressUntil = 0;
    }

    public int Update(double now, ulong frame, int signal, bool keyDown)
    {
        if (!Pending) return 0;
        if (signal == _direction)
        {
            // Wait for the game to sample a release, even if cancellation was
            // requested during the original press. Only then start the pulse.
            if (_pressUntil == 0)
            {
                if (frame == _releaseFrame || keyDown) return 0;
                _pressUntil = now + 0.15;
            }
            if (now < _pressUntil) return _direction;
        }
        // Even when the game auto-cancels first, allow time for route advice to refresh.
        if (_pressUntil == 0) _pressUntil = now;
        _direction = 0;
        return 0;
    }
}
