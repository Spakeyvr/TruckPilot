namespace TruckPilot.Core;

/// <summary>
/// Works the game's hazard light key, which only toggles: presses it, waits to see the lights change, and tries again a
/// few times if they don't. Switches off only lights it switched on itself, and leaves them alone once the driver has
/// used the key during the stop.
/// </summary>
public sealed class HazardSwitch
{
    private const double PressSeconds = 0.15, RetrySeconds = 1.2;
    private const int MaxPresses = 3;

    private bool _want, _ours, _seenOn;
    private int _presses;
    private double _pressUntil, _nextPress, _lateUntil;

    /// <param name="want">The lights should be on (true), or back to how they were (false).</param>
    /// <param name="on">What the game says about them now.</param>
    /// <returns>True while the key is to be held down.</returns>
    public bool Update(double now, bool want, bool on)
    {
        if (want != _want)
        {
            // Let go right after a press: the lights may still come on, and are ours if they do.
            if (!want && _presses > 0 && !_seenOn) { _ours = true; _lateUntil = now + RetrySeconds; }
            _want = want; _seenOn = false; _presses = 0; _pressUntil = _nextPress = now;
        }
        if (want)
        {
            // Only the first on transition can acknowledge our press. Once the driver
            // switches the lights off, any later on transition is theirs.
            if (_seenOn) { if (!on) _ours = false; return false; }
            if (on) { _ours |= _presses > 0; _seenOn = true; return false; }
        }
        else
        {
            if (!_ours) return false;
            if (!on) { if (_presses > 0 || now >= _lateUntil) _ours = false; return false; }
        }
        if (now < _pressUntil) return true;
        if (_presses >= MaxPresses || now < _nextPress) return false;
        _presses++;
        _pressUntil = now + PressSeconds;
        _nextPress = now + RetrySeconds;
        return true;
    }

    /// <summary>Problems found on a simulated light (empty = fine).</summary>
    public static List<string> SelfCheck()
    {
        var problems = new List<string>();
        // works: the game reacts to the key. Returns the light after the stop and after the hand-back, and the presses seen.
        static (bool During, bool After, int Presses) Drive(bool works, bool onBefore, double driverKeyAt = -1, double stopFor = 8, double lag = 0.1, double driverKeyAgainAt = -1)
        {
            var s = new HazardSwitch();
            bool light = onBefore, was = false, during = false;
            int presses = 0;
            var shown = new Queue<bool>();
            for (int i = 0; i < (int)(lag * 100); i++) shown.Enqueue(light);
            for (int i = 0; i < 2000; i++)
            {
                double t = i * 0.01;
                shown.Enqueue(light);
                bool key = s.Update(t, t >= 1 && t < 1 + stopFor, shown.Dequeue());
                if (key && !was) { presses++; if (works) light = !light; }
                if (i == (int)(driverKeyAt * 100) || i == (int)(driverKeyAgainAt * 100)) light = !light;
                was = key;
                if (t < 1 + stopFor) during = light;
            }
            return (during, light, presses);
        }
        void Check(string what, (bool, bool, int) got, (bool, bool, int) expected) { if (got != expected) problems.Add($"{what}: {got}, expected {expected}"); }
        Check("off before", Drive(true, false), (true, false, 2));
        Check("already on", Drive(true, true), (true, true, 0));
        Check("key does nothing", Drive(false, false), (false, false, 3));
        Check("driver switches them off during the stop", Drive(true, false, driverKeyAt: 4), (false, false, 1));
        Check("driver switches them off and back on", Drive(true, false, driverKeyAt: 4, driverKeyAgainAt: 5), (true, true, 1));
        Check("taken over right after the press", Drive(true, false, stopFor: 0.05), (true, false, 2));
        Check("slow game", Drive(true, false, lag: 0.5), (true, false, 2));
        return problems;
    }
}
