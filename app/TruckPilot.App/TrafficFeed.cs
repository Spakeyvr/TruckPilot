using System.Numerics;
using TruckPilot.Core;
using TruckPilot.Traffic;

namespace TruckPilot.App;

/// <summary>
/// Keeps an up-to-date list of the vehicles around the truck: wakes immediately on every new game frame (falling back
/// to 30 Hz when idle) on its own high-priority thread and hands out the latest complete list with its simulation
/// timestamp. If the game's traffic cannot be read (game not running, a game version the reader does not know) the
/// list is simply empty and <see cref="Snapshot.Status"/> says why.
/// </summary>
internal sealed class TrafficFeed : IDisposable
{
    /// <param name="Users">For the driving logic.</param>
    /// <param name="Shown">The same vehicles, for the screen (same order).</param>
    /// <param name="Ids">The reader's number for each, stable while the vehicle exists.</param>
    /// <param name="AtMs">When it was read (Environment.TickCount64).</param>
    /// <param name="Seq">Monotonic counter incremented on every completed read.</param>
    /// <param name="SimTimeSeconds">Game simulation time (seconds) active when this snapshot was captured.</param>
    public sealed record Snapshot(RoadUser[] Users, ShownVehicle[] Shown, uint[] Ids, long AtMs, bool Ok, string Status,
        long Seq = 0, double SimTimeSeconds = 0)
    {
        public bool Fresh => Ok && Environment.TickCount64 - AtMs < 500;
    }

    private readonly Thread _thread;
    private readonly AutoResetEvent _wake = new(false);
    private readonly ManualResetEventSlim _stop = new(false);
    private volatile bool _quit;
    private long _hintSimUs;
    private long _seq;
    private volatile Snapshot _latest = new([], [], [], 0, false, "starting");

    public Snapshot Latest => _latest;

    public TrafficFeed()
    {
        _thread = new Thread(Loop) { IsBackground = true, Name = "traffic", Priority = ThreadPriority.AboveNormal };
        _thread.Start();
    }

    /// <summary>Signals that the game produced a new telemetry frame so traffic is read in lockstep with the truck.</summary>
    public void NotifyFrame(ulong simTimeUs)
    {
        Volatile.Write(ref _hintSimUs, (long)simTimeUs);
        if (!_quit) try { _wake.Set(); } catch (ObjectDisposedException) { }
    }

    private void Loop()
    {
        using var reader = new TrafficReader();
        var list = new List<TrafficVehicle>();
        while (!_quit)
        {
            long started = Environment.TickCount64;
            double simTime = Volatile.Read(ref _hintSimUs) / 1e6;
            int n = reader.Read(list);
            if (!reader.Ok)
            {
                _latest = new Snapshot([], [], [], started, false, reader.Status, ++_seq, simTime);
                // Wait on _stop (not _wake) so NotifyFrame never busy-spins this AboveNormal thread when traffic is unavailable.
                // Retry a torn read promptly. Missing games and unsupported versions back off.
                if (_stop.Wait(reader.GameVersion.Length > 0 ? 50 : 1000)) break;
                continue;
            }
            var users = new RoadUser[n]; var shown = new ShownVehicle[n]; var ids = new uint[n];
            for (int i = 0; i < n; i++)
            {
                var v = list[i];
                var position = new Vector2((float)v.X, (float)v.Z);
                var forward = new Vector2(v.ForwardX, v.ForwardZ);
                float ground = (float)v.OriginY;                                // the game's own reference point is on the road surface
                users[i] = new RoadUser(position, ground, forward, v.Speed, v.Length, v.Width);
                var kind = v.IsTrailer ? VehicleKind.Trailer : v.Kind switch
                {
                    TrafficKind.Truck => v.TrailerCount > 0 || v.Length < 7.5f ? VehicleKind.Truck : VehicleKind.BoxTruck,
                    TrafficKind.Bus => VehicleKind.Bus,
                    TrafficKind.Van => VehicleKind.Van,
                    _ => VehicleModel.KindFor(v.Length, v.Width, v.Height, v.TrailerCount > 0),
                };
                shown[i] = new ShownVehicle(position, ground, forward, kind, v.Length, v.Width, v.Height, v.Speed, Id: v.Id);
                ids[i] = v.Id;
            }
            _latest = new Snapshot(users, shown, ids, started, true, reader.Status, ++_seq, simTime);
            // Wait for the next game frame notification, falling back to ~30 Hz when idle.
            if (_quit) break;
            try { _wake.WaitOne(33); } catch (ObjectDisposedException) { break; }
        }
    }

    public void Dispose()
    {
        _quit = true;
        try { _stop.Set(); } catch (ObjectDisposedException) { }
        try { _wake.Set(); } catch (ObjectDisposedException) { }
        if (_thread.Join(1500))
        {
            _wake.Dispose();
            _stop.Dispose();
        }
    }
}
