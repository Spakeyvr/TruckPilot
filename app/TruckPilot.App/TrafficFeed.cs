using System.Numerics;
using TruckPilot.Core;
using TruckPilot.Traffic;

namespace TruckPilot.App;

/// <summary>
/// Keeps an up-to-date list of the vehicles around the truck: asks the traffic reader 30 times a second on its own
/// thread and hands out the latest complete list. If the game's traffic cannot be read (game not running, a game
/// version the reader does not know) the list is simply empty and <see cref="Snapshot.Status"/> says why.
/// </summary>
internal sealed class TrafficFeed : IDisposable
{
    /// <param name="Users">For the driving logic.</param>
    /// <param name="Shown">The same vehicles, for the screen (same order).</param>
    /// <param name="Ids">The reader's number for each, stable while the vehicle exists.</param>
    /// <param name="AtMs">When it was read (Environment.TickCount64).</param>
    public sealed record Snapshot(RoadUser[] Users, ShownVehicle[] Shown, uint[] Ids, long AtMs, bool Ok, string Status);

    private readonly Thread _thread;
    private volatile bool _quit;
    private volatile Snapshot _latest = new([], [], [], 0, false, "traffic: starting");

    public Snapshot Latest => _latest;

    public TrafficFeed()
    {
        _thread = new Thread(Loop) { IsBackground = true, Name = "traffic" };
        _thread.Start();
    }

    private void Loop()
    {
        using var reader = new TrafficReader();
        var list = new List<TrafficVehicle>();
        while (!_quit)
        {
            long started = Environment.TickCount64;
            int n = reader.Read(list);
            if (!reader.Ok) { _latest = new Snapshot([], [], [], started, false, "traffic: " + reader.Status); Thread.Sleep(1000); continue; }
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
                shown[i] = new ShownVehicle(position, ground, forward, kind, v.Length, v.Width, v.Height, v.Speed);
                ids[i] = v.Id;
            }
            _latest = new Snapshot(users, shown, ids, started, true, $"traffic: {n} vehicles");
            Thread.Sleep((int)Math.Clamp(33 - (Environment.TickCount64 - started), 5, 33));
        }
    }

    public void Dispose()
    {
        _quit = true;
        _thread.Join(1500);
    }
}
