using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.Media;
using System.Numerics;
using System.Windows.Forms;
using TruckPilot.Core;
using TruckPilot.Map;
using TruckPilot.Map.Defs;

namespace TruckPilot.App;

internal static class Program
{
    private const string DefaultGameDir = @"C:\Program Files (x86)\Steam\steamapps\common\Euro Truck Simulator 2";

    [STAThread]
    private static int Main(string[] args)
    {
        string gameDir = Environment.GetEnvironmentVariable("ETS2_DIR") ?? DefaultGameDir;
        var gameMap = new GameMap();
        gameMap.LoadArchive(Path.Combine(gameDir, "base_map.scs"));
        LaneMap lanes;
        using (var defs = new GameDefs(gameDir)) lanes = new LaneMap(gameMap, defs);

        // --snapshot <out.png> <x> <y> <z> <headingUnit> [0 | 1 | L | R] [T]: one frame of the driving view to a file, no game
        // needed. 1 = lane keeping on, L / R = on and one second into a lane change to that side, T = with made-up traffic
        // (every vehicle model; with L / R one of them is in the way).
        if (args.Length >= 6 && args[0] == "--snapshot")
        {
            float F(int i) => float.Parse(args[i], CultureInfo.InvariantCulture);
            float h = F(5) * 2 * MathF.PI;
            var state = new DriveState
            {
                Connected = true, Position = new Vector2(F(2), F(4)), Height = F(3), Forward = new Vector2(-MathF.Sin(h), -MathF.Cos(h)),
                Speed = 23.6f, SpeedLimit = 22.2f, CanEngage = true, SetSpeed = 85 / 3.6f,
            };
            var keeper = new LaneKeeper(lanes);
            state.Lane = keeper.Update(state.Position, state.Height, state.Forward, state.Speed, 0.01f);
            string mode = args.Length >= 7 ? args[6] : "0";
            if (mode != "0") { keeper.TryEngage(state.Lane); state.Engaged = keeper.Engaged; }
            if (mode is "L" or "R")
            {
                state.Signal = mode == "L" ? -1 : 1;
                state.LeftBlinker = mode == "L"; state.RightBlinker = mode == "R";
                var answer = keeper.RequestLaneChange(state.Signal, state.Position, state.Forward);
                Console.WriteLine($"lane change: {answer}");
                state.SignalWaiting = answer != LaneChangeResult.Started;
                for (int i = 0; i < 100; i++) state.Lane = keeper.Update(state.Position, state.Height, state.Forward, state.Speed, 0.01f);
            }
            state.RoutePoints = keeper.Route?.Points.ToArray() ?? [];
            state.RouteHeights = keeper.Route?.Heights.ToArray() ?? [];
            Autopilot.FillPath(state, keeper);
            if (args.Length >= 8 && args[7] == "T" && keeper.Route is LaneRoute route)
            {
                var list = new List<ShownVehicle>();
                void Put(VehicleKind kind, float ahead, float lanes, bool blocking = false, bool oncoming = false)
                {
                    var (p, d, height) = route.Sample(state.Lane.S + ahead);
                    list.Add(new ShownVehicle(p + new Vector2(-d.Y, d.X) * (lanes * LaneLayout.LaneWidth), height, oncoming ? -d : d, kind, Blocking: blocking));
                }
                int side = state.Signal;
                Put(VehicleKind.Sedan, 34, 0); Put(VehicleKind.Van, 78, 0);
                Put(VehicleKind.Suv, 24, -1); Put(VehicleKind.Pickup, 52, -1); Put(VehicleKind.Bus, 96, -1);
                Put(VehicleKind.Truck, 30, 1); Put(VehicleKind.Trailer, 21.7f, 1); Put(VehicleKind.Hatchback, 62, 1); Put(VehicleKind.BoxTruck, 120, 1);
                if (side != 0) Put(VehicleKind.Sedan, 1, side, blocking: true);
                Put(VehicleKind.Hatchback, -9, -1);
                state.Vehicles = list.ToArray();
            }
            using var bmp = new Bitmap(1280, 720, PixelFormat.Format24bppRgb);
            using (var g = Graphics.FromImage(bmp))
            using (var view = new DriveView(lanes) { Instant = true }) view.Draw(g, bmp.Width, bmp.Height, state);
            bmp.Save(args[1], ImageFormat.Png);
            return 0;
        }

        // --scan <autopilot csv> <out folder> [every seconds]: replays a recorded drive through the driving view and reports,
        // for each picture, how much of the road is drawn (pictures with little road are saved for a look).
        if (args.Length >= 3 && args[0] == "--scan")
        {
            var lines = File.ReadAllLines(args[1]);
            var head = lines[0].Split(',');
            int Col(string n) => Array.IndexOf(head, n);
            int ct = Col("t"), cx = Col("x"), cy = Col("y"), cz = Col("z"), ch = Col("heading_unit"), cv = Col("speed_ms");
            double every = args.Length > 3 ? double.Parse(args[3], CultureInfo.InvariantCulture) : 1.0, next = 0;
            var keeper = new LaneKeeper(lanes);
            using var view = new DriveView(lanes);
            using var bmp = new Bitmap(640, 360, PixelFormat.Format24bppRgb);
            Directory.CreateDirectory(args[2]);
            foreach (var line in lines.Skip(1))
            {
                var f = line.Split(',');
                float G(int i) => float.Parse(f[i], CultureInfo.InvariantCulture);
                if (G(ct) < next) continue;
                next = G(ct) + every;
                float h = G(ch) * 2 * MathF.PI;
                var state = new DriveState { Connected = true, Position = new Vector2(G(cx), G(cz)), Height = G(cy), Forward = new Vector2(-MathF.Sin(h), -MathF.Cos(h)), Speed = G(cv) };
                state.Lane = keeper.Update(state.Position, state.Height, state.Forward, state.Speed, 0.05f);
                state.RoutePoints = keeper.Route?.Points.ToArray() ?? [];
                state.RouteHeights = keeper.Route?.Heights.ToArray() ?? [];
                using (var g = Graphics.FromImage(bmp)) view.Draw(g, bmp.Width, bmp.Height, state);
                // road pixels: lane lines are grey, lighter than the background, in the lower 60% outside the truck
                int count = 0;
                for (int y = 150; y < 360; y += 2)
                    for (int x = 0; x < 640; x += 2)
                    {
                        if (x > 270 && x < 370 && y > 160) continue;
                        var c = bmp.GetPixel(x, y);
                        if (c.R > 45 && Math.Abs(c.R - c.B) < 30) count++;
                    }
                string lane = state.Lane.Lane == null ? "-" : state.Lane.Lane.Road is RoadShape r ? $"road {r.Look?.Token}" : $"prefab {TruckPilot.Map.Scs.Token.ToString(state.Lane.Lane.Prefab!.Model)}";
                Console.WriteLine(FormattableString.Invariant($"{G(ct),7:0.0} {count,5} lane {(state.Lane.HasLane ? 1 : 0)} {lane} at {G(cx):0.0} {G(cy):0.0} {G(cz):0.0} {G(ch):0.0000} route {state.RoutePoints.Length} | {view.Debug}"));
                if (count < 150) bmp.Save(Path.Combine(args[2], FormattableString.Invariant($"t{G(ct):0000.0}.png")), ImageFormat.Png);
            }
            return 0;
        }

        // --junction-debug <x> <z>: the junction pieces near a point, their lane paths and the lines drawn for them
        if (args.Length >= 3 && args[0] == "--junction-debug")
        {
            float px = float.Parse(args[1], CultureInfo.InvariantCulture), pz = float.Parse(args[2], CultureInfo.InvariantCulture);
            var groups = lanes.LanesNear(px, pz, 40f).Where(l => l.Prefab != null).GroupBy(l => l.Prefab!);
            foreach (var grp in groups)
            {
                var all = lanes.LanesNear(px, pz, 600f).Where(l => ReferenceEquals(l.Prefab, grp.Key)).ToList();
                Console.WriteLine($"prefab {TruckPilot.Map.Scs.Token.ToString(grp.Key.Model)}: {all.Count} paths ({all.Count(l => l.Drivable)} drivable)");
                foreach (var l in all.Take(12))
                    Console.WriteLine(FormattableString.Invariant($"   path {l.CurveIndex} drivable {l.Drivable} pts {l.Points.Length} from {l.Points[0].X:0.0},{l.Points[0].Y:0.0} to {l.Points[^1].X:0.0},{l.Points[^1].Y:0.0} h {l.Heights[0]:0.0}..{l.Heights[^1]:0.0} len {l.Points.Zip(l.Points.Skip(1), System.Numerics.Vector2.Distance).Sum():0}"));
                var strips = DriveView.JunctionLines(all.Where(l => l.Drivable).ToList());
                Console.WriteLine($"   -> {strips.Count} lines, {strips.Sum(x => x.P.Length)} points");
            }
            return 0;
        }

        // --snapshot-live <out.png>: one frame of what the running game shows right now (truck, lanes, traffic), to a file.
        // Only watches; sends nothing to the game.
        if (args.Length >= 2 && args[0] == "--snapshot-live")
        {
            using var watcher = new Autopilot(lanes, observeOnly: true);
            Thread.Sleep(1500);
            var state = watcher.Snapshot();
            Console.WriteLine($"connected {state.Connected}, lane {state.Lane.HasLane}, {state.TrafficStatus}, position {state.Position.X:0.0} {state.Position.Y:0.0}");
            using var bmp = new Bitmap(1280, 720, PixelFormat.Format24bppRgb);
            using (var g = Graphics.FromImage(bmp))
            using (var view = new DriveView(lanes) { Instant = true }) view.Draw(g, bmp.Width, bmp.Height, state);
            bmp.Save(args[1], ImageFormat.Png);
            return 0;
        }

        // One TruckPilot at a time: two would both write steering to the game. A newer start asks the running
        // one to close itself and takes over.
        using var quitOthers = new EventWaitHandle(false, EventResetMode.ManualReset, @"Local\TruckPilot.App.Quit");
        using var single = new Mutex(false, @"Local\TruckPilot.App.Running");
        bool mine;
        try { mine = single.WaitOne(0); } catch (AbandonedMutexException) { mine = true; }
        if (!mine)
        {
            quitOthers.Set();
            try { mine = single.WaitOne(5000); } catch (AbandonedMutexException) { mine = true; }
            if (!mine) { MessageBox.Show("Another TruckPilot window is still open. Close it and start again.", "TruckPilot"); return 1; }
        }
        quitOthers.Reset();

        Application.EnableVisualStyles();
        using (var form = new DriveForm(lanes))
        {
            var watcher = new Thread(() => { quitOthers.WaitOne(); try { form.BeginInvoke(form.Close); } catch (InvalidOperationException) { } }) { IsBackground = true };
            form.Shown += (_, _) => watcher.Start();
            Application.Run(form);
        }
        single.ReleaseMutex();
        return 0;
    }
}

internal sealed class DriveForm : Form
{
    private readonly DriveView _view;
    private readonly Autopilot _autopilot;
    private readonly System.Windows.Forms.Timer _timer = new() { Interval = 16 };

    public DriveForm(LaneMap lanes)
    {
        _view = new DriveView(lanes);
        _autopilot = new Autopilot(lanes);
        Text = "TruckPilot";
        ClientSize = new Size(1100, 680);
        MinimumSize = new Size(640, 420);
        BackColor = Color.FromArgb(24, 26, 30);
        DoubleBuffered = true;
        StartPosition = FormStartPosition.CenterScreen;
        _timer.Tick += (_, _) =>
        {
            Chimes.Play(_autopilot.TakeChime());
            Invalidate();
        };
        _timer.Start();
        Resize += (_, _) => Invalidate();
        Shown += (_, _) => _autopilot.AttachWindow(Handle);
    }

    protected override void OnPaint(PaintEventArgs e) => _view.Draw(e.Graphics, ClientSize.Width, ClientSize.Height, _autopilot.Snapshot());

    protected override void Dispose(bool disposing)
    {
        if (disposing) { _timer.Dispose(); _autopilot.Dispose(); }
        base.Dispose(disposing);
    }
}

/// <summary>
/// Built-in sounds, generated as plain sine tones (no third-party audio). A sound pack folder can replace them
/// later: engage.wav, disengage.wav, takeover.wav.
/// </summary>
internal static class Chimes
{
    private static readonly Dictionary<Chime, SoundPlayer> Players = new()
    {
        [Chime.Engage] = Tone((660, 0.09f), (990, 0.14f)),
        [Chime.Disengage] = Tone((990, 0.09f), (660, 0.14f)),
        [Chime.TakeOver] = Tone((880, 0.12f), (0, 0.06f), (880, 0.12f), (0, 0.06f), (880, 0.12f)),
    };

    public static void Play(Chime chime)
    {
        if (chime != Chime.None && Players.TryGetValue(chime, out var p)) p.Play();
    }

    private static SoundPlayer Tone(params (int Hz, float Seconds)[] notes)
    {
        const int rate = 22050;
        var samples = new List<short>();
        foreach (var (hz, seconds) in notes)
        {
            int n = (int)(rate * seconds);
            for (int i = 0; i < n; i++)
            {
                float envelope = MathF.Min(1, MathF.Min(i, n - i) / (rate * 0.008f));       // 8 ms fade in and out: no clicks
                samples.Add((short)(hz == 0 ? 0 : MathF.Sin(2 * MathF.PI * hz * i / rate) * envelope * 9000));
            }
        }
        var ms = new MemoryStream();
        using (var w = new BinaryWriter(ms, System.Text.Encoding.ASCII, leaveOpen: true))
        {
            int bytes = samples.Count * 2;
            w.Write("RIFF"u8); w.Write(36 + bytes); w.Write("WAVEfmt "u8); w.Write(16); w.Write((short)1); w.Write((short)1);
            w.Write(rate); w.Write(rate * 2); w.Write((short)2); w.Write((short)16); w.Write("data"u8); w.Write(bytes);
            foreach (short s in samples) w.Write(s);
        }
        ms.Position = 0;
        var player = new SoundPlayer(ms);
        player.Load();
        return player;
    }
}
