using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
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
        // --sounds [pack | export]: lists the sound packs and plays every event once (export: writes the template again)
        if (args.Length >= 1 && args[0] == "--sounds") return Sounds.RunTest(args);

        // --install-plugin <game folder>: the elevated step of installing the plugin (see Installer)
        if (args.Length >= 2 && args[0] == "--install-plugin") return Installer.InstallPluginCommand(args[1]);
        if (args.Length >= 2 && args[0] == "--remove-plugin") return Installer.RemovePluginCommand(args[1]);
        // --uninstall: from Windows' installed apps
        if (args.Length >= 1 && args[0] == "--uninstall")
            return args.Contains("--quiet") ? Installer.Uninstall(args.Contains("--remove-settings"), allowElevate: false) : Uninstall();
        // --ui-snapshot <folder> [dark|light]: pictures of every page and setup step (with settings in a scratch folder)
        if (args.Length >= 2 && args[0] == "--ui-snapshot") return UiSnapshot.Run(args[1], args.Length > 2 ? args[2] : "dark");
        // Inspect every traffic mesh through the driving view's painter, without loading ETS2.
        if (args.Length >= 2 && args[0] == "--models")
        {
            using var sheet = new Bitmap(1200, 900);
            using var g = Graphics.FromImage(sheet);
            g.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
            var palette = args.Contains("light") ? DriveView.Light : DriveView.Dark;
            g.Clear(palette.Back);
            using var label = new Font("Segoe UI", 13, GraphicsUnit.Pixel);
            using var ink = new SolidBrush(palette.Dim);
            using var shade = new SolidBrush(Color.FromArgb(38, Color.Black));
            var eye = Vector3.Normalize(new Vector3(1, args.Contains("front") ? 0.78f : -0.78f, 0.54f));
            var right = Vector3.Normalize(Vector3.Cross(Vector3.UnitZ, eye));
            var up = Vector3.Cross(eye, right);
            foreach (var kind in Enum.GetValues<VehicleKind>())
            {
                var model = VehicleModel.Get(kind);
                int x = (int)kind % 3 * 400, y = (int)kind / 3 * 300;
                float scale = MathF.Min(340 / (model.Length * MathF.Abs(right.Y) + model.Width * MathF.Abs(right.X)),
                    222 / (model.Length * MathF.Abs(up.Y) + model.Width * MathF.Abs(up.X) + model.Tall * up.Z));
                PointF Project(Vector3 p) => new(x + 200 + scale * Vector3.Dot(p, right),
                    y + 145 - scale * Vector3.Dot(p - Vector3.UnitZ * model.Tall / 2, up));
                float w = model.Width / 2, l = model.Length / 2;
                g.FillPolygon(shade, [Project(new(-w,-l,0)), Project(new(w,-l,0)), Project(new(w,l,0)), Project(new(-w,l,0))]);
                VehiclePainter.Draw(g, model, Vector3.Zero, Vector2.UnitY, Vector3.One, eye * 1000,
                    p => Project(p), args.Contains("red"), 1, palette.Back, true);
                g.DrawString(kind.ToString(), label, ink, x + 24, y + 264);
            }
            sheet.Save(args[1], ImageFormat.Png);
            return 0;
        }
        bool tool = args.Length >= 1 && args[0] is "--snapshot" or "--scan" or "--junction-debug" or "--snapshot-live";
        if (!tool) return RunApp(args);

        string gameDir = GameFolder.Find() ?? DefaultGameDir;
        var gameMap = new GameMap();
        gameMap.LoadGame(gameDir);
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
            if (!state.Lane.HasLane) state.CanEngage = false;
            if (args.Contains("PARKED")) { state.Speed = 0; state.SpeedLimit = 0; state.SetSpeed = 0; state.CanEngage = false; }
            // Mock traffic stays relative to the original lane when the keeper switches to the target.
            var trafficRoute = keeper.Route;
            float trafficS = state.Lane.S;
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
            state.OnHighway = state.Lane.HasLane && keeper.Route is LaneRoute rHw && rHw.IsHighwayAt(state.Lane.S);
            state.ShowPathPlanner = state.Engaged && state.OnHighway && args.Contains("N") && !args.Contains("LANELINES");
            if (args.FirstOrDefault(x => x.StartsWith("MANUAL=", StringComparison.Ordinal)) is string turn)
            {
                float distance = float.Parse(turn[7..], CultureInfo.InvariantCulture);
                state.ManualTurnIn = MathF.Abs(distance);
                state.Maneuver = $"Turn {(distance < 0 ? "left" : "right")} manually in {state.ManualTurnIn:0} m";
                state.Speed = 0;
            }
            Autopilot.FillPath(state, keeper);
            if (args.Any(a => a == "N")) { state.NoaOn = state.ShowPathPlanner; state.Maneuver = "Exit right in 1.2 km"; state.NavStatus = "Route to Dfh, Berlin  ·  47.8 km"; }
            if (args.Any(a => a == "TAKEOVER")) { state.Engaged = false; state.TakeOverNow = true; state.TakeOverReason = "Turn left ahead — steer manually"; }
            if (args.Any(a => a == "NAG1")) state.NagStage = 1;
            if (args.Any(a => a == "NAG2")) state.NagStage = 2;
            if (args.Any(a => a == "NAG3")) state.NagStage = 3;
            if (args.Any(a => a == "NAG3RED")) { state.NagStage = 3; state.NagRed = true; }
            if (args.Length >= 8 && args[7] == "T" && trafficRoute is LaneRoute route)
            {
                var list = new List<ShownVehicle>();
                void Put(VehicleKind kind, float ahead, float lanes, bool blocking = false, bool oncoming = false)
                {
                    var (p, d, height) = route.Sample(trafficS + ahead);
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
            // W[degrees] / W[degrees]:<body>: with a standard trailer (or one of the given body), bent that far to the right
            if (args.Skip(6).FirstOrDefault(x => x.StartsWith('W')) is string w)
            {
                var parts = w[1..].Split(':');
                float bend = parts[0].Length > 0 ? float.Parse(parts[0], CultureInfo.InvariantCulture) * MathF.PI / 180f : 0f;
                var shape = TrailerShape.Standard;
                if (parts.Length > 1)
                {
                    var wheels = TrailerShape.Standard.Axles.SelectMany(y => new[] { new Vector3(-0.95f, 0.5f, -y), new Vector3(0.95f, 0.5f, -y) }).ToArray();
                    shape = TrailerShape.From(new TruckPilot.Ipc.TrailerInfo(true, true, 0, 0, 0, 0, 0, 0, new Vector3(0, 1.2f, -5.51f), wheels, parts[1], ""));
                }
                var kingpin = state.Position - state.Forward * 1.56f;
                float c = MathF.Cos(bend), sn = MathF.Sin(bend);
                var f = state.Forward;
                var tf = new Vector2(f.X * c + f.Y * sn, -f.X * sn + f.Y * c);
                state.Trailers = [new ShownTrailer(kingpin - tf * shape.Hook, state.Height, tf, shape)];
            }
            float? blendOverride = args.FirstOrDefault(a => a.StartsWith("BLEND=", StringComparison.Ordinal)) is string bArg
                && float.TryParse(bArg["BLEND=".Length..], CultureInfo.InvariantCulture, out float bv) ? bv : null;
            float? surfBlendOverride = args.FirstOrDefault(a => a.StartsWith("SBLEND=", StringComparison.Ordinal)) is string sbArg
                && float.TryParse(sbArg["SBLEND=".Length..], CultureInfo.InvariantCulture, out float sbv) ? sbv : null;
            RoadSurfaceMode? surfOverride = args.FirstOrDefault(a => a.StartsWith("SURFACES=", StringComparison.OrdinalIgnoreCase)) is string sArg
                && Enum.TryParse<RoadSurfaceMode>(sArg["SURFACES=".Length..], ignoreCase: true, out var sm) && Enum.IsDefined(sm) ? sm : null;
            bool bench = args.Contains("BENCH");
            using var bmp = new Bitmap(1280, 720, PixelFormat.Format32bppPArgb);
            using (var g = Graphics.FromImage(bmp))
            using (var view = new DriveView(lanes) { Instant = true, OverridePathBlend = blendOverride, OverrideSurfaceBlend = surfBlendOverride, OverrideRoadSurfaceMode = surfOverride, Colors = args.Contains("light") ? DriveView.Light : DriveView.Dark })
            {
                view.Draw(g, bmp.Width, bmp.Height, state);
                if (args.Contains("DEBUG")) Console.WriteLine(view.Debug);
                if (bench)
                {
                    view.Instant = false;
                    var start = state.Position;
                    var samples = new double[180];
                    for (int i = -20; i < samples.Length; i++)
                    {
                        state.Position = start + state.Forward * (i * 0.25f);
                        long t = System.Diagnostics.Stopwatch.GetTimestamp();
                        view.Draw(g, bmp.Width, bmp.Height, state);
                        if (i >= 0) samples[i] = System.Diagnostics.Stopwatch.GetElapsedTime(t).TotalMilliseconds;
                    }
                    Array.Sort(samples);
                    Console.WriteLine(FormattableString.Invariant($"Render ms median {samples[90]:F2}, p95 {samples[171]:F2}, max {samples[^1]:F2}"));
                    state.Position = start;
                    view.Instant = true;
                    view.Draw(g, bmp.Width, bmp.Height, state);
                }
            }
            bmp.Save(args[1], ImageFormat.Png);
            return 0;
        }

        // --scan <autopilot csv> <out folder> [every seconds]: replays a recorded drive through the driving view and reports,
        // for each picture, how much of the road is drawn (pictures with little road are saved for a look).
        if (args.Length >= 3 && args[0] == "--scan")
        {
            using var log = new TruckPilot.Core.DriveCsv(args[1]);
            var head = log.Header;
            int Col(string n) => Array.IndexOf(head, n);
            int ct = Col("t"), cx = Col("x"), cy = Col("y"), cz = Col("z"), ch = Col("heading_unit"), cv = Col("speed_ms");
            double every = args.Length > 3 ? double.Parse(args[3], CultureInfo.InvariantCulture) : 1.0, next = 0;
            var keeper = new LaneKeeper(lanes);
            using var view = new DriveView(lanes);
            using var bmp = new Bitmap(640, 360, PixelFormat.Format24bppRgb);
            Directory.CreateDirectory(args[2]);
            foreach (var f in log.Rows())
            {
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
                var vis = lanes.VisualOf(grp.Key);
                string semName = grp.Key.Semaphores == 0 ? "<0>" : TruckPilot.Map.Scs.Token.ToString(grp.Key.Semaphores);
                Console.WriteLine($"prefab {TruckPilot.Map.Scs.Token.ToString(grp.Key.Model)}: sem={semName}, {all.Count} paths ({all.Count(l => l.Drivable)} drivable), stops={vis?.StopBars.Length ?? 0}, arrows={vis?.Arrows.Length ?? 0}");
                foreach (var l in all.Take(12))
                    Console.WriteLine(FormattableString.Invariant($"   path {l.CurveIndex} drivable {l.Drivable} pts {l.Points.Length} from {l.Points[0].X:0.0},{l.Points[0].Y:0.0} to {l.Points[^1].X:0.0},{l.Points[^1].Y:0.0} h {l.Heights[0]:0.0}..{l.Heights[^1]:0.0} len {l.Points.Zip(l.Points.Skip(1), System.Numerics.Vector2.Distance).Sum():0}"));
                if (vis is { HasCompactJunctionPlate: true })
                {
                    Console.WriteLine($"   -> {vis.PaintedLines.Length} perimeter and road markings, no turn-path outlines");
                    continue;
                }
                var strips = DriveView.JunctionLines(all.Where(l => l.Drivable).ToList(), vis?.IsHighway == true);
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
            Console.WriteLine($"connected {state.Connected}, lane {state.Lane.HasLane}, {state.TrafficStatus}, position {state.Position.X:0.0} {state.Position.Y:0.0}, {state.Trailers.Length} trailer(s)");
            foreach (var t in state.Trailers) Console.WriteLine($"  trailer {t.Shape}");
            bool bench = args.Contains("BENCH");
            using var bmp = new Bitmap(1280, 720, PixelFormat.Format32bppPArgb);
            using (var g = Graphics.FromImage(bmp))
            using (var view = new DriveView(lanes) { Instant = true }) view.Draw(g, bmp.Width, bmp.Height, state);
            bmp.Save(args[1], ImageFormat.Png);
            return 0;
        }

        Console.WriteLine("Unknown or incomplete arguments.");
        return 2;
    }

    /// <summary>The TruckPilot window (or, started as TruckPilot-Setup.exe, the installer).</summary>
    private static int RunApp(string[] args)
    {
        // TruckPilot-Setup.exe --quiet [--desktop]: installs without asking (the exit code says whether it worked)
        if (Installer.IsSetupExe && args.Contains("--quiet"))
        {
            string? error = Installer.InstallApp(args.Contains("--desktop"));
            if (error != null) Console.Error.WriteLine(error);
            return error == null ? 0 : 1;
        }
        Application.SetHighDpiMode(HighDpiMode.SystemAware);
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.SetUnhandledExceptionMode(UnhandledExceptionMode.CatchException);
        Application.ThreadException += (_, e) => CrashLog.Write("ui-thread", e.Exception);
        AppDomain.CurrentDomain.UnhandledException += (_, e) =>
            CrashLog.Write("unhandled", e.ExceptionObject as Exception ?? new Exception(e.ExceptionObject?.ToString() ?? "Unknown unhandled exception"));
        if (Installer.IsSetupExe) { Application.Run(new InstallerForm()); return 0; }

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

        using (var exited = new ManualResetEvent(false))
        {
            Thread? watcher = null;
            try
            {
                using (var form = new MainForm())
                {
                    watcher = new Thread(() =>
                    {
                        try
                        {
                            if (WaitHandle.WaitAny([quitOthers, exited]) == 0 && !form.IsDisposed && form.IsHandleCreated)
                                form.BeginInvoke(form.Close);
                        }
                        catch (Exception ex) when (ex is InvalidOperationException or ObjectDisposedException) { }
                    }) { IsBackground = true, Name = "single-instance watcher" };
                    form.Shown += (_, _) => watcher.Start();
                    Application.Run(form);
                }
            }
            finally
            {
                exited.Set();
                watcher?.Join(500);
                Sounds.Shutdown();
            }
        }
        single.ReleaseMutex();
        return 0;
    }

    private static int Uninstall()
    {
        Application.SetHighDpiMode(HighDpiMode.SystemAware);
        Application.EnableVisualStyles();
        var keep = new TaskDialogVerificationCheckBox("Also delete my settings and drive logs");
        var ask = new TaskDialogPage
        {
            Caption = "TruckPilot", Heading = "Remove TruckPilot?",
            Text = "TruckPilot and its plugin in Euro Truck Simulator 2 are removed from this computer.",
            Buttons = { TaskDialogButton.Yes, TaskDialogButton.No }, Verification = keep,
        };
        if (TaskDialog.ShowDialog(ask) != TaskDialogButton.Yes) return 1;
        while (Installer.GameRunning())
        {
            var wait = new TaskDialogPage
            {
                Caption = "TruckPilot", Heading = "Close Euro Truck Simulator 2 first",
                Text = "The game keeps the plugin locked while it runs.", Buttons = { TaskDialogButton.Retry, TaskDialogButton.Cancel },
            };
            if (TaskDialog.ShowDialog(wait) != TaskDialogButton.Retry) return 1;
        }
        return Installer.Uninstall(keep.Checked);
    }
}

/// <summary>
/// Best-effort bounded crash logger writing to %LOCALAPPDATA%\TruckPilot\logs\crash.log.
/// Never throws, so unhandled-exception and control-loop handlers can always call it safely.
/// </summary>
internal static class CrashLog
{
    private const long MaxBytes = 512 * 1024;
    private static readonly object Gate = new();

    public static string FilePath => Path.Combine(Settings.Folder, "logs", "crash.log");

    public static void Write(string source, Exception ex)
    {
        try
        {
            lock (Gate)
            {
                string path = FilePath;
                string? dir = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                if (File.Exists(path) && new FileInfo(path).Length > MaxBytes)
                    File.Move(path, path + ".old", overwrite: true);
                string entry = $"[{DateTime.Now:yyyy-MM-dd HH:mm:ss.fff}] ({source}) {ex}{Environment.NewLine}{Environment.NewLine}";
                File.AppendAllText(path, entry);
            }
        }
        catch { }
    }
}
