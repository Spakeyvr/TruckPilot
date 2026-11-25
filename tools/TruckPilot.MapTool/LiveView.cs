using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Globalization;
using System.Numerics;
using System.Windows.Forms;
using TruckPilot.Ipc;
using TruckPilot.Map;
using TruckPilot.Map.Defs;
using TruckPilot.Map.Scs;

namespace TruckPilot.MapTool;

/// <summary>What the live view draws for one frame.</summary>
internal readonly record struct ViewState(bool Connected, bool Paused, double X, double Y, double Z, float HeadingUnit, float SpeedMs, float SpeedLimitMs)
{
    /// <summary>Unit vector the truck points along, in the map plane (x = east, y = south). Heading is counterclockwise from north.</summary>
    public Vector2 Forward
    {
        get { float h = HeadingUnit * 2 * MathF.PI; return new Vector2(-MathF.Sin(h), -MathF.Cos(h)); }
    }
}

/// <summary>Heading-up map around the truck: the truck stays put and the lanes move under it.</summary>
internal sealed class LiveRenderer(LaneMap lanes)
{
    public float PixelsPerMeter = 6f;
    public const float LocateRadius = 12f;

    private static readonly Color Background = Color.FromArgb(24, 26, 30);
    private static readonly Color Asphalt = Color.FromArgb(58, 62, 72);
    private static readonly Color Rail = Color.FromArgb(92, 80, 66);
    private static readonly Color Marking = Color.FromArgb(222, 226, 232);
    private static readonly Color Accent = Color.FromArgb(64, 156, 255);

    /// <summary>Recorded truck positions to draw on top of the map (snapshots of a drive recording).</summary>
    public List<Vector2>? Trace;

    public LaneMatch? Locate(ViewState s) =>
        s.Connected ? lanes.Locate((float)s.X, (float)s.Z, s.Forward, (float)s.Y, LocateRadius) : null;

    public void Draw(Graphics g, int width, int height, ViewState s, string? status = null)
    {
        g.SmoothingMode = SmoothingMode.AntiAlias;
        g.Clear(Background);

        var fwd = s.Forward;
        var right = new Vector2(-fwd.Y, fwd.X);
        var truck = new Vector2((float)s.X, (float)s.Z);
        var origin = new PointF(width / 2f, height * 0.72f);
        float k = PixelsPerMeter;
        PointF ToPx(Vector2 w)
        {
            var d = w - truck;
            return new PointF(origin.X + Vector2.Dot(d, right) * k, origin.Y - Vector2.Dot(d, fwd) * k);
        }
        PointF[] Px(Vector2[] pts)
        {
            var r = new PointF[pts.Length];
            for (int i = 0; i < r.Length; i++) r[i] = ToPx(pts[i]);
            return r;
        }

        float viewRadius = MathF.Sqrt(width * width + height * height) / k;
        var match = Locate(s);
        const float W = LaneLayout.LaneWidth;
        bool detailed = k >= 1f;          // individual lanes; below this one stroke per road

        var roads = lanes.RoadsNear(truck.X, truck.Y, viewRadius).ToList();
        var prefabLanes = k >= 0.25f ? lanes.LanesNear(truck.X, truck.Y, viewRadius).Where(l => l.Prefab != null).ToList() : [];

        // 1. Surfaces: every lane as a 4.5 m wide strip. Overlapping strips merge into carriageways and junction areas.
        using (var surface = new Pen(Asphalt, MathF.Max(1f, W * k)) { LineJoin = LineJoin.Round, StartCap = LineCap.Flat, EndCap = LineCap.Flat })
        using (var junction = new Pen(Asphalt, MathF.Max(1f, W * k)) { LineJoin = LineJoin.Round, StartCap = LineCap.Round, EndCap = LineCap.Round })
        using (var rail = new Pen(Rail, MathF.Max(1f, 1.5f * k)))
        {
            foreach (var road in roads)
            {
                if (!detailed)
                {
                    var drivable = road.Slots.Where(x => x.Drivable).ToList();
                    if (drivable.Count == 0) continue;
                    float lo = drivable.Min(x => x.Offset) - W / 2, hi = drivable.Max(x => x.Offset) + W / 2;
                    using var wide = new Pen(Asphalt, MathF.Max(1f, (hi - lo) * k));
                    g.DrawLines(wide, Px(road.Offset((lo + hi) / 2)));
                    continue;
                }
                foreach (var slot in road.Slots)
                {
                    if (slot.Type.Contains("no_vehicles", StringComparison.Ordinal)) continue;
                    g.DrawLines(slot.Drivable ? surface : rail, Px(road.Offset(slot.Offset)));
                }
            }
            foreach (var lane in prefabLanes) g.DrawLines(detailed ? junction : rail, Px(lane.Points));
        }

        // 2. Lane markings on roads; faint path lines through junctions.
        if (k >= 1.5f)
        {
            float lineWidth = Math.Clamp(0.2f * k, 1f, 3f);
            using var solid = new Pen(Marking, lineWidth);
            using var dashed = new Pen(Marking, lineWidth) { DashPattern = [6f * k / lineWidth, 9f * k / lineWidth] };
            using var path = new Pen(Color.FromArgb(120, Marking), 1f) { DashPattern = [4f, 4f] };
            foreach (var road in roads)
            {
                var slots = road.Slots.Where(x => x.Drivable).OrderBy(x => x.Offset).ToList();
                if (slots.Count == 0) continue;
                g.DrawLines(solid, Px(road.Offset(slots[0].Offset - W / 2)));
                g.DrawLines(solid, Px(road.Offset(slots[^1].Offset + W / 2)));
                for (int i = 0; i + 1 < slots.Count; i++)
                {
                    float gap = slots[i + 1].Offset - slots[i].Offset;
                    if (gap > W + 0.3f)
                    {
                        // a median or a gap between the two directions: each side gets its own edge line
                        g.DrawLines(solid, Px(road.Offset(slots[i].Offset + W / 2)));
                        g.DrawLines(solid, Px(road.Offset(slots[i + 1].Offset - W / 2)));
                    }
                    else g.DrawLines(slots[i].WithItem == slots[i + 1].WithItem ? dashed : solid, Px(road.Offset((slots[i].Offset + slots[i + 1].Offset) / 2)));
                }
            }
            foreach (var lane in prefabLanes) g.DrawLines(path, Px(lane.Points));
        }

        // 3. The lane the truck is in.
        if (match is LaneMatch m)
        {
            using var glow = new Pen(Color.FromArgb(70, Accent), MathF.Max(2f, W * k)) { LineJoin = LineJoin.Round };
            using var center = new Pen(Accent, Math.Clamp(0.25f * k, 1.5f, 4f));
            var px = Px(m.Lane.Points);
            g.DrawLines(glow, px);
            g.DrawLines(center, px);
        }

        if (Trace != null)
        {
            using var traceBrush = new SolidBrush(Color.FromArgb(255, 208, 64));
            float r = Math.Clamp(0.35f * k, 1f, 3f);
            foreach (var t in Trace)
            {
                var q = ToPx(t);
                if (q.X > -5 && q.Y > -5 && q.X < width + 5 && q.Y < height + 5) g.FillEllipse(traceBrush, q.X - r, q.Y - r, 2 * r, 2 * r);
            }
        }

        // 4. Truck (2.55 m x 6 m tractor outline, to scale)
        if (Trace == null)
        {
            float w = Math.Max(4, 1.275f * k), front = Math.Max(7, 4.0f * k), back = Math.Max(5, 2.0f * k);
            var body = new[]
            {
                new PointF(origin.X, origin.Y - front),
                new PointF(origin.X + w, origin.Y - front * 0.55f),
                new PointF(origin.X + w, origin.Y + back),
                new PointF(origin.X - w, origin.Y + back),
                new PointF(origin.X - w, origin.Y - front * 0.55f),
            };
            using var truckBrush = new SolidBrush(s.Connected ? Accent : Color.FromArgb(110, 116, 128));
            using var outline = new Pen(Color.White, 1.5f);
            g.FillPolygon(truckBrush, body);
            g.DrawPolygon(outline, body);
        }

        // 5. HUD
        using var big = new Font("Segoe UI", 26, FontStyle.Bold);
        using var mid = new Font("Segoe UI", 11);
        using var small = new Font("Segoe UI", 9);
        using var white = new SolidBrush(Color.White);
        using var dim = new SolidBrush(Color.FromArgb(160, 166, 178));
        using var panel = new SolidBrush(Color.FromArgb(200, 16, 18, 22));
        g.FillRectangle(panel, 0, 0, width, 86);
        if (!s.Connected)
        {
            g.DrawString("Waiting for ETS2", big, white, 12, 6);
            g.DrawString("Start the game with the TruckPilot plugin and load into the truck.", mid, dim, 16, 54);
        }
        else
        {
            g.DrawString($"{MathF.Abs(s.SpeedMs) * 3.6f:0}", big, white, 12, 6);
            g.DrawString("km/h" + (s.SpeedLimitMs > 0 ? $"   limit {s.SpeedLimitMs * 3.6f:0}" : "") + (s.Paused ? "   PAUSED" : ""), mid, dim, 16, 54);
            g.DrawString(Describe(match, s), mid, white, 130, 16);
            g.DrawString($"x {s.X:0.0}   z {s.Z:0.0}   y {s.Y:0.0}   heading {s.HeadingUnit * 360:0.0} deg   scale {k:0.0} px/m (mouse wheel zooms)" +
                         (status != null ? "   " + status : ""), small, dim, 132, 44);
        }
    }

    /// <summary>One line saying where the truck is relative to the lane data.</summary>
    public static string Describe(LaneMatch? match, ViewState s)
    {
        if (match is not LaneMatch m) return $"no lane within {LocateRadius:0} m (yard, parking or off-road)";
        float side = MathF.Abs(m.SignedOffset) < 0.005f ? 0 : m.SignedOffset;
        string offset = side == 0 ? "on the lane center" : $"{MathF.Abs(side):0.00} m {(side > 0 ? "right" : "left")} of the lane center";
        float cross = m.Direction.X * s.Forward.Y - m.Direction.Y * s.Forward.X;
        float angle = MathF.Atan2(cross, Vector2.Dot(m.Direction, s.Forward)) * 180 / MathF.PI;
        string heading = $"pointing {MathF.Abs(angle):0.0} deg {(angle >= 0 ? "right" : "left")} of it";
        bool beside = MathF.Abs(side) > LaneLayout.LaneWidth / 2;       // past the lane's edge: shoulder, verge or a gap in the data
        if (m.Lane.Road is RoadShape road)
            return $"road '{road.Look?.Token ?? Token.ToString(road.Road.RoadLook)}'   {(beside ? "beside lane" : "lane")} {m.Lane.Slot.Number} of {m.Lane.Slot.Count} (1 = left)   {offset}   {heading}";
        return $"junction '{Token.ToString(m.Lane.Prefab!.Model)}' path {m.Lane.CurveIndex}   {offset}   {heading}";
    }

    public void SavePng(string path, int size, ViewState s)
    {
        using var bmp = new Bitmap(size, size, PixelFormat.Format24bppRgb);
        using (var g = Graphics.FromImage(bmp)) Draw(g, size, size, s);
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        bmp.Save(path, ImageFormat.Png);
    }
}

/// <summary>
/// Writes where the truck drove and what the lane data says about it, ten times per second while moving.
/// Recordings let lane positions be checked afterwards instead of by eye (see the drive-stats command).
/// </summary>
internal sealed class DriveRecorder : IDisposable
{
    public static string Folder => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "TruckPilot", "logs");

    private StreamWriter? _writer;
    private readonly System.Diagnostics.Stopwatch _clock = System.Diagnostics.Stopwatch.StartNew();
    private double _lastWrite = -1;
    public int Rows { get; private set; }
    public string? FilePath { get; private set; }

    public void Add(ViewState s, float steering, LaneMatch? match)
    {
        if (!s.Connected || s.Paused || MathF.Abs(s.SpeedMs) < 0.5f) return;
        double now = _clock.Elapsed.TotalSeconds;
        if (now - _lastWrite < 0.1) return;
        _lastWrite = now;
        if (_writer == null)
        {
            Directory.CreateDirectory(Folder);
            FilePath = Path.Combine(Folder, $"drive_{DateTime.Now:yyyyMMdd_HHmmss}.csv");
            _writer = new StreamWriter(FilePath) { AutoFlush = false };
            _writer.WriteLine("t,x,y,z,heading_unit,speed_ms,steering,kind,name,lane,lanes,curve,offset_m,angle_deg");
        }
        var c = CultureInfo.InvariantCulture;
        string tail = ",none,,,,,,";
        if (match is LaneMatch m)
        {
            float cross = m.Direction.X * s.Forward.Y - m.Direction.Y * s.Forward.X;
            float angle = MathF.Atan2(cross, Vector2.Dot(m.Direction, s.Forward)) * 180 / MathF.PI;
            tail = m.Lane.Road is RoadShape road
                ? string.Create(c, $",road,{road.Look?.Token ?? Token.ToString(road.Road.RoadLook)},{m.Lane.Slot.Number},{m.Lane.Slot.Count},,{m.SignedOffset:0.000},{angle:0.00}")
                : string.Create(c, $",prefab,{Token.ToString(m.Lane.Prefab!.Model)},,,{m.Lane.CurveIndex},{m.SignedOffset:0.000},{angle:0.00}");
        }
        _writer.WriteLine(string.Create(c, $"{now:0.00},{s.X:0.00},{s.Y:0.00},{s.Z:0.00},{s.HeadingUnit:0.00000},{s.SpeedMs:0.00},{steering:0.0000}") + tail);
        if (++Rows % 50 == 0) _writer.Flush();
    }

    public void Dispose() => _writer?.Dispose();
}

internal sealed class LiveForm : Form
{
    private readonly LiveRenderer _renderer;
    private readonly TelemetryReader _telemetry = new();
    private readonly DriveRecorder _recorder = new();
    private readonly System.Windows.Forms.Timer _timer = new() { Interval = 33 };
    private ViewState _state = new(false, true, 13138, 0, 22409, 0, 0, 0);

    public LiveForm(LiveRenderer renderer)
    {
        _renderer = renderer;
        Text = "TruckPilot live map";
        ClientSize = new Size(900, 900);
        BackColor = Color.FromArgb(24, 26, 30);
        DoubleBuffered = true;
        StartPosition = FormStartPosition.CenterScreen;
        _timer.Tick += (_, _) =>
        {
            if (_telemetry.TryRead(out var t) && (t.PosX != 0 || t.PosZ != 0))
            {
                _state = new ViewState(true, t.Paused != 0, t.PosX, t.PosY, t.PosZ, t.Heading, t.Speed, t.NavigationSpeedLimit);
                _recorder.Add(_state, t.InputSteering, _renderer.Locate(_state));
            }
            Invalidate();
        };
        _timer.Start();
        MouseWheel += (_, e) => _renderer.PixelsPerMeter = Math.Clamp(_renderer.PixelsPerMeter * (e.Delta > 0 ? 1.25f : 0.8f), 0.05f, 40f);
        Resize += (_, _) => Invalidate();
    }

    protected override void OnPaint(PaintEventArgs e) =>
        _renderer.Draw(e.Graphics, ClientSize.Width, ClientSize.Height, _state, _recorder.Rows > 0 ? $"recording drive ({_recorder.Rows / 10} s)" : null);

    protected override void Dispose(bool disposing)
    {
        if (disposing) { _timer.Dispose(); _telemetry.Dispose(); _recorder.Dispose(); }
        base.Dispose(disposing);
    }
}

internal static class LiveCommand
{
    public static LaneMap LoadLanes(string gameDir)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var map = new GameMap();
        map.LoadArchive(Path.Combine(gameDir, "base_map.scs"));
        using var defs = new GameDefs(gameDir);
        var lanes = new LaneMap(map, defs);
        Console.WriteLine($"map loaded in {sw.ElapsedMilliseconds} ms: {lanes.Roads.Count} roads, {map.Prefabs.Count} junction prefabs, {lanes.Lanes.Count} lanes " +
                          $"({map.Failures.Count} sector failures, {defs.Problems.Count} definition problems)");
        return lanes;
    }

    public static int Run(string gameDir, string[] args)
    {
        var lanes = LoadLanes(gameDir);
        var renderer = new LiveRenderer(lanes);

        // live --snapshot <out.png> <x> <y> <z> <headingUnit> [pxPerMeter] [drive.csv]: one frame to a file (for checking without the game)
        if (args.Length >= 6 && args[1] == "--snapshot")
        {
            float F(int i) => float.Parse(args[i], CultureInfo.InvariantCulture);
            if (args.Length >= 8) renderer.PixelsPerMeter = F(7);
            if (args.Length >= 9)
            {
                // optional drive recording to overlay as dots
                var c = CultureInfo.InvariantCulture;
                renderer.Trace = DriveStatsCommand.ReadLines(args[8]).Skip(1).Select(l => l.Split(',')).Where(f => f.Length > 3)
                    .Select(f => new Vector2(float.Parse(f[1], c), float.Parse(f[3], c))).ToList();
            }
            var state = new ViewState(true, false, F(3), F(4), F(5), F(6), 22.2f, 22.2f);
            renderer.SavePng(args[2], 900, state);
            Console.WriteLine(LiveRenderer.Describe(renderer.Locate(state), state));
            return 0;
        }

        Console.WriteLine($"drive recordings go to {DriveRecorder.Folder}");
        Application.EnableVisualStyles();
        Application.Run(new LiveForm(renderer));
        return 0;
    }
}
