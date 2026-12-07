using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;
using TruckPilot.Map;
using TruckPilot.Map.Defs;

namespace TruckPilot.App;

internal enum IconKind { Wheel, Keys, Gauge, Speaker, Sliders, Expand, Shrink, Check }

/// <summary>The few line icons the app uses, drawn with the pen so they are sharp at any size.</summary>
internal static class Icons
{
    public static void Draw(Graphics g, IconKind kind, RectangleF r, Color color, float stroke)
    {
        using var pen = new Pen(color, stroke) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };
        float x = r.X, y = r.Y, w = r.Width, h = r.Height, cx = x + w / 2, cy = y + h / 2;
        switch (kind)
        {
            case IconKind.Wheel:
            {
                float rad = w * 0.42f;
                g.DrawEllipse(pen, cx - rad, cy - rad, 2 * rad, 2 * rad);
                g.DrawLine(pen, cx - rad, cy + h * 0.02f, cx + rad, cy + h * 0.02f);
                g.DrawLine(pen, cx, cy + h * 0.02f, cx, cy + rad);
                using var b = new SolidBrush(color);
                g.FillEllipse(b, cx - w * 0.11f, cy - w * 0.09f, w * 0.22f, w * 0.22f);
                break;
            }
            case IconKind.Keys:
            {
                using var path = Theme.Rounded(new RectangleF(x + w * 0.06f, y + h * 0.22f, w * 0.88f, h * 0.56f), w * 0.1f);
                g.DrawPath(pen, path);
                for (int i = 0; i < 4; i++) g.DrawLine(pen, x + w * (0.25f + 0.167f * i), y + h * 0.4f, x + w * (0.25f + 0.167f * i) + 0.01f, y + h * 0.4f);
                g.DrawLine(pen, x + w * 0.32f, y + h * 0.6f, x + w * 0.68f, y + h * 0.6f);
                break;
            }
            case IconKind.Gauge:
            {
                float rad = w * 0.42f;
                g.DrawArc(pen, cx - rad, cy - rad + h * 0.08f, 2 * rad, 2 * rad, 150, 240);
                g.DrawLine(pen, cx, cy + h * 0.08f, cx + w * 0.2f, cy - h * 0.14f);
                break;
            }
            case IconKind.Speaker:
            {
                var body = new[] { new PointF(x + w * 0.1f, y + h * 0.38f), new PointF(x + w * 0.28f, y + h * 0.38f), new PointF(x + w * 0.5f, y + h * 0.18f),
                    new PointF(x + w * 0.5f, y + h * 0.82f), new PointF(x + w * 0.28f, y + h * 0.62f), new PointF(x + w * 0.1f, y + h * 0.62f) };
                g.DrawPolygon(pen, body);
                g.DrawArc(pen, x + w * 0.42f, y + h * 0.3f, w * 0.3f, h * 0.4f, -55, 110);
                g.DrawArc(pen, x + w * 0.38f, y + h * 0.14f, w * 0.52f, h * 0.72f, -55, 110);
                break;
            }
            case IconKind.Sliders:
            {
                float[] rows = [0.25f, 0.5f, 0.75f], knobs = [0.66f, 0.34f, 0.58f];
                for (int i = 0; i < 3; i++)
                {
                    float ly = y + h * rows[i], kx = x + w * knobs[i];
                    g.DrawLine(pen, x + w * 0.1f, ly, kx - w * 0.1f, ly);
                    g.DrawLine(pen, kx + w * 0.1f, ly, x + w * 0.9f, ly);
                    g.DrawEllipse(pen, kx - w * 0.09f, ly - h * 0.09f, w * 0.18f, h * 0.18f);
                }
                break;
            }
            case IconKind.Expand:
            case IconKind.Shrink:
            {
                float a = w * 0.1f, b = w * 0.38f;
                bool o = kind == IconKind.Expand;
                foreach (var (sx, sy) in new[] { (-1f, -1f), (1f, -1f), (1f, 1f), (-1f, 1f) })
                {
                    float px = cx + sx * (o ? w * 0.4f : w * 0.12f), py = cy + sy * (o ? h * 0.4f : h * 0.12f);
                    float dx = o ? -sx : sx, dy = o ? -sy : sy;
                    g.DrawLines(pen, [new PointF(px, py + dy * (b - a)), new PointF(px, py), new PointF(px + dx * (b - a), py)]);
                }
                break;
            }
            case IconKind.Check:
                g.DrawLines(pen, [new PointF(x + w * 0.18f, y + h * 0.52f), new PointF(x + w * 0.42f, y + h * 0.74f), new PointF(x + w * 0.82f, y + h * 0.28f)]);
                break;
        }
    }
}

/// <summary>The left side of the window: the name, the pages, and how things stand with the game.</summary>
internal sealed class Sidebar : UiControl
{
    public static readonly (string Name, IconKind Icon)[] Items =
        [("Drive", IconKind.Wheel), ("Controls", IconKind.Keys), ("Driving", IconKind.Gauge), ("Sound", IconKind.Speaker), ("General", IconKind.Sliders)];

    private int _selected, _hover = -1;
    private string _status = "";
    private Color _dot;
    public event Action<int>? SelectedChanged;

    public Sidebar() { Cursor = Cursors.Default; }

    public int Selected { get => _selected; set { _selected = value; Invalidate(); } }

    public void SetStatus(string text, Color dot)
    {
        if (text == _status && dot == _dot) return;
        _status = text; _dot = dot;
        Invalidate();
    }

    private RectangleF ItemRect(int i) => new(S(10), S(70) + i * S(40), Width - S(20), S(36));

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        g.Clear(c.Sidebar);
        using (var edge = new Pen(c.Border)) g.DrawLine(edge, Width - 1, 0, Width - 1, Height);
        Icons.Draw(g, IconKind.Wheel, new RectangleF(S(20), S(23), S(20), S(20)), c.Accent, S(2f));
        Theme.Text(g, "TruckPilot", Theme.Brand, c.Text, new Rectangle(Si(48), Si(18), Width - Si(56), Si(30)));

        for (int i = 0; i < Items.Length; i++)
        {
            var r = ItemRect(i);
            bool on = i == _selected;
            if (on) Theme.Fill(g, c.Selected, r, S(7));
            else if (i == _hover) Theme.Fill(g, Toggle.Blend(c.Sidebar, c.Selected, 0.6f), r, S(7));
            Icons.Draw(g, Items[i].Icon, new RectangleF(r.X + S(12), r.Y + (r.Height - S(18)) / 2, S(18), S(18)), on ? c.Accent : c.SubText, S(1.6f));
            Theme.Text(g, Items[i].Name, on ? Theme.Strong : Theme.Body, on ? c.Text : c.SubText, Rectangle.Round(new RectangleF(r.X + S(40), r.Y, r.Width - S(44), r.Height)));
        }

        if (_status.Length > 0)
        {
            var box = new Rectangle(Si(22), Height - Si(52), Width - Si(34), Si(40));
            using var b = new SolidBrush(_dot);
            float d = S(8);
            g.FillEllipse(b, box.X, box.Y + (Si(20) - d) / 2, d, d);
            TextRenderer.DrawText(g, _status, Theme.Small, new Rectangle(box.X + Si(16), box.Y + Si(2), box.Width - Si(16), box.Height), c.SubText, TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
        }
    }

    private int At(Point p)
    {
        for (int i = 0; i < Items.Length; i++) if (ItemRect(i).Contains(p)) return i;
        return -1;
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        int h = At(e.Location);
        Cursor = h >= 0 ? Cursors.Hand : Cursors.Default;
        if (h != _hover) { _hover = h; Invalidate(); }
        base.OnMouseMove(e);
    }

    protected override void OnMouseLeave(EventArgs e) { _hover = -1; base.OnMouseLeave(e); }

    protected override void OnMouseClick(MouseEventArgs e)
    {
        int i = At(e.Location);
        if (i >= 0 && i != _selected) { _selected = i; Invalidate(); SelectedChanged?.Invoke(i); }
        base.OnMouseClick(e);
    }
}

/// <summary>The driving view inside the window, with a button for full screen in the corner.</summary>
internal sealed class DriveSurface : Control
{
    private DriveView? _view;
    private Autopilot? _autopilot;
    private string _message = "Loading the map", _detail = "";
    private bool _hoverButton;
    public bool Fullscreen;
    public event Action? FullscreenClicked;

    public DriveSurface()
    {
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw | ControlStyles.Opaque, true);
        Theme.Changed += ThemeChanged;
    }

    public void Attach(DriveView view, Autopilot autopilot)
    {
        _view = view; _autopilot = autopilot;
        ThemeChanged();
    }

    public void Waiting(string message, string detail = "") { _message = message; _detail = detail; Invalidate(); }

    private void ThemeChanged()
    {
        if (_view != null) _view.Colors = Theme.C.IsDark ? DriveView.Dark : DriveView.Light;
        Invalidate();
    }

    private float S(float v) => v * DeviceDpi / 96f;
    private RectangleF ButtonRect => new(Width - S(52), Height - S(52), S(36), S(36));

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        if (_view == null || _autopilot == null)
        {
            Theme.Prepare(g);
            g.Clear(Theme.C.IsDark ? DriveView.Dark.Back : DriveView.Light.Back);
            var r = ClientRectangle;
            int mid = r.Height / 2;
            Theme.Text(g, _message, Theme.Title, Theme.C.Text, new Rectangle(0, mid - (int)S(40), r.Width, (int)S(40)), TextFormatFlags.HorizontalCenter | TextFormatFlags.Bottom | TextFormatFlags.NoPrefix);
            if (_detail.Length > 0)
                Theme.Text(g, _detail, Theme.Body, Theme.C.SubText, new Rectangle((int)S(40), mid + (int)S(8), r.Width - (int)S(80), (int)S(60)), TextFormatFlags.HorizontalCenter | TextFormatFlags.Top | TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
            return;
        }
        _view.ShowKeyHint = true;
        _view.Draw(g, Width, Height, _autopilot.Snapshot());

        // full screen button, bottom right: quiet until the mouse is near
        var b = ButtonRect;
        Theme.Prepare(g);
        if (_hoverButton) Theme.Fill(g, Color.FromArgb(Theme.C.IsDark ? 40 : 22, Theme.C.IsDark ? Color.White : Color.Black), b, S(8));
        Icons.Draw(g, Fullscreen ? IconKind.Shrink : IconKind.Expand, RectangleF.Inflate(b, -S(10), -S(10)),
            _hoverButton ? Theme.C.Text : Color.FromArgb(150, Theme.C.SubText), S(1.7f));
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        bool over = ButtonRect.Contains(e.Location);
        if (over != _hoverButton) { _hoverButton = over; Cursor = over ? Cursors.Hand : Cursors.Default; Invalidate(); }
        base.OnMouseMove(e);
    }

    protected override void OnMouseLeave(EventArgs e) { _hoverButton = false; Invalidate(); base.OnMouseLeave(e); }

    protected override void OnMouseClick(MouseEventArgs e)
    {
        if (ButtonRect.Contains(e.Location)) FullscreenClicked?.Invoke();
        base.OnMouseClick(e);
    }

    protected override void OnMouseDoubleClick(MouseEventArgs e) { if (!ButtonRect.Contains(e.Location)) FullscreenClicked?.Invoke(); base.OnMouseDoubleClick(e); }

    protected override void Dispose(bool disposing) { if (disposing) Theme.Changed -= ThemeChanged; base.Dispose(disposing); }
}

/// <summary>
/// The TruckPilot window: a sidebar with the pages (Drive, Controls, Driving, Sound, General) and the page on the
/// right. The driving view can go full screen (F11, the corner button or a double click; Escape comes back).
/// On the first start (or when the game cannot be found) the setup runs instead.
/// </summary>
internal sealed class MainForm : Form
{
    private readonly Sidebar _sidebar = new();
    private readonly UiPanel _content = new(c => c.Window);
    private readonly DriveSurface _drive = new() { Dock = DockStyle.Fill };
    private readonly Control[] _pages;
    private readonly GeneralPage _general;
    private SetupFlow? _setup;
    internal SetupFlow? Setup => _setup;
    internal bool MapReady => _autopilot != null;
    private Autopilot? _autopilot;
    private DriveView? _view;
    private bool _loading;
    private string? _loadedFrom;
    private readonly System.Windows.Forms.Timer _frame = new() { Interval = 16 }, _slow = new() { Interval = 1000 };
    private bool _fullscreen;
    private FormWindowState _restoreState;
    private Rectangle _restoreBounds;

    public MainForm()
    {
        Text = "TruckPilot";
        try { Icon = Icon.ExtractAssociatedIcon(Environment.ProcessPath!); } catch { }
        AutoScaleMode = AutoScaleMode.None;
        float k = DeviceDpi / 96f;
        ClientSize = new Size((int)(1180 * k), (int)(740 * k));
        MinimumSize = new Size((int)(860 * k), (int)(560 * k));
        StartPosition = FormStartPosition.CenterScreen;
        KeyPreview = true;
        Font = Theme.Body;

        ApplyTheme();
        _sidebar.Dock = DockStyle.Left;
        _sidebar.Width = (int)(210 * k);
        _content.Dock = DockStyle.Fill;
        _general = new GeneralPage(() => _autopilot?.Wheel);
        _general.RunSetup += ShowSetup;
        _general.GameFolderChanged += StartLoading;
        _pages = [_drive, new ControlsPage(), new DrivingPage(), new SoundPage(), _general];
        foreach (var p in _pages) { p.Dock = DockStyle.Fill; p.Visible = false; _content.Controls.Add(p); }
        _drive.FullscreenClicked += ToggleFullscreen;
        _sidebar.SelectedChanged += ShowPage;
        Controls.Add(_content);
        Controls.Add(_sidebar);
        ShowPage(0);

        Settings.Changed += OnSettingsChanged;
        KeyChip.WheelButtonSource = () => _autopilot?.Wheel?.AnyButton() ?? -1;

        _frame.Tick += (_, _) =>
        {
            if (_autopilot == null) return;
            _autopilot.HotkeysPaused = KeyChip.AnyCapturing;
            Sounds.Play(_autopilot.TakeChime());
            if (_drive.Visible && WindowState != FormWindowState.Minimized) _drive.Invalidate();
        };
        _slow.Tick += (_, _) => SlowTick();
        _frame.Start(); _slow.Start();

        if (!Settings.Current.SetupDone || GameFolder.Find() == null) ShowSetup();
        StartLoading();
        SlowTick();
    }

    protected override void OnHandleCreated(EventArgs e) { base.OnHandleCreated(e); Theme.TitleBar(this); }

    private void OnSettingsChanged()
    {
        if (InvokeRequired) { BeginInvoke(OnSettingsChanged); return; }
        ApplyTheme();
    }

    private void ApplyTheme()
    {
        Theme.Apply(Settings.Current.DarkNow);
        BackColor = Theme.C.Window;
        Theme.TitleBar(this);
    }

    internal void ShowPage(int index)
    {
        for (int i = 0; i < _pages.Length; i++) _pages[i].Visible = i == index;
        _sidebar.Selected = index;
        if (_pages[index] is Page p) p.Tick();
    }

    /// <summary>Loads the map from the game (in the background) and starts the autopilot, once per game folder.</summary>
    private void StartLoading()
    {
        string? dir = GameFolder.Find();
        if (dir == null) { _drive.Waiting("Euro Truck Simulator 2 not found", "Choose the game's folder under General."); return; }
        if (_loading || dir == _loadedFrom) return;
        _loading = true;
        _drive.Waiting("Loading the map", "Reading the roads from the game's files. This takes a few seconds.");
        var thread = new Thread(() =>
        {
            try
            {
                var gameMap = new GameMap();
                gameMap.LoadGame(dir);
                LaneMap lanes;
                using (var defs = new GameDefs(dir)) lanes = new LaneMap(gameMap, defs);
                BeginInvoke(() => Loaded(dir, lanes));
            }
            catch (Exception ex)
            {
                BeginInvoke(() => { _loading = false; _drive.Waiting("Could not read the map", ex.Message); });
            }
        }) { IsBackground = true, Name = "map loading" };
        thread.Start();
    }

    private void Loaded(string dir, LaneMap lanes)
    {
        _loading = false;
        _loadedFrom = dir;
        _autopilot?.Dispose();
        _view?.Dispose();
        _view = new DriveView(lanes);
        _autopilot = new Autopilot(lanes);
        _autopilot.AttachWindow(Handle);
        _drive.Attach(_view, _autopilot);
    }

    private void SlowTick()
    {
        var c = Theme.C;
        string? game = GameFolder.Find();
        if (game == null) _sidebar.SetStatus("Game not found", c.Bad);
        else if (_autopilot == null) _sidebar.SetStatus("Loading the map", c.SubText);
        else
        {
            var plugin = Installer.PluginStatus(game);
            var s = _autopilot.Snapshot();
            if (plugin == PluginState.Missing) _sidebar.SetStatus("Game plugin not installed", c.Bad);
            else if (plugin == PluginState.Outdated && !s.Connected) _sidebar.SetStatus("Game plugin needs an update", c.Warn);
            else if (s.Engaged) _sidebar.SetStatus("TruckPilot is driving", c.Accent);
            else if (s.Connected) _sidebar.SetStatus(s.Paused ? "Game paused" : "Connected to the game", c.Good);
            else _sidebar.SetStatus("Waiting for the game", c.SubText);
        }
        foreach (var p in _pages) if (p.Visible && p is Page page) page.Tick();
        _setup?.Tick();
    }

    // ---- setup ----

    internal void ShowSetup()
    {
        if (_fullscreen) ToggleFullscreen();
        _setup?.Dispose();
        _setup = new SetupFlow(() => _autopilot?.Wheel) { Dock = DockStyle.Fill };
        _setup.GameFolderChanged += StartLoading;
        _setup.Finished += () =>
        {
            Settings.Update(s => s.SetupDone = true);
            Controls.Remove(_setup);
            _setup.Dispose();
            _setup = null;
            _sidebar.Visible = _content.Visible = true;
            ShowPage(0);
            StartLoading();
        };
        _sidebar.Visible = _content.Visible = false;
        Controls.Add(_setup);
        _setup.BringToFront();
    }

    // ---- full screen ----

    private void ToggleFullscreen()
    {
        if (_setup != null) return;
        _fullscreen = !_fullscreen;
        SuspendLayout();
        if (_fullscreen)
        {
            _restoreState = WindowState;
            _restoreBounds = WindowState == FormWindowState.Normal ? Bounds : RestoreBounds;
            ShowPage(0);
            _sidebar.Visible = false;
            WindowState = FormWindowState.Normal;
            FormBorderStyle = FormBorderStyle.None;
            WindowState = FormWindowState.Maximized;
        }
        else
        {
            FormBorderStyle = FormBorderStyle.Sizable;
            WindowState = FormWindowState.Normal;
            Bounds = _restoreBounds;
            WindowState = _restoreState;
            _sidebar.Visible = true;
        }
        _drive.Fullscreen = _fullscreen;
        ResumeLayout();
        Theme.TitleBar(this);
    }

    protected override void OnKeyDown(KeyEventArgs e)
    {
        if (!KeyChip.AnyCapturing)
        {
            if (e.KeyCode == Keys.F11) { ToggleFullscreen(); e.Handled = true; }
            else if (e.KeyCode == Keys.Escape && _fullscreen) { ToggleFullscreen(); e.Handled = true; }
        }
        base.OnKeyDown(e);
    }

    protected override void OnFormClosing(FormClosingEventArgs e)
    {
        // Release the wheel motor BEFORE the window closes and returns focus to ETS2 so the game is not blocked by Exclusive priority.
        _autopilot?.ReleaseWheel();
        base.OnFormClosing(e);
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            Settings.Changed -= OnSettingsChanged;
            _frame.Dispose(); _slow.Dispose();
            _autopilot?.Dispose();
            _view?.Dispose();
        }
        base.Dispose(disposing);
    }
}
