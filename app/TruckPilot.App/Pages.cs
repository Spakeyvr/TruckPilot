using System.Diagnostics;
using System.Drawing;
using System.Windows.Forms;

namespace TruckPilot.App;

/// <summary>Something on a page whose height depends on the width it gets.</summary>
internal interface IMeasured { int HeightFor(int width); }

/// <summary>
/// A settings page: a title, then sections of rows, one column at most 720 px wide, scrolling when it does not fit.
/// </summary>
internal class Page : UiPanel
{
    private readonly List<Control> _blocks = new();

    public Page(string title, string? subtitle = null) : base(c => c.Window)
    {
        AutoScroll = true;
        Add(new PageTitle(title, subtitle));
    }

    protected T Add<T>(T block) where T : Control
    {
        _blocks.Add(block);
        Controls.Add(block);
        return block;
    }

    protected Card Section(string? label = null) => Add(new Card(label));
    protected Paragraph Note(string text) => Add(new Paragraph(text));

    /// <summary>Called about once a second while the page is shown, for live states.</summary>
    public virtual void Tick() { }

    protected override void OnLayout(LayoutEventArgs e)
    {
        int left = Si(40);
        int width = Math.Max(Si(380), Math.Min(ClientSize.Width - 2 * left, Si(720)));
        int y = Si(30) + AutoScrollPosition.Y;
        foreach (var b in _blocks)
        {
            if (!b.Visible) continue;
            int h = b is IMeasured m ? m.HeightFor(width) : b.Height;
            b.SetBounds(left, y, b is IMeasured ? width : b.Width, h);
            y += h + (b is PageTitle ? Si(18) : Si(22));
        }
        var min = new Size(0, y - AutoScrollPosition.Y + Si(10));
        if (AutoScrollMinSize != min) AutoScrollMinSize = min;
        base.OnLayout(e);
    }
}

/// <summary>The page's title and a line under it.</summary>
internal sealed class PageTitle : Control, IMeasured
{
    private readonly string _title;
    private readonly string? _subtitle;

    public PageTitle(string title, string? subtitle)
    {
        _title = title; _subtitle = subtitle;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
        Theme.Changed += Invalidate;
    }

    public int HeightFor(int width)
    {
        int h = Theme.Measure(_title, Theme.Title).Height;
        if (_subtitle != null) h += Theme.Measure(_subtitle, Theme.Body, width).Height + (int)(6 * DeviceDpi / 96f);
        return h;
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        e.Graphics.Clear(Theme.C.Window);
        int th = Theme.Measure(_title, Theme.Title).Height;
        Theme.Text(e.Graphics, _title, Theme.Title, Theme.C.Text, new Rectangle(-2, 0, Width, th));
        if (_subtitle != null)
            TextRenderer.DrawText(e.Graphics, _subtitle, Theme.Body, new Rectangle(0, th + (int)(6 * DeviceDpi / 96f), Width, Height), Theme.C.SubText, TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
    }

    protected override void Dispose(bool disposing) { if (disposing) Theme.Changed -= Invalidate; base.Dispose(disposing); }
}

/// <summary>Plain text on the page.</summary>
internal sealed class Paragraph : Control, IMeasured
{
    public Paragraph(string text)
    {
        Text = text;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
        Theme.Changed += Invalidate;
    }

    public int HeightFor(int width) => Theme.Measure(Text, Theme.Body, width).Height;

    protected override void OnTextChanged(EventArgs e) { Parent?.PerformLayout(); Invalidate(); base.OnTextChanged(e); }

    protected override void OnPaint(PaintEventArgs e)
    {
        e.Graphics.Clear(Parent is UiPanel p ? p.Fill : Theme.C.Window);
        TextRenderer.DrawText(e.Graphics, Text, Theme.Body, ClientRectangle, Theme.C.SubText, TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
    }

    protected override void Dispose(bool disposing) { if (disposing) Theme.Changed -= Invalidate; base.Dispose(disposing); }
}

/// <summary>A section: a small label, then a rounded box of rows with thin lines between them.</summary>
internal sealed class Card : UiPanel, IMeasured
{
    private readonly string? _label;
    private readonly List<Row> _rows = new();

    public Card(string? label) : base(c => c.Window) { _label = label; }

    private int LabelHeight => _label == null ? 0 : Theme.Measure(_label, Theme.Section).Height + Si(8);

    public Row Add(Row row)
    {
        _rows.Add(row);
        Controls.Add(row);
        return row;
    }

    private int CardInset => Si(4);

    public int HeightFor(int width)
    {
        int h = LabelHeight + 2 * CardInset;
        foreach (var r in _rows) if (r.Visible) h += r.HeightFor(width - 2) + 1;
        return h + 1;
    }

    protected override void OnLayout(LayoutEventArgs e)
    {
        int y = LabelHeight + 1 + CardInset;
        foreach (var r in _rows)
        {
            if (!r.Visible) continue;
            int h = r.HeightFor(Width - 2);
            r.SetBounds(1, y, Width - 2, h);
            y += h + 1;
        }
        base.OnLayout(e);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        Theme.Prepare(g);
        g.Clear(Theme.C.Window);
        if (_label != null) Theme.Text(g, _label, Theme.Section, Theme.C.SubText, new Rectangle(Si(2), 0, Width, LabelHeight - Si(8)));
        var box = new RectangleF(0.5f, LabelHeight + 0.5f, Width - 1, Height - LabelHeight - 1);
        Theme.Fill(g, Theme.C.Surface, box, S(8));
        Theme.Stroke(g, Theme.C.Border, box, S(8));
        using var line = new Pen(Theme.C.Border);
        var visible = _rows.Where(r => r.Visible).ToList();
        for (int i = 0; i + 1 < visible.Count; i++) g.DrawLine(line, Si(16), visible[i].Bottom, Width - Si(16), visible[i].Bottom);
    }
}

/// <summary>A setting: what it is on the left, what changes it on the right.</summary>
internal sealed class Row : UiPanel, IMeasured
{
    private string _title, _description;
    private readonly Control[] _editors;

    public Row(string title, string? description, params Control[] editors) : base(c => c.Surface)
    {
        _title = title; _description = description ?? "";
        _editors = editors;
        foreach (var c in editors) Controls.Add(c);
    }

    public string Title { get => _title; set { if (_title == value) return; _title = value; Invalidate(); } }

    public string Description
    {
        get => _description;
        set { if (_description == value) return; _description = value; Parent?.Parent?.PerformLayout(); Parent?.PerformLayout(); Invalidate(); }
    }

    /// <summary>The colour of a status dot before the description (Color.Empty = none).</summary>
    public Color Dot { get; set; } = Color.Empty;

    private int EditorsWidth => _editors.Where(c => c.Visible).Sum(c => c.Width + Si(8));
    private int TextWidth(int width) => Math.Max(Si(120), width - Si(32) - EditorsWidth - Si(12));

    public int HeightFor(int width)
    {
        int tw = TextWidth(width);
        int h = Theme.Measure(_title, Theme.Body, tw).Height;
        if (_description.Length > 0) h += Si(2) + Theme.Measure(_description, Theme.Small, tw - (Dot.IsEmpty ? 0 : Si(14))).Height;
        int editors = _editors.Length == 0 ? 0 : _editors.Max(c => c.Height);
        return Math.Max(Si(56), Math.Max(h, editors) + Si(26));
    }

    protected override void OnLayout(LayoutEventArgs e)
    {
        int x = Width - Si(16);
        foreach (var c in _editors.Reverse())
        {
            if (!c.Visible) continue;
            x -= c.Width;
            c.Location = new Point(x, (Height - c.Height) / 2);
            x -= Si(8);
        }
        base.OnLayout(e);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        Theme.Prepare(g);
        g.Clear(Theme.C.Surface);
        int tw = TextWidth(Width);
        int descW = tw - (Dot.IsEmpty ? 0 : Si(14));
        int th = Theme.Measure(_title, Theme.Body, tw).Height;
        int dh = _description.Length > 0 ? Si(2) + Theme.Measure(_description, Theme.Small, descW).Height : 0;
        int y = (Height - th - dh) / 2;
        TextRenderer.DrawText(g, _title, Theme.Body, new Rectangle(Si(16), y, tw, th), Theme.C.Text, TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
        if (_description.Length > 0)
        {
            int x = Si(16);
            if (!Dot.IsEmpty)
            {
                using var b = new SolidBrush(Dot);
                float d = S(7);
                g.FillEllipse(b, x, y + th + Si(2) + (Theme.Small.Height - d) / 2 + S(1), d, d);
                x += Si(14);
            }
            TextRenderer.DrawText(g, _description, Theme.Small, new Rectangle(x, y + th + Si(2), tw - (x - Si(16)), dh), Theme.C.SubText, TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// The pages

internal sealed class ControlsPage : Page
{
    private static readonly (BindAction Action, string Title, string About)[] Actions =
    [
        (BindAction.Engage, "TruckPilot on / off", "Starts steering and speed control in the lane you are in, or hands back."),
        (BindAction.SpeedDown, "Set speed down", "5 km/h slower."),
        (BindAction.SpeedUp, "Set speed up", "5 km/h faster."),
        (BindAction.AllOff, "Everything off", "Hands back at once, also in the middle of a lane change."),
        (BindAction.Navigation, "Navigation on / off", "Follow the active GPS route, or go straight on at junctions."),
        (BindAction.WheelMotor, "Wheel motor on / off", "Whether TruckPilot turns your force feedback wheel while it steers."),
    ];

    private readonly Dictionary<BindAction, (KeyChip Key, KeyChip Button)> _chips = new();

    public ControlsPage() : base("Controls", "Click a key or button, then press the one you want. Escape cancels, Backspace clears. Keys work while the game has the focus.")
    {
        var card = Section("Keys and wheel buttons");
        foreach (var (action, title, about) in Actions)
        {
            var b = Settings.Current.KeyFor(action);
            var key = new KeyChip(b, wheel: false);
            var button = new KeyChip(b, wheel: true);
            key.Changed += next => Set(action, next);
            button.Changed += next => Set(action, next);
            _chips[action] = (key, button);
            card.Add(new Row(title, about, key, button));
        }
        Note("Lane changes use the game's own blinker keys. Braking or turning the wheel always takes over from TruckPilot.");
        var reset = Add(new UiButton("Reset to defaults"));
        reset.Click += (_, _) =>
        {
            Settings.Update(s => s.Keys = Settings.DefaultKeys());
            ShowAll();
        };
    }

    private void Set(BindAction action, Binding next)
    {
        Settings.Update(s =>
        {
            // one key or button does one thing: take it away from any other action
            foreach (var other in s.Keys.Keys.ToList())
            {
                if (other == action) continue;
                var o = s.Keys[other];
                if (next.Key != 0 && o.Key == next.Key) o = o with { Key = 0 };
                if (next.WheelButton >= 0 && o.WheelButton == next.WheelButton) o = o with { WheelButton = -1 };
                s.Keys[other] = o;
            }
            s.Keys[action] = next;
        });
        ShowAll();
    }

    private void ShowAll()
    {
        foreach (var (action, (key, button)) in _chips)
        {
            var b = Settings.Current.KeyFor(action);
            key.Binding = b; button.Binding = b;
        }
    }
}

internal sealed class DrivingPage : Page
{
    public DrivingPage() : base("Driving")
    {
        var s = Settings.Current;
        var nav = Section("Navigate on Autopilot");
        var navOn = new Toggle(s.NavigationOnStart);
        navOn.Changed += on => Settings.Update(x => x.NavigationOnStart = on);
        nav.Add(new Row("Navigation on at start", "Follow the active GPS route (jobs, pickups, and map waypoints) from the start. The navigation key switches it while driving.", navOn));
        var lanes = new Toggle(s.RouteLaneChanges);
        lanes.Changed += on => Settings.Update(x => x.RouteLaneChanges = on);
        nav.Add(new Row("Change lanes for the route", "On motorways TruckPilot moves over for exits and forks by itself. Off: it tells you which lane to take.", lanes));

        var speed = Section("Speed");
        var offset = new Stepper(s.SpeedOffsetKmh, -20, 20, 5, v => v == 0 ? "Limit" : $"{v:+0;-0} km/h");
        offset.Changed += v => Settings.Update(x => x.SpeedOffsetKmh = v);
        speed.Add(new Row("Set speed", "When switching on: the speed limit, or this much above or below it.", offset));
        var follow = new Segmented(["Near", "Normal", "Far"], (int)s.Following);
        follow.Changed += i => Settings.Update(x => x.Following = (FollowDistance)i);
        speed.Add(new Row("Following distance", "The gap kept to the vehicle ahead: 1.6, 2.2 or 3 seconds.", follow));

        var safety = Section("Driver monitoring");
        var nag = new Toggle(s.HandsOnWheelNag);
        nag.Changed += on => Settings.Update(x => x.HandsOnWheelNag = on);
        safety.Add(new Row("Hands-on-wheel reminder", "Simulates Autopilot's \"Apply slight turning force to steering wheel\" alert. Rest light pressure on the wheel or adjust set speed to clear it.", nag));
    }
}

internal sealed class SoundPage : Page
{
    private readonly Select _pack;
    private readonly Row _packRow;
    private string[] _packs = [];
    private bool _downloading;
    private const string PackHint = "Packs are folders in Documents\\TruckPilot\\SoundPacks.";

    public SoundPage() : base("Sound")
    {
        var s = Settings.Current;
        var card = Section("Sounds");
        _pack = new Select([], 0, 220);
        _pack.Changed += i => PickPack(i == 0 ? "default" : _packs[i - 1]);
        _packRow = card.Add(new Row("Sound pack", PackHint, _pack));
        static string VolText(float v) => v <= 0.005f ? "Muted" : $"{MathF.Round(v * 100f):0}%";
        var volume = new Slider(s.Volume);
        var volRow = card.Add(new Row("Volume", VolText(s.Volume), volume));
        volume.Moved += v => { volRow.Description = VolText(v); Sounds.SetVolume(v); };
        volume.Committed += v => { volRow.Description = VolText(v); Settings.Update(x => x.Volume = v); Sounds.SetVolume(v); Sounds.Play(SoundEvent.Engage); };

        var play = new UiButton("Play");
        int next = 0;
        (SoundEvent Event, string Label)[] samples =
        [
            (SoundEvent.Engage, "Engage"),
            (SoundEvent.NoaEngage, "Navigate on Autopilot"),
            (SoundEvent.NoaEnding, "Navigation ending"),
            (SoundEvent.Arrived, "Arrived"),
            (SoundEvent.NagBeep, "Hands-on-wheel chime"),
            (SoundEvent.Disengage, "Disengage"),
            (SoundEvent.TakeOver, "Take over alarm"),
        ];
        var tryRow = card.Add(new Row("Try the sounds", "Plays them one after another.", play));
        play.Click += (_, _) =>
        {
            var (ev, label) = samples[next];
            tryRow.Description = $"Playing: {label}";
            Sounds.Play(ev);
            next = (next + 1) % samples.Length;
        };
        var open = new UiButton("Open folder");
        open.Click += (_, _) =>
        {
            try { Directory.CreateDirectory(Sounds.PacksFolder); Sounds.WriteHelpFiles(force: false); Process.Start(new ProcessStartInfo(Sounds.PacksFolder) { UseShellExecute = true }); }
            catch (Exception ex) { MessageBox.Show(ex.Message, "TruckPilot"); }
        };
        card.Add(new Row("Make your own", "The folder has the built-in sounds as a template and a README.", open));
        LoadPacks();
    }

    private void LoadPacks()
    {
        // Tesla comes second, also before it has been downloaded.
        _packs = [TeslaSounds.PackName, .. Sounds.Packs().Where(p => !IsTesla(p))];
        int at = Array.FindIndex(_packs, p => string.Equals(p, Settings.Current.SoundPack, StringComparison.OrdinalIgnoreCase));
        if (at == 0 && !TeslaSounds.Installed) at = -1;                      // the pack was deleted: the built-in sounds are playing
        _pack.SetItems(["Built-in", .. _packs.Select(p => IsTesla(p) && !TeslaSounds.Installed ? "Tesla (download)" : p)], at + 1);
    }

    private static bool IsTesla(string pack) => string.Equals(pack, TeslaSounds.PackName, StringComparison.OrdinalIgnoreCase);

    private async void PickPack(string pack)
    {
        if (_downloading) { LoadPacks(); return; }
        _packRow.Description = PackHint;
        if (IsTesla(pack) && !TeslaSounds.Installed)
        {
            _downloading = true;
            _packRow.Description = "Downloading the sounds from tesla.com...";
            string? error = await TeslaSounds.Install();
            _downloading = false;
            if (IsDisposed) return;
            _packRow.Description = error ?? PackHint;
            if (error != null) { LoadPacks(); return; }
        }
        Settings.Update(x => x.SoundPack = pack);
        Sounds.Reload();
        Sounds.Play(SoundEvent.Engage);
        LoadPacks();
    }

    protected override void OnVisibleChanged(EventArgs e) { if (Visible) LoadPacks(); base.OnVisibleChanged(e); }
}

internal sealed class GeneralPage : Page
{
    private readonly Row _folder, _plugin, _wheel, _motor;
    private readonly UiButton _install, _remove;
    private readonly Func<WheelFeedback?> _wheelSource;
    private bool _pluginBusy;
    private string? _lastDir, _lastWheelTitle, _lastWheelDesc;
    private PluginState _lastPluginState = (PluginState)(-1);
    public event Action? RunSetup;
    public event Action? GameFolderChanged;

    public GeneralPage(Func<WheelFeedback?> wheel) : base("General")
    {
        _wheelSource = wheel;
        var s = Settings.Current;
        var look = Section("Appearance");
        var theme = new Segmented(["System", "Dark", "Light"], (int)s.Theme);
        theme.Changed += i => Settings.Update(x => x.Theme = (ThemeChoice)i);
        look.Add(new Row("Theme", "The app and the driving view.", theme));
        var roadVis = new Segmented(["Off-highway", "Always", "Off"], (int)s.RoadSurfaces);
        roadVis.Changed += i => Settings.Update(x => x.RoadSurfaces = (RoadSurfaceMode)i);
        look.Add(new Row("Road surfaces", "Show filled roads, curbs, stop lines and turn arrows in towns and intersections.", roadVis));
        var onTop = new Toggle(s.AlwaysOnTop);
        onTop.Changed += on => Settings.Update(x => x.AlwaysOnTop = on);
        look.Add(new Row("Always on top", "Keeps TruckPilot visible above borderless-windowed games.", onTop));

        var game = Section("Game");
        var change = new UiButton("Change");
        change.Click += (_, _) => ChooseFolder();
        _folder = game.Add(new Row("Euro Truck Simulator 2", "", change));
        _install = new UiButton("Install", primary: true);
        _install.Click += (_, _) => InstallPlugin();
        _remove = new UiButton("Remove");
        _remove.Click += (_, _) => RemovePlugin();
        _plugin = game.Add(new Row("Game plugin", "", _remove, _install));

        var wheelCard = Section("Steering wheel");
        _wheel = wheelCard.Add(new Row("Wheel", ""));
        var motor = new Toggle(s.WheelMotorOnStart);
        motor.Changed += on => Settings.Update(x => x.WheelMotorOnStart = on);
        _motor = wheelCard.Add(new Row("Wheel motor on at start", "TruckPilot turns a force feedback wheel while it steers. The wheel motor key switches it while driving.", motor));
        static string StrengthText(float v) => $"{MathF.Round(v * 100f):0}% — lower this on strong direct-drive wheels.";
        var strength = new Slider((s.WheelMotorStrength - 0.1f) / 0.9f);
        var strengthRow = wheelCard.Add(new Row("Wheel motor strength", StrengthText(s.WheelMotorStrength), strength));
        strength.Moved += v => strengthRow.Description = StrengthText(Math.Clamp(0.1f + 0.9f * v, 0.1f, 1.0f));
        strength.Committed += v =>
        {
            float scaled = MathF.Round(Math.Clamp(0.1f + 0.9f * v, 0.1f, 1.0f) * 100f) / 100f;
            strengthRow.Description = StrengthText(scaled);
            Settings.Update(x => x.WheelMotorStrength = scaled);
        };

        var about = Section("About");
        var openData = new UiButton("Open folder");
        openData.Click += (_, _) =>
        {
            try { Directory.CreateDirectory(Settings.Folder); Process.Start(new ProcessStartInfo(Settings.Folder) { UseShellExecute = true }); }
            catch (Exception ex) { MessageBox.Show(FindForm(), ex.Message, "TruckPilot"); }
        };
        var setup = new UiButton("Run setup again");
        setup.Click += (_, _) => RunSetup?.Invoke();
        about.Add(new Row($"TruckPilot {Installer.Version}", $"Settings and drive logs are in {Settings.Folder}.", openData, setup));
        var licenses = new UiButton("Licenses");
        licenses.Click += (_, _) => ShowLicenses();
        about.Add(new Row("Third-party licenses", "Open-source libraries included in TruckPilot.", licenses));
        Tick();
    }

    private void ShowLicenses()
    {
        string text;
        try
        {
            using var stream = typeof(GeneralPage).Assembly.GetManifestResourceStream("THIRD-PARTY-NOTICES.txt");
            using var reader = stream != null ? new StreamReader(stream) : null;
            text = reader?.ReadToEnd() ?? "License notices could not be loaded.";
        }
        catch (Exception ex) { text = $"License notices could not be loaded: {ex.Message}"; }

        var c = Theme.C;
        using var dlg = new Form
        {
            Text = "Third-party licenses",
            StartPosition = FormStartPosition.CenterParent,
            Size = new Size(720, 560),
            MinimumSize = new Size(480, 360),
            BackColor = c.Window,
            ForeColor = c.Text,
            Font = Theme.Body,
            ShowInTaskbar = false,
        };
        dlg.HandleCreated += (_, _) => Theme.TitleBar(dlg);
        var box = new TextBox
        {
            Multiline = true,
            ReadOnly = true,
            ScrollBars = ScrollBars.Vertical,
            WordWrap = true,
            BorderStyle = BorderStyle.FixedSingle,
            BackColor = c.Surface,
            ForeColor = c.Text,
            Font = new Font("Consolas", 9.5f),
            Dock = DockStyle.Fill,
            Text = text.Replace("\r\n", "\n").Replace("\n", Environment.NewLine),
        };
        box.SelectionStart = 0;
        box.SelectionLength = 0;
        var close = new Button { Text = "Close", DialogResult = DialogResult.Cancel, Visible = false };
        dlg.CancelButton = close;
        var pad = new Panel { Dock = DockStyle.Fill, Padding = new Padding(16), BackColor = c.Window };
        pad.Controls.Add(box);
        dlg.Controls.Add(pad);
        dlg.Controls.Add(close);
        dlg.ShowDialog(FindForm());
    }

    public override void Tick()
    {
        string? dir = GameFolder.Find();
        var state = dir == null ? PluginState.NoGame : Installer.PluginStatus(dir);
        var w = _wheelSource();
        bool found = w != null && w.DeviceName.Length > 0;
        string wheelTitle = found ? w!.DeviceName : "No force feedback wheel found";
        string wheelDesc = found ? Sentence(w!.Status.StartsWith(w.DeviceName + ": ") ? w.Status[(w.DeviceName.Length + 2)..] : w.Status) : "TruckPilot works with a keyboard or gamepad too.";

        bool changed = dir != _lastDir || state != _lastPluginState || wheelTitle != _lastWheelTitle || wheelDesc != _lastWheelDesc;
        if (!changed) return;
        _lastDir = dir; _lastPluginState = state; _lastWheelTitle = wheelTitle; _lastWheelDesc = wheelDesc;

        _folder.Description = dir ?? "Not found. Choose the folder the game is installed in.";
        _folder.Dot = dir != null ? Theme.C.Good : Theme.C.Bad;
        (_plugin.Description, _plugin.Dot) = state switch
        {
            PluginState.Current => ("Installed and up to date.", Theme.C.Good),
            PluginState.Outdated => ("An older version is installed: update it (the game must be closed).", Theme.C.Warn),
            PluginState.Missing => ("Not installed. TruckPilot needs it to read and drive the truck.", Theme.C.Bad),
            PluginState.Unknown => ("Installed (this build has no plugin to compare with).", Theme.C.Good),
            _ => ("Find the game first.", Theme.C.SubText),
        };
        if (!_pluginBusy)
        {
            _install.Text = state switch { PluginState.Outdated => "Update", PluginState.Missing => "Install", _ => "Reinstall" };
            _install.Visible = state != PluginState.NoGame;
            _remove.Visible = state is PluginState.Current or PluginState.Outdated or PluginState.Unknown;
            _plugin.PerformLayout();
        }
        _wheel.Title = wheelTitle;
        _wheel.Description = wheelDesc;
        _wheel.Dot = found ? Theme.C.Good : Theme.C.SubText;
        _folder.Invalidate(); _plugin.Invalidate(); _wheel.Invalidate(); _motor.Invalidate();
        PerformLayout();
    }

    private static string Sentence(string s) => s.Length == 0 ? s : char.ToUpperInvariant(s[0]) + s[1..] + (s.EndsWith('.') || s.EndsWith(')') ? "" : ".");

    private void ChooseFolder()
    {
        using var dialog = new FolderBrowserDialog { Description = "The Euro Truck Simulator 2 folder (it has base_map.scs in it)", UseDescriptionForTitle = true };
        if (dialog.ShowDialog(FindForm()) != DialogResult.OK) return;
        if (!GameFolder.Looks(dialog.SelectedPath)) { MessageBox.Show(FindForm(), "That folder does not have the game's files (base_map.scs, def.scs).", "TruckPilot"); return; }
        Settings.Update(x => x.GameFolder = dialog.SelectedPath);
        _lastDir = null;
        Tick();
        GameFolderChanged?.Invoke();
    }

    private async void InstallPlugin()
    {
        if (_pluginBusy) return;
        string? dir = GameFolder.Find();
        if (dir == null) return;
        _pluginBusy = true;
        _install.Enabled = _remove.Enabled = false;
        try
        {
            string? error = await Task.Run(() => Installer.InstallPlugin(dir));
            if (IsDisposed) return;
            if (error != null) MessageBox.Show(FindForm(), error, "TruckPilot");
        }
        finally
        {
            _pluginBusy = false;
            if (!IsDisposed)
            {
                _install.Enabled = _remove.Enabled = true;
                _lastPluginState = (PluginState)(-1);
                Tick();
            }
        }
    }

    private async void RemovePlugin()
    {
        if (_pluginBusy) return;
        string? dir = GameFolder.Find();
        if (dir == null) return;
        _pluginBusy = true;
        _install.Enabled = _remove.Enabled = false;
        try
        {
            string? error = await Task.Run(() => Installer.RemovePlugin(dir));
            if (IsDisposed) return;
            if (error != null) MessageBox.Show(FindForm(), error, "TruckPilot");
        }
        finally
        {
            _pluginBusy = false;
            if (!IsDisposed)
            {
                _install.Enabled = _remove.Enabled = true;
                _lastPluginState = (PluginState)(-1);
                Tick();
            }
        }
    }
}
