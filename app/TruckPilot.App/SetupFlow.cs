using System.Drawing;
using System.Windows.Forms;

namespace TruckPilot.App;

/// <summary>
/// The first start: welcome, find the game, put the plugin into it, check the main keys (and wheel), pick light or
/// dark. One step at a time in a narrow column in the middle of the window.
/// </summary>
internal sealed class SetupFlow : UiPanel
{
    private const int Steps = 5;            // welcome is step 0, done is step Steps
    private int _step;
    private readonly Func<WheelFeedback?> _wheel;
    private readonly Func<bool> _mapReady;
    private readonly List<Control> _body = new();
    private readonly UiButton _back = new("Back"), _next = new("Next", primary: true);
    private Row? _gameRow, _pluginRow, _wheelRow;
    private UiButton? _installButton;
    private bool _installingPlugin;
    private string? _pluginError;
    public event Action? Finished;
    public event Action? GameFolderChanged;

    public SetupFlow(Func<WheelFeedback?> wheel, Func<bool>? mapReady = null) : base(c => c.Window)
    {
        _wheel = wheel;
        _mapReady = mapReady ?? (() => true);
        AutoScroll = true;
        _back.Click += (_, _) => Go(_step - 1);
        _next.Click += (_, _) => { if (_step == Steps) Finished?.Invoke(); else Go(_step + 1); };
        Controls.Add(_back); Controls.Add(_next);
        Go(0);
    }

    internal void Go(int step)
    {
        _step = Math.Clamp(step, 0, Steps);
        foreach (var c in _body) { Controls.Remove(c); c.Dispose(); }
        _body.Clear();
        _gameRow = _pluginRow = _wheelRow = null;
        _installButton = null;
        _pluginError = null;

        switch (_step)
        {
            case 0:
                Title("Welcome to TruckPilot");
                Say("TruckPilot steers your truck, keeps the speed and follows the route to your job's destination in Euro Truck Simulator 2. Setting it up takes a minute: find the game, add a small plugin to it, and check your keys.");
                break;
            case 1:
            {
                Title("Find the game");
                Say("TruckPilot reads the roads from the game's own files.");
                var card = Block(new Card(null));
                var choose = new UiButton("Choose folder");
                choose.Click += (_, _) => ChooseFolder();
                _gameRow = card.Add(new Row("Euro Truck Simulator 2", "", choose));
                break;
            }
            case 2:
            {
                Title("Add the game plugin");
                Say("A small plugin in the game's plugins folder lets TruckPilot read the truck and steer it. It only talks to TruckPilot on this computer.");
                var card = Block(new Card(null));
                _installButton = new UiButton("Install", primary: true);
                _installButton.Click += async (_, _) =>
                {
                    if (_installingPlugin) return;
                    string? dir = GameFolder.Find();
                    if (dir == null) { _pluginError = "Find the game first."; Tick(); return; }
                    _installingPlugin = true;
                    _installButton.Enabled = false;
                    try
                    {
                        _pluginError = await Task.Run(() => Installer.InstallPlugin(dir));
                    }
                    finally
                    {
                        _installingPlugin = false;
                        if (!IsDisposed) Tick();
                    }
                };
                _pluginRow = card.Add(new Row("Game plugin", "", _installButton));
                Say("When the game starts with the plugin for the first time, it asks whether to allow advanced SDK features. Choose OK: that is the plugin.");
                break;
            }
            case 3:
            {
                Title("Your keys");
                Say("These work while the game has the focus. Click one to change it: press a key, or a button on your wheel.");
                var card = Block(new Card(null));
                var chips = new Dictionary<BindAction, (KeyChip Key, KeyChip Button)>();
                foreach (var (action, title) in new[] { (BindAction.Engage, "TruckPilot on / off"), (BindAction.AllOff, "Everything off") })
                {
                    var b = Settings.Current.KeyFor(action);
                    var key = new KeyChip(b, wheel: false);
                    var button = new KeyChip(b, wheel: true);
                    chips[action] = (key, button);
                    void Set(Binding next)
                    {
                        Settings.Update(s =>
                        {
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
                        foreach (var (a, (k, btn)) in chips)
                        {
                            var cur = Settings.Current.KeyFor(a);
                            k.Binding = cur; btn.Binding = cur;
                        }
                    }
                    key.Changed += Set; button.Changed += Set;
                    card.Add(new Row(title, null, key, button));
                }
                var wheelCard = Block(new Card(null));
                _wheelRow = wheelCard.Add(new Row("Steering wheel", ""));
                Say("Braking or turning the wheel always takes over. The other keys are under Controls.");
                break;
            }
            case 4:
            {
                Title("Light or dark");
                Say("For the app and the driving view. You can change it later under General.");
                var card = Block(new Card(null));
                var theme = new Segmented(["System", "Dark", "Light"], (int)Settings.Current.Theme);
                theme.Changed += i => Settings.Update(s => s.Theme = (ThemeChoice)i);
                card.Add(new Row("Theme", null, theme));
                break;
            }
            default:
                Title("Ready");
                var keys = KeyNames.Describe(Settings.Current.KeyFor(BindAction.Engage));
                Say($"Start Euro Truck Simulator 2 and drive onto a road. When the steering wheel symbol at the top turns grey, press {keys} and TruckPilot takes over. With a job, it follows the route there.\n\nKeep your hands near the wheel: braking or steering hands control back at once.");
                break;
        }
        _back.Visible = _step > 0;
        _next.Text = _step == 0 ? "Get started" : _step == Steps ? "Open TruckPilot" : "Next";
        Tick();
        PerformLayout();
        Invalidate();
    }

    private void Title(string text) => Block(new SetupTitle(text));
    private void Say(string text) => Block(new Paragraph(text));

    private T Block<T>(T c) where T : Control
    {
        _body.Add(c);
        Controls.Add(c);
        return c;
    }

    /// <summary>Live states (game found, plugin, wheel), about once a second.</summary>
    public void Tick()
    {
        var c = Theme.C;
        string? dir = GameFolder.Find();
        if (_gameRow != null)
        {
            _gameRow.Description = dir ?? "Not found automatically. Choose the folder it is installed in (it has base_map.scs in it).";
            _gameRow.Dot = dir != null ? c.Good : c.Bad;
            _gameRow.Invalidate();
        }
        PluginState pluginState = dir == null ? PluginState.NoGame : Installer.PluginStatus(dir);
        if (_pluginRow != null && _installButton != null)
        {
            bool running = Installer.GameRunning();
            (string text, Color dot) = pluginState switch
            {
                PluginState.Current or PluginState.Unknown => ("Installed.", c.Good),
                _ when _pluginError != null => (_pluginError, c.Bad),
                PluginState.NoGame => ("Find the game first.", c.SubText),
                _ when running => ("Close Euro Truck Simulator 2 to install it: the game keeps the folder locked while it runs.", c.Warn),
                PluginState.Outdated => ("An older version is installed.", c.Warn),
                _ => ("Not installed yet.", c.SubText),
            };
            _pluginRow.Description = text; _pluginRow.Dot = dot;
            _installButton.Text = _installingPlugin ? "Installing..." : pluginState == PluginState.Outdated ? "Update" : "Install";
            _installButton.Visible = pluginState is PluginState.Missing or PluginState.Outdated;
            _installButton.Enabled = !running && !_installingPlugin;
            _pluginRow.PerformLayout();
            _pluginRow.Invalidate();
        }
        if (_wheelRow != null)
        {
            var w = _wheel();
            bool found = w != null && w.DeviceName.Length > 0;
            bool checking = !found && !_mapReady();
            _wheelRow.Description = found
                ? $"{w!.DeviceName}: TruckPilot turns it while steering (switch the motor off under General)."
                : checking ? "Checking for steering wheel while the map loads..."
                : "No force feedback wheel found. TruckPilot works with a keyboard or gamepad too.";
            _wheelRow.Dot = found ? c.Good : c.SubText;
            _wheelRow.Invalidate();
        }
        _next.Enabled = _step switch
        {
            1 => dir != null,
            _ => true,
        };
        if (_step == 2 && _next.Enabled)
            _next.Text = pluginState is PluginState.Current or PluginState.Unknown ? "Next" : "Skip for now";
    }

    private void ChooseFolder()
    {
        using var dialog = new FolderBrowserDialog { Description = "The Euro Truck Simulator 2 folder (it has base_map.scs in it)", UseDescriptionForTitle = true };
        if (dialog.ShowDialog(FindForm()) != DialogResult.OK) return;
        if (!GameFolder.Looks(dialog.SelectedPath)) { MessageBox.Show(FindForm(), "That folder does not have the game's files (base_map.scs, def.scs).", "TruckPilot"); return; }
        Settings.Update(x => x.GameFolder = dialog.SelectedPath);
        GameFolderChanged?.Invoke();
        Tick();
    }

    protected override void OnLayout(LayoutEventArgs e)
    {
        int width = Math.Min(Si(560), ClientSize.Width - Si(64));
        int left = (ClientSize.Width - width) / 2;
        int total = _body.Sum(b => (b is IMeasured m ? m.HeightFor(width) : b.Height) + Si(16)) + Si(80);
        int y = Math.Max(Si(40), (ClientSize.Height - total) / 2 - Si(20)) + AutoScrollPosition.Y;
        int dotsY = y;
        y += Si(28);
        foreach (var b in _body)
        {
            int h = b is IMeasured m ? m.HeightFor(width) : b.Height;
            b.SetBounds(left, y, width, h);
            y += h + (b is SetupTitle ? Si(10) : Si(16));
        }
        y += Si(12);
        _next.Location = new Point(left + width - _next.Width, y);
        _back.Location = new Point(_next.Left - Si(8) - _back.Width, y);
        _dots = new Rectangle(left, dotsY, width, Si(10));
        var min = new Size(0, y + _next.Height + Si(30) - AutoScrollPosition.Y);
        if (AutoScrollMinSize != min) AutoScrollMinSize = min;
        Invalidate();
        base.OnLayout(e);
    }

    private Rectangle _dots;

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        var g = e.Graphics;
        Theme.Prepare(g);
        // where you are: a short bar per step (Steps + 1 total), the done ones in the accent colour
        float w = S(22), gap = S(6);
        for (int i = 0; i <= Steps; i++)
        {
            var r = new RectangleF(_dots.X + i * (w + gap), _dots.Y, w, S(4));
            Theme.Fill(g, i < _step ? Theme.C.Accent : i == _step ? Theme.C.SubText : Theme.C.Track, r, S(2));
        }
    }

    protected override void OnResize(EventArgs e) { PerformLayout(); base.OnResize(e); }
}

/// <summary>A big title in the setup.</summary>
internal sealed class SetupTitle : Control, IMeasured
{
    public SetupTitle(string text)
    {
        Text = text;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
        Theme.Changed += Invalidate;
    }

    public int HeightFor(int width) => Theme.Measure(Text, Theme.Big, width).Height;

    protected override void OnPaint(PaintEventArgs e)
    {
        e.Graphics.Clear(Theme.C.Window);
        TextRenderer.DrawText(e.Graphics, Text, Theme.Big, new Rectangle(-(int)(4 * DeviceDpi / 96f), 0, Width + 4, Height), Theme.C.Text, TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
    }

    protected override void Dispose(bool disposing) { if (disposing) Theme.Changed -= Invalidate; base.Dispose(disposing); }
}

/// <summary>TruckPilot-Setup.exe: puts TruckPilot into the user's programs folder, then starts it.</summary>
internal sealed class InstallerForm : Form
{
    private readonly UiPanel _panel = new(c => c.Window) { Dock = DockStyle.Fill };
    private readonly Paragraph _text;
    private readonly SetupTitle _title;
    private readonly Card _card;
    private readonly Toggle _desktop = new(true);
    private readonly UiButton _install, _close = new("Close");
    private bool _done;

    public InstallerForm()
    {
        Text = "TruckPilot Setup";
        try { Icon = Icon.ExtractAssociatedIcon(Environment.ProcessPath!); } catch { }
        AutoScaleMode = AutoScaleMode.None;
        float k = DeviceDpi / 96f;
        ClientSize = new Size((int)(600 * k), (int)(400 * k));
        FormBorderStyle = FormBorderStyle.FixedSingle;
        MaximizeBox = false;
        StartPosition = FormStartPosition.CenterScreen;
        Theme.Apply(Settings.SystemUsesDark());
        BackColor = Theme.C.Window;

        bool update = Installer.AppInstalled;
        _title = new SetupTitle(update ? "Update TruckPilot" : "Install TruckPilot");
        _text = new Paragraph(update
            ? $"This replaces the installed TruckPilot with version {Installer.Version}. Your settings stay."
            : "TruckPilot goes into your own programs folder; no administrator rights are needed. The game plugin is set up when TruckPilot starts for the first time.");
        _card = new Card(null);
        _card.Add(new Row("Install to", Installer.InstallFolder));
        _card.Add(new Row("Desktop shortcut", null, _desktop));
        _install = new UiButton(update ? "Update" : "Install", primary: true);
        _install.Click += (_, _) => Install();
        _close.Click += (_, _) => Close();
        foreach (var c in new Control[] { _title, _text, _card, _install, _close }) _panel.Controls.Add(c);
        _panel.Layout += (_, _) => LayoutAll();
        Controls.Add(_panel);
    }

    protected override void OnHandleCreated(EventArgs e) { base.OnHandleCreated(e); Theme.TitleBar(this); }

    private void LayoutAll()
    {
        int s(float v) => (int)(v * DeviceDpi / 96f);
        int left = s(36), width = _panel.ClientSize.Width - 2 * left, y = s(32);
        _title.SetBounds(left, y, width, _title.HeightFor(width)); y += _title.Height + s(10);
        _text.SetBounds(left, y, width, _text.HeightFor(width)); y += _text.Height + s(20);
        _card.Visible = !_done;
        if (!_done) { _card.SetBounds(left, y, width, _card.HeightFor(width)); }
        int by = _panel.ClientSize.Height - s(28) - _install.Height;
        _install.Location = new Point(left + width - _install.Width, by);
        _close.Location = new Point(_install.Left - s(8) - _close.Width, by);
    }

    private async void Install()
    {
        if (_done)
        {
            try { System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo(Installer.InstalledExe) { UseShellExecute = true, WorkingDirectory = Installer.InstallFolder }); } catch { }
            Close();
            return;
        }
        _install.Enabled = false;
        _close.Enabled = false;
        _install.Text = "Installing...";
        Cursor = Cursors.WaitCursor;
        bool desktop = _desktop.On;
        string? error = await Task.Run(() => Installer.InstallApp(desktop));
        if (IsDisposed) return;
        Cursor = Cursors.Default;
        _install.Enabled = true;
        _close.Enabled = true;
        if (error != null)
        {
            _install.Text = Installer.AppInstalled ? "Update" : "Install";
            MessageBox.Show(this, $"TruckPilot could not be installed: {error}", "TruckPilot Setup");
            return;
        }
        _done = true;
        _title.Text = "TruckPilot is installed";
        _text.Text = "It is in the Start menu" + (desktop ? " and on the desktop" : "") + ". To remove it later, use Installed apps in Windows Settings.";
        _install.Text = "Open TruckPilot";
        _title.Invalidate();
        LayoutAll();
    }
}
