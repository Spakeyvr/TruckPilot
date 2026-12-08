using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace TruckPilot.App;

/// <summary>The app's colours, light or dark. Everything in the window is painted from these.</summary>
internal sealed record AppColors(bool IsDark, Color Window, Color Sidebar, Color Surface, Color Hover, Color Selected, Color Border,
    Color Text, Color SubText, Color Accent, Color AccentHover, Color Track, Color Knob, Color Good, Color Warn, Color Bad)
{
    public static readonly AppColors Dark = new(true,
        Window: Color.FromArgb(27, 28, 31), Sidebar: Color.FromArgb(21, 22, 24), Surface: Color.FromArgb(35, 36, 40),
        Hover: Color.FromArgb(43, 45, 50), Selected: Color.FromArgb(38, 40, 45), Border: Color.FromArgb(46, 48, 53),
        Text: Color.FromArgb(236, 238, 241), SubText: Color.FromArgb(150, 155, 164), Accent: Color.FromArgb(34, 126, 255),
        AccentHover: Color.FromArgb(68, 146, 255), Track: Color.FromArgb(62, 65, 72), Knob: Color.FromArgb(240, 242, 245),
        Good: Color.FromArgb(52, 199, 89), Warn: Color.FromArgb(255, 176, 48), Bad: Color.FromArgb(236, 72, 66));

    public static readonly AppColors Light = new(false,
        Window: Color.FromArgb(245, 246, 248), Sidebar: Color.FromArgb(236, 237, 240), Surface: Color.FromArgb(255, 255, 255),
        Hover: Color.FromArgb(240, 241, 244), Selected: Color.FromArgb(224, 226, 231), Border: Color.FromArgb(226, 228, 232),
        Text: Color.FromArgb(28, 30, 34), SubText: Color.FromArgb(106, 112, 122), Accent: Color.FromArgb(24, 112, 240),
        AccentHover: Color.FromArgb(56, 132, 245), Track: Color.FromArgb(205, 209, 216), Knob: Color.White,
        Good: Color.FromArgb(36, 160, 72), Warn: Color.FromArgb(214, 138, 0), Bad: Color.FromArgb(214, 52, 46));
}

/// <summary>The theme in use and the fonts; controls repaint themselves when it changes.</summary>
internal static class Theme
{
    public static AppColors C { get; private set; } = AppColors.Dark;
    public static event Action? Changed;

    public static void Apply(bool dark)
    {
        var next = dark ? AppColors.Dark : AppColors.Light;
        if (ReferenceEquals(next, C)) return;
        C = next;
        Changed?.Invoke();
    }

    public static readonly Font Body = new("Segoe UI", 9.75f);
    public static readonly Font Small = new("Segoe UI", 8.75f);
    public static readonly Font Strong = new("Segoe UI Semibold", 9.75f);
    public static readonly Font Section = new("Segoe UI Semibold", 9f);
    public static readonly Font Title = new("Segoe UI Semibold", 17f);
    public static readonly Font Big = new("Segoe UI Semibold", 22f);
    public static readonly Font Brand = new("Segoe UI Semibold", 12.5f);

    public static GraphicsPath Rounded(RectangleF r, float radius)
    {
        var path = new GraphicsPath();
        float d = MathF.Min(radius * 2, MathF.Min(r.Width, r.Height));
        if (d <= 0.5f) { path.AddRectangle(r); return path; }
        path.AddArc(r.X, r.Y, d, d, 180, 90);
        path.AddArc(r.Right - d, r.Y, d, d, 270, 90);
        path.AddArc(r.Right - d, r.Bottom - d, d, d, 0, 90);
        path.AddArc(r.X, r.Bottom - d, d, d, 90, 90);
        path.CloseFigure();
        return path;
    }

    public static void Fill(Graphics g, Color color, RectangleF r, float radius)
    {
        using var path = Rounded(r, radius);
        using var brush = new SolidBrush(color);
        g.FillPath(brush, path);
    }

    public static void Stroke(Graphics g, Color color, RectangleF r, float radius, float width = 1f)
    {
        using var path = Rounded(r, radius);
        using var pen = new Pen(color, width);
        g.DrawPath(pen, path);
    }

    public static void Prepare(Graphics g)
    {
        g.SmoothingMode = SmoothingMode.AntiAlias;
        g.TextRenderingHint = TextRenderingHint.ClearTypeGridFit;
        g.PixelOffsetMode = PixelOffsetMode.HighQuality;
    }

    public static void Text(Graphics g, string text, Font font, Color color, Rectangle r, TextFormatFlags flags = TextFormatFlags.Left | TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix) =>
        TextRenderer.DrawText(g, text, font, r, color, flags);

    public static Size Measure(string text, Font font, int width = int.MaxValue) =>
        TextRenderer.MeasureText(text, font, new Size(width, int.MaxValue), TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix | TextFormatFlags.NoPadding);

    // ---- dark title bar and scroll bars (Windows 10 1809 and later) ----
    [DllImport("dwmapi.dll")] private static extern int DwmSetWindowAttribute(IntPtr hwnd, int attribute, ref int value, int size);
    [DllImport("uxtheme.dll", CharSet = CharSet.Unicode)] private static extern int SetWindowTheme(IntPtr hwnd, string? app, string? idList);

    public static void TitleBar(Form form)
    {
        if (!form.IsHandleCreated) return;
        int on = C.IsDark ? 1 : 0;
        if (DwmSetWindowAttribute(form.Handle, 20, ref on, 4) != 0) DwmSetWindowAttribute(form.Handle, 19, ref on, 4);
    }

    public static void ScrollBars(Control c)
    {
        if (c.IsHandleCreated) SetWindowTheme(c.Handle, C.IsDark ? "DarkMode_Explorer" : "Explorer", null);
    }
}

/// <summary>Base for the painted controls: double buffered, sized for the screen's DPI, repainted on theme changes.</summary>
internal abstract class UiControl : Control
{
    protected bool Hovered, Pressed;

    protected UiControl()
    {
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw | ControlStyles.SupportsTransparentBackColor, true);
        Theme.Changed += ThemeChanged;
        Cursor = Cursors.Hand;
    }

    private void ThemeChanged() { if (!IsDisposed) Invalidate(); }

    /// <summary>Pixels for a size given at 96 dpi.</summary>
    protected float S(float v) => v * DeviceDpi / 96f;
    protected int Si(float v) => (int)MathF.Round(S(v));

    /// <summary>What is under this control (its parent's colour).</summary>
    protected Color Under => Parent is UiPanel p ? p.Fill : Parent?.BackColor ?? Theme.C.Window;

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        Theme.Prepare(g);
        g.Clear(Under);
        PaintContent(g);
    }

    protected abstract void PaintContent(Graphics g);

    protected override void OnMouseEnter(EventArgs e) { Hovered = true; Invalidate(); base.OnMouseEnter(e); }
    protected override void OnMouseLeave(EventArgs e) { Hovered = false; Pressed = false; Invalidate(); base.OnMouseLeave(e); }
    protected override void OnMouseDown(MouseEventArgs e) { if (e.Button == MouseButtons.Left) { Pressed = true; Invalidate(); } base.OnMouseDown(e); }
    protected override void OnMouseUp(MouseEventArgs e) { Pressed = false; Invalidate(); base.OnMouseUp(e); }
    protected override void OnEnabledChanged(EventArgs e) { Cursor = Enabled ? Cursors.Hand : Cursors.Default; Invalidate(); base.OnEnabledChanged(e); }

    protected override void Dispose(bool disposing)
    {
        if (disposing) Theme.Changed -= ThemeChanged;
        base.Dispose(disposing);
    }
}

/// <summary>A container painted in one of the theme colours.</summary>
internal class UiPanel : Panel
{
    private readonly Func<AppColors, Color> _color;

    public UiPanel(Func<AppColors, Color> color)
    {
        _color = color;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
        BackColor = color(Theme.C);
        Theme.Changed += ThemeChanged;
    }

    public Color Fill => _color(Theme.C);

    private void ThemeChanged()
    {
        if (IsDisposed) return;
        BackColor = Fill;
        Theme.ScrollBars(this);
        Invalidate(true);
    }

    protected float S(float v) => v * DeviceDpi / 96f;
    protected int Si(float v) => (int)MathF.Round(S(v));

    protected override void OnHandleCreated(EventArgs e) { base.OnHandleCreated(e); Theme.ScrollBars(this); }

    protected override void Dispose(bool disposing)
    {
        if (disposing) Theme.Changed -= ThemeChanged;
        base.Dispose(disposing);
    }
}

/// <summary>An on / off switch.</summary>
internal sealed class Toggle : UiControl
{
    private bool _on;
    private float _shown;
    private readonly System.Windows.Forms.Timer _anim = new() { Interval = 15 };
    public event Action<bool>? Changed;

    public Toggle(bool on)
    {
        _on = on; _shown = on ? 1 : 0;
        Size = new Size(Si(40), Si(22));
        _anim.Tick += (_, _) =>
        {
            float target = _on ? 1 : 0;
            _shown += (target - _shown) * 0.35f;
            if (MathF.Abs(target - _shown) < 0.02f) { _shown = target; _anim.Stop(); }
            Invalidate();
        };
    }

    public bool On
    {
        get => _on;
        set { if (_on == value) return; _on = value; _anim.Start(); }
    }

    protected override void OnClick(EventArgs e) { if (!Enabled) return; On = !On; Changed?.Invoke(_on); base.OnClick(e); }

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        var track = new RectangleF(0.5f, 0.5f, Width - 1, Height - 1);
        Color fill = Blend(c.Track, Hovered && !_on ? Blend(c.Track, c.SubText, 0.25f) : c.Track, 1);
        fill = Blend(fill, Hovered ? c.AccentHover : c.Accent, _shown);
        if (!Enabled) fill = Blend(fill, Under, 0.5f);
        Theme.Fill(g, fill, track, track.Height / 2);
        float d = Height - S(6), x = S(3) + (Width - S(6) - d) * _shown;
        using var knob = new SolidBrush(c.Knob);
        g.FillEllipse(knob, x, S(3), d, d);
    }

    internal static Color Blend(Color a, Color b, float t) =>
        Color.FromArgb((int)(a.A + (b.A - a.A) * t), (int)(a.R + (b.R - a.R) * t), (int)(a.G + (b.G - a.G) * t), (int)(a.B + (b.B - a.B) * t));

    protected override void Dispose(bool disposing) { if (disposing) _anim.Dispose(); base.Dispose(disposing); }
}

/// <summary>A choice of a few options side by side.</summary>
internal sealed class Segmented : UiControl
{
    private readonly string[] _items;
    private int _selected, _hover = -1;
    private float[] _edges = [];
    public event Action<int>? Changed;

    public Segmented(string[] items, int selected)
    {
        _items = items; _selected = selected;
        int width = Si(8);
        foreach (var item in items) width += Theme.Measure(item, Theme.Body).Width + Si(28);
        Size = new Size(width, Si(32));
    }

    public int Selected { get => _selected; set { _selected = value; Invalidate(); } }

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        Theme.Fill(g, c.Hover, new RectangleF(0, 0, Width, Height), S(7));
        float total = _items.Sum(i => Theme.Measure(i, Theme.Body).Width + S(28));
        float x = S(4), scale = (Width - S(8)) / total;
        _edges = new float[_items.Length + 1];
        for (int i = 0; i < _items.Length; i++)
        {
            _edges[i] = x;
            float w = (Theme.Measure(_items[i], Theme.Body).Width + S(28)) * scale;
            var r = new RectangleF(x, S(4), w, Height - S(8));
            if (i == _selected)
            {
                Theme.Fill(g, c.IsDark ? c.Track : c.Surface, r, S(5));
                if (!c.IsDark) Theme.Stroke(g, c.Border, r, S(5));
            }
            else if (i == _hover) Theme.Fill(g, c.IsDark ? Toggle.Blend(c.Hover, c.Track, 0.5f) : c.Selected, r, S(5));
            Theme.Text(g, _items[i], i == _selected ? Theme.Strong : Theme.Body, i == _selected ? c.Text : c.SubText, Rectangle.Round(r),
                TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
            x += w;
        }
        _edges[^1] = x;
    }

    private int At(int x)
    {
        for (int i = 0; i + 1 < _edges.Length; i++) if (x >= _edges[i] && x < _edges[i + 1]) return i;
        return -1;
    }

    protected override void OnMouseMove(MouseEventArgs e) { int h = At(e.X); if (h != _hover) { _hover = h; Invalidate(); } base.OnMouseMove(e); }
    protected override void OnMouseLeave(EventArgs e) { _hover = -1; base.OnMouseLeave(e); }
    protected override void OnMouseClick(MouseEventArgs e)
    {
        if (e.Button != MouseButtons.Left) { base.OnMouseClick(e); return; }
        int i = At(e.X);
        if (i >= 0 && i != _selected) { _selected = i; Invalidate(); Changed?.Invoke(i); }
        base.OnMouseClick(e);
    }
}

/// <summary>A button: filled with the accent colour (primary) or quiet.</summary>
internal sealed class UiButton : UiControl
{
    private readonly bool _primary;
    public UiButton(string text, bool primary = false)
    {
        _primary = primary;
        Text = text;
        Size = new Size(Theme.Measure(text, Theme.Strong).Width + Si(32), Si(34));
    }

    protected override void OnTextChanged(EventArgs e)
    {
        int next = Theme.Measure(Text, Theme.Strong).Width + Si(32);
        if (Width != next)
        {
            Width = next;
            Parent?.PerformLayout();
        }
        base.OnTextChanged(e);
    }

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        var r = new RectangleF(0.5f, 0.5f, Width - 1, Height - 1);
        Color fill = _primary ? (Hovered ? c.AccentHover : c.Accent) : (Hovered ? c.Selected : c.Hover);
        Color ink = _primary ? Color.White : c.Text;
        if (Pressed) fill = Toggle.Blend(fill, Color.Black, 0.08f);
        if (!Enabled) { fill = Toggle.Blend(fill, Under, 0.55f); ink = Toggle.Blend(ink, Under, 0.5f); }
        Theme.Fill(g, fill, r, S(6));
        if (!_primary && !c.IsDark) Theme.Stroke(g, c.Border, r, S(6));
        Theme.Text(g, Text, Theme.Strong, ink, ClientRectangle, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
    }
}

/// <summary>A link-like text button.</summary>
internal sealed class UiLink : UiControl
{
    public UiLink(string text)
    {
        Text = text;
        Size = new Size(Theme.Measure(text, Theme.Body).Width + Si(4), Si(24));
    }

    protected override void PaintContent(Graphics g) =>
        Theme.Text(g, Text, Theme.Body, Hovered ? Theme.C.AccentHover : Theme.C.Accent, ClientRectangle);
}

/// <summary>A value with minus and plus buttons on either side.</summary>
internal sealed class Stepper : UiControl
{
    private int _value;
    private readonly int _min, _max, _step;
    private readonly Func<int, string> _format;
    private int _hoverSide;
    public event Action<int>? Changed;

    public Stepper(int value, int min, int max, int step, Func<int, string> format)
    {
        _value = value; _min = min; _max = max; _step = step; _format = format;
        Size = new Size(Si(150), Si(32));
    }

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        Theme.Fill(g, c.Hover, new RectangleF(0, 0, Width, Height), S(7));
        float b = Height;
        foreach (int side in (ReadOnlySpan<int>)[-1, 1])
        {
            var r = new RectangleF(side < 0 ? S(3) : Width - b + S(3), S(3), b - S(6), Height - S(6));
            bool can = side < 0 ? _value > _min : _value < _max;
            if (_hoverSide == side && can) Theme.Fill(g, c.IsDark ? c.Track : c.Selected, r, S(5));
            using var pen = new Pen(can ? c.Text : c.Track, S(1.6f)) { StartCap = LineCap.Round, EndCap = LineCap.Round };
            float mx = r.X + r.Width / 2, my = r.Y + r.Height / 2, h = S(5);
            g.DrawLine(pen, mx - h, my, mx + h, my);
            if (side > 0) g.DrawLine(pen, mx, my - h, mx, my + h);
        }
        Theme.Text(g, _format(_value), Theme.Strong, c.Text, new Rectangle((int)b, 0, Width - 2 * (int)b, Height), TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        int side = e.X < Height ? -1 : e.X > Width - Height ? 1 : 0;
        if (side != _hoverSide) { _hoverSide = side; Invalidate(); }
        base.OnMouseMove(e);
    }

    protected override void OnMouseLeave(EventArgs e) { _hoverSide = 0; base.OnMouseLeave(e); }

    protected override void OnMouseClick(MouseEventArgs e)
    {
        if (e.Button != MouseButtons.Left) { base.OnMouseClick(e); return; }
        int side = e.X < Height ? -1 : e.X > Width - Height ? 1 : 0;
        int next = Math.Clamp(_value + side * _step, _min, _max);
        if (side != 0 && next != _value) { _value = next; Invalidate(); Changed?.Invoke(next); }
        base.OnMouseClick(e);
    }
}

/// <summary>A horizontal slider from 0 to 1.</summary>
internal sealed class Slider : UiControl
{
    private float _value;
    private bool _dragging;
    public event Action<float>? Moved;
    public event Action<float>? Committed;

    public Slider(float value)
    {
        _value = Math.Clamp(value, 0, 1);
        Size = new Size(Si(200), Si(24));
    }

    public float Value => _value;

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        float pad = S(9), y = Height / 2f, x = pad + (Width - 2 * pad) * _value;
        using (var track = new Pen(c.Track, S(4)) { StartCap = LineCap.Round, EndCap = LineCap.Round }) g.DrawLine(track, pad, y, Width - pad, y);
        using (var done = new Pen(Hovered || _dragging ? c.AccentHover : c.Accent, S(4)) { StartCap = LineCap.Round, EndCap = LineCap.Round }) if (x > pad + 0.5f) g.DrawLine(done, pad, y, x, y);
        float r = S(8);
        using var knob = new SolidBrush(c.Knob);
        g.FillEllipse(knob, x - r, y - r, 2 * r, 2 * r);
        using var ring = new Pen(c.IsDark ? Color.FromArgb(60, 0, 0, 0) : c.Border, S(1));
        g.DrawEllipse(ring, x - r, y - r, 2 * r, 2 * r);
    }

    private void SetFrom(int px)
    {
        float pad = S(9);
        _value = Math.Clamp((px - pad) / (Width - 2 * pad), 0, 1);
        Invalidate();
        Moved?.Invoke(_value);
    }

    protected override void OnMouseDown(MouseEventArgs e) { if (e.Button == MouseButtons.Left) { _dragging = true; SetFrom(e.X); } base.OnMouseDown(e); }
    protected override void OnMouseMove(MouseEventArgs e) { if (_dragging) SetFrom(e.X); base.OnMouseMove(e); }
    protected override void OnMouseUp(MouseEventArgs e) { if (_dragging && e.Button == MouseButtons.Left) { _dragging = false; Committed?.Invoke(_value); } base.OnMouseUp(e); }
}

/// <summary>A drop-down choice: shows the current item, opens a small themed menu.</summary>
internal sealed class Select : UiControl
{
    private string[] _items;
    private int _selected;
    public event Action<int>? Changed;

    public Select(string[] items, int selected, int width = 200)
    {
        _items = items; _selected = selected;
        Size = new Size(Si(width), Si(32));
    }

    public void SetItems(string[] items, int selected) { _items = items; _selected = selected; Invalidate(); }

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        var r = new RectangleF(0.5f, 0.5f, Width - 1, Height - 1);
        Theme.Fill(g, Hovered ? c.Selected : c.Hover, r, S(6));
        if (!c.IsDark) Theme.Stroke(g, c.Border, r, S(6));
        string text = _selected >= 0 && _selected < _items.Length ? _items[_selected] : "";
        Theme.Text(g, text, Theme.Body, c.Text, new Rectangle(Si(12), 0, Width - Si(36), Height));
        using var pen = new Pen(c.SubText, S(1.5f)) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round };
        float mx = Width - S(18), my = Height / 2f;
        g.DrawLines(pen, [new PointF(mx - S(4), my - S(2)), new PointF(mx, my + S(2)), new PointF(mx + S(4), my - S(2))]);
    }

    protected override void OnClick(EventArgs e)
    {
        var menu = new ContextMenuStrip { Renderer = new MenuLook(), ShowImageMargin = false, Font = Theme.Body, BackColor = Theme.C.Surface, ForeColor = Theme.C.Text };
        for (int i = 0; i < _items.Length; i++)
        {
            int index = i;
            var item = new ToolStripMenuItem(_items[i]) { ForeColor = Theme.C.Text, Padding = new Padding(4, Si(5), 4, Si(5)), Checked = i == _selected };
            item.Click += (_, _) => { _selected = index; Invalidate(); Changed?.Invoke(index); };
            menu.Items.Add(item);
        }
        menu.MinimumSize = new Size(Width, 0);
        menu.Closed += (_, _) =>
        {
            if (!IsDisposed && IsHandleCreated) try { BeginInvoke(menu.Dispose); } catch (Exception ex) when (ex is InvalidOperationException or ObjectDisposedException) { menu.Dispose(); }
            else menu.Dispose();
        };
        menu.Show(this, new Point(0, Height + Si(4)));
        base.OnClick(e);
    }

    /// <summary>Flat menu in the theme's colours.</summary>
    internal sealed class MenuLook : ToolStripRenderer
    {
        protected override void OnRenderToolStripBackground(ToolStripRenderEventArgs e) { using var b = new SolidBrush(Theme.C.Surface); e.Graphics.FillRectangle(b, e.AffectedBounds); }
        protected override void OnRenderToolStripBorder(ToolStripRenderEventArgs e) { using var p = new Pen(Theme.C.Border); e.Graphics.DrawRectangle(p, 0, 0, e.AffectedBounds.Width - 1, e.AffectedBounds.Height - 1); }
        protected override void OnRenderMenuItemBackground(ToolStripItemRenderEventArgs e)
        {
            var r = new RectangleF(3, 1, e.Item.Width - 6, e.Item.Height - 2);
            if (e.Item.Selected) { Theme.Prepare(e.Graphics); Theme.Fill(e.Graphics, Theme.C.Hover, r, 4); }
        }
        protected override void OnRenderItemText(ToolStripItemTextRenderEventArgs e)
        {
            e.TextColor = Theme.C.Text;
            if (e.Item is ToolStripMenuItem { Checked: true }) e.TextFont = Theme.Strong;
            base.OnRenderItemText(e);
        }
        protected override void OnRenderItemCheck(ToolStripItemImageRenderEventArgs e) { }
    }
}

/// <summary>
/// One key binding: shows the key (or wheel button); click it and press a key, or a button on the wheel, to change it.
/// Escape cancels, Backspace or Delete clears it.
/// </summary>
internal sealed class KeyChip : UiControl
{
    private readonly bool _wheel;
    private Binding _binding;
    private readonly System.Windows.Forms.Timer _poll = new() { Interval = 20 };
    private int _startButton = -2;

    private static volatile KeyChip? _activeChip;
    private static long _cooldownUntilTick;

    /// <summary>True while any chip waits for a key.</summary>
    public static bool AnyCapturing => _activeChip != null;
    /// <summary>True while any chip is capturing or within 300 ms after capture ended (thread-safe for the 100 Hz control loop).</summary>
    public static bool IsCapturingOrCoolingDown => _activeChip != null || Environment.TickCount64 < Interlocked.Read(ref _cooldownUntilTick);
    /// <summary>Where wheel buttons come from (-1 = none held).</summary>
    public static Func<int>? WheelButtonSource;
    public event Action<Binding>? Changed;

    public KeyChip(Binding binding, bool wheel)
    {
        _binding = binding; _wheel = wheel;
        Size = new Size(Si(wheel ? 128 : 96), Si(32));
        TabStop = true;
        _poll.Tick += (_, _) =>
        {
            if (!Capturing || !_wheel) return;
            int b = WheelButtonSource?.Invoke() ?? -1;
            if (_startButton == -2) { _startButton = b; return; }           // a button already held when capture began does not count
            if (b < 0) { _startButton = -1; return; }
            if (b == _startButton) return;
            Finish(_binding with { WheelButton = b });
        };
    }

    public bool Capturing { get; private set; }

    public Binding Binding { get => _binding; set { _binding = value; Invalidate(); } }

    private string Shown => Capturing ? (_wheel ? "Press a button" : "Press a key")
        : _wheel ? (_binding.WheelButton >= 0 ? $"Button {_binding.WheelButton + 1}" : "No button")
        : (_binding.Key != 0 ? KeyNames.Key(_binding.Key) : "No key");

    private bool IsSet => _wheel ? _binding.WheelButton >= 0 : _binding.Key != 0;

    protected override void PaintContent(Graphics g)
    {
        var c = Theme.C;
        var r = new RectangleF(0.5f, 0.5f, Width - 1, Height - 1);
        Theme.Fill(g, Capturing ? c.Surface : Hovered ? c.Selected : c.Hover, r, S(6));
        if (Capturing) Theme.Stroke(g, c.Accent, r, S(6), S(1.5f));
        else if (!c.IsDark) Theme.Stroke(g, c.Border, r, S(6));
        Theme.Text(g, Shown, IsSet && !Capturing ? Theme.Strong : Theme.Body, Capturing ? c.Accent : IsSet ? c.Text : c.SubText, ClientRectangle,
            TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
    }

    protected override void OnClick(EventArgs e)
    {
        if (Capturing) { Stop(); return; }
        _activeChip?.Stop();
        Capturing = true;
        _activeChip = this;
        _startButton = -2;
        Focus();
        if (_wheel) _poll.Start();
        Invalidate();
        base.OnClick(e);
    }

    protected override bool IsInputKey(Keys keyData) => Capturing || base.IsInputKey(keyData);

    protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
    {
        if (!Capturing) return base.ProcessCmdKey(ref msg, keyData);
        var key = keyData & Keys.KeyCode;
        if (key == Keys.Escape) { Stop(); return true; }
        if (key is Keys.Back or Keys.Delete)
        {
            Finish(_wheel ? _binding with { WheelButton = -1 } : _binding with { Key = 0 });
            return true;
        }
        if (_wheel) return true;
        if (key is Keys.Menu or Keys.LMenu or Keys.RMenu or Keys.LWin or Keys.RWin or Keys.None
            or Keys.ShiftKey or Keys.LShiftKey or Keys.RShiftKey or Keys.ControlKey or Keys.LControlKey or Keys.RControlKey
            or Keys.F11)
            return true;
        Finish(_binding with { Key = (int)key });
        return true;
    }

    protected override void OnLostFocus(EventArgs e) { if (Capturing) Stop(); base.OnLostFocus(e); }

    private void Finish(Binding next)
    {
        _binding = next;
        Stop();
        Changed?.Invoke(next);
    }

    private void Stop()
    {
        Capturing = false;
        _poll.Stop();
        // Keep hotkeys quiet for 300 ms so the key that ended capture doesn't trigger a live binding on release.
        Interlocked.Exchange(ref _cooldownUntilTick, Environment.TickCount64 + 300);
        if (ReferenceEquals(_activeChip, this)) _activeChip = null;
        Invalidate();
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            _poll.Dispose();
            if (ReferenceEquals(_activeChip, this)) _activeChip = null;
        }
        base.Dispose(disposing);
    }
}

/// <summary>A small status dot with text.</summary>
internal sealed class StatusText : UiControl
{
    private Color _dot;
    public StatusText() { Cursor = Cursors.Default; Size = new Size(Si(260), Si(22)); }

    public void Set(string text, Color dot)
    {
        if (Text == text && _dot == dot) return;
        Text = text; _dot = dot;
        Width = Theme.Measure(text, Theme.Body).Width + Si(22);
        Invalidate();
    }

    protected override void PaintContent(Graphics g)
    {
        float d = S(8);
        using var b = new SolidBrush(_dot);
        g.FillEllipse(b, S(1), (Height - d) / 2, d, d);
        Theme.Text(g, Text, Theme.Body, Theme.C.Text, new Rectangle(Si(16), 0, Width - Si(16), Height));
    }
}
