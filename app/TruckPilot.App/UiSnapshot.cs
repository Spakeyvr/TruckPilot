using System.Drawing;
using System.Drawing.Imaging;
using System.Windows.Forms;

namespace TruckPilot.App;

/// <summary>
/// --ui-snapshot: pictures of the window's pages and of every setup step, for checking the look without clicking
/// through it. Uses a scratch settings folder (TRUCKPILOT_DATA) so the real settings are not touched.
/// </summary>
internal static class UiSnapshot
{
    public static int Run(string folder, string theme)
    {
        Directory.CreateDirectory(folder);
        if (Environment.GetEnvironmentVariable("TRUCKPILOT_DATA") is not { Length: > 0 })
            Environment.SetEnvironmentVariable("TRUCKPILOT_DATA", Path.Combine(folder, "data"));
        Application.SetHighDpiMode(HighDpiMode.SystemAware);
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Settings.Update(s => { s.Theme = theme == "light" ? ThemeChoice.Light : ThemeChoice.Dark; s.SetupDone = true; });

        using var form = new MainForm { StartPosition = FormStartPosition.Manual, Location = new Point(40, 40), ShowInTaskbar = false };
        form.Show();
        Pump(500);
        for (int i = 0; i < 100 && !form.MapReady; i++) Pump(200);     // the map, for the Drive page
        Pump(1500);
        for (int i = 0; i < Sidebar.Items.Length; i++)
        {
            form.ShowPage(i);
            Pump(400);
            Save(form, Path.Combine(folder, $"{theme}_{i}_{Sidebar.Items[i].Name.ToLowerInvariant()}.png"));
        }
        form.ShowSetup();
        for (int step = 0; step <= 5; step++)
        {
            form.Setup!.Go(step);
            Pump(500);
            Save(form, Path.Combine(folder, $"{theme}_setup{step}.png"));
        }
        form.Close();
        using var setup = new InstallerForm { StartPosition = FormStartPosition.Manual, Location = new Point(40, 40), ShowInTaskbar = false };
        setup.Show();
        Pump(600);
        Save(setup, Path.Combine(folder, $"{theme}_installer.png"));
        setup.Close();
        return 0;
    }

    private static void Pump(int ms)
    {
        var until = Environment.TickCount64 + ms;
        while (Environment.TickCount64 < until) { Application.DoEvents(); Thread.Sleep(15); }
    }

    private static void Save(Form form, string path)
    {
        using var bmp = new Bitmap(form.ClientSize.Width, form.ClientSize.Height, PixelFormat.Format24bppRgb);
        // the window as it is on screen (DrawToBitmap misses some of the painted controls)
        using (var g = Graphics.FromImage(bmp))
        {
            var origin = form.PointToScreen(Point.Empty);
            g.CopyFromScreen(origin, Point.Empty, form.ClientSize);
        }
        bmp.Save(path, ImageFormat.Png);
        Console.WriteLine(path);
    }
}
