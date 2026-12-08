using System.ComponentModel;
using System.Diagnostics;
using System.Reflection;
using Microsoft.Win32;

namespace TruckPilot.App;

internal enum PluginState { NoGame, Missing, Outdated, Current, Unknown }

/// <summary>
/// Installing: the game plugin (carried inside TruckPilot.exe) into the game, and TruckPilot itself into
/// %LOCALAPPDATA%\Programs\TruckPilot with a Start menu entry and an entry in Windows' installed apps. The setup file
/// is TruckPilot.exe under another name (TruckPilot-Setup.exe): started under that name it installs itself.
/// </summary>
internal static class Installer
{
    public const string PluginFile = "truckpilot.dll";
    // TRUCKPILOT_SANDBOX=1 (for testing the setup): shortcuts and the installed-apps entry go somewhere harmless
    private static bool Sandbox => Environment.GetEnvironmentVariable("TRUCKPILOT_SANDBOX") == "1";
    private static string UninstallKey => Sandbox ? @"Software\TruckPilot-Test\Uninstall" : @"Software\Microsoft\Windows\CurrentVersion\Uninstall\TruckPilot";

    public static string Version
    {
        get
        {
            var v = Assembly.GetExecutingAssembly().GetName().Version;
            return v == null ? "" : $"{v.Major}.{v.Minor}.{v.Build}";
        }
    }

    public static string InstallFolder => Environment.GetEnvironmentVariable("TRUCKPILOT_INSTALL_DIR") is { Length: > 0 } dir
        ? dir : Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "Programs", "TruckPilot");
    public static string InstalledExe => Path.Combine(InstallFolder, "TruckPilot.exe");
    private static string StartMenuLink => Path.Combine(Sandbox ? Path.Combine(InstallFolder + "-links", "start") : Environment.GetFolderPath(Environment.SpecialFolder.Programs), "TruckPilot.lnk");
    private static string DesktopLink => Path.Combine(Sandbox ? Path.Combine(InstallFolder + "-links", "desktop") : Environment.GetFolderPath(Environment.SpecialFolder.DesktopDirectory), "TruckPilot.lnk");

    /// <summary>Started as the setup file (its name says so).</summary>
    public static bool IsSetupExe => Path.GetFileNameWithoutExtension(Environment.ProcessPath ?? "").Contains("setup", StringComparison.OrdinalIgnoreCase);

    public static bool AppInstalled => File.Exists(InstalledExe);

    private static bool IsProcessRunning(string name, int excludePid = -1)
    {
        Process[] procs;
        try { procs = Process.GetProcessesByName(name); }
        catch { return false; }
        bool found = false;
        try
        {
            foreach (var p in procs) if (p.Id != excludePid) { found = true; break; }
        }
        finally
        {
            foreach (var p in procs) p.Dispose();
        }
        return found;
    }

    public static bool GameRunning() => IsProcessRunning("eurotrucks2") || IsProcessRunning("amtrucks");

    // ---- the game plugin ----------------------------------------------------------------------------------

    private static byte[]? _plugin;
    private static readonly object StatusGate = new();
    private static string? _cachedPluginPath;
    private static long _cachedPluginLen;
    private static DateTime _cachedPluginWriteUtc;
    private static PluginState _cachedPluginState;

    /// <summary>The plugin carried in this exe (null in a build without it).</summary>
    public static byte[]? EmbeddedPlugin
    {
        get
        {
            if (_plugin != null) return _plugin;
            using var s = Assembly.GetExecutingAssembly().GetManifestResourceStream(PluginFile);
            if (s == null) return null;
            using var m = new MemoryStream();
            s.CopyTo(m);
            return _plugin = m.ToArray();
        }
    }

    public static void InvalidatePluginStatusCache() { lock (StatusGate) _cachedPluginPath = null; }

    public static PluginState PluginStatus(string gameDir)
    {
        string path = Path.Combine(GameFolder.PluginFolder(gameDir), PluginFile);
        var info = new FileInfo(path);
        if (!info.Exists) return PluginState.Missing;
        var mine = EmbeddedPlugin;
        if (mine == null) return PluginState.Unknown;
        lock (StatusGate)
        {
            if (string.Equals(_cachedPluginPath, path, StringComparison.OrdinalIgnoreCase)
                && _cachedPluginLen == info.Length && _cachedPluginWriteUtc == info.LastWriteTimeUtc)
                return _cachedPluginState;
        }
        PluginState state;
        try
        {
            state = info.Length == mine.Length && File.ReadAllBytes(path).AsSpan().SequenceEqual(mine)
                ? PluginState.Current : PluginState.Outdated;
        }
        catch { state = PluginState.Outdated; }
        lock (StatusGate)
        {
            _cachedPluginPath = path;
            _cachedPluginLen = info.Length;
            _cachedPluginWriteUtc = info.LastWriteTimeUtc;
            _cachedPluginState = state;
        }
        return state;
    }

    private static void WritePluginAtomic(string folder, byte[] bytes)
    {
        Directory.CreateDirectory(folder);
        string target = Path.Combine(folder, PluginFile);
        if (File.Exists(target))
        {
            var attrs = File.GetAttributes(target);
            if ((attrs & FileAttributes.ReadOnly) != 0) File.SetAttributes(target, attrs & ~FileAttributes.ReadOnly);
        }
        string temp = target + ".tmp";
        File.WriteAllBytes(temp, bytes);
        File.Move(temp, target, overwrite: true);
    }

    /// <summary>Puts the plugin into the game. Returns null when done, else what went wrong (for the user).</summary>
    public static string? InstallPlugin(string gameDir)
    {
        var bytes = EmbeddedPlugin;
        if (bytes == null) return "This build of TruckPilot does not carry the plugin. Build it (plugin\\build) and run tools\\install-plugin.ps1.";
        if (GameRunning()) return "Close Euro Truck Simulator 2 first: the game keeps the plugin file locked while it runs.";
        string folder = GameFolder.PluginFolder(gameDir);
        try
        {
            WritePluginAtomic(folder, bytes);
            InvalidatePluginStatusCache();
            return null;
        }
        catch (UnauthorizedAccessException)
        {
            var err = Elevated("--install-plugin", gameDir, "The plugin could not be copied into the game folder.");
            InvalidatePluginStatusCache();
            return err;
        }
        catch (Exception ex) { return $"The plugin could not be copied: {ex.Message}"; }
    }

    /// <summary>The game folder needs administrator rights here: asks Windows to run just this step elevated.</summary>
    private static string? Elevated(string command, string gameDir, string failed)
    {
        string? exe = Environment.ProcessPath;
        if (string.IsNullOrEmpty(exe)) return failed;
        string cleanDir = gameDir.TrimEnd('\\', '/');
        try
        {
            using var p = Process.Start(new ProcessStartInfo(exe, $"{command} \"{cleanDir}\"") { UseShellExecute = true, Verb = "runas" });
            p?.WaitForExit();
            return p?.ExitCode == 0 ? null : failed;
        }
        catch (Win32Exception) { return "Windows needs administrator rights to change the game folder."; }
    }

    /// <summary>--install-plugin (the elevated step above).</summary>
    public static int InstallPluginCommand(string gameDir)
    {
        var bytes = EmbeddedPlugin;
        if (bytes == null || !GameFolder.Looks(gameDir)) return 2;
        if (GameRunning()) return 3;
        try
        {
            WritePluginAtomic(GameFolder.PluginFolder(gameDir), bytes);
            return 0;
        }
        catch { return 1; }
    }

    /// <summary>Takes the plugin out of the game. Returns null when done (or it was not there), else the problem.</summary>
    public static string? RemovePlugin(string gameDir, bool elevate = true)
    {
        string path = Path.Combine(GameFolder.PluginFolder(gameDir), PluginFile);
        if (!File.Exists(path)) return null;
        if (GameRunning()) return "Close Euro Truck Simulator 2 first: the game keeps the plugin file locked while it runs.";
        try
        {
            var attrs = File.GetAttributes(path);
            if ((attrs & FileAttributes.ReadOnly) != 0) File.SetAttributes(path, attrs & ~FileAttributes.ReadOnly);
            File.Delete(path);
            InvalidatePluginStatusCache();
            return null;
        }
        catch (UnauthorizedAccessException) when (elevate)
        {
            var err = Elevated("--remove-plugin", gameDir, "The plugin could not be removed from the game folder.");
            InvalidatePluginStatusCache();
            return err;
        }
        catch (Exception ex) { return $"The plugin could not be removed: {ex.Message}"; }
    }

    /// <summary>--remove-plugin (the elevated step above).</summary>
    public static int RemovePluginCommand(string gameDir) =>
        GameFolder.Looks(gameDir) && RemovePlugin(gameDir, elevate: false) == null ? 0 : 1;

    // ---- TruckPilot itself --------------------------------------------------------------------------------

    /// <summary>Copies this exe into the install folder and registers it. Returns null when done, else the problem.</summary>
    public static string? InstallApp(bool desktopShortcut)
    {
        string source = Environment.ProcessPath ?? "";
        if (!File.Exists(source)) return "Cannot find the setup file itself.";
        string temp = InstalledExe + ".new";
        try
        {
            CloseRunningApp();
            Directory.CreateDirectory(InstallFolder);
            File.Copy(source, temp, overwrite: true);
            File.Move(temp, InstalledExe, overwrite: true);

            Shortcut(StartMenuLink, InstalledExe);
            if (desktopShortcut) Shortcut(DesktopLink, InstalledExe);
            else if (File.Exists(DesktopLink)) File.Delete(DesktopLink);

            using var key = Registry.CurrentUser.CreateSubKey(UninstallKey);
            key.SetValue("DisplayName", "TruckPilot");
            key.SetValue("DisplayVersion", Version);
            key.SetValue("Publisher", "TruckPilot");
            key.SetValue("DisplayIcon", InstalledExe);
            key.SetValue("InstallLocation", InstallFolder);
            key.SetValue("UninstallString", $"\"{InstalledExe}\" --uninstall");
            key.SetValue("NoModify", 1, RegistryValueKind.DWord);
            key.SetValue("NoRepair", 1, RegistryValueKind.DWord);
            key.SetValue("EstimatedSize", (int)(new FileInfo(InstalledExe).Length / 1024), RegistryValueKind.DWord);
            return null;
        }
        catch (Exception ex)
        {
            try { if (File.Exists(temp)) File.Delete(temp); } catch { }
            return ex.Message;
        }
    }

    /// <summary>--uninstall: removes the plugin from the game (if it can), the shortcuts, the entry in installed apps and
    /// the program folder (after this process has ended). Settings and logs stay unless asked.</summary>
    public static int Uninstall(bool removeSettings, bool allowElevate = true)
    {
        CloseRunningApp();
        int exitCode = 0;
        if (GameFolder.Find() is string game)
        {
            if (RemovePlugin(game, elevate: allowElevate) != null) exitCode = 1;
        }
        try { if (File.Exists(StartMenuLink)) File.Delete(StartMenuLink); } catch { }
        try { if (File.Exists(DesktopLink)) File.Delete(DesktopLink); } catch { }
        try { Registry.CurrentUser.DeleteSubKeyTree(UninstallKey, throwOnMissingSubKey: false); } catch { }
        if (removeSettings) try { Directory.Delete(Settings.Folder, recursive: true); } catch { }
        // A running exe cannot delete itself: wait ~2 s using ping (works in WinExe with no console, unlike timeout)
        // and pass the path via environment variable so special characters in the folder name cannot break cmd.exe.
        string folder = InstallFolder.TrimEnd('\\', '/');
        if (Directory.Exists(folder))
        {
            var psi = new ProcessStartInfo("cmd.exe", "/c ping -n 3 127.0.0.1 >nul & rmdir /s /q \"%TP_DEL_DIR%\"")
            {
                CreateNoWindow = true,
                UseShellExecute = false,
                WorkingDirectory = Path.GetTempPath(),
            };
            psi.Environment["TP_DEL_DIR"] = folder;
            Process.Start(psi);
        }
        return exitCode;
    }

    /// <summary>Asks a running TruckPilot to close (it listens for this) and waits a moment for it.</summary>
    private static void CloseRunningApp()
    {
        try
        {
            using var quit = EventWaitHandle.OpenExisting(@"Local\TruckPilot.App.Quit");
            quit.Set();
            for (int i = 0; i < 50 && IsProcessRunning("TruckPilot", Environment.ProcessId); i++) Thread.Sleep(100);
        }
        catch (WaitHandleCannotBeOpenedException) { }
        catch (Exception) { }
    }

    private static void Shortcut(string link, string target)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(link)!);
        var type = Type.GetTypeFromProgID("WScript.Shell") ?? throw new InvalidOperationException("Windows Script Host is not available");
        dynamic shell = Activator.CreateInstance(type)!;
        try
        {
            dynamic shortcut = shell.CreateShortcut(link);
            try
            {
                shortcut.TargetPath = target;
                shortcut.WorkingDirectory = Path.GetDirectoryName(target);
                shortcut.IconLocation = target + ",0";
                shortcut.Description = "TruckPilot: driver assist for Euro Truck Simulator 2";
                shortcut.Save();
            }
            finally { System.Runtime.InteropServices.Marshal.FinalReleaseComObject(shortcut); }
        }
        finally { System.Runtime.InteropServices.Marshal.FinalReleaseComObject(shell); }
    }
}
