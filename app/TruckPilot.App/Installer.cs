using System.ComponentModel;
using System.Diagnostics;
using System.Reflection;
using System.Security.Cryptography;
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

    public static bool GameRunning() => Process.GetProcessesByName("eurotrucks2").Length > 0;

    // ---- the game plugin ----------------------------------------------------------------------------------

    private static byte[]? _plugin;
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

    public static PluginState PluginStatus(string gameDir)
    {
        string path = Path.Combine(GameFolder.PluginFolder(gameDir), PluginFile);
        if (!File.Exists(path)) return PluginState.Missing;
        var mine = EmbeddedPlugin;
        if (mine == null) return PluginState.Unknown;
        try { return SHA256.HashData(File.ReadAllBytes(path)).AsSpan().SequenceEqual(SHA256.HashData(mine)) ? PluginState.Current : PluginState.Outdated; }
        catch { return PluginState.Outdated; }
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
            Directory.CreateDirectory(folder);
            File.WriteAllBytes(Path.Combine(folder, PluginFile), bytes);
            return null;
        }
        catch (UnauthorizedAccessException)
        {
            return Elevated("--install-plugin", gameDir, "The plugin could not be copied into the game folder.");
        }
        catch (Exception ex) { return $"The plugin could not be copied: {ex.Message}"; }
    }

    /// <summary>The game folder needs administrator rights here: asks Windows to run just this step elevated.</summary>
    private static string? Elevated(string command, string gameDir, string failed)
    {
        try
        {
            using var p = Process.Start(new ProcessStartInfo(Environment.ProcessPath!, $"{command} \"{gameDir}\"") { UseShellExecute = true, Verb = "runas" });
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
        try
        {
            string folder = GameFolder.PluginFolder(gameDir);
            Directory.CreateDirectory(folder);
            File.WriteAllBytes(Path.Combine(folder, PluginFile), bytes);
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
        try { File.Delete(path); return null; }
        catch (UnauthorizedAccessException) when (elevate) { return Elevated("--remove-plugin", gameDir, "The plugin could not be removed from the game folder."); }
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
        try
        {
            CloseRunningApp();
            Directory.CreateDirectory(InstallFolder);
            string temp = InstalledExe + ".new";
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
        catch (Exception ex) { return ex.Message; }
    }

    /// <summary>--uninstall: removes the plugin from the game (if it can), the shortcuts, the entry in installed apps and
    /// the program folder (after this process has ended). Settings and logs stay unless asked.</summary>
    public static int Uninstall(bool removeSettings)
    {
        CloseRunningApp();
        if (GameFolder.Find() is string game) RemovePlugin(game, elevate: false);
        try { if (File.Exists(StartMenuLink)) File.Delete(StartMenuLink); } catch { }
        try { if (File.Exists(DesktopLink)) File.Delete(DesktopLink); } catch { }
        try { Registry.CurrentUser.DeleteSubKeyTree(UninstallKey, throwOnMissingSubKey: false); } catch { }
        if (removeSettings) try { Directory.Delete(Settings.Folder, recursive: true); } catch { }
        // a running exe cannot delete itself: a short-lived command does it once we are gone
        string folder = InstallFolder;
        if (Directory.Exists(folder))
            Process.Start(new ProcessStartInfo("cmd.exe", $"/c timeout /t 2 /nobreak >nul & rmdir /s /q \"{folder}\"") { CreateNoWindow = true, UseShellExecute = false, WorkingDirectory = Path.GetTempPath() });
        return 0;
    }

    /// <summary>Asks a running TruckPilot to close (it listens for this) and waits a moment for it.</summary>
    private static void CloseRunningApp()
    {
        try
        {
            using var quit = EventWaitHandle.OpenExisting(@"Local\TruckPilot.App.Quit");
            quit.Set();
            for (int i = 0; i < 50 && Process.GetProcessesByName("TruckPilot").Any(p => p.Id != Environment.ProcessId); i++) Thread.Sleep(100);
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
            shortcut.TargetPath = target;
            shortcut.WorkingDirectory = Path.GetDirectoryName(target);
            shortcut.IconLocation = target + ",0";
            shortcut.Description = "TruckPilot: driver assist for Euro Truck Simulator 2";
            shortcut.Save();
        }
        finally { System.Runtime.InteropServices.Marshal.FinalReleaseComObject(shell); }
    }
}
