using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace TruckPilot.Traffic;

/// <summary>
/// Read-only window into another process. Opens the process with PROCESS_VM_READ | PROCESS_QUERY_INFORMATION only;
/// there is no write, no thread access and no debugger here on purpose.
/// </summary>
public sealed unsafe class ProcessMemory : IDisposable
{
    private const uint ProcessVmRead = 0x0010;
    private const uint ProcessQueryInformation = 0x0400;

    public const uint MemCommit = 0x1000;
    public const uint MemPrivate = 0x20000;
    public const uint MemImage = 0x1000000;
    public const uint PageGuard = 0x100;
    public const uint PageNoAccess = 0x01;

    [StructLayout(LayoutKind.Sequential)]
    public struct MemoryBasicInformation
    {
        public ulong BaseAddress;
        public ulong AllocationBase;
        public uint AllocationProtect;
        public uint Alignment1;
        public ulong RegionSize;
        public uint State;
        public uint Protect;
        public uint Type;
        public uint Alignment2;
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern IntPtr OpenProcess(uint access, bool inherit, int pid);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool CloseHandle(IntPtr handle);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool ReadProcessMemory(IntPtr process, ulong address, byte* buffer, nuint size, out nuint read);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern nuint VirtualQueryEx(IntPtr process, ulong address, out MemoryBasicInformation info, nuint length);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool GetExitCodeProcess(IntPtr process, out uint code);

    private IntPtr _handle;

    public int ProcessId { get; }
    public ulong ModuleBase { get; }
    public int ModuleSize { get; }
    public string ModulePath { get; }
    public string FileVersion { get; }

    private ProcessMemory(IntPtr handle, int pid, ulong moduleBase, int moduleSize, string path, string version)
    {
        _handle = handle;
        ProcessId = pid;
        ModuleBase = moduleBase;
        ModuleSize = moduleSize;
        ModulePath = path;
        FileVersion = version;
    }

    /// <summary>Opens the first process with the given name (without ".exe"). Returns null and a reason on failure.</summary>
    public static ProcessMemory? Open(string processName, out string error)
    {
        error = "";
        Process[] found;
        try { found = Process.GetProcessesByName(processName); }
        catch (Exception e) { error = "process list failed: " + e.Message; return null; }
        if (found.Length == 0) { error = processName + ".exe is not running"; return null; }

        try
        {
            foreach (Process p in found)
            {
                try
                {
                    ProcessModule? main = p.MainModule;
                    if (main == null) { error = "main module not readable"; continue; }
                    ulong baseAddr = (ulong)main.BaseAddress;
                    int modSize = main.ModuleMemorySize;
                    string modPath = main.FileName ?? "";
                    string version = "";
                    try { version = main.FileVersionInfo.FileVersion ?? ""; } catch { /* version is informational */ }
                    IntPtr h = OpenProcess(ProcessVmRead | ProcessQueryInformation, false, p.Id);
                    if (h == IntPtr.Zero) { error = "OpenProcess failed, error " + Marshal.GetLastWin32Error(); continue; }
                    return new ProcessMemory(h, p.Id, baseAddr, modSize, modPath, version);
                }
                catch (Exception e)
                {
                    error = "attach failed: " + e.Message;
                }
            }
            return null;
        }
        finally
        {
            foreach (Process p in found) p.Dispose();
        }
    }

    public bool IsAlive
    {
        get
        {
            if (_handle == IntPtr.Zero) return false;
            return GetExitCodeProcess(_handle, out uint code) && code == 259; // STILL_ACTIVE
        }
    }

    public bool Read(ulong address, Span<byte> buffer)
    {
        if (_handle == IntPtr.Zero || buffer.Length == 0) return false;
        fixed (byte* b = buffer)
            return ReadProcessMemory(_handle, address, b, (nuint)buffer.Length, out nuint n) && n == (nuint)buffer.Length;
    }

    /// <summary>Reads as much as is readable; returns the number of bytes read from the start (stops at the first gap).</summary>
    public int ReadPartial(ulong address, Span<byte> buffer)
    {
        if (_handle == IntPtr.Zero || buffer.Length == 0) return 0;
        fixed (byte* b = buffer)
        {
            if (ReadProcessMemory(_handle, address, b, (nuint)buffer.Length, out nuint n)) return (int)n;
            return (int)n;
        }
    }

    public bool Read<T>(ulong address, out T value) where T : unmanaged
    {
        value = default;
        if (_handle == IntPtr.Zero) return false;
        fixed (T* p = &value)
            return ReadProcessMemory(_handle, address, (byte*)p, (nuint)sizeof(T), out nuint n) && n == (nuint)sizeof(T);
    }

    public ulong ReadPtr(ulong address) => Read(address, out ulong v) ? v : 0;

    public bool Query(ulong address, out MemoryBasicInformation info)
    {
        if (_handle == IntPtr.Zero) { info = default; return false; }
        return VirtualQueryEx(_handle, address, out info, (nuint)Unsafe.SizeOf<MemoryBasicInformation>()) != 0;
    }

    /// <summary>Committed regions without guard / no-access protection, in address order.</summary>
    public IEnumerable<MemoryBasicInformation> Regions()
    {
        ulong address = 0x10000;
        while (address < 0x7FFF_FFFF_0000)
        {
            if (!Query(address, out MemoryBasicInformation info) || info.RegionSize == 0) yield break;
            if (info.State == MemCommit && (info.Protect & (PageGuard | PageNoAccess)) == 0 && info.Protect != 0)
                yield return info;
            ulong next = info.BaseAddress + info.RegionSize;
            if (next <= address) yield break;
            address = next;
        }
    }

    /// <summary>User-mode pointer plausibility (canonical, aligned to 8, not tiny).</summary>
    public static bool LooksLikePointer(ulong p) => p >= 0x10000 && p < 0x7FFF_FFFF_0000 && (p & 7) == 0;

    ~ProcessMemory() => ReleaseHandle();

    private void ReleaseHandle()
    {
        IntPtr h = Interlocked.Exchange(ref _handle, IntPtr.Zero);
        if (h != IntPtr.Zero) CloseHandle(h);
    }

    public void Dispose()
    {
        ReleaseHandle();
        GC.SuppressFinalize(this);
    }
}
