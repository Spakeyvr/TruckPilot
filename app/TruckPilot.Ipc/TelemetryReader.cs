using System.IO.MemoryMappedFiles;
using System.Runtime.CompilerServices;

namespace TruckPilot.Ipc;

/// <summary>Read-only view of the plugin's telemetry block. Never touches the control block, so any number of tools can use it.</summary>
public sealed class TelemetryReader : IDisposable
{
    private readonly MemoryMappedFile _file;
    private readonly MemoryMappedViewAccessor _view;

    public TelemetryReader()
    {
        if (Unsafe.SizeOf<TpTelemetry>() != SharedNames.TelemetrySize)
            throw new InvalidOperationException($"TpTelemetry is {Unsafe.SizeOf<TpTelemetry>()} bytes, expected {SharedNames.TelemetrySize}");
        _file = MemoryMappedFile.CreateOrOpen(SharedNames.TelemetryMapping, SharedNames.TelemetrySize);
        try { _view = _file.CreateViewAccessor(0, SharedNames.TelemetrySize, MemoryMappedFileAccess.Read); }
        catch { _file.Dispose(); throw; }
    }

    /// <summary>Seqlock read. Returns false if nothing valid has been published yet.</summary>
    public bool TryRead(out TpTelemetry t)
    {
        for (int attempt = 0; attempt < 16; attempt++)
        {
            uint s1 = _view.ReadUInt32(8);
            if ((s1 & 1) != 0) { Thread.SpinWait(20); continue; }
            Thread.MemoryBarrier();
            _view.Read(0, out t);
            Thread.MemoryBarrier();
            if (_view.ReadUInt32(8) == s1)
                return t.Magic == SharedNames.TelemetryMagic && t.LayoutVersion == SharedNames.LayoutVersion;
            Thread.SpinWait(20);
        }
        t = default;
        return false;
    }

    public void Dispose()
    {
        _view.Dispose();
        _file.Dispose();
    }
}
