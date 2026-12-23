using System.IO.MemoryMappedFiles;

namespace TruckPilot.Ipc;

/// <summary>
/// Shared memory link to the game plugin. Either side may create the mappings first.
/// </summary>
public sealed class SharedMemoryLink : IDisposable
{
    private readonly TelemetryReader _telemetry;
    private readonly MemoryMappedFile _controlFile;
    private readonly MemoryMappedViewAccessor _control;
    private uint _heartbeat;
    private uint _controlSequence;
    private bool _wroteControl;

    public SharedMemoryLink()
    {
        TelemetryReader? telemetry = null;
        MemoryMappedFile? controlFile = null;
        MemoryMappedViewAccessor? control = null;
        try
        {
            telemetry = new TelemetryReader();
            controlFile = MemoryMappedFile.CreateOrOpen(SharedNames.ControlMapping, SharedNames.ControlSize);
            control = controlFile.CreateViewAccessor(0, SharedNames.ControlSize);
            _telemetry = telemetry;
            _controlFile = controlFile;
            _control = control;
            _controlSequence = _control.ReadUInt32(8) & ~1u;
            _heartbeat = _control.ReadUInt32(12);
        }
        catch
        {
            control?.Dispose();
            controlFile?.Dispose();
            telemetry?.Dispose();
            throw;
        }
    }

    /// <summary>Seqlock read. Returns false if nothing valid has been published yet.</summary>
    public bool TryReadTelemetry(out TpTelemetry t) => _telemetry.TryRead(out t);

    /// <summary>Writes the control block and bumps the heartbeat. Call this every tick (well under 250 ms apart).</summary>
    public void WriteControl(in TpControl c)
    {
        _wroteControl = true;
        _heartbeat++;
        _control.Write(8, _controlSequence + 1); // odd: writing
        Thread.MemoryBarrier();
        _control.Write(0, SharedNames.ControlMagic);
        _control.Write(4, SharedNames.LayoutVersion);
        _control.Write(12, _heartbeat);
        _control.Write(16, (byte)(c.Enable ? 1 : 0));
        _control.Write(20, Sanitize(c.Steering, -1, 1));
        _control.Write(24, Sanitize(c.Aforward, 0, 1));
        _control.Write(28, Sanitize(c.Abackward, 0, 1));
        _control.Write(32, (uint)c.Buttons);
        Thread.MemoryBarrier();
        _controlSequence += 2;
        _control.Write(8, _controlSequence); // even: done
    }

    private static float Sanitize(float v, float lo, float hi) => float.IsFinite(v) ? Math.Clamp(v, lo, hi) : 0f;

    public void Dispose()
    {
        // A telemetry-only observer must never overwrite another instance's live commands on exit.
        if (_wroteControl)
            try { WriteControl(new TpControl { Enable = false }); } catch { /* best effort */ }
        _telemetry.Dispose();
        _control.Dispose();
        _controlFile.Dispose();
    }
}
