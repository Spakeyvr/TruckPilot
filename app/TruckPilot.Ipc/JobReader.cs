using System.IO.MemoryMappedFiles;
using System.Runtime.InteropServices;
using System.Text;

namespace TruckPilot.Ipc;

/// <summary>Mirror of tp_job_t in plugin/src/truckpilot_shared.h (316 bytes).</summary>
[StructLayout(LayoutKind.Sequential, Pack = 1)]
public unsafe struct TpJob
{
    public const string Mapping = @"Local\TruckPilot.Job.v1";
    public const uint MagicValue = 0x424A5054;   // 'TPJB'
    public const uint Layout = 1;
    public const int Size = 316;

    public uint Magic, LayoutVersion, Sequence, JobSerial;
    public byte JobActive, SpecialJob, TrailerConnected, Pad0;
    public fixed byte DestinationCityId[64];
    public fixed byte DestinationCompanyId[64];
    public fixed byte SourceCityId[64];
    public fixed byte SourceCompanyId[64];
    public uint PlannedDistanceKm;
    public double TrailerX, TrailerY, TrailerZ;
    public float TrailerHeading, TrailerPitch, TrailerRoll;

    public readonly string DestinationCity { get { fixed (byte* p = DestinationCityId) return Text(p); } }
    public readonly string DestinationCompany { get { fixed (byte* p = DestinationCompanyId) return Text(p); } }
    public readonly string SourceCity { get { fixed (byte* p = SourceCityId) return Text(p); } }
    public readonly string SourceCompany { get { fixed (byte* p = SourceCompanyId) return Text(p); } }

    private static string Text(byte* p)
    {
        int n = 0;
        while (n < 64 && p[n] != 0) n++;
        return Encoding.UTF8.GetString(p, n);
    }
}

/// <summary>
/// Read-only view of the plugin's job block. A plugin from before this block existed never writes it; then
/// <see cref="TryRead"/> keeps returning false (see <see cref="PluginHasJobs"/>).
/// </summary>
public sealed class JobReader : IDisposable
{
    private readonly MemoryMappedFile _file;
    private readonly MemoryMappedViewAccessor _view;

    public JobReader()
    {
        if (Marshal.SizeOf<TpJob>() != TpJob.Size) throw new InvalidOperationException($"TpJob is {Marshal.SizeOf<TpJob>()} bytes, expected {TpJob.Size}");
        _file = MemoryMappedFile.CreateOrOpen(TpJob.Mapping, TpJob.Size);
        try { _view = _file.CreateViewAccessor(0, TpJob.Size, MemoryMappedFileAccess.Read); }
        catch { _file.Dispose(); throw; }
    }

    /// <summary>True once a plugin that knows about jobs has written the block.</summary>
    public bool PluginHasJobs => _view.ReadUInt32(0) == TpJob.MagicValue;

    public bool TryRead(out TpJob job)
    {
        for (int attempt = 0; attempt < 16; attempt++)
        {
            uint s1 = _view.ReadUInt32(8);
            if ((s1 & 1) != 0) { Thread.SpinWait(20); continue; }
            Thread.MemoryBarrier();
            _view.Read(0, out job);
            Thread.MemoryBarrier();
            if (_view.ReadUInt32(8) == s1) return job.Magic == TpJob.MagicValue && job.LayoutVersion == TpJob.Layout;
            Thread.SpinWait(20);
        }
        job = default;
        return false;
    }

    public void Dispose()
    {
        _view.Dispose();
        _file.Dispose();
    }
}
