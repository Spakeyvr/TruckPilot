using System.Globalization;
using TruckPilot.Ipc;
using TruckPilot.Traffic;

namespace TruckPilot.MemScan;

internal static class Program
{
    private static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        string cmd = args.Length > 0 ? args[0] : "help";
        try
        {
            switch (cmd)
            {
                case "live": return LiveCommands.Live(args);
                case "list": return LiveCommands.List(args);
                case "track": return LiveCommands.TrackCheck(args);
                case "respawn": return RespawnProbe.Run(args);
                case "raw": return RawList.Run();
                case "selftest": return SelfTest.Run();
                case "lanecheck": return LaneCheckCommand.Run(args);
                case "gps": return Gps();
                case "sig": return Sig(args);
                case "dump": return Dump(args);
                case "ptr": return Ptr(args);
                case "posscan": return PosScan(args);
                default:
                    Console.WriteLine("commands:");
                    Console.WriteLine("  live [maxDist=250] [hz=4] [seconds]   refreshing table of traffic around the truck");
                    Console.WriteLine("  list [maxDist]                        the same table once");
                    Console.WriteLine("  track [seconds=30] [hz=20]            follow every vehicle and check speed / heading / persistence");
                    Console.WriteLine("  lanecheck [seconds=20] [maxDist=400]  compare traffic positions with our lane map");
                    Console.WriteLine("  gps                                   GPS route from game memory next to the SDK's own navigation values");
                    Console.WriteLine("  selftest                              fail-soft paths and read cost");
                    Console.WriteLine("research: raw | respawn [seconds] | sig <pattern...> | dump <addr|exe+rva> [len] | ptr <lo> [hi] [max] | posscan [radius] [samples] [ms]");
                    return 1;
            }
        }
        catch (Exception e)
        {
            Console.WriteLine("error: " + e);
            return 2;
        }
    }

    internal static ProcessMemory? Attach()
    {
        ProcessMemory? pm = ProcessMemory.Open("eurotrucks2", out string err);
        if (pm == null) Console.WriteLine("cannot attach: " + err);
        return pm;
    }

    /// <summary>The SDK publishes the same distance and time, so a wrong offset in GpsReader shows up as a mismatch.</summary>
    private static int Gps()
    {
        using var reader = new GpsReader();
        using var tel = new TelemetryReader();
        GpsSnapshot g = reader.Read();
        Console.WriteLine($"gps: {g.Status}");
        Console.WriteLine($"  memory: {g.NavDistance:0.0} m, {g.NavTime:0.0} s");
        if (tel.TryRead(out TpTelemetry t)) Console.WriteLine($"  SDK:    {t.NavigationDistance:0.0} m, {t.NavigationTime:0.0} s");
        else Console.WriteLine("  SDK:    no telemetry");
        foreach (GpsNode n in g.Destinations) Console.WriteLine($"  destination 0x{n.NodeUid:X} at {n.X:0.0} {n.Y:0.0} {n.Z:0.0}");
        return g.Ok ? 0 : 1;
    }

    private static int Sig(string[] args)
    {
        using ProcessMemory? pm = Attach();
        if (pm == null) return 1;
        Console.WriteLine($"pid {pm.ProcessId}, base {pm.ModuleBase:X}, size {pm.ModuleSize:X}, version '{pm.FileVersion}'");
        byte[] image = Research.ReadModule(pm);
        string pattern = string.Join(' ', args.Skip(1));
        var hits = Research.FindPattern(image, pattern);
        Console.WriteLine($"{hits.Count} matches");
        foreach (int h in hits.Take(20))
        {
            Console.Write($"exe+{h:X}: ");
            for (int k = 0; k < 40 && h + k < image.Length; k++) Console.Write($"{image[h + k]:X2} ");
            Console.WriteLine();
        }
        return 0;
    }

    private static int Dump(string[] args)
    {
        using ProcessMemory? pm = Attach();
        if (pm == null) return 1;
        string a = args[1];
        ulong addr = a.StartsWith("exe+", StringComparison.OrdinalIgnoreCase) ? pm.ModuleBase + Research.ParseAddr(a[4..]) : Research.ParseAddr(a);
        int len = args.Length > 2 ? (int)Research.ParseAddr(args[2]) : 0x100;
        Console.WriteLine($"{addr:X}:");
        Research.Dump(pm, addr, len);
        return 0;
    }

    private static int Ptr(string[] args)
    {
        using ProcessMemory? pm = Attach();
        if (pm == null) return 1;
        ulong lo = Research.ParseAddr(args[1]);
        ulong hi = args.Length > 2 ? Research.ParseAddr(args[2]) : lo;
        int max = args.Length > 3 ? int.Parse(args[3]) : 200;
        Research.PointerScan(pm, lo, hi, max);
        return 0;
    }

    private static int PosScan(string[] args)
    {
        using ProcessMemory? pm = Attach();
        if (pm == null) return 1;
        using var tel = new TelemetryReader();
        double radius = args.Length > 1 ? double.Parse(args[1]) : 400;
        int samples = args.Length > 2 ? int.Parse(args[2]) : 5;
        int ms = args.Length > 3 ? int.Parse(args[3]) : 200;
        Research.PositionScan(pm, tel, radius, samples, ms);
        return 0;
    }
}
