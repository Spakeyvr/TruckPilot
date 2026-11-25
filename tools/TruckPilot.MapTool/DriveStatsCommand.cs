using System.Globalization;

namespace TruckPilot.MapTool;

/// <summary>
/// Summarizes a drive recording made by the live window: how often the truck was matched to a lane and how far
/// from the lane center it drove. A driver who stays in lane should sit within about a meter of the center with
/// no steady bias; a bias on one road type means that type's lane positions are wrong.
/// </summary>
internal static class DriveStatsCommand
{
    /// <summary>Reads a recording even while the live window is still writing to it.</summary>
    public static IEnumerable<string> ReadLines(string path)
    {
        using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete);
        using var reader = new StreamReader(stream);
        while (reader.ReadLine() is string line) yield return line;
    }

    public static int Run(string[] args)
    {
        string? path = args.Length > 1 ? args[1] : null;
        if (path == null)
        {
            if (!Directory.Exists(DriveRecorder.Folder)) { Console.WriteLine($"no recordings yet in {DriveRecorder.Folder}"); return 1; }
            path = Directory.GetFiles(DriveRecorder.Folder, "drive_*.csv").OrderBy(f => f).LastOrDefault();
            if (path == null) { Console.WriteLine($"no recordings yet in {DriveRecorder.Folder}"); return 1; }
        }
        var c = CultureInfo.InvariantCulture;
        var rows = new List<(double T, double X, double Z, float Speed, string Kind, string Name, string Lane, float Offset, float Angle)>();
        foreach (string line in ReadLines(path).Skip(1))
        {
            var f = line.Split(',');
            if (f.Length < 14) continue;
            bool has = f[7] != "none";
            rows.Add((double.Parse(f[0], c), double.Parse(f[1], c), double.Parse(f[3], c), float.Parse(f[5], c), f[7], f[8], f[9] + "/" + f[10],
                has ? float.Parse(f[12], c) : 0, has ? float.Parse(f[13], c) : 0));
        }
        if (rows.Count < 2) { Console.WriteLine($"{path}: no samples"); return 1; }

        double distance = 0;
        for (int i = 1; i < rows.Count; i++)
        {
            double d = Math.Sqrt(Math.Pow(rows[i].X - rows[i - 1].X, 2) + Math.Pow(rows[i].Z - rows[i - 1].Z, 2));
            if (d < 50) distance += d;      // skip teleports
        }
        Console.WriteLine($"{Path.GetFileName(path)}: {rows.Count} samples, {rows.Count / 10.0 / 60:0.0} min of driving, {distance / 1000:0.0} km");

        void Group(string title, IEnumerable<(float Offset, float Angle)> samples)
        {
            var list = samples.ToList();
            if (list.Count == 0) return;
            var abs = list.Select(s => MathF.Abs(s.Offset)).Order().ToList();
            float P(double q) => abs[(int)Math.Min(abs.Count - 1, abs.Count * q)];
            Console.WriteLine($"  {title,-34} {list.Count,6} samples   mean offset {list.Average(s => s.Offset),6:+0.00;-0.00} m   |offset| median {P(0.5):0.00}  90% {P(0.9):0.00}  99% {P(0.99):0.00} m" +
                              $"   outside lane {100.0 * abs.Count(a => a > 2.25f) / abs.Count:0.0}%   mean |angle| {list.Average(s => MathF.Abs(s.Angle)):0.0} deg");
        }

        int none = rows.Count(r => r.Kind == "none");
        Console.WriteLine($"  no lane within reach: {100.0 * none / rows.Count:0.0}% of samples");
        Group("all roads", rows.Where(r => r.Kind == "road").Select(r => (r.Offset, r.Angle)));
        Group("all junctions", rows.Where(r => r.Kind == "prefab").Select(r => (r.Offset, r.Angle)));
        Console.WriteLine("  by road type and lane (offset + = right of the lane center):");
        foreach (var g in rows.Where(r => r.Kind == "road").GroupBy(r => $"{r.Name} lane {r.Lane}").OrderByDescending(g => g.Count()).Take(15))
            Group("  " + g.Key, g.Select(r => (r.Offset, r.Angle)));
        Console.WriteLine("  by junction model:");
        foreach (var g in rows.Where(r => r.Kind == "prefab").GroupBy(r => r.Name).OrderByDescending(g => g.Count()).Take(10))
            Group("  " + g.Key, g.Select(r => (r.Offset, r.Angle)));
        return 0;
    }
}
