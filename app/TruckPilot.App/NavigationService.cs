using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using TruckPilot.Ipc;
using TruckPilot.Map;
using TruckPilot.Traffic;

namespace TruckPilot.App;

/// <summary>
/// Keeps a route plan to the current navigation destination, worked out in the background:
///  - Primary source: live ETS2 GPS destination (<see cref="GpsReader"/>), which covers custom map waypoints,
///    Freight Market / Cargo Market pickups before attaching a trailer, External Contracts, Quick Jobs,
///    Special Transport, garages, gas stations, and service stops.
///  - Fallback source: the game plugin's job configuration (<see cref="JobReader"/>), routing to the pickup
///    company while no trailer is connected and to the destination depot once hitched.
///  - Manual override: <see cref="SetManualDestination"/> for testing without a job or GPS.
/// The road graph is built once, on the first route.
/// </summary>
internal sealed class NavigationService : IDisposable
{
    private readonly LaneMap _map;
    private readonly JobReader? _jobs;
    private readonly GpsReader _gps = new();
    private readonly Thread _thread;
    private volatile bool _quit;
    private LaneGraph? _graph;
    private volatile RoutePlan? _plan;
    private volatile string _status = "";
    private (string Company, string City)? _manual;
    private string? _plannedKey;
    private string _lastLoggedGpsDests = "";
    private readonly object _gate = new();

    public NavigationService(LaneMap map)
    {
        _map = map;
        try { _jobs = new JobReader(); } catch (Exception ex) { _status = $"Navigation unavailable: {ex.Message}"; }
        _thread = new Thread(Loop) { IsBackground = true, Name = "navigation", Priority = ThreadPriority.BelowNormal };
        _thread.Start();
    }

    /// <summary>The plan to the destination, or null when there is none (no route/job, destination not found, still planning).</summary>
    public RoutePlan? Plan => _plan;
    /// <summary>One line for the screen about the route.</summary>
    public string Status => _status;

    public void SetManualDestination(string company, string city) { lock (_gate) { _manual = (company.ToLowerInvariant(), city.ToLowerInvariant()); _plannedKey = null; } }
    public void ClearManualDestination() { lock (_gate) { _manual = null; _plannedKey = null; } }

    private void Loop()
    {
        int errorBackoffMs = 500;
        try
        {
            while (!_quit)
            {
                int sleepMs = 500;
                try
                {
                    Step();
                    errorBackoffMs = 500;
                }
                catch (Exception ex)
                {
                    _status = $"Navigation error: {ex.Message}";
                    _plan = null;
                    _plannedKey = null;
                    sleepMs = errorBackoffMs;
                    errorBackoffMs = Math.Min(errorBackoffMs * 2, 15000);
                }
                for (int i = 0; i < sleepMs / 100 && !_quit; i++) Thread.Sleep(100);
            }
        }
        finally
        {
            _gps.Dispose();
            _jobs?.Dispose();
        }
    }

    private void Step()
    {
        (string Company, string City)? manual;
        lock (_gate) manual = _manual;
        if (manual != null)
        {
            string key = $"manual:{manual.Value.Company}:{manual.Value.City}";
            if (_plannedKey == key) return;
            PlanCompany(key, manual.Value.Company, manual.Value.City, "Route to");
            return;
        }

        // Read both live ETS2 GPS (handles custom pins + all job/pickup types) and plugin JobReader (fallback & friendly job naming).
        var gps = _gps.Read();
        TpJob job = default;
        bool hasJob = _jobs != null && _jobs.PluginHasJobs && _jobs.TryRead(out job);

        if (gps.Ok)
        {
            LogGpsDestinationsIfChanged(gps);
            if (!gps.HasRoute)
            {
                if (_plannedKey != "none")
                {
                    _plan = null;
                    _plannedKey = "none";
                    _status = "No GPS route: following the road";
                }
                return;
            }

            var targetNode = gps.Destinations[0];
            string key = $"gps:{targetNode.NodeUid:X}:{(hasJob && job.JobActive != 0 ? job.JobSerial : 0)}:{(hasJob ? job.TrailerConnected : 0)}";
            if (_plannedKey == key) return;

            _status = "Planning GPS route...";
            var sw = Stopwatch.StartNew();
            _graph ??= new LaneGraph(_map);
            var pos = new Vector3(targetNode.X, targetNode.Y, targetNode.Z);
            var destination = RoutePlan.FindAtNode(_graph, targetNode.NodeUid, pos, "GPS point");
            if (destination == null)
            {
                _plan = null;
                _plannedKey = key;
                _status = "GPS destination not found on road network";
                return;
            }

            _plan = new RoutePlan(_graph, destination);
            _plannedKey = key;
            _status = DescribeGpsDestination(destination, hasJob ? job : default);
            Console.WriteLine($"navigation: planned GPS node 0x{targetNode.NodeUid:X} ({_status}) in {sw.ElapsedMilliseconds} ms");
            return;
        }

        // Fallback when GpsReader cannot attach (e.g. unverified game version): use plugin JobReader.
        if (_jobs == null) return;
        if (!_jobs.PluginHasJobs)
        {
            _plan = null; _plannedKey = null;
            _status = "Navigation: needs the new game plugin (quit the game, run tools\\install-plugin.ps1)";
            return;
        }
        if (!hasJob) return;
        if (job.JobActive == 0)
        {
            if (_plannedKey != "nojob") { _plan = null; _plannedKey = "nojob"; _status = "No job: following the road"; }
            return;
        }
        if (job.TrailerConnected == 0 && job.SourceCompany.Length > 0 && job.SourceCity.Length > 0)
        {
            string key = $"pickup:{job.JobSerial}:{job.SourceCompany}:{job.SourceCity}";
            if (_plannedKey == key) return;
            PlanCompany(key, job.SourceCompany, job.SourceCity, "Pickup at");
            return;
        }
        if (job.SpecialJob != 0 || job.DestinationCompany.Length == 0)
        {
            string key = $"city:{job.JobSerial}:{job.DestinationCity}";
            if (_plannedKey == key) return;
            _status = $"Planning the route to {Title(job.DestinationCity)}...";
            _graph ??= new LaneGraph(_map);
            var cityDest = job.DestinationCity.Length > 0 ? RoutePlan.FindCity(_graph, job.DestinationCity) : null;
            if (cityDest == null) { _plan = null; _plannedKey = key; _status = $"Special transport to {Title(job.DestinationCity)}: no route"; return; }
            _plan = new RoutePlan(_graph, cityDest);
            _plannedKey = key;
            _status = $"Route to {Title(job.DestinationCity)}";
            return;
        }
        string jobKey = $"job:{job.JobSerial}:{job.DestinationCompany}:{job.DestinationCity}";
        if (_plannedKey == jobKey) return;
        PlanCompany(jobKey, job.DestinationCompany, job.DestinationCity, "Route to");
    }

    private void PlanCompany(string key, string company, string city, string verb)
    {
        _status = $"Planning the route to {Title(company)}, {Title(city)}...";
        var sw = Stopwatch.StartNew();
        _graph ??= new LaneGraph(_map);
        var destination = RoutePlan.Find(_graph, company, city);
        if (destination == null)
        {
            _plan = null; _plannedKey = key;
            _status = $"{Title(company)}, {Title(city)}: depot not found in the map, no route";
            return;
        }
        _plan = new RoutePlan(_graph, destination);
        _plannedKey = key;
        _status = $"{verb} {Title(company)}, {Title(city)}";
        Console.WriteLine($"navigation: planned to {company} in {city} in {sw.ElapsedMilliseconds} ms");
    }

    private void LogGpsDestinationsIfChanged(in GpsSnapshot gps)
    {
        string sig = gps.Destinations.Length == 0
            ? ""
            : string.Join("  ", gps.Destinations.Select((d, i) => string.Create(CultureInfo.InvariantCulture, $"[{i}]=0x{d.NodeUid:X}({d.X:0.1},{d.Y:0.1},{d.Z:0.1})")));
        if (sig == _lastLoggedGpsDests) return;
        _lastLoggedGpsDests = sig;
        try
        {
            Directory.CreateDirectory(DriveLog.Folder);
            string path = Path.Combine(DriveLog.Folder, "gps_destinations.log");
            if (File.Exists(path) && new FileInfo(path).Length > 512 * 1024) File.WriteAllText(path, "");
            string line = string.Create(CultureInfo.InvariantCulture,
                $"{DateTime.Now:yyyy-MM-dd HH:mm:ss.fff}  count={gps.Destinations.Length}  navDist={gps.NavDistance:0}m  {(sig.Length > 0 ? sig : "(none)")}{Environment.NewLine}");
            File.AppendAllText(path, line);
        }
        catch (Exception) { }
    }

    private static string DescribeGpsDestination(Destination dest, in TpJob job)
    {
        if (dest.IsDepot && dest.Company.Length > 0 && dest.City.Length > 0)
        {
            if (job.JobActive != 0
                && dest.Company.Equals(job.SourceCompany, StringComparison.OrdinalIgnoreCase)
                && dest.City.Equals(job.SourceCity, StringComparison.OrdinalIgnoreCase)
                && job.TrailerConnected == 0)
                return $"Pickup at {Title(dest.Company)}, {Title(dest.City)}";
            return $"Route to {Title(dest.Company)}, {Title(dest.City)}";
        }
        if (dest.City.Length > 0) return $"GPS route to {Title(dest.City)}";
        if (job.JobActive != 0 && job.DestinationCity.Length > 0) return $"Route to {Title(job.DestinationCity)}";
        return "GPS route";
    }

    public static string Title(string id) => id.Length == 0 ? id : string.Join(' ', id.Split('_').Select(w => w.Length == 0 ? w : char.ToUpperInvariant(w[0]) + w[1..]));

    public void Dispose()
    {
        _quit = true;
        _thread.Join(1000);
    }
}
