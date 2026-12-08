using System.Diagnostics;
using TruckPilot.Ipc;
using TruckPilot.Map;

namespace TruckPilot.App;

/// <summary>
/// Keeps a route plan to the current job's destination, worked out in the background: watches the job the game
/// plugin reports, finds the destination depot in the map and plans the fastest way there from every lane
/// (<see cref="RoutePlan"/>). The road graph is built once, on the first job.
/// A destination can also be given by hand (<see cref="SetManualDestination"/>), for driving without a job.
/// </summary>
internal sealed class NavigationService : IDisposable
{
    private readonly LaneMap _map;
    private readonly JobReader? _jobs;
    private readonly Thread _thread;
    private volatile bool _quit;
    private LaneGraph? _graph;
    private volatile RoutePlan? _plan;
    private volatile string _status = "";
    private (string Company, string City)? _manual;
    private (string Company, string City)? _planned;
    private uint _lastSerial = uint.MaxValue;
    private readonly object _gate = new();

    public NavigationService(LaneMap map)
    {
        _map = map;
        try { _jobs = new JobReader(); } catch (Exception ex) { _status = $"Navigation unavailable: {ex.Message}"; }
        _thread = new Thread(Loop) { IsBackground = true, Name = "navigation", Priority = ThreadPriority.BelowNormal };
        _thread.Start();
    }

    /// <summary>The plan to the destination, or null when there is none (no job, depot not found, still planning).</summary>
    public RoutePlan? Plan => _plan;
    /// <summary>One line for the screen about the route.</summary>
    public string Status => _status;

    public void SetManualDestination(string company, string city) { lock (_gate) _manual = (company.ToLowerInvariant(), city.ToLowerInvariant()); }
    public void ClearManualDestination() { lock (_gate) { _manual = null; _lastSerial = uint.MaxValue; } }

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
                    sleepMs = errorBackoffMs;
                    errorBackoffMs = Math.Min(errorBackoffMs * 2, 15000);
                }
                for (int i = 0; i < sleepMs / 100 && !_quit; i++) Thread.Sleep(100);
            }
        }
        finally
        {
            _jobs?.Dispose();
        }
    }

    private void Step()
    {
        (string Company, string City)? wanted;
        lock (_gate) wanted = _manual;
        if (wanted == null)
        {
            if (_jobs == null) return;
            if (!_jobs.PluginHasJobs)
            {
                _plan = null; _planned = null;
                _status = "Navigation: needs the new game plugin (quit the game, run tools\\install-plugin.ps1)";
                return;
            }
            if (!_jobs.TryRead(out var job)) return;
            if (job.JobSerial == _lastSerial) return;
            _lastSerial = job.JobSerial;
            if (job.JobActive == 0) { _plan = null; _planned = null; _status = "No job: following the road"; return; }
            if (job.SpecialJob != 0 || job.DestinationCompany.Length == 0) { _plan = null; _planned = null; _status = $"Special transport to {Title(job.DestinationCity)}: no route"; return; }
            wanted = (job.DestinationCompany, job.DestinationCity);
        }
        if (_planned == wanted) return;

        _status = $"Planning the route to {Title(wanted.Value.Company)}, {Title(wanted.Value.City)}...";
        var sw = Stopwatch.StartNew();
        _graph ??= new LaneGraph(_map);
        var destination = RoutePlan.Find(_graph, wanted.Value.Company, wanted.Value.City);
        if (destination == null)
        {
            _plan = null; _planned = wanted;
            _status = $"{Title(wanted.Value.Company)}, {Title(wanted.Value.City)}: depot not found in the map, no route";
            return;
        }
        _plan = new RoutePlan(_graph, destination);
        _planned = wanted;
        _status = $"Route to {Title(wanted.Value.Company)}, {Title(wanted.Value.City)}";
        Console.WriteLine($"navigation: planned to {wanted.Value.Company} in {wanted.Value.City} in {sw.ElapsedMilliseconds} ms");
    }

    public static string Title(string id) => id.Length == 0 ? id : string.Join(' ', id.Split('_').Select(w => w.Length == 0 ? w : char.ToUpperInvariant(w[0]) + w[1..]));

    public void Dispose()
    {
        _quit = true;
        _thread.Join(1000);
    }
}
