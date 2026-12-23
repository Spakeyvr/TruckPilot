# TruckPilot

A Tesla-style driver-assistance (ADAS) app and driving visualization for **Euro Truck Simulator 2** (singleplayer, Windows x64).

> **Project status:** TruckPilot is a personal **hobby project** and is **not actively maintained**. It may receive occasional commits or fixes every so often, but there is no support schedule or guarantee of updates for future game patches. It is released under the **MIT License**—feel free to fork it, modify it, learn from it, or do whatever you want with it.

---

## Features

- **Lane Keeping (`LaneKeeper`)** — Reads the road network directly from your installed ETS2 map archives (`base_map.scs`, `def.scs`, and `dlc_*.scs`), including prefab junction curves, smooth road-offset transitions at motorway tunnels, and unmarked/dirt road detection (disallows engaging on roads with no lane lines while continuing smoothly if already engaged).
- **Adaptive Cruise & Curve Speed Control (`SpeedKeeper`)** — Follows road speed limits with a configurable offset, slows smoothly for curves and exit ramps, keeps a configurable time gap (`1.6 s`, `2.2 s`, or `3.0 s`) behind traffic down to a full stop, and lets the accelerator temporarily override speed without disengaging.
- **Lane Changes** — Use the game's blinkers to request a one-lane change. TruckPilot checks closing speeds over the full maneuver, allows room for the trailer and can abort early if another vehicle cuts in. When traffic data is unavailable or at least half a second old, new assisted lane changes are disabled. Signal again after traffic returns. If already stopped behind traffic, TruckPilot holds the brake during an outage. While moving, take over braking for traffic yourself.
- **Highway-Only Navigate on Autopilot** — Follows any route set in the game's GPS (jobs, pickups, fuel/service stops, and custom map waypoints), falling back to the active job from the game plugin on other game versions. Plans a lane-level route across the map, takes motorway forks/exits, and performs automatic motorway lane changes when enabled. Always engages in normal Autopilot first and smoothly transitions into Navigate on Autopilot on highways.
- **Driver-Assistance Display (`DriveView`)** — Clean dark/light 3D driving view featuring:
  - Smoothly animated merge/split transition between two blue lane lines (Autopilot) and the single centered blue path planner (Navigate on Autopilot)
  - Dashed blue crossing line and target-lane highlight during lane changes
  - Smoothly interpolated AI traffic models and translucent trailer rendering with working blinkers
  - Full-screen **"Take Over Immediately"** alert when approaching non-highway intersection turns, when the lane ends or is lost, or when the hands-on-wheel reminder is ignored. TruckPilot keeps steering, brakes to a full stop, and holds the truck there until you take over (engage key, brake, steering, or accelerator). Once stopped it switches the hazard lights on, except at intersections, and switches them off again when you take over. If TruckPilot loses contact with the game or has an internal error, it can't do this and you get the alert only
  - Optional **"Hands-on-wheel reminder"** (simulates Autopilot's escalating *"Apply slight turning force to steering wheel"* prompt, pulsing top-edge glow, chime, and finally the controlled stop above)
- **Force-Feedback Steering Wheel Support (`WheelFeedback`)** — Optionally drives your DirectInput FFB wheel to follow Autopilot's steering, holds a Tesla-like detent so twisting the wheel naturally takes over, and provides a speed-sensitive driving feel while disengaged. Works with keyboard and gamepad too.
- **Custom Sound Packs** — Ships with built-in synthesized chimes (no third-party or Tesla audio included; picking the optional **Tesla** pack on the Sound page downloads its sounds from Tesla's online owner's manual) and supports custom `.wav`, `.mp3`, or `.ogg` packs in `Documents\TruckPilot\SoundPacks\`.

---

## Install

Download `TruckPilot-Setup.exe` from the [latest release](../../releases/latest), run it, and follow the setup. Full steps are in the release notes.

---

## Requirements

- **OS:** Windows 10 / 11 (x64)
- **Game:** Euro Truck Simulator 2 (singleplayer)
  - Map format version `907` (ETS2 1.59–1.62)
  - AI traffic and GPS memory readers verified on **ETS2 1.62.x**, last checked on 1.62.4.2 (strictly read-only via `ReadProcessMemory`; on other game versions traffic detection disables itself safely and navigation falls back to the active job)
- **To build from source:**
  - [.NET 10 SDK](https://dotnet.microsoft.com/)
  - [CMake](https://cmake.org/) + Visual Studio C++ Build Tools (x64)

---

## Building & Running

### Build the self-contained installer (`dist\TruckPilot-Setup.exe`)

```powershell
powershell -ExecutionPolicy Bypass -File tools\build-installer.ps1
```

This builds `plugin\build\Release\truckpilot.dll`, embeds it inside a single self-contained `dist\TruckPilot-Setup.exe` (~50 MB, no .NET runtime required for end users), and lets you install to `%LOCALAPPDATA%\Programs\TruckPilot` with a guided first-run setup that copies the SDK plugin into ETS2.

> **Note:** `TruckPilot-Setup.exe` is not code-signed, so Windows SmartScreen may show a warning on first run.

### Run directly while developing

```powershell
# 1. Build the C++ game plugin (once, or whenever plugin/ changes)
cmake -S plugin -B plugin/build -A x64
cmake --build plugin/build --config Release

# 2. Copy truckpilot.dll into ETS2 (close ETS2 first)
powershell -ExecutionPolicy Bypass -File tools\install-plugin.ps1

# 3. Build and launch TruckPilot
powershell -ExecutionPolicy Bypass -File tools\drive.ps1
```

> **Note:** On launch, ETS2 displays an *"advanced SDK features"* notice when `truckpilot.dll` is loaded—that is expected for SCS telemetry/input plugins.

### Offline tests & verification

```powershell
# Run offline steering, traffic, navigation, pedal and wheel checks on the installed ETS2 map
dotnet run --project tools\TruckPilot.MapTool -c Release -- lane-sim

# Verify map sector parsing and road-to-prefab lane alignment
dotnet run --project tools\TruckPilot.MapTool -c Release -- lanes-check
```

---

## Default Controls

All bindings can be customized (both keyboard keys and wheel buttons) on the **Controls** page inside the app.

| Action | Default Key | Description |
| --- | --- | --- |
| Engage / Disengage | `F5` | Toggle Autopilot steering and speed control |
| Set Speed Down / Up | `F6` / `F7` | Adjust set speed by ±5 km/h |
| Kill Switch (All Off) | `F8` | Immediately hand back all control |
| Wheel Motor On / Off | `F9` | Toggle FFB steering wheel motor control |
| Navigation On / Off | `F10` | Toggle Navigate on Autopilot (route following) |
| Lane Change | Game blinkers | Request a one-lane change to the left or right |
| Fullscreen View | `F11` / double-click | Toggle fullscreen driving view (`Esc` exits) |

Braking or turning the wheel always hands control back to the driver.

---

## Repository Layout

```text
plugin/                    C++ SCS SDK plugin (truckpilot.dll): telemetry -> shared memory + semantical input device
app/TruckPilot.Ipc/        Shared-memory structs and seqlock readers/writers
app/TruckPilot.Map/        ETS2 .scs HashFS archive reader, sector/road/prefab parser, lane map & router
app/TruckPilot.Core/       LaneRoute, LaneKeeper, SpeedKeeper, TrafficLogic, offline simulation
app/TruckPilot.Traffic/    Read-only ETS2 AI traffic and GPS memory readers (ReadProcessMemory)
app/TruckPilot.App/        WinForms app (sidebar, settings, setup/installer), 3D DriveView, Autopilot loop, FFB wheel, sounds
app/TruckPilot.Spike/      Early console test harness for the plugin
tools/TruckPilot.MapTool/  Map diagnostics, offline lane-sim, navigation checks, and PNG map renderer
tools/TruckPilot.MemScan/  Live AI traffic reader diagnostics
tools/                     PowerShell build/run/install helper scripts
third_party/               SCS SDK 1.17 headers (see third_party/scs_sdk_1_17/sdk_license.txt)
```

---

## Sound Packs

On first run, TruckPilot creates `Documents\TruckPilot\SoundPacks\` with a `README.txt` and an exported template (`default-export`) containing the built-in synthesized sounds. Copy `default-export`, drop in your own `.wav`, `.mp3`, or `.ogg` files, edit `pack.json`, and select the pack on the **Sound** page. You can test a pack from the command line with:

```powershell
TruckPilot.exe --sounds <pack-name>
```

---

## Drive Logs & Privacy

TruckPilot stores telemetry and controller data in `%LOCALAPPDATA%\TruckPilot\logs\autopilot_*.csv`. The same folder holds GPS destination changes, sound diagnostics and crash reports. Nothing is uploaded. TruckPilot only goes online if you pick the **Tesla** sound pack, to download it from tesla.com.

When a new recording starts, TruckPilot removes the oldest timestamped drive logs to keep their total under 250 MB. To keep a recording, rename it after the drive to something like `motorway-test.csv`. Renamed recordings also survive uninstall, even if you choose to remove settings and logs. If the data or logs folder is a junction or symbolic link, TruckPilot skips automatic drive log cleanup.

---

## Known Limitations

- **Singleplayer only** — Designed for offline singleplayer ETS2; not intended for TruckersMP or multiplayer convoys.
- **No traffic lights, stop signs, or parked vehicles** — Does not stop for red lights or stop signs; in cities and at intersections you are expected to steer manually.
- **Game version dependency for AI traffic and GPS** — Because the SCS Telemetry SDK does not expose AI traffic or GPS routes, `TrafficReader` and `GpsReader` use read-only memory signatures checked against ETS2 `1.62.x`. On other game versions traffic detection disables itself safely and navigation falls back to the active job. Future ETS2 updates may require updating the signatures/offsets in `app/TruckPilot.Traffic/`.
- **DirectInput FFB exclusivity** — Controlling a force-feedback wheel requires DirectInput Exclusive mode, which causes ETS2 to drop its own FFB until you adjust an FFB slider in ETS2's Controls menu or restart the game. You can disable the wheel motor (`F9` or **General → Wheel motor on at start**) if you prefer to keep ETS2's native FFB.
- **Ferry crossings** — Routes across ferry crossings are not routed yet.
- **Map mods and DLCs** — Map mods such as ProMods are not supported, because TruckPilot reads the base game archives and would steer by the original roads. Map DLCs are untested.

---

## Credits & Third-Party Libraries

- **SCS Software SDK 1.17** (`third_party/scs_sdk_1_17/`) — MIT-style license (`sdk_license.txt`). No ETS2 game assets are redistributed.
- **NAudio**, **NAudio.Vorbis**, and **NVorbis** — MIT License (audio decoding and mixing).
- **Vortice.DirectInput** (with **Vortice.DirectX**, **Vortice.Mathematics**, and **SharpGen.Runtime**) — MIT License (DirectInput wheel polling and force feedback).
- **CityHash** (Google, Inc.) — MIT License (path hashing for SCS HashFS archives).
- Map binary format references: community SCS map-docs wiki and the MIT-licensed [ts-map](https://github.com/dariowouters/ts-map) project.
- Full third-party license texts are included in [THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt).

---

## License

This project is licensed under the **MIT License** — see [LICENSE](LICENSE) for details.
