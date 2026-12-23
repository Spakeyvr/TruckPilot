# TruckPilot

TruckPilot is a Tesla-style driving assistant for **Euro Truck Simulator 2** on Windows. It keeps your truck in its lane, adjusts speed for traffic and bends, and follows GPS routes on motorways. It works with a keyboard, gamepad or steering wheel.

**[Download TruckPilot v1.1.0 for Windows x64](https://github.com/Spakeyvr/TruckPilot/releases/download/v1.1.0/TruckPilot-Setup.exe)** · [Release notes and SHA-256 checksum](https://github.com/Spakeyvr/TruckPilot/releases/tag/v1.1.0) · [Default controls](#default-controls)

TruckPilot is a personal hobby project under the [MIT License](LICENSE). It is **not actively maintained**. Updates are occasional, with no support schedule or guarantee of compatibility with future ETS2 patches.

> **Updating from v1.0.0?** Close ETS2 and TruckPilot, run the installer and choose **Update**. Open TruckPilot and check **General → Game plugin** before restarting ETS2. If it says **Update**, click it. Automatic hazard lights need the new plugin. Your settings carry over.

## Install

1. Close ETS2. Run `TruckPilot-Setup.exe`, choose **Install**, then **Open TruckPilot**. The installer includes the .NET runtime. It is unsigned, so Windows SmartScreen may show a warning.
2. Follow the setup screens. If TruckPilot cannot find ETS2, select the folder containing `base_map.scs` and `def.scs`. Install the game plugin when prompted.
3. Start ETS2 and accept the **advanced SDK features** prompt. Drive onto a marked road. When the steering wheel icon in TruckPilot turns grey, press **F5** to engage.
4. Brake or turn the wheel to take over. **F8** switches assistance off immediately.

**You handle intersection turns, traffic lights, stop signs and parked vehicles.** Keep watching the road and be ready to take over, especially when a lane ends or traffic data is unavailable.

## Requirements

- **Windows 10 or 11, 64-bit.** ETS2 singleplayer only. TruckersMP and Convoy are unsupported.
- **ETS2 1.59–1.62** for map format `907`. Use **1.62.x** for AI traffic detection and GPS routes. Both readers were last verified on **1.62.4.2**. On other game versions, traffic detection is disabled and navigation falls back to the active job when available.
- Use the original game map. Map mods such as ProMods change roads that TruckPilot reads from the base game archives. Map DLCs are untested and routing across ferries is unsupported.

## What’s new in v1.1.0

| Area | Changes since v1.0.0 |
| --- | --- |
| Motorway exits and merges | TruckPilot now uses the same lane-change logic as on the main road. It times the signal for the lane crossing and cancels it after the move, unless ETS2 already did. |
| Route selection and braking | Improved lane selection beside parallel slip roads. Fixed false **Unable to merge** stops when re-engaging on a short, clear acceleration lane. |
| Traffic | Gap checks account for trailer length and vehicles approaching quickly from behind. TruckPilot distinguishes traffic on stacked roads and blocks new assisted lane changes if it loses the traffic feed. |
| Steering and speed | Improved lane centering through bends and reduced unnecessary braking on hills and curves. Force-feedback wheels oscillate less and tight turns are less likely to trigger a false takeover. |
| Takeovers | Added controlled stops with automatic hazards. Fixed accidental alert dismissals from repeated pedal readings. Invalid telemetry is filtered out and a frozen game connection triggers a warning. |
| Driving view | Added road surfaces, raised curbs, rounded medians, parking areas, stop lines and turn arrows. Corrected ramp curves, merge markings and intersection graphics. Improved vehicle models and lane-change visuals. |
| Setup and recordings | Switching game folders discards stale map results. Loading resumes if a folder disappears during a load and returns. Log cleanup protects renamed recordings, and uninstall preserves unrelated files and quick reinstalls. |

## Features

### Lane keeping

TruckPilot reads the road network from the ETS2 map archives on your computer. It follows lane markings through bends, junctions and tunnel transitions. You need a marked lane to engage. If the markings end, TruckPilot can continue following the road where the map provides a usable path.

### Motorway navigation and lane changes

Set a destination in the ETS2 GPS for a job, pickup, fuel stop or custom waypoint. TruckPilot starts in regular Autopilot and switches to **Navigate on Autopilot** on eligible motorway sections. Two blue lane lines show regular lane keeping. A single blue path shows route following. Reaching a waypoint can return you to regular lane keeping.

- **Automatic changes** are enabled by default. Turn off **Driving → Change lanes for the route** to get lane hints and request each move yourself. **F10** toggles route following.
- **Manual requests** use the game’s indicators. Signal once to request a move of one lane. The driving view highlights the target lane and shows a dashed crossing line. TruckPilot waits for a gap and can abort early if a vehicle cuts in.
- **Blocked exits and merges** behave differently. If an exit stays blocked, TruckPilot continues on the through road. If a merge lane is ending and there is no gap, it leaves room to stop and asks you to take over.

### Speed and traffic

TruckPilot follows the speed limit with a configurable offset and slows for curves and ramps. Set **Driving → Following distance** to **Near** (1.6 s), **Normal** (2.2 s) or **Far** (3 s). Pressing the accelerator temporarily overrides normal speed control.

If traffic data is missing or at least half a second old, TruckPilot disables new assisted lane changes. **Brake for traffic yourself while moving.** If the truck was already stopped behind traffic, it holds the brake. Signal again when the feed returns.

### Takeover alerts

Take control as soon as **Take Over Immediately** appears. TruckPilot can brake to a stop and hold the truck if it loses the lane, the lane ends, an intersection requires a turn, or you miss the optional **Driving → Hands-on-wheel reminder**. If TruckPilot loses contact with the game or encounters an internal error, it can only warn you.

- After a takeover stop, TruckPilot switches on the hazards except at intersections. When you take over, it cancels only hazards it switched on itself.
- A deliberate accelerator press can also take over during a controlled stop. If you were already pressing the pedal when the alert began, release and press it again or keep it pressed for 1.5 seconds.

### Driving view and wheel

- Under **General → Road surfaces**, choose **Always** (default), **Off-highway** or **Off**. The light and dark views show nearby traffic, indicators and a translucent trailer. Stop lines and arrows are visual references. You still control the truck at junctions.
- TruckPilot can turn a DirectInput force-feedback wheel while steering. Turn the wheel yourself to take over. When disengaged, TruckPilot can provide speed-sensitive steering feel.

## Default Controls

| Action | Default | Effect |
| --- | --- | --- |
| Engage or disengage | `F5` | Toggle steering and speed control |
| Set speed down or up | `F6` / `F7` | Adjust by 5 km/h |
| All off | `F8` | Hand control back immediately |
| Wheel motor | `F9` | Toggle force feedback from TruckPilot |
| Navigation | `F10` | Toggle motorway route following |
| Lane change | ETS2 indicators | Request one lane to the left or right |
| Full screen | `F11` or double-click | Toggle the driving view. Press `Esc` to exit full screen |

Rebind the **F5–F10** actions to keys or wheel buttons on the **Controls** page. Configure the indicators in ETS2.

## Known Limitations

- **Town driving.** Steer through intersections yourself. The remaining distance can briefly jump during a manual turn in town.
- **Game updates.** The SCS telemetry SDK does not expose AI traffic or GPS routes. TruckPilot reads these from game memory using read-only `ReadProcessMemory` calls. Future ETS2 patches may break either reader.
- **Wheel force feedback.** DirectInput gives TruckPilot exclusive control of the wheel motor. To restore ETS2’s own feedback, press **F9** to release the motor, then adjust a force-feedback slider in ETS2 or restart the game. Disable **General → Wheel motor on at start** to keep ETS2 in control on future launches.

## Sound Packs

On first run, TruckPilot creates `Documents\TruckPilot\SoundPacks\` with a `README.txt` and an exported template (`default-export`) containing the built-in synthesized sounds. Copy `default-export`, drop in your own `.wav`, `.mp3`, or `.ogg` files, edit `pack.json`, and select the pack on the **Sound** page. The optional Tesla sound pack downloads separately. To test a pack, run this from the TruckPilot installation folder.

```powershell
.\TruckPilot.exe --sounds "Your pack name"
```

## Drive Logs & Privacy

TruckPilot stores telemetry and controller data in `%LOCALAPPDATA%\TruckPilot\logs\autopilot_*.csv`. The same folder holds GPS destination changes, sound diagnostics and crash reports. Nothing is uploaded. TruckPilot only goes online if you pick the **Tesla** sound pack, to download it from tesla.com.

New drive log filenames include milliseconds. When a new recording starts, TruckPilot removes the oldest timestamped drive logs to keep their total under 250 MB. To keep a recording, rename it after the drive to something like `motorway-test.csv`. Renamed recordings also survive uninstall, even if you choose to remove settings and logs. If the data or logs folder is a junction or symbolic link, TruckPilot skips automatic drive log cleanup.

To uninstall, use **Windows Settings → Apps**. Settings and logs stay unless you choose to remove them. If a file is locked, cleanup continues with the remaining files. Uninstall leaves unrelated files alone, and its delayed cleanup cannot delete a new copy installed immediately afterwards.

## Building & Running

Install the [.NET 10 SDK](https://dotnet.microsoft.com/), [CMake](https://cmake.org/) and Visual Studio C++ Build Tools for x64. Run these commands in PowerShell from the repository root.

### Build the self-contained installer (`dist\TruckPilot-Setup.exe`)

```powershell
powershell -ExecutionPolicy Bypass -File tools\build-installer.ps1
```

This builds the native plugin and embeds it in the Windows x64 installer. Setup installs TruckPilot in `%LOCALAPPDATA%\Programs\TruckPilot`.

For a release, update `<Version>` in [TruckPilot.App.csproj](app/TruckPilot.App/TruckPilot.App.csproj) and the download and release links in this README first. Pass the intended tag to check them before building.

```powershell
powershell -ExecutionPolicy Bypass -File tools\build-installer.ps1 -ReleaseTag v1.1.0
```

Build from the commit you intend to tag. Check the printed version and SHA-256 against the uploaded installer before publishing. The release tag should point to the same commit as the installer’s product version.

### Run directly while developing

```powershell
# Build the plugin after a fresh clone or a plugin change
cmake -S plugin -B plugin/build -A x64
cmake --build plugin/build --config Release

# Close ETS2 first. This helper targets the default Steam installation.
powershell -ExecutionPolicy Bypass -File tools\install-plugin.ps1

# Build and launch TruckPilot
powershell -ExecutionPolicy Bypass -File tools\drive.ps1
```

For another Steam library, use **General → Game plugin** in the app to install or update the plugin in the selected game folder.

### Offline tests & verification

The map tools use the installed ETS2 files. If the game is outside the default Steam library, set `$env:ETS2_DIR` to the game folder first.

```powershell
# Steering, traffic, navigation, braking, indicator, pedal and wheel checks
dotnet run --project tools\TruckPilot.MapTool -c Release -- lane-sim

# Map sector parsing and road-to-prefab lane alignment
dotnet run --project tools\TruckPilot.MapTool -c Release -- lanes-check
```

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
tools/TruckPilot.MemScan/  Live AI traffic and GPS diagnostics
tools/                     PowerShell build/run/install helper scripts
third_party/               SCS SDK 1.17 headers (see third_party/scs_sdk_1_17/sdk_license.txt)
```

## Credits & Third-Party Libraries

- **SCS Software SDK 1.17** — [SDK license](third_party/scs_sdk_1_17/sdk_license.txt). No ETS2 game assets are redistributed.
- **NAudio**, **NAudio.Vorbis**, and **NVorbis** — MIT License (audio decoding and mixing).
- **Vortice.DirectInput** (with **Vortice.DirectX**, **Vortice.Mathematics**, and **SharpGen.Runtime**) — MIT License (DirectInput wheel polling and force feedback).
- **CityHash** (Google, Inc.) — MIT License (path hashing for SCS HashFS archives).
- The map reader draws on the community SCS map-docs wiki and the MIT-licensed [ts-map](https://github.com/dariowouters/ts-map) project.
- Full third-party license texts are included in [THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt).

---

## License

This project is licensed under the **MIT License** — see [LICENSE](LICENSE) for details.
