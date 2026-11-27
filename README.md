# TruckPilot

Tesla-style driver assist for Euro Truck Simulator 2 (singleplayer). Project plan: `ETS2-ADAS-Project-Plan.md` (in Downloads).

```
plugin/                  C++ SDK plugin (truckpilot.dll): telemetry -> shared memory, semantical input device
app/TruckPilot.Ipc       shared-memory layout + readers/writers used by every C# tool
app/TruckPilot.Map       own reader for the game's map: .scs archives, sector files, road looks, junction lane paths, lane map
app/TruckPilot.Core      driving logic: route along connected lanes, steering, speed control, traffic logic, offline simulation
app/TruckPilot.Traffic   reads the other vehicles from the running game's memory (read-only)
app/TruckPilot.App       TruckPilot itself: the app window (sidebar, settings, setup), 3D driving view, control loop,
                         the steering wheel's motor, and the installer
app/TruckPilot.Spike     Phase 0 console test tool (telemetry, step test, heading hold)
tools/TruckPilot.MapTool map tool: live map window, drive recorder, archive/sector/lane checks, PNG rendering
tools/TruckPilot.MemScan traffic reader test tool: `live`, `list`, `track`, `lanecheck`, `selftest`
tools/install-plugin.ps1 copies the built DLL into the game (quit ETS2 first)
tools/build-installer.ps1 builds dist\TruckPilot-Setup.exe
tools/drive.ps1          builds TruckPilot and starts it from a private copy
tools/live-map.ps1       builds the map tool and starts the live map from a private copy
third_party/             SCS SDK 1.17 (MIT-style license, see third_party/scs_sdk_1_17/sdk_license.txt)
```

## The app, setup and installer

TruckPilot is one window with a sidebar:

- **Drive**: the driving view (below). `F11`, a double-click or the button at the bottom right shows it full screen inside
  the window; `Esc` or `F11` goes back.
- **Controls**: a keyboard key and a wheel button for each action (on/off, set speed down/up, all off, navigation, wheel
  motor). Click a box and press the key or wheel button; `Esc` cancels, `Backspace` clears. Reset to defaults.
- **Driving**: navigation on at start, automatic lane changes for the route, speed offset over the limit (-20 to +20
  km/h), following distance.
- **Sound**: sound pack, volume, play a test sound, open the packs folder.
- **General**: light / dark / system theme, the game folder, the game plugin (installed, outdated or missing; Remove
  takes it out of the game, Install / Update / Reinstall puts it back; the game must be closed), the steering wheel and
  its motor, version, and running the setup again. `TruckPilot.exe --install-plugin <game folder>` and
  `--remove-plugin <game folder>` do the same from a command line.

Settings are kept in `%LOCALAPPDATA%\TruckPilot\settings.json` (it replaces `sounds.txt`, whose pack and volume are
taken over once). The bottom of the sidebar shows whether the game is connected.

On the first start a short setup runs: find the game (Steam libraries are searched; a folder can be picked), put the
plugin into the game (TruckPilot carries it; Windows asks for administrator rights only if the game folder needs them;
the game must be closed), choose the on/off and all-off keys (and see the wheel), choose light or dark.

Installer: `powershell -ExecutionPolicy Bypass -File tools\build-installer.ps1` builds the plugin and makes
`dist\TruckPilot-Setup.exe` (one self-contained file, about 50 MB, no .NET needed). It is TruckPilot.exe under another
name: started as `...Setup.exe` it shows a small install window and copies itself to
`%LOCALAPPDATA%\Programs\TruckPilot` (no administrator rights) with a Start menu entry, an optional desktop shortcut and
an entry in Windows' installed apps. `TruckPilot-Setup.exe --quiet [--desktop]` installs without a window.
Uninstalling (from installed apps, or `TruckPilot.exe --uninstall [--quiet] [--remove-settings]`) removes the plugin
from the game, the shortcuts and the program folder; settings and logs stay unless asked. No Steam Workshop item.

Pictures of every page and setup step without clicking through: `TruckPilot.exe --ui-snapshot <folder> [dark|light]`
(uses a scratch settings folder). `TRUCKPILOT_SANDBOX=1` plus `TRUCKPILOT_INSTALL_DIR` let the installer be tested
without touching the Start menu or installed apps.

## Driving: steering, speed, traffic

```powershell
powershell -ExecutionPolicy Bypass -File tools\drive.ps1                 # build + start TruckPilot
powershell -ExecutionPolicy Bypass -File tools\live-map.ps1 lane-sim     # offline simulation of lane keeping on the real map
```

TruckPilot shows the truck from behind and above on a dark background with only the lane lines (the look of a car's
driver-assistance display; pictures in `out/driving_view*.png`). The steering wheel icon is grey when lane keeping can
be switched on (truck roughly centered in a lane, moving forward) and white on a blue disc while it is on; a blue band
from the truck's nose shows the path it is going to drive. `F5` switches it on and off (steering and speed together),
`F8` always switches everything off at once; braking or turning the wheel hands control back. Without a job (or with
`F10` navigation off) the straightest lane is followed at a fork; with a job, the route (see Navigate on Autopilot).

Speed (`SpeedKeeper`): the set speed is the speed limit when switching on (or the current speed if that is higher or
no limit is known), follows the limit as it changes, and `F6` / `F7` move it down / up by 5 km/h (shown in the SET
box). The truck slows down for bends only where they need it: 3.4 m/s2 sideways at most (the driver's own typical
value in the recordings, so 90 km/h in any bend wider than 185 m), 2.8 in tight junction bends; braking for a bend
ahead starts when 1.1 m/s2 is needed to arrive at its speed. It keeps a 2.2 s gap to a vehicle ahead, down to a
standstill. The pedals are worked like a driver does: a holding throttle that it learns (and that grows with speed),
small overshoots coasted off, the brake only when clearly more is needed than lifting off gives, never both pedals.
The numbers come from the drive of 2026-11-25 (about 1.5 m/s2 per unit of throttle, -0.4 m/s2 lifting off, 15 m/s2
per unit of brake). `speed-replay <csv>` shows what it would aim for along a recorded drive. Pressing the accelerator overrides the speed without switching anything off.
The driver's pedals are taken as what the game reports minus what TruckPilot sent (assumed to work as it does for
steering; not yet confirmed in the game).

Other traffic (`TruckPilot.Traffic`, `TrafficLogic`): the vehicles around are read from the game's memory 30 times a
second (see below) and drawn as plain grey models by type (sedan, hatchback, SUV, pick-up, van, bus, truck, box truck,
trailer). The nearest one ahead in the truck's way is followed. A lane change only starts when the next lane is free:
nobody alongside, enough room ahead, nobody coming up fast from behind; otherwise it waits with the blinker on and the
vehicle in the way is drawn red. A change already under way is not broken off. If the traffic cannot be read (another
game version) the status line at the bottom left says so and the truck drives as if alone.

The steering wheel (`WheelFeedback`): while TruckPilot steers, the wheel's own motor (DirectInput constant force) turns
the wheel to the truck's steering, so it no longer drifts the other way. Using the motor takes the wheel from the game,
and the game does not set its own force feedback up again afterwards (the wheel was left stiff, 2026-11-25). So from
the first time TruckPilot steers until it is closed (or `F9`), TruckPilot keeps the wheel and gives it a plain driving
feel while not steering: a centering spring that firms up with speed plus some damping (`feel_strength` in
`wheel.txt`, 0.2 - 2.5). The wheel's own auto-centering is switched off while TruckPilot holds it. After giving the
wheel back, the game's own feel returns after moving its force feedback strength slider once, or a restart
(reported by other players, not checked here). It learns the wheel by itself and keeps what
it learned in `%LOCALAPPDATA%\TruckPilot\wheel.txt`: how wheel position maps to the game's steering value (while you
drive yourself and steer a little), and which way the motor turns (one short light push the first time it is used).
Force is limited to about a third of what the wheel can do. Taking over is holding the wheel against the motor (about
18 degrees for a tenth of a second). `F9` switches the motor off and on; if the game stops seeing the wheel while
TruckPilot holds it, the motor is given up by itself. While it holds the wheel, TruckPilot reads the wheel directly
(250 Hz) and gives the truck exactly the steering wanted.

Lane changes: with lane keeping on, setting a blinker moves the truck one lane to that side (5.5 s, a smooth S-curve;
one lane per blinker use, the blinker is switched off again afterwards). If it cannot start yet (inside a junction, the
lane ends soon, below 30 km/h) it waits while the blinker stays on. The screen tints the lane the truck is moving into,
draws the truck's outline where it will end up, and shows a green arrow on that side.

Taking over with the wheel when the motor is not in use: a force feedback wheel left alone is turned by the game's own feedback, against the
truck's steering (about 0.9 times the steering, opposite sign, measured 2026-11-25). A takeover is therefore a quick
wheel movement (0.02 within about 0.3 s) or a large one (0.07 from where it was when engaging), each plus however much
the truck's own steering changed meanwhile.

How it steers (`LaneKeeper`): wanted curvature = curvature of the lane 0.3 s ahead + spring/damper feedback on the
offset from the lane center and the heading error + a slow term that removes a steady offset. The lane's direction is
taken as turning smoothly between its points: using the direction of each straight piece made the heading error jump
about 1 degree at every point in a bend, which showed as jittery steering (0.73 deg per step on the drive of
2026-11-25, 0.07 now; `angle-replay <csv>` measures it); steering = curvature /
steering gain. The gain (0.188 1/m per unit of steering, measured with the user's truck) is corrected while driving
from the turn rate the game reports. The driver's own wheel position is subtracted, so a wheel resting slightly off
center doesn't pull the truck.

`lane-sim` drives a simple truck model 11 km along real motorway lanes and junctions; it must stay within 0.6 m of the
lane center also when the truck turns 30% more or less than assumed, or reacts slowly (currently: 0.19 - 0.44 m).
A sixth case requests seven lane changes in 150 s and must stay within 0.6 m of the planned path (currently 0.26 m).
Four more run speed control with a simple truck model: taking an exit ramp (slows from 85 to 22 km/h for its
junction bend, at most 3.6 m/s2 sideways),
reaching and then holding the set speed exactly without touching the brake, following a car that brakes to a stop and drives off again (smallest gap 5.4 m),
and stopping behind a standing car first seen 160 m ahead.

Pictures without the game: `TruckPilot.exe --snapshot out.png <x> <y> <z> <heading> [0|1|L|R] [T] [W<degrees>[:<body>]]`
(T = made-up traffic, W = with a trailer bent that far, e.g. `W15:flatbed`); `--snapshot-live out.png` draws what the
running game shows right now, without sending anything to it.

### The trailer in the driving view

The truck's own trailers are drawn behind it at the place and angle the game reports, a little see-through (so the
cab in front of the trailer and the lane lines under it still show), with the blinkers on the back of the last one.
With a trailer the camera moves back and up so the whole rig fits. The plugin reports, in its own shared-memory block
`TruckPilot.Trailers.v1` (up to 4 trailers), where each trailer is, where it is hitched and where its wheels are, and its
body type; from that TruckPilot works out its length and shape (box, flatbed, low bed, tank, dolly). With an older
plugin only the first trailer's position is known, and it is drawn as a standard 13.6 m box trailer (the kingpin is
5.51 m ahead of the game's trailer reference point and 1.56 m behind the truck's: measured in the game while turning,
within 3 mm). The lane-change check keeps room behind the end of the last trailer (at least 15.5 m behind the truck's
reference point, more with doubles). The plugin's test (`fake_game.exe`) checks the trailer block too; never run it
while the game is running, as it writes to the same shared memory.

Keys (defaults, changeable on the Controls page, also as wheel buttons): `F5` on/off, `F6` / `F7` set speed, `F8` all
off, `F9` wheel motor, `F10` navigation.

Every drive with TruckPilot is logged at 20 Hz to `%LOCALAPPDATA%\TruckPilot\logs\autopilot_*.csv`.

## Navigate on Autopilot (route to the job's destination)

The game plugin reports the current job (destination city and company, from the SDK's job configuration event) in its
own shared-memory block `TruckPilot.Job.v1`, next to the old blocks, so an older plugin still works for everything else
(the screen then asks for the plugin update). TruckPilot finds the destination depot in the map (company items: city,
depot prefab, company, node; 479 of 483 depots of the base map are found: where the depot prefab is not joined to the
road network, the destination is the road in front of it) and plans in the background (`NavigationService`):

- `LaneGraph`: every lane with the lanes that continue it (the same rule lane keeping uses) and, on roads, the lane
  beside it going the same way. Travel time per lane from its type (motorway 24 m/s, expressway 21, local 17, city 12)
  and, in junctions, from how sharply the path turns. 0.5 s to build for the whole map.
- `RoutePlan`: a backwards Dijkstra from the depot gives every lane its time to go (lane changes cost 4 s), in about
  50 ms. So a missed exit needs no replanning: the way from wherever the truck is follows from the same table.
- Where lanes part, the route takes the continuation with the least time to go (`LaneRoute.Choose`).
- Lane changes for the route (`RoutePlan.Advise`): along the way ahead, the first place where staying in the lane costs
  20 s or more (an exit or turn only another lane leads to), and the last place to change. On motorways and
  expressways TruckPilot changes lanes by itself when that place is within about 45 s of driving per lane (at least
  250 m, at most 1.5 km): it switches the blinker on, so the usual traffic checks apply and the game shows the blinker.
  A change is only made on the road where it helps: if the lane next door is no better yet, or the route would ask to
  come back (an exit-only lane before the fork that is wanted), it waits; with less than 250 m of road left where the
  change is possible it is made anyway. Lane changes never start into a sharp bend. In towns TruckPilot says which lane
  the route needs and the driver changes with the blinker (as on the real thing: navigating lane changes is for highways).
- Top left: the next maneuver ("Exit right in 1.2 km", "Get in the left lane within 800 m", "Destination in 900 m") and
  the route with the distance left. 400 m before the destination it says to get ready to take over; at the destination
  it switches off. `F10` switches navigation off and on.

Checks without the game (map tool): `nav <x> <y> <z> <heading> <company> <city>` prints the route and its maneuvers;
`nav-sim ...` drives it with the lane keeping simulation (speed control at 85 km/h, route lane changes as above):
from a motorway near Nuremberg it arrives at DFH Berlin (47.7 km), Kathode and BCP Munich, Posped Linz and CNP
Nuremberg (2026-11-25). Two routes do not arrive: Rotterdam (needs a lane change on town streets, which is the
driver's) and Strasbourg (an urban expressway with a junction every 60 - 100 m leaves no room for the change at the
simulated speed). `nav-check` compares route lengths with the game's own navigation distance (needs a route in the
game). `nav-depots` lists depots that cannot be found, `nav-lane` prints the way ahead lane by lane. The drive log has
`game_nav_m` (the game's navigation distance) next to `route_nav_m` (ours) for checking against the game's routing.

It does not stop for traffic lights or stop signs (left out on purpose: in towns the driver watches the junctions).
Not yet: routes to a destination set on the game's map without a job, ferries.

## Sounds

Built-in sounds are our own synthesized chimes (`Sounds.cs`, played with NAudio, MIT): engage, Navigate on Autopilot
engaged, disengage (also when braking or steering takes over), take-over alarm, route ending, arrived (lane changes and set speed
changes are silent). Sound packs replace any of them:
folders in `Documents\TruckPilot\SoundPacks\<name>\` with a `pack.json` mapping events to .wav / .mp3 / .ogg files
(volume and delay per event); missing or broken files fall back to the built-in sound. The pack and the volume are chosen
on the Sound page. `default-export` in `%LOCALAPPDATA%\TruckPilot` holds the built-in sounds as a template,
and `README.txt` there explains the format. `TruckPilot.exe --sounds [pack]` plays every sound of a pack once.
No Tesla audio is included or linked anywhere.

## Traffic from the game's memory

The SDK has no traffic data, so `TrafficReader` reads it from the running game, strictly read-only (OpenProcess with
read rights, ReadProcessMemory; nothing is written or injected). Found and checked on ETS2 1.62.3.3:

- a code signature in `eurotrucks2.exe` (`48 8B D9 48 8B 0D ?? ?? ?? ?? 48 85 C9 74 ?? 48 8B 83 ?? ?? ?? ?? 48 85 C0`,
  one match) gives the static pointer to the traffic manager; the same root is used by the ETS2LA plugin, whose
  headers were read for facts only, no code copied;
- manager + 0xF0: array of vehicles (16-byte entries); vehicle: position at +0x28 (local x, y, z, then sector x, z as
  int16; world = sector * 512 + local), rotation quaternion at +0x38, box at +0x48, physics pointer at +0x238 (speed
  at +0x70), first trailer at +0x418, name at +0x520; trailers chain at +0x2F8.

Checked against our own lane map (762 samples): vehicle centers are a median 0.04 m from a lane center (99%: 0.5 m),
headings within 0.1 degree, heights within 4 cm. The player's own truck is not in the list. Other game versions are
refused by default (`AllowUnverifiedVersion`). Not read yet: parked vehicles. Vehicle type is a guess from the name
and the size. `tools/TruckPilot.MemScan` shows the list live.

## Map data (Phase 0 spike 2)

The map is read straight from the installed game (`base_map.scs`, `def.scs`, `base.scs`), nothing is redistributed.
Map format version 907 (game 1.59 - 1.62). References: the community map-docs wiki and the MIT-licensed ts-map
project; no GPL code is used.

```powershell
powershell -ExecutionPolicy Bypass -File tools\live-map.ps1                # build + open the live map window
powershell -ExecutionPolicy Bypass -File tools\live-map.ps1 lanes-check    # lane data consistency checks
powershell -ExecutionPolicy Bypass -File tools\live-map.ps1 drive-stats    # summary of the latest drive recording
powershell -ExecutionPolicy Bypass -File tools\live-map.ps1 sectors        # parse every sector + consistency checks
```

`live-map.ps1` runs the tool from a private copy, so the build output is never locked by an open window.

What the map library (`app/TruckPilot.Map`) provides:

- `GameMap`: nodes, road items and prefab (junction) items of all 282 sectors.
- `GameDefs`: road looks (lanes per side, median offset, per-lane offsets) and prefab descriptors (`.ppd`: connection
  nodes and lane paths), read from the game's definition files.
- `LaneLayout`: where the lanes of a road look are. Lanes are 4.5 m wide; two-way looks put lane i at
  `road_offset + 2.25 + 4.5 i` from the centerline on each side; one-way looks pack n lanes from `-4.5 * ceil(n / 2)`;
  left-hand traffic mirrors everything.
- `LaneMap`: every lane of roads and junctions as a polyline (427,069 lanes), with `Locate(x, z, heading, height)` that
  returns the lane a vehicle is in, its offset from the lane center and the lane's direction. This is the input for
  lane keeping.

Checks that pass on ETS2 1.62: every archive entry resolves by path hash (base_map 2196/2196, def 68372/68372); all 282
sectors parse to the exact end of file; every road/prefab node reference resolves; road splines match the game's cached
lengths within 2% for 99.6% of 74,824 roads; all 20,606 prefabs place onto their map nodes (median error 1 mm, 99%
under 3.2 cm); at 99.24% of 46,045 places where a road meets a prefab, the road's computed lanes line up with the
prefab's lane ends within 0.3 m (the rest are invisible helper roads, rail tracks and a few legacy UK exit roads).

The live window records every drive (10 Hz while moving) to `%LOCALAPPDATA%\TruckPilot\logs\drive_*.csv`:
position, matched lane, offset from the lane center. `drive-stats` summarizes a recording, so lane positions can be
checked from real driving instead of by eye.

Not done yet: map DLC archives, speed limits per road, checking turning paths inside junctions against a drive recording.

## Key Phase 0 finding

ETS2's controls mixes accept SDK "semantical" input for `steering`, `aforward` (throttle), `abackward` (brake),
blinkers, cruise control, `accmode` and `laneassist`. Your `controls.sii` contains for example:

```
mix steering `dsteering - memory(j_steer...) - semantical.steering?0`
```

The plugin's values are **added on top of** the player's wheel/pedals. So the wheel stays bound normally, the
game's own force feedback keeps working, and no vJoy or pass-through layer is needed. (This replaces §3 of the plan.)

## Build

```powershell
cmake -S plugin -B plugin/build -A x64
cmake --build plugin/build --config Release
dotnet build app/TruckPilot.Spike -c Release
```

Install: the app's setup (or the General page) puts the plugin in; by hand, copy
`plugin/build/Release/truckpilot.dll` to `<Steam>\steamapps\common\Euro Truck Simulator 2\bin\win_x64\plugins\`.
The game then shows an "advanced SDK features" notice at startup. That's expected; click OK.

## Phase 0 in-game test

1. Start ETS2, load your profile, sit in the truck. Run `app\TruckPilot.Spike\bin\Release\net10.0-windows\TruckPilot.Spike.exe`.
2. **Telemetry:** the console should say `Plugin: connected`, `state: LIVE`, and numbers should change when you drive.
3. **Step test (parked, engine on, hands off the wheel):** focus the console, press `Space` (enable), then `T`.
   Switch to the game within 5 s. The steering wheel should twitch left, then right. The console prints the
   result (works / sign / latency), and a CSV lands in `logs\`.
4. **Buttons:** with enable on, press `1`/`2` (blinkers), `3` (cruise), `4` (ACC mode), `5` (lane assist), and check the game reacts.
5. **Heading hold demo (straight highway, 60-80 km/h):** press `F5` in-game. The truck holds its heading by itself.
   Brake pedal, `F5` again, or `F8` (kill switch) turns it off. It doesn't follow the lane yet (no map), so it drifts slowly sideways.
6. Check `Documents\Euro Truck Simulator 2\game.log.txt` for lines starting with `[TruckPilot]`.

Report back: the step test output, whether the physical wheel moved with the in-game wheel, and anything odd.
