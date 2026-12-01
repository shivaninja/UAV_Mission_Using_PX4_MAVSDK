# PX4 + MAVSDK Waypoint Mission

A small demo that connects to a **PX4 SITL** (software-in-the-loop) simulation, uploads a
4‑waypoint rectangular mission around the home position, arms, takes off, flies the mission,
and finally commands **Return‑to‑Launch (RTL)**. While it runs it prints live telemetry
(GPS, battery, flight mode) and mission progress.

The same mission is implemented twice:

| Folder    | Language | Library                         | Style                                   |
|-----------|----------|---------------------------------|-----------------------------------------|
| `python/` | Python   | `mavsdk-grpc` (gRPC-based MAVSDK) | `asyncio`, async telemetry streams      |
| `cpp/`    | C++17    | MAVSDK C++ library (CMake)      | Blocking calls, callbacks and polling   |

```
px4_mavsdk_waypoint_mission/
├── README.md
├── images/
│   └── qgc_mission_route.png
├── python/
│   ├── requirements.txt
│   └── waypoint_mission.py
└── cpp/
    ├── CMakeLists.txt
    └── waypoint_mission.cpp
```

> ⚠️ **Simulation only.** The script arms the vehicle and flies automatically. Do not run
> it against real hardware without adding your own safety checks, and review all altitudes
> and distances first.

---

## 1. What the mission does

1. Connect to PX4 over MAVLink (default `udpin://0.0.0.0:14540`).
2. Wait until the global position and home position are valid (GPS lock / EKF ready).
3. Read the home position and compute 4 waypoints as north/east offsets from it.
4. Upload the mission to the vehicle (visible in QGroundControl's **Plan** view).
5. Set takeoff altitude, **arm**, and **take off**.
6. Wait until the vehicle reaches ≥ 80 % of the takeoff altitude.
7. Start the mission and print progress (`current/total`).
8. When all waypoints are reached, command **RTL**.
9. Wait until the vehicle is no longer in the air, then exit.

### Route geometry

Offsets are in metres relative to home (`N` = north, `E` = east), with `OFFSET_M = 40`:

| # | North (m) | East (m) |
|---|-----------|----------|
| 1 | 0         | +40      |
| 2 | +40       | +40      |
| 3 | +40       | 0        |
| 4 | 0         | −40      |

Note that the last waypoint is 40 m *west* of home rather than home itself, so the path is an
open shape, not a closed rectangle. RTL then brings the vehicle back to the launch point.

Offsets are converted to GPS using a flat-earth approximation, fine for small distances:

```
lat = home_lat + north_m / 111_111
lon = home_lon + east_m / (111_111 * cos(home_lat))
```

### What it looks like in QGroundControl

The screenshot below was taken while the Python script was running against PX4 SITL. The terminal
on the left shows the script's telemetry output; QGroundControl on the right shows the uploaded
route and the vehicle.

![QGroundControl showing the uploaded waypoint route and the drone returning to launch, next to the script's terminal output](images/qgc_mission_route.png)

What to notice:

- **Route:** the green marker is the home/launch position. The orange markers are the mission
  waypoints: the first lies 40 m east of home, the next 40 m north of that, the next 40 m north
  of home, and the vehicle (red arrow) is at the final waypoint 40 m west of home. The red line is the planned path.
  The numbers on the markers are QGroundControl's own item numbering, not the 1–4 numbering used in this README.
- **Terminal:** the `GPS ... | altitude ...` lines are the position stream printed by the script, and
  `Flight mode: RETURN_TO_LAUNCH` appears once the mission has finished and RTL has been commanded.
- **Altitude:** the readout is about 29 m, higher than the 15 m mission altitude. During RTL, PX4 first
  climbs to its own return altitude (a PX4 parameter, `RTL_RETURN_ALT`, 30 m by default) before flying
  back, so this is expected.
- **Warning banner:** QGroundControl shows "Safe Recovery" and a warning badge during the return, which is normal
  while RTL is active.

### Default parameters

| Parameter            | Value  | Meaning                                         |
|----------------------|--------|-------------------------------------------------|
| `TAKEOFF_ALTITUDE_M` | 5.0 m  | Altitude of the initial takeoff                 |
| `MISSION_ALTITUDE_M` | 15.0 m | Relative altitude of every waypoint             |
| `WAYPOINT_SPEED_M_S` | 5.0 m/s| Speed toward each waypoint                      |
| `OFFSET_M`           | 40.0 m | Side length of the route                        |

They are constants at the top of `python/waypoint_mission.py`. In the C++ file they are local
`constexpr` values inside `main()`.

---

## 2. Prerequisites

- **PX4 SITL** running and exposing MAVLink on UDP port **14540** (the default
  "offboard/onboard API" port, e.g. `make px4_sitl gz_x500` or `make px4_sitl jmavsim`).
  See the [PX4 development environment guide](https://docs.px4.io/main/en/dev_setup/dev_env.html).
- **QGroundControl** (optional but recommended) to watch the route and vehicle. It
  auto-connects on UDP 14550.
- **Python 3.9+** for the Python version (tested here with 3.12; the bundled `.pyc` was built with 3.13).
- **CMake ≥ 3.15**, a **C++17** compiler, and an installed **MAVSDK** C++ library for the C++ version.

---

## 3. Python version (primary)

### 3.1 Setup

```bash
cd python
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install mavsdk-grpc
```

> **Important – fix `requirements.txt`.** The shipped file contains `mavsdk>=3.0.0`, but the
> script imports `mavsdk_grpc`. Since MAVSDK‑Python **v4**, the `mavsdk` package is a different,
> native binding with a different API, so `pip install -r requirements.txt` currently installs
> a version that **cannot run this script** (`ModuleNotFoundError: mavsdk_grpc`).
> Replace the contents of `python/requirements.txt` with:
>
> ```
> mavsdk-grpc>=4.0.0
> ```
>
> then run `pip install -r requirements.txt`.
> (Alternative: pin `mavsdk<4` and change the imports to `from mavsdk import System` /
> `from mavsdk.mission import MissionItem, MissionPlan`.)

`mavsdk-grpc` bundles a `mavsdk_server` binary. When you call `System()` without an address,
the library **starts that server automatically** on `localhost:50051` and talks to it over gRPC;
no separate server install is needed.

### 3.2 Run

1. Start PX4 SITL and wait until it reports a valid position/home.
2. (Optional) Open QGroundControl.
3. Run:

```bash
python waypoint_mission.py
```

Press `Ctrl+C` to abort the script; it prints *"Mission interrupted by user."* Aborting does
**not** command the vehicle to land or RTL, so do that from QGroundControl or the PX4 console.

### 3.3 Configuration

The only runtime setting is the environment variable:

| Variable                | Default                  | Used as                          |
|-------------------------|--------------------------|----------------------------------|
| `MAVSDK_SERVER_ADDRESS` | `udpin://0.0.0.0:14540`  | MAVLink connection URL (`system_address`) |

Despite its name, this variable is **not** the address of a gRPC MAVSDK server (the meaning it
has in MAVSDK's own docs). Here it holds the MAVLink connection string. Supported formats include:

```bash
export MAVSDK_SERVER_ADDRESS=udpin://0.0.0.0:14540        # listen for PX4 (default)
export MAVSDK_SERVER_ADDRESS=udpout://127.0.0.1:14540     # send to a given host
export MAVSDK_SERVER_ADDRESS=tcpout://192.168.1.10:5760
export MAVSDK_SERVER_ADDRESS=serial:///dev/ttyUSB0:57600
```

To change altitude, speed, or route size, edit the constants at the top of the script. To change
the route shape, edit the `route_offsets` list in `main()`.

### 3.4 Code walkthrough (`python/waypoint_mission.py`)

| Piece | Purpose |
|-------|---------|
| `CONNECTION_URL` | Reads `MAVSDK_SERVER_ADDRESS`, defaulting to `udpin://0.0.0.0:14540`. |
| `offset_gps()` | Converts north/east metre offsets to latitude/longitude. |
| `wait_for_connection()` | Loops over `core.connection_state()` until `is_connected`. |
| `telemetry_monitor()` | Starts three background `asyncio` tasks printing GPS, battery and flight mode; returns them so `main()` can cancel them. |
| `main()` | Connect → wait for health → read home → build `MissionItem`s → upload → arm/takeoff → start mission → report progress → RTL → wait for landing. A `finally` block cancels the monitor tasks. |

`MissionItem` is built with positional arguments in this order (as of `mavsdk-grpc` 4.x):

```
latitude_deg, longitude_deg, relative_altitude_m, speed_m_s,
is_fly_through,            # False = stop at each waypoint
gimbal_pitch_deg, gimbal_yaw_deg, camera_action,
loiter_time_s, camera_photo_interval_s,
acceptance_radius_m,       # 1.0 m
yaw_deg,                   # NaN = point toward next waypoint
camera_photo_distance_m, vehicle_action
```

If a future MAVSDK release changes this signature, the positional call will break; switching to
keyword arguments would make it more robust.

### 3.5 Expected output (abridged)

```
Waiting for PX4 on udpin://0.0.0.0:14540 ...
Connected to PX4.
Waiting for global position and home position ...
Home: 47.397742, 8.545594
Uploading 4-waypoint mission ...
Mission uploaded. QGroundControl can display the route in its Plan view.
Arming and taking off to 5.0 m ...
Waiting until the vehicle is airborne ...
Starting waypoint mission ...
Mission progress: 0/4
...
Mission progress: 4/4
All waypoints reached. Commanding Return-to-Launch (RTL) ...
RTL commanded. Monitor QGroundControl until the vehicle lands.
Landed at launch. Mission complete.
```

Telemetry lines (`GPS ...`, `Battery: ...`, `Flight mode: ...`) are interleaved throughout.

---

## 4. C++ version

### 4.1 Setup

Install MAVSDK following the [official instructions](https://mavsdk.mavlink.io/main/en/cpp/guide/installation.html)
(prebuilt `.deb`/`.rpm` packages or build from source), so that `find_package(MAVSDK REQUIRED)`
works. If MAVSDK is installed in a non-standard prefix, pass `-DCMAKE_PREFIX_PATH=/path/to/prefix`.

### 4.2 Build and run

```bash
cd cpp
cmake -S . -B build
cmake --build build -j
./build/waypoint_mission
```

The executable is named `waypoint_mission`. It reads the same `MAVSDK_SERVER_ADDRESS`
environment variable (default `udpin://0.0.0.0:14540`) as the MAVLink connection URL.

### 4.3 Behaviour

Same flow as the Python version, but with explicit timeouts and error handling:

| Step                         | Timeout | On failure                       |
|------------------------------|---------|----------------------------------|
| Wait for PX4 connection      | 30 s    | Exit 1                           |
| Wait for global/home health  | 60 s    | Exit 1, **does not arm**         |
| Mission upload / arm / takeoff / start | – | Exit 1 with message        |
| Wait for takeoff altitude    | 45 s    | Continues to start the mission anyway |
| Mission progress             | 5 min   | Exit 1, **no automatic RTL**     |
| Wait for landing after RTL   | 120 s   | Prints "still in progress", exit 0 |

Telemetry is printed through `*_async` callbacks; mission progress and landing are polled
once per second.

---

## 5. Python vs C++ differences

| Aspect | Python | C++ |
|--------|--------|-----|
| Timeouts | **None** – waits indefinitely at every stage | Yes (see table above) |
| Error handling | Relies on MAVSDK raising exceptions (e.g. on failed upload/arm); no custom messages | Checks every result code and prints a message |
| Takeoff wait | Waits forever for ≥ 4 m | Gives up after 45 s and continues |
| Mission item fields | Sets loiter time, acceptance radius (1 m), yaw (NaN), photo settings, vehicle action | Sets only position, altitude, speed, fly-through, gimbal and camera action; the rest use defaults |
| Mission completion | `current == total` | `current >= total` |
| Connection | `System().connect()` with an auto-launched `mavsdk_server` (gRPC) | Direct in-process MAVSDK connection |

In general the C++ version is the more defensive one; the Python version is shorter and simpler
but will hang rather than fail if SITL never becomes ready.

---

## 6. Troubleshooting

| Symptom | Likely cause / fix |
|---------|--------------------|
| `ModuleNotFoundError: No module named 'mavsdk_grpc'` | Wrong package installed. `pip install mavsdk-grpc` (see §3.1). |
| `LegacyModuleError` mentioning "Since v4" | You imported from `mavsdk` v4+. Use `mavsdk-grpc` or pin `mavsdk<4`. |
| Stuck at *Waiting for PX4 on udpin://…* | SITL not running, or it publishes on another port. Check that `14540` is correct for your setup and not already bound by another program. |
| Stuck at *Waiting for global position and home position* | SITL hasn't got a GPS/EKF fix yet; wait a few more seconds. In C++ this ends with a 60 s timeout. |
| Arm fails | Check PX4 console / QGC messages (pre-arm checks, geofence, failsafes). |
| Port 50051 busy (Python) | Another `mavsdk_server` is running. Kill it, or create `System(port=<other>)`. |
| Mission upload fails | Mission rejected by PX4; check QGC messages. |
| Vehicle doesn't land at the end | RTL is commanded, but landing depends on PX4 params (e.g. `RTL_*`, `COM_DISARM_LAND`). Watch the flight mode in QGC. |

---

## 7. Notes and known caveats

- **No README was present** in the archive I was given, so this file is written purely from the
  source code. Anything not in the code (e.g. PX4 launch commands) is general PX4/MAVSDK
  knowledge, so verify against your PX4 version.
- `python/__pycache__/*.pyc` is a stale compiled file from an earlier version of the script
  (it imported `mavsdk`, not `mavsdk_grpc`). It can be deleted and should not be committed.
- The C++ battery callback multiplies `remaining_percent` by 100, while the Python version
  prints it directly (in `mavsdk-grpc` 4.x it is already 0–100). Depending on your C++ MAVSDK
  version, the C++ output may be off by 100×; check the value range in your installed headers.
- Mission progress uses `current == total`, which relies on PX4 reporting the final item as
  reached; in unusual cases (mission interrupted, mode change) the loop would not end.
- The script starts the mission right after takeoff without checking the flight mode. If you
  switch modes manually in QGC during the flight, behaviour may differ from what is described here.
