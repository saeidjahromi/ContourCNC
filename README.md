# ContourCNC

ContourCNC is a Windows program for running a CNC router or mill that is driven by a
**PoKeys57CNC** motion controller. It loads G-code from CAM software, shows the full
toolpath, lets you set work zero, jog, probe, and run or pause a job. It also has a
built-in **simulator**, so you can try everything without a machine.

It is written in C++20 with Qt 6. Motion planning uses the open-source
[grblHAL](https://github.com/grblHAL/core) engine; the controller is reached through
PoLabs' [PoKeysLib](https://github.com/PoLabsEE/PoKeysLib).
In the code and build files the program is called "ContourCNC Native" (it replaced an
earlier Python version).

![ContourCNC running a demo program in simulation](docs/images/contourcnc-1.14.png)

> **Use at your own risk.** This software moves real machinery and can damage the machine,
> the work or you. It has been used on one PoKeys57CNC machine only. Treat it like code you
> are developing yourself: **you are responsible for testing it on your own machine**,
> step by step, before trusting it with a job. There is no warranty.
> Read [Safety and your responsibility](#safety-and-your-responsibility) before connecting
> a real controller.

## What it does

- **Run jobs:** open G-code, check the 3D toolpath, Cycle Start / Pause / Stop, restart
  from a line after a stop.
- **Position:** work and machine readouts, per-axis Set 0, Z touch-off probe, soft limits,
  machine Home that is kept across restarts and power cycles.
- **Jog:** keyboard (arrows, Page Up/Down) and on-screen keys, continuous or fixed steps.
- **Feed and spindle:** live feed override, spindle start/stop and speed.
- **Extras:** stock surfacing wizard, pin-hole patterns, comparison overlay,
  Fusion 360 "send to ContourCNC" add-in, optional iPad companion (local network,
  monitoring and limited jogging).
- **Simulation:** the same screens and planner with a simulated controller.

## Quick start (no building)

1. Download the latest `ContourCNC-<version>-windows-x64.zip` from
   [Releases](../../releases).
2. Unzip it anywhere and run `ContourCNC.exe`.
3. In **Connection** (top right), choose **Simulation** and click **Connect**, then
   **Reset** to enable simulated motion. Open one of the files in `samples\`.

Settings, Home, offsets and job history are kept in the `data` folder next to the program.

## Safety and your responsibility

ContourCNC is provided as it is, **without any warranty**, and you use it **entirely at your
own risk** (see sections 15 and 16 of the [licence](LICENSE)). The authors accept no
liability for damage to machines, tools, workpieces, property or people.

It has been developed and tested on **one** PoKeys57CNC machine. Your machine, wiring,
drives, spindle, firmware and settings are different. So before you rely on it, test it
on your machine as carefully as you would test code you wrote yourself, and take every
precaution you know from working with CNC machines:

- **A hardware emergency stop** that cuts power to the drives and spindle, within reach at
  all times. Never depend on a software Stop alone.
- **Start in Simulation**, then connect the real controller with the spindle off, no tool
  in the collet and the axes clear of anything.
- **Check each axis:** small jogs first, at low feed. Confirm direction, distance (scale)
  and that limits and soft limits stop where you expect.
- **Check the probe** input on its own before you probe, and the spindle with no tool.
- **Run every new program in the air first** (Air run, or with Z well above the work and
  the feed override turned down), then on scrap material.
- **Re-test after every change:** a new version, new settings, firmware, wiring or another
  program that may have changed the controller's settings.
- **Stay at the machine** while it runs, wear eye and ear protection, keep hands and loose
  clothing away from moving parts, and never leave it running unattended.

If anything behaves unexpectedly, stop the machine with the emergency stop and investigate
before continuing.

## Build from source

**Requirements (Windows 10/11 x64):**

| Tool | Version used | Notes |
| --- | --- | --- |
| Visual Studio 2022 Build Tools | MSVC 14.4x, x64 | "Desktop development with C++" workload |
| CMake | 3.25 or newer | |
| Qt | 6.8.3, `win64_msvc2022_64` | plus the **Qt HttpServer** and **Qt WebSockets** modules |
| Python | 3.12 | build scripts only; not needed to run the program |
| GNU gcc (w64devkit) | optional | rebuilds the motion engine; without it the included `bin/contour-engine.exe` is used |

**Steps** (from a "x64 Native Tools Command Prompt for VS 2022" or PowerShell):

```powershell
# 1. Qt into .tools\Qt (the CMake preset looks there)
python -m pip install aqtinstall
python -m aqt install-qt windows desktop 6.8.3 win64_msvc2022_64 -m qthttpserver qtwebsockets --outputdir .tools\Qt

# 2. Configure, build and test
cmake --preset msvc
cmake --build --preset release      # add --parallel 2 on a machine with little memory
ctest --preset offline
```

Qt somewhere else? Use `cmake --preset msvc -DCMAKE_PREFIX_PATH=C:\path\to\Qt\6.8.3\msvc2022_64`.

**Run the build:**

```powershell
$env:PATH = "$PWD\.tools\Qt\6.8.3\msvc2022_64\bin;$env:PATH"
.\build\msvc\bin\Release\ContourCNC.exe --simulation-only
```

`--simulation-only` makes the program refuse any real controller. A development build
keeps its data in `data\` at the repository root (ignored by git).

If `gcc` is on your PATH, the build recompiles the motion engine from `third_party/grblhal`
and replaces `bin/contour-engine.exe`. That is fine for development; keep the included one
if you just want to build the program.

## Tests

`ctest --preset offline` runs about 50 test programs: domain logic, planner, motion
service, persistence, a mock PoKeys controller, and the Qt screens (headless). **No test
touches real hardware.** One test (`contracts`) reports *skipped* in this repository,
because the legacy machine data it imports is private.

## Repository layout

| Path | What is there |
| --- | --- |
| `apps/` | `main()` of each program: console (UI), motion service, tools, companion, transfer |
| `src/`, `include/contour/` | the application, one folder per area (see [Architecture](docs/ARCHITECTURE.md)) |
| `native/` | C bridge to PoKeysLib and the host adapter for the grblHAL engine |
| `bin/` | prebuilt motion engine (`contour-engine.exe`) |
| `third_party/` | grblHAL core, PoKeysLib, nlohmann/json (unmodified sources with their licences) |
| `resources/` | stylesheet, icons, companion web page, licence texts |
| `integrations/fusion/` | Fusion 360 add-in that sends posted G-code to ContourCNC |
| `tests/` | C++ and Python tests, sample G-code, test fixtures |
| `docs/` | user guide, architecture, how to add a controller, regression baseline |
| `tools/` | engine build script, Fusion add-in installer, icon and test helpers |

## Documentation

- [User guide](docs/USER-GUIDE.md): how to operate the program, feature by feature.
- [Architecture](docs/ARCHITECTURE.md): processes, folders and how a job flows.
- [Adding a controller](docs/CONTROLLER-EXTENSIONS.md): what a new motion controller needs.
- [AGENTS.md](AGENTS.md): short guide for AI coding agents and new contributors.

## Third-party software

grblHAL core (GPL-3.0-or-later), PoKeysLib (LGPL), Qt 6 (LGPL-3.0; Qt HttpServer used by the
optional companion is GPL-3.0), nlohmann/json (MIT). Details:
[docs/THIRD-PARTY-NOTICES.txt](docs/THIRD-PARTY-NOTICES.txt) and the licence files in
`third_party/` and `resources/licenses/`.

## License

ContourCNC is free software, released under the
[GNU General Public License v3.0](LICENSE). You may use, study, change and share it; if you
share a changed version, it must stay under the same licence with its source code.
Copyright (C) 2026 ContourCNC contributors. There is no warranty (see the licence, and the
safety note at the top).
