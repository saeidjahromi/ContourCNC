# Architecture

A short map of how ContourCNC is put together. The code comments carry the details;
this page tells you where to look.

## Processes

ContourCNC is several Windows programs that talk to each other. The split keeps the
part that drives the machine small and isolated from the screen.

| Program | Source | Role |
| --- | --- | --- |
| `ContourCNC.exe` | `apps/console_main.cpp`, `src/ui/` | The operator screen (Qt Widgets). Never talks to the controller directly. |
| `ContourMotionService.exe` | `apps/service_main.cpp`, `src/service/` | The only owner of the controller. Runs jobs, jogs, probing, Home and settings on one owner thread. |
| `contour-engine.exe` | `native/engine.c` + `third_party/grblhal/` | grblHAL motion planner, started per job. Turns G-code into timed motion frames. |
| `ContourCompanion.exe` | `apps/companion_main.cpp`, `src/companion/` | Optional HTTPS page for an iPad on the local network (monitor, limited jog, probe, Stop). Off at every start. |
| `ContourTransfer.exe` | `apps/transfer_main.cpp`, `src/integrations/` | Receives a posted program from the Fusion 360 add-in in `integrations/fusion/`. |
| `ContourTools.exe` | `apps/tools_main.cpp` | Command-line checks: G-code preflight, data import, library inspection. |

The console and the motion service talk over a local named pipe (Qt `QLocalSocket`) using
the JSON protocol in `src/ipc/`. Stop has its own queue and can never be held up by
ordinary traffic. The companion reaches the service only through the console-side bridge
in `src/companion/host.cpp`.

## How a job runs

1. **Load:** the console reads the G-code (`src/programs/validation.cpp`) and shows it.
2. **Plan:** *Generate toolpath* asks the service to run `contour-engine.exe` on the
   program (`src/planner/engine_client.cpp`, `plan.cpp`). The result is a binary plan of
   motion frames plus a preview path for the 3D view (`src/ui/widgets.cpp`, `Toolpath`).
3. **Run:** *Cycle Start* streams the plan to the controller in small time slots
   (`src/service/core.cpp`). The service tracks what was sent, acknowledged and finished
   (`include/contour/service/run_progress.hpp`), so a stopped job can be restarted from a
   reviewed line (`src/programs/restart.cpp`).
4. **Stop:** Stop is accepted at any time and sent ahead of everything else. Reset
   re-enables motion afterwards.

Jogs are planned inside the service (`src/planner/jog_stream.cpp`) so they start at once.

## Controllers

`include/contour/controllers/controller.hpp` is the common interface. Two
implementations ship:

- **Simulation:** `src/controllers/simulator.cpp`. The default, and what all tests use.
- **PoKeys57CNC (Ethernet):** `src/controllers/pokeys.cpp` calls the C bridge
  `native/pokeys_bridge.c`, built against PoKeysLib by `native/pokeys_build.py`.

[CONTROLLER-EXTENSIONS.md](CONTROLLER-EXTENSIONS.md) explains what another controller
would need.

## Data

Everything the operator sets up lives in one `data` folder (next to the program, or
`data\` in a source checkout): machine settings, Home, work offsets, projects, recent
files, run records and message history. `src/persistence/store.cpp` writes it with
atomic replace-and-rename so a crash never leaves half a file. One process owns a data
folder at a time (`src/persistence/ownership.cpp`).

## Source folders

| Folder | Contents |
| --- | --- |
| `src/domain/` | Machine state, phases, limits, capabilities: plain C++ with no Qt UI |
| `src/planner/` | Engine client, plan files, jog planner |
| `src/service/` | Motion service core and probing |
| `src/controllers/` | Simulation and PoKeys controllers, PoKeys settings model |
| `src/ipc/` | Console-service protocol and client |
| `src/persistence/` | Data folder storage and ownership |
| `src/programs/` | G-code validation, restart from a line, surfacing generator |
| `src/projects/` | Saved projects and pin-hole patterns |
| `src/companion/` | iPad companion host and its TLS certificate |
| `src/integrations/` | Fusion 360 transfer |
| `src/platform/` | Small OS layer (`windows/` in use; `posix/` written for a future macOS build, not yet compiled) |
| `src/ui/` | Every screen and dialog; `console.cpp` is the main window |

## Tests

`tests/` holds C++ tests (one executable each, registered in `CMakeLists.txt`). The Python
files in `tests/baseline/` are reference tests from the earlier version;
`tools/replay_native_baseline.py` runs their PoKeys bridge checks against the mock DLLs. UI tests run with Qt's offscreen platform. Controller tests use the
simulator or a mock PoKeys library (`PoKeysMock.dll`); none open a real device.
`docs/baseline/` keeps the earlier Python implementation and its engine as a fixed
reference for planner comparison tests.

## Build notes

- MSVC builds everything except the engine, which is C11 built with GNU gcc
  (`tools/build_engine.py`). Without gcc the checked-in `bin/contour-engine.exe` is used.
- `CONTOUR_SIMULATION_ONLY=ON` compiles out the real controller path entirely.
