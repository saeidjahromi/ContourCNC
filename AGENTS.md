# Guide for AI coding agents and contributors

ContourCNC controls real CNC machines. Read this before changing code.

## Set up and check your build

```powershell
python -m pip install aqtinstall
python -m aqt install-qt windows desktop 6.8.3 win64_msvc2022_64 -m qthttpserver qtwebsockets --outputdir .tools\Qt
cmake --preset msvc
cmake --build --preset release --parallel 2
ctest --preset offline
```

Run these from a shell where MSVC is available (Visual Studio 2022 Build Tools, x64).
A full build takes several minutes; the full test run about 6 minutes. Expect all tests
to pass except `contracts`, which reports *skipped* (its private input data is not in
this repository). If the UI render-time tests fail on a busy machine, rerun them alone
before treating that as a code problem.

## Where things are

Start with [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). In short: `src/ui/console.cpp` is
the main window, `src/service/core.cpp` is the motion service, `src/planner/` drives the
grblHAL engine, `src/controllers/` holds the simulator and the PoKeys controller.
Each test in `tests/` is one executable registered in `CMakeLists.txt`.

## Rules

1. **Never contact real hardware.** Do not connect to a controller, scan the network for
   one, or run anything that could move a machine. Use Simulation or the mock PoKeys
   library. Tests must stay hardware-free.
2. **Stop must always work.** Stop keys act on mouse *press*; Stop has its own message
   queue. Do not add anything that can delay or block Stop.
3. **Do not change what is sent to the controller** (`native/pokeys_bridge.c`,
   `native/pokeys_build.py`, `src/controllers/pokeys.cpp`) or the motion engine
   (`native/engine.c`, `tools/build_engine.py`, `third_party/grblhal/`) without a clear
   reason, review, and testing on a machine. Saved restart records check the engine's
   hash, so any engine change also stops old jobs from resuming.
4. **Never change how G-code runs** to make something smoother: do not drop, reorder or
   reinterpret G-code words (an `M0` pause is a pause).
5. **Explain on the screen, not in pop-ups.** Prefer a marked line, a flashing key or a
   standing notice over a new dialog. Keep confirmation dialogs for real decisions
   (setting work zero, probing, starting the spindle).
6. **Keep the operator's data safe.** Write through `src/persistence/` (atomic, durable).
   Never edit or delete files in a user's `data` folder from tests or tools.
7. **Some build and test steps rewrite tracked files:** `native/bin/*` (the PoKeys bridge is
   rebuilt), `bin/contour-engine.*` (only when gcc is found) and the result files
   `docs/verification/stop-dispatch.json` and `docs/verification/ui-render.json`. Do not
   commit those changes unless your change is about them.
8. **Keep line endings as they are.** Some files are CRLF and some LF; edit without
   converting a whole file.
9. Third-party code under `third_party/` stays unmodified; patches are applied at build
   time by the scripts in `native/` and `tools/`.

## Making a change

- Keep the change small and focused; match the surrounding code style (`.clang-format`).
- Add or update a test in `tests/` for behaviour changes.
- Build and run the full test suite before proposing the change.
- For screen changes, check both themes (View > Theme) and a narrow window (below
  1220 px wide, where the panels group into tabs).
