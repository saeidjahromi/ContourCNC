# Adding a controller provider

The delivered service registers only Simulation and PoKeys. The alternate
device-program implementation is a test fixture, not an exposed hardware mode.
There is no arbitrary DLL/plugin loader or Mach3 plugin importer. A new vendor
adapter is currently built and tested with the application; copying a Mach3 DLL
into a directory cannot supply its host API, state model or timing contracts.

The common data contracts are in `include/contour/domain/types.hpp` and
`include/contour/controllers/controller.hpp`. Capabilities identify the execution
model, dialect, axes, reference behavior, hold, feed override, spindle and probe
support. `domain::capability_blocker` supplies the same rejection reasons to the
service and UI. A missing capability must be rejected before any output action.

For a host-trajectory device, implement `Controller` and add its creation in the
owner-thread connection path in `src/service/core.cpp`. Keep discovery explicit,
use stable device identity rather than its current address for ownership, and
publish the connected identity and capabilities. All device calls, including
disconnect, remain on the one owner thread. Add only presentation metadata to
the selector; the UI must not acquire a vendor handle.

Do not emulate a device-program card by inventing pulse intervals. Implement
`DeviceProgramExecutor` and a separate service execution strategy for its
load/start/hold/progress protocol. That service integration is future work. The
current service explicitly requires `HostTrajectory` before starting host
motion. `tests/provider_contract_tests.cpp` proves that the fake alternate model
distinguishes accepted lines from completed lines and rejects unsupported
operations; it does not prove another real controller is compatible.

For every provider, define exactly what acceptance and completion mean. Unknown
acknowledgements must not cause automatic replay. A newly connected session
starts disabled and unprepared, with reference confidence evaluated separately
from saved work offsets. Retain fault results across session changes. Implement
Stop/OFF, no-communication behavior and the controller's independent timeout
before enabling normal programs.

Use a narrow C ABI when a vendor DLL has a different compiler/CRT or requires a
stable independently versioned boundary. Keep allocations owned by their
originating runtime. Use a separate vendor process if its library is unstable,
blocks without a bounded cancellation path, or conflicts with the service's
thread requirements. Preserve boot, operation and command identities across
that boundary; process isolation alone does not establish a stopped machine.

Required evidence includes malformed replies, partial/unknown acceptance,
counter identity changes, timeout and reconnect, process death, hold/override,
spindle barriers, stale commands and independent ownership. Physical tests are
a later explicitly supervised step. The PoKeys packet size, period and pulse
limits belong to its adapter and capability declaration, not to generic UI or
coordinate policy.

The settings hooks are optional `Controller` methods:
`settings_snapshot`, `apply_settings` and `idle_diagnostics`. Their default
implementation rejects unsupported use. Provider-specific JSON is confined to
the adapter and its settings editor; it does not alter common motion frames.
The service owns the disabled-state checks, revision and fresh-read comparison,
durable backup and coordinate-mapping invalidation before device changes. A
failed or uncertain write is not replayed or automatically rolled back. Generic
diagnostics consume cached status while motion runs; extra I/O requires an
explicit idle scan. Keep these guarantees when adding a provider.
