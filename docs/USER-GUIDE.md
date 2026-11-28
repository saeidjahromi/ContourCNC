# ContourCNC user guide

Covers ContourCNC 1.14. New features were added section by section, so later
sections can refine earlier ones.

## Connection status and spindle stopping

If status updates are delayed, the coordinate readouts show dashes and the
banner says **Status unavailable**. New movement and setting changes wait for
fresh readings. **Cycle Stop** and an already enabled **Reset** still stop on
mouse press. Fresh updates restore the display automatically; changing to
another application or minimizing the window does not itself stop a program.

If the motion service's status connection closes, the session requests Stop
and ends without replaying commands. The error asks you to restart the app
before reconnecting. A connection error is not confirmation of a physical stop.

During a running cycle, **Spindle stop** asks to pause first. It waits for the
same operation to reach a held or idle state before sending spindle OFF,
including at intermediate spindle-speed waits.

## Surface stock

Open **Surface stock** beside Generate toolpath, or through File. This is a
small G-code generator using the normal preview, motion engine and Cycle Start.
Opening it, recording positions and generating a file do not command movement.

1. **Area:** for a rectangle aligned with machine X/Y, jog the stopped cutter's
   centre over two diagonally opposite corners and click Record 1 / Record 2.
   For angled stock, choose four corners and record them in order around its
   boundary. The four points must form a convex outline, without crossed edges.
   Click Jog in main window to hide the wizard and use the existing jog controls;
   click Surface stock again to return to the same draft. These positions are
   in machine space and are not changed by zeroing the work fixture.
2. **Top:** with the actual surfacing cutter fitted, touch off on the highest
   part of the stock. Use the existing Probe / touch off controls or set work Z0
   manually. Then click Use work Z0 as top. This records the fixture's Z0, not
   the cutter's current raised Z. Remove the probe plate before cutting. Changing
   a cutter requires a new touch-off. Surfacing uses touch-off tool-length mode.
3. **Cutting:** enter the real cutter diameter, removal for this run, maximum
   depth per layer, stepover, feed, entry feed, RPM and clearances. Feed and depth
   are operator choices for the cutter and material, not calibrated presets.
   The last layer is reduced when total removal is not an exact multiple of the
   layer depth. The amber top view includes the cutter's swept footprint; blue
   is the captured stock outline. Confirm clamp clearance, including the travel
   from the current position at the chosen clearance height.
4. Click **Generate G-code**, review the normal preview and estimated
   time, then use **Cycle Start**. Air run continues to inhibit the spindle;
   it does not raise Z or create clearance from material by itself.

Paths use alternating straight passes, with entry outside the expanded stock
boundary and a retract above the original top between depth layers. A new area
must fit the configured machine travel including cutter-centre overrun, even
if Soft limits is off. The wizard does not silently change Home or work offsets.
It makes a flat plane parallel to machine XY; it does not follow corner heights,
measure stock thickness or compensate spindle tram. Manual corner accuracy is
limited by how accurately the cutter centre is positioned over the actual edge.

After a complete cutting run, **Remove another 1 mm** prepares a new layer from
the saved completed depth. The amount remains editable before generation and
each job still requires Cycle Start. A stopped, crashed, suffix-restarted,
spindle-interrupted or physical Air run does not advance the recorded cutting
depth. Simulation completion can be used for the next simulated layer only.
Completion is controller-reported program completion, not a measurement of the
actual surface. Verify the stock if there was a mechanical or spindle fault.

The draft and generated jobs are retained under `data/surfacing`. Generated
programs appear as **Stock surfacing** without replacing the remembered folder
or recent-file list for your normal G-code. A loaded
surfacing file is bound to its Home, controller, calibration and work offset;
changing that context requires regeneration. Regeneration can convert the
fixed machine-space stock to a different work offset. A new Home, different
controller or changed calibration requires recording the stock again. Saved
G-code must stay with its placement record; edited or externally copied files
with no matching record are rejected rather than treated as the saved surface.
Use New stock to clear positions and top while keeping cutting settings.

## Existing engine behavior

- M2 and M30 end the loaded program. Later source lines remain visible but are
  not executed, included in the preview, or offered as restart points. Motion
  on the M2/M30 block itself finishes normally before spindle OFF.
- PoKeys configuration > Pulse engine > Backlash readback shows the firmware
  compensation settings while disabled. This is a read-only snapshot, included
  in exported settings. Unavailable readings are shown as unknown. No extra
  compensation queries run during machining; firmware compensation behavior
  in buffered mode still needs verification.

- Work and Machine are separate vertical panels with aligned, flat readings.
  Green Work values are editable; each Zero button is on its axis's right. Probe and fixture actions are
  in Work. Amber Machine values are read-only; Home and soft limits are in Machine.
- Drag a panel title towards the top or bottom of another panel to stack it
  above or below. Tab grouping is off by default; enable Panels > Group panels
  as tabs when dragging if wanted. Existing tab groups remain intact until you
  drag a panel out. Panels can still hide, restore or float.
  Use Panels > Save layout to retain an arrangement, or Restore
  defaults to return to the standard layout. Normal closing also saves it;
  resizing does not rearrange saved panels. The full layout targets 1280 x 720.
- Cycle Start/Pause/Stop sit below the drawing and above G-code. The taller Reset
  is at the bottom left, below Machine. The fixed header Stop remains available when other panels are hidden.
  Click the colored message strip or History to open message history.
- Opening G-code automatically generates its preview with a busy indicator.
  Generate toolpath remains visible for regeneration after work-zero or setup
  changes. File loading and drawing do not connect or command a controller.
- View contains Fit job, Fit travel, standard camera angles and Follow tool.
  View > Theme selects Dark or Light and remembers the choice for this profile.
  Theme changes affect the interface and canvas only; no controller setup changes.
  Console Keys uses pale fields in Light and black LED fields in Dark. Buttons
  with a small window-arrow glyph open the same dialogs as before.
  The four jog step keys select 0.01, 0.1, 1 or 10 mm; no lit key means the
  numeric Step field contains a custom value. The feed dial and percentage
  field control the same override. Narrow windows group panels into tabs and
  restore the normal arrangement when expanded.
  Follow tool keeps the reported tool in view; manual panning or stale position
  turns it off. The thin plus remains the same screen size at every zoom.
- Settings offers Control configuration and PoKeys57CNC configuration directly.
  Control groups motor tuning, Home/soft limits, spindle rates, work offsets,
  tools, probing sequences and keyboard shortcuts. PoKeys groups mapping,
  Pulse engine, PoStep, spindle, encoders, matrix keyboard, pendant,
  miscellaneous and import/export, following the plugin's organization.
  Choose a motor, pin or accessory from its selector, then edit the named fields.
  Toggle switches show green/right for enabled and gray/left for disabled.
  Apply saves and keeps the window open; OK saves and closes. Cancel discards
  changes not already applied. Keyboard shortcuts use the same Apply/OK controls.
  Numeric fields remain compact, left-aligned and labeled with units.
- PoKeys controller settings load automatically when connected with motion
  disabled. Pulse engine includes the probe pin selector, inversion and contact
  test, plus motor enable, Home/limit inputs and driver-fault settings. These
  probe controls share the saved configuration used by Z touch-off.
  Controller changes use the existing motion service, durable backup and verified
  readback. No controller flash save is performed. Lost acknowledgements are
  reported in the same window; uncertain writes are never resent.
  Optional features without a working adapter remain clearly marked; PoStep,
  pendant actions, custom E-stop routing and automatic switch homing are not
  newly implemented by this interface change.

Compare overlay opens an independent reference on the main drawing. Capture the
current generated path before changing work zero or loading the next operation.
The reference is saved in machine coordinates and remains fixed when the current
work offset changes. Alternatively, load historical G-code and explicitly supply
its original machine start, fixture offsets and supported tool-length context,
or load its saved placement JSON. Unknown old placement cannot be inferred from
G-code alone. Visibility, opacity and display flip affect only the comparison;
they never alter execution G-code. The overlay can expose a difference between
specified placements, but cannot measure physical stock or fixture misalignment.

Pin holes opens a separate library of locating-pin G-code. Add a file, or use the
current generated toolpath, with the intended work offsets selected. Give each
stock/fixture arrangement its own name. The app keeps a private copy of the
G-code, so the original file can move without losing the saved pattern.

- Show pin holes draws a teal reference over the main job. Its machine-space
  placement stays fixed when another file is loaded or work zero changes.
- Load for milling opens the saved source in the normal program view and
  automatically generates a fresh preview using CURRENT settings and offsets.
  Check the preview and press Cycle Start yourself. No move starts from the
  library, and it never restores offsets automatically.
- A completed physical run with Air run OFF records the service's actual
  planned machine placement and controller context. It is commanded-position
  evidence, not independent measurement of drilled holes. Simulation, Air run,
  interrupted runs and line-restart suffixes cannot replace that completed
  placement. Without a completed machine run, the overlay is labelled Planned.
- An amber notice reports changed fixture offsets (with signed XYZ differences),
  Home mapping, controller, motor calibration/direction or tool-length settings.
  It does not block unrelated jobs. Milling the saved pin file at a changed
  placement asks for review before Cycle Start. A stopped/crashed run remains
  unconfirmed; the previous completed placement is retained.
- Pattern selection, visibility, source and placement survive closing the app.
  Hide / deselect removes the displayed reference without deleting the pattern.
  The library lives in data/pin-holes; selection lives in pin-holes-view.json.

The pin overlay shows the programmed path, including linking/travel moves. It is
not automatic hole-centre extraction, cutter/pin collision detection or a physical
alignment measurement. After moving a fixture or stock, its old coordinates alone
cannot establish that the real holes are still in the same place.

Project manages ordered guitar operations and front/back comparisons with stock,
flip geometry, locating pins, centerline and clamp outlines. Review one operation
at a time; the next file never starts automatically. Changed source or setup
requires renewed review. Simulation and Air run completion remain separate from
physical cutting, and a restarted suffix does not certify a whole operation.

File > Tool change / park offers separate clearance, XY return and Z return.
After changing the cutter, touch off at the same work datum and confirm before
returning Z. Uncertain movement or changed Home/XY offsets cancels that return.
Settings > Control configuration > Keyboard owns keyboard shortcuts. Diagnostics uses cached status;
additional input scans require the existing disabled-idle service guard.

Home normally restores from matching identity/calibration/counters. After a
controller counter reset the saved physical position can be explicitly reviewed
and confirmed if the machine has not moved. This is not encoder proof. Changing
coordinate calibration or firmware direction requires a fresh Home; changing
unrelated spindle/probe settings does not. Your fixture offsets remain separate.

Open ContourCNC.exe. The first time, the application starts disconnected. After that it connects on
start to the controller used last (start with --no-auto-connect to skip that). For a saved PoKeys controller, Connect finds its
current Ethernet address by serial number. It does not depend on the last IP.
The 1.0.15 baseline has machine-confirmed G-code, feed override, XYZ jogging,
spindle and probing results. The 1.3.0 additions have offline checks; they do not
establish hardware verification. New machine behavior still needs a supervised trial.

Normal startup is Connect, then Reset. Reset initializes the reviewed outputs
OFF and communication timeout internally before enabling motion. There is no
separate Prepare button. PoKeys settings is for changes to the saved controller
mapping, not a required visit each session. A genuinely changed configuration
still needs review. For a new simulation profile, use Set Home here once at the
simulated reference. Open a G-code file and wait for its automatic preview.
Cycle Start runs it; Cycle Pause performs a planned feed hold. Every paused
Cycle Start opens spindle review. Air run offers Resume air run with spindle OFF.
For cutting, review the expected RPM and choose Confirm running and resume, or
Start spindle and resume; starting observes the configured spin-up wait while
held. An OFF/interrupted spindle cannot be confirmed as running. If the program
currently calls for spindle OFF, the review explains that later G-code spindle
commands still apply. Cancel or closing the review does not resume or start it.
Cycle Stop or Escape aborts and disables motion. Reset enables motion or
stops/disables it. The red Reset below Machine flashes while motion is disabled
and stays steady red when enabled. Connection and enable are
separate. A completed job stays connected and enabled. After Cycle Stop, Reset
re-enables the stopped controller without requiring a disconnect. An ordinary
verified Stop retains the confirmed Home mapping. Uncertain stopping, counters
or connection loss still requires position review before another program.

Keyboard jog uses the arrow keys and Page Up/Page Down. Hold to move and release
to stop. Multiple directions combine. Green Keyboard jog means active; gray
means inactive. Typing in an editor or leaving the window releases jog intent.
Mouse step affects only the on-screen jog buttons. Keyboard jogging normally
holds to move, even when Mouse step is selected. Releasing a key requests a
planned deceleration; the motors do not stop instantaneously. A new direction
pressed while stopping starts after the previous jog has settled, only while
the new key is still held and this window remains active.
A quick release cancels a pending start; it never becomes an automatic step.
Command and acknowledgement handoffs wake promptly instead of waiting for
periodic polling. Actual start/stop time still includes planning and acceleration.
G-code execution continues when another window has focus.
Manual jogging does not wait for the spindle coast-down timer after Reset.
G-code and probing retain the configured spindle waits.
Jog feed starts at 4,000 mm/min and can be lowered in its number field. Axis
speed and acceleration limits still apply.

The app saves timing diagnostics automatically under
data/timing after each motion operation completes or stops. The last 32 records
are retained, with the latest failure saved separately as last-failure.json.
Motion records stay in memory while running; there is no file
write for each packet. They record application/planner/network timings and the
estimated motion reserve, not the exact physical cutter position. Network errors
also include TCP statistics when Windows provides them. Normal receipts and
position-recovery records remain separate.
Page Up is Z+ (up toward machine Z0); Page Down is Z- (down toward negative Z). The saved Z direction correction applies to G-code, jogging,
coordinate readback and return-to-zero moves together.

Work coordinates belong to the selected G54-G59 fixture. Click a work readout
to enter a coordinate, or Zero to set that axis to zero. This does not move
the machine. Home buttons establish machine coordinates at a known physical
point; they do not seek a switch. The Home mapping and fixture offsets are saved
separately. A changed or unconfirmed counter checkpoint requires review, not
automatic deletion of Home. Go XY0 leaves Z unchanged; Go Z0 is separate.

Air run starts enabled and inhibits spindle output commands while preserving
the original toolpath.
Green means enabled. Feed displays distinguish programmed F and effective
commanded feed; acceleration and calibrated motor limits still apply. The
spindle readout is a command, not measured shaft speed. The manual spindle
setpoint starts at 18,000 RPM; this number does not start the spindle.
The controller's 20,000 Hz PWM setting is the carrier used for the 0-10 V
speed signal, separate from the VFD's motor-frequency display. On the reference machine the recorded
calibration is 18,000 RPM at full output, observed near 300 Hz on the
VFD; those frequency numbers are not interchangeable.

For line restart, select a source row and Review line start. Only manual line
selection changes From line. Review the required machine start, restore that
position, then use Cycle Start; the service checks the start again.

Recovery records are saved periodically during file execution and at its end.
Program > Recovery > Load previous job shows submitted progress separately from
conservative confirmed completion and the last checkpoint. Completion comes
from consumed commanded-pulse evidence, not encoder feedback. A checkpoint can
lie inside a source line; its line number does not prove that whole line finished.
Older records explicitly show last submitted only. Recovery suggests a line for
review, loads the source and preview, and starts no motion. Review the physical
position and restart point before an explicit Cycle Start. Recovery never
resumes automatically after power or network loss, and the most recent periodic
record can lag the interrupted operation.

The last file job remains saved after jogging or probing. Changed Home,
fixtures, setup, source or engine context offers loading as a new job rather
than silently reusing its former restart origin or project completion.

Red notices identify rejected actions or preview errors. A bad preview does not
disconnect an otherwise healthy controller. The highlighted G-code row and the
line beside the cycle state indicate submitted progress. Buffer time is an
estimate; neither readout is a measured cutter position.

The header File menu keeps Open, Recent, Close and Exit available even when
the drawing is hidden. Connection opens controller selection and explicit
Connect/Disconnect; on start it reconnects only to the controller used last. Settings provides
direct Control configuration and PoKeys57CNC configuration entries. View owns fit and camera controls. Drag the drawing to rotate;
right-drag or Shift-drag pans; wheel zooms; double-click fits.

Follow line keeps the last submitted source line selected and visible. Selecting
a different line while running pauses following for inspection; click Follow
line to return. Only your manual line selection changes From line. The progress
bar measures source-line progress; 100% appears after the cycle completes.
Elapsed time and estimated remaining/total time are separate labels beside
progress. Estimates reflect planned motion and current execution context, and
can change with overrides and spindle waits; they are not a physical completion
guarantee. Paused timing is marked. The buffer badge is a cached time estimate:
green above 60 ms,
amber for reduced reserve, red at 20 ms or below. It may fall during a deliberate
hold or final drain. It does not add network polling or show hardware occupancy.

Cycle Stop and an enabled Reset dispatch on mouse press, before release. A
motion reply wait is interruptible by Stop. Reply waits use only acknowledged
buffer reserve and never resend an uncertain motion packet. Genuine link loss
or an exhausted deadline still stops the job and requires position review.

Settings and recovery data live in this build's data folder. ContourTools.exe --import OLD-DATA --data NEW-DATA copies
legacy data and verifies its saved checksums without overwriting an existing
native profile. Keep machine configuration utilities closed while ContourCNC
is connected; PoKeys tools requires an explicit disconnect.

The full layout targets 1280×720 logical pixels. For smaller windows, manually
tab or hide docks through Panels; the header Stop remains visible. Source code,
recovery text and message history may scroll inside their panels. Numeric-control
mouse-wheel changes are disabled; Enter leaves a finished jog-feed edit.

The main toolpath draws the configured machine-travel outline even with soft
limits off. It uses machine coordinates, so work offsets move the job relative
to that outline. Home confidence and limit enforcement are labeled separately.
Fit travel + job shows both; Fit job only allows closer inspection. The View
menu controls outline visibility. This drawing is a visual travel reference,
not a measured fixture or a cutter/holder collision check; it does not switch
soft limits on or block a run by itself.

Supported programs use the existing restricted grblHAL language: XYZ moves,
arcs, units, fixtures, feed, dwell, spindle and one prepared tool change. Rotary
axes, canned cycles, macros, coolant and automatic switch homing are not enabled.
Settings → Probe reads the dedicated PROBE/GND connector on
pin 19. With idle motion enabled, its button says Disable motion & start input
test: it sends STOP and waits for a confirmed disabled state before monitoring.
With motion already disabled, no Prepare or Reset is needed.
Start input test, keep the plate and clip apart, touch them together, then
separate them. The live indicator should show OPEN → CONTACT → OPEN. Hold each
state for half a second. After the sequence, Save profile records the
input and polarity. Plate thickness is not needed for this contact-only check.
The monitor sends no output or movement commands and stops on a stale reading
or connection change. Close it before jogging or running G-code.

The plate thickness field is on the Probe page. Enter its
measured thickness in millimetres and click Save profile; it is retained
after closing and reopening the application. Saving probe settings is allowed
while idle, including when motion is enabled, and changes no motor settings.

For the default automatic touch-off, position the cutter within 20 mm above the
plate, with room for a 10 mm lift. If you change the sequence, allow room for
its saved travels and clearance. With soft limits on, a confirmed machine Home and
room inside the configured travel limits are required. With soft limits off,
the bounded relative touch-off does not require Home; check physical clearance.
Probing sets work Z only and does not establish or confirm machine Home. Enable motion, open
Settings → Probe, and click Start Z touch-off. Starting also saves
the entered thickness. The spindle is switched off and its stop wait is shown.
By default each run asks for a fresh manual touch and release (20 seconds each).
After release, place the plate on the workpiece during the five-second countdown.
The default sequence probes down at 100 mm/min, retracts 2 mm, probes again at
20 mm/min, then lifts 10 mm. The Probe sequence fields save your chosen start delay,
manual touch-check option, one/two passes, feeds, travels, retract, clearance,
and maximum difference between two contacts. A single pass cannot compare two
touches; its receipt explicitly reports one contact. Disabling the hand check
does not bypass the open-input check, hardware latch, motion bounds or STOP.
The spindle coast-down wait is separate from the adjustable start delay.
Physical searches retain the bounded 3200-pulse/60000-frame contract, at most
one pulse per millisecond; settings that exceed it are explained before motion.
Work Z is saved only after the configured contacts, clearance and confirmed stop.
The progress window has STOP PROBING; Esc or closing it also cancels the operation.
No contact, inconsistent touches or an interrupted stop leave no successful
probe result. Remove the plate before jogging or running a program.
Hardware contact reported before the approach or without Z displacement stops
probing before a retract or work-zero update. The hardware latch records the
contact instant; a later OPEN reading is logged separately and does not erase
that contact. A two-pass cycle requires agreement within the saved tolerance
(0.05 mm by default) before work Z is saved. If a run stopped at the plate,
raise Z clear before retrying.
If the contact check fails before any motion, Home remains confirmed only when
the stop is acknowledged and all controller counters and submission totals
are unchanged. Actual movement or uncertain stopping still requires review.

Soft limits can be switched on or off while idle, including while motion is
enabled. Enabling checks the retained machine Home and current XYZ against the
configured travel ranges. A rejected change explains which axis/range or Home
confirmation needs attention; it does not change the reference or work zeros.

The signed probe path supports the configured Z direction and retains PoKeys'
hardware contact latch. The default physical touch-off has
been used on a real machine since 1.0.15. The newly configurable sequences need their own supervised trial.
No firmware updates are part of this release.

On connection, Reset recognizes the temporary axis masking that ContourCNC
itself applies. These volatile flags no longer require repeated controller
reviews after a power cycle. Genuine changes to motor direction, limits or
I/O configuration still require review; no controller flash settings are rewritten.

Operator controls in 1.6.1
- Spindle start asks for confirmation at the selected RPM. Cancel is the default.
  The same button becomes Spindle stop with the active green strip; OFF acts on
  mouse press without a confirmation. Apply speed changes the commanded RPM.
  The strip indicates commanded state, not measured spindle rotation.
- Cycle Start confirms the loaded filename, starting line and Air run state.
  Paused cycles retain the existing spindle-resume review. Stop/Reset are immediate.
- Keyboard mode offers Continuous (hold/release) and Step (one selected distance
  per press, with no auto-repeat). Ctrl still gives one step in Continuous mode.
  Number keys 1–4 select the saved step presets. Mouse step stays independent.
- Switching to another app stops a keyboard jog. Return accepts fresh presses;
  it never automatically resumes a held key or takes arrows from a text entry.
- Toolpath tools are arranged in two rows: Compare overlay/Pin holes/Surface
  stock above Air run/Generate toolpath. The nested-contour logo identifies
  the app and desktop shortcut.

During a moving cycle, manual Spindle stop requires confirmation. Confirming
requests feed hold first, then switches the spindle off after Paused telemetry
confirms the hold. Cancelling leaves the cycle and spindle running. Cycle Stop,
Reset and Escape remain immediate.

iPad Companion in 1.7.0

Companion is OFF every time ContourCNC opens. Click Companion in the header,
select the PC address on the network shared with your iPad, and enable it.
It listens only on that address, HTTPS port 8768. No Internet service or
automatic controller connection is involved. If Windows asks about network
access, use your trusted private network. Do not forward this port to the Internet.

First pairing: export the public certificate, transfer it through your own
iCloud Drive or a cable, install it on the iPad, and compare its SHA-256
fingerprint with the PC window. Enable full trust in iPad Settings > General >
About > Certificate Trust Settings. Do not bypass a warning or mismatch.
Then select "Certificate installed and trusted on my iPad", copy the private
link and open it in Safari. Keep the link private. The acknowledgment resets
on each Companion restart; the certificate is retained for this Windows user
and IP address. A new address or expired identity needs new pairing.
Apple instructions: https://support.apple.com/en-us/102390

The page shows cached job status, nearby G-code, a simplified XY preview,
work/machine coordinates, elapsed time and estimated remaining time. Program
line percentage is submitted source progress, not measured cutting progress.
Positions come from controller-reported counts, not independent tool feedback.

- Step jog sends one finite move per tap: 0.01, 0.1, 1, 5 or 10 mm, up to
  1,000 mm/min. One request may be active. A committed step can finish once
  after connection loss; an uncommitted pending step is cancelled.
- Review probing uses the thickness and sequence saved on the PC. Confirm
  spindle stopped, plate/clip ready, clear travel, and physical E-stop within
  reach. Keep Safari visible: page closure/backgrounding or lost heartbeat
  requests a probe stop. The saved physical contact checks still apply.
- Reset only requests Stop and disable. Pressing it again cannot enable motion.
  Wi-Fi software Stop does not replace the physical E-stop.
- Enable, Cycle Start/Resume, Home, work zero and settings remain on the PC.
  Jogging/probing are unavailable while a program runs.

One iPad can pair at a time. Commands are never queued offline or replayed.
Stale readings are marked and positioning is disabled. Disconnecting the iPad
or disabling Companion leaves an ordinary PC-owned G-code job running.
Closing the desktop app retains its normal Stop behavior. Monitoring sends
five small cached updates per second with no additional PoKeys polling;
explicit jog/probe/Reset commands use the existing motion-service path.

Send to ContourCNC from Fusion in 1.8.0

In Fusion's Manufacture workspace, create an NC Program with your normal post
and generated toolpaths. Click Send to ContourCNC, choose the NC program, then
Post and send. The add-in preserves the post/operation settings and restores
the temporary output-folder/editor/cloud-upload changes after posting.

Each transfer is a permanent, separate copy in data/fusion-inbox, with its
checksum, document/program identity, stock and tool metadata. Re-sending the
same filename creates a new version; it does not overwrite a running job.
When idle with motion disabled, ContourCNC opens it and generates its toolpath.
Otherwise use File > From Fusion later. Sending never enables or starts motion.
If notification fails, the saved transfer can still be opened from that menu.

The existing Recovery workflow retains its own exact execution copy after
Cycle Start, independently of newer Fusion transfers. A restart still requires
the normal position and line review; recovery does not automatically run.

This version retains Fusion stock details but still displays the normal
toolpath. Solid material-removal simulation is not part of this integration.
See integrations/fusion/README.md for installation, storage and limitations.
