# Send to ContourCNC

Requires Windows, Fusion's Manufacture workspace, and ContourCNC 1.8 or later.
Run `tools/install-fusion.ps1 -ApplicationDirectory <installed ContourCNC folder>`.
For a source package the installer is under `source/tools/`.
In Fusion, open Utilities > Add-ins > Scripts and Add-ins, select ContourCNCSend,
and click Run. Leave Run on Startup enabled.

1. Create or select an NC Program in Fusion. Select the same post processor,
   operations, tools and post settings you normally use for this machine.
2. Generate the toolpaths in Fusion. Invalid or ungenerated operations are rejected.
3. In Manufacture, click **Send to ContourCNC**, select the NC program and click
   **Post and send**.
4. ContourCNC opens the saved G-code and generates its normal toolpath if idle
   with motion disabled. Otherwise it saves the transfer for **File > From Fusion**.
   A waiting transfer never replaces a running job or automatically loads after Stop.
5. Review the toolpath and current work offsets on the PC, then use the usual
   Cycle Start procedure. Sending never connects, enables or starts the CNC.

## Permanent files and recovery

Every send saves a separate folder under the installed app's
`data/fusion-inbox/<transfer ID>/`. It contains the posted NC file and
`manifest.json`: checksum, document/NC program, post, setup stock dimensions,
Fusion work-coordinate matrix and available tool details. A later send with the
same NC filename does not overwrite an earlier transfer. These files survive
closing Fusion, closing ContourCNC, and normal build cleanup. Back up `data/`.

ContourCNC checks the checksum when opening a transfer, including from Recent.
If notification fails, the already posted file remains available under
File > From Fusion; there is no need to repost. The dialog shows the newest
200 transfers; older files remain on disk and can be opened normally.

At Cycle Start the existing execution service makes its own exact job copy and
saves recovery progress. Sending another revision does not change that copy.
Use the existing Recovery/line review workflow after a stop or restart. Recovery
does not automatically resume motion, establish a lost physical position or
guarantee an exact mid-segment restart after power loss.

## Scope

This uses Autodesk's NC Program posting API. It temporarily redirects the output
folder and disables editor/cloud upload, then restores those expressions even
on failure. Other NC program and post settings remain unchanged. Multi-file
posts are rejected rather than silently omitting subprograms. Limits are 32 MiB
of G-code and 64 KiB of metadata per transfer.

Stock/tool data is retained for future visualization. This release still shows
the existing toolpath, **not a solid material-removal simulation**. Fusion stock
bounds and its WCS are separate from physical machine/work offsets; importing
metadata never changes the machine origin. Non-box stock stores bounds only.

The sender uses a separate same-user local pipe to the desktop. It has no access
to PoKeys or the motion-service channel. No polling, controller traffic or
planner/engine changes are added by monitoring the inbox.

Autodesk references:
- https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/cam_NCProgram_postProcess.htm
- https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/CAMParameters_UM.htm
- https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/cam_Setup_workCoordinateSystem.htm
