"""Send an existing NC program to ContourCNC using Autodesk's supported CAM API."""
import json
from pathlib import Path
import subprocess
import adsk.core
import adsk.cam
from . import transfer

COMMAND = "ContourCNCSendProgram"
PANEL = "ContourCNCSendPanel"
handlers = []
controls = []
live_commands = {}


def ui():
    return adsk.core.Application.get().userInterface


def fail(error):
    ui().messageBox(str(error), "Send to ContourCNC")


class Execute(adsk.core.CommandEventHandler):
    def __init__(self, programs, document):
        super().__init__()
        self.programs = programs
        self.document = document

    def notify(self, args):
        try:
            app = adsk.core.Application.get()
            if app.activeDocument != self.document or not self.document.isValid:
                raise ValueError("The active Fusion document changed. Open Send to ContourCNC again.")
            selected = args.command.commandInputs.itemById("ncProgram").selectedItem
            program = self.programs[selected.index]
            if not program.isValid:
                raise ValueError("The selected NC program changed. Open Send to ContourCNC again.")
            config = json.loads((Path(__file__).parent / "config.json").read_text(encoding="utf-8-sig"))
            helper = Path(config["helper"])
            if not helper.is_file():
                raise ValueError("ContourCNC transfer helper is missing. Reinstall the Fusion integration.")
            options = adsk.cam.NCProgramPostProcessOptions.create()
            options.postProcessExecutionBehavior = adsk.cam.PostProcessExecutionBehaviors.PostProcessExecutionBehavior_Fail
            options.isFailOnToolNumberDuplication = True
            meta, folder = transfer.post_transfer(program, app.activeDocument, Path(config["data"]) / "fusion-inbox", options)
            try:
                result = subprocess.run([str(helper), "--data", config["data"], "--id", meta["id"]],
                                        capture_output=True, timeout=25, creationflags=subprocess.CREATE_NO_WINDOW)
                message = (result.stdout + result.stderr).decode("utf-8", errors="replace").strip()
                if result.returncode:
                    raise RuntimeError(message or "Transfer notification failed")
                ui().messageBox(message, "Sent to ContourCNC · " + program.name)
            except Exception as e:
                fail(str(e) + "\n\nThe posted G-code is saved at:\n" + str(folder) +
                     "\nOpen ContourCNC → File → From Fusion to load this transfer. Do not repost just to retry opening it.")
        except Exception as e:
            fail(e)


class Destroyed(adsk.core.CommandEventHandler):
    def __init__(self, key):
        super().__init__()
        self.key = key

    def notify(self, args):
        live_commands.pop(self.key, None)


class Created(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            app = adsk.core.Application.get()
            cam = adsk.cam.CAM.cast(app.activeDocument.products.itemByProductType("CAMProductType")) if app.activeDocument else None
            programs = transfer.items(cam.ncPrograms) if cam else []
            if not programs:
                raise ValueError("Create an NC Program in Manufacture first, choose your usual post, and generate its toolpaths. Then use Send to ContourCNC.")
            command = args.command
            command.okButtonText = "Post and send"
            dropdown = command.commandInputs.addDropDownCommandInput("ncProgram", "NC program", adsk.core.DropDownStyles.TextListDropDownStyle)
            chosen = next((i for i, p in enumerate(programs) if p.isSelected), 0)
            for i, p in enumerate(programs):
                dropdown.listItems.add(p.name, i == chosen)
            command.commandInputs.addTextBoxCommandInput("sendInfo", "", "Uses the selected NC program’s existing post and operations. A permanent G-code copy, stock and tool details are saved on this PC. ContourCNC opens it when idle with motion disabled; otherwise it waits in File → From Fusion. Nothing starts automatically.", 5, True)
            handler = Execute(programs, app.activeDocument)
            destroyed = Destroyed(id(command))
            command.execute.add(handler)
            command.destroy.add(destroyed)
            live_commands[id(command)] = (handler, destroyed)
        except Exception as e:
            fail(e)


def run(context):
    try:
        interface = ui()
        definition = interface.commandDefinitions.itemById(COMMAND)
        if not definition:
            definition = interface.commandDefinitions.addButtonDefinition(COMMAND, "Send to ContourCNC", "Post the selected NC program and open its G-code in ContourCNC. No automatic motion.")
        handler = Created()
        definition.commandCreated.add(handler)
        handlers.append(handler)
        workspace = interface.workspaces.itemById("CAMEnvironment")
        if not workspace:
            raise ValueError("Fusion Manufacture workspace was not found.")
        panel = workspace.toolbarPanels.itemById("CAMActionPanel")
        if not panel:
            panel = workspace.toolbarPanels.itemById(PANEL) or workspace.toolbarPanels.add(PANEL, "ContourCNC")
        control = panel.controls.itemById(COMMAND) or panel.controls.addCommand(definition)
        control.isPromoted = True
        controls.append(control)
    except Exception as e:
        fail(e)


def stop(context):
    for control in controls:
        if control.isValid:
            control.deleteMe()
    controls.clear()
    definition = ui().commandDefinitions.itemById(COMMAND)
    if definition:
        definition.deleteMe()
    workspace = ui().workspaces.itemById("CAMEnvironment")
    panel = workspace.toolbarPanels.itemById(PANEL) if workspace else None
    if panel:
        panel.deleteMe()
    handlers.clear()
    live_commands.clear()
