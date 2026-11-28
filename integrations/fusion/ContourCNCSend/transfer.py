"""Fusion-independent transfer logic. Only post output parameters are temporarily changed.

Lengths from CAM ParameterValue are centimeters regardless of document units.
Setup stock parameters and WCS are captured separately; they are not machine offsets.
"""
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import uuid

MAX_GCODE = 32 * 1024 * 1024


def items(collection):
    if isinstance(collection, (list, tuple)):
        return collection
    # NCProgram.operations is an iterable SWIG OperationBaseVector in current
    # Fusion, whereas NCPrograms/allOperations expose count + item().
    if hasattr(collection, "__iter__"):
        return list(collection)
    return [collection.item(i) for i in range(collection.count)]


def parameter(obj, name):
    p = obj.parameters.itemByName(name)
    if p is None:
        raise ValueError("Fusion does not expose the required setting: " + name)
    return p


def operations(program):
    result, seen = [], set()
    for selected in items(program.operations):
        leaves = items(selected.allOperations) if hasattr(selected, "allOperations") else [selected]
        for op in leaves:
            if getattr(op, "isSuppressed", False):
                continue
            key = str(op.operationId)
            if key in seen:
                continue
            seen.add(key)
            if not getattr(op, "hasToolpath", False) or not getattr(op, "isToolpathValid", False):
                raise ValueError("Generate a valid toolpath in Fusion first: " + op.name)
            result.append(op)
    if not result:
        raise ValueError("The NC program contains no valid enabled milling operations.")
    return result


def number(obj, name, scale=1):
    value = float(parameter(obj, name).value.value) * scale
    if not math.isfinite(value):
        raise ValueError("Invalid numeric parameter: " + name)
    return value


def setup_metadata(setup):
    modes = ["fixed box", "relative box", "fixed cylinder", "relative cylinder", "fixed tube",
             "relative tube", "solid model", "previous setup"]
    mode = int(setup.stockMode)
    out = {"name": setup.name, "stock_mode": mode,
           "stock_summary": modes[mode] if 0 <= mode < len(modes) else "other stock",
           "units": "mm", "warnings": []}
    try:
        lo = [number(setup, "stock" + axis + "Low", 10) for axis in "XYZ"]
        hi = [number(setup, "stock" + axis + "High", 10) for axis in "XYZ"]
        if any(b < a for a, b in zip(lo, hi)):
            raise ValueError("Inverted stock bounds")
        size = [b-a for a, b in zip(lo, hi)]
        out.update(stock_parameter_bounds_mm={"min": lo, "max": hi}, dimensions_mm=size)
        out["stock_summary"] += (" · " if mode in (0, 1) else " · bounds ") + " × ".join(format(v, ".3f").rstrip("0").rstrip(".") for v in size) + " mm"
    except Exception as e:
        out["warnings"].append("Stock bounds unavailable: " + str(e))
    try:
        matrix = list(setup.workCoordinateSystem.asArray())
        if len(matrix) != 16 or not all(math.isfinite(v) for v in matrix):
            raise ValueError("Invalid WCS matrix")
        # Preserve verbatim. Unlike CAM length ParameterValues, this matrix's
        # translation is not assumed to be cm (2706.1.17 fixture returned mm).
        out["fusion_wcs_matrix_raw"] = matrix
        out["wcs_matrix_units"] = "API-native; validate before geometric use"
    except Exception as e:
        out["warnings"].append("WCS matrix unavailable: " + str(e))
    out["geometry_kind"] = "box_parameters" if mode in (0, 1) else "bounds_only_not_stock_shape"
    out["placement_note"] = "Fusion setup metadata, not physical machine placement. Validate stock parameter frame against posted WCS before rendering."
    return out


def metadata(program, document, ops):
    setups, seen, tools = [], set(), {}
    for op in ops:
        setup = op.parentSetup
        sid = str(setup.operationId)
        if sid not in seen:
            seen.add(sid)
            setups.append(setup_metadata(setup))
        tool = {"operation": op.name}
        for key, scale in (("tool_number", 1), ("tool_diameter", 10), ("tool_cornerRadius", 10),
                           ("tool_fluteLength", 10), ("tool_shaftDiameter", 10)):
            try:
                tool[key + ("_mm" if scale == 10 else "")] = number(op, key, scale)
            except Exception:
                pass
        try:
            tool["type"] = str(parameter(op, "tool_type").value.value)
        except Exception:
            pass
        tools[str(op.operationId)] = tool
    post = program.postConfiguration
    if not post:
        raise ValueError("Choose a post processor in the NC program before sending.")
    return {"document": document.name, "program": program.name,
            "post": str(getattr(post, "description", "") or getattr(post, "vendor", "") or "Configured Fusion post"),
            "created": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
            "setups": setups, "tools": list(tools.values()),
            "stock_preview": "metadata_only", "nc_program_id": str(program.operationId)}


def post_transfer(program, document, inbox, options):
    """Post, restore all changed expressions, then atomically publish a manifest.

    options must use PostProcessExecutionBehavior_Fail. No generation, coordinate,
    post-property, tool, spindle, or operation-selection settings are modified.
    """
    ops = operations(program)
    meta = metadata(program, document, ops)
    filename = str(parameter(program, "nc_program_filename").value.value)
    extension_parameter = program.parameters.itemByName("nc_program_nc_extension")
    extension = str(extension_parameter.value.value if extension_parameter else "").lstrip(".")
    extension = extension or program.postConfiguration.extension.lstrip(".")
    if not filename or re.search(r'[<>:"/\\|?*\x00-\x1f]', filename) or filename in (".", ".."):
        raise ValueError("Set a simple output filename in the Fusion NC program first.")
    if not re.fullmatch(r"[A-Za-z0-9]{1,12}", extension):
        raise ValueError("Set the output extension in the Fusion NC program first.")
    job_id = uuid.uuid4().hex
    folder = Path(inbox) / job_id
    folder.mkdir(parents=True, exist_ok=False)
    saved, restore_errors = [], []
    try:
        changes = [("nc_program_output_folder", folder.as_posix()),
                   ("nc_program_openInEditor", False), ("nc_program_postToFusionTeam", False)]
        try:
            for name, value in changes:
                p = parameter(program, name)
                saved.append((p, p.expression))
                p.value.value = value
            if not program.postProcess(options):
                raise ValueError("Fusion post processing failed. Nothing was sent.")
        finally:
            for p, expression in reversed(saved):
                try:
                    p.expression = expression
                except Exception as e:
                    restore_errors.append(str(e))
            if restore_errors:
                raise ValueError("Could not restore NC output settings. Review them in Fusion. Nothing was sent: " + "; ".join(restore_errors))
        expected = folder / (filename + "." + extension)
        # One output file only: do not silently drop subprograms or secondary outputs.
        files = list(folder.iterdir())
        if files != [expected] or not expected.is_file() or expected.is_symlink():
            raise ValueError("This post did not produce one expected NC file. Use standard posting for multi-file posts.")
        if not 0 < expected.stat().st_size <= MAX_GCODE:
            raise ValueError("Posted G-code is empty or exceeds 32 MiB.")
        # Flush the posted output before acknowledging a durable local transfer.
        with expected.open("r+b") as output:
            digest = hashlib.sha256(output.read()).hexdigest()
            output.flush()
            os.fsync(output.fileno())
        meta.update(schema=1, id=job_id, file=expected.name, sha256=digest)
        payload = json.dumps(meta, ensure_ascii=False, allow_nan=False, indent=2).encode("utf-8")
        if len(payload) > 65536:
            raise ValueError("Setup metadata exceeds the transfer limit. Send a smaller NC program.")
        temp = folder / "manifest.tmp"
        with temp.open("wb") as output:
            output.write(payload)
            output.flush()
            os.fsync(output.fileno())
        temp.replace(folder / "manifest.json")
        return meta, folder
    except Exception:
        # Only this call's newly-created unpublished folder, never operator NC output.
        if not (folder / "manifest.json").exists():
            shutil.rmtree(folder)
        raise
