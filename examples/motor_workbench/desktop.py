"""Native window controller. Keep heavy solver work out of the SDL event loop."""
from copy import deepcopy
import csv
from importlib.machinery import PathFinder
import importlib.util
import io
import json
import multiprocessing
import os
from pathlib import Path
import shutil
from types import SimpleNamespace
import subprocess
import sys
import tempfile
import time

import numpy as np

from .cad import EXTENSIONS, Preview, placed_wires, section, solids, wire_key
from . import wires
from .magnetic import COIL, DomainMesh
from .guidance import SectionDraft, describe, pole_help, pole_table, profile
from .sections import SECTIONS, fillet_limit, section_shape
from .materials import PRESETS, KEYS, identify, material
from .design import DEFAULT, FIELDS, EXAMPLES, design, field_value, winding_geometry
from .performance import analyze
from .scene import Scene
from .thermal import mesher


def pick_motor_folder(initial):
    """Return a path, an empty string on cancel, or None for the Rayrai browser."""
    title = "Open motor folder"
    if sys.platform.startswith("linux") and shutil.which("zenity"):
        command = ["zenity", "--file-selection", "--directory", "--title", title,
                   "--filename", str(initial) + os.sep]
    elif sys.platform.startswith("linux") and shutil.which("kdialog"):
        command = ["kdialog", "--title", title, "--getexistingdirectory", str(initial)]
    else:
        try:
            import tkinter
            from tkinter import filedialog
        except ImportError:
            return None
        try:
            root = tkinter.Tk()
            try:
                root.withdraw()
                return filedialog.askdirectory(parent=root, title=title, initialdir=str(initial),
                                               mustexist=True) or ""
            finally:
                root.destroy()
        except tkinter.TclError:
            return None
    try:
        result = subprocess.run(command, capture_output=True)
    except OSError:
        return None
    if result.returncode == 0:
        return os.fsdecode(result.stdout).rstrip("\r\n")
    if result.returncode == 1 and not result.stderr.strip():
        return ""
    return None


def sheet_point(result, thickness):
    thickness = field_value("lamination", thickness)
    iron = result["ironLoss"]
    if not iron["laminated"]:
        raise ValueError("Use laminated steel to sweep sheet thickness.")
    eddy = iron["eddy"] * (thickness / iron["thickness"])**2
    total = iron["hysteresis"] + eddy
    power = result["input"] - result["losses"]["steel"] + total
    efficiency = 100 * result["shaft"] / power if result["shaft"] > 0 and power > 0 else 0.
    return [thickness, total, eddy, iron["hysteresis"], efficiency]


def _worker(pipe, project, heat, sweep, path, volume=None, report_progress=False):
    def cancelled():
        return pipe.poll()

    def progress(label, fraction):
        pipe.send(("progress", (label, fraction)))

    try:
        if path is not None:
            preview = Preview(path, project)
            if not cancelled():
                pipe.send(("preview", preview))
        elif sweep:
            key, values = sweep
            fixed = analyze(project, False, cancelled) if key == "lamination" else None
            for value in values:
                if cancelled():
                    return
                if fixed is not None:
                    pipe.send(("point", sheet_point(fixed, value)))
                    continue
                point = analyze(dict(project, **{key: value}), False, cancelled)
                pipe.send(("point", [value, point["torque"], point["shaft"],
                                     point["efficiency"], point["volts"]]))
            pipe.send(("done", None))
        else:
            result = analyze(project, heat, cancelled, volume, progress if report_progress else None)
            if not cancelled():
                if report_progress:
                    pipe.send(("progress", ("Loading results", .99)))
                pipe.send(("solution", result))
    except Exception as error:
        if not cancelled():
            pipe.send(("error", str(error)))
    finally:
        pipe.close()


def properties(r):
    c = r.get("constants", {})
    if not c:
        return []
    if "waveform" not in r:
        return [("Kt", c["kt"], "N·m/A"), ("Km", c["km"], "N·m/√W"),
                ("Ke", c["ke"], "V·s/rad"), ("Kv", c["kv"], "rpm/V"),
                ("Electrical L/R", c["tau"] * 1000, "ms")]
    rows = [("Kt · phase peak", c["kt"], "N·m/A"), ("Kt · phase RMS", c["ktRms"], "N·m/A"),
            ("Km · hot winding", c["km"], "N·m/√W"), ("Km · R at 20 °C", c["km20"], "N·m/√W"),
            ("Ke · line RMS", c["ke"], "V·s/rad"),
            ("Ke · line RMS", c["keKrpm"], "V/krpm"), ("Ke · line peak", c["kePeak"], "V·s/rad"),
            ("Ke · phase RMS", c["kePhase"], "V·s/rad")]
    if "ktQOnly" in c:
        q_rows = [("Kt · Iq only", c["ktQOnly"], "N·m/A"),
                  ("Mean Iq", c["iqMean"], "A"), ("Mean Id", c["idMean"], "A")]
        if "ktQ" in c:
            q_rows.insert(0, ("Kt · torque / Iq", c["ktQ"], "N·m/A"))
        rows[2:2] = q_rows
    if "kv" in c:
        rows.append(("Kv · line peak", c["kv"], "rpm/V"))
    if "inductance" in c:
        rows.extend([("Effective phase L", c["inductance"] * 1000, "mH"),
                     ("Electrical L/R", c["tau"] * 1000, "ms")])
    if "terminalR20" in c:
        rows.append(("Terminal R at 20 °C", c["terminalR20"] * 1000, "mΩ"))
    return rows + [("Phase R at 20 °C", c["resistance20"] * 1000, "mΩ"),
                   ("Phase RMS", c["phaseRms"], "A"), ("Peak density", c["currentDensity"], "A/mm²"),
                   ("Electrical frequency", c["frequency"], "Hz")]


def table_data(r):
    yield dict(rpm=r["speed"], **r["curve"])
    if "waveform" in r:
        yield r["waveform"]
        iron = r["ironLoss"]
        yield dict(stator_iron_W=[iron["total"]], hysteresis_W=[iron["hysteresis"]],
                   eddy_W=[iron["eddy"]], specific_W_kg=[iron["specific"]],
                   active_steel_kg=[iron["activeMass"]], electrical_Hz=[iron["frequency"]],
                   sheet_mm=[iron.get("thickness", "")])
        if "curve" in iron:
            yield iron["curve"]
        if "magnetic3D" in r:
            yield r["magnetic3D"]["profile"]
    if "constants" in r:
        yield {label + " (" + unit + ")": [value] for label, value, unit in properties(r)}
    for key, labels in [("thermal", "seconds slot_C steel_C peak_C"),
                        ("startup", "seconds rpm equivalent_A torque_Nm")]:
        if key in r:
            yield dict(zip(labels.split(), zip(*r[key]["history"])))


def charts(r):
    plots = {}

    def add(title, unit, x_label, x, series, cursor=False):
        columns = [[float(v) if v is not None else float("nan") for v in values]
                   for values in [x, *series.values()]]
        plots[title] = (unit, x_label, list(series), columns, cursor)

    if "waveform" in r:
        w = r["waveform"]
        add("Torque", "N·m", "Electrical angle (deg)", w["degrees"],
            {"Loaded": w["torque"], "Cogging": w["cogging"]}, True)
        for label, prefix, unit in [("Phase current", "current", "A"), ("Back EMF", "emf", "V"),
                                    ("Flux linkage", "link", "mWb")]:
            add(label, unit, "Electrical angle (deg)", w["degrees"],
                {phase: w[prefix + phase] for phase in "ABC"}, True)
        if "currentQ" in w:
            add("Rotor currents", "A", "Electrical angle (deg)", w["degrees"],
                {"Id": w["currentD"], "Iq": w["currentQ"]}, True)
            add("Q-axis torque", "N·m", "Electrical angle (deg)", w["degrees"],
                {"Drive": w["torque"] - w["cogging"], "Iq only": w["torqueQOnly"]}, True)
        add("EMF spectrum", "V", "Harmonic order", range(len(r["harmonics"])),
            {"Peak": r["harmonics"]})
        if "curve" in r["ironLoss"]:
            curve = r["ironLoss"]["curve"]
            add("Iron loss vs sheet", "W", "Sheet thickness (mm)", curve["sheet_mm"],
                {"Total": curve["total_W"], "Eddy": curve["eddy_W"], "Hysteresis": curve["hysteresis_W"]})
        add("Steel above knee", "%", "Electrical angle (deg)", w["degrees"],
            {"Stator": w["statorAboveKneePct"], "Rotor": w["rotorAboveKneePct"]}, True)
        add("Steel flux density", "T", "Electrical angle (deg)", w["degrees"],
            {"Stator": w["statorPeakT"], "Rotor": w["rotorPeakT"],
             "Knee": np.full(len(w["degrees"]), r["saturation"]["knee"])}, True)
        if "magnetic3D" in r:
            z = r["magnetic3D"]["profile"]
            add("3D air gap", "T", "Axial position (mm)", z["z_mm"],
                {"Radial RMS": z["radial_T"], "Axial RMS": z["axial_T"]})
        plots["Air gap"] = None
    if "thermal" in r:
        seconds, coil, steel, peak = zip(*r["thermal"]["history"])
        add("Temperature", "°C", "Time (s)", seconds, {"Slot": coil, "Steel": steel, "Peak": peak})
    for label, key, unit in [("Torque vs speed", "torque", "N·m"), ("Shaft power", "shaft", "W"),
                             ("Efficiency", "efficiency", "%"), ("Current vs speed", "amps", "A")]:
        add(label, unit, "Speed (rpm)", r["speed"], {label: r["curve"][key]})
    if "startup" in r:
        t, speed, amps, torque = zip(*r["startup"]["history"])
        for key, unit, values in [("Speed", "rpm", speed), ("Current", "A", amps), ("Torque", "N·m", torque)]:
            add("Start · " + key, unit, "Time (s)", t, {"Averaged DC drive": values})
    return plots


def interactive(project):
    if project.get("kind") in ("dc", "induction"):
        return project
    if project.get("nonlinear"):
        return {"samples": 72} | project
    # Keep the dense boundary reduction within budget for large pole counts.
    level = 2 if max(project.get("slots", 12), project.get("poles", 14)) <= 36 else 1
    return {"mesh": level, "samples": 180} | project


class Session:
    orthographic = True
    ruler_mm = 0.
    ruler_degrees = -1.
    preview = None
    layers = wires.LAYERS
    packing = wires.PACKING
    wire_shapes = wires.SHAPES
    _wire_key = None

    def calculated_terminal(self):
        """Line-to-line milliohms using the wire geometry at the comparison temperature."""
        try:
            if self.preview:
                d = SimpleNamespace(**self.preview.inputs)
                d.cad = self.preview.data
                d.slots = len(self.preview.wire_slots)
                d.coil_radius, d.coil_area = self.preview.winding_dimensions()
            elif self.project["cad"]:
                d = SimpleNamespace(**self.project)
                data = self.result.get("cad")
                if (not data or d.cad["digest"] != data["digest"]
                        or any(self.project[k] != self.solved[k] for k in ("depth", "radius"))
                        or (data["midplanes"][0] and d.stack != self.solved["stack"])):
                    return None
                d.coil_radius, d.coil_area = data["coilRadius"], data["coilArea"]
            else:
                d = design(self.project)
            if d.cad is not None and (d.slots % 3 or d.slots < 3 or d.span * 2 > d.slots or d.coil_area <= 0):
                return None
            resistance = winding_geometry(d)[3]
            temperature = d.terminalTemp if d.terminalR else 20.
            return 2000 * resistance * (1 + .01 * d.alpha * (temperature - 20))
        except (ValueError, ArithmeticError):
            return None

    def wire_preview(self):
        preview = self.preview
        p = preview.inputs if preview else self.project
        key = (self.revision, preview.data["digest"] if preview else "",
               tuple(preview.center) if preview else (),
               tuple(preview.data["roles"]) if preview else (), p.copy())
        if self._wire_key != key:
            self._wire_key = key
            try:
                if preview:
                    edges = preview.slot_edges
                elif p["cad"] is not None:
                    data = self.result.get("cad")
                    if data is None or data["digest"] != p["cad"]["digest"]:
                        raise ValueError("Solve the imported section to show its winding.")
                    if (any(p[k] != self.solved[k] for k in ("depth", "radius")) or
                            (data["midplanes"][0] != 0 and p["stack"] != self.solved["stack"])):
                        raise ValueError("Solve or open Live preview and solids to see the resized slot.")
                    edges = next((section(t) for t, role in zip(solids(data), data["roles"])
                                  if role == 3), None)
                else:
                    mesh = DomainMesh(design(p), False)
                    group = (mesh.groups == 0) & (mesh.material == COIL)
                    edges = wires.outline(mesh.xy[mesh.tri[group]] * 1000)
                if edges is None:
                    raise ValueError("Assign the slot windings to preview wires.")
                local, origin, _ = wires.coordinates(edges)
                d = SimpleNamespace(**p)
                points = wires.pack(d, local)
                label = f"{len(points)} wires per slot   /   {wires.area(d):.3f} mm² per turn"
                if not preview and p["cad"] is None:
                    profile = wires.tooth_profile(d, points, origin)
                    if profile is not None:
                        label += f"\nTooth face {d.wireHeight:g} mm · bend thickness {d.wireWidth:g} mm"
                        if d.wireWidth > d.wireHeight:
                            label += "\nShort face against tooth. Check bend radius."
                        else:
                            label += f"\nInside radius {(-profile[:, :, 1].max()):.2f} mm · semicircular ends"
                self._wire_view = (local.reshape(-1, 4).tolist(), points.tolist(), label)
            except (ValueError, ArithmeticError) as error:
                self._wire_view = ([], [], str(error))
        return self._wire_view

    materials = {key: list(options) for key, options in PRESETS.items()}
    properties = KEYS | {"iron": "mu knee ironK ironDensity"}
    identify = staticmethod(identify)
    describe = staticmethod(describe)
    pole_table = staticmethod(pole_table)
    pole_help = staticmethod(pole_help)
    sections = list(SECTIONS)
    section_tips = [v["tip"]/100 for v in SECTIONS.values()]

    @staticmethod
    def pole_display(project):
        rows, reasons, recommended = pole_table(project)
        # One contiguous transfer to Rayrai. A missing winding factor becomes NaN.
        return dict(rows=np.asarray(rows, dtype=np.float32).reshape(-1, 8),
                    reasons=list(reasons), recommended=recommended)

    def section_base(self):
        if self.project["cad"] is not None or self.project["kind"] in ("dc", "induction"):
            return DEFAULT | interactive(next(iter(EXAMPLES.values()))) | {"duty": []}
        return self.project

    def section_thumbnails(self):
        base = DEFAULT | {"outer": True}
        return [profile(base | section_shape(name, base)) for name in SECTIONS]

    def section_draft(self):
        return SectionDraft(self.section_base())

    def apply_section(self, project, solve):
        self.project = project
        self.sweep.clear()
        self.message = ""
        if solve:
            self.start()

    def sweep_limits(self, key):
        value = self.project[key]
        _, _, default, low, high = FIELDS[key]
        if key == "rotorStack":
            value = value or self.project["stack"]
            low = FIELDS["stack"][3]
        start, stop = sorted((value * .7, value * 1.2)) if value else (-15., 15.)
        if type(default) is int:
            start, stop = np.floor(start), np.ceil(stop)
        return max(low, start), min(high, stop)

    def sweep_inputs(self):
        ignored = {self.sweep_key}
        if self.project["section"] and self.sweep_key == "depth":
            ignored.add("fillet")
        return {k: v for k, v in self.project.items() if k not in ignored}

    def edited(self):
        self.message = ""
        if not self.preview and self.project["cad"] and "cad" in self.result:
            data = self.result["cad"]
            if wire_key(self.project) == wire_key(self.solved):
                self.scene.assembly = data
            elif any(self.project[k] != self.solved[k] for k in ("radius", "depth", "stack")):
                self.scene.assembly = data
                self.message = "Open Live preview and solids to update wires on the resized core."
            else:
                assembly = data.copy()
                assembly.pop("wires", None)
                if self.project["round_wire"]:
                    try:
                        assembly["wires"] = placed_wires(data, self.project)
                    except ValueError as error:
                        assembly["wires"] = None
                        self.message = str(error)
                self.scene.assembly = assembly
        if self.sweep and self.sweep_inputs() != self.sweep_base:
            self.sweep.clear()

    def resize_section(self, slots_changed=False):
        p = self.project
        if p["section"]:
            p.update(section_shape(p["section"], p))
        elif slots_changed:
            limit = fillet_limit(p["radius"], p["depth"], p["outer"], p["slots"],
                                 p["floor"] or p["width"])
            if p["fillet"] > limit:
                p["fillet"] = limit
                self.message = f"Root fillet reduced to {limit:.4g} mm. Solve to update the view."

    def apply_material(self, key, name):
        target = self.preview.inputs if self.preview else self.project
        target.update(material(key, name))

    def browse(self, path=""):
        try:
            home = Path.home()
            downloads = home / "Downloads"
            folder = Path(path).expanduser() if path else downloads if downloads.is_dir() else home
            folder = folder.resolve()
            directories, assemblies = [], []
            for p in folder.iterdir():
                if p.name.startswith("."):
                    continue
                if p.is_dir():
                    directories.append(p.name)
                elif p.suffix.lower() in EXTENSIONS and p.is_file():
                    assemblies.append(p.name)
            self.message = ""
            return (str(folder), str(folder.parent), sorted(directories, key=str.casefold),
                    sorted(assemblies, key=str.casefold))
        except (OSError, RuntimeError, ValueError) as error:
            self.message = str(error)
            return None

    def import_cad(self, path):
        self.start(path=path)

    @staticmethod
    def folder_guide():
        from .drawing import folder_guide
        return folder_guide()

    def choose_folder(self):
        downloads = Path.home() / "Downloads"
        path = pick_motor_folder(downloads if downloads.is_dir() else Path.home())
        if path:
            self.import_cad(path)
        return path is not None

    def core_dimensions(self):
        if self.preview:
            sizing = self.preview.sizing
            return sizing.original, sizing.overlap(self.preview.inputs)
        p = self.project
        data = self.result.get("cad")
        if data and p["cad"] and data["digest"] == p["cad"]["digest"]:
            rotor = p["rotorStack"] or p["stack"]
            a, b = data["midplanes"]
            length = min(p["stack"], rotor, .5*(p["stack"] + rotor) - abs(b-a))
            return data["original"], max(0., length)
        return {}, min(p["stack"], p["rotorStack"] or p["stack"])

    def resize_core(self, key, value):
        if self.preview:
            try:
                self.preview.resize(key, value)
                self.message = ""
                return True
            except ValueError as error:
                self.message = str(error)
                return False
        if key:
            self.project[key] = value
            if self.project["cad"] is None:
                self.resize_section()
        else:
            self.project.update(self.core_dimensions()[0])
        self.edited()
        return True

    def solve_cad(self):
        try:
            self.project = self.preview.project()
            self.sweep.clear()
            self.start()
        except (ValueError, OSError) as error:
            self.message = str(error)

    def discard_cad(self):
        self.project = self.preview.previous
        self.preview = None
        self.message = ""

    def __init__(self, project, heat):
        self.examples = list(EXAMPLES)
        self.fields = FIELDS
        self.project = vars(design(project))
        self.heat = heat
        self.revision = 0
        self.process = None
        self.progress = None
        self.cancelling = False
        self.message = ""
        self.sweep = []
        self.sweep_key = ""
        self.started = time.monotonic()
        self.accept(analyze(self.project, heat))

    def title(self):
        if self.solved["cad"]:
            return Path(self.solved["cad"]["path"]).name
        if self.solved["section_source"]:
            return self.solved["section_source"] + " · Custom"
        if self.solved["section"]:
            return self.solved["section"]
        if self.solved["template"]:
            return self.solved["template"]
        for name, t in EXAMPLES.items():
            if t["kind"] != self.solved["kind"]:
                continue
            if t["kind"] != "surface" or (t.get("drive", "sine") == self.solved["drive"] and
                                          (self.solved["drive"] == "sine" or
                                           t.get("outer", False) == self.solved["outer"])):
                return name
        return self.solved["kind"]

    def accept(self, result):
        self.preview = None
        if "cad" in result:
            self.project["outer"] = result["outer"]
            self.project["rotorStack"] = result["rotorStack"]
            source = result["cad"]["original"]
            if "radius" in source and not self.project["cad"].get("radial"):
                self.project.update({k: source[k] for k in ("radius", "gap", "depth", "height", "yoke", "back")})
                self.project["cad"] = dict(self.project["cad"], radial=True)
        self.solved = dict(self.project, duty=[row.copy() for row in self.project["duty"]])
        self.result = result
        self.constants = properties(result)
        self.scene = Scene(self.solved, result) if "frames" in result else None
        self.plots = charts(result)
        self.elapsed = time.monotonic() - self.started
        self.revision += 1
        self.message = ""

    def winding_label(self, angle):
        outgoing, returning = self.result["labels"]
        offset = self.result.get("cad", {}).get("slotAngle", 0.)
        slot = round((angle - offset) * len(outgoing) / (2 * np.pi)) % len(outgoing)
        return f"Slot {slot + 1}   {outgoing[slot]} / {returning[slot]}"

    def plot(self, name, frame):
        if name == "Air gap":
            gap = self.result["frames"][frame]["gap"]
            return "T", "Mechanical angle (deg)", ["Radial flux"], [
                np.linspace(0, 360, len(gap), endpoint=False).tolist(), gap.tolist()], False
        return self.plots[name]

    def start(self, sweep=None, path=None, opening=None):
        if self.process:
            return
        try:
            self.opening = opening
            if path is None and opening is None:
                self.edited()
                self.project = vars(design(self.project))
            if sweep:
                self.sweep_key = sweep[0]
                self.sweep_base = deepcopy(self.sweep_inputs())
                self.sweep.clear()
            self.started = time.monotonic()
            self.progress = None if path is not None or sweep else 0.
            self.launch(opening or self.project, sweep, path)
            self.message = "Reading solids" if path is not None else "Running sweep" if sweep else "Starting solver"
        except (ValueError, OSError, RuntimeError) as error:
            self.progress = None
            self.message = str(error)

    def launch(self, project, sweep, path):
        ctx = multiprocessing.get_context("spawn")
        self.pipe, sender = ctx.Pipe()
        job = ctx.Process(target=_worker, args=(sender, project, self.heat, sweep, path),
                          kwargs={"report_progress": True})
        job.start()
        sender.close()
        self.process = job

    def poll(self):
        if not self.process:
            return
        try:
            while self.pipe.poll():
                event, payload = self.pipe.recv()
                if not self.cancelling and self.receive(event, payload):
                    self.close()
                    return
        except (EOFError, ConnectionError):
            self.message = ("Cancelled" if self.cancelling else
                            "Solver process stopped before returning a solution.")
            self.close()

    def receive(self, event, payload):
        if event == "progress":
            self.message, self.progress = payload
            return False
        if event == "point":
            self.sweep.append(payload)
            return False
        self.progress = None
        if event == "preview":
            self.preview = payload
            self.message = ""
        elif event == "solution":
            if self.opening is not None:
                self.project = self.opening
                self.sweep.clear()
            self.accept(payload)
        else:
            self.message = payload if event == "error" else "Sweep complete"
        return True

    def cancel(self):
        if self.process and not self.cancelling:
            self.cancelling = True
            self.message = "Cancelling..."
            try:
                self.pipe.send("cancel")
            except OSError:
                pass

    def close(self, cancel=False):
        if self.process:
            if cancel:
                self.cancel()
            self.pipe.close()
            self.process.join()
            self.process.close()
            self.process = None
            self.progress = None
            self.cancelling = False

    def select(self, index):
        self.project = DEFAULT | interactive(EXAMPLES[self.examples[index]])
        self.project["duty"] = []
        self.sweep.clear()
        self.start()

    def file(self, action, path, replace=False):
        try:
            target = Path(path).expanduser()
            if action == "Open":
                if target.is_dir() or target.suffix.lower() in EXTENSIONS:
                    self.import_cad(target)
                    return
                data = json.loads(target.read_text(encoding="utf-8"))
                self.start(opening=vars(design(data)))
                return True
            if action == "Actuator" and not self.result["xml"]:
                raise ValueError("No eligible actuator at this operating point.")
            with io.StringIO(newline="") as output:
                if action == "Project":
                    json.dump(vars(design(self.project)), output, indent=2)
                elif action == "Actuator":
                    output.write(self.result["xml"])
                elif action == "Solution":
                    json.dump(dict(project=self.solved, result=self.result), output,
                              default=lambda x: x.tolist(), allow_nan=False)
                elif action == "Sweep":
                    if not self.sweep or self.sweep_inputs() != self.sweep_base:
                        raise ValueError("Run a sweep for the current design before exporting.")
                    writer = csv.writer(output)
                    if self.sweep_key == "lamination":
                        writer.writerow(["sheet_mm", "stator_iron_W", "eddy_W", "hysteresis_W", "efficiency_pct"])
                    else:
                        writer.writerow([self.sweep_key, "torque_Nm", "shaft_W", "efficiency_pct", "volts"])
                    writer.writerows(self.sweep)
                else:
                    writer = csv.writer(output)
                    for table in table_data(self.result):
                        writer.writerow(table)
                        writer.writerows(zip(*table.values()))
                        writer.writerow([])
                contents = output.getvalue()
            if replace:
                with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as temp:
                    tmp_path = Path(temp.name)
                try:
                    tmp_path.write_bytes(contents.encode("utf-8"))
                    tmp_path.replace(target)
                finally:
                    tmp_path.unlink(missing_ok=True)
            else:
                with target.open("xb") as stream:
                    stream.write(contents.encode("utf-8"))
            self.message = f"Saved {target.name}"
        except (OSError, ValueError, TypeError, RuntimeError) as error:
            self.message = str(error)


def native_module():
    source = Path(__file__).resolve().parent / "native"
    sdk = Path(os.environ.get("RAISIM_SDK", source.parents[2])).resolve()
    import hashlib
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    identity = f"{source}|{sdk}|{sys.executable}".encode()
    checkout = hashlib.sha256(identity).hexdigest()[:16]
    build = Path(os.environ.get("RAISIM_MOTOR_BUILD",
                                cache / "raisim" / "motor" / sys.implementation.cache_tag / checkout)).resolve()
    if not (sdk / "rayrai").is_dir():
        raise ValueError("Set RAISIM_SDK to the raisim2Lib checkout with the native Rayrai SDK.")
    flags = ["-DCMAKE_CXX_COMPILER=clang++-20"] if sys.platform.startswith("linux") else []
    if not os.environ.get("RAISIM_MOTOR_BUILD"):
        subprocess.run(["cmake", "-S", str(source), "-B", str(build), "-DCMAKE_BUILD_TYPE=Release",
                        f"-DPython_EXECUTABLE={sys.executable}", f"-DRAISIM_SDK={sdk}", *flags],
                       check=True)
        subprocess.run(["cmake", "--build", str(build), "--config", "Release", "-j12"], check=True)
    dll_handles = []
    if os.name == "nt":
        for component in ("raisim", "rayrai"):
            for directory in ("bin", "lib"):
                folder = sdk / component / directory
                if folder.is_dir():
                    dll_handles.append(os.add_dll_directory(str(folder)))
    name = "rayrai_motor_workbench"
    spec = PathFinder.find_spec(name, [str(build)])
    if not spec:
        raise ValueError(f"No native Rayrai workbench module for this Python in {build}.")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module._dll_handles = dll_handles
    return module, str(sdk / "rsc" / "fonts" / "roboto" / "Roboto-Medium.ttf")


def run(project, heat, view, frames, capture):
    module, font = native_module()
    if heat:
        try:
            mesher()
        except ValueError:
            if view == "thermal":
                raise
            heat = False
            print("3D heat study disabled. Set RAISIM_FEM_MESHER to enable it.", file=sys.stderr)
    cad = isinstance(project, Path)
    if cad and view != "assembly":
        raise ValueError("Assign CAD solids and save the solved project before opening this view.")
    session = Session(interactive(next(iter(EXAMPLES.values()))) if cad else project, heat)
    if cad:
        session.preview = Preview(project, session.project)
    try:
        module.run(session, font, view, frames, capture)
    finally:
        session.close(True)
