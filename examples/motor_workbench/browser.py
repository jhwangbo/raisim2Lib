"""Local browser transport for the same controller, solve jobs and Rayrai panels."""
import json
import pickle
from pathlib import Path, PurePosixPath
import tempfile

from .desktop import Session, _worker, interactive
from .design import EXAMPLES, design
from .thermal import mesh_input, mesh_parameters, parse_volume


class BrowserSession(Session):
    def __init__(self):
        super().__init__(interactive(next(iter(EXAMPLES.values()))), False)

    def launch(self, project, sweep, path):
        import motor_ui
        motor_ui.submit(json.dumps([project, self.heat, sweep, str(path) if path else None]))
        self.process = True

    def poll(self):
        pass  # Browser workers deliver messages between frames.

    def cancel(self):
        import motor_ui
        motor_ui.stop()
        self.process = None
        self.progress = None
        self.message = "Cancelled"

    def deliver(self, packet):
        # Only the private solver worker sends these packets. Project files are always JSON.
        if self.receive(*pickle.loads(packet.to_py())):
            self.process = None

    def open_input(self, path, project):
        if self.process or self.preview:
            raise ValueError("Finish the current solve or import first.")
        if project:
            data = json.loads(project)
            p = design(data)
            if p.cad:
                if not path:
                    raise ValueError("Select the original drawing or assembly too.")
                p.cad["path"] = path
            self.start(opening=vars(p))
        else:
            self.import_cad(path)

    def file(self, action, path, replace=False):
        import motor_ui
        if action == "Open":
            raise ValueError("Use the browser file picker.")
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder) / "export"
            super().file(action, out)
            if out.is_file():
                name = Path(path).name
                motor_ui.download(name, out.read_bytes())
                self.message = f"Downloaded {name}"


class WorkerPipe:
    @staticmethod
    def send(event):
        import motor_worker
        motor_worker.send(pickle.dumps(event, protocol=5))

    @staticmethod
    def poll():
        return False

    @staticmethod
    def close():
        pass


async def solve(request):
    import motor_worker
    project, heat, sweep, path = json.loads(request)
    volume = None
    if heat and not sweep and not path and not project.get("cad") and project["kind"] not in ("dc", "induction"):
        WorkerPipe.send(("progress", ("Meshing thermal model", .005)))
        surface, edge = mesh_input(*mesh_parameters(design(project)))
        volume = parse_volume(await motor_worker.mesh(surface, edge))
    _worker(WorkerPipe(), project, heat, sweep, path, volume, report_progress=True)


class Bindings:
    """Keep Python object identity across the separate Rayrai and Python WASM memories."""

    def __init__(self):
        self.session = BrowserSession()
        self.refs = {1: (self.session, None, None, False)}
        self.next_id = 2

    def keep(self, value, owner=None, key=None, attribute=False):
        index = self.next_id
        self.next_id += 1
        self.refs[index] = (value, owner, key, attribute)
        return index

    def release(self, index):
        del self.refs[index]

    def reference(self, parent, kind, key, number):
        if not parent:
            if kind == 7:
                return self.keep([])
            return self.keep((int(number), float(number), bool(number), key)[kind])
        owner = self.refs[parent][0]
        if kind == 8:
            return self.keep(list(owner.items()))
        if kind == 4:
            key = int(number)
        value = getattr(owner, key) if kind == 6 else owner[key]
        return self.keep(value, owner, key, kind == 6)

    def invoke(self, index, *args):
        return self.keep(self.refs[index][0](*(self.refs[i][0] for i in args)))

    def scalar(self, index, op, other):
        value, owner, key, attr = self.refs[index]
        if op == 0:
            if attr:
                setattr(owner, key, self.refs[other][0])
            else:
                owner[key] = self.refs[other][0]
            return 0
        if op == 1:
            return self.refs[other][0] in value
        if op == 2:
            return value is None
        if op == 3:
            return len(value)
        if op == 4:
            return value is self.refs[other][0]
        if op == 5:
            return type(value) is int
        if op != 6:
            raise ValueError(f"Unknown motor binding operation {op!r}")
        try:
            return float(value)
        except (TypeError, ValueError) as error:
            source = type(owner).__name__
            location = f"{source}.{key}" if attr else f"{source}[{key!r}]"
            if owner is None:
                location = "method result"
            raise TypeError(f"Expected a number at {location}, got {type(value).__name__}") from error

    def string(self, index):
        return str(self.refs[index][0])

    def array(self, index):
        return self.refs[index][0]

    @staticmethod
    def folder_files(names):
        from .drawing import file_role, select_source
        paths = {}
        for index, name in enumerate(json.loads(names)):
            path = PurePosixPath(name)
            if path.is_absolute() or len(path.parts) > 4 or any(p.startswith(".") for p in path.parts):
                continue
            paths[index] = path
            if len(paths) > 10000:
                return json.dumps(dict(error="Select a smaller folder containing one motor drawing."))
        try:
            source = select_source(paths.values())
        except ValueError as error:
            return json.dumps(dict(error=str(error)))
        for index, path in paths.items():
            if path == source:
                return json.dumps(dict(indices=[index]))
        indices = [i for i, path in paths.items() if path.parent == source
                   and (file_role(path) is not None or path.suffix.lower() == ".dxf"
                        or path.name == "motor.json")]
        return json.dumps(dict(indices=indices, name=source.name))

    def status(self):
        s = self.session
        p = s.preview.inputs if s.preview else s.project
        roles = s.preview.data["roles"] if s.preview else None
        return json.dumps(dict(revision=s.revision, pending=bool(s.process), message=s.message,
                               progress=s.progress,
                               orthographic=s.orthographic, rulerMm=s.ruler_mm,
                               rulerDegrees=s.ruler_degrees, preview=bool(s.preview),
                               stack=p["stack"], slots=roles.count(3) if roles else p["slots"],
                               poles=roles.count(4) if roles else p["poles"],
                               files=s.preview.source_details if roles and s.preview.folder else [],
                               volume=s.result.get("magnetic3D", {}).get("cells"),
                               saturation=s.result.get("saturation"), lamination=p["lamination"],
                               ironLoss=s.result.get("ironLoss", {}).get("total"),
                               constants=s.result.get("constants", {}),
                               frames=len(s.result.get("frames", [])), calculatedTerminal=s.calculated_terminal(),
                               torque=s.result["torque"], refs=len(self.refs), heat="thermal" in s.result))
