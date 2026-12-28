"""Read the active parts of a Motor-CAD binary STL drawing folder in mm."""
import hashlib
from pathlib import Path, PurePosixPath
import re

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


_PARTS = (("stator_lamination", "stator_iron"), ("rotor_lamination", "rotor_iron"),
          ("stator_stator_slot_area", "stator_slot_area", "stator_slot_winding"),
          ("rotor_magnet", "rotor_magnets"))
_FACET = np.dtype([("normal", "<3f4"), ("points", "<9f4"), ("attribute", "<u2")])


_AUXILIARY = {"stator_end_winding_front": "Front end winding",
              "stator_end_winding_rear": "Rear end winding",
              "shaft_components_shaft": "Shaft", "mounting_plate_mount": "Mount"}
_LABELS = ("Stator core", "Rotor core", "Slot regions", "Magnets")


def folder_guide():
    """File examples and accepted alternatives from the same rules used for discovery."""
    descriptions = (*_LABELS[:2], "One separate winding region per slot",
                    "One separate magnet per pole")
    required = [(label, names[0].title() + ".stl",
                 ", ".join(name.title() + ".stl" for name in names[1:]))
                for label, names in zip(descriptions, _PARTS)]
    references = [(label, name.title() + ".stl") for name, label in _AUXILIARY.items()]
    return required, references


def file_role(path):
    if path.suffix.lower() != ".stl":
        return None
    name = re.sub("[^a-z0-9]+", "_", path.stem.lower()).strip("_")
    for index, aliases in enumerate(_PARTS):
        if any(name == alias or name.endswith("_" + alias) for alias in aliases):
            return index
    for suffix, label in _AUXILIARY.items():
        if name == suffix or name.endswith("_" + suffix):
            return label
    return None


def select_source(paths):
    """Use one complete set of siblings. Never combine solids from separate motors."""
    from .cad import EXTENSIONS
    groups, assemblies = {}, []
    for path in paths:
        if path.suffix.lower() in EXTENSIONS:
            assemblies.append(path)
        role = file_role(path)
        if isinstance(role, int):
            groups.setdefault(path.parent, set()).add(role)
    complete = [parent for parent, roles in groups.items() if len(roles) == len(_PARTS)]
    if PurePosixPath(".") in complete:
        return PurePosixPath(".")
    if len(complete) == 1:
        return complete[0]
    if complete:
        raise ValueError("Multiple motor drawings found. Select the folder of one motor.")
    if len(assemblies) == 1:
        return assemblies[0]
    if groups:
        best = max(groups.values(), key=len)
        missing = ", ".join(v[0] + ".stl" for i, v in enumerate(_PARTS) if i not in best)
        raise ValueError(f"Incomplete motor drawing. Missing {missing}.")
    if assemblies:
        raise ValueError("Multiple assemblies found. Select one STEP or IGES file using CAD.")
    raise ValueError("No motor found. Select a Motor-CAD STL export or a folder with one STEP or IGES assembly.")


def locate(directory):
    paths, pending = [], [directory]
    for depth in range(4):
        children = []
        for parent in pending:
            for path in parent.iterdir():
                if path.name.startswith(".") or path.is_symlink():
                    continue
                if path.is_dir():
                    children.append(path)
                elif path.is_file():
                    paths.append(PurePosixPath(path.relative_to(directory).as_posix()))
                if len(paths) + len(children) > 10000:
                    raise ValueError("Select a smaller folder containing one motor drawing.")
        if not depth and set(range(len(_PARTS))).issubset(file_role(p) for p in paths):
            return directory
        if not children:
            break
        pending = children
    return directory / select_source(paths)


def active_files(directory):
    files = [[] for _ in _PARTS]
    for path in directory.iterdir():
        if path.name.startswith("."):
            continue
        role = file_role(path)
        if isinstance(role, int) and not path.is_symlink() and path.is_file():
            files[role].append(path)
    for names, group in zip(_PARTS, files):
        if len(group) != 1:
            raise ValueError(f"Expected one {names[0]}.stl in the motor folder. Found {len(group)}.")
        yield group[0]


def dxf_summary(path):
    if path.stat().st_size > 4_000_000:
        return "DXF too large for drawing summary"
    lines = path.read_bytes().splitlines()
    entities = {}
    units = ""
    variable = None
    for i in range(0, len(lines)-1, 2):
        code, value = lines[i].strip(), lines[i+1].strip()
        if code == b"9":
            variable = value
        elif code == b"70" and variable == b"$INSUNITS":
            units = {b"4": "mm", b"1": "inches", b"6": "m"}.get(value, "")
            variable = None
        if code == b"0" and value in (b"ARC", b"LINE", b"CIRCLE", b"LWPOLYLINE"):
            key = value.decode().lower()
            entities[key] = entities.get(key, 0) + 1
    counts = [f"{n} {key}" + ("s" if n != 1 else "") for key, n in entities.items()]
    return ", ".join(counts + ([units] if units else [])) or "No supported DXF outlines"


def drawing_details(data):
    """Measure accessory envelopes separately from the active magnetic section."""
    directory = Path(data["path"])
    lines = [f"{label}   /   {path.name}" for label, path in zip(_LABELS, active_files(directory))]
    extra = []
    budget = 64_000_000
    for path in sorted(directory.iterdir(), key=lambda p: p.name.casefold()):
        if path.name.startswith("."):
            continue
        role = file_role(path)
        dxf = path.suffix.lower() == ".dxf"
        if not (dxf or isinstance(role, str)) or path.is_symlink() or not path.is_file():
            continue
        if len(extra) >= 24:
            extra.append("Additional reference drawings omitted.")
            break
        try:
            size = path.stat().st_size
            if size > budget:
                raise ValueError("Reference file size limit exceeded.")
            budget -= size
            if dxf:
                extra.append(f"{path.name}   /   {dxf_summary(path)}")
                continue
            xyz = coordinates(path.read_bytes(), path.name).astype(float)
            x, y, z = np.ptp(xyz, axis=0)
            if role == "Shaft":
                radius = np.linalg.norm(xyz[:, :2] - data["center"][:2], axis=1)
                dims = f"outer diameter {2*radius.max():.4g} mm, length {z:.4g} mm"
            elif role == "Mount":
                dims = f"{x:.4g} x {y:.4g} x {z:.4g} mm"
            else:
                dims = f"axial height {z:.4g} mm"
            extra.append(f"{role}   /   {dims}")
        except (ValueError, OSError) as error:
            extra.append(f"{path.name}   /   {error}")
    if extra:
        lines.extend(["Reference geometry outside the field solve", *extra])
    return lines


def coordinates(data, name):
    if len(data) < 84:
        raise ValueError(f"Truncated STL header in {name}.")
    count = int.from_bytes(data[80:84], "little")
    if not count or len(data) != 84 + count * _FACET.itemsize:
        raise ValueError(f"Expected a binary STL with a complete triangle list in {name}.")
    xyz = np.frombuffer(data, _FACET, offset=84)["points"].reshape(-1, 3)
    if not np.isfinite(xyz).all() or np.max(np.abs(xyz)) >= 1e7:
        raise ValueError(f"Invalid STL coordinates in {name}.")
    return xyz


def components(data, name):
    xyz = coordinates(data, name)
    nodes, index = np.unique(xyz, axis=0, return_inverse=True)
    faces = index.reshape(-1, 3)
    edges = (faces.ravel(), np.roll(faces, -1, axis=1).ravel())
    graph = coo_matrix((np.ones(faces.size, dtype=bool), edges), shape=(len(nodes), len(nodes)))
    size, labels = connected_components(graph, directed=False)
    return nodes.astype(float), faces, labels[faces[:, 0]], size


def read_drawing(directory, digest=None):
    fingerprint = hashlib.sha256()
    vertices, triangles, parts, roles = [], [], [], []
    offset = total = 0
    for role, path in enumerate(active_files(directory), 1):
        size = path.stat().st_size
        total += size
        if total > 50_000_336:
            raise ValueError("Export at most one million active STL triangles.")
        data = path.read_bytes()
        fingerprint.update(len(data).to_bytes(8, "little"))
        fingerprint.update(data)
        nodes, faces, ids, count = components(data, path.name)
        if len(roles) + count > 512:
            raise ValueError(f"Too many disconnected solids. Check STL seams in {path.name}.")
        if role == 1:
            center = ((nodes.min(axis=0) + nodes.max(axis=0)) / 2).tolist()
            stack = float(np.ptp(nodes[:, 2]))
        vertices.append(nodes)
        triangles.append(faces + offset)
        parts.append(ids + len(roles))
        roles.extend([role] * count)
        offset += len(nodes)
    if digest is not None and digest != fingerprint.hexdigest():
        raise ValueError("Motor drawing changed. Reimport to check the solid assignments.")
    return dict(path=str(directory), digest=fingerprint.hexdigest(), nodes=np.vstack(vertices),
                faces=np.vstack(triangles), parts=np.concatenate(parts), ids=np.arange(1, len(roles)+1),
                roles=roles, center=center, stack=stack)
