"""Conforming planar sections of STEP/IGES assemblies and motor drawing folders in mm."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace

import numpy as np
from scipy.spatial import Delaunay, QhullError, cKDTree

from .magnetic import AIR, COIL, IRON, NORTH, SOUTH
from .thermal import mesher

EXTENSIONS = (".step", ".stp", ".iges", ".igs")
ROLES = ["Ignore", "Stator iron", "Rotor iron", "Slot winding", "Magnet"]
TAGS = [AIR, IRON, IRON, COIL, NORTH]


def read(path, digest=None):
    source = Path(path).expanduser().resolve()
    if source.is_dir():
        from .drawing import locate, read_drawing
        if digest is None:
            source = locate(source)
        if source.is_dir():
            return read_drawing(source, digest)
    if source.suffix.lower() not in EXTENSIONS or not source.is_file():
        raise ValueError("Choose a STEP/IGES assembly or a Motor-CAD STL folder.")
    if source.stat().st_size > 256_000_000:
        raise ValueError("CAD file exceeds 256 MB. Export only the active parts.")
    with tempfile.TemporaryDirectory(prefix="raisim-motor-") as directory:
        data = source.read_bytes()
        fingerprint = hashlib.sha256(data).hexdigest()
        if digest is not None and digest != fingerprint:
            raise ValueError("CAD file changed. Reimport to check the solid assignments.")
        if sys.platform == "emscripten":
            target = source.with_suffix(".rfs")
        else:
            copy = Path(directory) / ("motor" + source.suffix.lower())
            copy.write_bytes(data)
            target = copy.with_suffix(".rfs")
            try:
                result = subprocess.run([str(mesher()), "--input", str(copy), "--output", str(target),
                                         "--surface-only", "--edge-length", ".001",
                                         "--surface-tolerance", ".00001", "--deterministic"],
                                        cwd=directory, capture_output=True, timeout=90)
            except subprocess.TimeoutExpired as error:
                raise ValueError("CAD tessellation exceeded 90 seconds.") from error
            if result.returncode:
                raise ValueError((result.stderr or result.stdout)[-500:].decode(errors="replace"))
        with target.open("r", encoding="ascii") as stream:
            if stream.readline().strip() != "RAISIM_FEM_SURFACE 2":
                raise ValueError("Unsupported RaiSim surface format.")
            n, m = map(int, stream.readline().split())
            if not 0 < m <= 1_000_000 or not 0 < n <= 1_000_000:
                raise ValueError("Empty or oversized CAD surface. Simplify the assembly.")
            xyz = np.loadtxt(stream, max_rows=n, ndmin=2) * 1000
            faces = np.loadtxt(stream, dtype=int, ndmin=2)
    if (faces.shape != (m, 5) or xyz.shape != (n, 3) or not np.isfinite(xyz).all()
            or faces[:, :3].min() < 0 or faces[:, :3].max() >= n):
        raise ValueError("Invalid native CAD surface.")
    ids, idx = np.unique(faces[:, 3], return_inverse=True)
    if len(ids) > 512:
        raise ValueError("Export at most 512 individual solids.")
    return dict(path=str(source), digest=fingerprint, nodes=xyz, faces=faces[:, :3],
                parts=idx.ravel(), ids=ids)


def solids(data):
    for i in range(len(data["ids"])):
        yield data["nodes"][data["faces"][data["parts"] == i]]


def validate(d):
    cad = d.cad
    if (d.kind != "surface" or not isinstance(cad, dict)
            or set(cad) - {"radial"} != {"path", "digest", "roles", "center"}
            or type(cad.get("radial", False)) is not bool
            or not isinstance(cad["path"], str) or not isinstance(cad["digest"], str)
            or not isinstance(cad["center"], list) or len(cad["center"]) != 3
            or any(type(x) not in (int, float) or not -1e7 < x < 1e7 for x in cad["center"])
            or not isinstance(cad["roles"], list)
            or any(type(r) is not int or r not in range(len(ROLES)) for r in cad["roles"])):
        raise ValueError("Invalid CAD project. Reimport the assembly or drawing folder.")
    roles = cad["roles"]
    if (1 not in roles or 2 not in roles or roles.count(3) != d.slots
            or roles.count(4) != d.poles):
        raise ValueError("Assign stator and rotor iron, one winding solid per slot and one magnet per pole.")


def section(tri):
    """Intersect closed triangles with z=0, retaining edges of all loops."""
    a = tri.reshape(-1, 3)
    b = np.roll(tri, -1, axis=1).reshape(-1, 3)
    crosses = (a[:, 2] > 0) != (b[:, 2] > 0)
    a, b = a[crosses], b[crosses]
    points = (a[:, :2] + (b[:, :2] - a[:, :2]) * a[:, 2:] / (a[:, 2:] - b[:, 2:])).round(7)
    edges = points.reshape(-1, 2, 2)
    edges = edges[(edges[:, 0] != edges[:, 1]).any(axis=1)]
    _, counts = np.unique(edges.reshape(-1, 2), axis=0, return_counts=True)
    if not len(edges) or np.any(counts != 2):
        raise ValueError("Section misses a solid or cuts an open contour. Move Z or ignore that part.")
    return edges


def limits(edges):
    a = edges[:, 0]
    ab = edges[:, 1] - a
    u = np.clip(-np.sum(a * ab, axis=1) / np.sum(ab**2, axis=1), 0, 1)
    return np.linalg.norm(a + u[:, None] * ab, axis=1).min(), np.linalg.norm(edges, axis=2).max()


def contour_area(edges):
    """Integrate even-odd widths between contour vertices, including holes."""
    y = np.unique(edges[:, :, 1])
    a, b = edges[:, 0], edges[:, 1]
    area = 0.
    for bottom, top in zip(y, y[1:]):
        row = (top + bottom) / 2
        hit = (a[:, 1] > row) != (b[:, 1] > row)
        start, delta = a[hit], b[hit] - a[hit]
        x = np.sort(start[:, 0] + (row - start[:, 1])*delta[:, 0]/delta[:, 1])
        area += (top-bottom) * np.sum(x[1::2]-x[::2])
    return area


def check_period(edges, poles):
    """One electrical cycle requires a rotor that repeats after two poles."""
    if poles == 2:
        return
    # Subdivide long lines for the nearest-segment queries.
    counts = np.maximum(1, np.ceil(np.linalg.norm(edges[:, 1]-edges[:, 0], axis=1) / .25).astype(int))
    if counts.sum() > 500000:
        raise ValueError("Rotor section too large to check rotational symmetry.")
    start = np.repeat(np.cumsum(counts) - counts, counts)
    u = np.arange(len(start)) - start
    segments = np.repeat(edges, counts, axis=0)
    ab = (segments[:, 1] - segments[:, 0]) / np.repeat(counts, counts)[:, None]
    a = segments[:, 0] + ab * u[:, None]
    tree = cKDTree(a + .5 * ab)
    angle = 4 * np.pi / poles
    c, s = np.cos(angle), np.sin(angle)
    for points in np.array_split(a, len(a)//8192 + 1):
        rotated = points @ np.array([[c, s], [-s, c]])
        idx = tree.query(rotated, k=min(12, len(a)))[1]
        delta = rotated[:, None] - a[idx]
        v = ab[idx]
        fraction = np.clip((delta*v).sum(axis=2) / (v*v).sum(axis=2), 0, 1)
        distance = np.linalg.norm(delta - fraction[:, :, None]*v, axis=2)
        if distance.min(axis=1).max() > .025:
            raise ValueError("Rotor section must repeat every pole pair for this cycle study.")


class CoreSizing:
    """Axial and radial dimensions of the source solids, all in mm."""

    def __init__(self, data, roles, center):
        from .design import FIELDS
        faces = data["faces"]
        labels = np.take(roles, data["parts"])
        nodes = data["nodes"]
        self.sides = {}
        self.original = {}
        self.bands = {}
        by_role = {k: np.unique(faces[labels == k]) for k in range(1, 5)}
        for role, key in ((1, "stack"), (2, "rotorStack")):
            ids = by_role[role]
            if not len(ids):
                continue
            z = nodes[ids, 2]
            self.original[key] = float(np.ptp(z))
            self.sides[key] = (float((z.min()+z.max())/2), np.union1d(ids, by_role[role+2]))
        if not all(map(len, by_role.values())):
            return
        xy = nodes[:, :2] - center[:2]
        r = np.linalg.norm(xy, axis=1)
        if min(r[ids].min() for ids in by_role.values()) < 1.:
            return
        # Signed radii increase from rotor to stator in both layouts.
        self.radii = r
        self.sign = 1 if r[by_role[3]].mean() > r[by_role[4]].mean() else -1
        steel, rotor, slots, magnets = [self.sign*r[ids] for ids in by_role.values()]
        face = min(steel.min(), slots.min())
        pole = magnets.max()
        root = max(steel.min(), slots.max())
        if rotor.max() > magnets.min() + .002:
            return
        dims = dict(radius=abs(face), gap=face-pole, depth=slots.max()-face,
                    height=np.ptp(magnets), yoke=steel.max()-root, back=np.ptp(rotor))
        dims = {key: round(float(v), 3) for key, v in dims.items()}
        if any(not FIELDS[k][3] <= v <= FIELDS[k][4] for k, v in dims.items()):
            return
        self.original.update(dims)
        for key, start, seat, active, iron, sign in (
                ("stack", face, root, "depth", "yoke", self.sign),
                ("rotorStack", -pole, -rotor.max(), "height", "back", -self.sign)):
            ids = self.sides[key][1]
            radii = sign*r[ids]
            direction = xy[ids] / r[ids, None]
            # Keep matching slot and magnet seats coincident across material boundaries.
            a = np.clip((radii-start)/dims[active], 0., 1.)
            b = np.clip((radii-seat)/dims[iron], 0., 1.)
            a[radii >= start + dims[active] - .002] = 1.
            b[radii < seat + .002] = 0.
            b[radii >= radii.max() - .002] = 1.
            self.bands[key] = (direction, sign, a, b, active, iron)

    def overlap(self, values):
        bounds = []
        for key, (mid, _) in self.sides.items():
            length = values[key] or self.original[key]
            bounds.append((mid - length/2, mid + length/2))
        if len(bounds) != 2:
            return 0.
        return max(0., min(b for a, b in bounds) - max(a for a, b in bounds))

    def resize(self, data, values, radial):
        nodes = data["nodes"]
        xyz = nodes.copy()
        if radial and not self.bands:
            raise ValueError("Radial profile changed. Reimport to check the motor dimensions.")
        delta = {k: values[k] - v for k, v in self.original.items()} if radial else {}
        for key, (mid, ids) in self.sides.items():
            source = self.original[key]
            if source and values[key] and values[key] != source:
                xyz[ids, 2] = mid + (nodes[ids, 2]-mid) * (values[key]/source)
            if radial:
                direction, sign, a, b, active, iron = self.bands[key]
                shift = delta["radius"] + sign * (a*delta[active] + b*delta[iron])
                if key == "rotorStack":
                    shift += sign * delta["gap"]
                if (self.radii[ids] + shift).min() < 1.:
                    raise ValueError("Leave at least 1 mm of bore radius. Increase radius or reduce thickness.")
                xyz[ids, :2] += shift[:, None] * direction
        resized = dict(data, nodes=xyz)
        if radial and np.any(xyz[:, :2] != nodes[:, :2]):
            repair_caps(resized, nodes)
        return resized


def repair_caps(data, source):
    """Retriangulate planar end faces if changing thickness flips a cap triangle."""
    faces, parts = data["faces"], data["parts"]
    xyz = data["nodes"]
    flat = np.flatnonzero(np.ptp(source[faces, 2], axis=1) < 1.e-7)
    if not len(flat):
        return

    def signed(nodes):
        p = nodes[faces[flat], :2]
        a, b = p[:, 1]-p[:, 0], p[:, 2]-p[:, 0]
        return a[:, 0]*b[:, 1] - a[:, 1]*b[:, 0]

    before = signed(source)
    bad = flat[(before != 0) & (before*signed(xyz) <= 0)]
    if not len(bad):
        return
    heights = xyz[faces[:, 0], 2]
    keep = np.ones(len(faces), bool)
    caps, groups = [], []
    for part, z in sorted(set(zip(parts[bad], heights[bad]))):
        group = flat[keep[flat] & (parts[flat] == part) & (abs(heights[flat]-z) < 1.e-7)]
        if not len(group):
            continue
        indices = faces[group]
        edges = indices[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
        rim, count = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
        ids, inverse = np.unique(rim[count == 1], return_inverse=True)
        segments = inverse.reshape(-1, 2)
        points = xyz[ids, :2]
        new, triangles = constrained(points, segments)
        triangles = triangles[inside(new[triangles].mean(axis=1), points[segments])]
        if len(new) > len(ids):
            extra = new[len(ids):]
            ids = np.r_[ids, np.arange(len(xyz), len(xyz)+len(extra))]
            xyz = np.vstack([xyz, np.column_stack([extra, np.full(len(extra), z)])])
        if z < np.mean(heights[parts == part]):
            triangles = triangles[:, ::-1]
        keep[group] = False
        caps.append(ids[triangles])
        groups.append(np.full(len(triangles), part))
    data.update(nodes=xyz, faces=np.vstack([faces[keep], *caps]),
                parts=np.concatenate([parts[keep], *groups]))


def prepare(d):
    from .design import FIELDS
    data = read(d.cad["path"], d.cad["digest"])
    roles = d.cad["roles"]
    if len(roles) != len(data["ids"]):
        raise ValueError("CAD part count changed. Reimport and check assignments.")
    sizing = CoreSizing(data, roles, d.cad["center"])
    d.rotorStack = d.rotorStack or sizing.original["rotorStack"]
    if not FIELDS["stack"][3] <= d.rotorStack <= FIELDS["rotorStack"][4]:
        raise ValueError("Set the rotor stack to 2–500 mm in the import preview.")
    d.overlap = sizing.overlap(vars(d))
    if d.overlap <= 0:
        raise ValueError("The rotor and stator stacks have no axial overlap.")
    data = sizing.resize(data, vars(d), d.cad.get("radial", False))
    data["original"] = sizing.original
    data["stack"] = d.stack
    data["midplanes"] = [sizing.sides[key][0] - d.cad["center"][2] for key in ("stack", "rotorStack")]
    data["nodes"] -= d.cad["center"]
    d.surfaces = data
    d.sections = [[], []]
    tags = np.take(TAGS, roles)
    for i, (tri, role) in enumerate(zip(solids(data), roles)):
        if not role:
            continue
        edges = section(tri)
        rotor = role in (2, 4)
        d.sections[rotor].append([edges, i, -1])
    for rotor, parts in enumerate(d.sections):
        active = [p for p in parts if tags[p[1]] != IRON]
        centers = []
        for edges, _, _ in active:
            lengths = np.linalg.norm(edges[:, 0] - edges[:, 1], axis=1)
            centers.append(np.average(edges.mean(axis=1), axis=0, weights=lengths))
        x, y = np.array(centers).T
        angles = np.arctan2(y, x)
        pitch = 2 * np.pi / len(active)
        order = np.argsort((angles + .5 * pitch) % (2 * np.pi))
        gaps = np.diff(np.r_[angles[order], angles[order[0]]]) % (2*np.pi)
        if np.max(abs(gaps - pitch)) > pitch * .04:
            raise ValueError("Use evenly spaced slots and magnets. Check the rotation axis and part roles.")
        for group, j in enumerate(order):
            active[j][2] = group
            if rotor:
                tags[active[j][1]] = SOUTH if group % 2 else NORTH
        if not rotor:
            d.coil_radius = np.hypot(x, y).mean()
            data["slotAngle"] = float(angles[order[0]])
    data["tags"] = tags
    data["roles"] = roles
    for tag in (IRON, NORTH, SOUTH):
        check_period(np.vstack([p[0] for p in d.sections[1] if tags[p[1]] == tag]), d.poles)
    s, r = [limits(np.vstack([p[0] for p in parts])) for parts in d.sections]
    d.outer = bool(r[0] > s[1])
    a, b = (s[1], r[0]) if d.outer else (r[1], s[0])
    if (a <= 0 or b - a < .01 or
            any(inside(np.zeros((1, 2)), p[0])[0] for p in d.sections[d.outer])):
        raise ValueError("No concentric radial clearance. Check axis, material roles and part interference.")
    # Leave a thin band of meshed air between the physical faces and each circular trace.
    d.radius = a + .3 * (b - a) if d.outer else b - .3 * (b - a)
    d.gap = .4 * (b - a)
    d.clearance = b - a
    if d.round_wire:
        from .wires import cad_layout
        data["wires"] = cad_layout(d, data, [p for p in d.sections[0] if p[2] >= 0], (0., 0., 0.))
    d.domains = [triangulate(d, False), triangulate(d, True)]
    data.update(coilRadius=d.coil_radius, coilArea=d.coil_area)


def inside(points, edges):
    low, high = edges.min(axis=(0, 1)), edges.max(axis=(0, 1))
    x, y = points.T
    mask = (x >= low[0]) & (x <= high[0]) & (y >= low[1]) & (y <= high[1])
    x, y = x[mask], y[mask]
    odd = np.zeros(len(x), bool)
    for (ax, ay), (bx, by) in edges:
        if ay != by:
            odd ^= ((ay > y) != (by > y)) & (x < ax + (y - ay) * (bx - ax) / (by - ay))
    mask[mask] = odd
    return mask


def constrained(nodes, segments):
    """Recover every material edge, bisecting only absent Delaunay segments."""
    for _ in range(20):
        if len(nodes) > 60000:
            raise ValueError("Too many CAD section nodes. Simplify the solids or reduce mesh level.")
        try:
            tri = Delaunay(nodes).simplices
        except QhullError as error:
            raise ValueError("Cannot triangulate this section. Check for overlapping contours.") from error
        edges = tri[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
        keys = np.sort(edges, axis=1) @ [len(nodes), 1]
        missing = segments[~np.isin(np.sort(segments, axis=1) @ [len(nodes), 1], keys)]
        if not len(missing):
            return nodes, tri
        tree = cKDTree(nodes)
        extra, new = [], []
        for i, j in missing:
            a, b = nodes[[i, j]]
            mid = .5 * (a + b)
            radius = np.linalg.norm(a - b) * .5
            ids = tree.query_ball_point(mid, radius)
            ids = [k for k in ids if k != i and k != j]
            split = None
            if ids:
                dx, dy = b - a
                distance = abs((nodes[ids] - a) @ [-dy, dx]) / (2 * radius)
                if distance.min() < 1e-7:
                    split = ids[distance.argmin()]
            if split is None:
                split = len(nodes) + len(extra)
                extra.append(mid)
            new.extend([(i, split), (split, j)])
        if extra:
            nodes = np.vstack([nodes, extra])
        segments = np.vstack([segments, new])
        # An edge passing through an existing vertex is permanently replaced.
        keep = ~np.isin(segments[:-len(new)] @ [len(nodes), 1], missing @ [len(nodes), 1])
        segments = np.vstack([segments[:-len(new)][keep], new])
    raise ValueError("Intersecting or unresolved CAD edges. Check for interference or small slivers.")


def triangulate(d, rotor):
    parts = d.sections[rotor]
    edges = np.vstack([p[0] for p in parts])
    low, high = limits(edges)
    exterior = d.outer == rotor
    radius = d.radius + ((1 if exterior else -1) * d.gap if rotor else 0)
    n = max(144 * d.mesh, 8 * (d.poles if rotor else d.slots),
            int(np.ceil(np.pi / np.arccos(radius / (radius + .5 * d.clearance * .3)))))
    if n > 700 or len(edges) > 20000:
        raise ValueError("Section exceeds mesh budget. Check clearance or simplify CAD details.")
    theta = np.arange(n) * (2 * np.pi / n)
    circle = np.column_stack([np.cos(theta), np.sin(theta)])
    boundary = radius * circle
    nodes, inverse = np.unique(edges.reshape(-1, 2), axis=0, return_inverse=True)
    segments = np.unique(np.sort(inverse.reshape(-1, 2), axis=1), axis=0) + n
    spacing = 2 * np.pi * radius / n
    start, end = (radius, high) if exterior else (0., radius)
    count = int(np.ceil(end / spacing))
    if count > 200:
        raise ValueError("Large radial build. Reduce CAD mesh level.")
    grid = np.arange(-count, count + 1) * spacing
    points = np.stack(np.meshgrid(grid, grid), axis=-1).reshape(-1, 2)
    norm = np.linalg.norm(points, axis=1)
    points = points[(norm > start + .3 * spacing) & (norm < end - .3 * spacing)]
    points = points[cKDTree(nodes).query(points)[0] > .25 * spacing]
    if not rotor and d.round_wire:
        from .wires import insert_conductors
        points, rings = insert_conductors(d.surfaces["wires"], points, n + len(nodes))
        segments = np.vstack([segments, rings])
    tail = 2 * high * circle if exterior else np.empty((0, 2))
    if not exterior and np.linalg.norm(nodes, axis=1).min() > 1e-6:
        tail = [[0., 0.]]
    nodes = np.vstack([boundary, nodes, points, tail])
    fixed = len(nodes) - n
    nodes, tri = constrained(nodes, segments)
    if exterior:
        tri = tri[~(tri < n).all(axis=1)]
        reorder = np.r_[0:fixed, fixed+n:len(nodes), fixed:fixed+n]
        nodes, tri = nodes[reorder], np.argsort(reorder)[tri]
    rim = tri[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
    rim = rim[(rim < n).all(axis=1)]
    if len(rim) != n or not np.all(np.isin(abs(rim[:, 1] - rim[:, 0]), [1, n - 1])):
        raise ValueError("Could not mesh the circular air gap. Check radial clearance.")
    points = nodes[tri]
    centers = points.mean(axis=1)
    tags = np.zeros(len(tri), int)
    groups = np.full(len(tri), -1)
    for contour, part, group in parts:
        mask = inside(centers, contour)
        if not mask.any() or tags[mask].any():
            raise ValueError("Overlapping or empty section regions. Subtract magnet and winding pockets.")
        tags[mask] = d.surfaces["tags"][part]
        groups[mask] = group
    strand = None
    if not rotor:
        active = tags == COIL
        v = points[active]
        areas = .5 * abs(np.linalg.det(v[:, 1:] - v[:, :1]))
        sizes = np.bincount(groups[active], weights=areas)
        d.coil_area = sizes.min()
        if d.round_wire:
            from .wires import conductor_elements
            strand = conductor_elements(d.surfaces["wires"], centers, tags, groups)
    return dict(theta=theta, iron_end=(high if exterior else low) * .001, xy=nodes * .001,
                tri=tri, material=tags, size=len(nodes) - (n if exterior else 0), groups=groups,
                strand=strand)


def mesh_section(side, d):
    domain = d.domains[side.rotor].copy()
    groups = domain.pop("groups")
    vars(side).update(domain)
    return groups


def wire_key(inputs):
    return tuple(inputs[k] for k in ("round_wire", "wireShape", "wireWidth", "wireHeight",
                                     "turns", "diameter", "insulation", "liner",
                                     "strands", "packing", "layers", "wireX", "wireY", "mesh"))


def placed_wires(data, inputs, center=(0., 0., 0.), slots=None):
    from .wires import cad_layout
    if slots is None:
        slots = []
        for i, role in enumerate(data["roles"]):
            if role == 3:
                points = data["nodes"][data["faces"][data["parts"] == i]]
                slots.append((section(points - center), i, len(slots)))
    if not slots or len(slots) != data["roles"].count(3):
        raise ValueError("Assign winding solids and check the section plane to place wires.")
    return cad_layout(SimpleNamespace(**inputs), data, slots, center)


class Preview:
    """Editable assignments, separate from the last solved design."""

    def __init__(self, path, project):
        from .design import DEFAULT
        self.data = read(path)
        self.folder = "center" in self.data
        self.page = 0 if self.folder else 3
        self.name = Path(self.data["path"]).name
        if self.folder and sys.platform == "emscripten":
            self.name = self.name.partition("-")[2] or self.name
        self.roles = ROLES
        self.index = 0
        self.isolate = False
        self.parts = []
        self.shapes = []
        self.bounds = []
        self.previous = project
        xyz = self.data["nodes"]
        self.center = ((xyz.min(axis=0) + xyz.max(axis=0)) / 2).tolist()
        self.scale = float(2 / np.ptp(xyz, axis=0).max())
        for part, tri in zip(self.data["ids"], solids(self.data)):
            vertices = tri.reshape(-1, 3)
            low, high = vertices.min(axis=0), vertices.max(axis=0)
            self.bounds.append([low[2], high[2]])
            area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
            self.shapes.append([area.sum(), high[2] - low[2], *vertices.mean(axis=0)[:2]])
            dims = " x ".join(f"{x:.3g}" for x in high-low)
            self.parts.append(f"#{part}    {dims} mm")
        length = float(np.ptp(xyz[:, 2]))
        existing = project.get("cad")
        self.data.setdefault("roles", [0] * len(self.parts))
        self.inputs = dict(project if project["kind"] in ("surface", "buried") else DEFAULT,
                           drive="six", span=1, stack=length, rotorStack=0.,
                           terminalR=DEFAULT["terminalR"], terminalTemp=DEFAULT["terminalTemp"])
        if self.folder:
            from .drawing import drawing_details
            self.source_details = drawing_details(self.data)
            self.inputs = dict(DEFAULT, drive="six", samples=360, round_wire=True, diameter=1.4)
            self.center = self.data["center"].copy()
            self.stack = self.data["stack"]
            self.source_note = "Geometry detected. Review estimated wire, material and drive settings before solving."
            if (not existing or self.data["digest"] != existing["digest"]
                    or existing["path"] not in (str(path), self.data["path"])):
                existing = None
                saved = self.folder_project()
                if saved is not None:
                    project = saved
                    existing = project["cad"]
        if (existing and self.data["digest"] == existing["digest"]
                and len(existing["roles"]) == len(self.parts)):
            self.data["roles"] = existing["roles"].copy()
            self.center = existing["center"].copy()
            self.inputs = project.copy()
            self.inputs["cad"] = dict(existing, path=self.data["path"])
            if self.folder:
                self.source_note = "Matched project settings restored. Review wire, material and drive settings."
        else:
            existing = None
        self.recenter(existing)

    def folder_project(self):
        from .design import design
        path = Path(self.data["path"]) / "motor.json"
        if path.is_symlink() or not path.is_file():
            return None
        try:
            if path.stat().st_size > 1024 * 1024:
                raise ValueError("File exceeds 1 MB.")
            p = design(json.loads(path.read_text(encoding="utf-8")))
            if (not p.cad or p.cad["digest"] != self.data["digest"]
                    or len(p.cad["roles"]) != len(self.parts)):
                raise ValueError("Project does not match the selected geometry.")
            self.source_details.append("motor.json   /   Restored project settings")
            return vars(p)
        except (OSError, ValueError, TypeError, OverflowError, RecursionError) as error:
            self.source_details.append(f"Skipped motor.json   /   {error}")
            self.source_note = "Skipped unmatched motor.json. Review estimated wire, material and drive settings."
            return None

    @property
    def stack(self):
        return self.inputs["stack"]

    @stack.setter
    def stack(self, value):
        self.inputs["stack"] = value

    def size_cores(self, existing=None):
        previous = self.sizing.original if hasattr(self, "sizing") else {}
        self.sizing = CoreSizing(self.data, self.data["roles"], self.center)
        for key, value in self.sizing.original.items():
            if previous.get(key) == value:
                continue
            if existing and (existing.get("radial") or key == "stack" or
                             key == "rotorStack" and self.inputs[key]):
                continue
            self.inputs[key] = value

    def resize(self, key, value):
        original = self.inputs.copy()
        if key:
            self.inputs[key] = value
        else:
            self.inputs.update(self.sizing.original)
        try:
            self.measure()
        except ValueError:
            self.inputs = original
            raise

    def recenter(self, existing=None):
        if self.folder:
            self.inputs.update(slots=self.data["roles"].count(3), poles=self.data["roles"].count(4))
        self.size_cores(existing)
        try:
            self.measure()
        except ValueError as error:
            self.resize("", 0.)
            self.measurement = f"{error} Restored file dimensions."

    def measure(self):
        self.geometry = self.sizing.resize(self.data, self.inputs, bool(self.sizing.bands))
        self.wire_error = ""
        self.wire_key = None
        self.wire_slots = []
        self.coil_geometry = None
        self.slot_edges = None
        try:
            edges = [[], []]
            for part, (tri, role) in enumerate(zip(solids(self.geometry), self.data["roles"])):
                if role:
                    contour = section(tri - self.center)
                    if role == 3:
                        self.wire_slots.append((contour, part, len(self.wire_slots)))
                        self.slot_edges = self.wire_slots[0][0]
                    edges[role in (2, 4)].append(contour)
            if not all(edges):
                raise ValueError("Assign stator and rotor solids in the Solids tab.")
            stator, rotor = [limits(np.vstack(side)) for side in edges]
            outer = rotor[0] > stator[1]
            gap = rotor[0] - stator[1] if outer else stator[0] - rotor[1]
            if gap < .01:
                raise ValueError("Check axis and clearance in the Solids tab.")
            self.inputs["outer"] = bool(outer)
            layout = "Outrunner" if outer else "Inrunner"
            self.measurement = f"{layout}    /    {gap:.3f} mm gap"
        except ValueError as error:
            self.measurement = str(error)

    def winding_dimensions(self):
        if not self.wire_slots or len(self.wire_slots) != self.data["roles"].count(3):
            raise ValueError("Assign winding solids first.")
        if self.coil_geometry is None:
            radii, areas = [], []
            for edges, _, _ in self.wire_slots:
                lengths = np.linalg.norm(edges[:, 0] - edges[:, 1], axis=1)
                radii.append(np.linalg.norm(np.average(edges.mean(axis=1), axis=0, weights=lengths)))
                areas.append(contour_area(edges))
            self.coil_geometry = np.mean(radii), min(areas)
        return self.coil_geometry

    def assign(self, role, similar):
        shapes = np.array(self.shapes)
        radius = np.linalg.norm(shapes[:, 2:] - self.center[:2], axis=1)
        key = np.column_stack([shapes[:, :2], radius])
        same = np.isclose(key, key[self.index], rtol=.005, atol=.001).all(axis=1)
        changed = False
        for i in range(len(self.parts)):
            if (i == self.index or similar and same[i]) and self.data["roles"][i] != role:
                self.data["roles"][i] = role
                changed = True
        if not changed:
            return
        if role == 1:
            a, b = self.bounds[self.index]
            self.center[2] = float((a+b)/2)
        self.recenter()

    def project(self):
        roles = self.data["roles"]
        cad = dict(path=self.data["path"], digest=self.data["digest"], roles=roles.copy(),
                   center=self.center.copy())
        if self.sizing.bands:
            cad["radial"] = True
        from .design import design
        return vars(design(dict(self.inputs, kind="surface", template="", section="", cad=cad,
                                slots=roles.count(3), poles=roles.count(4), stack=self.stack)))

    def buffers(self, mode, frame, explode, mesh, contours=False, section=False, rotor=True,
                stator=True, coils=True, *args):
        from .scene import cad_buffers
        origin = (self.data["nodes"].min(axis=0) + self.data["nodes"].max(axis=0)) / 2
        data = self.geometry
        data = dict(data, nodes=data["nodes"] - origin, tags=np.take(TAGS, self.data["roles"]))
        if self.page == 3:
            self.wire_error = ""
            self.wire_key = None
            return cad_buffers(data, 0., 0., mesh, focus=self.index, isolate=self.isolate)
        key = wire_key(self.inputs)
        if key != self.wire_key:
            self.wire_key = key
            self.wire_error = ""
            self.layout = None
            if self.inputs["round_wire"]:
                try:
                    self.layout = placed_wires(self.geometry, self.inputs, self.center, self.wire_slots)
                except ValueError as error:
                    self.wire_error = str(error)
        if self.inputs["round_wire"]:
            data["wires"] = self.layout
        return cad_buffers(data, 0., 0., mesh, coils=coils, wire_offset=self.center - origin)
