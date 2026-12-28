"""Three-dimensional transient heat conduction on a RaiSim tetrahedral mesh."""
import os
import shutil
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import factorized

from .sections import slot_width


def mesher():
    root = Path(__file__).resolve().parents[2]
    name = "raisim_fem_mesher" + (".exe" if os.name == "nt" else "")
    sdk = Path(os.environ.get("RAISIM_SDK", root))
    override = os.environ.get("RAISIM_FEM_MESHER")
    candidates = [override] if override else [sdk / "raisim" / "bin" / name, shutil.which(name)]
    for path in candidates:
        if path and Path(path).is_file():
            return Path(path).resolve()
    raise ValueError("Set RAISIM_FEM_MESHER to the native raisim_fem_mesher executable.")


def sector_intervals(inner, outer, angle):
    # Limit chord sagitta to 5% of radial build, including thin large-diameter rings.
    half_step = np.arccos(1 - .05 * (outer - inner) / outer)
    return max(8, 2 * int(np.ceil(angle / (4 * half_step))))


def sector_radii(xy, pitch, intervals):
    """Map polygonal pitch coordinates back to their nominal circular radii."""
    step = pitch / intervals
    theta = np.arctan2(xy[..., 1], xy[..., 0])
    delta = (theta + pitch / 2) % step - step / 2
    return np.linalg.norm(xy, axis=-1) * np.cos(delta) / np.cos(step / 2)


def sector_surface(inner, outer, angle, length):
    """Extruded annular pitch with planar symmetry faces."""
    t = np.linspace(-angle / 2, angle / 2, sector_intervals(inner, outer, angle) + 1)
    vertices = [(r * np.cos(a), r * np.sin(a), z)
                for a in t for z in (0., length) for r in (inner, outer)]
    faces = []

    def quad(a, b, c, d):
        faces.extend([(a, b, c), (a, c, d)])

    for i in range(0, len(vertices) - 4, 4):
        quad(i, i + 4, i + 5, i + 1)
        quad(i + 2, i + 3, i + 7, i + 6)
        quad(i, i + 2, i + 6, i + 4)
        quad(i + 1, i + 5, i + 7, i + 3)
    quad(0, 1, 3, 2)
    i = len(vertices) - 4
    quad(i, i + 2, i + 3, i + 1)
    lines = ["RAISIM_FEM_SURFACE 2", f"{len(vertices)} {len(faces)}"]
    lines.extend(" ".join(map(str, v)) for v in vertices)
    lines.extend(f"{a} {b} {c} 1 {j // 2 + 1}" for j, (a, b, c) in enumerate(faces))
    return "\n".join(lines) + "\n"


def mesh_input(inner, outer, angle, length, level):
    edge = max((outer - inner) / 4, outer * angle / 9, length / 16) / (1 + .4 * (level - 1))
    return sector_surface(inner, outer, angle, length), edge


@lru_cache(maxsize=4)
def mesh(executable, inner, outer, angle, length, level):
    surface_text, edge = mesh_input(inner, outer, angle, length, level)
    with tempfile.TemporaryDirectory(prefix="raisim-motor-") as directory:
        source = Path(directory) / "pitch.rfs"
        target = Path(directory) / "pitch.mesh"
        source.write_text(surface_text, encoding="ascii")
        result = subprocess.run([str(executable), "--input", str(source), "--output",
                                 str(target), "--edge-length", str(edge), "--deterministic"],
                                cwd=directory, capture_output=True, timeout=60, text=True)
        if result.returncode:
            raise ValueError("RaiSim meshing failed. " + (result.stderr or result.stdout)[-400:])
        text = target.read_text(encoding="ascii")
    return parse_volume(text)


def parse_volume(text):
    vertices, cells = text.split("Vertices")[1].split("Tetrahedra")
    xyz = np.fromstring(vertices, sep=" ")[1:].reshape(-1, 4)[:, :3]
    tet = np.fromstring(cells.split("End")[0], sep=" ", dtype=int)[1:].reshape(-1, 5)
    return xyz, tet[:, :4] - 1


def surface(tet):
    # The mesher emits positive-volume tetrahedra. Sort only the lookup keys
    # so that the rendered boundary retains outward vertex order.
    faces = tet[:, [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]].reshape(-1, 3)
    _, first, counts = np.unique(np.sort(faces, axis=1), axis=0, return_index=True, return_counts=True)
    return faces[first[counts == 1]]


def mesh_parameters(d):
    radius = d.radius * .001
    housing = radius + (-1 if d.outer else 1) * (d.yoke + d.depth) * .001
    pitch = 2 * np.pi / d.slots
    length = d.stack * .001
    inner, outer = sorted((radius, housing))
    return inner, outer, pitch, length, d.mesh


def thermal(d, copper20, steel_loss, duty, volume=None):
    params = mesh_parameters(d)
    inner, outer, pitch, length, level = params
    radius = d.radius * .001
    housing = inner if d.outer else outer
    intervals = sector_intervals(inner, outer, pitch)
    xyz, tet = mesh(mesher(), *params) if volume is None else volume
    points = xyz[tet]
    edges = points[:, 1:] - points[:, :1]
    volume = np.abs(np.linalg.det(edges)) / 6
    center = points.mean(axis=1)
    depth = abs(sector_radii(center[:, :2], pitch, intervals) - radius) / (d.depth * .001)
    fraction = slot_width(d, depth * d.depth)
    slot = (depth < 1) & (abs(np.arctan2(center[:, 1], center[:, 0])) < pitch * fraction / 2)
    winding = slot & (depth > d.tip / 100)
    air = slot & ~winding
    if not winding.any() or slot.all():
        raise ValueError("Thermal mesh cannot resolve both materials. Increase mesh level.")
    # Linear tetrahedra, lumped capacity and Robin boundary. The slot composite
    # conducts better along the wire, the lamination pack better in-plane.
    grad = np.linalg.inv(edges).transpose(0, 2, 1)
    grad = np.concatenate([-grad.sum(axis=1, keepdims=True), grad], axis=1)
    iron = [d.ironK, d.ironK, 3. if d.laminated else d.ironK]
    conductivity = np.where(winding[:, None], [1.5, 1.5, d.wireK * d.fill / 100], iron)
    conductivity[air] = .026
    element = volume[:, None, None] * ((grad * conductivity[:, None]) @ grad.transpose(0, 2, 1))
    k = sparse.coo_matrix((element.ravel(), (np.repeat(tet, 4, axis=1).ravel(),
                                             np.tile(tet, (1, 4)).ravel())),
                          shape=(len(xyz), len(xyz))).tocsc()

    def distribute(values):
        return np.bincount(tet.ravel(), np.repeat(values * volume / 4, 4), minlength=len(xyz))

    slot_capacity = 1.e6 * (1.6 + (d.wireCapacity - 1.6) * d.fill / 100)
    capacity = distribute(np.where(air, 1200., np.where(winding, slot_capacity,
                                                        3.6e6 * d.ironDensity / 7650)))
    coil = distribute(winding) / volume[winding].sum()
    iron = distribute(~slot) / volume[~slot].sum()
    faces = surface(tet)
    f = xyz[faces]
    area = np.linalg.norm(np.cross(f[:, 1] - f[:, 0], f[:, 2] - f[:, 0]), axis=1) / 2
    end = np.ptp(f[:, :, 2], axis=1) < length * 1e-7
    sides = np.ptp(np.arctan2(f[:, :, 1], f[:, :, 0]), axis=1) < 1e-7
    r = sector_radii(f[:, :, :2], pitch, intervals).mean(axis=1)
    outside = abs(r - housing) < abs(r - radius)
    h = np.where(end, d.ends, np.where(sides, 0, np.where(outside, d.cooling, 10.)))
    convection = np.bincount(faces.ravel(), np.repeat(area * h / 3, 3), minlength=len(xyz))
    k += sparse.diags(convection, format="csc")
    rise = np.zeros(len(xyz))
    history = [[0., d.ambient, d.ambient, d.ambient]]
    time = 0.
    balance = 0.
    for duration, speed, load in duty:
        steps = max(10, int(np.ceil(80 * duration / sum(x[0] for x in duty))))
        dt = duration / steps
        solve = factorized(k + sparse.diags(capacity / dt, format="csc"))
        for _ in range(steps):
            copper = copper20 * load**2 * (1 + .01 * d.alpha * (d.ambient + coil @ rise - 20))
            core = steel_loss(speed, load)
            source = (copper * coil + core * iron) / d.slots
            new = solve(source + capacity / dt * rise)
            balance = max(balance, abs(source.sum() - convection @ new - capacity @ (new - rise) / dt))
            rise = new
            time += dt
            if not np.isfinite(rise).all() or rise.max() + d.ambient > 1500:
                raise ValueError("Predicted temperature exceeds 1500 °C. Reduce load or run time.")
            history.append([time, *(d.ambient + np.array([coil @ rise, iron @ rise, rise.max()]))])
    return dict(nodes=xyz * 1000, faces=faces, temperature=rise + d.ambient,
                tetrahedra=len(tet), history=history, balance=balance * d.slots,
                volume=volume.sum() * d.slots, peak=max(row[3] for row in history))
