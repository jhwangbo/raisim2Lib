"""Finite-volume magnetostatics on a periodic cylindrical grid, in SI units."""
import numpy as np
from scipy import sparse
from scipy.spatial import cKDTree

from .magnetic import COIL, FIELD, IRON, MU0, NORTH, SOUTH


def centers(edges):
    return (edges[1:] + edges[:-1]) * .5


def grid(machine):
    d = machine.d
    level = d.grid3D
    inner, outer = sorted((machine.s, machine.r), key=lambda side: side.radius)
    r0, r1 = inner.iron_end, outer.iron_end
    gap = .5 * (inner.radius + outer.radius)
    # Resolve the gap, back iron and pole/slot boundaries independently of the air box.
    radii = [np.linspace(0, r0, 5), np.linspace(inner.radius, outer.radius, 2 * level + 1),
             r1 * np.array([1., 1.06, 1.2, 1.5, 2.])]
    for side in (inner, outer):
        if d.cad:
            radii.append(np.linspace(side.radius, side.iron_end, level * 10 + 1))
        else:
            if side.rotor:
                depths = [(d.bridge if d.kind == "buried" else 0., 1), (d.height, 3), (d.back, 2)]
            else:
                tip, ramp = d.depth * d.tip / 100, d.depth * d.shoulder / 100
                depths = [(tip, 1), (ramp, 2), (d.depth-tip-ramp, 4), (d.yoke, 2)]
            start = side.radius
            for thickness, count in depths:
                end = start + side.sign * thickness * .001
                radii.append(np.linspace(start, end, count * level + 1))
                start = end
    r = np.unique(np.round(np.concatenate(radii), 12))
    mid = np.asarray(d.surfaces["midplanes"] if d.cad else (0., 0.)) * .001
    lengths = np.array([d.stack * .001, machine.rotor_length])
    bounds = mid[:, None] + lengths[:, None] * [-.5, .5]
    tips = np.unique(np.round(bounds.ravel(), 10))
    # Discard slivers caused by mismatched CAD tolerances at nominally flush ends.
    tips = tips[np.r_[True, np.diff(tips) > min(lengths) * .001]]
    air = r1 * np.array([.04, .12, .35, 1.])
    z = [tips[0] - air[::-1], tips[-1] + air]
    for a, b in zip(tips, tips[1:]):
        intervals = max(1, int(np.ceil(6 * level * (b-a) / max(lengths))))
        if a >= max(bounds[:, 0]) - 1.e-9 and b <= min(bounds[:, 1]) + 1.e-9:
            intervals = max(intervals, 4 * level)
        z.append(a + (b-a) * .5 * (1 - np.cos(np.linspace(0, np.pi, intervals+1))))
    z = np.unique(np.round(np.concatenate(z), 10))
    n = max(144, 12 * d.slots, 12 * d.poles) * level
    if n * (len(z)-1) * (len(r)-1) > 650000:
        raise ValueError("3D magnetic grid exceeds 650,000 cells. Reduce the volume grid level.")
    return r, z, n, bounds, gap


def sample(side, potential, xy, d):
    """Locate polar cells in the actual section, including imported regions."""
    active = side.material != 0
    if side.cad and not side.rotor and d.round_wire:
        active |= side.groups >= 0
    ids = np.flatnonzero(active)
    p = side.xy[side.tri[ids]]
    center = p.mean(axis=1)
    radius = np.linalg.norm(p - center[:, None], axis=2).max(axis=1)
    hits = cKDTree(xy).query_ball_point(center, radius)
    i = np.repeat(np.arange(len(ids)), [len(v) for v in hits])
    j = np.array([v for row in hits for v in row], int)
    basis = np.linalg.inv(p[:, 1:] - p[:, :1])
    uv = np.einsum("ij,ijk->ik", xy[j] - p[i, 0], basis[i])
    inside = (uv.min(axis=1) >= -1e-9) & (uv.sum(axis=1) <= 1+1e-9)
    inside &= (np.linalg.norm(xy[j], axis=1) - side.radius) * side.sign >= 0
    cells, elements = j[inside], ids[i[inside]]
    tag = np.zeros(len(xy), np.int8)
    tag[cells] = side.material[elements]
    mu = np.ones(len(xy))
    mu[tag == IRON] = d.mu
    mu[(tag == NORTH) | (tag == SOUTH)] = d.magMu
    if d.nonlinear:
        b = np.linalg.norm(side.flux(potential), axis=1)
        active = side.steel[elements] & (b[elements] > d.knee)
        v = b[elements[active]]
        mu[cells[active]] = 1 / (1/d.mu + .25 * (v-d.knee)**2 / v)
    if not np.any(tag == IRON) or (side.rotor and d.kind in ("surface", "buried")
                                  and not (np.any(tag == NORTH) and np.any(tag == SOUTH))):
        raise ValueError("Volume grid missed an active region. Increase the volume grid level.")
    element_groups = side.groups
    if side.rotor and d.kind == "wound":
        element_groups = (side.groups - (side.offset < 0)) % side.count
    groups = np.full(len(xy), -1, int)
    groups[cells] = element_groups[elements]
    if side.rotor and d.kind in ("surface", "buried"):
        if len(np.unique(groups[(tag == NORTH) | (tag == SOUTH)])) != side.count:
            raise ValueError("Volume grid missed a magnet. Increase the volume grid level.")
    return tag, mu, groups, element_groups


def winding_loads(side, amplitudes, xy, tag, groups, element_groups):
    """Conserve integrated nodal currents separately within each winding."""
    material = FIELD if side.rotor else COIL
    current = side.source @ amplitudes
    winding = side.material == material
    nodes = np.full(len(current), -1, int)
    nodes[side.tri[winding]] = element_groups[winding, None]
    loads = np.zeros(len(xy))
    # The polar grid can miss thin strands. Project onto the slot without changing material labels.
    eligible = tag == material
    if side.cad and not side.rotor:
        eligible |= (tag == 0) & (groups >= 0)
    for group in range(side.count):
        cells = np.flatnonzero(eligible & (groups == group))
        if not len(cells):
            raise ValueError(f"Volume grid missed winding {group+1}. Increase the volume grid level.")
        active = (nodes == group) & (current != 0)
        nearest = cKDTree(xy[cells]).query(side.xy[active])[1]
        np.add.at(loads, cells[nearest], current[active])
    return loads


def current_field(loads, r):
    """Impressed H with the prescribed axial curl. Truncation in z closes the end sheets."""
    n = loads.shape[1]
    # Split off any azimuthal mean to preserve periodicity at each radius.
    mean = loads.mean(axis=1, keepdims=True)
    hr = -np.cumsum(loads - mean, axis=1) + .5 * (loads - mean)
    hr -= hr.mean(axis=1, keepdims=True)
    ht = np.cumsum(mean, axis=0) - .5 * mean
    return hr / np.diff(r)[:, None], ht / (centers(r)[:, None] * (2*np.pi/n))


def potential_solve(shape, links, cancelled):
    """Enforce zero net normal flux per cell with insulated distant boundaries."""
    rows, cols, conductance, source = [np.concatenate(v) for v in zip(*links)]
    count = int(np.prod(shape))
    rhs = np.bincount(cols, conductance * source, count) - np.bincount(rows, conductance * source, count)
    off = sparse.coo_matrix((-conductance, (rows, cols)), shape=(count, count)).tocsr()
    off = off + off.T
    diagonal = -np.asarray(off.sum(axis=1)).ravel()
    off.setdiag(diagonal)
    # The constant nullspace is orthogonal to the conservative RHS.
    x = np.zeros(count)
    residual = rhs.copy()
    direction = residual / diagonal
    norm = initial = residual @ direction
    for iteration in range(6001):
        if norm <= 1.e-16 * initial:
            return x, iteration, float(np.sqrt(norm / initial)) if initial else 0.
        if iteration % 32 == 0 and cancelled and cancelled():
            raise InterruptedError("Cancelled")
        y = off @ direction
        alpha = norm / (direction @ y)
        x += alpha * direction
        residual -= alpha * y
        update = residual / diagonal
        next_norm = residual @ update
        direction = update + (next_norm / norm) * direction
        norm = next_norm
    raise ValueError("3D flux balance did not converge. Check dimensions or reduce the volume grid.")


def magnetic_volume(machine, electrical, cycles, currents, cancelled):
    d = machine.d
    angle = electrical / cycles
    r, z, n, bounds, gap = grid(machine)
    theta = (np.arange(n)+.5) * (2*np.pi/n)
    rc, zc = centers(r), centers(z)
    shape = (len(zc), len(rc), n)
    tags = np.zeros(shape, np.int8)
    mu = np.ones(shape)
    hr, ht = np.zeros(shape), np.zeros(shape)
    potentials = machine.solve(angle, currents)[2:4] if d.nonlinear else (None, None)
    for side, extent, potential in zip((machine.s, machine.r), bounds, potentials):
        offset = angle if side.rotor else 0.
        positions = (rc[:, None] * np.exp(1j * (theta-offset))).ravel()
        xy = np.column_stack([positions.real, positions.imag])
        tag, permeability, groups, element_groups = sample(
            side, None if potential is None else potential[:, 0], xy, d)
        active = (zc >= extent[0]) & (zc <= extent[1])
        tags[active] += tag.reshape(shape[1:])
        mu[active] *= permeability.reshape(shape[1:])
        if not side.rotor or d.kind == "wound":
            loads = winding_loads(side, np.ones(1) if side.rotor else currents, xy, tag,
                                  groups, element_groups)
            radial, tangential = current_field(loads.reshape(shape[1:]), r)
            hr[active] += radial
            ht[active] += tangential
    br = d.br * (1 + .01 * d.brSlope * (d.magTemp - 20))
    hr += np.where(tags == NORTH, br, np.where(tags == SOUTH, -br, 0.)) / mu
    dr = np.diff(r)[None, :, None]
    dz = np.diff(z)[:, None, None]
    ds = rc[None, :, None] * (2*np.pi/n)
    cells = np.arange(tags.size).reshape(shape)
    links, areas = [], []
    for axis, (width, area, impressed) in enumerate(((dz, dr*ds, 0.), (dr, dz*r[None, 1:-1, None]*(2*np.pi/n), hr),
                                                   (ds, dr*dz, ht))):
        a = cells.ravel() if axis == 2 else np.take(cells, np.arange(shape[axis]-1), axis).ravel()
        b = np.roll(cells, -1, axis=axis).ravel()[a]
        area = np.broadcast_to(area, (shape[0], shape[1] - int(axis == 1), n)).ravel()[:len(a)]
        reluctance = (.5 * width / mu).ravel()
        source = (.5 * width * impressed)
        source = np.broadcast_to(source, shape).ravel()
        links.append((a, b, area / (reluctance[a]+reluctance[b]), source[a]+source[b]))
        areas.append(area)
    phi, iterations, residual = potential_solve(shape, links, cancelled)
    values = []
    for (a, b, g, src), area in zip(links, areas):
        face = (src + phi[a] - phi[b]) * (g/area)
        center = np.zeros(tags.size)
        center[a] += .5 * face
        center[b] += .5 * face
        values.append(center.reshape(shape))
    axial, radial, tangent = values
    magnitude = np.sqrt(axial**2 + radial**2 + tangent**2)
    steel = tags == IRON
    volumes = np.broadcast_to(dr*ds*dz, shape)
    gap_cells = slice(np.searchsorted(r, gap-1.e-12)-1, np.searchsorted(r, gap-1.e-12)+1)

    def rms(b):
        return np.sqrt((b[:, gap_cells]**2).mean(axis=(1, 2)))

    profile = dict(z_mm=zc*1000, radial_T=rms(radial), axial_T=rms(axial))
    return dict(cells=tags.size, iterations=iterations, residual=residual, degrees=np.rad2deg(electrical),
                steelModel="Frozen secant" if d.nonlinear else "Linear",
                peak=magnitude[steel].max(), axialPeak=abs(axial[steel]).max(),
                aboveKneePct=100*volumes[steel & (magnitude > d.knee)].sum()/volumes[steel].sum(),
                scale=max(1e-9, float(np.percentile(magnitude[steel], 99.))),
                axialScale=max(1e-9, float(np.percentile(abs(axial[tags != 0]), 99.))),
                profile=profile, radii=r*1000, z=z*1000, material=tags,
                radial=radial.astype(np.float32), tangent=tangent.astype(np.float32),
                axial=axial.astype(np.float32), magnitude=magnitude.astype(np.float32))
