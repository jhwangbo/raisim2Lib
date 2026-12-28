"""Insulated wire packing and stranded-current loads for planar slot elements."""
from math import pi, sqrt

import numpy as np
from scipy.spatial import cKDTree

from .cad import inside
from .magnetic import COIL

LAYERS = ("Left first", "Right first", "Inner first", "Outer first")
PACKING = ("Staggered", "Square")
SHAPES = ("Round", "Square", "Rectangular")


def outline(triangles):
    """Boundary segments of one connected group of winding triangles in mm."""
    faces = triangles[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2, 2)
    _, nodes = np.unique(triangles.reshape(-1, 2), axis=0, return_inverse=True)
    keys = np.sort(nodes.reshape(-1, 3)[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1)
    _, index, count = np.unique(keys, axis=0, return_index=True, return_counts=True)
    return faces[index[count == 1]]


def coordinates(edges):
    length = np.linalg.norm(edges[:, 0] - edges[:, 1], axis=1)
    center = np.average(edges.mean(axis=1), axis=0, weights=length)
    if np.linalg.norm(center) < 1.e-8:
        raise ValueError("The slot must be offset from the rotation axis.")
    x, y = center / np.linalg.norm(center)
    axes = np.array([[-y, x], [x, y]])
    local = edges @ axes
    origin = (local.min(axis=(0, 1)) + local.max(axis=(0, 1))) / 2
    return local - origin, origin, axes


def fits(points, edges, clearance):
    valid = inside(points, edges)
    for a, b in edges:
        v = b - a
        u = np.clip((points - a) @ v / (v @ v), 0., 1.)
        dist2 = ((points - a - u[:, None] * v)**2).sum(axis=1)
        valid &= dist2 >= clearance**2 - 1.e-9
    return valid


def wall_interval(x, dx, dy, length, h, radius, half):
    """Project a wall swept by an insulated rectangle with a circular clearance margin."""
    ends = []
    for sign in (-1, 1):
        shift = sign * (np.sign(dx)*half[1] + radius*dx/length)
        t = np.clip((h + shift) / np.maximum(dy, 1.e-14), 0., 1.)
        t = np.where(dy == 0, sign*dx > 0, t)
        gap = np.maximum(0., abs(h - t*dy) - half[1])
        reach = half[0] + np.sqrt(np.maximum(0., radius**2 - gap**2))
        ends.append(x + dx*t + sign*reach)
    return ends


def row_limits(edges, rows, clearance, half=(0., 0.)):
    """Extreme legal wire centers on each scan line, including rounded corner clearances."""
    segments = edges.copy()
    reverse = segments[:, 0, 1] > segments[:, 1, 1]
    segments[reverse] = segments[reverse, ::-1]
    x, y = segments[:, 0].T
    dx, dy = (segments[:, 1] - segments[:, 0]).T
    length = np.hypot(dx, dy)
    left = np.full(len(rows), np.inf)
    right = np.full(len(rows), -np.inf)
    radius = clearance - half[1]
    gaps = []
    for i, row in enumerate(rows):
        h = row - y
        hit = (h > -clearance + 1.e-10) & (h < dy + clearance - 1.e-10)
        if not hit.any():
            continue
        start, stop = (end[hit] for end in wall_interval(x, dx, dy, length, h, radius, half))
        order = np.argsort(start)
        low = np.maximum.accumulate(stop[order])[:-1]
        high = start[order[1:]]
        for j in np.flatnonzero(low <= high + 1.e-10):
            gaps.append((i, low[j], high[j]))
    if gaps:
        index, low, high = np.array(gaps).T
        index = index.astype(int)
        interior = inside(np.column_stack([.5*(low + high), rows[index]]), edges)
        np.minimum.at(left, index[interior], low[interior])
        np.maximum.at(right, index[interior], high[interior])
    return left, right


def wall_layers(rows, left, right, pitch, stagger, count):
    """Grow two banks inward. Adjacent staggered rows are half a pitch apart."""
    banks = [[], []]
    layer = empty = 0
    while empty < (2 if stagger else 1) and min(map(len, banks)) < count:
        indices = np.arange(layer % 2, len(rows), 2) if stagger else np.arange(len(rows))
        available = indices[left[indices] <= right[indices] + 1.e-10]
        layer += 1
        empty += 1
        both = left[available] + pitch <= right[available] + 1.e-10
        single = (np.cumsum(~both) + (len(banks[0]) <= len(banks[1]))) % 2
        single[left[available] > 1.e-9] = 1
        single[right[available] < -1.e-9] = 0
        for k, (wall, sign) in enumerate(((left, 1), (right, -1))):
            selected = available[both | (single == k)][:count - len(banks[k])]
            if not len(selected):
                continue
            empty = 0
            x = wall[selected].copy()
            banks[k].extend(zip(x, rows[selected]))
            wall[selected] += sign*pitch
            if stagger:
                for shift in (-1, 1):
                    neighbor = selected + shift
                    valid = (neighbor >= 0) & (neighbor < len(rows))
                    j = neighbor[valid]
                    wall[j] = sign * np.maximum(sign*wall[j], sign*x[valid] + pitch*sqrt(.75))
    return banks


def fits_boxes(points, edges, half, liner):
    """Reject intersections with a slot wall, including notches between corners."""
    valid = inside(points, edges)
    for a, b in edges:
        if a[1] > b[1]:
            a, b = b, a
        dx, dy = b-a
        x, y = points.T
        low, high = wall_interval(a[0], dx, dy, np.hypot(dx, dy), y-a[1], liner, half)
        valid &= ((x <= low + 1.e-9) | (x >= high - 1.e-9) |
                  (y <= a[1]-half[1]-liner + 1.e-9) | (y >= b[1]+half[1]+liner - 1.e-9))
    return valid


def dimensions(d):
    if d.wireShape == "Round":
        return np.array([d.diameter, d.diameter])
    return np.array([d.wireWidth, d.wireWidth if d.wireShape == "Square" else d.wireHeight])


def pack(d, edges):
    count = d.turns * d.strands
    flat = d.wireShape != "Round"
    stagger = not flat and d.packing == PACKING[0]
    layer = LAYERS.index(d.layers)
    axis = layer // 2
    aligned = edges if not axis else edges[:, :, ::-1]
    size = dimensions(d) + 2*d.insulation
    pitch, spacing_y = size if not axis else size[::-1]
    clearance = spacing_y/2 + d.liner
    half = (pitch/2, spacing_y/2) if flat else (0., 0.)
    width, height = np.ptp(aligned.reshape(-1, 2), axis=0)
    if width*height / (pitch * spacing_y) > 100000 or count > 2048:
        raise ValueError("Wire grid too large. Use a larger gauge or fewer strands.")
    first = aligned[:, :, 1].max() - clearance
    last = aligned[:, :, 1].min() + clearance
    shift = (d.wireX, d.wireY)
    step = spacing_y / 2 if stagger else spacing_y
    best = 0
    layout = None
    slack = max(0., first - last + 1.e-9) % spacing_y
    slack = max(0., slack - 1.e-9)
    offsets = (slack/2, slack/4, 3*slack/4, 0., slack, spacing_y/2, spacing_y/4, 3*spacing_y/4)
    for offset in dict.fromkeys(offsets):
        rows = np.arange(first - offset, last - 1.e-9, -step)
        if not len(rows):
            continue
        left, right = row_limits(aligned, rows, clearance, half)
        left += max(0., shift[axis])
        right += min(0., shift[axis])
        # Favor long, closely spaced runs along the tooth faces. Rows
        # around a chamfer can leave a gap to the preceding wire.
        first_rows = np.flatnonzero(left + pitch <= right + 1.e-10)
        if stagger:
            first_rows = first_rows[first_rows % 2 == 0]
        first_rows = first_rows[:count]
        spacing = max(np.hypot(np.diff(rows[first_rows]), np.diff(side[first_rows])).max(initial=0.)
                      for side in (left, right))
        score = (spacing > spacing_y*sqrt(2) + 1.e-9, -len(first_rows), round(spacing, 7))
        if layout is not None and score >= best_score:
            continue
        banks = wall_layers(rows, left, right, pitch, stagger, count)
        best = max(best, 2*min(map(len, banks)))
        if min(map(len, banks)) < count:
            continue
        points = np.vstack(banks[::-1] if layer % 2 else banks)
        points[:, 1] += shift[1-axis]
        valid = (fits_boxes(points, aligned, half, d.liner) if flat
                 else fits(points, aligned, clearance))
        if valid.all():
            layout = points[:, ::-1] if axis else points
            best_score = score
            if len(first_rows) == min(count, int((first-last+1.e-9)/spacing_y)+1) and spacing <= spacing_y+1.e-9:
                break
    if layout is not None:
        return layout
    if any(shift):
        raise ValueError("Wire offset crosses the slot liner. Reduce the offsets.")
    raise ValueError(f"Need {2*count} wires per slot. This grid fits {best}. Reduce size or turns.")


def area(d):
    if d.wireShape == "Round":
        return d.strands * pi * d.diameter**2 / 4
    return d.strands * float(np.prod(dimensions(d)))


def tooth_profile(d, points, origin):
    """Rectangular outgoing bank in the frame of the tooth between adjacent slots."""
    if d.wireShape != "Rectangular" or d.span != 1 or d.layers != "Right first":
        return None
    outgoing, returning = np.split(points + origin, 2)
    if not np.allclose(outgoing, returning * [-1., 1.], atol=1.e-7, rtol=0):
        return None
    half = dimensions(d) / 2
    if outgoing[:, 0].min() < half[0] + d.insulation - 1.e-8:
        return None
    # A half turn about the tooth centerline must land on the mirrored return bank.
    angle = pi / d.slots
    c, s = np.cos(angle), np.sin(angle)
    corners = outgoing[:, None, ::-1] + rectangle(4) * half[::-1]
    profile = corners @ np.array([[c, -s], [s, c]])
    if -profile[:, :, 1].max() <= (s + c) * d.insulation:
        return None
    return profile


def cad_layout(d, data, slots, center):
    """Pack the actual contour of each assigned winding solid, in section coordinates."""
    n = 2 * d.turns * d.strands
    sides = 4 * (1 + d.mesh)
    if len(slots) * n * (sides + 1) > 60000:
        raise ValueError("Wire mesh exceeds 60,000 nodes. Reduce turns, strands or mesh level.")
    positions, bounds, groups, frames = [], [], [], []
    for contour, part, group in slots:
        try:
            local, origin, axes = coordinates(contour)
            positions.append((pack(d, local) + origin) @ axes.T)
            frames.append(axes * [1., -1.])
        except ValueError as error:
            raise ValueError(f"Slot {group + 1}: {error}") from error
        z = data["nodes"][data["faces"][data["parts"] == part], 2] - center[2]
        bounds.append((z.min(), z.max()))
        groups.append(group)
    layout = dict(xy=np.vstack(positions), bounds=np.repeat(bounds, n, axis=0),
                  slot=np.repeat(groups, n), bank=np.tile(np.repeat([0, 1], n//2), len(slots)),
                  insulation=d.insulation, sides=sides)
    if d.wireShape == "Round":
        layout["radius"] = d.diameter/2
    else:
        layout.update(half=dimensions(d)/2, frames=np.repeat(frames, n, axis=0))
    return layout


def directions(sides):
    angle = (np.arange(sides) + .5) * (2*pi / sides)
    return np.column_stack([np.cos(angle), np.sin(angle)])


def mesh_size(layout):
    # Leave a nanometre of separation at bare contacts so adjacent rings never share a vertex.
    size = layout["half"] if "half" in layout else layout["radius"]
    return size - max(0., 1.e-6 - layout["insulation"])


def rectangle(sides):
    corners = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])
    t = np.arange(sides//4) / (sides//4)
    return (corners[:, None] + (np.roll(corners, -1, axis=0)-corners)[:, None] * t[:, None]).reshape(-1, 2)


def insert_conductors(layout, points, start):
    """Insert strand centers and constrained bare-conductor polygons in the slot mesh."""
    xy, size, sides = layout["xy"], mesh_size(layout), layout["sides"]
    if "half" in layout:
        rings = xy[:, None] + (rectangle(sides)*size) @ layout["frames"].transpose(0, 2, 1)
        keep = np.ones(len(points), bool)
        for group in np.unique(layout["slot"]):
            ids = np.flatnonzero(layout["slot"] == group)
            transform = layout["frames"][ids[0]] / size
            tree = cKDTree(xy[ids] @ transform)
            keep &= tree.query(points @ transform, p=np.inf, distance_upper_bound=1.15)[0] > 1.15
        points = points[keep]
    else:
        points = points[cKDTree(xy).query(points)[0] > 1.15 * size]
        rings = xy[:, None] + size * directions(sides)
    ids = start + len(points) + len(xy) + np.arange(len(xy)*sides).reshape(-1, sides)
    edges = np.column_stack([ids.ravel(), np.roll(ids, -1, axis=1).ravel()])
    return np.vstack([points, xy, rings.reshape(-1, 2)]), edges


def conductor_elements(layout, centers, tags, groups):
    """Identify triangles inside each recovered polygon and leave slot voids nonconducting."""
    xy, size, sides = layout["xy"], mesh_size(layout), layout["sides"]
    candidates = np.flatnonzero(tags == COIL)
    if "half" in layout:
        nearest = np.full(len(candidates), -1)
        inside = np.zeros(len(candidates), bool)
        for group in np.unique(layout["slot"]):
            ids = np.flatnonzero(layout["slot"] == group)
            transform = layout["frames"][ids[0]] / size
            tree = cKDTree(xy[ids] @ transform)
            local = groups[candidates] == group
            distance, index = tree.query(centers[candidates[local]] @ transform, p=np.inf)
            inside[local] = distance <= 1.
            nearest[local] = ids[index]
    else:
        nearest = cKDTree(xy).query(centers[candidates])[1]
        delta = centers[candidates] - xy[nearest]
        unit = directions(sides)
        normals = (unit + np.roll(unit, 1, axis=0)) / 2
        inside = (delta @ normals.T).max(axis=1) <= size * (normals[0] @ normals[0])
    tags[candidates[~inside]] = 0
    strand = nearest[inside]
    if (len(np.unique(strand)) != len(xy)
            or np.any(groups[candidates[inside]] != layout["slot"][strand])):
        raise ValueError("Wire mesh crosses a slot boundary. Check winding solids and clearance.")
    return strand


def add_sources(side, d, winding, weight):
    """Apply equal strand currents to resolved CAD conductors or template line sources."""
    if side.cad:
        active = side.material == COIL
        layout = d.surfaces["wires"]
        strand = side.strand
        area = side.area[active]
        totals = np.bincount(strand, weights=area)
        loads = winding.sides[layout["bank"], layout["slot"]] * (weight / d.strands)
        nodal = loads[strand] * (area / (3 * totals[strand]))[:, None]
        np.add.at(side.source, side.tri[active], nodal[:, None, :])
        return
    profile = None
    for slot in range(d.slots):
        indices = side.tri[(side.groups == slot) & (side.material == COIL)]
        triangles = side.xy[indices] * 1000
        edges = outline(triangles)
        local, origin, axes = coordinates(edges)
        try:
            points = pack(d, local)
            positions = (points + origin) @ axes.T
        except ValueError as error:
            raise ValueError(f"Slot {slot + 1}: {error}") from error
        if slot == 0:
            profile = tooth_profile(d, points, origin)
        elif profile is not None:
            other = tooth_profile(d, points, origin)
            if other is None or not np.allclose(profile, other, rtol=0, atol=1.e-7):
                profile = None
        basis = np.linalg.inv(triangles[:, 1:] - triangles[:, :1])
        for batch in np.array_split(np.arange(len(positions)), 1 + len(indices)*len(positions)//150000):
            delta = positions[batch, None, :] - triangles[:, 0]
            uv = np.einsum("bti,tij->btj", delta, basis)
            shape = np.concatenate([1 - uv.sum(axis=2, keepdims=True), uv], axis=2)
            match = np.argmax(shape.min(axis=2), axis=1)
            values = shape[np.arange(len(batch)), match]
            if values.min() < -1.e-7:
                raise ValueError("Wire center falls outside the meshed slot.")
            loads = winding.sides[batch // (d.turns * d.strands), slot] * (weight / d.strands)
            np.add.at(side.source, indices[match], values[:, :, None] * loads[:, None, :])
    if profile is not None:
        side.turn_profile = profile
