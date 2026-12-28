"""Surface geometry for Rayrai. All positions are in millimetres."""
from math import pi

import numpy as np

from .magnetic import COIL

# Linear vertex colours. Tags follow the material IDs in the magnetic mesh.
MATERIALS = np.array([[0., 0., 0.], [.22, .278, .345], [.63, .17, .036],
                      [.83, .065, .095], [.038, .23, .76], [.83, .36, .065]])
PALETTE = np.array([[.018, .033, .20], [.024, .16, .68], [.018, .52, .80],
                    [.035, .70, .48], [.87, .84, .11], [1., .30, .036], [.84, .025, .065]])


def heat(t):
    u = np.clip(t, 0., 1.) * (len(PALETTE) - 1)
    i = np.minimum(u.astype(int), len(PALETTE) - 2)
    return PALETTE[i] + (PALETTE[i + 1] - PALETTE[i]) * (u - i)[..., None]


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-16)


def triangles(p, color, scalar, tag, normals=None):
    if normals is None:
        normals = unit(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]))[:, None]
    v = np.empty((*p.shape[:2], 11), np.float32)
    v[:, :, :3] = p
    v[:, :, 3:6] = normals
    v[:, :, 6:9] = color
    v[:, :, 9] = scalar
    v[:, :, 10] = tag
    return v.reshape(-1, 11)


def rectangular_turns(d, ends, section):
    """Sweep nested bend envelopes from the solved slot positions, excluding lead crossovers."""
    profile = ends["profile"]
    slots = d["slots"]
    x, y = profile.transpose(2, 0, 1)
    if section:
        corners = np.stack((x, y, np.zeros_like(x)), axis=-1)
        top = corners[:, [0, 1, 2, 0, 2, 3]]
        other = corners[:, [0, 2, 1, 0, 3, 2]] * [1., -1., 1.]
        faces = np.concatenate((top, other), axis=1).reshape(-1, 3, 3)
    else:
        z = (d["stack"] + max(0., ends["meanLength"] - ends["meanArc"])) / 2
        steps = min(20, max(6, 6000 // (len(profile) * slots)))
        t = np.linspace(0, pi, steps + 1)[:, None, None]
        crown = np.stack((np.broadcast_to(x, (len(t), *x.shape)),
                          y * np.cos(t), z - y * np.sin(t)), axis=-1)
        rings = np.concatenate((crown, crown[::-1] * [1., 1., -1.]))
        a = np.arange(rings.size // 3).reshape(rings.shape[:-1])
        b = np.roll(a, -1, axis=2)
        c, e = np.roll(b, -1, axis=0), np.roll(a, -1, axis=0)
        indices = np.stack((a, b, c, a, c, e), axis=-1).reshape(-1, 3)
        faces = rings.reshape(-1, 3)[indices]
    vertices = triangles(faces, MATERIALS[COIL], -1., COIL)
    result = np.empty((slots, len(vertices), 11), dtype=np.float32)
    for i, angle in enumerate((np.arange(slots) + .5) * (2*pi/slots)):
        c, s = np.cos(angle), np.sin(angle)
        rotation = np.array([[c, s], [-s, c]], dtype=np.float32)
        result[i] = vertices
        result[i, :, :2] = vertices[:, :2] @ rotation
        result[i, :, 3:5] = vertices[:, 3:5] @ rotation
    return result.reshape(-1, 11)


def end_turns(d):
    """Representative bundled turns joining both sides of each coil."""
    count = d["slots"]
    pitch = 2 * pi / count
    direction = -1 if d["outer"] else 1
    start = d["depth"] * (d["tip"] + .5 * d["shoulder"]) / 100
    height = d["depth"] - start - .5 * d["fillet"]
    mid = d["radius"] + direction * (start + height / 2)
    gap = pitch * d["width"] / 100
    strands = min(7, d["turns"])
    spacing = min(.87 * height / strands, mid * gap * .36)
    radius = mid + spacing * (np.arange(strands) - (strands - 1) * .5)
    t = np.linspace(0, pi, 21)
    # Angular offset keeps the two bundles landing in each slot separate.
    theta = gap / 4 + .5 * (d["span"] * pitch - gap / 2) * (1 - np.cos(t))
    theta = theta + pitch * np.arange(count)[:, None, None]
    r = radius[None, :, None]
    height = min(.33 * mid, .32 * pitch * mid * d["span"]) + spacing
    z = d["stack"] / 2 + height * np.sin(t)
    x, y, z = np.broadcast_arrays(r * np.cos(theta), r * np.sin(theta), z)
    axis = np.stack([x, y, z], axis=-1)
    tangent = unit(np.gradient(axis, axis=2))
    radial = unit(axis * [1., 1., 0.])
    side = np.cross(tangent, radial)
    phi = np.arange(10)[:, None] * (2 * pi / 10)
    normal = radial[..., None, :] * np.cos(phi) + side[..., None, :] * np.sin(phi)
    pts = axis[..., None, :] + .46 * spacing * normal
    indices = np.arange(np.prod(pts.shape[:-1])).reshape(pts.shape[:-1])
    a, b = indices[:, :, :-1], indices[:, :, 1:]
    c, e = np.roll(a, -1, axis=3), np.roll(b, -1, axis=3)
    faces = np.stack([a, c, b, b, c, e], axis=-1).reshape(-1, 3)
    tint = (.46 + .54 * np.sin(t)**.5)[None, None, :, None]
    tint = np.broadcast_to(tint, pts.shape[:-1]).ravel()[faces, None]
    top = triangles(pts.reshape(-1, 3)[faces], tint * [.94, .245, .045], -1., COIL,
                    normal.reshape(-1, 3)[faces])
    bottom = top.reshape(-1, 3, 11)[:, ::-1].copy().reshape(-1, 11)
    bottom[:, [2, 5]] *= -1
    return np.vstack([top, bottom])


def isolines(points, values, step, count, reference):
    """Intersect linear Az triangles with evenly spaced contour levels."""
    if step < 1e-14:
        return []
    lines = []
    low, high = values.min(axis=1), values.max(axis=1)
    for level in reference + step * np.arange(1-count, count):
        active = (low <= level) & (high > level)
        if not active.any():
            continue
        v, p = values[active], points[active]
        i, j = np.nonzero((v <= level) != (np.roll(v, -1, axis=1) <= level))
        k = (j + 1) % 3
        weight = (level - v[i, j]) / (v[i, k] - v[i, j])
        lines.append(p[i, j] + weight[:, None] * (p[i, k] - p[i, j]))
    return lines


class Stack:
    def __init__(self, side, field=False):
        mask = side["material"] != 0
        if field:
            # Include interpole air but omit the artificial far field.
            radii = np.linalg.norm(side["nodes"][side["triangles"]], axis=2)
            edge = side["edge"]
            if edge > side["radius"]:
                mask |= radii.max(axis=1) <= edge + 1.e-6
            else:
                mask |= radii.min(axis=1) >= edge - 1.e-6
        self.tag = side["material"][mask]
        self.xy = side["nodes"]
        self.faces = side["triangles"][mask].copy()
        p = self.xy[self.faces]
        u, v = p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]
        det = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
        if np.any(det < 0):
            self.faces[det < 0] = self.faces[det < 0, ::-1]
        self.weights = np.abs(det)
        self.local = self.faces + len(self.xy) * self.tag[:, None]
        self.inverse = np.linalg.inv(self.xy[self.faces[:, 1:]] - self.xy[self.faces[:, :1]])
        edges = self.faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
        _, first, count = np.unique(np.sort(edges, axis=1), axis=0, return_index=True,
                                    return_counts=True)
        index = first[count == 1]
        self.rim = edges[index]
        self.owner = index // 3

    def draw(self, potential, angle, length, offset, field, peak, step, mesh, section,
             smooth=True, count=7, reference=0., knee=None):
        xy = self.xy
        if angle:
            c, s = np.cos(angle), np.sin(angle)
            xy = xy @ np.array([[c, s], [-s, c]])
        vector = np.einsum("ijk,ik->ij", self.inverse,
                           potential[self.faces[:, 1:]] - potential[self.faces[:, :1]])
        flux = np.linalg.norm(vector, axis=1)
        colors = heat(flux / max(peak, 1e-12)) if field else MATERIALS[self.tag]
        color = colors[:, None]
        if knee is not None:
            colors = np.where((self.tag == 1)[:, None], [.12, .21, .32], [.035, .05, .08])
            colors[(self.tag == 1) & (flux > knee)] = [1., .04, .08]
            color = colors[:, None]
        elif smooth and field:
            # Recover nodal gradients only within the same material.
            indices = self.local.ravel()
            weights = np.bincount(indices, np.repeat(self.weights, 3))[self.local]
            averaged = [np.bincount(indices, np.repeat(g * self.weights, 3))[self.local] / weights
                        for g in vector.T]
            color = heat(np.hypot(*averaged) / max(peak, 1e-12))
        top = np.column_stack([xy, np.full(len(xy), offset + length / 2)])
        p = top[self.faces]
        faces = [triangles(p, color, flux[:, None], self.tag[:, None])]
        lines = []
        if mesh:
            lines.append(p[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 3))
        if step and not mesh:
            lines += isolines(p, potential[self.faces], step, count, reference)
        if not section:
            base = top - [0., 0., length]
            faces.append(triangles(base[self.faces[:, ::-1]], color[:, ::-1], flux[:, None],
                                   self.tag[:, None]))
            wall = np.concatenate([base[self.rim], top[self.rim]], axis=1)
            if field:
                q = wall[:, [0, 1, 2, 1, 3, 2]].reshape(-1, 3, 3)
                owner = np.repeat(self.owner, 2)
                faces.append(triangles(q, colors[owner, None], flux[owner, None], self.tag[owner, None]))
            else:
                # Shade each exposed lamination analytically to avoid coplanar lines.
                layers = min(34, max(6, round(length / 1.35)))
                profile = np.arange(layers * 2 + 1) * (.5 / layers)
                ribbon = wall[:, None, :2] + profile[None, :, None, None] * [0., 0., length]
                index = np.arange(ribbon.size // 3).reshape(-1, len(profile), 2)[:, :-1, 0]
                index = index[:, :, None] + [0, 1, 2, 1, 3, 2]
                q = ribbon.reshape(-1, 3)[index].reshape(-1, 3, 3)
                owner = np.repeat(self.owner, 4 * layers)
                shade = np.array([.65, .65, 1., .65, 1., 1., 1., 1., .65, 1., .65, .65])
                shade = np.tile(shade, len(wall) * layers).reshape(-1, 3, 1)
                faces.append(triangles(q, colors[owner, None] * shade,
                                       flux[owner, None], self.tag[owner, None]))
        if mesh or step:
            for edge in lines:
                edge[:, 2] += .002 * np.max(abs(xy))
        return faces, lines


def gap_strip(result, frame):
    """Zip the two independent periodic traces for continuous section contours."""
    coordinates, values, angles = [], [], []
    for key in ("stator", "rotor"):
        side = result[key]
        n = side["boundary"]
        xy = side["nodes"][:n]
        if key == "rotor":
            c, s = np.cos(frame["angle"]), np.sin(frame["angle"])
            xy = xy @ np.array([[c, s], [-s, c]])
        order = np.argsort(np.arctan2(xy[:, 1], xy[:, 0]))
        coordinates.append(xy[order])
        values.append(frame[key][:n][order])
        angles.append(np.arctan2(xy[order, 1], xy[order, 0]))
    m = len(angles[0])
    faces = []
    for i, a in enumerate(angles):
        k = np.arange(len(a)) + (m if i else 0)
        other = np.searchsorted(angles[1-i], a, side="right" if i else "left") - 1
        faces.append(np.column_stack([np.roll(k, 1), k, other % len(angles[1-i]) + (0 if i else m)]))
    tri = np.vstack(faces)
    return Stack(dict(material=np.zeros(len(tri), int), nodes=np.vstack(coordinates),
                      triangles=tri, edge=0., radius=1.), True), np.concatenate(values)


def strand_buffers(layout, offset, mesh):
    """Closed straight winding sides with bare metal faces and a separate enamel rim."""
    from .wires import directions, rectangle
    xy = layout["xy"]
    flat = "half" in layout
    radius = np.r_[layout["half"], 0.] if flat else np.full(3, layout["radius"])
    outer = radius + layout["insulation"]
    sides = 4 if flat else max(12, layout["sides"])
    unit = rectangle(sides) if flat else directions(sides)
    ring = np.column_stack([unit, np.zeros(sides)])
    vertices = np.vstack([ring*outer, ring*outer, ring*radius, ring*radius, np.zeros((2, 3))])
    vertices[sides:2*sides, 2] = vertices[3*sides:4*sides, 2] = vertices[-1, 2] = 1
    a = np.arange(sides)
    b = np.roll(a, -1)
    walls = np.column_stack([a, b, a+sides, b, b+sides, a+sides]).reshape(-1, 3)
    faces = [walls]
    if flat:
        normals = [np.repeat((ring[a]+ring[b])[:, None]*.5, 6, axis=1).reshape(-1, 3, 3)]
    else:
        normals = [ring[walls % sides]]
    tint = [np.full(len(walls), .75)]
    rim = np.column_stack([a+2*sides, a, b, a+2*sides, b, b+2*sides]).reshape(-1, 3)
    for end in (0, 1):
        disk = np.column_stack([np.full(sides, 4*sides+end), a+(2+end)*sides, b+(2+end)*sides])
        cap = np.vstack([disk, rim + end*sides]) if layout["insulation"] else disk
        faces.append(cap if end else cap[:, ::-1])
        normals.append(np.broadcast_to([0., 0., 2*end-1], (len(cap), 3, 3)))
        tint.append(np.where(np.arange(len(cap)) < sides, 1., .23))
    indices = np.vstack(faces).ravel()
    palette = np.array([[.98, .33, .065], [.04, .52, .49]], np.float32)
    out = np.empty((len(xy), len(indices), 11), np.float32)
    out[:, :, :3] = vertices[indices]
    out[:, :, 3:6] = np.vstack(normals).reshape(-1, 3)
    if flat:
        rotation = layout["frames"].transpose(0, 2, 1)
        out[:, :, :2] = vertices[indices, :2] @ rotation
        out[:, :, 3:5] = out[:, :, 3:5] @ rotation
    out[:, :, :2] += (xy + offset[:2])[:, None, :]
    bounds = layout["bounds"]
    out[:, :, 2] *= bounds[:, 1:] - bounds[:, :1]
    out[:, :, 2] += bounds[:, :1] + offset[2]
    out[:, :, 6:9] = palette[layout["bank"], None]
    out[:, :, 6:9] *= np.repeat(np.concatenate(tint), 3)[:, None]
    out[:, :, 9] = 2*radius[0]
    out[:, :, 10] = (10 if flat else 8) + layout["bank"][:, None]
    lines = np.empty((0, 3), np.float32)
    if mesh:
        segments = np.column_stack([a, b, a+sides, b+sides, a, a+sides]).ravel()
        lines = np.broadcast_to(vertices[segments], (len(xy), len(segments), 3)).astype(np.float32)
        if flat:
            lines[:, :, :2] = vertices[segments, :2] @ rotation
        lines[:, :, :2] += (xy + offset[:2])[:, None, :]
        lines[:, :, 2] *= bounds[:, 1:] - bounds[:, :1]
        lines[:, :, 2] += bounds[:, :1] + offset[2]
    return out.reshape(-1, 11), lines.reshape(-1, 3)


def cad_buffers(data, angle, distance, mesh, rotor=True, stator=True, focus=-1, isolate=False,
                coils=True, wire_offset=(0., 0., 0.)):
    part = data["parts"]
    tags = data["tags"][part]
    moving = np.isin(np.take(data["roles"], part), [2, 4])
    visible = np.where(moving, rotor, stator)
    if not coils or "wires" in data:
        visible &= tags != COIL
    if isolate and focus >= 0:
        visible &= part == focus
    points = data["nodes"][data["faces"][visible]]
    moving = moving[visible]
    if angle:
        c, s = np.cos(angle), np.sin(angle)
        points[moving, :, :2] = points[moving, :, :2] @ np.array([[c, s], [-s, c]])
    points[:, :, 2] += np.where(moving, -distance, distance)[:, None]
    colors = MATERIALS[tags[visible]].copy()
    colors[tags[visible] == 0] = [.32, .35, .40]
    colors[part[visible] == focus] = [1., .52, .03]
    faces = triangles(points, colors[:, None], data["ids"][part[visible], None], 7)
    lines = points[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 3) if mesh else np.empty((0, 3))
    if stator and coils and data.get("wires") is not None:
        strands, edges = strand_buffers(data["wires"], np.add(wire_offset, [0., 0., distance]), mesh)
        faces = np.vstack([faces, strands])
        if mesh:
            lines = np.vstack([lines, edges])
    return faces, np.ascontiguousarray(lines, np.float32)


def volume_buffers(data, layer, section, axial, mesh):
    """Extract exposed faces of the cutaway or an axial plane through the air box."""
    tags, r, z = data["material"], data["radii"], data["z"]
    scalar = abs(data["axial"]) if axial else data["magnitude"]
    limit = data["axialScale" if axial else "scale"]
    n = tags.shape[2]
    active = tags != 0
    if section:
        active[:] = False
        active[layer] = True
    else:
        active[:, :, 3*n//4:] = False
    surfaces, edges = [], []
    # Coordinates use z, radius, angle in right-handed cyclic order.
    for axis in range(1 if section else 3):
        for sign in ([1] if section else [1, -1]):
            adjacent = np.roll(active, -sign, axis=axis)
            if axis != 2:
                border = [slice(None)] * 3
                border[axis] = -1 if sign > 0 else 0
                adjacent[tuple(border)] = False
            mask = active & ~adjacent
            if not mask.any():
                continue
            corners = np.zeros((4, 3), int)
            corners[:, axis] = int(sign > 0)
            corners[[1, 2], (axis+1) % 3] = 1
            corners[[2, 3], (axis+2) % 3] = 1
            k, i, j = (np.argwhere(mask)[:, None, :] + corners[None, ::sign]).transpose(2, 0, 1)
            xy = r[i] * np.exp(2j*np.pi*j/n)
            height = np.full_like(xy.real, (z[layer]+z[layer+1])*.5) if section else z[k]
            q = np.stack([xy.real, xy.imag, height], axis=-1)
            if mesh:
                edges.append(q[:, [0, 1, 1, 2, 2, 3, 3, 0]].reshape(-1, 3))
            tri = q[:, [0, 1, 2, 0, 2, 3]].reshape(-1, 3, 3)
            valid = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1) > 1e-14
            values = np.repeat(scalar[mask], 2)[valid, None]
            surfaces.append(triangles(tri[valid], heat(values / limit), values,
                                      np.repeat(tags[mask], 2)[valid, None]))
    return surfaces, edges


class Scene:
    def __init__(self, project, result):
        self.project = project
        self.result = result
        self.ends = result.get("coilEnds")
        stator = result["stator"]
        if self.ends is not None:
            stator = dict(stator, material=np.where(stator["material"] == COIL, 0, stator["material"]))
        self.stacks = [Stack(stator), Stack(result["rotor"])]
        self.fields = [Stack(result[k], True) for k in ("stator", "rotor")]
        self.turns = None
        self.cut_turns = None
        self.assembly = result.get("cad")

    def thermal(self, mesh):
        data = self.result["thermal"]
        p = data["nodes"][data["faces"]].copy()
        values = data["temperature"]
        t = values[data["faces"]]
        color = heat((t - values.min()) / max(np.ptp(values), 1e-10))
        normal = unit(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]))
        lines = [(p + .005 * normal[:, None])[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 3)] if mesh else []
        return [triangles(p, color, t, 6, normal[:, None])], lines

    def buffers(self, mode, frame, explode, mesh, contours, section, rotor, stator, coils, smooth=True,
                count=7, scale=1., highlight=False, layer=0, slice_view=False, axial=False):
        lines, solids = [], []
        if mode == 5:
            solids, lines = volume_buffers(self.result["magnetic3D"], layer, slice_view, axial, mesh)
        elif mode == 2:
            solids, lines = self.thermal(mesh)
        else:
            # The Parts controls require at least one visible side, including during playback.
            if not (rotor or stator):
                rotor = stator = True
            f = self.result["frames"][frame]
            field = mode == 1
            knee = self.result["saturation"]["knee"] if field and highlight else None
            lengths = (0., 0.) if section else (self.result["statorStack"], self.result["rotorStack"])
            distance = max(lengths) * explode * .8
            if "cad" in self.result and not field and not section:
                return cad_buffers(self.assembly, f["angle"], distance, mesh, rotor, stator, coils=coils)
            peak = self.result["peak"] * scale
            potentials = [f["stator"], f["rotor"]]
            low, high = min(map(np.min, potentials)), max(map(np.max, potentials))
            reference = .5 * (high + low)
            step = ((high-low) / (2 * count)
                    if contours and field and not mesh else 0.)
            stacks = self.fields if field else self.stacks
            if field and section and rotor and stator:
                strip, potential = gap_strip(self.result, f)
                parts, edges = strip.draw(potential, 0., 0., 0., True, peak, step, False,
                                          True, smooth, count, reference, knee)
                solids += parts
                lines += edges
            midplanes = (self.result["cad"]["midplanes"] if not section and "cad" in self.result
                          else (0., 0.))
            for i, key in enumerate(("stator", "rotor")):
                if not (rotor if i else stator):
                    continue
                offset = midplanes[i] + (-distance if i else distance)
                stack = stacks[i]
                if not i and section and not field and self.assembly and not coils:
                    side = self.result[key]
                    stack = Stack(dict(side, material=np.where(side["material"] == COIL, 0, side["material"])))
                parts, edges = stack.draw(f[key], f["angle"] if i else 0., lengths[i], offset,
                                              field, peak, step, mesh, section, smooth, count, reference, knee)
                solids += parts
                lines += edges
            if stator and coils and not field:
                if section and self.ends is not None:
                    if self.cut_turns is None:
                        self.cut_turns = rectangular_turns(self.project, self.ends, True)
                    solids.append(self.cut_turns)
                elif not section:
                    if self.turns is None:
                        self.turns = (rectangular_turns(self.project, self.ends, False)
                                      if self.ends is not None else end_turns(self.project))
                    turns = self.turns.copy()
                    turns[:, 2] += distance
                    solids.append(turns)
        return (np.ascontiguousarray(np.concatenate(solids, dtype=np.float32)),
                np.ascontiguousarray(np.concatenate(lines, dtype=np.float32))
                if lines else np.empty((0, 3), np.float32))
