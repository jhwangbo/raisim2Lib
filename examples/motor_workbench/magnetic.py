"""Planar Az elements coupled across a source-free annulus in Fourier space."""
from copy import copy
from functools import cached_property
from math import gcd, lcm, pi, sqrt

import numpy as np
from scipy import sparse
from scipy.linalg import cho_factor, cho_solve
from scipy.sparse.linalg import splu

from .sections import slot_width

MU0 = 4e-7 * pi
AIR, IRON, COIL, NORTH, SOUTH, FIELD = range(6)


def angular_mesh(count, fraction, level):
    # Exact material edges and reflection symmetry about each pole / slot axis.
    target = max(8, int(np.ceil(144 / count))) * level
    side = max(2, round((1 - fraction) * target / 2))
    middle = max(4, 2 * round(fraction * target / 2))
    u = np.r_[np.linspace(-.5, -fraction / 2, side, endpoint=False),
              np.linspace(-fraction / 2, fraction / 2, middle, endpoint=False),
              np.linspace(fraction / 2, .5, side, endpoint=False)]
    pitch = 2 * pi / count
    angle = (np.arange(count)[:, None] + u).ravel() * pitch
    sector = np.repeat(np.arange(count), len(u))
    center = np.tile((u + np.r_[u[1:], .5]) / 2, count)
    return angle, sector, center


def trace(theta, order, repeats=1, polarity=1):
    """Exact Fourier coefficients of periodic piecewise-linear boundary hats."""
    h = np.diff(np.r_[theta, theta[0] + 2 * pi])
    first = repeats if polarity == 1 else repeats // 2
    n = np.arange(first, order + 1, repeats)[:, None]
    z = np.exp(-1j * n * theta)
    slopes = (np.roll(z, -1, axis=1) - z) / h
    width = len(theta) // repeats
    result = np.zeros((order + 1, width), complex)
    if polarity == 1:
        result[0] = (h + np.roll(h, 1))[:width] / (4 * pi)
    result[first::repeats] = (np.roll(slopes, 1, axis=1) - slopes)[:, :width] / (2 * pi * n**2)
    # Normalize the gap energy to one sector. Other Fourier modes cancel.
    result *= sqrt(repeats)
    return result


def gap_coefficients(width, order):
    """Dirichlet-to-Neumann map in log radius. Energy is per length times mu0."""
    n = np.arange(1, order + 1)
    x = n * width
    q = np.exp(-x)
    diagonal = 4 * pi * n / np.tanh(x)
    cross = -8 * pi * n * q / (-np.expm1(-2 * x))
    return np.r_[2 * pi / width, diagonal], np.r_[-2 * pi / width, cross]


def assembly(tri, values, size):
    return sparse.coo_matrix((values.ravel(), (np.repeat(tri, 3, axis=1).ravel(),
                                              np.tile(tri, (1, 3)).ravel())),
                             shape=(size, size)).tocsc()


class DomainMesh:
    def __init__(self, d, rotor):
        self.rotor = rotor
        self.sign = 1 if d.outer == rotor else -1
        self.radius = (d.radius + (self.sign * d.gap if rotor else 0)) * .001
        self.count = d.poles if rotor else d.slots
        self.cad = d.cad is not None
        if not self.cad:
            groups, offset = self.profile(d)
        else:
            from .cad import mesh_section
            groups = mesh_section(self, d)
            offset = None
        self.groups, self.offset = groups, offset

    def profile(self, d):
        rotor = self.rotor
        fraction = (d.arc if rotor else d.width) / 100
        theta, sector, center = angular_mesh(self.count, fraction, d.mesh)
        self.theta = theta
        inside = abs(center) < fraction / 2
        layer = np.full(len(theta), IRON)
        if not rotor:
            layer[inside] = COIL
        elif d.kind in ("surface", "buried"):
            layer[:] = AIR if d.kind == "surface" else IRON
            layer[inside] = np.where(sector[inside] % 2, SOUTH, NORTH)
        else:
            layer[~inside] = FIELD if d.kind == "wound" else AIR

        radii = [self.radius]
        materials = []

        def add(thickness, steps, material):
            radii.extend(radii[-1] + self.sign * thickness * .001 *
                         np.linspace(0, 1, steps + 1)[1:])
            materials.extend([np.broadcast_to(material, theta.shape)] * steps)

        if rotor and d.kind == "buried":
            add(d.bridge, d.mesh, IRON)
        if rotor:
            add(d.height, 2*d.mesh, layer)
        else:
            tip, shoulder = d.depth * d.tip / 100, d.depth * d.shoulder / 100
            if tip:
                add(tip, d.mesh, np.where(inside, AIR, IRON))
            add(shoulder, (10 if d.slots == 3 else 2)*d.mesh, layer)
            add(d.depth - tip - shoulder - d.fillet, 3*d.mesh, layer)
            if d.fillet:
                add(d.fillet, 2*d.mesh, layer)
        add(d.back if rotor else d.yoke, 2 * d.mesh, IRON)
        self.iron_end = radii[-1]
        # Resolve fringing into the bore and exterior. Clamp only the far exterior.
        add(1000 * radii[-1] * (.8 if self.sign < 0 else 1.), 3 * d.mesh, AIR)
        radii = np.array(radii)
        shape = d.root if rotor else d.mouth
        if shape != 100 or (not rotor and (d.fillet or d.floor or d.bow)):
            depth = abs(radii - self.radius) * 1000
            if rotor:
                start = d.bridge if d.kind == "buried" else 0.
                taper = (shape / 100 - 1) * np.clip((depth - start) / d.height, 0, 1)
            else:
                taper = slot_width(d, depth) / fraction - 1
            pitch = 2 * pi / self.count
            u = theta / pitch - sector
            shift = np.sign(u) * np.minimum(abs(u), (.5 - abs(u)) * fraction / (1 - fraction))
            theta = theta + pitch * np.outer(taper, shift)
            self.theta = theta[0]
        z = (radii[:, None] * np.exp(1j * theta)).ravel()
        self.xy = np.column_stack([z.real, z.imag])
        m = len(self.theta)
        first = np.arange(len(z) - m)
        next_node = np.roll(first.reshape(-1, m), -1, axis=1).ravel()
        self.tri = np.stack([first, next_node, first + m, next_node,
                             next_node + m, first + m], axis=1).reshape(-1, 3)
        self.material = np.repeat(np.ravel(materials), 2)
        self.size = len(z) - (m if self.sign > 0 else 0)
        return (np.tile(np.repeat(sector, 2), len(materials)),
                np.tile(np.repeat(center, 2), len(materials)))

    def triangle_geometry(self):
        rotor = self.rotor
        points = self.xy[self.tri]
        edges = np.roll(points, -1, axis=1) - np.roll(points, 1, axis=1)
        twice = np.sum(points[:, :, 0] * edges[:, :, 1], axis=1)
        if np.any(abs(twice) < 1e-20) or (not self.cad and np.any(twice * self.sign >= 0)):
            raise ValueError("Degenerate or inverted elements. Reduce the taper or refine the mesh.")
        return points, edges, twice


class Domain(DomainMesh):
    def __init__(self, d, winding, rotor):
        super().__init__(d, rotor)
        groups, offset = self.groups, self.offset
        points, edges, twice = self.triangle_geometry()
        self.area = abs(twice) / 2
        # curl(Az) = (dA/dy, -dA/dx)
        self.curl = -edges / twice[:, None, None]
        self.unit = self.area[:, None, None] * (self.curl @ self.curl.transpose(0, 2, 1))
        self.steel = self.material == IRON
        pm = (self.material == NORTH) | (self.material == SOUTH)
        nu = np.where(self.steel, 1 / d.mu, np.where(pm, 1 / d.magMu, 1.))
        self.k = assembly(self.tri, self.unit * nu[:, None, None], len(self.xy))
        self.knee = d.knee
        self.source = np.zeros((len(self.xy), 3 if not rotor else 1))
        if np.any(pm):
            direction = points[pm].mean(axis=1)
            direction /= np.linalg.norm(direction, axis=1)[:, None]
            br = d.br * (1 + .01 * d.brSlope * (d.magTemp - 20))
            sign = np.where(self.material[pm] == NORTH, 1, -1)
            load = (self.curl[pm] @ direction[:, :, None])[:, :, 0]
            np.add.at(self.source[:, 0], self.tri[pm],
                      load * (self.area[pm] * br * sign / d.magMu)[:, None])
        elif not rotor and d.round_wire:
            from .wires import add_sources
            add_sources(self, d, winding, MU0)
        else:
            active = self.material == (FIELD if rotor else COIL)
            if active.any():
                index = groups[active]
                if rotor:
                    # The two halves of each interpole space carry like currents.
                    offset = offset[active]
                    index = (index - (offset < 0)) % d.poles
                    turns = d.field * (-1.) ** np.arange(d.poles)[:, None]
                else:
                    turns = winding.matrix
                area = np.bincount(index, weights=self.area[active])
                weight = self.area[active] / area[index] / 3
                np.add.at(self.source, self.tri[active],
                          MU0 * (weight[:, None] * turns[index])[:, None, :])

    def repeats_load(self, repeats, polarity):
        width = len(self.theta) // repeats
        loads = self.source.reshape(-1, repeats, width, self.source.shape[1])
        signs = polarity ** np.arange(repeats)
        return np.allclose(loads, loads[:, :1] * signs[None, :, None, None],
                           rtol=1e-10, atol=1e-11 * abs(loads).max())

    def sector(self, repeats, polarity):
        """Identify periodic nodes, reversing potential at an odd-pole seam."""
        part = copy(self)
        width = len(self.theta) // repeats
        indices = np.arange(len(self.xy))
        ring, column = divmod(indices, len(self.theta))
        mapping = ring * width + column % width
        signs = polarity ** (column // width)
        basis = sparse.csc_matrix((signs, (indices, mapping)),
                                  shape=(len(indices), len(indices) // repeats))
        part.k = (basis.T @ self.k @ basis).tocsc() / repeats
        part.source = basis.T @ self.source / repeats
        part.xy = self.xy[column < width]
        part.size = self.size // repeats
        part.theta = self.theta[:width]
        # Template cells have two triangles per angular interval in each ring.
        cells = np.arange(len(self.tri)) % (2 * len(self.theta)) < 2 * width
        nodes = self.tri[cells]
        sign = signs[nodes]
        part.tri = mapping[nodes]
        part.curl = self.curl[cells] * sign[:, :, None]
        part.unit = self.unit[cells] * sign[:, :, None] * sign[:, None, :]
        part.area = self.area[cells]
        part.steel = self.steel[cells]
        part.material = self.material[cells]
        part.groups = self.groups[cells]
        part.offset = self.offset[cells]
        return part

    @cached_property
    def fourier(self):
        return trace(self.theta, len(self.diagonal) - 1)

    @cached_property
    def boundary(self):
        return ((self.fourier.conj().T * self.diagonal) @ self.fourier).real

    @cached_property
    def linear(self):
        return self.condense(self.k, self.source)

    def condense(self, k, rhs):
        """Eliminate interior nodes, retaining a reconstruction for field plots."""
        m = len(self.theta)
        interior = slice(m, self.size)
        coupling = k[interior, :m]
        lu = splu(k[interior, interior])
        extension = lu.solve(-coupling.toarray())
        particular = lu.solve(rhs[interior])
        matrix = k[:m, :m].toarray() + coupling.T @ extension + self.boundary
        reduced = rhs[:m] - coupling.T @ particular
        return matrix, reduced, extension, particular

    def expand(self, system, boundary, amplitudes):
        result = np.zeros((len(self.xy), boundary.shape[1]))
        result[:len(boundary)] = boundary
        result[len(boundary):self.size] = system[2] @ boundary + system[3] @ amplitudes
        return result

    def flux(self, potential):
        return np.einsum("ijk,ij->ik", self.curl, potential[self.tri])

    def saturation(self, a):
        """Extra convex energy, gradient and tangent above the steel knee."""
        b = self.flux(a)
        norm = np.linalg.norm(b, axis=1)
        mask = self.steel & (norm > self.knee)
        delta = norm[mask] - self.knee
        g = .25 * delta**2 / norm[mask]
        radial = np.einsum("ijk,ik->ij", self.curl[mask], b[mask] / norm[mask, None])
        tangent = self.unit[mask] * g[:, None, None] + (
            self.area[mask] * (.5 * delta - g))[:, None, None] * (
                radial[:, :, None] * radial[:, None, :])
        grad = np.zeros(len(a))
        np.add.at(grad, self.tri[mask], radial * (.25 * self.area[mask] * delta**2)[:, None])
        return grad, assembly(self.tri[mask], tangent, len(a))

    def energy(self, a, load):
        excess = np.maximum(np.linalg.norm(self.flux(a)[self.steel], axis=1) - self.knee, 0)
        return a @ (.5 * (self.k @ a) - load) + self.area[self.steel] @ excess**3 / 12


def check_resolution(d, reduce_sectors=True):
    repeats = (gcd(d.slots, d.poles) if reduce_sectors and d.nonlinear and
               d.kind in ("surface", "buried") and d.cad is None else 1)
    stator = len(angular_mesh(d.slots, d.width / 100, d.mesh)[0])
    rotor = len(angular_mesh(d.poles, d.arc / 100, d.mesh)[0])
    # Each Schur reconstruction stores one dense column per boundary node.
    entries = d.mesh * ((10 + 8 * (d.slots == 3) + bool(d.tip) + 2 * bool(d.fillet)) * stator**2 + 8 * rotor**2)
    limit = 5_000_000 if d.nonlinear else 14_000_000
    if d.cad is None and entries > limit * repeats**2:
        raise ValueError("Dense air-gap reduction exceeds the memory budget. Lower the mesh level.")
    return repeats


class Machine:
    def __init__(self, d, winding, *, reduce_sectors=True):
        self.d = d
        repeats = check_resolution(d, reduce_sectors)
        self.s = Domain(d, winding, False)
        self.r = Domain(d, winding, True)
        entries = sum(len(side.theta) * len(side.xy) for side in (self.s, self.r))
        if d.cad is not None and entries > (5_000_000 if d.nonlinear else 14_000_000):
            raise ValueError("CAD section exceeds reduction budget. Lower mesh level or simplify details.")
        self.rotor_length = (d.rotorStack or d.stack) * .001
        self.length = d.overlap * .001 if d.cad is not None else min(d.stack * .001, self.rotor_length)
        self.order = 2 * max(len(self.s.theta), len(self.r.theta))
        self.width = abs(np.log(self.s.radius / self.r.radius))
        diagonal, self.cross = gap_coefficients(self.width, self.order)
        self.s.diagonal = self.r.diagonal = diagonal
        self._sector = None
        polarity = (-1)**(d.poles // repeats)
        if repeats > 1 and not all(side.repeats_load(repeats, polarity) for side in (self.s, self.r)):
            repeats = check_resolution(d, False)
        if repeats > 1:
            solver = copy(self)
            solver.s = self.s.sector(repeats, polarity)
            solver.r = self.r.sector(repeats, polarity)
            for side, full in ((solver.s, self.s), (solver.r, self.r)):
                side.fourier = trace(full.theta, self.order, repeats, polarity)
            self._sector = solver
            self._signs = polarity ** np.arange(repeats)

    def coupling(self, angle):
        phase = self.cross * np.exp(-1j * angle * np.arange(self.order + 1))
        return ((self.s.fourier.conj().T * phase) @ self.r.fourier).real

    def rotations(self, currents, cycles):
        """Find sectors with identical geometry, winding loads and rotor excitation up to sign."""
        if self.s.cad:
            return []
        a, b = self.s.count, self.r.count
        m, n = len(self.s.theta), len(self.r.theta)
        stator = self.s.source.reshape(-1, m, 3)
        rotor = self.r.source.reshape(-1, n)
        for count, shift, polarity in ((6, -1, -1), (3, 1, 1), (2, 0, -1)):
            division = cycles * count
            if len(currents) % count or lcm(a, b) % division:
                continue
            phase = polarity * np.roll(np.eye(3), shift, axis=0)
            if not np.allclose(phase @ currents, np.roll(currents, -len(currents)//count, axis=0),
                               rtol=1e-12, atol=1e-12 * max(1., self.d.current)):
                continue
            turn = a * b // division
            for u in range(a):
                if (u * b - turn) % a:
                    continue
                v = (u * b - turn) // a
                row, column = u * (m // a), v * (n // b)
                for sign in (1, -1):
                    if not np.allclose(stator @ phase, sign * np.roll(stator, row, axis=1),
                                       rtol=1e-10, atol=1e-11 * abs(stator).max()):
                        continue
                    if not np.allclose(rotor, sign * np.roll(rotor, column, axis=1),
                                       rtol=1e-10, atol=1e-11 * abs(rotor).max()):
                        continue
                    harmonics = np.exp(-2j * pi * u / a * np.arange(self.order+1))[:, None]
                    return [(row*k, column*k, sign**k, np.linalg.matrix_power(phase, k),
                             (sign * harmonics)**k) for k in range(1, count)]
        return []

    def solve_cycle(self, angles, cycles, currents, cancelled):
        """Restore the full cycle in physical coordinates, including the air-gap harmonics."""
        rotations = self.rotations(currents, cycles)
        count = len(rotations) + 1
        period = len(angles) // count
        base = self.solve_positions(angles[:period], cycles * count, currents[:period], cancelled)
        for j, solution in base:
            yield j, solution
            if not rotations:
                continue
            torque, link, a, b, sa, rb = solution
            stator = a.reshape(-1, len(self.s.theta), a.shape[1])
            rotor = b.reshape(-1, len(self.r.theta), b.shape[1])
            for k, (row, column, sign, phase, harmonics) in enumerate(rotations, 1):
                x = np.roll(stator, row, axis=1).reshape(a.shape)
                y = np.roll(rotor, column, axis=1).reshape(b.shape)
                yield j + k * period, (torque, phase @ link, sign*x, sign*y, harmonics*sa, harmonics*rb)

    def cycle_couplings(self, angles, cycles):
        """Reuse a gap matrix when a rotation permutes the two periodic boundary grids."""
        m, n = len(self.s.theta), len(self.r.theta)
        a, b = (m, n) if self.s.cad else (self.s.count, self.r.count)
        steps = len(angles) * cycles
        period = steps // gcd(steps, lcm(a, b))
        # A row shift u and column shift v rotate the gap by u/a - v/b turns.
        turn = period * a * b // steps
        u = next(i for i in range(a) if (i * b - turn) % a == 0)
        v = (u * b - turn) // a
        for j in range(min(period, len(angles))):
            matrix = self.coupling(angles[j]).copy()
            yield j, matrix
            for k, index in enumerate(range(j + period, len(angles), period), 1):
                shift = (k * u * (m // a), k * v * (n // b))
                yield index, np.roll(matrix, shift, axis=(0, 1))

    def boundary_solution(self, cross, stator, rotor, currents, excitation):
        m, n = cross.shape
        k = np.empty((m + n, m + n), order="F")
        k[:m, :m], k[m:, m:], k[:m, m:] = stator[0], rotor[0], cross
        load = np.vstack([stator[1] @ currents, rotor[1] @ excitation])
        factor = cho_factor(k, lower=False, overwrite_a=True, check_finite=False)
        return cho_solve(factor, load, check_finite=False)

    def coupled(self, cross, stator, rotor, currents, excitation):
        x = self.boundary_solution(cross, stator, rotor, currents, excitation)
        m = len(self.s.theta)
        return self.s.expand(stator, x[:m], currents), self.r.expand(rotor, x[m:], excitation)

    def solve_positions(self, angles, cycles, currents, cancelled):
        """Reconstruct linear fields in bounded batches to share reads of the dense extension."""
        if self.d.nonlinear:
            for j, angle in enumerate(angles):
                if cancelled and cancelled():
                    raise InterruptedError("Cancelled")
                yield j, self.solve(angle, currents[j])
            return
        gaps = self.cycle_couplings(angles, cycles)
        m = len(self.s.theta)
        loads = currents.shape[2]
        nodes = len(self.s.xy) + len(self.r.xy)
        batch = max(1, min(32, 2 * 1024**2 // (nodes * loads)))
        excitation = np.ones((1, loads))
        for start in range(0, len(angles), batch):
            indices, boundaries = [], []
            for _ in range(min(batch, len(angles) - start)):
                if cancelled and cancelled():
                    raise InterruptedError("Cancelled")
                j, cross = next(gaps)
                indices.append(j)
                boundaries.append(self.boundary_solution(cross, self.s.linear, self.r.linear,
                                                         currents[j], excitation))
            x = np.hstack(boundaries)
            a = self.s.expand(self.s.linear, x[:m], np.hstack(currents[indices]))
            b = self.r.expand(self.r.linear, x[m:], np.ones((1, x.shape[1])))
            results = self.outputs(np.repeat(angles[indices], loads), a, b)
            for offset, j in enumerate(indices):
                block = slice(offset * loads, (offset + 1) * loads)
                yield j, tuple(v[..., block] for v in results)

    def nonlinear(self, cross, source, initial):
        sides = (self.s, self.r)
        m, n = len(self.s.theta), len(self.r.theta)
        one = np.ones((1, 1))

        def energy(a, b):
            return (self.s.energy(a, source[0]) + self.r.energy(b, source[1]) +
                    .5 * a[:m] @ self.s.boundary @ a[:m] +
                    .5 * b[:n] @ self.r.boundary @ b[:n] + a[:m] @ cross @ b[:n])

        x = initial
        for _ in range(35):
            systems = []
            for side, load, a in zip(sides, source, x):
                grad, tangent = side.saturation(a)
                rhs = load - grad + tangent @ a
                systems.append(side.condense(side.k + tangent, rhs[:, None]))
            y = self.coupled(cross, *systems, one, one)
            step = [v[:, 0] - u for u, v in zip(x, y)]
            if max(np.max(abs(v)) for v in step) < 1e-10:
                return x
            previous = energy(*x)
            for power in range(22):
                trial = [a + da * 2.**-power for a, da in zip(x, step)]
                if energy(*trial) <= previous + 1e-16:
                    x = trial
                    break
            else:
                raise ValueError("Steel solve stalled. Refine the mesh or reduce excitation.")
        raise ValueError("Steel solve did not converge in 35 iterations.")

    def solve(self, angle, currents, excitation=None):
        if self._sector is not None:
            torque, link, a, b, sa, rb = self._sector.solve(angle, currents, excitation)

            def restore(x, side):
                rings = x.reshape(-1, 1, len(side.theta), x.shape[1])
                return (rings * self._signs[None, :, None, None]).reshape(-1, x.shape[1])

            repeats = len(self._signs)
            scale = sqrt(repeats)
            return (repeats * torque, repeats * link, restore(a, self._sector.s), restore(b, self._sector.r),
                    scale * sa, scale * rb)
        currents = np.asarray(currents, float).reshape(3, -1)
        if excitation is None:
            excitation = np.ones((1, currents.shape[1]))
        cross = self.coupling(angle)
        a, b = self.coupled(cross, self.s.linear, self.r.linear, currents, excitation)
        if self.d.nonlinear:
            for j, i in enumerate(currents.T):
                if j and np.array_equal(i, currents[:, 0]) and excitation[0, j] == excitation[0, 0]:
                    a[:, j], b[:, j] = a[:, 0], b[:, 0]
                    continue
                source = self.s.source @ i, self.r.source @ excitation[:, j]
                a[:, j], b[:, j] = self.nonlinear(cross, source, [a[:, j], b[:, j]])
        return self.outputs(angle, a, b)

    def outputs(self, angle, a, b):
        sa = self.s.fourier @ a[:len(self.s.theta)]
        rb = self.r.fourier @ b[:len(self.r.theta)]
        n = np.arange(self.order + 1)[:, None]
        rb *= np.exp(-1j * n * angle)
        derivative = (sa.conj() * rb * (-1j * n * self.cross[:, None])).sum(axis=0).real
        torque = -self.length / MU0 * derivative
        linkage = self.length / MU0 * self.s.source.T @ a
        return torque, linkage, a, b, sa, rb
