"""Drive waveforms, operating envelopes and equivalent circuit studies."""
from math import lcm, pi, sqrt
import time

import numpy as np

from .design import design, winding
from .magnetic import IRON, NORTH, SOUTH, Machine
from .thermal import thermal

RPM = 2 * pi / 60


def actuator(d, resistance, kt, bus, torque):
    if min(resistance, kt, bus, torque) <= 0:
        return None
    return (f'<actuator_model name="{d.kind}" gear_ratio="{d.gear:.9g}">\n'
            f'  <motor resistance="{resistance:.9g}" torque_constant="{kt:.9g}" '
            f'velocity_constant="{1 / kt:.9g}" bus_voltage="{bus:.9g}" '
            f'peak_torque="{torque:.9g}"/>\n</actuator_model>\n')


def performance(torque, rpm, losses):
    shaft = torque * rpm * RPM - losses.get("drag", 0)
    power = shaft + sum(losses.values())
    efficiency = 100 * shaft / power if shaft > 0 and power > 0 else 0.
    return dict(torque=torque, shaft=shaft, input=power, losses=losses, efficiency=efficiency)



def startup(d, voltage, resistance, inductance, kt, limit, rotor_inertia):
    """Averaged one-quadrant DC drive, implicit RL and mechanical balance."""
    inertia = rotor_inertia + d.inertia * 1e-4
    dt = d.duration / 2000
    u = max(0., voltage * d.pwm / 100 - (d.brush if d.kind == "dc" else 0.))
    a = resistance + inductance / dt
    b = d.drag * .001 + inertia / dt
    current = speed = 0.
    history = [[0., 0., 0., 0.]]
    for step in range(1, 2001):
        v = u + inductance * current / dt
        t = inertia * speed / dt - d.load
        # Solve for free motion, then enforce breakaway and current bounds.
        current = (b * v - kt * t) / (a * b + kt**2)
        if t + kt * current < 0:
            current = v / a
        current = min(limit, max(0., current))
        speed = max(0., (t + kt * current) / b)
        if step <= 20 or step % 10 == 0:
            history.append([step * dt, speed / RPM, current, kt * current])
    return dict(history=history, rotorInertia=rotor_inertia, inductance=inductance)


def pm_startup(d, machine, unit, link, amps, kt, resistance):
    # Project incremental flux onto the current direction. The equivalent DC
    # resistance and inductance preserve three-phase power and magnetic energy.
    delta = link[:, -1] - link[:, 0]
    inductance = d.current * np.mean(np.sum(unit * delta, axis=1)) / amps**2
    rotor = machine.r
    density = np.where(rotor.material == IRON, d.ironDensity,
                       np.where(np.isin(rotor.material, [NORTH, SOUTH]), d.magDensity, 0.))
    vertices = rotor.xy[rotor.tri]
    r2 = (np.sum(vertices**2, axis=(1, 2)) + np.sum(vertices.sum(axis=1)**2, axis=1)) / 12
    inertia = machine.rotor_length * (density * rotor.area) @ r2
    return startup(d, d.bus, resistance, inductance, kt, amps, inertia)


def circuit(d):
    resistance = d.resistance * (1 + .01 * d.alpha * (d.temp - 20))
    result = dict(warnings=[], xml=None)
    if d.kind == "dc":
        voltage = d.bus - d.brush
        cutoff = voltage / (RPM * d.kt)
        drag = d.drag * .001
        no_load = voltage / (RPM * (d.kt + resistance * drag / d.kt))
        if drag:
            no_load = min(no_load, d.kt * d.current / (RPM * drag))

        def point(rpm):
            current = min(d.current, max(0., (voltage - d.kt * rpm * RPM) / resistance))
            losses = dict(copper=resistance * current**2, brushes=d.brush * current,
                          drag=d.drag * .001 * (rpm * RPM)**2)
            return dict(performance(current * d.kt, rpm, losses), amps=current,
                        volts=d.kt * rpm * RPM + current * resistance + (d.brush if current else 0.))

        result.update(xml=actuator(d, resistance, d.kt, voltage, d.current * d.kt),
                      noLoad=no_load, kt=d.kt)
        result["constants"] = dict(kt=d.kt, ke=d.kt, km=d.kt / sqrt(resistance),
                                   kv=1 / (d.kt * RPM), tau=d.armatureL * .001 / resistance)
        result["startup"] = startup(d, d.bus, resistance, d.armatureL * .001, d.kt,
                                     d.current, d.rotorJ * 1e-4)
        if d.rpm > cutoff:
            result["warnings"].append("Above the drive voltage limit. Open circuit assumed.")
        maximum = max(d.rpm, cutoff)
    else:
        omega = 2 * pi * d.frequency
        sync = 120 * d.frequency / d.poles
        z1 = resistance + 1j * omega * d.ls * .001
        y0 = 1 / d.rc + 1 / (1j * omega * d.lm * .001)

        def point(rpm):
            slip = 1 - rpm / sync
            y2 = slip / (d.rr + 1j * omega * d.lr * .001 * slip)
            v = d.line / sqrt(3)
            gap = v / (1 + z1 * (y0 + y2))
            current = gap * (y0 + y2)
            air_power = 3 * abs(gap)**2 * y2.real
            losses = dict(copper=3 * abs(current)**2 * resistance, rotor=slip * air_power,
                          steel=3 * abs(gap)**2 / d.rc, drag=d.drag * .001 * (rpm * RPM)**2)
            return dict(performance(air_power / (sync * RPM), rpm, losses),
                        amps=abs(current), volts=d.line, slip=slip, pf=current.real / abs(current))

        maximum = max(d.rpm, sync)
        result["synchronous"] = sync
        if d.rpm > sync:
            result["warnings"].append("Negative slip. Efficiency is reported only for motoring.")
    speed = np.linspace(0, maximum, 121)
    points = [point(rpm) for rpm in speed]
    result.update(point(d.rpm), resistance=resistance, speed=speed,
                  curve={k: [p[k] for p in points] for k in ("torque", "amps", "efficiency", "shaft")})
    return result


def differentiate(y):
    """Periodic derivative per electrical radian."""
    n = len(y)
    return np.fft.irfft(1j * np.arange(n // 2 + 1)[:, None] *
                        np.fft.rfft(y, axis=0), n=n, axis=0)


def conduction_voltage(linkage, current, sectors=6):
    """Line voltage during conduction, excluding commutation transients."""
    order = np.arange(len(current))
    start = np.flatnonzero(np.any(current != np.roll(current, 1, axis=0), axis=1))
    if len(start) != sectors:
        raise ValueError("Cannot resolve all commutation sectors.")
    voltage = np.empty(len(current))
    for first, last in zip(start, np.r_[start[1:], start[0] + len(order)]):
        indices = np.arange(first, last) % len(order)
        if len(indices) < 2:
            raise ValueError("Increase cycle samples to resolve conduction intervals.")
        line = linkage[indices] @ current[first]
        voltage[indices] = np.gradient(line, 2 * pi / len(order), edge_order=2 if len(line) > 2 else 1)
    return voltage


def drive(machine, angles):
    d = machine.d
    if d.kind == "switched":
        # Each tooth is half a slot pitch ahead of its outgoing side.
        alignment = (np.arange(3) + .5) * (2 * pi * d.poles / d.slots)
        remaining = (alignment - angles[:, None] - np.deg2rad(d.advance) + 1e-10) % (2 * pi)
        return np.eye(3)[np.argmin(remaining, axis=1)], None
    # Align to the actual winding, including fractional slots and coil pitch.
    if d.kind == "reluctance":
        basis = np.array([[1., 0], [-.5, sqrt(3) / 2], [-.5, -sqrt(3) / 2]])
        inductance = basis.T @ machine.solve(0., basis)[1]
        x, y = np.linalg.eigh(inductance)[1][:, -1]
        offset = np.arctan2(y, x)
    else:
        link = machine.solve(0., np.zeros(3))[1][:, 0]
        offset = np.angle(link @ np.exp(2j * pi * np.arange(3) / 3))
    axis = angles[:, None] + offset - 2 * pi * np.arange(3) / 3
    dq = np.stack((np.cos(axis), -np.sin(axis)), axis=1)
    phase = axis + pi / 2 + np.deg2rad(d.advance)
    if d.drive == "six":
        sectors = np.floor(phase[:, 0] * 3 / pi + 1e-10).astype(int) % 6
        states = np.array([[1, 0, -1], [0, 1, -1], [-1, 1, 0],
                           [-1, 0, 1], [0, -1, 1], [1, -1, 0]], float)
        return states[sectors], dq
    return np.cos(phase), dq


def field_mesh(side):
    return dict(nodes=side.xy * 1000, triangles=side.tri, material=side.material,
                radius=side.radius * 1000, edge=side.iron_end * 1000, boundary=len(side.theta))


def cycle(d, machine, unit, dq, angles, cancelled, progress=None):
    cycles = d.poles if d.kind == "switched" else d.poles // 2
    torques = np.empty((d.samples, 3))
    links = np.empty((d.samples, 3, 3))
    pure_q = np.empty(d.samples if dq is not None else 0)
    separate_q = dq is not None and d.current and (d.drive != "sine" or d.advance != 0)
    steel = machine.s.steel
    low = np.full((3, steel.sum(), 2), np.inf)
    high = -low
    # Keep a uniform playback interval and bound the stored potential arrays to 64 MiB.
    values = d.samples * (len(machine.s.xy) + len(machine.r.xy))
    precision = np.float64 if values <= 8 * 1024**2 else np.float32
    stride = next(k for k in range(1, d.samples + 1)
                  if d.samples % k == 0 and values // k <= 16 * 1024**2)
    peak = display = 0.
    frames = [None] * (d.samples // stride)
    saturation = {key: np.empty((d.samples, 2)) for key in ("stator", "rotor")}
    stator_nodes, rotor_nodes = (side.tri[side.steel] for side in (machine.s, machine.r))
    stator_curl, rotor_curl = (side.curl[side.steel] for side in (machine.s, machine.r))
    n = np.arange(machine.order + 1)
    q = np.exp(-n * machine.width / 2)
    radius = sqrt(machine.r.radius * machine.s.radius)
    size = 2 * (machine.order + 1)
    currents = unit[:, :, None] * d.current * np.array([0., .5, 1.])
    if separate_q:
        currents = np.concatenate((currents, dq[:, 1, :, None] * d.current), axis=2)
    positions = angles / cycles
    solutions = machine.solve_cycle(positions, cycles, currents, cancelled)
    for completed, (j, solution) in enumerate(solutions, 1):
        angle = positions[j]
        torque, linkage, a, b, sa, rb = solution
        if dq is not None:
            pure_q[j] = torque[-1] - torque[0]
        if separate_q:
            torque = torque[:3]
            linkage, a, b, sa, rb = (x[:, :3] for x in (linkage, a, b, sa, rb))
        torques[j] = torque
        links[j] = linkage.T
        field = np.array([np.einsum("ijk,ij->ik", stator_curl, v[stator_nodes]) for v in a.T])
        rotor_field = np.einsum("ijk,ij->ik", rotor_curl, b[rotor_nodes, -1])
        low = np.minimum(low, field)
        high = np.maximum(high, field)
        for side, values in [(machine.s, field[-1]),
                             (machine.r, rotor_field)]:
            flux = np.linalg.norm(values, axis=1)
            peak = max(peak, flux.max())
            weights = side.area[side.steel]
            fraction = 100 * weights[flux > d.knee].sum() / weights.sum()
            saturation["rotor" if side.rotor else "stator"][j] = flux.max(), fraction
            indices = np.argsort(flux)
            area = np.cumsum(weights[indices])
            display = max(display, flux[indices[np.searchsorted(area, .975 * area[-1])]])
        if j % stride == 0:
            midgap = (sa[:, -1] + rb[:, -1]) * q / (1 + q**2)
            radial = np.fft.irfft(1j * n * midgap / radius, n=size) * size
            frames[j // stride] = dict(index=j, angle=angle, gap=np.round(radial, 5),
                               stator=np.round(a[:, -1] * 1000, 7).astype(precision, copy=False),
                               rotor=np.round(b[:, -1] * 1000, 7).astype(precision, copy=False))
        if progress:
            progress(completed)
    # Empirical specific loss at the vector half-range in each stator element.
    amplitude = np.linalg.norm((high - low) / 2, axis=2)
    mass = machine.s.area[steel] * machine.length * d.ironDensity
    loss50 = d.loss * (amplitude**2 @ mass)
    return torques, links, frames, peak, display, loss50, pure_q, saturation


def interpolate(values, fraction):
    a, b, c = values
    return a + (4 * b - c - 3 * a) * fraction + 2 * (a + c - 2 * b) * fraction**2


def iron_components(d, reference_watts, frequency, thickness):
    """Empirical stator loss at fixed flux. The reference steel data applies at 50 Hz."""
    ratio = frequency / 50.
    share = d.eddyShare / 100.
    gauge = thickness / d.lossGauge if d.laminated else 1.
    return (reference_watts * (1. - share) * ratio,
            reference_watts * share * (ratio * gauge)**2)


def iron_report(d, reference_watts, frequency, mass):
    hysteresis, eddy = iron_components(d, reference_watts, frequency, d.lamination)
    total = hysteresis + eddy
    report = dict(total=total, hysteresis=hysteresis, eddy=eddy, specific=total / mass,
                  activeMass=mass, frequency=frequency, laminated=d.laminated,
                  referenceLoss=d.loss, eddyShare=d.eddyShare)
    if d.laminated:
        report.update(thickness=d.lamination, referenceThickness=d.lossGauge)
        low = min(.05, d.lamination, d.lossGauge)
        high = min(2., max(.65, 1.25 * d.lamination, d.lossGauge))
        gauges = np.unique(np.r_[np.round(np.linspace(low, high, 121), 6), .1, .2, .25, .27,
                                 .3, .35, .5, d.lamination, d.lossGauge])
        _, eddies = iron_components(d, reference_watts, frequency, gauges)
        report["curve"] = dict(sheet_mm=gauges, total_W=hysteresis + eddies, eddy_W=eddies,
                               hysteresis_W=np.full_like(gauges, hysteresis))
    return report


def motor_constants(d, mean_torque, emf, unit, link, resistance, conductors):
    """Operating-point constants from mechanical radians and phase quantities."""
    kt = (mean_torque / d.current if d.current else
          float(np.mean(np.sum(emf * unit, axis=1))))
    rms = sqrt(conductors / 3)
    ke = sqrt(np.mean((emf - np.roll(emf, 1, axis=1))**2))
    peak = float(np.ptp(emf, axis=1).max())
    out = dict(kt=kt, ktRms=kt / rms, km=kt / sqrt(conductors * resistance),
               ke=ke, kePeak=peak, keKrpm=ke * RPM * 1000,
               kePhase=sqrt(np.mean(emf**2)), phaseRms=d.current * rms,
               resistance20=resistance / (1 + .01 * d.alpha * (d.temp - 20)),
               frequency=d.rpm * d.poles / (60 if d.kind == "switched" else 120))
    if peak > 1.e-10:
        out["kv"] = 1 / (RPM * peak)
    if d.current:
        delta = link[:, -1] - link[:, 0]
        inductance = np.mean(np.sum(unit * delta, axis=1)) / (conductors * d.current)
        out.update(inductance=inductance, tau=inductance / resistance)
    return out


def cogging_samples(d):
    periods = lcm(d.slots, d.poles) // (d.poles // 2)
    return 6 * (2 * periods // 6 + 1)


def analyze(data, heat=True, cancelled=None, volume=None, progress=None):
    d = design(data)
    if d.kind in ("induction", "dc"):
        if progress:
            progress("Solving circuit", .1)
        return circuit(d)
    if progress:
        progress("Preparing mesh", .01)
    if d.cad is not None:
        from .cad import prepare
        prepare(d)
    w = winding(d)
    d.fill = w.fill
    machine = Machine(d, w)
    cycles = d.poles if d.kind == "switched" else d.poles // 2
    angles = (np.arange(d.samples) + .5) * (2 * pi / d.samples)
    thermal_study = heat and d.cad is None
    field_end = .95 - .15 * d.magnetic3D - .10 * thermal_study
    last_count = last_update = 0

    def field_progress(completed):
        nonlocal last_count, last_update
        now = time.monotonic()
        if (0 < completed < d.samples and completed - last_count < d.samples / 100
                and now - last_update < .1):
            return
        last_count, last_update = completed, now
        fraction = field_end if completed == d.samples else .02 + (field_end - .02) * completed / d.samples
        progress(f"Magnetic field   {completed} / {d.samples}", fraction)

    if progress:
        field_progress(0)
    unit, dq = drive(machine, angles)
    torque, link, frames, peak, display, loss50, pure_q, saturation = cycle(
        d, machine, unit, dq, angles, cancelled, field_progress if progress else None)
    if progress:
        progress("Computing performance", field_end)
    omega = d.rpm * RPM
    resistance = w.resistance * (1 + .01 * d.alpha * (d.temp - 20))
    sectors = {"pulse": 3, "six": 6, "sine": 0}[d.drive]
    conductors = {"pulse": 1., "six": 2., "sine": 1.5}[d.drive]
    copper20 = w.resistance * d.current**2 * conductors
    emf = differentiate(link[:, 0]) * cycles
    open_circuit_peak = np.ptp(emf, axis=1).max()
    induced = np.array([(conduction_voltage(y, unit, sectors) if sectors else differentiate(y)) * cycles
                        for y in link.transpose(1, 0, 2)])
    mean = (torque - torque[:, :1]).mean(axis=0) if d.current else np.zeros(3)
    other = d.fieldLoss if d.kind == "wound" else 0.

    def core(rpm, fraction):
        watts = max(0., interpolate(loss50, fraction))
        return sum(iron_components(d, watts, rpm * cycles / 60., d.lamination))

    def operating(rpm, fraction):
        speed = rpm * RPM
        amps = d.current * fraction
        if amps == 0:
            voltage = open_circuit_peak * speed
        else:
            v = interpolate(induced, fraction) * speed
            voltage = np.max(abs(v + conductors * resistance * amps)) if sectors else np.max(
                np.ptp(v + resistance * amps * unit, axis=1))
        losses = dict(copper=copper20 * resistance / w.resistance * fraction**2,
                      steel=core(rpm, fraction), drag=d.drag * .001 * speed**2, field=other)
        return dict(performance(interpolate(mean, fraction), rpm, losses), volts=voltage)

    point = operating(d.rpm, 1.)
    warnings = []
    if len(frames) != d.samples:
        warnings.append(f"The chart has {d.samples} samples. Field playback keeps every "
                        f"{d.samples // len(frames)} samples to limit memory.")
    if point["volts"] > d.bus:
        warnings.append("Required line voltage exceeds the bus. Waveforms and heat assume imposed current.")
    if not d.nonlinear and peak > d.knee:
        warnings.append("Linear field exceeds the steel knee. Enable saturation to check the design.")
    if d.kind not in ("switched", "reluctance") and d.samples < cogging_samples(d):
        warnings.append(f"Cogging is undersampled. Use at least {cogging_samples(d)} cycle samples "
                        "to resolve the first harmonic.")
    if d.current / w.wire > 10:
        warnings.append("Peak wire current density exceeds 10 A/mm². Check cooling and duty.")
    if d.kind == "buried" and not d.nonlinear:
        warnings.append("Bridge leakage is sensitive to saturation. Use nonlinear steel.")
    # Fixed advance, no field weakening. Exclude points exceeding the DC link.
    voltage_scale = np.max(abs(induced[-1])) if d.current else open_circuit_peak
    base = d.bus / max(voltage_scale * RPM, 1e-9)
    speeds = np.linspace(0, min(200000., max(d.rpm * 1.25, 1.35 * base)), 61)
    fractions = np.linspace(0, 1, 21)
    grid, curve = [], {k: [] for k in ("torque", "efficiency", "shaft", "amps")}
    for rpm in speeds:
        row = [operating(rpm, x) for x in fractions]
        valid = [i for i, p in enumerate(row) if p["volts"] <= d.bus]
        grid.append([p["efficiency"] if j in valid else None for j, p in enumerate(row)])
        best = max(valid, key=lambda i: row[i]["torque"]) if valid else None
        for k in curve:
            curve[k].append(None if best is None else (
                d.current * fractions[best] if k == "amps" else row[best][k]))
    waveform = dict(degrees=np.rad2deg(angles), torque=torque[:, -1], cogging=torque[:, 0])
    for j, letter in enumerate("ABC"):
        waveform["emf" + letter] = emf[:, j] * omega
        waveform["current" + letter] = unit[:, j] * d.current
        waveform["link" + letter] = link[:, -1, j] * 1000
    fundamental = 2 * abs(np.fft.rfft(link[:, 0, 0])[:-1]) / d.samples
    constants = motor_constants(d, point["torque"], emf, unit, link, resistance, conductors)
    constants["km20"] = constants["kt"] / sqrt(conductors * w.resistance)
    if d.kind != "switched":
        constants.update(terminalR20=2*w.resistance, terminalR=2*resistance)
    if dq is not None:
        currents = (2 / 3) * d.current * np.einsum("nkj,nj->nk", dq, unit)
        waveform["currentD"], waveform["currentQ"] = currents.T
        waveform["torqueQOnly"] = pure_q
        direct, quadrature = currents.mean(axis=0)
        constants.update(idMean=direct, iqMean=quadrature)
        if abs(quadrature) > max(1.e-9, d.current * 1.e-6):
            constants["ktQ"] = point["torque"] / quadrature
        constants["ktQOnly"] = (pure_q.mean() / d.current if d.current else
                                np.mean(np.sum(emf * dq[:, 1], axis=1)))
    current_scale = sqrt(conductors / 2) if d.drive == "sine" else 1.
    equivalent_current = d.current * current_scale
    kt = constants["kt"] / current_scale
    xml = None
    if d.current and d.kind in ("surface", "buried") and abs(d.advance) < 1e-8:
        xml = actuator(d, 2 * resistance, kt, d.bus, point["torque"])
    result = dict(point, warnings=warnings, xml=xml, amps=d.current, resistance=resistance,
                  waveform=waveform, frames=frames, peak=peak, fieldLimit=display, kw=w.kw, wire=w.wire, fill=d.fill,
                  labels=w.labels, length=w.length, speed=speeds, curve=curve, map=grid,
                  kt=kt, emfRms=np.mean((emf[:, 0] * omega)**2)**.5,
                  harmonics=fundamental * omega * cycles * np.arange(len(fundamental)),
                  ripple=np.ptp(torque[:, -1]), cogging=np.ptp(torque[:, 0]),
                  stator=field_mesh(machine.s), rotor=field_mesh(machine.r))
    active_mass = machine.s.area[machine.s.steel].sum() * machine.length * d.ironDensity
    if hasattr(machine.s, "turn_profile"):
        profile = machine.s.turn_profile
        arc = -pi * profile[:, :, 1].mean()
        allowance = w.length * 1500 / (d.turns * d.slots) - d.stack
        if d.slots * len(profile) <= 2048:
            result["coilEnds"] = dict(profile=profile, meanArc=arc, meanLength=allowance,
                                      insideRadius=-profile[:, :, 1].max())
        else:
            warnings.append("Over 2,048 conductor loops. Assembly shows bundles. See Wire size for slot placement.")
        if d.wireWidth > d.wireHeight:
            warnings.append("Short face against the tooth. Check edgewise bending or use a taller, thinner wire.")
        if allowance < arc:
            warnings.append("End length is shorter than the mean semicircular bend. Check resistance and end routing.")
    result["ironLoss"] = iron_report(d, loss50[-1], d.rpm * cycles / 60., active_mass)
    result.update(statorStack=d.stack, rotorStack=d.rotorStack or d.stack,
                  overlap=machine.length * 1000)
    result["saturation"] = dict(knee=d.knee, nonlinear=d.nonlinear)
    for side, values in saturation.items():
        field, fraction = np.asarray(values).T
        waveform[side + "PeakT"] = field
        waveform[side + "AboveKneePct"] = fraction
        result["saturation"][side] = dict(peak=field.max(), meanPct=fraction.mean(),
                                           maxPct=fraction.max(), degrees=waveform["degrees"][fraction.argmax()])
    if d.magnetic3D:
        if progress:
            progress("Solving 3D field", field_end + .03)
        from .volume import magnetic_volume
        index = int(np.floor((d.angle3D % 360) * d.samples / 360))
        result["magnetic3D"] = magnetic_volume(machine, angles[index], cycles, unit[index] * d.current, cancelled)
    result["constants"] = constants
    result["constants"]["currentDensity"] = d.current / w.wire
    if xml:
        result["startup"] = pm_startup(d, machine, unit, link, equivalent_current, kt, 2 * resistance)
    if d.kind in ("surface", "buried") and d.magTemp > d.magLimit:
        warnings.append("Magnet temperature exceeds its rating. Irreversible demagnetization is not modeled.")
    if d.cad is not None:
        result["cad"] = d.surfaces
        result["clearance"] = d.clearance
        result["outer"] = bool(d.outer)
        warnings.append("CAD uses a constant axial profile and radial magnetization. Thermal study unavailable.")
    elif heat:
        if progress:
            progress("Solving temperature", .88)
        duty = d.duty or [[d.seconds, d.rpm, 1.]]
        if any(operating(rpm, load)["volts"] > d.bus for _, rpm, load in duty) and d.duty:
            warnings.append("Duty includes voltage-limited segments. Temperatures assume imposed current.")
        if cancelled and cancelled():
            raise InterruptedError("Cancelled")
        result["thermal"] = thermal(d, copper20, core, duty, volume)
        if result["thermal"]["peak"] > d.limit:
            warnings.append("Peak stator temperature exceeds the winding limit.")
    return result
