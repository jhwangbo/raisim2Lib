"""Project schema shared by the batch solver and the local workbench."""
from math import gcd, pi
from types import SimpleNamespace

import numpy as np

from .materials import PRESETS, PROPERTIES, material, laminated_grade
from .sections import SECTIONS, fillet_limit, section_shape, slot_width

# label, unit, default, minimum, maximum. Integer defaults denote counts.
FIELDS = {
    **PROPERTIES,
    "floor": ("Floor / pitch", "%", 0., 0, 80),
    "bow": ("Wall bow / pitch", "%", 0., -25, 25),
    "tip": ("Shoe thickness", "% depth", 0., 0, 20),
    "shoulder": ("Shoulder depth", "% depth", 12., 4, 30),
    "fillet": ("Root fillet", "mm", 0., 0, 45),
    "mouth": ("Slot mouth / body", "%", 100., 20, 100),
    "root": ("Pole root / face", "%", 100., 40, 100),
    "slots": ("Stator slots", "", 12, 3, 72),
    "poles": ("Rotor poles", "", 14, 2, 64),
    "radius": ("Stator gap radius", "mm", 32., 4, 500),
    "stack": ("Stator stack", "mm", 35., 2, 500),
    "rotorStack": ("Rotor stack", "mm", 0., 0, 500),
    "gap": ("Air gap", "mm", .65, .05, 10),
    "depth": ("Slot depth", "mm", 11., 1, 150),
    "width": ("Slot / pitch", "%", 52., 15, 80),
    "yoke": ("Stator yoke", "mm", 5., .5, 100),
    "back": ("Rotor back iron", "mm", 5., .5, 100),
    "height": ("Rotor pole layer", "mm", 3., .5, 100),
    "arc": ("Pole arc", "%", 78., 20, 97),
    "bridge": ("Iron bridge", "mm", .8, .1, 10),
    "turns": ("Turns per coil", "", 12, 1, 500),
    "span": ("Coil span", "slots", 1, 1, 36),
    "diameter": ("Wire diameter", "mm", 1.2, .02, 10),
    "wireWidth": ("Wire width", "mm", 1., .02, 20),
    "wireHeight": ("Wire height", "mm", .6, .02, 20),
    "terminalR": ("Terminal R", "mΩ", 0., 0., 1000000.),
    "terminalTemp": ("Measured at", "°C", 20., -60., 300.),
    "insulation": ("Insulation per side", "mm", .035, 0, .5),
    "liner": ("Slot liner", "mm", .15, 0, 5),
    "strands": ("Parallel strands", "", 1, 1, 128),
    "wireX": ("Tangential shift", "mm", 0., -100, 100),
    "wireY": ("Radial shift", "mm", 0., -100, 100),
    "fill": ("Conductor fill", "%", 46., 5, 85),
    "end": ("Extra length per end", "mm", 5., 0, 200),
    "br": ("Remanence at 20 °C", "T", 1.22, .05, 1.6),
    "magTemp": ("Magnet temperature", "°C", 60., -40, 220),
    "mu": ("Steel permeability", "μr", 1200., 10, 10000),
    "knee": ("Steel knee", "T", 1.65, .5, 2.5),
    "loss": ("Loss at 1 T / 50 Hz", "W/kg", 1.9, 0, 50),
    "lamination": ("Sheet thickness", "mm", .35, .005, 2.),
    "lossGauge": ("Reference sheet", "mm", .35, .005, 2.),
    "eddyShare": ("Eddy share at 50 Hz", "%", 35., 0., 100.),
    "current": ("Phase peak", "A", 12., 0, 2000),
    "advance": ("Current advance", "° el", 0., -90, 90),
    "field": ("DC field", "A·turn", 800., 1, 50000),
    "fieldLoss": ("Field copper loss", "W", 20., 0, 50000),
    "rpm": ("Rotor speed", "rpm", 2400., 0, 120000),
    "bus": ("DC bus", "V", 48., 1, 3000),
    "temp": ("Wire temperature", "°C", 75., -40, 250),
    "drag": ("Viscous friction", "mN·m·s", .04, 0, 100),
    "gear": ("Reduction ratio", "×", 1., .01, 2000),
    "load": ("Resisting torque", "N·m", .4, 0, 100000),
    "inertia": ("Added rotor inertia", "kg·cm²", 1., 0, 100000),
    "duration": ("Start duration", "s", .5, .001, 120),
    "pwm": ("Voltage command", "%", 80., 0, 100),
    "armatureL": ("Armature inductance", "mH", .5, .0001, 1000),
    "rotorJ": ("Rotor inertia", "kg·cm²", .5, .0001, 100000),
    "ambient": ("Ambient", "°C", 25., -40, 150),
    "cooling": ("Housing convection", "W/m²K", 120., 1, 5000),
    "ends": ("End convection", "W/m²K", 16., 0, 5000),
    "limit": ("Winding limit", "°C", 155., 0, 400),
    "seconds": ("Run time", "s", 600., .1, 86400),
    "mesh": ("Mesh level", "", 1, 1, 3),
    "angle3D": ("Field angle", "° el", 0., 0, 360),
    "grid3D": ("Volume grid", "", 1, 1, 3),
    "samples": ("Cycle samples", "", 36, 12, 720),
    "resistance": ("Resistance at 20 °C", "Ω", .35, .0001, 1000),
    "kt": ("Torque constant", "N·m/A", .09, .001, 50),
    "brush": ("Brush drop", "V", 1.2, 0, 10),
    "frequency": ("Supply frequency", "Hz", 50., 1, 2000),
    "line": ("Line voltage RMS", "V", 400., 1, 3000),
    "rr": ("Referred rotor R", "Ω", .68, .0001, 1000),
    "ls": ("Stator leakage", "mH", 3., .001, 1000),
    "lr": ("Rotor leakage", "mH", 3., .001, 1000),
    "lm": ("Magnetizing L", "mH", 110., .01, 10000),
    "rc": ("Core loss R", "Ω", 1200., .01, 100000),
}

EXAMPLES = {
    "BLDC · external rotor": dict(kind="surface", drive="six", outer=True, bus=72.),
    "BLDC · internal rotor": dict(kind="surface", drive="six", poles=10),
    "Surface PMSM": dict(kind="surface", slots=24, poles=8, span=3, turns=5, bus=96.),
    "Buried arc PMSM": dict(kind="buried", nonlinear=True, poles=10, advance=15., bus=96.),
    "Synchronous reluctance": dict(kind="reluctance", slots=24, poles=4, height=8.,
                                   span=5, arc=55., advance=-45., current=17., turns=6, bus=72.),
    "Wound-field synchronous": dict(kind="wound", slots=24, poles=4, height=8.,
                                    span=5, arc=66., bus=144., yoke=8., back=8., current=9.),
    "Switched reluctance": dict(kind="switched", drive="pulse", slots=6, poles=4, height=9.,
                                 width=50., arc=38., turns=36, current=13., bus=120., advance=25.),
    "Cage induction": dict(kind="induction", poles=4, rpm=1440., resistance=1.1),
    "Brushed PMDC": dict(kind="dc", rpm=3200.),
}


def _add_examples():
    # Sizing seeds. Mouth and root change the physical contour in the FEM mesh.
    rows = [
        # name, outer, slots, poles, span, radius, stack, depth, yoke, height, width, arc, mouth, root, rpm, turns, bus, current
        ("BLDC · micro outrunner", True, 9, 12, 1, 12, 9, 4, 2, 1.5, 52, 75, 60, 90, 6000, 8, 14, 2),
        ("BLDC · compact fan", True, 6, 8, 1, 18, 14, 6, 3, 2, 56, 82, 40, 100, 4800, 12, 24, 4),
        ("BLDC · aerial 12/14", True, 12, 14, 1, 22, 10, 7, 3, 2, 60, 82, 32, 92, 3600, 9, 24, 4),
        ("BLDC · gimbal", True, 12, 16, 1, 27, 9, 9, 4, 2, 58, 86, 55, 100, 450, 34, 12, 2),
        ("BLDC · pancake", True, 18, 20, 1, 48, 12, 13, 6, 3, 54, 80, 35, 85, 1600, 12, 48, 12),
        ("BLDC · wheel hub", True, 27, 30, 1, 88, 28, 19, 9, 4, 60, 76, 30, 96, 460, 10, 48, 12),
        ("BLDC · direct drive", True, 36, 42, 1, 110, 32, 22, 10, 5, 55, 84, 42, 90, 280, 8, 48, 12),
        ("BLDC · thin ring", True, 24, 28, 1, 75, 16, 10, 5, 2, 50, 77, 68, 100, 900, 8, 36, 12),
        ("BLDC · pump", False, 9, 8, 1, 24, 44, 10, 6, 3, 56, 72, 45, 85, 3600, 12, 72, 12),
        ("BLDC · spindle", False, 12, 4, 3, 19, 58, 9, 8, 2, 52, 68, 36, 94, 12000, 4, 120, 4),
        ("BLDC · power tool", False, 6, 4, 1, 16, 33, 8, 5, 2, 60, 75, 50, 75, 8500, 10, 36, 4),
        ("BLDC · robot joint", False, 12, 10, 1, 34, 23, 13, 6, 3, 62, 83, 28, 90, 3000, 9, 48, 12),
        ("BLDC · servo", False, 18, 16, 1, 35, 52, 14, 8, 4, 48, 78, 48, 88, 3000, 7, 120, 12),
        ("BLDC · long stack", False, 24, 20, 1, 38, 90, 13, 7, 3, 55, 74, 62, 100, 1800, 5, 120, 12),
        ("PMSM · short pitch", False, 36, 6, 5, 53, 65, 17, 10, 4, 50, 82, 35, 92, 3000, 4, 300, 12),
        ("PMSM · high speed", False, 18, 4, 4, 25, 65, 12, 10, 3, 54, 75, 32, 80, 9000, 4, 200, 12),
        ("PMSM · traction", False, 48, 8, 5, 78, 98, 22, 14, 5, 58, 78, 40, 88, 3200, 3, 600, 12),
        ("PMSM · ring servo", True, 24, 22, 1, 58, 25, 14, 7, 3, 60, 82, 35, 95, 1200, 8, 72, 12),
    ]
    for (name, outer, q, p, span, r, stack, depth, yoke, h, width, arc, mouth, root,
         rpm, turns, bus, current) in rows:
        EXAMPLES[name] = dict(kind="surface", drive="six" if name.startswith("BLDC") else "sine",
                               outer=outer, slots=q, poles=p, span=span, radius=float(r),
                               stack=float(stack), depth=float(depth), yoke=float(yoke), back=float(yoke),
                               height=float(h), width=float(width), arc=float(arc), mouth=float(mouth),
                               root=float(root), rpm=float(rpm), turns=turns, gap=max(.25, r * .014),
                               bus=float(bus), drag=.002 if r < 20 else .04, current=float(current))
    for name, base, params in [
            ("Buried arc · compact", "BLDC · robot joint", dict(kind="buried", drive="sine", bridge=.5)),
            ("Buried arc · distributed", "PMSM · short pitch", dict(kind="buried", bridge=1.)),
            ("Reluctance · 6 pole", "Synchronous reluctance", dict(slots=36, poles=6, root=65., mouth=50., current=12.)),
            ("Wound field · 8 pole", "Wound-field synchronous", dict(poles=8, span=3, mouth=65., root=75.)),
            ("Switched reluctance · 12/8", "Switched reluctance", dict(slots=12, poles=8, root=78., turns=18)),
            ("Switched reluctance · 18/12", "Switched reluctance", dict(slots=18, poles=12, root=90., turns=12))]:
        EXAMPLES[name] = EXAMPLES[base] | params
    for name, t in EXAMPLES.items():
        t["template"] = name
        if t["kind"] not in ("dc", "switched", "induction"):
            depth = t.get("depth", 11.)
            t.setdefault("mouth", 34. if t.get("outer") else 38.)
            r = t.get("radius", 32.) - depth
            fillet = min(.12 * depth, .65 * pi * r * t.get("width", 52.) / (100*t.get("slots", 12)))
            t.update(tip=9., shoulder=16., fillet=round(fillet, 2))


_add_examples()
TEMPLATES = EXAMPLES  # Existing project scripts import the machine library by this name.
DEFAULT = dict({k: v[2] for k, v in FIELDS.items()}, kind="surface", outer=False,
               drive="sine", laminated=True, nonlinear=False, magnetic3D=False, round_wire=False, packing="Staggered",
               wireShape="Round", layers="Left first", duty=[], template="", section="", section_source="", cad=None)
KINDS = {t["kind"] for t in EXAMPLES.values()}


def balanced_winding(d):
    return d.slots // gcd(d.slots, d.poles // 2) % 3 == 0 and d.span * 2 <= d.slots


def field_value(key, value):
    label, _, default, low, high = FIELDS[key]
    if (type(value) not in (float, int) or not low <= value <= high or
            (type(default) is int and int(value) != value)):
        raise ValueError(f"{label} must be in [{low}, {high}]" +
                         (" and integral." if type(default) is int else "."))
    return type(default)(value)


def design(data):
    if not isinstance(data, dict) or set(data) - DEFAULT.keys() - PRESETS.keys():
        raise ValueError("Unknown project format or parameter.")
    data = data.copy()
    for group in PRESETS:
        if group in data:
            data = material(group, data.pop(group)) | data
    if "wireShape" in data:
        data.setdefault("round_wire", True)
    if "laminated" not in data:
        data["laminated"] = laminated_grade(DEFAULT | data)
    d = SimpleNamespace(**(DEFAULT | data))
    from .wires import LAYERS, PACKING, SHAPES
    if (type(d.round_wire) is not bool or d.layers not in LAYERS or d.packing not in PACKING
            or d.wireShape not in SHAPES):
        raise ValueError("Invalid wire layout.")
    if not isinstance(d.template, str) or d.template and d.template not in EXAMPLES:
        raise ValueError("Unknown template.")
    if d.cad is not None:
        from .cad import validate
        validate(d)
    for key in FIELDS:
        setattr(d, key, field_value(key, getattr(d, key)))
    if d.terminalR and d.kind in ("switched", "dc", "induction"):
        raise ValueError("Terminal resistance override requires a three-phase star winding.")
    if (type(d.kind) is not str or d.kind not in KINDS or d.drive not in ("six", "sine", "pulse")
            or type(d.outer) is not bool or type(d.nonlinear) is not bool
            or type(d.magnetic3D) is not bool or type(d.laminated) is not bool):
        raise ValueError("Invalid machine, drive or solver selection.")
    if d.magnetic3D and d.kind in ("dc", "induction"):
        raise ValueError("3D magnetics requires a field model.")
    if not isinstance(d.duty, list) or len(d.duty) > 20:
        raise ValueError("Enter at most 20 duty segments.")
    for row in d.duty:
        if (not isinstance(row, list) or len(row) != 3 or
                not all(type(x) in (int, float) and 0 <= x <= limit
                        for x, limit in zip(row, (86400, 120000, 1))) or row[0] < .1):
            raise ValueError("Duty rows need seconds, rpm and a current fraction from 0 to 1.")
    d.duty = [row.copy() for row in d.duty]
    if not isinstance(d.section_source, str) or d.section_source and d.section_source not in SECTIONS:
        raise ValueError("Unknown stator section source.")
    if d.section != "" or d.cad is not None:
        d.section_source = ""
    if d.section != "":
        if d.cad is not None or d.kind in ("induction", "dc"):
            raise ValueError("Stator sections require a parametric field model.")
        shape = section_shape(d.section, vars(d))
        for key, value in shape.items():
            setattr(d, key, value)
    if 0 < d.rotorStack < 2:
        raise ValueError("Use a rotor stack of 2–500 mm or zero for the default length.")
    if d.poles % 2:
        raise ValueError("Use an even pole count.")
    if d.kind == "dc":
        if d.brush >= d.bus:
            raise ValueError("Brush drop must be below bus voltage.")
        return d
    if d.kind == "induction":
        return d
    if (d.kind == "switched") != (d.drive == "pulse"):
        raise ValueError("Pulsed independent phase drive is specific to switched reluctance.")
    if d.kind == "switched" and (d.slots % 6 or d.slots * 2 != d.poles * 3 or d.span != 1):
        raise ValueError("Use 6/4 slots/poles or a multiple, with one-slot coil span.")
    if d.kind == "reluctance" and d.drive != "sine":
        raise ValueError("Use sinusoidal drive for reluctance machines.")
    if d.span * 2 > d.slots:
        raise ValueError(f"Reduce coil span to {d.slots // 2} slots or less.")
    if d.slots % 3:
        raise ValueError("For a balanced three-phase winding, choose a slot count divisible by three.")
    if not balanced_winding(d):
        raise ValueError("These poles do not balance all three phases. Select another pole count.")
    if d.samples % 6:
        raise ValueError("Use a multiple of six cycle samples.")
    if d.cad is not None:
        return d
    inside = d.depth + d.yoke if d.outer else (
        d.gap + d.height + d.back + (d.bridge if d.kind == "buried" else 0))
    if d.radius - inside < 1:
        raise ValueError("Leave at least 1 mm of bore radius.")
    if not .04 <= d.stack / (d.depth + d.yoke) <= 60:
        raise ValueError("Stack length must be 0.04–60 times the stator build.")
    floor = d.floor or d.width
    if not 15 <= floor <= 80:
        raise ValueError("Use 15–80% floor width or 0 to match the slot body.")
    if d.bow:
        t = np.clip(.5 + (floor-d.width)/(8*d.bow), 0, 1)
        extreme = d.width + (floor-d.width)*t + 4*d.bow*t*(1-t)
        if not 10 <= extreme <= 90:
            raise ValueError("Reduce wall bow to keep the slot and tooth separate.")
    limit = fillet_limit(d.radius, d.depth, d.outer, d.slots, floor)
    if d.fillet > limit:
        raise ValueError(f"Root fillet too large. Use at most {limit:.3g} mm for this slot.")
    return d


def winding_pattern(d):
    """Double-layer star winding. Assign one outgoing side per slot by EMF belt."""
    n = np.arange(d.slots)
    a = 2 * pi * (n + d.span / 2) * (d.poles // 2) / d.slots
    belt = np.floor(a * 3 / pi + .5 + 1e-9).astype(int) % 6
    outgoing = np.eye(3)[(2 * belt) % 3] * (-1.) ** belt[:, None]
    if d.kind == "switched":
        outgoing = np.eye(3)[n % 3] * (-1.) ** (n // 3)[:, None]
    returns = -np.roll(outgoing, d.span, axis=0)
    matrix = outgoing + returns
    factor = abs(np.exp(1j * a) @ matrix[:, 0]) * 1.5 / d.slots
    if d.kind == "switched":
        factor = None
    return outgoing, returns, matrix, factor


def winding_geometry(d):
    """Area, fill, length and phase resistance at 20 °C before any measurement override."""
    radius = d.radius + (-1 if d.outer else 1) * d.depth / 2
    area = 2 * pi * radius * d.depth * d.width / (100 * d.slots)
    if d.cad is not None:
        radius, area = d.coil_radius, d.coil_area
    elif d.mouth < 100 or d.tip or d.fillet or d.floor or d.bow:
        start = d.tip * d.depth / 100
        depth = np.linspace(start, d.depth, 513)
        r = d.radius + (-1 if d.outer else 1) * depth
        widths = r * slot_width(d, depth)
        widths[[0, -1]] *= .5
        area = widths.sum() * (d.depth-start) / 512 * 2 * pi / d.slots
        radius = widths @ r / widths.sum()
    if d.round_wire:
        from .wires import area as wire_area
        wire = wire_area(d)
        fill = 200 * d.turns * wire / area
    else:
        fill = d.fill
        wire = area * fill / (200 * d.turns)
    end = 2 * radius * np.sin(pi * d.span / d.slots) + d.end
    length = 2e-3 * (d.stack + end) * d.turns * d.slots / 3
    resistance = d.rho20 * .001 * length / wire
    return wire, fill, length, resistance


def winding(d):
    outgoing, returns, matrix, factor = winding_pattern(d)
    if factor is not None and factor < .02:
        raise ValueError("This coil span cancels the fundamental. Change the span or pole count.")
    wire, fill, length, resistance = winding_geometry(d)
    if d.terminalR:
        resistance = .0005 * d.terminalR / (1 + .01 * d.alpha * (d.terminalTemp - 20))
    labels = [["ABC"[np.argmax(abs(row))] + ("+" if sum(row) > 0 else "−")
               for row in layer] for layer in (outgoing, returns)]
    return SimpleNamespace(matrix=matrix * d.turns, sides=np.array([outgoing, returns]),
                           labels=labels, kw=factor,
                           wire=wire, fill=fill, length=length, resistance=resistance)
