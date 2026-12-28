"""Compare realizable three-phase windings at the requested mechanical speed."""
from functools import lru_cache
from math import gcd, lcm, pi, sqrt
from types import SimpleNamespace

import numpy as np

from .design import DEFAULT, FIELDS, balanced_winding, design, field_value, winding_pattern
from .magnetic import COIL, DomainMesh, check_resolution
from .sections import fillet_limit, section_shape, slot_width


@lru_cache(maxsize=512)
def _mesh_error(rotor, parameters):
    d = SimpleNamespace(cad=None, **dict(parameters))
    try:
        mesh = DomainMesh(d, rotor)
        mesh.triangle_geometry()
        if not rotor and getattr(d, "round_wire", False):
            from . import wires
            group = (mesh.groups == 0) & (mesh.material == COIL)
            edges = wires.outline(mesh.xy[mesh.tri[group]] * 1000)
            wires.pack(d, wires.coordinates(edges)[0])
    except ValueError as error:
        return ("Rotor" if rotor else "Stator") + " mesh. " + str(error)
    return None


def check_profile(d):
    check_resolution(d)
    for rotor, keys in [(False, "slots depth width mouth floor bow tip shoulder fillet yoke"),
                        (True, "poles gap kind arc height bridge root back")]:
        fields = ("outer radius mesh " + keys).split()
        if not rotor and d.round_wire:
            fields += ("round_wire wireShape diameter wireWidth wireHeight insulation strands "
                       "liner turns packing layers wireX wireY").split()
        error = _mesh_error(rotor, tuple((k, getattr(d, k)) for k in fields))
        if error:
            raise ValueError(error)


def winding_metrics(d):
    pulse = d.kind == "switched"
    hz = d.rpm * d.poles / (60 if pulse else 120)
    order = lcm(d.slots, d.poles) if d.kind in ("surface", "buried") else 0
    sectors = gcd(d.slots, d.poles)
    balanced = not pulse and balanced_winding(d)
    repeats = gcd(d.slots, d.poles // 2) if balanced else 0
    kw = winding_pattern(d)[3] if balanced else None
    return d.slots, d.poles, d.span, kw, hz, order, sectors, repeats


def pole_help(project, topic, poles=0):
    """Explain the selected design or a prospective row without running a field solve."""
    return _pole_help(topic, project["kind"], project["slots"], poles or project["poles"],
                      project["span"], project["rpm"])


@lru_cache(maxsize=256)
def _pole_help(topic, kind, slots, poles, span, rpm):
    d = SimpleNamespace(kind=kind, slots=slots, poles=poles, span=span, rpm=rpm)
    _, _, _, kw, hz, order, sectors, repeats = winding_metrics(d)
    pulse = kind == "switched"
    pairs = poles // 2
    if topic == "Poles":
        if pulse:
            return ("Rotor teeth",
                    "Each projecting iron tooth moves toward an energized stator tooth. "
                    "One tooth pitch completes a reluctance cycle.",
                    f"{poles} teeth give a mechanical pitch of {360/poles:.2f}°.",
                    "The independent three-phase drive supports 6 stator slots and 4 rotor teeth "
                    "or equal multiples of that combination.")
        return ("Rotor poles",
                "This count includes both north and south poles. A pole pair spans one "
                "electrical cycle. The angle between adjacent poles is the mechanical pole pitch.",
                f"{poles} poles = {pairs} pole pairs. Pitch = 360° / {poles} = {360/poles:.2f}°.",
                "At a fixed shaft speed, more pole pairs raise the electrical frequency. "
                "Compare winding factor and steel losses before choosing.")
    if topic == "Winding factor":
        title = "Fundamental winding factor  ·  kw"
        if pulse:
            return (title, "This factor compares how the coil voltages add in an AC winding.",
                    "The switched reluctance drive energizes individual phases in pulses.",
                    "A dash means this measure does not apply. Compare torque and current instead.")
        example = ("No balanced three-phase winding is available for this combination."
                   if kw is None else
                   f"kw = {kw:.3f}. The winding retains {kw*100:.1f}% of the ideal fundamental voltage.")
        return (title,
                "Coils in different slots produce voltages at different electrical angles. "
                "This ratio compares their combined fundamental voltage with perfectly aligned, "
                "full-pitch coils of the same turn count.",
                example,
                "Values closer to 1 mean less cancellation. Changing the coil span changes this "
                "factor. Check torque ripple and voltage limits separately.")
    if topic == "Symmetry":
        return ("Rotational symmetry",
                "Count how many identical slot and pole patterns fit around one turn, ignoring "
                "magnetic polarity. This is the greatest common divisor of slots and poles.",
                f"GCD({slots}, {poles}) = {sectors}. The pattern repeats every "
                f"360° / {sectors} = {360/sectors:.2f}°.",
                "More sectors give more evenly repeated geometry. For similar winding factors "
                "the ranking favors more sectors. Check winding repeats for polarity.")
    if topic == "Winding repeats":
        if pulse:
            return ("Winding repeats", "This count describes a repeating AC phase and polarity pattern.",
                    "The switched reluctance model uses independently pulsed phases.",
                    "Use the symmetry column to compare the repeating geometry.")
        example = (f"GCD({slots}, {pairs}) = {repeats}. The winding repeats every {360/repeats:.2f}°."
                   if repeats else "A balanced winding is required to calculate this count.")
        return ("Winding repeats",
                "A repeat must preserve the phase and current direction of every coil side. "
                "Use the greatest common divisor of slots and pole pairs.",
                example,
                "A geometric sector can reverse the polarity. When that happens, two sectors "
                "make one complete winding repeat.")
    if topic == "Hz":
        if pulse:
            return ("Rotor tooth passage frequency",
                    "Hertz counts how many rotor teeth pass one fixed stator tooth each second.",
                    f"{rpm:g} rpm x {poles} teeth / 60 = {hz:.1f} Hz.",
                    "This sets the repetition rate per phase. The inverter switching frequency is independent.")
        return ("Electrical frequency  ·  Hz",
                "One pole pair passes a fixed stator point in one electrical cycle. "
                "Divide shaft speed in rpm by 60 and multiply by the pole-pair count.",
                f"{rpm:g} rpm x {pairs} pole pairs / 60 = {hz:.1f} Hz.",
                "At higher frequencies the drive must supply faster current cycles. "
                "Check voltage headroom and iron loss at the intended speed.")
    if topic == "Order":
        example = (f"LCM({slots}, {poles}) = {order} periods per turn, or {360/order:.3g}° per period."
                   if order else "This model has no permanent magnets. The table leaves order blank.")
        return ("Cogging order",
                "Permanent magnets tend to align with stator teeth even at zero current. "
                "For a regular motor the least common multiple of slots and poles gives the "
                "nominal number of cogging periods per mechanical revolution.",
                example,
                "Higher order means closer spacing between peaks. Use the solved cogging waveform "
                "for their amplitude and check that cycle sampling resolves it.")
    if topic == "Slots":
        return ("Stator slots",
                "Slots are the spaces between the stator teeth that hold the winding conductors.",
                f"{slots} slots give a mechanical slot pitch of 360° / {slots} = {360/slots:.2f}°.",
                "Teal counts are multiples of six for the pulsed drive." if pulse else
                "Teal counts are divisible by three. The pole count and coil span also affect balance.")
    if topic == "Span":
        return ("Coil span",
                "Span counts the slot pitches between the outgoing and returning sides of one coil.",
                f"{span} x 360° / {slots} = {span*360/slots:.2f}° of mechanical separation.",
                "This drive uses one-slot tooth coils." if pulse else
                "A span of one wraps a single tooth. Longer spans change winding factor and add end copper.")
    raise ValueError(f"Unknown winding metric {topic!r}.")


def evaluate(project):
    d = design(project)
    if d.kind == "dc":
        return [], "Brushed DC uses measured armature constants. No slot design is modeled."
    if d.kind == "induction":
        return [], f"Circuit only. Synchronous speed is {120 * d.frequency / d.poles:g} rpm at {d.frequency:g} Hz."
    row = list(winding_metrics(d))
    if row[3] is not None and row[3] < .02:
        raise ValueError("This coil span cancels the fundamental. Change the span or pole count.")
    check_profile(d)
    pulse = d.kind == "switched"
    if pulse:
        row[3] = 0.
        return row, "One-slot coils. Use 6/4 or multiples for the independent three-phase pulse sequence."
    q = d.slots / (3 * d.poles)
    note = "Single-tooth coils keep ends short." if d.span == 1 else "Longer coil spans increase end copper."
    if row[3] < .85:
        note = "Weak fundamental. Try a higher winding factor."
    return row, f"{q:.3g} slots/pole/phase. {note}"


@lru_cache(maxsize=128)
def _rank_poles(settings):
    """Screen the actual winding, including its current pitch, for each even count."""
    base = dict(settings)
    slots, span = base["slots"], base["span"]
    pulse = base["kind"] == "switched"
    eligible, other, excluded = [], [], []
    for poles in range(2, 65, 2):
        try:
            row, _ = evaluate(dict(base, poles=poles))
        except ValueError as error:
            excluded.append((poles, str(error)))
            continue
        # Do not rank spatial aliases or coils spanning multiple pole pitches.
        pitch = span * poles / slots
        if pulse or (.5 <= pitch <= 1.5 and row[3] >= .8):
            eligible.append(tuple(row))
        else:
            other.append(tuple(row))

    # Within 0.025 of the best factor prefer more repeating sectors,
    # then signed winding repeats. Break equivalent ties by lower frequency.
    ranked = []
    while eligible and len(ranked) < 4:
        best = max(row[3] for row in eligible)
        group = [row for row in eligible if row[3] >= best - .025]
        choice = max(group, key=lambda r: (r[6], r[7], round(r[3], 10), -r[1]))
        eligible.remove(choice)
        ranked.append(choice)
    other = sorted(other + eligible)
    blocked = []
    for poles, reason in excluded:
        row = winding_metrics(SimpleNamespace(**base, poles=poles))
        blocked.append((row, reason))
    blocked.sort(key=lambda item: (item[0][3] is None, -(item[0][3] or 0.), item[0][1]))
    rows = ranked + other + [row for row, _ in blocked]
    reasons = ("",) * (len(ranked) + len(other)) + tuple(reason for _, reason in blocked)
    table = (tuple(rows), reasons, len(ranked))
    return (tuple(ranked), tuple(other), tuple(excluded)), table


def _comparison(project):
    if project.get("cad") is not None or project.get("kind") in ("dc", "induction"):
        return ((), (), ()), ((), (), 0)
    project = {"kind": DEFAULT["kind"]} | project
    for key in ("slots", "span", "rpm"):
        project[key] = field_value(key, project.get(key, DEFAULT[key]))
    # Mechanical speed affects the displayed Hz, but never the ordering.
    settings = tuple(sorted((key, value) for key, value in project.items()
                            if key not in ("poles", "duty", "template")))
    return _rank_poles(settings)


def pole_options(project):
    return _comparison(project)[0]


def pole_table(project):
    """All pole counts, including winding metrics when only the mesh is blocked."""
    return _comparison(project)[1]


def candidates(project):
    return pole_options(project)[0]


def profile(project):
    """Sample a section including exact shoe, shoulder and root endpoints."""
    d = SimpleNamespace(**project)
    start = d.tip / 100
    shoulder = start + d.shoulder / 100
    foot = 1 - d.fillet / d.depth
    t = np.unique(np.r_[0., start, np.linspace(shoulder, foot, 13),
                        foot + (1-foot)*np.sin(np.linspace(0., pi/2, 10))])
    return np.column_stack([t, slot_width(d, t*d.depth)]).tolist()


class SectionDraft:
    """Keep dimensional edits local to the picker until the user applies them."""

    size_keys = ("radius", "depth", "yoke", "back", "gap", "stack", "rotorStack")
    shape_keys = ("width", "mouth", "tip", "shoulder", "floor", "bow", "fillet")

    def __init__(self, base):
        self.base = base.copy()
        self.original = base.copy()
        self.shapes = {}
        if base.get("section_source"):
            self.shapes[base["section_source"]] = {k: base[k] for k in self.shape_keys}

    def reset(self, name):
        self.shapes.pop(name, None)
        self.base.update({k: self.original[k] for k in self.size_keys})

    def preview(self, name, slots, poles, span, outer, rpm, mesh):
        p = section_project(self.base, name, slots, poles, span, outer, rpm, mesh)
        if name in self.shapes:
            p.update(self.shapes[name], section="", section_source=name)
            limit = fillet_limit(p["radius"], p["depth"], outer, slots, p["floor"] or p["width"])
            p["fillet"] = min(p["fillet"], limit)
        result = preview(p)
        result["dimensions"] = self.dimensions(p)
        return p, result

    @staticmethod
    def scales(p):
        """Millimetres per project unit. Widths follow the arc at their own depth."""
        depth, radius = p["depth"], p["radius"]
        sign = -1 if p["outer"] else 1
        start = depth * (p["tip"] + p["shoulder"]) / 100
        pitch = 2 * pi / p["slots"] / 100
        mid = (start + depth - p["fillet"]) / 2
        return dict(width=(radius + sign * start) * pitch,
                    floor=(radius + sign * depth) * pitch,
                    mouth=radius * pitch * p["width"] / 100,
                    bow=(radius + sign * mid) * pitch,
                    tip=depth / 100, shoulder=depth / 100)

    @classmethod
    def dimensions(cls, p):
        scales = cls.scales(p)
        result = {}
        body = p["width"]
        floor = p["floor"] or body
        for key in cls.size_keys + cls.shape_keys:
            low, high = FIELDS[key][3:]
            if key == "floor":
                low = 15.
            if key in ("width", "floor"):
                other = floor if key == "width" else body
                if key == "width" and not p["floor"]:
                    low, high = max(low, 10 - p["bow"]), min(high, 90 - p["bow"])
                elif p["bow"] < 0:
                    extra = max(0., 2*sqrt(-p["bow"]) - sqrt(max(0., other-10)))
                    low = max(low, 10 + extra**2 + 1e-9)
                elif p["bow"] > 0:
                    extra = max(0., 2*sqrt(p["bow"]) - sqrt(90-other))
                    high = min(high, 90 - extra**2 - 1e-9)
            if key == "bow":
                # Extremes of the quadratic wall must stay within 10–90% of pitch.
                low = max(low, -((sqrt(body-10) + sqrt(max(0., floor-10))) / 2)**2 + 1e-9)
                high = min(high, ((sqrt(90-body) + sqrt(90-floor)) / 2)**2 - 1e-9)
            if key == "fillet":
                high = fillet_limit(p["radius"], p["depth"], p["outer"], p["slots"], floor)
            scale = max(0., scales.get(key, 1.))
            value = floor if key == "floor" else p[key]
            result[key] = (value * scale, low * scale, high * scale)
        result["rotorStack"] = (p["rotorStack"] or p["stack"], *FIELDS["stack"][3:])
        result["pitch"] = tuple(v * 2 * pi / p["slots"] for v in result["radius"])
        return result

    def edit(self, p, key, mm):
        if not np.isfinite(mm):
            return
        _, low, high = self.dimensions(p)[key]
        if high <= low:
            return
        value = min(high, max(low, mm)) / self.scales(p).get(key, 1.)
        if key == "pitch":
            low, high = FIELDS["radius"][3:]
            self.base["radius"] = min(high, max(low, value * p["slots"] / (2 * pi)))
            return
        if key in self.size_keys:
            self.base[key] = value
            return
        name = p["section"] or p["section_source"]
        shape = self.shapes.setdefault(name, {k: p[k] for k in self.shape_keys})
        low, high = FIELDS[key][3:]
        shape[key] = min(high, max(15. if key == "floor" else low, value))


def section_project(base, name, slots, poles, span, outer, rpm, mesh):
    project = dict(base, slots=slots, poles=poles, span=span, outer=outer, rpm=rpm,
                   template="", section=name, section_source="", mesh=mesh)
    project.update(section_shape(name, project))
    return project


def preview(project):
    result = dict(points=profile(project), suggestions=candidates(project),
                  pitch=2*pi*project["radius"]/project["slots"], valid=False)
    try:
        row, note = evaluate(project)
        result.update(note=note, metrics=row, valid=True)
    except ValueError as error:
        result["note"] = str(error)
    return result


def describe(project):
    if project["cad"] is not None:
        return [], "Counts follow the assigned CAD solids."
    try:
        row, note = evaluate(project)
        if not row:
            return [], note
        _, _, span, kw, hz, _, sectors, _ = row
        terms = [("Span", f"Span {span}")]
        if kw:
            terms.append(("Winding factor", f"kw {kw:.3f}"))
        unit = "sector" if sectors == 1 else "sectors"
        terms.extend([("Hz", f"{hz:.0f} Hz"), ("Symmetry", f"{sectors} {unit}")])
        return terms, note
    except ValueError as error:
        return [], str(error)
