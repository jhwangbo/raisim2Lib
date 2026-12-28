"""Synthetic inputs for Motor Workbench tests and benchmarks."""
from math import cos, sin, tau


def rectangular_winding(width=1.47, height=2.26):
    return dict(slots=27, poles=30, radius=41., depth=16., width=68., floor=70.,
                mouth=45., tip=3., shoulder=4., fillet=.3, turns=12, samples=12,
                nonlinear=False, round_wire=True, wireShape="Rectangular",
                wireWidth=width, wireHeight=height, packing="Square", layers="Right first")


def motor_step(path, thickness=3.):
    lines = []

    def add(text):
        ref = f"#{len(lines) + 1}"
        lines.append(ref + "=" + text + ";")
        return ref

    def solid(polygon):
        n = len(polygon)
        points = [add(f"CARTESIAN_POINT('',({x/1000:.13f},{y/1000:.13f},{z}))")
                  for z in (-.015, .015) for x, y in polygon]
        faces = []
        for indices in [range(n - 1, -1, -1), range(n, 2*n),
                        *[(i, (i+1) % n, (i+1) % n + n, i+n) for i in range(n)]]:
            loop = add("POLY_LOOP('',(" + ",".join(points[j] for j in indices) + "))")
            bound = add(f"FACE_OUTER_BOUND('',{loop},.T.)")
            faces.append(add(f"FACE('',({bound}))"))
        shell = add("CLOSED_SHELL('',(" + ",".join(faces) + "))")
        add(f"FACETED_BREP('',{shell})")

    def ring(parts, low, high, width):
        for j in range(parts):
            a = j * tau / parts
            half = tau * width / (2 * parts)
            solid([(r*cos(t), r*sin(t)) for r, t in
                   [(low, a-half), (high, a-half), (high, a+half), (low, a+half)]])

    ring(12, 34., 40., 1.)
    ring(12, 27., 32.5, .55)
    ring(10, 25. - thickness, 25., .75)
    ring(10, 15., 24. - thickness, 1.)
    path.write_text("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n" +
                    "\n".join(lines) + "\nENDSEC;\nEND-ISO-10303-21;\n")
    return [1]*12 + [3]*12 + [4]*10 + [2]*10


def motor_drawing(path):
    """Independent binary STL solids, with multiple slots and magnets per file."""
    from struct import pack

    def ring(name, count, inner, outer, fraction):
        faces = []
        for i in range(count):
            a = i * tau / count
            h = fraction * tau / (2 * count)
            points = [(r*cos(t), r*sin(t), z) for z in (-26., -5.)
                      for r, t in ((inner, a-h), (outer, a-h), (outer, a+h), (inner, a+h))]
            for p, q, r, s in [(0, 3, 2, 1), (4, 5, 6, 7),
                               *[(k, (k+1)%4, 4+(k+1)%4, 4+k) for k in range(4)]]:
                for j, k in [(q, r), (r, s)]:
                    faces.append(pack("<12fH", 0, 0, 0, *points[p], *points[j], *points[k], 0))
        (path / name).write_bytes(pack("<80sI", b"solid", len(faces)) + b"".join(faces))

    ring("Stator_Lamination.stl", 12, 34., 40., .98)
    ring("Rotor_Lamination.stl", 10, 15., 21., .98)
    ring("Stator_Stator_Slot_Area.STL", 12, 27., 32.5, .55)
    ring("Rotor_Magnet.stl", 10, 22., 25., .75)
    (path / "Stator_End_Winding__Rear_.stl").write_bytes(b"excluded")
