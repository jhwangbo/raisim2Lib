"""Physical invariants and integration checks for the motor workbench."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from examples.motor_workbench.tests.motor_fixture import motor_drawing, motor_step
from examples.motor_workbench.__main__ import encode
from examples.motor_workbench.cad import Preview, check_period, contour_area
from examples.motor_workbench.guidance import (SectionDraft, candidates, pole_help, pole_options,
                                           pole_table, preview, section_project)
from examples.motor_workbench.sections import SECTIONS, slot_width
from examples.motor_workbench.materials import PRESETS, identify
from examples.motor_workbench.design import EXAMPLES, design, winding
from examples.motor_workbench.magnetic import Domain, Machine, MU0, trace
from examples.motor_workbench.performance import RPM, analyze, cogging_samples, conduction_voltage, differentiate
from examples.motor_workbench.thermal import sector_intervals, sector_radii, thermal

import numpy as np

BLDC = EXAMPLES["BLDC · external rotor"]


class MagneticTests(unittest.TestCase):
    def test_progress_counts_completed_positions_in_symmetry_order(self):
        updates = []
        params = dict(BLDC, samples=36, drive="sine", outer=False, slots=27, poles=30, fillet=.3)
        result = analyze(params, False, progress=lambda label, value: updates.append((label, value)))
        self.assertEqual([label for label, _ in updates if label.startswith("Magnetic field")],
                         [f"Magnetic field   {i} / 36" for i in range(37)])
        values = [value for _, value in updates]
        self.assertTrue(all(0 <= value < 1 for value in values))
        self.assertEqual(values, sorted(values))
        self.assertEqual(result["torque"], analyze(params, False)["torque"])

    def test_fourier_partition_and_sine(self):
        t = np.arange(80) * math.tau / 80
        transform = trace(t, 24)
        np.testing.assert_allclose(transform @ np.ones(80), np.eye(25)[0], atol=1e-12)
        np.testing.assert_allclose(transform @ np.cos(7*t),
                                   np.eye(25)[7] * .5 * np.sinc(7/80)**2, atol=1e-12)
        np.testing.assert_allclose(differentiate(np.sin(3*t[:, None]))[:, 0],
                                   3*np.cos(3*t), atol=1e-12)

    def test_energy_derivative(self):
        for outer in (True, False):
            d = design(dict(BLDC, outer=outer))
            motor = Machine(d, winding(d))
            current = np.array([9., -9., 0.])

            def solve(angle):
                torque, _, a, b, *_ = motor.solve(angle, current)
                energy = .5 * motor.length / MU0 * (
                    a[:, 0] @ motor.s.source @ current + b[:, 0] @ motor.r.source[:, 0])
                return energy, torque[0]

            angle, h = .174, 1.e-6
            derivative = (solve(angle+h)[0] - solve(angle-h)[0]) / (2*h)
            self.assertAlmostEqual(derivative, solve(angle)[1], delta=1e-5)

    def test_maxwell_stress_in_air_gap(self):
        for outer in (True, False):
            d = design(dict(BLDC, outer=outer))
            motor = Machine(d, winding(d))
            torque, _, _, _, sa, rb = motor.solve(.17, [12., 0., -12.])
            n = np.arange(1, motor.order + 1)
            r = math.sqrt(motor.s.radius * motor.r.radius)
            stator, rotor = sa[1:, 0], rb[1:, 0]
            radial = 1j*n*(stator+rotor)/(2*r*np.cosh(n*motor.width/2))
            tangential = n*(rotor-stator)/(2*r*np.sinh(n*motor.width/2))
            stress = 4*math.pi*r**2*motor.length*np.vdot(radial, tangential).real/MU0
            self.assertAlmostEqual(torque[0], stress, places=8)

    def test_switched_reluctance(self):
        params = EXAMPLES["Switched reluctance"]
        r = analyze(params, False)
        currents = np.array([r["waveform"]["current"+p] for p in 'ABC'])
        np.testing.assert_allclose(currents.sum(axis=0), params["current"])
        self.assertTrue(np.all(currents >= 0))
        self.assertAlmostEqual(r["losses"]["copper"], params["current"]**2*r["resistance"])
        self.assertAlmostEqual(r["cogging"], 0.)
        self.assertGreater(r["torque"], 0.)
        self.assertIsNone(r["xml"])

    def test_cycle_matches_independent_positions(self):
        from examples.motor_workbench.cad import prepare
        from examples.motor_workbench.performance import drive

        with tempfile.TemporaryDirectory() as root:
            motor_drawing(Path(root))
            imported = Preview(root, vars(design(BLDC))).project()
            cases = [dict(BLDC, samples=72), dict(BLDC, samples=12, nonlinear=True),
                     dict(EXAMPLES["Surface PMSM"], samples=18, advance=19.),
                     dict(EXAMPLES["Switched reluctance"], samples=12),
                     dict(EXAMPLES["Wound-field synchronous"], samples=12),
                     dict(EXAMPLES["Synchronous reluctance"], samples=12),
                     dict(imported, samples=42, diameter=.7)]
            for project in cases:
                d = design(project)
                with self.subTest(kind=d.kind, samples=d.samples):
                    if d.cad:
                        prepare(d)
                    machine = Machine(d, winding(d))
                    cycles = d.poles if d.kind == "switched" else d.poles // 2
                    electrical = (np.arange(d.samples) + .5) * math.tau / d.samples
                    unit, dq = drive(machine, electrical)
                    currents = d.current * unit[:, :, None] * np.array([0., .5, 1.])
                    if dq is not None:
                        currents = np.concatenate((currents, d.current * dq[:, 1, :, None]), axis=2)
                    rotations = machine.rotations(currents, cycles)
                    if d.cad:
                        self.assertFalse(rotations)
                    elif d.kind == "surface" and d.outer:
                        self.assertEqual(len(rotations), 5)
                    angles = electrical / cycles
                    indices = []
                    for j, values in machine.solve_cycle(angles, cycles, currents, None):
                        indices.append(j)
                        expected = machine.solve(angles[j], currents[j])
                        for actual, reference in zip(values, expected):
                            np.testing.assert_allclose(actual, reference, rtol=1e-8, atol=1e-10)
                    self.assertEqual(sorted(indices), list(range(d.samples)))

    def test_asymmetric_loads_and_cancellation(self):
        d = design(BLDC)
        machine = Machine(d, winding(d))
        cycles = d.poles // 2
        angles = (np.arange(72) + .5) * math.tau / (72 * cycles)
        currents = np.random.default_rng(32).normal(size=(72, 3, 2))
        self.assertFalse(machine.rotations(currents, cycles))
        for j, values in machine.solve_cycle(angles, cycles, currents, None):
            reference = machine.solve(angles[j], currents[j])
            np.testing.assert_allclose(values[0], reference[0], atol=1e-10)
        with self.assertRaises(InterruptedError):
            next(machine.solve_cycle(angles, cycles, currents, lambda: True))

    def test_fine_cycle(self):
        from examples.motor_workbench.desktop import interactive
        self.assertEqual(interactive(BLDC)["samples"], 180)
        self.assertEqual(interactive(dict(BLDC, samples=12))["samples"], 12)
        self.assertEqual(interactive(dict(BLDC, nonlinear=True))["samples"], 72)
        result = analyze(dict(interactive(BLDC), samples=720), False)
        frames = result["frames"]
        self.assertEqual([f["index"] for f in frames], list(range(720)))
        degrees = np.arange(.25, 360., .5)
        np.testing.assert_allclose(result["waveform"]["degrees"], degrees)
        np.testing.assert_allclose(np.rad2deg([f["angle"] for f in frames]), degrees / (design(BLDC).poles // 2))

    def test_winding_and_six_step(self):
        d = design(BLDC)
        w = winding(d)
        self.assertAlmostEqual(w.kw, math.cos(math.pi/12)**2)
        np.testing.assert_allclose(w.matrix.sum(axis=0), 0)
        r = analyze(dict(BLDC, samples=72), heat=False)
        wave = r["waveform"]
        currents = np.column_stack([wave["current"+p] for p in 'ABC'])
        emf = np.column_stack([wave["emf"+p] for p in 'ABC'])
        np.testing.assert_allclose(currents.sum(axis=1), 0)
        np.testing.assert_allclose(abs(currents).sum(axis=1), 2*d.current)
        self.assertAlmostEqual((currents*emf).sum(axis=1).mean(),
                               r["torque"] * RPM*d.rpm, delta=.5)
        self.assertAlmostEqual(r["losses"]["copper"], 2*d.current**2*r["resistance"])
        self.assertTrue(all(v is None for v in r["map"][-1]))
        self.assertEqual(len(json.loads(encode(r))["frames"]), 72)
        with self.assertRaises(ValueError):
            conduction_voltage(currents, np.zeros_like(currents))

    def test_minimum_samples_at_commutation(self):
        r = analyze(dict(BLDC, samples=12, advance=15.), heat=False)
        self.assertTrue(math.isfinite(r["volts"]))
        self.assertIsNone(r["xml"])

    def test_refinement_and_scaling(self):
        a = analyze(BLDC, False)
        b = analyze(dict(BLDC, mesh=2), False)
        c = analyze(dict(BLDC, stack=70., rpm=1200.), False)
        self.assertLess(abs(a["torque"]/b["torque"]-1), .04)
        self.assertAlmostEqual(c["torque"], 2*a["torque"])
        self.assertAlmostEqual(c["emfRms"], a["emfRms"])

    def test_visible_motor_during_playback(self):
        from examples.motor_workbench.browser import Bindings
        scene = Bindings().session.scene
        for mode in (0, 1):
            def draw(rotor, stator):
                return scene.buffers(mode, 120, 0., False, True, bool(mode), rotor, stator, True)

            expected, lines = draw(True, True)
            recovered, edges = draw(False, False)
            np.testing.assert_array_equal(recovered, expected)
            np.testing.assert_array_equal(edges, lines)
            for array, width in ((recovered, 11), (edges, 3)):
                self.assertEqual(array.shape[1], width)
                self.assertEqual(array.dtype, np.float32)
                self.assertTrue(array.flags.c_contiguous)
            for visible in (True, False):
                isolated, _ = draw(visible, not visible)
                self.assertGreater(len(isolated), 0)
                self.assertLess(len(isolated), len(expected))

    def test_saturation_metrics(self):
        from examples.motor_workbench.scene import Scene
        p = dict(samples=12, current=32., knee=1.35)
        linear = analyze(p, False)
        result = analyze(dict(p, nonlinear=True), False)
        self.assertTrue(result["saturation"]["nonlinear"])
        self.assertLess(result["peak"], linear["peak"])
        self.assertGreater(result["saturation"]["stator"]["maxPct"], 0.)
        scene = Scene(p, result)
        faces, _ = scene.buffers(1, 0, 0., False, False, True, False, True, False, highlight=True)
        steel = faces[faces[:, 10] == 1].reshape(-1, 3, 11)
        a, b, c = steel[:, :, :3].transpose(1, 0, 2)
        area = abs(np.cross(b-a, c-a)[:, 2])
        above = steel[:, 0, 9] > p["knee"]
        np.testing.assert_array_equal(above, steel[:, 0, 6] == 1.)
        self.assertAlmostEqual(100 * area[above].sum()/area.sum(),
                               result["waveform"]["statorAboveKneePct"][0], places=4)
        for side in ("stator", "rotor"):
            v = result["waveform"][side + "AboveKneePct"]
            self.assertAlmostEqual(v.max(), result["saturation"][side]["maxPct"])
            self.assertAlmostEqual(v.mean(), result["saturation"][side]["meanPct"])

    def test_volume_field(self):
        from examples.motor_workbench.scene import Scene
        p = dict(samples=12, current=0., magnetic3D=True, angle3D=90.)
        result = analyze(p, False)
        v = result["magnetic3D"]
        self.assertEqual(v["cells"], v["material"].size)
        self.assertAlmostEqual(v["degrees"], 105.)
        self.assertLess(v["residual"], 1e-8)
        np.testing.assert_allclose(v["axial"], -v["axial"][::-1], atol=1e-6)
        np.testing.assert_allclose(v["radial"], v["radial"][::-1], atol=1e-6)
        np.testing.assert_allclose(v["magnitude"]**2,
                                   v["radial"]**2 + v["axial"]**2 + v["tangent"]**2, atol=1e-6)
        gap = v["profile"]["radial_T"]
        self.assertGreater(max(gap), .3)
        self.assertLess(gap[0], .01*max(gap))
        self.assertGreater(max(v["profile"]["axial_T"]), .03)
        half = analyze(dict(p, br=.61), False)["magnetic3D"]
        np.testing.assert_allclose(v["magnitude"], 2*half["magnitude"], atol=1e-6)
        scene = Scene(p, result)
        for section in (False, True):
            layer = len(v["z"])//2
            faces, lines = scene.buffers(5, 0, 0., True, False, False, True, True, True,
                                         layer=layer, slice_view=section, axial=section)
            self.assertTrue(np.isfinite(faces).all())
            self.assertGreater(len(lines), 1000)
            if section:
                np.testing.assert_allclose(faces[:, 2], v["profile"]["z_mm"][layer], atol=1e-5)
                self.assertAlmostEqual(faces[:, 9].max(), abs(v["axial"][layer]).max())
            else:
                self.assertGreater(np.ptp(faces[:, 2]), 30.)
        self.assertIn(b'"magnetic3D"', encode(result))

    def test_volume_open_slot_and_short_stack(self):
        from examples.motor_workbench.volume import centers, grid, sample, winding_loads
        from examples.motor_workbench.magnetic import COIL
        d = design(dict(samples=12, radius=150., gap=.05, stack=100., rotorStack=2.))
        m = Machine(d, winding(d))
        r, z, n, _, _ = grid(m)
        self.assertGreaterEqual((abs(centers(z)) < .001).sum(), 4)
        radius = centers(r)
        gap = (radius > m.r.radius) & (radius < m.s.radius)
        self.assertEqual(gap.sum(), 2)
        xy = (radius[:, None]*np.exp(2j*np.pi*(np.arange(n)+.5)/n)).ravel()
        points = np.column_stack((xy.real, xy.imag))
        for side in (m.r, m.s):
            tags, _, groups, elements = sample(side, None, points, d)
            self.assertFalse(tags.reshape(-1, n)[gap].any())
            if not side.rotor:
                source = winding_loads(side, np.array([8., -4., -4.]), points, tags, groups, elements)
                self.assertFalse(source[tags != COIL].any())
                self.assertGreater(np.linalg.norm(source), 0.)
                self.assertAlmostEqual(source.sum(), 0., places=12)

    def test_missing_volume_winding(self):
        project = dict(kind="wound", slots=12, poles=10, arc=97., root=100., samples=12,
                       magnetic3D=True, grid3D=1)
        with self.assertRaisesRegex(ValueError, "missed winding"):
            analyze(project, False)

    def test_volume_current(self):
        p = dict(EXAMPLES["Synchronous reluctance"], magnetic3D=True, samples=12)
        zero = analyze(dict(p, current=0.), False)["magnetic3D"]
        self.assertEqual(zero["peak"], 0.)
        self.assertEqual(zero["residual"], 0.)
        field = analyze(p, False)["magnetic3D"]
        self.assertGreater(field["peak"], .05)
        half = analyze(dict(p, current=p["current"]/2), False)["magnetic3D"]
        np.testing.assert_allclose(field["radial"], 2*half["radial"], atol=1e-6)
        with self.assertRaisesRegex(ValueError, "field model"):
            design(dict(kind="dc", magnetic3D=True))
        with self.assertRaises(ValueError):
            design(dict(magnetic3D=1))

    def test_nonlinear_stationarity(self):
        d = design(dict(BLDC, nonlinear=True))
        m = Machine(d, winding(d))
        current = np.array([12., 0., -12.])
        _, _, a, b, *_ = m.solve(.17, current)
        cross = m.coupling(.17)
        for side, x, other, coupling, load in [
                (m.s, a[:, 0], b[:, 0], cross, m.s.source @ current),
                (m.r, b[:, 0], a[:, 0], cross.T, m.r.source[:, 0])]:
            residual = side.k @ x + side.saturation(x)[0] - load
            count = len(side.theta)
            residual[:count] += side.boundary @ x[:count] + coupling @ other[:coupling.shape[1]]
            self.assertLess(np.linalg.norm(residual[:side.size]), 1e-9)

    def test_nonlinear_sectors_match_full_machine(self):
        cases = [dict(BLDC, slots=12, poles=14, round_wire=True, diameter=.8),
                 dict(EXAMPLES["Buried arc PMSM"], slots=9, poles=12, turns=6)]
        for project in cases:
            d = design(dict(project, nonlinear=True))
            with self.subTest(kind=d.kind):
                reduced = Machine(d, winding(d))
                full = Machine(d, winding(d), reduce_sectors=False)
                self.assertIsNotNone(reduced._sector)
                currents = np.array([[0., 11.], [0., -8.], [0., -3.]])
                actual = reduced.solve(.071, currents)
                reference = full.solve(.071, currents)
                for field, expected in zip(actual, reference):
                    np.testing.assert_allclose(field, expected, rtol=1e-7, atol=1e-9)
                self.assertNotIn("linear", vars(reduced.s))

    def test_sector_memory_limit_and_asymmetric_winding(self):
        d = design(dict(BLDC, slots=48, poles=56, width=68., arc=89., fillet=.25, nonlinear=True))
        with self.assertRaisesRegex(ValueError, "budget"):
            Machine(d, winding(d), reduce_sectors=False)
        motor = Machine(d, winding(d))
        self.assertEqual(len(motor._signs), 8)
        self.assertTrue(np.isfinite(motor.solve(.01, [0., 5., -5.])[0]).all())
        d = design(dict(BLDC, nonlinear=True))
        coils = winding(d)
        coils.matrix[0] *= .96
        self.assertIsNone(Machine(d, coils)._sector)

    def test_all_examples(self):
        for name, data in EXAMPLES.items():
            with self.subTest(machine=name):
                r = analyze(dict(data, samples=18))
                self.assertGreater(r["torque"], 0)
                self.assertGreater(r["shaft"], 0)
                if "thermal" in r:
                    d = design(data)
                    self.assertLessEqual(r["volts"], d.bus)
                    self.assertLess(r["thermal"]["peak"], d.limit)
                    self.assertLessEqual(r["constants"]["currentDensity"], 10.)
                self.assertLess(r["efficiency"], 100)
                self.assertAlmostEqual(r["input"], r["shaft"] + sum(r["losses"].values()))
                encode(r)

    def test_invalid_projects(self):
        for params in [dict(slots=11),dict(poles=9),dict(span=7),dict(radius=4),
                       dict(duty=[[10, 30, 1.2]]),dict(kind="x"),dict(samples=13),
                       dict(turns=1.5),dict(unknown=1),dict(bus=np.nan),
                       dict(slots=72,poles=64,mesh=3),dict(drive="six",kind="reluctance")]:
            with self.subTest(params=params), self.assertRaises(ValueError):
                analyze(params, heat=False)

    def test_independent_duty_cycles(self):
        a, b = design({}), design({})
        a.duty.append([20., 800., .8])
        self.assertEqual(b.duty, [])
        copy = design(vars(a))
        copy.duty[0][0] = 40.
        self.assertEqual(a.duty[0][0], 20.)

    def test_cogging_sampling_range(self):
        d = design(dict(slots=69, poles=64, samples=138))
        self.assertEqual(cogging_samples(d), 282)
        for slots in range(3, 73, 3):
            for poles in range(2, 65, 2):
                if slots // math.gcd(slots, poles // 2) % 3:
                    continue
                d = design(dict(slots=slots, poles=poles))
                count = cogging_samples(d)
                self.assertGreater(count * (poles // 2), 2 * math.lcm(slots, poles))
                self.assertEqual(design(dict(vars(d), samples=count)).samples, count)
        r = analyze(dict(slots=15, poles=14, samples=30), False)
        self.assertTrue(any("66 cycle samples" in warning for warning in r["warnings"]))


class DesignToolsTests(unittest.TestCase):
    def test_pole_help(self):
        p = vars(design(dict(BLDC, poles=14, rpm=2400.)))
        for topic, value in [("Symmetry", "GCD(12, 14) = 2"), ("Order", "84 periods"),
                             ("Winding factor", "93.3%"), ("Hz", "280.0 Hz"),
                             ("Winding repeats", "GCD(12, 7) = 1"), ("Poles", "7 pole pairs"),
                             ("Slots", "30.00°"), ("Span", "30.00°")]:
            tip = pole_help(p, topic)
            self.assertEqual(len(tip), 4)
            self.assertIn(value, tip[2])
        self.assertIn("60 periods", pole_help(p, "Order", 10)[2])
        self.assertIn("4", pole_help(p, "Symmetry", 8)[2])
        self.assertIn("No balanced", pole_help(p, "Winding factor", 12)[2])
        self.assertEqual(p["poles"], 14)
        pulse = vars(design(EXAMPLES["Switched reluctance"]))
        self.assertIn("teeth", pole_help(pulse, "Hz")[2])
        self.assertIn("pulses", pole_help(pulse, "Winding factor")[2])
        self.assertIn("no permanent magnets", pole_help(pulse, "Order")[2])

    def test_editable_section_dimensions(self):
        base = vars(design(BLDC))
        for outer in (True, False):
            args = ("Classic shoe", 12, 14, 1, outer, 2400., 1)
            draft = SectionDraft(base)
            before, first = draft.preview(*args)
            p = before
            for key, mm in [("pitch", 17.), ("radius", 33.), ("gap", .7), ("depth", 12.),
                            ("yoke", 5.5), ("stack", 36.), ("rotorStack", 25.), ("back", 6.),
                            ("tip", 1.2), ("shoulder", 2.),
                            ("width", 8.), ("mouth", 3.), ("floor", 6.), ("fillet", .6),
                            ("bow", .25)]:
                draft.edit(p, key, mm)
                p, info = draft.preview(*args)
                self.assertTrue(info["valid"], (key, info["note"]))
                self.assertAlmostEqual(info["dimensions"][key][0], mm)
            self.assertNotEqual(first["points"], info["points"])
            self.assertAlmostEqual(info["points"][0][1] * info["pitch"], 3.)
            self.assertEqual((p["slots"], p["poles"], p["outer"]), (12, 14, outer))
            self.assertEqual(p["section_source"], "Classic shoe")
            saved = vars(design(json.loads(encode(p))))
            reopened, _ = SectionDraft(saved).preview(*args)
            self.assertEqual(reopened, saved)
            self.assertNotAlmostEqual(winding(design(p)).wire, winding(design(before)).wire)
            fresh, _ = draft.preview("Short shoe", *args[1:])
            self.assertEqual(fresh["mouth"], SECTIONS["Short shoe"]["mouth"])
            self.assertEqual(draft.preview(*args)[0], p)
            draft.reset(args[0])
            self.assertEqual(draft.preview(*args)[0], before)
            self.assertEqual(base, vars(design(BLDC)))

    def test_custom_section_limits(self):
        args = ("Pear pocket", 12, 14, 1, True, 2400., 1)
        original = vars(design(dict(BLDC, section_source=args[0], floor=0., fillet=.6)))
        draft = SectionDraft(original)
        p, info = draft.preview(*args)
        self.assertAlmostEqual(p["fillet"], .6)
        self.assertAlmostEqual(info["dimensions"]["floor"][0],
                               math.tau * (p["radius"]-p["depth"]) / 12 * p["width"] / 100)
        draft.edit(p, "bow", -100.)
        p, info = draft.preview(*args)
        self.assertTrue(info["valid"], info["note"])
        self.assertGreater(min(point[1] for point in info["points"]), 0.)
        draft.edit(p, "fillet", 90.)
        p, info = draft.preview(*args)
        self.assertAlmostEqual(p["fillet"], info["dimensions"]["fillet"][2])
        self.assertTrue(info["valid"], info["note"])
        args = ("Classic shoe", *args[1:])
        p, info = draft.preview(*args)
        for key in ("bow", "width", "floor"):
            draft.edit(p, key, -100.)
            p, info = draft.preview(*args)
            self.assertGreater(min(point[1] for point in info["points"]), 0.)

    def test_stator_section_library(self):
        self.assertGreaterEqual(len(SECTIONS), 25)
        shapes = set()
        for name, geometry in SECTIONS.items():
            self.assertFalse({"slots", "poles", "span", "outer", "kind"} & geometry.keys())
            for outer in (False, True):
                for slots, poles in ((3, 2), (12, 14), (15, 16), (51, 44), (72, 64)):
                    with self.subTest(name=name, outer=outer, slots=slots, poles=poles):
                        d = design(dict(BLDC, section=name, outer=outer, slots=slots, poles=poles))
                        self.assertEqual((d.slots, d.poles), (slots, poles))
                        s = Domain(d, winding(d), False)
                        self.assertGreater(s.area.min(), 0.)
                        widths = slot_width(d, np.linspace(0, d.depth, 101))
                        self.assertTrue(((widths > 0) & (widths < 1)).all())
                        if outer and slots == 12:
                            shapes.add(tuple(widths))
        self.assertEqual(len(shapes), len(SECTIONS))

    def test_custom_counts_and_guidance(self):
        base = vars(design(dict(BLDC, current=3., bus=50., turns=7, duty=[[2., 1200., .7]])))
        p = section_project(base, "Pear pocket", 21, 22, 1, False, 3600., 1)
        info = preview(p)
        self.assertTrue(info["valid"])
        self.assertEqual(info["metrics"][:3], [21, 22, 1])
        self.assertEqual(info["metrics"][4:], [660., math.lcm(21, 22), 1, 1])
        self.assertEqual(vars(design(json.loads(encode(p)))), p)
        for key in ("duty", "bus", "turns", "current", "kind", "drive", "radius", "height", "br"):
            self.assertEqual(p[key], base[key])
        self.assertEqual(base["slots"], 12)
        self.assertEqual(base["section"], "")
        for slots, poles in [(17, 14), (12, 13), (12, 12)]:
            draft = section_project(base, "Bell pocket", slots, poles, 1, True, 1800., 1)
            info = preview(draft)
            self.assertFalse(info["valid"])
            self.assertTrue(info["points"])
            self.assertEqual(bool(info["suggestions"]), slots != 17)
            self.assertEqual((draft["slots"], draft["poles"]), (slots, poles))
            for q, p, span, kw, hz, order, sectors, repeats in candidates(draft):
                self.assertEqual(q, slots)
                self.assertEqual(span, draft["span"])
                self.assertEqual(sectors, math.gcd(q, p))
                self.assertEqual(repeats, math.gcd(q, p // 2))
                d = design(dict(draft, slots=q, poles=p, span=span))
                self.assertAlmostEqual(kw, winding(d).kw)
                self.assertAlmostEqual(hz, d.rpm * p / 120)
                self.assertEqual(order, math.lcm(q, p))
        for params in [dict(section="no such shape"), dict(section="Open radial", kind="dc"),
                       dict(width=80., bow=25.), dict(floor=4.)]:
            with self.assertRaises(ValueError):
                design(params)

    def test_pole_recommendations(self):
        base = vars(design(BLDC))
        picks, other, excluded = pole_options(base)
        self.assertEqual([p[1] for p in picks], [10, 14, 8, 16])
        self.assertAlmostEqual(picks[0][3], .9330127018922193)
        self.assertEqual(picks[0][6:], (2, 1))
        self.assertEqual(picks[2][6:], (4, 4))
        self.assertIn(12, dict(excluded))
        self.assertIn(4, [row[1] for row in other])
        self.assertEqual(candidates(dict(base, poles=4)), picks)
        self.assertEqual(candidates(dict(base, rpm=0.))[1][4], 0.)
        # Near-equal factors favor the greater common symmetry.
        large = dict(base, slots=24, section="Classic shoe")
        rows = candidates(large)
        self.assertEqual([r[1] for r in rows], [20, 28, 22, 26])
        self.assertLess(rows[0][3], rows[2][3])
        self.assertGreater(rows[0][6], rows[2][6])
        self.assertEqual(candidates(dict(large, span=3))[0][1], 8)
        pulse = vars(design(EXAMPLES["Switched reluctance"]))
        self.assertEqual([r[1] for r in candidates(pulse)], [4])
        self.assertFalse(candidates(dict(pulse, slots=9)))
        self.assertFalse(candidates(dict(base, slots=13)))
        for slots in range(3, 73):
            project = dict(base, slots=slots, section="Open radial", mesh=1)
            top, rest, invalid = pole_options(project)
            all_poles = [r[1] for r in top + rest] + [p for p, _ in invalid]
            self.assertEqual(sorted(all_poles), list(range(2, 65, 2)))
            self.assertEqual(bool(top), slots % 3 == 0)
            for row in top:
                self.assertEqual((row[0], row[2]), (slots, 1))
                self.assertGreaterEqual(row[3], .8)
                self.assertLessEqual(row[1], slots*1.5)

    def test_scaled_section_limits(self):
        large = vars(design(dict(section="Round bottom", radius=300., depth=100., poles=14)))
        self.assertGreater(large["fillet"], 20.)
        self.assertEqual(vars(design(json.loads(encode(large)))), large)
        heavy = vars(design(dict(section="Classic shoe", slots=72, poles=64, mesh=3)))
        self.assertFalse(preview(heavy)["valid"])
        self.assertFalse(candidates(heavy))
        self.assertTrue(preview(dict(heavy, mesh=1))["valid"])

    def test_browser_pole_display(self):
        from examples.motor_workbench.browser import Bindings
        bridge = Bindings()
        for slots in (12, 17, 27, 72):
            project = dict(slots=slots)
            rows, reasons, count = pole_table(project)
            table = bridge.keep(bridge.session.pole_display(project))
            data = bridge.array(bridge.reference(table, 5, "rows", 0))
            self.assertEqual(data.dtype, np.float32)
            self.assertTrue(data.flags.c_contiguous)
            self.assertEqual(data.shape, (32, 8))
            np.testing.assert_allclose(data, np.asarray(rows, float), equal_nan=True)
            self.assertEqual(bridge.refs[table][0]["reasons"], list(reasons))
            index = bridge.reference(table, 5, "recommended", 0)
            self.assertEqual(bridge.scalar(index, 6, 0), count)
        invalid = bridge.keep({"rows": rows})
        index = bridge.reference(invalid, 5, "rows", 0)
        self.assertEqual(bridge.scalar(index, 3, 0), 32)
        with self.assertRaisesRegex(TypeError, r"dict\['rows'\].*tuple"):
            bridge.scalar(index, 6, 0)
        with self.assertRaisesRegex(ValueError, "Unknown motor binding"):
            bridge.scalar(index, 42, 0)

    def test_slot_first_pole_table(self):
        for project in [dict(slots=12), EXAMPLES["Surface PMSM"], dict(slots=24, poles=24),
                        dict(slots=17), dict(slots=72, mesh=3), dict(slots=3, span=2)]:
            rows, reasons, ranked = pole_table(project)
            self.assertEqual(sorted(row[1] for row in rows), list(range(2, 65, 2)))
            self.assertEqual(rows[:ranked], candidates(project))
            self.assertEqual(len(reasons), len(rows))
            for (slots, poles, span, kw, _, _, symmetry, _), reason in zip(rows, reasons):
                self.assertEqual(slots, project["slots"])
                self.assertEqual(span, project.get("span", 1))
                self.assertEqual(symmetry, math.gcd(slots, poles))
                if not reason:
                    self.assertAlmostEqual(kw, winding(design(dict(project, poles=poles))).kw)
            self.assertEqual(pole_table(dict(project, poles=6)), (rows, reasons, ranked))
        rows, reasons, ranked = pole_table(dict(slots=72, mesh=3))
        self.assertEqual(ranked, 0)
        i = next(i for i, row in enumerate(rows) if row[1] == 64)
        self.assertIn("mesh", reasons[i])
        self.assertAlmostEqual(rows[i][3], winding(design(dict(slots=72, poles=64))).kw)
        self.assertEqual(rows[i][6], 8)
        rows, reasons, ranked = pole_table(dict(slots=17))
        self.assertTrue(all(row[3] is None for row in rows))
        self.assertTrue(all("divisible by three" in reason for reason in reasons))
        self.assertEqual(pole_table(dict(kind="dc")), ((), (), 0))
        rows, _, _ = pole_table(dict(slots=72., span=1., mesh=3, rpm=2401.))
        self.assertTrue(all(type(row[0]) is int and type(row[2]) is int for row in rows))
        for invalid in [dict(slots=12.5), dict(span=1.5), dict(slots=0)]:
            with self.assertRaises(ValueError):
                pole_table(invalid)

    def test_recommendations_reject_inverted_elements(self):
        for project, rotor in [
                (dict(EXAMPLES["BLDC · internal rotor"], poles=2, span=6, root=40.), True),
                (dict(slots=3, poles=2, radius=500., depth=1., section="Classic shoe"), False)]:
            d = design(project)
            with self.assertRaisesRegex(ValueError, "inverted"):
                Domain(d, winding(d), rotor)
            info = preview(vars(d))
            self.assertFalse(info["valid"])
            self.assertIn("Rotor mesh" if rotor else "Stator mesh", info["note"])
            recommended, other, invalid = pole_options(vars(d))
            self.assertIn("inverted", dict(invalid)[2])
            self.assertNotIn(2, [r[1] for r in recommended + other])
        self.assertTrue(preview(vars(design(dict(slots=3, poles=2, section="Classic shoe"))))["valid"])

    def test_profile_changes_physics(self):
        a, b = [analyze(dict(BLDC, section=name, slots=15, poles=16, samples=18))
                for name in ("Open radial", "Barrel pocket")]
        for key in ("resistance", "torque", "wire"):
            self.assertNotAlmostEqual(a[key], b[key])
        self.assertNotAlmostEqual(a["thermal"]["peak"], b["thermal"]["peak"])

    def test_tooth_shoe(self):
        for outer in (True, False):
            d = design(dict(BLDC, outer=outer, mesh=2))
            w = winding(d)
            s = Machine(d, w).s
            r = np.linalg.norm(s.xy[s.tri], axis=2)*1000
            depth = abs(r - d.radius).mean(axis=1)
            tip = depth < d.tip * d.depth / 100
            self.assertSetEqual(set(s.material[tip]), {0, 1})
            self.assertGreater(s.area.min(), 0.)
            slot = s.area[s.material == 2].sum() * 1e6 / d.slots
            self.assertAlmostEqual(slot / (w.wire * 200 * d.turns / d.fill), 1., delta=.012)
            bare = design(dict(BLDC, tip=0., fillet=0., mouth=100., outer=outer))
            self.assertLess(w.wire, winding(bare).wire)
        with self.assertRaisesRegex(ValueError, "fillet"):
            design(dict(BLDC, fillet=10.))

    def test_sheet_loss_components(self):
        from examples.motor_workbench.performance import iron_components
        d = design(dict(BLDC, eddyShare=25., lossGauge=.4))
        self.assertEqual(iron_components(d, 10., 50., .4), (7.5, 2.5))
        self.assertEqual(iron_components(d, 10., 100., .4), (15., 10.))
        self.assertEqual(iron_components(d, 10., 50., .2), (7.5, .625))
        self.assertEqual(iron_components(d, 10., 0., .4), (0., 0.))
        for key, value in (("lamination", 0.), ("lossGauge", 0.), ("eddyShare", 101.), ("laminated", 1)):
            with self.assertRaises(ValueError):
                design({key: value})
        bulk = design(dict(iron="Soft magnetic composite"))
        self.assertFalse(bulk.laminated)
        self.assertEqual(iron_components(bulk, 10., 100., .1), iron_components(bulk, 10., 100., .5))
        self.assertNotIn("curve", analyze(dict(BLDC, laminated=False), False)["ironLoss"])

    def test_lamination_energy_and_curve(self):
        from examples.motor_workbench.desktop import sheet_point
        normal = analyze(BLDC, False)
        thin = analyze(dict(BLDC, lamination=.175), False)
        a, b = normal["ironLoss"], thin["ironLoss"]
        self.assertAlmostEqual(a["hysteresis"], b["hysteresis"])
        self.assertAlmostEqual(a["eddy"], 4 * b["eddy"])
        self.assertAlmostEqual(a["total"], a["activeMass"] * a["specific"])
        self.assertAlmostEqual(a["total"], normal["losses"]["steel"])
        self.assertAlmostEqual(normal["input"] - thin["input"], a["total"] - b["total"])
        self.assertAlmostEqual(normal["torque"], thin["torque"])
        self.assertGreater(thin["efficiency"], normal["efficiency"])
        self.assertNotEqual(normal["map"], thin["map"])
        np.testing.assert_allclose(sheet_point(normal, .175), [.175, b["total"], b["eddy"],
                                                               b["hysteresis"], thin["efficiency"]])
        curve = b["curve"]
        j = list(curve["sheet_mm"]).index(.175)
        self.assertAlmostEqual(curve["total_W"][j], b["total"])
        self.assertEqual(analyze(dict(BLDC, rpm=0.), False)["ironLoss"]["total"], 0.)

    def test_materials(self):
        for group, choices in PRESETS.items():
            for name in choices:
                self.assertEqual(identify(vars(design({group: name})), group), name)
        with self.assertRaisesRegex(ValueError, "Unknown magnet"):
            design(dict(magnet="bad"))
        a = analyze(BLDC)
        b = analyze(dict(BLDC, copper="Copper alloy · 85% IACS"))
        self.assertGreater(b["resistance"], a["resistance"])
        self.assertGreater(b["thermal"]["peak"], a["thermal"]["peak"])
        self.assertAlmostEqual(a["torque"], b["torque"])
        c = analyze(dict(BLDC, magnet="Hard ferrite"), False)
        self.assertLess(c["emfRms"], a["emfRms"] * .5)
        self.assertLess(c["startup"]["rotorInertia"], a["startup"]["rotorInertia"])
        steel = analyze(dict(BLDC, iron="Low-loss silicon steel"), False)
        self.assertLess(steel["losses"]["steel"], a["losses"]["steel"])
        custom = design(dict(magnet="NdFeB · N42", br=1.28))
        self.assertEqual(identify(vars(custom), "magnet"), "Custom")

    def test_terminal_resistance(self):
        for drive in ("six", "sine"):
            base = dict(BLDC, drive=drive, samples=12, temp=80., alpha=.4, rpm=0.)
            original = analyze(base, False)
            measured = dict(base, terminalR=220., terminalTemp=45.)
            r = analyze(measured, False)
            c = r["constants"]
            self.assertAlmostEqual(c["terminalR20"], .2)
            self.assertAlmostEqual(c["resistance20"], .1)
            self.assertAlmostEqual(c["terminalR"], .248)
            self.assertAlmostEqual(c["km20"], c["km"] * math.sqrt(.248/.2))
            self.assertAlmostEqual(r["resistance"], .124)
            self.assertAlmostEqual(r["losses"]["copper"], 3 * .124 * c["phaseRms"]**2)
            self.assertAlmostEqual(c["km"] * math.sqrt(r["losses"]["copper"]), r["torque"])
            self.assertAlmostEqual(c["tau"] * .124, c["inductance"])
            self.assertAlmostEqual(float(ET.fromstring(r["xml"]).find("motor").get("resistance")), .248)
            for k in ("kt", "ktQ", "ktQOnly", "ke"):
                self.assertAlmostEqual(original["constants"][k], c[k])
            self.assertNotAlmostEqual(original["volts"], r["volts"])
            self.assertNotAlmostEqual(original["constants"]["km"], c["km"])
            self.assertAlmostEqual(analyze(dict(measured, terminalR=0.), False)["resistance"],
                                   original["resistance"])
        with self.assertRaisesRegex(ValueError, "Terminal R"):
            design(dict(BLDC, terminalR=-1.))
        with self.assertRaisesRegex(ValueError, "star winding"):
            design(dict(EXAMPLES["Brushed PMDC"], terminalR=100.))

    def test_constants(self):
        for drive in ("six", "sine"):
            r = analyze(dict(BLDC, drive=drive), False)
            c = r["constants"]
            self.assertAlmostEqual(c["km"] * math.sqrt(r["losses"]["copper"]), r["torque"])
            self.assertAlmostEqual(c["kt"] * r["amps"], r["torque"])
            self.assertAlmostEqual(c["ktRms"] * c["phaseRms"], r["torque"])
            self.assertAlmostEqual(c["tau"] * r["resistance"], c["inductance"])
            self.assertAlmostEqual(c["kv"] * c["kePeak"] * RPM, 1.)
            self.assertAlmostEqual(c["keKrpm"], c["ke"] * RPM * 1000)
            waveform = r["waveform"]
            phase = np.column_stack([waveform["emf" + k] for k in "ABC"])
            ll = phase - np.roll(phase, 1, axis=1)
            self.assertAlmostEqual(c["ke"] * 2400 * RPM, np.mean(ll**2)**.5)
            stalled = analyze(dict(BLDC, drive=drive, rpm=0., current=0.), False)
            self.assertAlmostEqual(c["ke"], stalled["constants"]["ke"])
            self.assertGreater(stalled["constants"]["kt"], 0.)
            self.assertNotIn("tau", stalled["constants"])
            scale = 1. if drive == "six" else math.sqrt(3) / 2
            self.assertAlmostEqual(stalled["kt"] * scale, stalled["constants"]["kt"])
        dc = analyze(EXAMPLES["Brushed PMDC"], False)
        self.assertAlmostEqual(dc["constants"]["km"], dc["kt"]/math.sqrt(dc["resistance"]))

    def test_rotor_frame_torque_constants(self):
        from examples.motor_workbench.desktop import charts, properties, table_data
        project = dict(BLDC, drive="sine", current=12., rpm=0.)
        direct = analyze(project, False)
        for drive, angle in (("sine", 0.), ("sine", 30.), ("six", 25.)):
            result = analyze(dict(project, drive=drive, advance=angle), False)
            c = result["constants"]
            self.assertAlmostEqual(c["ktQ"] * c["iqMean"], result["torque"])
            self.assertAlmostEqual(c["ktQOnly"], direct["constants"]["kt"], places=8)
            w = result["waveform"]
            np.testing.assert_allclose(w["torqueQOnly"], direct["waveform"]["torque"] -
                                       direct["waveform"]["cogging"], atol=1.e-9)
            if drive == "sine":
                np.testing.assert_allclose(w["currentQ"], 12 * math.cos(math.radians(angle)), atol=1.e-9)
                np.testing.assert_allclose(w["currentD"], -12 * math.sin(math.radians(angle)), atol=1.e-9)
            else:
                self.assertGreater(np.ptp(w["currentQ"]), .1)
            self.assertIn("Rotor currents", charts(result))
            self.assertIn("Kt · torque / Iq", dict((name, v) for name, v, _ in properties(result)))
            self.assertTrue(any("currentQ" in row for row in table_data(result)))
        for key, value in (("current", 0.), ("advance", 90.)):
            c = analyze(dict(project, **{key: value}), False)["constants"]
            self.assertNotIn("ktQ", c)
            self.assertAlmostEqual(c["ktQOnly"], direct["constants"]["kt"], delta=.0001)
        self.assertNotIn("ktQOnly", analyze(dict(kind="switched", drive="pulse", slots=6,
                                                 poles=4), False)["constants"])

    def test_native_solids(self):
        fixtures = Path(__file__).parent / "fixtures"
        for name, count in [("two_blocks.step", 2), ("block_mm.iges", 1)]:
            cad = Preview(fixtures / name, vars(design(BLDC)))
            self.assertEqual(len(cad.parts), count)
            self.assertAlmostEqual(cad.stack, 20.)
            with self.assertRaises(ValueError):
                cad.project()
        with self.assertRaisesRegex(ValueError, "pole pair"):
            check_period(np.array([[[1., 0.], [2., 0.]]]), 4)

    def test_slot_contour_area(self):
        corners = np.array([[-3., -2.], [3., -2.], [3., 2.], [-3., 2.]])
        edges = np.stack([corners, np.roll(corners, 1, axis=0)], axis=1)
        slot = np.concatenate((edges, edges / 2))
        slot[::2] = slot[::2, ::-1].copy()
        for angle in (0., .19, np.pi / 3):
            c, s = np.cos(angle), np.sin(angle)
            rotated = slot @ np.array([[c, -s], [s, c]])
            self.assertAlmostEqual(contour_area(rotated), 18.)

    def test_folder_guide(self):
        from examples.motor_workbench.drawing import file_role, folder_guide, select_source
        required, optional = folder_guide()
        self.assertEqual(len(required), 4)
        self.assertEqual(len(optional), 4)
        files = [Path(name) for _, name, _ in required]
        self.assertEqual(select_source(files), Path("."))
        for index, (_, name, alternatives) in enumerate(required):
            for filename in (name, *alternatives.split(", ")):
                self.assertEqual(file_role(Path("model_" + filename)), index)
            with self.assertRaisesRegex(ValueError, "Missing"):
                select_source([p for p in files if p.name != name])
        for label, name in optional:
            self.assertEqual(file_role(Path(name)), label)

    def test_folder_discovery(self):
        from examples.motor_workbench.browser import Bindings
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder).resolve()
            export = root / "wrapper" / "motor drawing"
            export.mkdir(parents=True)
            motor_drawing(export)
            (export / ".Rotor_Magnet.stl").touch()
            (export / "Shaft_Components_Shaft.stl").write_bytes((export / "Rotor_Lamination.stl").read_bytes())
            (export / "outline.dxf").write_text("0\nSECTION\n9\n$INSUNITS\n70\n4\n0\nARC\n0\nLINE\n0\nEOF\n")
            names = ["other.step", "ignored.txt", "a/b/c/d/file.stp"]
            for hidden in (".backup", "a/b/c/d"):
                backup = root / hidden
                backup.mkdir(parents=True)
                motor_drawing(backup)
                names.extend(p.relative_to(root).as_posix() for p in backup.iterdir())
            start = len(names)
            names.extend(p.relative_to(root).as_posix() for p in export.iterdir() if not p.name.startswith("."))
            selection = json.loads(Bindings.folder_files(json.dumps(names + [".Rotor_Magnet.stl"])))
            self.assertEqual(selection, dict(indices=list(range(start, len(names))), name=export.name))
            base = vars(design(BLDC))
            model = Preview(root, base)
            self.assertEqual((model.inputs["slots"], model.inputs["poles"], model.stack), (12, 10, 21.))
            details = "\n".join(model.source_details)
            self.assertIn("Shaft   /   outer diameter", details)
            self.assertIn("1 arc, 1 line, mm", details)
            self.assertIn("Truncated STL", details)
            model.inputs.update(diameter=.7, rpm=1234., turns=9)
            saved = json.loads(encode(model.project()))
            saved["cad"]["path"] = "do-not-follow"
            project = export / "motor.json"
            project.write_text(json.dumps(saved))
            restored = Preview(root, base).project()
            self.assertEqual(restored["cad"]["path"], str(export))
            self.assertEqual((restored["diameter"], restored["rpm"], restored["turns"]), (.7, 1234., 9))
            alias = str(export) + "/."
            edited = dict(restored, turns=7, cad=dict(restored["cad"], path=alias))
            self.assertEqual(Preview(alias, edited).inputs["turns"], 7)
            other = root / "second"
            other.mkdir()
            motor_drawing(other)
            with self.assertRaisesRegex(ValueError, "Multiple motor"):
                Preview(root, restored)
            (other / "motor.json").write_text(json.dumps(dict(saved, turns=6)))
            self.assertEqual(Preview(other, restored).inputs["turns"], 6)
            saved["cad"]["digest"] = "changed"
            project.write_text(json.dumps(saved))
            self.assertIn("Skipped", Preview(export, base).source_note)

    def test_assembly_folder(self):
        from examples.motor_workbench.browser import Bindings
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder).resolve() / "motor.step"
            motor_step(path)
            model = Preview(folder, vars(design(dict(BLDC, terminalR=255., terminalTemp=65.))))
            self.assertFalse(model.folder)
            self.assertEqual((model.inputs["terminalR"], model.inputs["terminalTemp"]), (0., 20.))
            self.assertEqual(model.data["path"], str(path))
            (path.parent / "other.igs").touch()
            with self.assertRaisesRegex(ValueError, "Multiple assemblies"):
                Preview(folder, vars(design(BLDC)))
            result = json.loads(Bindings.folder_files(json.dumps([".old/a.stp", "info", "d/a.stp"])))
            self.assertEqual(result, dict(indices=[2]))

    def test_motor_drawing(self):
        with tempfile.TemporaryDirectory(prefix="motor drawing ") as folder:
            root = Path(folder)
            motor_drawing(root)
            model = Preview(root, vars(design(BLDC)))
            self.assertTrue(model.folder)
            self.assertEqual(model.center, [0., 0., -15.5])
            self.assertEqual(model.stack, 21.)
            self.assertIn("Inrunner", model.measurement)
            self.assertEqual(model.data["roles"], [1]*12 + [2]*10 + [3]*12 + [4]*10)
            model.inputs.update(diameter=.7, samples=12, packing="Square", layers="Outer first")
            p = json.loads(encode(model.project()))
            r = analyze(dict(p, magnetic3D=True), False)
            self.assertGreater(r["magnetic3D"]["axialPeak"], 0.)
            self.assertGreater(r["torque"], 0.)
            self.assertAlmostEqual(r["wire"], math.pi*.7**2/4)
            self.assertAlmostEqual(r["clearance"], 1.721, places=3)
            self.assertEqual(Preview(root, p).project(), p)
            (root / "notes.dxf").write_text("irrelevant to the STL section")
            self.assertEqual(Preview(root, p).project(), p)
            magnets = root / "Rotor_Magnet.stl"
            data = magnets.read_bytes()
            magnets.write_bytes(b"x" + data[1:])
            with self.assertRaisesRegex(ValueError, "changed"):
                analyze(p, False)
            magnets.write_bytes(data[:-1])
            with self.assertRaisesRegex(ValueError, "triangle list"):
                Preview(root, p)
            magnets.unlink()
            with self.assertRaisesRegex(ValueError, "rotor_magnet"):
                Preview(root, p)

    def test_bare_contact_mesh(self):
        from examples.motor_workbench.cad import constrained
        from examples.motor_workbench.magnetic import COIL
        from examples.motor_workbench.wires import conductor_elements, directions, insert_conductors
        xy = np.vstack([np.zeros(2), directions(12)[0]])
        layout = dict(xy=xy, sides=12, slot=np.zeros(2, int), radius=.5, insulation=0.)
        points, rings = insert_conductors(layout, np.empty((0, 2)), 0)
        nodes, tri = constrained(points, rings)
        tags = np.full(len(tri), COIL)
        strands = conductor_elements(layout, nodes[tri].mean(axis=1), tags, np.zeros_like(tags))
        self.assertEqual(np.bincount(strands).tolist(), [12, 12])
        copper = tri[tags == COIL]
        self.assertFalse(np.intersect1d(copper[strands == 0], copper[strands == 1]).size)

    def test_cad_strand_mesh(self):
        from examples.motor_workbench.cad import prepare
        from examples.motor_workbench.magnetic import COIL
        from examples.motor_workbench.volume import sample, winding_loads
        with tempfile.TemporaryDirectory() as folder:
            motor_drawing(Path(folder))
            p = Preview(folder, vars(design(BLDC)))
            p.inputs.update(diameter=.6, turns=3, strands=2, mesh=2, samples=12, wireX=.12)
            p.resize("stack", 24.)
            faces, lines = p.buffers(0, 0, 0., True)
            self.assertFalse(p.wire_error)
            self.assertTrue(len(lines))
            self.assertEqual(set(faces[:, 10]), {7, 8, 9})
            wire = faces[faces[:, 10] == 8]
            self.assertAlmostEqual(np.ptp(wire[:, 2]), 24.)
            np.testing.assert_allclose(np.linalg.norm(wire[:, 3:6], axis=1), 1., atol=1.e-6)
            d = design(p.project())
            prepare(d)
            w = winding(d)
            side = Domain(d, w, False)
            layout = d.surfaces["wires"]
            np.testing.assert_allclose(p.layout["xy"], layout["xy"])
            self.assertEqual(len(layout["xy"]), 12*12)
            active = side.material == COIL
            areas = np.bincount(side.strand, weights=side.area[active]) * 1.e6
            self.assertEqual(layout["sides"], 12)
            np.testing.assert_allclose(areas, 3 * .3**2, rtol=1.e-8)
            self.assertGreater(d.coil_area, areas.sum()/d.slots)
            for slot in range(d.slots):
                nodes = np.unique(side.tri[active & (side.groups == slot)])
                np.testing.assert_allclose(side.source[nodes].sum(axis=0)/MU0,
                                           w.matrix[slot], atol=1.e-10)
            centers = side.xy[side.tri].mean(axis=1)
            chosen = (side.groups >= 0) & ~active
            cells = np.vstack([centers[chosen], centers[side.steel][0]])
            tags, _, groups, elements = sample(side, None, cells, d)
            self.assertFalse(tags[:-1].any())
            self.assertEqual(len(np.unique(groups[:-1])), d.slots)
            amps = np.array([5., -2., -3.])
            loads = winding_loads(side, amps, cells, tags, groups, elements)
            np.testing.assert_allclose(np.bincount(groups[:-1], weights=loads[:-1])/MU0,
                                       w.matrix @ amps, atol=1.e-9)
            p.inputs.update(wireX=0., liner=0., insulation=0., packing="Square")
            p.buffers(0, 0, 0., False)
            self.assertFalse(np.allclose(p.layout["xy"], layout["xy"]))
            self.assertGreater(analyze(p.project(), False)["torque"], 0.)
            p.inputs["diameter"] = 10.
            invalid, _ = p.buffers(0, 0, 0., False)
            self.assertIn("wires per slot", p.wire_error)
            self.assertEqual(set(invalid[:, 10]), {7})
            p.page = 3
            original, _ = p.buffers(0, 0, 0., False)
            self.assertEqual(len(original), 3 * len(p.geometry["faces"]))

    def test_rectangular_tooth_windings(self):
        from examples.motor_workbench import wires
        from examples.motor_workbench.magnetic import COIL
        from examples.motor_workbench.scene import Scene

        from examples.motor_workbench.tests.motor_fixture import rectangular_winding

        for width, height, layers in ((1.47, 2.26, 2), (.96, 3.4, 3), (1.48, 2.28, 2)):
            d = design(rectangular_winding(width, height))
            result = analyze(vars(d), False)
            ends = result["coilEnds"]
            self.assertGreater(ends["meanLength"], ends["meanArc"])
            self.assertGreater(ends["insideRadius"], d.wireWidth)
            side = Machine(d, winding(d)).s
            slot = side.tri[(side.groups == 0) & (side.material == COIL)]
            edges, origin, axes = wires.coordinates(wires.outline(side.xy[slot] * 1000))
            points = wires.pack(d, edges)
            half = wires.dimensions(d)/2 + d.insulation
            self.assertTrue(wires.fits_boxes(points, edges, half, d.liner).all())
            self.assertGreater(points[:d.turns, 0].min(), half[0])
            _, counts = np.unique(points[:d.turns, 1], return_counts=True)
            np.testing.assert_array_equal(counts, np.full(d.turns//layers, layers))
            scene = Scene(vars(d), result)
            for cut in (False, True):
                data, _ = scene.buffers(0, 0, 0., False, False, cut, False, True, True)
                vertices = data[data[:, 10] == COIL]
                self.assertTrue(np.isfinite(vertices).all())
                if cut:
                    self.assertEqual(len(vertices), d.slots * d.turns * 12)
                    centers = vertices[:, :2].reshape(-1, 6, 2).mean(axis=1)
                    for point in (points + origin) @ axes.T:
                        self.assertLess(np.linalg.norm(centers - point, axis=1).min(), 1.e-5)
                else:
                    self.assertGreater(vertices[:, 2].max(), d.stack/2 + ends["insideRadius"])
                    self.assertAlmostEqual(vertices[:, 2].min(), -vertices[:, 2].max())
                hidden, _ = scene.buffers(0, 0, 0., False, False, cut, False, True, False)
                self.assertFalse(np.any(hidden[:, 10] == COIL))
            d.layers = "Left first"
            self.assertIsNone(wires.tooth_profile(d, points, origin))

    def test_large_winding_keeps_assembly_bounded(self):
        result = analyze(dict(slots=27, poles=30, samples=12, fillet=.3, turns=10, strands=8,
                              wireShape="Rectangular", round_wire=True, layers="Right first",
                              wireWidth=.12, wireHeight=.3, depth=16., width=68), False)
        self.assertNotIn("coilEnds", result)
        self.assertTrue(any("bundles" in msg for msg in result["warnings"]))

    def test_wire_wall_contact(self):
        from examples.motor_workbench.wires import LAYERS, PACKING, fits, pack
        from scipy.spatial.distance import pdist
        corners = np.array([[-3.5, -5.5], [3.5, -5.5], [4.6, 5.5], [-4.6, 5.5]])
        edges = np.stack([corners, np.roll(corners, 1, axis=0)], axis=1)
        d = design(dict(round_wire=True, diameter=1.4, turns=12))
        pitch = d.diameter + 2*d.insulation
        clearance = pitch/2 + d.liner
        for grid in PACKING:
            d.packing = grid
            for layer in LAYERS:
                d.layers = layer
                points = pack(d, edges)
                self.assertTrue(fits(points, edges, clearance).all())
                self.assertGreaterEqual(pdist(points).min(), pitch - 1.e-9)
                reverse = layer in ("Right first", "Outer first")
                banks = points.reshape(2, d.turns, 2)
                if reverse:
                    banks = banks[::-1]
                for sign, side in zip((-1, 1), banks):
                    if layer in ("Left first", "Right first"):
                        x, y = side[:7].T
                        distance = (4.05 + .1*y - sign*x) / math.hypot(1., .1)
                        np.testing.assert_allclose(distance, clearance, atol=1.e-8)
                        self.assertTrue((sign * side[:, 0] > 0).all())
                    else:
                        self.assertAlmostEqual(sign * side[0, 1], 5.5-clearance)
                np.testing.assert_allclose(pack(d, edges[::-1, ::-1]), points, atol=1.e-8)

    def test_wire_rows_in_chamfered_slot(self):
        from examples.motor_workbench.wires import pack
        corners = np.array([[-2., 0.], [0., 1.], [2., 0.], [0., -1.]])
        edges = np.stack([corners, np.roll(corners, 1, axis=0)], axis=1)
        d = design(dict(round_wire=True, packing="Square", turns=1, diameter=1.,
                        insulation=0., liner=0.))
        x = 2 - math.sqrt(1.25)
        expected = [[-x, 0.], [x, 0.]]
        for scale in (1., 1. - 1.e-15, 1. + 1.e-15):
            np.testing.assert_allclose(pack(d, edges*scale), expected, atol=1.e-9)

    def test_independent_stacks(self):
        from examples.motor_workbench.scene import Scene
        p = dict(BLDC, stack=30., samples=12)
        for outer in (False, True):
            base = analyze(dict(p, outer=outer), False)
            short = dict(p, outer=outer, rotorStack=18.)
            r = analyze(short, False)
            self.assertAlmostEqual(r["overlap"], 18.)
            self.assertAlmostEqual(r["torque"], .6*base["torque"])
            self.assertAlmostEqual(r["constants"]["ke"], .6*base["constants"]["ke"])
            self.assertAlmostEqual(r["startup"]["rotorInertia"], .6*base["startup"]["rotorInertia"])
            self.assertAlmostEqual(r["resistance"], base["resistance"])
            long = analyze(dict(short, stack=45.), False)
            self.assertAlmostEqual(long["torque"], r["torque"])
            self.assertGreater(long["resistance"], r["resistance"])
            scene = Scene(vars(design(short)), r)
            for rotor, length in [(False, 30.), (True, 18.)]:
                v, _ = scene.buffers(0, 0, 0., False, False, False, rotor, not rotor, False)
                self.assertAlmostEqual(np.ptp(v[:, 2]), length)
        with self.assertRaisesRegex(ValueError, "rotor stack"):
            design(dict(p, rotorStack=.5))

    def test_resize_drawing(self):
        from examples.motor_workbench.scene import Scene
        with tempfile.TemporaryDirectory() as folder:
            motor_drawing(Path(folder))
            p = Preview(folder, vars(design(BLDC)))
            p.inputs.update(samples=12, diameter=.6)
            source = p.data["nodes"].copy()
            original = analyze(p.project(), False)
            self.assertEqual(p.sizing.original["yoke"], 6.)
            self.assertEqual(p.sizing.original["back"], 6.)
            for key, value in (("stack", 29.), ("rotorStack", 16.), ("yoke", 8.), ("back", 4.)):
                p.resize(key, value)
            p.assign(1, False)
            p.center[2] += .5
            p.recenter()
            self.assertEqual(p.inputs["back"], 4.)
            self.assertEqual(p.inputs["stack"], 29.)
            p.center[2] -= .5
            p.recenter()
            resized = analyze(p.project(), False)
            self.assertAlmostEqual(resized["overlap"], 16.)
            self.assertAlmostEqual(resized["clearance"], original["clearance"])
            self.assertGreater(resized["resistance"], original["resistance"])
            self.assertLess(resized["startup"]["rotorInertia"], original["startup"]["rotorInertia"])
            scene = Scene(p.project(), resized)
            for rotor, length in [(False, 29.), (True, 16.)]:
                for mode in (0, 1):
                    vertices, _ = scene.buffers(mode, 0, 0., False, False, False, rotor, not rotor, False)
                    self.assertAlmostEqual(np.ptp(vertices[:, 2]), length, places=4)
            for key, value in (("radius", 28.), ("gap", 2.5), ("height", 3.2), ("depth", 5.9)):
                p.resize(key, value)
            saved = json.loads(encode(p.project()))
            again = Preview(folder, saved)
            self.assertEqual(again.project(), saved)
            np.testing.assert_array_equal(again.geometry["nodes"], p.geometry["nodes"])
            self.assertGreater(analyze(saved, False)["clearance"], original["clearance"])
            with self.assertRaisesRegex(ValueError, "bore"):
                p.resize("back", 40.)
            self.assertEqual(p.inputs["back"], 4.)
            recovered = Preview(folder, dict(saved, back=40.))
            self.assertIn("bore", recovered.measurement)
            self.assertEqual(recovered.inputs["back"], 6.)
            p.resize("", 0)
            np.testing.assert_array_equal(source, p.geometry["nodes"])
            np.testing.assert_array_equal(source, p.data["nodes"])

    def test_legacy_stack_limits(self):
        from unittest.mock import patch
        from examples.motor_workbench.cad import prepare
        with tempfile.TemporaryDirectory() as folder:
            motor_drawing(Path(folder))
            p = Preview(folder, vars(design(BLDC)))
            project = p.project()
            project.pop("rotorStack")
            project["cad"].pop("radial")
            p.data["nodes"][:, 2] *= .01
            with patch("examples.motor_workbench.cad.read", return_value=p.data):
                with self.assertRaisesRegex(ValueError, "rotor stack"):
                    prepare(design(project))

    def test_repair_nearly_coplanar_cap(self):
        from examples.motor_workbench.cad import repair_caps
        source = np.array([[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]])
        xyz = source.copy()
        xyz[:, 0] *= -1
        xyz[2, 2] = 1.e-10
        data = dict(nodes=xyz, faces=np.array([[0, 1, 2], [2, 3, 0]]), parts=np.zeros(2, int))
        repair_caps(data, source)
        self.assertEqual(len(data["faces"]), 2)
        self.assertEqual(len(data["parts"]), 2)

    def test_outrunner_resize(self):
        from examples.motor_workbench.cad import CoreSizing
        xy = np.array([[1., 0.], [0., 1.], [-1., 0.]])
        vertices = [[r*x, r*y, z] for pair, mid in [((12, 24), 0), ((27, 30), 3),
                                                     ((15, 23), 0), ((25, 27), 3)]
                    for r in pair for z in (mid-10., mid+10.) for x, y in xy]
        data = dict(nodes=np.array(vertices), faces=np.arange(48).reshape(-1, 3),
                    parts=np.repeat(np.arange(4), 4))
        model = CoreSizing(data, [1, 2, 3, 4], [0., 0., 0.])
        p = dict(model.original, yoke=4., back=4., stack=22., rotorStack=18.)
        self.assertAlmostEqual(model.overlap(p), 17.)
        resized = model.resize(data, p, True)
        np.testing.assert_allclose(np.linalg.norm(resized["nodes"][::6, :2], axis=1),
                                   [11., 24., 27., 31., 15., 23., 25., 27.])

    def test_flat_wire_clearance(self):
        from examples.motor_workbench.wires import LAYERS, pack
        corners = np.array([[0., -1.7], [1.7, 0.], [0., 1.7], [-1.7, 0.]])
        edges = np.stack([corners, np.roll(corners, 1, axis=0)], axis=1)
        for layer in LAYERS:
            d = design(dict(wireShape="Square", turns=1, layers=layer, insulation=0., liner=.14))
            points = pack(d, edges)
            np.testing.assert_allclose(np.linalg.norm(points, axis=1), .7-math.sqrt(2)*.14)
            d.liner = .15
            with self.assertRaisesRegex(ValueError, "wires per slot"):
                pack(d, edges)
        with self.assertRaisesRegex(ValueError, "wire layout"):
            design(dict(wireShape="Unknown"))

    def test_flat_wire_geometry(self):
        from examples.motor_workbench.cad import prepare
        from examples.motor_workbench.scene import Scene
        with tempfile.TemporaryDirectory() as folder:
            motor_drawing(Path(folder))
            p = Preview(folder, vars(design(BLDC)))
            for shape, height in (("Square", .8), ("Rectangular", .4)):
                p.inputs.update(wireShape=shape, wireWidth=.8, wireHeight=.4, turns=3, strands=2,
                                samples=12, terminalR=180., terminalTemp=20.)
                faces, edges = p.buffers(0, 0, 0., True)
                self.assertFalse(p.wire_error)
                self.assertEqual(set(faces[:, 10]), {7, 10, 11})
                self.assertTrue(len(edges))
                strand = faces[faces[:, 10] == 10][:96]
                frame = p.layout["frames"][0]
                size = np.ptp(strand[:, :2] @ frame, axis=0)
                np.testing.assert_allclose(size, np.array([.8, height])+2*p.inputs["insulation"], atol=1.e-5)
                saved = json.loads(encode(p.project()))
                self.assertEqual(Preview(folder, saved).project(), saved)
                d = design(saved)
                prepare(d)
                w = winding(d)
                self.assertAlmostEqual(w.wire, .8*height*2)
                side = Domain(d, w, False)
                areas = np.bincount(side.strand, weights=side.area[side.material == 2])*1.e6
                np.testing.assert_allclose(areas, .8*height, atol=1.e-8)
                solution = analyze(saved, False)
                self.assertAlmostEqual(solution["constants"]["resistance20"], .09)
                assembly, _ = Scene(saved, solution).buffers(0, 0, 0., False, False, False, True, True, True)
                self.assertEqual(set(assembly[:, 10]), {7, 10, 11})
                template = analyze(dict(BLDC, wireShape=shape, wireWidth=.8, wireHeight=.4,
                                        turns=3, strands=2, samples=12), False)
                self.assertAlmostEqual(template["wire"], w.wire)
                self.assertAlmostEqual(template["constants"]["currentDensity"], d.current / w.wire)

    def test_round_wires(self):
        from examples.motor_workbench.wires import pack
        corners = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]]) * 1.05
        edges = np.stack([corners, np.roll(corners, 1, axis=0)], axis=1)
        d = design(dict(round_wire=True, packing="Square", turns=2, diameter=1.,
                        insulation=0., liner=0.))
        centers = pack(d, edges)
        np.testing.assert_allclose(abs(centers[:, 0]), .55)
        np.testing.assert_allclose(abs(centers[:, 1]), .5)
        self.assertEqual(len(np.unique(centers, axis=0)), 4)
        d.wireX = .08
        np.testing.assert_allclose(pack(d, edges) - centers, [[.08, 0.], [.08, 0.], [0., 0.], [0., 0.]])
        d.wireX = .2
        with self.assertRaisesRegex(ValueError, "offset"):
            pack(d, edges)
        p = dict(BLDC, round_wire=True, diameter=.8, strands=2, samples=12)
        d = design(p)
        w = winding(d)
        side = Domain(d, w, False)
        self.assertAlmostEqual(w.wire, math.pi*.8**2/2)
        for slot in range(d.slots):
            nodes = side.tri[(side.material == 2) & (side.groups == slot)]
            np.testing.assert_allclose(side.source[np.unique(nodes)].sum(axis=0)/MU0,
                                       w.matrix[slot], atol=1.e-10)
        d.layers = "Outer first"
        self.assertGreater(np.linalg.norm(Domain(d, w, False).source - side.source), 1.e-7)
        single = analyze(dict(p, strands=1), False)
        double = analyze(p, False)
        aluminum = analyze(dict(p, copper="Aluminum · 1350"), False)
        self.assertAlmostEqual(aluminum["constants"]["resistance20"] /
                               double["constants"]["resistance20"], 28/17.24)
        self.assertAlmostEqual(single["resistance"], double["resistance"]*2)
        self.assertAlmostEqual(single["losses"]["copper"], double["losses"]["copper"]*2)
        self.assertNotAlmostEqual(single["constants"]["inductance"], double["constants"]["inductance"])
        invalid = dict(p, diameter=10.)
        self.assertFalse(candidates(invalid))
        with self.assertRaisesRegex(ValueError, "wires per slot"):
            analyze(invalid, False)

    def test_step_motor(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "motor.step"
            results = []
            for thickness in (3., 2.):
                roles = motor_step(path, thickness)
                preview = Preview(path, vars(design(BLDC)))
                for i in (0, 12, 24, 34):
                    preview.index = i
                    preview.assign(roles[i], True)
                project = preview.project()
                self.assertEqual(project["cad"]["roles"], roles)
                r = analyze(project)
                self.assertNotIn("thermal", r)
                self.assertFalse(r["outer"])
                self.assertGreater(r["torque"], 0)
                self.assertEqual(set(r["rotor"]["material"]), {0, 1, 3, 4})
                np.testing.assert_allclose(r["cad"]["nodes"], preview.data["nodes"], atol=1e-8)
                self.assertEqual(len(json.loads(encode(r))["cad"]["ids"]), 44)
                results.append(r["constants"]["ke"])
            self.assertGreater(*results)
            path.write_text("changed")
            with self.assertRaisesRegex(ValueError, "changed"):
                analyze(project)


class DriveTests(unittest.TestCase):
    def test_open_circuit_voltage(self):
        for advance in (0., 45., 90.):
            r = analyze(dict(BLDC, advance=advance, current=0., bus=40.), False)
            self.assertAlmostEqual(r["volts"], r["constants"]["kePeak"] * 2400 * RPM)
            self.assertGreater(r["volts"], 40.)
            self.assertTrue(all(v is None for v in r["map"][-1]))
            self.assertEqual(r["torque"], 0.)
            self.assertNotIn("startup", r)
            self.assertIsNone(r["xml"])

    def test_induction(self):
        for speed in (0., 1440., 1500., 1520.):
            r = analyze(dict(EXAMPLES["Cage induction"], rpm=speed))
            self.assertAlmostEqual(r["input"], math.sqrt(3)*r["volts"]*r["amps"]*r["pf"])
            self.assertAlmostEqual(r["losses"]["rotor"], r["slip"]*r["torque"]*1500*RPM)
            if speed == 1500:
                self.assertEqual(r["torque"], 0)
            self.assertIsNone(r["xml"])

    def test_dc_start_and_stall(self):
        case = dict(EXAMPLES["Brushed PMDC"], load=0., pwm=100., duration=4.)
        r = analyze(case)
        self.assertAlmostEqual(r["startup"]["history"][-1][1], r["noLoad"], places=6)
        self.assertAlmostEqual(analyze(dict(case, rpm=r["noLoad"]))["shaft"], 0.)
        stalled = analyze(dict(case, load=100., rpm=0.))
        self.assertEqual(stalled["startup"]["history"][-1][1], 0.)
        self.assertEqual(stalled["amps"], 12.)
        self.assertEqual(stalled["shaft"], 0.)
        self.assertEqual(stalled["input"], stalled["amps"]*stalled["volts"])

    def test_actuator_export(self):
        r = analyze(dict(BLDC, gear=6.), False)
        root = ET.fromstring(r["xml"])
        self.assertEqual(root.get("gear_ratio"), "6")
        motor = root.find("motor")
        self.assertAlmostEqual(float(motor.get("resistance")), 2*r["resistance"])
        self.assertAlmostEqual(float(motor.get("velocity_constant")), 1/r["kt"])
        self.assertAlmostEqual(float(motor.get("peak_torque")), r["torque"])
        self.assertIsNone(analyze(dict(BLDC, current=0.), False)["xml"])

    @unittest.skipUnless(importlib.util.find_spec("raisimpy"), "requires installed raisimPy")
    def test_urdf_import(self):
        import raisimpy
        result = analyze(dict(BLDC, gear=5.), False)
        with tempfile.TemporaryDirectory() as path:
            directory = Path(path)
            (directory / 'drive.xml').write_text(result["xml"])
            robot = directory / 'arm.urdf'
            robot.write_text("""<robot name="arm">
              <link name="world"/><link name="tip"><inertial><mass value="1"/>
              <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
              <joint name="axis" type="revolute"><parent link="world"/><child link="tip"/>
                <axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="50" velocity="10"/>
              </joint><actuator joint="axis" file="drive.xml"/></robot>""")
            world = raisimpy.World()
            arm = world.addArticulatedSystem(str(robot))
            drive, = arm.getActuators()
            self.assertAlmostEqual(drive.motor.peakTorque, result["torque"])
            self.assertTrue(drive.motor.isValid())


class ThermalTests(unittest.TestCase):
    def test_default_benchmark_clears_thermal_cache(self):
        from io import StringIO
        from unittest.mock import patch
        from examples.motor_workbench import benchmark as motor_workbench

        with patch("sys.argv", ["motor_workbench", "--repetitions", "1"]), \
                patch("sys.stdout", new_callable=StringIO) as output, \
                patch.object(motor_workbench.mesh, "cache_clear") as clear, \
                patch.object(motor_workbench, "analyze", return_value={"torque": 1., "volts": 1.}):
            motor_workbench.main()
        self.assertEqual(clear.call_count, 3)
        self.assertEqual([line.split(",")[1] for line in output.getvalue().splitlines()[1:]], ["1", "2", "3"])

    def test_thin_three_slot_pitch(self):
        inner, outer, pitch = .5, .5015, math.tau / 3
        n = sector_intervals(inner, outer, pitch)
        self.assertLess(outer * (1 - math.cos(pitch / (2 * n))), .05 * (outer - inner))
        t = np.linspace(-pitch / 2, pitch / 2, n + 1)
        for radius in (inner, outer):
            xy = radius * np.column_stack([np.cos(t), np.sin(t)])
            midpoints = .5 * (xy[1:] + xy[:-1])
            np.testing.assert_allclose(sector_radii(midpoints, pitch, n), radius)
        d = design(dict(slots=3, poles=2, radius=500., depth=1., yoke=.5, section="Open radial"))
        r = thermal(d, 1., lambda rpm, load: 1., [[10., 100., 1.]])
        self.assertAlmostEqual(r["volume"] / (math.pi * (outer**2-inner**2) * .035), 1., delta=.001)
        self.assertLess(r["balance"], 1e-7)

    def test_volume_and_energy_balance(self):
        d = design(BLDC)
        r = thermal(d, 12., lambda rpm, fraction: 0., [[120, 0, 1], [600, 0, 0]])
        volume = math.pi * (.032**2 - .016**2) * .035
        self.assertAlmostEqual(r["volume"]/volume, 1., delta=.002)
        self.assertGreater(r["tetrahedra"], 500)
        self.assertGreater(r["peak"], d.ambient)
        self.assertLess(r["history"][-1][-1], r["peak"])
        self.assertLess(r["balance"], 1e-7)
        self.assertAlmostEqual(r["history"][-1][0], 720.)

    def test_lamination_heat(self):
        project = dict(BLDC, samples=12, duty=[[120., 2400., .5]])
        reference = analyze(project)
        thinner = analyze(dict(project, lamination=.175))
        self.assertLess(thinner["thermal"]["peak"], reference["thermal"]["peak"])
        composite = analyze(dict(project, iron="Soft magnetic composite"))
        stack = analyze(dict(project, iron="Soft magnetic composite", laminated=True))
        self.assertAlmostEqual(composite["ironLoss"]["total"], stack["ironLoss"]["total"])
        self.assertNotAlmostEqual(composite["thermal"]["peak"], stack["thermal"]["peak"])

    def test_zero_current_duty_uses_open_circuit_steel_loss(self):
        off = analyze(dict(BLDC, current=0.))
        duty = analyze(dict(BLDC, duty=[[600., 2400., 0.]]))
        self.assertAlmostEqual(off["thermal"]["peak"], duty["thermal"]["peak"])
        self.assertGreater(off["losses"]["steel"], 0.)
        self.assertNotEqual(off["losses"]["steel"], duty["losses"]["steel"])


if __name__ == "__main__":
    unittest.main()
