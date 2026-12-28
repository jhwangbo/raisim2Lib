"""Rayrai motor workbench integration checks. Run serially with a native build."""
import ctypes
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

from examples.motor_workbench.desktop import Session, native_module, EXAMPLES
import numpy as np

DEFAULT_MOTOR = next(iter(EXAMPLES.values()))


def wait(session):
    timeout = time.monotonic() + 45.
    while session.process and time.monotonic() < timeout:
        session.poll()
        time.sleep(.01)
    if session.process:
        session.close(True)
        raise AssertionError("Timed out waiting for motor solver.")


class MotorDesktopTests(unittest.TestCase):
    def test_solve_progress_lifecycle(self):
        session = Session(DEFAULT_MOTOR, True)
        self.addCleanup(session.close, True)
        updates = []
        receive = session.receive

        def observe(event, payload):
            done = receive(event, payload)
            if event == "progress":
                self.assertFalse(done)
                updates.append((session.message, session.progress))
            return done

        session.receive = observe
        session.start()
        self.assertEqual(session.progress, 0.)
        wait(session)
        self.assertTrue(any(stage.startswith("Magnetic field") for stage, _ in updates))
        self.assertEqual([label for label, _ in updates[-3:-1]], ["Computing performance", "Solving temperature"])
        self.assertTrue(all(a[1] <= b[1] for a, b in zip(updates, updates[1:])))
        self.assertEqual(updates[-1], ("Loading results", .99))
        self.assertIsNone(session.progress)
        session.start()
        self.assertEqual(session.progress, 0.)
        session.cancel()
        wait(session)
        self.assertIsNone(session.progress)
        self.assertEqual(session.message, "Cancelled")
        self.assertFalse(session.receive("progress", ("Solving temperature", .88)))
        self.assertTrue(session.receive("error", "Failed"))
        self.assertIsNone(session.progress)
        self.assertEqual(session.message, "Failed")

    def test_native_mesh(self):
        s = Session(DEFAULT_MOTOR, True)
        scene = s.scene
        for mode in (0, 1, 2):
            faces, edges = scene.buffers(mode, 2, .3, True, False, False, True, True, True)
            self.assertGreater(len(edges), 0)
            self.assertEqual(len(edges) % 2, 0)
            self.assertEqual(len(faces) % 3, 0)
            self.assertTrue(np.isfinite(faces).all())
            self.assertTrue(np.isfinite(edges).all())
            self.assertTrue(faces.flags.c_contiguous)
            np.testing.assert_allclose(np.linalg.norm(faces[:, 3:6], axis=1), 1., atol=1e-6)
        p = faces[:, :3].astype(float).reshape(-1, 3, 3)
        volume = np.sum(np.cross(p[:, 0], p[:, 1]) * p[:, 2]) / 6
        self.assertAlmostEqual(volume / 1e9, s.result["thermal"]["volume"] / 12, delta=1e-11)
        thermal = s.result["thermal"]
        np.testing.assert_allclose(faces[:, 9], thermal["temperature"][thermal["faces"]].ravel(),
                                   rtol=1.e-6)
        a, contours = scene.buffers(1, 0, 0, False, True, True, True, True, True)
        self.assertGreater(len(contours), 0)
        self.assertTrue((a[:, 2] == 0).all())
        self.assertGreater(a[:, 9].max(), 1.)
        b, _ = scene.buffers(1, 4, 0, False, True, True, True, True, True)
        self.assertFalse(np.allclose(a[:, :3], b[:, :3]))

    def test_open_drawing_folder(self):
        from examples.motor_workbench.tests.motor_fixture import motor_drawing
        s = Session(DEFAULT_MOTOR, False)
        self.addCleanup(s.close, True)
        calculated = 1000 * s.result["constants"]["terminalR20"]
        self.assertAlmostEqual(s.calculated_terminal(), calculated)
        s.project.update(terminalR=130., terminalTemp=40.)
        self.assertAlmostEqual(s.calculated_terminal(), calculated * (1 + .2 * s.project["alpha"]))
        s.project.update(terminalR=0., terminalTemp=20.)
        original = s.project.copy()
        with patch("examples.motor_workbench.desktop.pick_motor_folder", side_effect=["", None]):
            self.assertTrue(s.choose_folder())
            self.assertFalse(s.choose_folder())
            self.assertIsNone(s.process)
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "motor drawing 1"
            path.mkdir()
            (Path(root) / "solid.STP").touch()
            self.assertEqual(s.browse(root)[3], ["solid.STP"])
            self.assertIn(path.name, s.browse(root)[2])
            motor_drawing(path)
            s.file("Open", path)
            wait(s)
            self.assertTrue(s.preview.folder, s.message)
            s.preview.inputs.update(diameter=.7, layers="Inner first")
            self.assertEqual(len(s.wire_preview()[1]), 24)
            s.apply_material("copper", "Copper alloy · 85% IACS")
            base = s.calculated_terminal()
            s.preview.inputs.update(terminalR=130., terminalTemp=45.)
            self.assertAlmostEqual(s.calculated_terminal(), base * (1 + .25 * s.preview.inputs["alpha"]))
            s.preview.inputs.update(span=18)
            self.assertIsNone(s.calculated_terminal())
            s.discard_cad()
            self.assertEqual(original, s.project)
            s.file("Open", path)
            wait(s)
            s.preview.inputs.update(diameter=.7, layers="Inner first", rpm=800.)
            s.apply_material("copper", "Copper alloy · 85% IACS")
            expected = s.calculated_terminal()
            s.solve_cad()
            wait(s)
            self.assertIsNone(s.preview, s.message)
            self.assertEqual(s.solved["layers"], "Inner first")
            self.assertAlmostEqual(expected, 1000 * s.result["constants"]["terminalR20"])
            self.assertAlmostEqual(s.calculated_terminal(), expected)
            self.assertEqual(len(s.result["frames"]), 360)
            s.project["span"] = 18
            self.assertIsNone(s.calculated_terminal())
            s.project["span"] = s.solved["span"]
            self.assertAlmostEqual(s.solved["rho20"], 20.28)
            self.assertEqual(s.solved["rpm"], 800.)
            s.project["diameter"] = .6
            self.assertAlmostEqual(s.calculated_terminal(), expected * (.7 / .6)**2)
            s.edited()
            self.assertAlmostEqual(s.scene.assembly["wires"]["radius"], .3)
            self.assertAlmostEqual(s.result["cad"]["wires"]["radius"], .35)
            s.import_cad(path)
            wait(s)
            s.preview.inputs["diameter"] = 10.
            s.solve_cad()
            wait(s)
            self.assertIn("wires per slot", s.message)
            s.discard_cad()
            self.assertAlmostEqual(s.scene.assembly["wires"]["radius"], .3)
            s.project["diameter"] = .7
            s.edited()
            s.resize_core("stack", 17.)
            s.resize_core("back", 5.)
            saved = Path(root) / "resized.json"
            s.file("Project", saved)
            s.file("Open", saved)
            wait(s)
            self.assertEqual(s.solved["stack"], 17.)
            self.assertEqual(s.solved["back"], 5.)
            self.assertAlmostEqual(s.result["overlap"], 17.)
            s.resize_core("", 0.)
            self.assertEqual(s.project["stack"], 21.)
            self.assertEqual(len(s.wire_preview()[1]), 24)
            legacy = json.loads(saved.read_text())
            legacy.pop("rotorStack")
            legacy["cad"].pop("radial")
            saved.write_text(json.dumps(legacy))
            s.file("Open", saved)
            wait(s)
            self.assertTrue(s.project["cad"]["radial"], s.message)
            self.assertEqual(s.project["back"], 6.)
            self.assertEqual(s.project["stack"], 17.)
            self.assertEqual(s.project["rotorStack"], s.result["cad"]["original"]["rotorStack"])
            s.resize_core("rotorStack", 2.)
            self.assertEqual(s.sweep_limits("rotorStack")[0], 2.)

    def test_cad_preview_assignment_and_project(self):
        from examples.motor_workbench.tests.motor_fixture import motor_step
        s = Session(DEFAULT_MOTOR, False)
        self.addCleanup(s.close, True)
        with tempfile.TemporaryDirectory() as root:
            step = Path(root) / "assembly.stp"
            roles = motor_step(step)
            s.file("Open", step)
            wait(s)
            self.assertIsNotNone(s.preview, s.message)
            s.solve_cad()
            self.assertIsNone(s.process)
            self.assertEqual(s.revision, 1)
            for i in (0, 12, 24, 34):
                s.preview.index = i
                s.preview.assign(roles[i], True)
            self.assertIn("Inrunner", s.preview.measurement)
            for key, value in (("stack", 20.), ("rotorStack", 23.), ("back", 4.), ("gap", 1.5)):
                self.assertTrue(s.resize_core(key, value))
            s.solve_cad()
            wait(s)
            self.assertIsNone(s.preview, s.message)
            self.assertTrue(s.solved["cad"])
            self.assertEqual(s.title(), step.name)
            assembly, _ = s.scene.buffers(0, 0, 0, False, False, False, True, True, True)
            self.assertEqual(len(assembly), 3*len(s.result["cad"]["faces"]))
            hidden, _ = s.scene.buffers(0, 0, 0, False, False, False, True, True, False)
            self.assertEqual(set(hidden[:, 9]), set(range(1, 45)) - set(range(13, 25)))
            self.assertTrue(np.isfinite(assembly).all())
            self.assertEqual(set(assembly[:, 9]), set(range(1, 45)))
            s.apply_material("magnet", "Hard ferrite")
            project = Path(root) / "motor.json"
            s.file("Project", project)
            s.file("Open", project)
            wait(s)
            self.assertAlmostEqual(s.solved["br"], .4)
            self.assertEqual(s.revision, 3)
            self.assertAlmostEqual(s.result["overlap"], 20.)
            self.assertLess(s.result["clearance"], 1.5)
            s.import_cad(step)
            wait(s)
            self.assertEqual(s.preview.data["roles"], roles)
            self.assertEqual(s.preview.inputs["back"], 4.)
            s.discard_cad()
            self.assertIsNone(s.preview)
            s.resize_core("back", 40.)
            s.import_cad(step)
            wait(s)
            self.assertIn("Restored file dimensions", s.preview.measurement)
            self.assertEqual(s.preview.inputs["back"], 6.)

    def test_failed_project_preserves_export(self):
        session = Session(DEFAULT_MOTOR, False)
        self.addCleanup(session.close, True)
        previous = session.project.copy()
        with tempfile.TemporaryDirectory() as root:
            model = Path(root) / "bad.json"
            model.write_text(json.dumps(dict(previous, round_wire=True, diameter=10)))
            session.file("Open", model)
            wait(session)
            self.assertEqual(session.revision, 1)
            self.assertEqual(session.project, previous)
            self.assertTrue(session.message)
            output = Path(root) / "tables.csv"
            session.file("Tables", output)
            tables = output.read_text(encoding="utf-8")
            self.assertIn("Kt · Iq only", tables)
            self.assertIn("statorAboveKneePct", tables)

    def test_display_settings(self):
        session = Session(DEFAULT_MOTOR, False)
        view = session.scene
        raw, few = view.buffers(1, 1, 0, False, True, True, True, True, False, False, 4)
        smooth, many = view.buffers(1, 1, 0, False, True, True, True, True, False, True, 10)
        self.assertGreater(len(many), len(few))
        self.assertFalse(np.array_equal(raw[:, 6:9], smooth[:, 6:9]))
        np.testing.assert_array_equal(raw[:, 9:], smooth[:, 9:])
        self.assertTrue((raw[:, 10] == 0).any())
        self.assertLess(session.result["fieldLimit"], session.result["peak"])
        self.assertTrue(np.isfinite(many).all())

    def test_sweep_defaults(self):
        s = Session(dict(DEFAULT_MOTOR, current=0., rpm=0., fill=85., turns=1), False)
        self.assertEqual(s.sweep_limits("advance"), (-15., 15.))
        self.assertEqual(s.sweep_limits("rpm"), (0., 15.))
        self.assertEqual(s.sweep_limits("current"), (0., 15.))
        self.assertEqual(s.sweep_limits("turns"), (1, 2))
        self.assertEqual(s.sweep_limits("fill")[1], 85.)

    def test_iron_loss_sweep(self):
        s = Session(DEFAULT_MOTOR, False)
        self.addCleanup(s.close, True)
        s.project.update(lamination=.2, lossGauge=.1, eddyShare=10.)
        self.assertEqual(s.identify(s.project, "iron"), "Custom")
        s.apply_material("iron", "Electrical steel · standard")
        self.assertEqual(s.project["lossGauge"], .35)
        self.assertEqual(s.project["eddyShare"], 35.)
        self.assertEqual(s.project["lamination"], .2)
        s.start(("lamination", [.2, .35]))
        wait(s)
        self.assertEqual(len(s.sweep), 2, s.message)
        self.assertLess(s.sweep[0][1], s.sweep[1][1])
        self.assertAlmostEqual(s.sweep[1][1], s.result["ironLoss"]["total"])
        self.assertIn("Iron loss vs sheet", s.plots)
        with tempfile.TemporaryDirectory() as root:
            for action in ("Tables", "Sweep", "Project"):
                path = Path(root) / action
                s.file(action, path)
                if action == "Project":
                    s.file("Open", path)
                    wait(s)
                    self.assertEqual(s.solved["lamination"], .2)
                else:
                    self.assertIn("stator_iron_W", path.read_text())

    def test_edits_sweep_and_export(self):
        s = Session(DEFAULT_MOTOR, False)
        self.addCleanup(s.close, True)
        s.project["current"] = 6.
        s.start()
        wait(s)
        self.assertEqual(s.solved["current"], 6.)
        self.assertEqual(s.result["amps"], 6.)
        s.start(("current", [4., 8.]))
        wait(s)
        self.assertEqual(len(s.sweep), 2)
        self.assertLess(s.sweep[0][1], s.sweep[1][1])
        with tempfile.TemporaryDirectory() as root:
            for action in ("Project", "Actuator", "Solution", "Tables", "Sweep"):
                path = Path(root) / action
                s.file(action, path)
                self.assertGreater(path.stat().st_size, 30)
            s.project["current"] = 4.
            s.edited()
            self.assertEqual(len(s.sweep), 2)
            s.project["poles"] = 10
            stale = Path(root) / "stale.csv"
            s.file("Sweep", stale)
            self.assertFalse(stale.exists())
            s.start()
            wait(s)
            self.assertEqual(s.solved["poles"], 10)
            self.assertFalse(s.sweep)
            path = Path(root) / "Project"
            s.project["poles"] = 7
            s.file("Project", path, True)
            self.assertEqual(json.loads(path.read_text())["poles"], 14)
            s.file("Open", path)
            wait(s)
            self.assertEqual(s.project["poles"], 14)
            previous = s.revision
            s.select(s.examples.index("Buried arc PMSM"))
            s.cancel()
            self.assertTrue(s.cancelling)
            wait(s)
            self.assertEqual(s.revision, previous)
            self.assertEqual(s.message, "Cancelled")

    @unittest.skipUnless(os.getenv("RAISIM_MOTOR_BUILD"), "requires the native CMake target")
    def test_render_views(self):
        with tempfile.TemporaryDirectory() as directory:
            for view in ("assembly", "field", "thermal", "volume", "map", "induction"):
                output = Path(directory) / (view + ".png")
                cmd = [sys.executable, "-B", "-m", "examples.motor_workbench",
                       "--frames", "2", "--capture", str(output)]
                if view == "induction":
                    project = Path(directory) / "cage.json"
                    project.write_text(json.dumps(EXAMPLES["Cage induction"]))
                    cmd += ["--open", str(project)]
                else:
                    cmd += ["--view", view]
                subprocess.run(cmd, check=True, timeout=90)
                self.assertEqual(output.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
                self.assertGreater(output.stat().st_size, 30000)

    @unittest.skipUnless(os.getenv("SDL_VIDEODRIVER") == "offscreen" and
                         sys.platform.startswith("linux") and os.getenv("RAISIM_MOTOR_BUILD"),
                         "requires the offscreen SDL2 test environment")
    def test_sdl_controls(self):
        module, font = native_module()
        sdl = ctypes.CDLL("libSDL2-2.0.so.0")

        class Clicks(Session):
            tick = 0
            typed = None
            narrow = False
            right_button = ()
            sequence = [(2, 143, 105), (6, 550, 28), (10, 1150, 690),
                        (14, 714, 28), (18, 834, 28), (22, 52, 105),
                        (26, 267, 239), (31, 37, 335), (36, 267, 239), (41, 171, 369),
                        (46, 262, 401), (51, 135, 377)]

            def resize_section(self, slots_changed=False):
                self.resizes.append((self.project["slots"], self.project["poles"]))
                super().resize_section(slots_changed)

            def pole_help(self, project, topic, poles):
                self.hovers.add((topic, poles))
                return super().pole_help(project, topic, poles)

            def poll(self):
                super().poll()
                self.tick += 1
                if self.tick in getattr(self, "hover_ticks", ()):
                    # ImGui's short hover delay is measured in seconds, not rendered frames.
                    time.sleep(.2)
                if hasattr(self, "measurements"):
                    self.measurements[self.tick] = self.ruler_mm
                    self.angles[self.tick] = self.ruler_degrees
                if self.narrow and self.tick == 2:
                    sdl.SDL_GetWindowFromID.restype = ctypes.c_void_p
                    window = sdl.SDL_GetWindowFromID(1)
                    if not window:
                        raise RuntimeError("Missing SDL test window")
                    sdl.SDL_SetWindowSize(ctypes.c_void_p(window), 1110, 670)
                if self.tick == 35:
                    self.after_reselect = len(self.sweep)
                if self.tick == 45:
                    self.after_change = len(self.sweep), self.message, self.project["poles"]
                if self.tick == 50:
                    self.second_pick = self.project["poles"]
                if self.typed and self.tick == self.typed[0]:
                    event = ctypes.create_string_buffer(64)
                    event[:4] = (0x303).to_bytes(4, sys.byteorder)
                    value = self.typed[1].encode("ascii")
                    event[12:12+len(value)] = value
                    sdl.SDL_PushEvent(event)
                # SDL mouse press/release pairs exercise the real ImGui layout.
                for frame, x, y, *motion in self.sequence:
                    duration = 3 if motion else 1
                    if not frame <= self.tick <= frame + duration:
                        continue
                    down = self.tick == frame
                    event = ctypes.c_int * 16
                    if motion and not down:
                        x += motion[0]
                        if len(motion) == 2:
                            y += motion[1]
                    sdl.SDL_PushEvent(event(0x400, 0, 1, 0, 0, x, y))
                    if motion == [0] or not down and self.tick != frame + duration:
                        continue
                    button = 3 if frame in self.right_button else 1
                    sdl.SDL_PushEvent(event(0x401 if down else 0x402, 0, 1, 0,
                                            button + (256 if down else 0) + 65536, x, y))

        from examples.motor_workbench.tests.motor_fixture import motor_drawing
        from examples.motor_workbench.cad import Preview
        with tempfile.TemporaryDirectory() as directory:
            iron = Clicks(DEFAULT_MOTOR, False)
            self.addCleanup(iron.close, True)
            iron.sequence = [(2, 173, 147, 0), (4, 173, 147), (8, 203, 486)]
            iron.typed = (12, "0.2")
            module.run(iron, font, "assembly", 16, str(Path(directory) / "iron.png"))
            self.assertAlmostEqual(iron.project["lamination"], .2)
            projection = Clicks(DEFAULT_MOTOR, False)
            self.addCleanup(projection.close, True)
            self.assertTrue(projection.orthographic)
            projection.sequence = [(9, 1100, 362, 0), (14, 765, 362, 0)]
            with patch.object(projection, "winding_label", wraps=projection.winding_label) as probe:
                module.run(projection, font, "field", 19, str(Path(directory) / "orthographic.png"))
            slots = {projection.winding_label(call.args[0]).split()[1] for call in probe.call_args_list}
            self.assertTrue(projection.orthographic)
            self.assertEqual(slots, {"1", "7"})
            projection.tick = 0
            projection.measurements = {}
            projection.angles = {}
            projection.sequence = [(2, 1447, 641, 0), (4, 1447, 641),
                                   (8, 1100, 362), (12, 933, 362), (16, 765, 362),
                                   (21, 912, 641), (25, 765, 362, 35, 24),
                                   (32, 1370, 641), (37, 1110, 362), (41, 765, 362),
                                   (46, 610, 693)]
            module.run(projection, font, "field", 51, str(Path(directory) / "ruler.png"))
            # Flat axial section, 614-pixel viewport, 36-degree camera and fit distance 3.71 R.
            mm_per_pixel = 2 * 3.71 * projection.result["rotor"]["edge"] * np.tan(np.pi/10) / 614
            self.assertEqual(projection.measurements[16], 0.)  # Empty bore
            for frame in (21, 25, 32):  # Pinned across projection change and orbit
                self.assertAlmostEqual(projection.measurements[frame], 335 * mm_per_pixel, delta=.001)
            self.assertEqual(projection.measurements[37], 0.)  # Clear
            self.assertGreater(projection.measurements[46], 0.)
            self.assertEqual(projection.ruler_mm, 0.)  # Section changed
            projection.tick = 0
            projection.orthographic = True
            # The right face covers another face 20 mm behind it. Test depth and nearest hit.
            from examples.motor_workbench.scene import triangles
            faces = np.array([[[-30, -15, -10], [-5, 0, -10], [-30, 15, -10]],
                              [[30, 15, -10], [5, 0, -10], [30, -15, -10]],
                              [[30, 15, 10], [5, 0, 10], [30, -15, 10]]], dtype=float)
            buffers = (triangles(faces, .5, 0., 1), np.empty((0, 3), np.float32))
            projection.sequence = [(2, 1447, 641, 0), (4, 1447, 641),
                                   (8, 783, 362), (12, 1083, 362), (16, 1083, 362),
                                   (20, 1113, 322), (24, 1083, 362, 12, 8),
                                   (30, 933, 362), (34, 783, 362), (38, 1083, 362)]
            projection.right_button = (24, 30)
            with patch.object(projection.scene, "buffers", return_value=buffers):
                module.run(projection, font, "field", 43, str(Path(directory) / "depth.png"))
            horizontal = 300 * 2 * 3.71 * 35 * np.tan(np.pi/10) / 614
            length = np.hypot(horizontal, 20)
            self.assertAlmostEqual(projection.measurements[20], length, delta=.002)
            self.assertEqual(projection.angles[20], -1.)  # Duplicate B ignored
            # BC is 30 pixels right and 40 up. BA has a 20 mm depth component.
            expected = np.degrees(np.arccos(-.6 * horizontal / length))
            for tick in (24, 30):
                self.assertAlmostEqual(projection.angles[tick], expected, delta=.02)
            self.assertEqual(projection.angles[34], -1.)  # Right click exits, right drag pans
            self.assertEqual(projection.ruler_mm, 0.)
            projection.tick = 0
            projection.sequence = [(2, 912, 641, 0), (4, 912, 641)]
            module.run(projection, font, "assembly", 8, str(Path(directory) / "perspective.png"))
            self.assertFalse(projection.orthographic)
            graph = Clicks(dict(DEFAULT_MOTOR, samples=36), False)
            self.addCleanup(graph.close, True)
            graph.sequence = [(2, 1442, 753, 0), (4, 1442, 753), (9, 1060, 510),
                              (14, 1442, 80), (19, 1350, 753), (24, 1325, 610)]
            with patch.object(graph.scene, "buffers", wraps=graph.scene.buffers) as renders:
                module.run(graph, font, "assembly", 29, str(Path(directory) / "graph.png"))
                self.assertIn(21, [call.args[1] for call in renders.call_args_list])
            wait(graph)
            self.assertEqual(graph.solved["samples"], 360, graph.message)
            self.assertEqual(len(graph.result["frames"]), 360)
            graph.narrow = True
            graph.tick = 0
            graph.sequence = [(4, 740, 510, 0, -70), (10, 990, 402)]
            with patch.object(graph.scene, "buffers", wraps=graph.scene.buffers) as renders:
                module.run(graph, font, "field", 15, str(Path(directory) / "narrow.png"))
                self.assertIn(1, [call.args[1] for call in renders.call_args_list])
            wire = Clicks(DEFAULT_MOTOR, False)
            self.addCleanup(wire.close, True)
            self.assertFalse(wire.project["round_wire"])
            wire.sequence = [(2, 99, 147, 0), (4, 99, 147), (8, 200, 240)]
            wire.typed = (12, "0.8")
            module.run(wire, font, "assembly", 16, str(Path(directory) / "diameter.png"))
            self.assertTrue(wire.project["round_wire"])
            self.assertAlmostEqual(wire.project["diameter"], .8)
            self.assertEqual(len(wire._wire_view[1]), 24)
            wire.start()
            wait(wire)
            self.assertAlmostEqual(wire.result["wire"], np.pi * .8**2 / 4)
            motor_drawing(Path(directory))
            imported = Clicks(DEFAULT_MOTOR, False)
            self.addCleanup(imported.close, True)
            imported.sequence = [(2, 147, 65, 0), (4, 147, 65)]
            with patch("examples.motor_workbench.desktop.pick_motor_folder", return_value=directory) as picker:
                module.run(imported, font, "assembly", 9, str(Path(directory) / "guide.png"))
                picker.assert_not_called()
                imported.tick = 0
                imported.sequence += [(9, 450, 797), (14, 147, 65), (19, 1010, 797)]
                module.run(imported, font, "assembly", 24, str(Path(directory) / "folder.png"))
                picker.assert_called_once()
            wait(imported)
            self.assertTrue(imported.preview.folder, imported.message)
            imported.tick = 0
            imported.preview.inputs["diameter"] = .7
            imported.sequence = [(4, 80, 299, 30), (9, 240, 299, -20), (14, 80, 363, 40),
                                 (19, 240, 363, 40), (24, 126, 205)]
            module.run(imported, font, "assembly", 30, str(Path(directory) / "wire.png"))
            for key, value in [("stack", 24.), ("rotorStack", 19.), ("yoke", 7.), ("back", 7.)]:
                self.assertAlmostEqual(imported.preview.inputs[key], value, places=3)
            self.assertEqual(imported.preview.page, 1)
            self.assertEqual(len(imported._wire_view[1]), 24)
            imported.tick = 0
            imported.sequence = [(2, 203, 298, 0), (4, 203, 298)]
            imported.typed = (8, "0.6")
            module.run(imported, font, "assembly", 14, str(Path(directory) / "repacked.png"))
            self.assertAlmostEqual(imported.preview.layout["radius"], .3)
            self.assertEqual(len(imported.preview.layout["xy"]), 12 * 24)
            imported.tick = 0
            imported.sequence = [(2, 204, 266, 0), (4, 204, 266), (9, 200, 344), (14, 210, 454)]
            imported.typed = (18, "200")
            module.run(imported, font, "assembly", 23, str(Path(directory) / "rectangular.png"))
            self.assertEqual(imported.preview.inputs["wireShape"], "Rectangular")
            np.testing.assert_allclose(imported.preview.layout["half"], [.5, .3])
            self.assertAlmostEqual(imported.preview.inputs["terminalR"], 200.)

        s = Clicks(DEFAULT_MOTOR, True)
        s.resizes = []
        s.hovers = set()
        self.addCleanup(s.close, True)
        s.start(("current", [4., 8.]))
        wait(s)
        self.assertEqual(len(s.sweep), 2)
        s.tick = 0
        with tempfile.TemporaryDirectory() as directory:
            module.run(s, font, "assembly", 56, str(Path(directory) / "controls.png"))
        self.assertEqual(s.resizes, [(24, 14)])
        self.assertEqual(s.project["slots"], 24)
        self.assertLess(s.project["fillet"], s.solved["fillet"])
        self.assertEqual(s.after_reselect, 2)
        self.assertEqual(s.after_change[0], 0)
        self.assertIn("Root fillet reduced", s.after_change[1])
        self.assertEqual(s.after_change[2], 14)
        self.assertEqual(s.second_pick, 28)
        self.assertEqual(s.message, "")
        self.assertEqual(s.project["poles"], 20)
        self.assertEqual(s.project["span"], 1)
        self.assertEqual(s.solved["slots"], 12)
        s.sequence = [(2, 101, 239), (7, 259, 335), (12, 101, 239), (17, 305, 539)]
        s.tick = 0
        with tempfile.TemporaryDirectory() as directory:
            module.run(s, font, "assembly", 22, str(Path(directory) / "grid.png"))
        self.assertEqual(s.resizes[-2:], [(17, 20), (72, 20)])
        self.assertEqual(s.project["slots"], 72)
        self.assertEqual(s.project["poles"], 20)
        catalog = Clicks(DEFAULT_MOTOR, False)
        catalog.resizes = []
        catalog.hovers = set()
        catalog.hover_ticks = (42, 54, 66)
        self.addCleanup(catalog.close, True)
        catalog.sequence = [(2, 62, 65), (7, 1100, 117), (12, 1150, 149), (17, 1218, 245),
                            (22, 739, 584), (27, 231, 211), (32, 770, 315, 50),
                            (39, 551, 536, 0), (51, 740, 560, 0), (63, 1250, 536, 0),
                            (75, 471, 857)]
        with tempfile.TemporaryDirectory() as directory:
            module.run(catalog, font, "assembly", 81, str(Path(directory) / "selection.png"))
        wait(catalog)
        self.assertFalse(catalog.solved["outer"], catalog.message)
        self.assertEqual(catalog.solved["section_source"], "Short shoe")
        self.assertGreater(catalog.solved["mouth"], 48.)
        self.assertIn(("Winding factor", 0), catalog.hovers)
        self.assertIn(("Symmetry", 14), catalog.hovers)
        self.assertIn(("Order", 0), catalog.hovers)
        self.assertEqual(catalog.solved["slots"], 15)
        self.assertEqual(catalog.solved["poles"], 16)
        self.assertEqual(catalog.solved["mesh"], 1)

        from examples.motor_workbench.tests.motor_fixture import motor_step
        from examples.motor_workbench.cad import Preview
        with tempfile.TemporaryDirectory() as directory:
            step = Path(directory) / "assembly.step"
            roles = motor_step(step)
            catalog.preview = Preview(step, catalog.project)
            catalog.preview.index = roles.index(4)
            catalog.preview.assign(4, False)
            self.assertEqual(catalog.preview.data["roles"].count(4), 1)
            catalog.tick = 0
            catalog.sequence = [(2, 335, 469), (7, 51, 590)]
            module.run(catalog, font, "assembly", 13, str(Path(directory) / "assign.png"))
            self.assertEqual(catalog.preview.data["roles"], [4 if role == 4 else 0 for role in roles])


if __name__ == "__main__":
    unittest.main()
