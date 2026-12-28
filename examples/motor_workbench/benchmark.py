"""Single-thread motor cycle and cold native thermal mesh benchmark."""
import argparse
import csv
from pathlib import Path
import statistics
import tempfile
import sys
import time

from examples.motor_workbench.design import EXAMPLES, design
from examples.motor_workbench.guidance import (SectionDraft, _mesh_error, _pole_help, _rank_poles,
                                            pole_help, pole_table, preview)
from examples.motor_workbench.sections import SECTIONS
from examples.motor_workbench.performance import analyze
from examples.motor_workbench.thermal import mesh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--progress", action="store_true", help="Measure solver progress message overhead")
    parser.add_argument("--coils", action="store_true", help="Generate rectangular winding geometry")
    parser.add_argument("--cycle-speed", action="store_true", help="Compare cycle and individual position solves")
    parser.add_argument("--sectors", action="store_true", help="Compare nonlinear sector and full-ring solves")
    parser.add_argument("--iron", action="store_true", help="Check a sheet thickness sweep against full solves")
    parser.add_argument("--angles", action="store_true", help="Time finer cycle steps and measure field storage")
    parser.add_argument("--volume", action="store_true", help="Time 3D magnetics and nonlinear steel")
    parser.add_argument("--dq", action="store_true", help="Compare drive and pure q-axis FEM torque")
    parser.add_argument("--drawing", action="store_true", help="Import binary STLs and solve placed wires")
    parser.add_argument("--cad", action="store_true", help="Time STEP assignment and section analysis")
    parser.add_argument("--all", action="store_true", help="Include other machine examples")
    parser.add_argument("--sections", action="store_true", help="Solve each section at 15 slots and 16 poles")
    parser.add_argument("--poles", action="store_true", help="Rank poles for every stator slot count")
    parser.add_argument("--picker", action="store_true", help="Edit dimensions and explain pole metrics")
    parser.add_argument("--rayrai", action="store_true", help="Benchmark the native SDL and Rayrai window")
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("Use at least one repetition.")
    writer = csv.writer(sys.stdout, lineterminator="\n")
    if args.coils:
        from examples.motor_workbench.scene import rectangular_turns
        from examples.motor_workbench.tests.motor_fixture import rectangular_winding
        project = vars(design(rectangular_winding()))
        result = analyze(project, False)
        writer.writerow(["section", "turns", "triangles", "median_ms"])
        for section in (False, True):
            times = []
            for _ in range(args.repetitions):
                start = time.perf_counter()
                geometry = rectangular_turns(project, result["coilEnds"], section)
                times.append((time.perf_counter() - start) * 1000)
            writer.writerow([section, project["slots"] * project["turns"], len(geometry) // 3,
                             round(statistics.median(times), 2)])
        return
    if args.progress:
        from examples.motor_workbench.desktop import _worker

        class Receiver:
            def poll(self):
                return False

            def send(self, event):
                kind, data = event
                if kind == "progress":
                    self.updates += 1
                elif kind == "solution":
                    self.torque = data["torque"]
                else:
                    raise RuntimeError(data)

            def close(self):
                pass

        writer.writerow(["samples", "progress", "median_ms", "updates", "torque_Nm"])
        for enabled in (False, True):
            times = []
            project = dict(EXAMPLES["BLDC · external rotor"], samples=180)
            for _ in range(args.repetitions):
                receiver = Receiver()
                receiver.updates = 0
                start = time.perf_counter()
                _worker(receiver, project, False, None, None, report_progress=enabled)
                times.append((time.perf_counter() - start) * 1000)
            writer.writerow([project["samples"], enabled, round(statistics.median(times), 2),
                             receiver.updates, receiver.torque])
        return
    if args.sectors:
        import numpy as np
        from examples.motor_workbench.design import winding
        from examples.motor_workbench.magnetic import Machine

        writer.writerow(["slots", "poles", "full_ms", "sector_ms", "speedup", "max_torque_error_Nm"])
        for slots, poles in ((18, 24), (24, 28), (36, 42)):
            d = design(dict(EXAMPLES["BLDC · external rotor"], nonlinear=True,
                            slots=slots, poles=poles, fillet=.35))
            coils = winding(d)
            timings, results = [], []
            for reduce in (False, True):
                times = []
                for _ in range(args.repetitions):
                    start = time.perf_counter()
                    machine = Machine(d, coils, reduce_sectors=reduce)
                    torque = machine.solve(.037, [12., -8., -4.])[0]
                    times.append(time.perf_counter() - start)
                results.append(torque)
                timings.append(statistics.median(times) * 1000)
            full, sector = timings
            writer.writerow([slots, poles, round(full, 2), round(sector, 2), round(full / sector, 2),
                             np.max(abs(results[0] - results[1]))])
        return
    if args.cycle_speed:
        import numpy as np
        from examples.motor_workbench.design import winding
        from examples.motor_workbench.magnetic import Machine
        from examples.motor_workbench.performance import drive

        writer.writerow(["case", "samples", "individual_ms", "cycle_ms", "speedup", "max_torque_error_Nm"])
        for case, level, samples in (("BLDC", 2, 180), ("Nonlinear", 1, 12), ("Fine", 3, 36)):
            d = design(dict(EXAMPLES["BLDC · external rotor"], mesh=level, samples=samples,
                            nonlinear=case == "Nonlinear"))
            machine = Machine(d, winding(d))
            electrical = (np.arange(samples) + .5) * 2 * np.pi / samples
            cycles = d.poles // 2
            angles = electrical / cycles
            unit, dq = drive(machine, electrical)
            currents = d.current * unit[:, :, None] * np.array([0., .5, 1.])
            currents = np.concatenate((currents, d.current * dq[:, 1, :, None]), axis=2)
            times = []
            torques = np.empty((samples, 4))
            for _ in range(args.repetitions):
                start = time.perf_counter()
                reference = np.array([machine.solve(a, i)[0] for a, i in zip(angles, currents)])
                middle = time.perf_counter()
                for j, result in machine.solve_cycle(angles, cycles, currents, None):
                    torques[j] = result[0]
                times.append((middle - start, time.perf_counter() - middle))
            direct, cycle = np.median(times, axis=0)
            writer.writerow([case, samples, round(direct * 1000, 2), round(cycle * 1000, 2),
                             round(direct / cycle, 2), np.max(abs(reference - torques))])
        return
    if args.iron:
        from examples.motor_workbench.desktop import sheet_point
        project = dict(EXAMPLES["BLDC · external rotor"], samples=36)
        gauges = (.1, .2, .25, .3, .35, .5)
        writer.writerow(["sheets", "full_ms", "one_solve_and_sweep_ms", "max_loss_error_W", "max_efficiency_error_pct"])
        times = []
        for _ in range(args.repetitions):
            start = time.perf_counter()
            full = [analyze(dict(project, lamination=t), False) for t in gauges]
            mid = time.perf_counter()
            reference = analyze(project, False)
            sweep = [sheet_point(reference, t) for t in gauges]
            times.append((mid-start, time.perf_counter()-mid))
        writer.writerow([len(gauges), *(round(1000 * statistics.median(x), 3) for x in zip(*times)),
                         max(abs(r["losses"]["steel"] - q[1]) for r, q in zip(full, sweep)),
                         max(abs(r["efficiency"] - q[-1]) for r, q in zip(full, sweep))])
        return
    if args.angles:
        from examples.motor_workbench.desktop import charts, interactive
        project = interactive(EXAMPLES["BLDC · external rotor"])
        writer.writerow(["step_deg", "samples", "median_ms", "field_frames", "field_MiB", "torque_Nm"])
        for n in (36, 180, 360, 720):
            durations = []
            for _ in range(args.repetitions):
                start = time.perf_counter()
                result = analyze(dict(project, samples=n), False)
                charts(result)
                durations.append((time.perf_counter() - start) * 1000)
            frames = result["frames"]
            memory = sum(f[k].nbytes for f in frames for k in ("stator", "rotor", "gap"))
            writer.writerow([360 / n, n, round(statistics.median(durations), 2), len(frames),
                             round(memory / 1024**2, 2), result["torque"]])
        return
    if args.volume:
        writer.writerow(["grid", "nonlinear", "median_ms", "cells", "iterations", "residual", "axial_peak_T",
                         "stator_above_knee_pct", "rotor_above_knee_pct"])
        for grid, nonlinear in ((1, False), (2, False), (1, True)):
            durations = []
            for _ in range(args.repetitions):
                start = time.perf_counter()
                r = analyze(dict(EXAMPLES["BLDC · external rotor"], samples=12, magnetic3D=True, grid3D=grid, nonlinear=nonlinear), False)
                durations.append((time.perf_counter()-start)*1000)
            v = r["magnetic3D"]
            writer.writerow([grid, nonlinear, round(statistics.median(durations), 2), v["cells"], v["iterations"],
                             v["residual"], v["axialPeak"], r["saturation"]["stator"]["maxPct"],
                             r["saturation"]["rotor"]["maxPct"]])
        return
    if args.dq:
        writer.writerow(["drive", "advance_deg", "median_ms", "Id_A", "Iq_A", "Kt_Nm_A", "Ktq_Nm_A", "Iq_only_Nm_A"])
        for drive, advance in (("six", 0.), ("sine", 0.), ("sine", 30.)):
            durations = []
            for _ in range(args.repetitions):
                start = time.perf_counter()
                c = analyze(dict(EXAMPLES["BLDC · external rotor"], drive=drive, advance=advance), False)["constants"]
                durations.append((time.perf_counter() - start) * 1000)
            writer.writerow([drive, advance, round(statistics.median(durations), 2),
                             c["idMean"], c["iqMean"], c["kt"], c["ktQ"], c["ktQOnly"]])
        return
    if args.picker:
        topics = ["Poles", "Winding factor", "Symmetry", "Winding repeats", "Hz", "Order"]
        timings = []
        for _ in range(args.repetitions):
            draft = SectionDraft(vars(design({})))
            _rank_poles.cache_clear()
            _mesh_error.cache_clear()
            _pole_help.cache_clear()
            start = time.perf_counter()
            for name in SECTIONS:
                settings = (name, 12, 14, 1, True, 2400., 2)
                project, info = draft.preview(*settings)
                draft.edit(project, "mouth", info["dimensions"]["mouth"][0] * .95)
                project, _ = draft.preview(*settings)
            edited = time.perf_counter()
            for poles in range(2, 65, 2):
                for topic in topics:
                    pole_help(project, topic, poles)
            timings.append([(edited-start) / len(SECTIONS),
                            (time.perf_counter()-edited) / (32*len(topics))])
        picker, help_time = map(statistics.median, zip(*timings))
        writer.writerow(["sections", "select_and_edit_ms", "tooltip_us"])
        writer.writerow([len(SECTIONS), round(picker*1000, 3), round(help_time*1e6, 3)])
        return
    if args.poles:
        base = vars(design(dict(section="Classic shoe", mesh=1)))
        projects = [dict(base, slots=n) for n in range(3, 73)]
        timings = []
        for _ in range(args.repetitions):
            _rank_poles.cache_clear()
            _mesh_error.cache_clear()
            start = time.perf_counter()
            results = [pole_table(p) for p in projects]
            cold = time.perf_counter()
            for project in projects:
                pole_table(project)
            timings.append([cold - start, time.perf_counter() - cold])
        writer.writerow(["slot_counts", "rows", "recommended_counts", "cold_ms_per_table", "cached_us_per_table"])
        cold, cached = [statistics.median(x) / len(projects) for x in zip(*timings)]
        writer.writerow([len(projects), sum(len(r[0]) for r in results), sum(r[2] for r in results),
                         round(cold * 1000, 3), round(cached * 1e6, 3)])
        return
    if args.drawing:
        from examples.motor_workbench.tests.motor_fixture import motor_drawing
        from examples.motor_workbench.cad import Preview
        from examples.motor_workbench.wires import SHAPES, coordinates, pack
        with tempfile.TemporaryDirectory() as root:
            export = Path(root) / "drawings" / "motor"
            export.mkdir(parents=True)
            motor_drawing(export)
            (export / "outline.dxf").write_text("0\nARC\n0\nEOF\n")
            (export / "Shaft_Components_Shaft.stl").write_bytes((export / "Rotor_Lamination.stl").read_bytes())
            writer.writerow(["cross_section", "solids", "strand_triangles", "nested_folder_ms", "resize_ms", "slot_pack_ms",
                             "wire_preview_ms", "wire_solve_ms", "Nm", "fill_pct"])
            for shape in SHAPES:
                samples = []
                for _ in range(args.repetitions):
                    start = time.perf_counter()
                    model = Preview(root, vars(design({})))
                    model.inputs.update(wireShape=shape, diameter=.7, wireWidth=.7, wireHeight=.55,
                                        terminalR=200. if shape != 'Round' else 0., samples=36)
                    read = time.perf_counter()
                    model.resize("stack", 24.)
                    model.resize("rotorStack", 18.)
                    model.resize("yoke", 7.5)
                    model.resize("back", 4.5)
                    resized = time.perf_counter()
                    project = model.project()
                    pack(design(project), coordinates(model.slot_edges)[0])
                    packed = time.perf_counter()
                    surfaces, _ = model.buffers(0, 0, 0., True)
                    rendered = time.perf_counter()
                    result = analyze(project, False)
                    samples.append((read-start, (resized-read)/4, packed-resized, rendered-packed,
                                    time.perf_counter()-rendered))
                writer.writerow([shape, len(model.parts), int((surfaces[:, 10] >= 8).sum()//3),
                                 *(round(statistics.median(x)*1000, 3) for x in zip(*samples)),
                                 result["torque"], result["fill"]])
        return
    if args.cad:
        from examples.motor_workbench.tests.motor_fixture import motor_step
        from examples.motor_workbench.cad import Preview
        samples = []
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "motor.step"
            roles = motor_step(path)
            for _ in range(args.repetitions):
                _rank_poles.cache_clear()
                _mesh_error.cache_clear()
                start = time.perf_counter()
                for name in SECTIONS:
                    preview(vars(design(dict(section=name))))
                catalog = time.perf_counter()
                model = Preview(path, vars(design({})))
                for i in (0, 12, 24, 34):
                    model.index = i
                    model.assign(roles[i], True)
                project = model.project()
                read = time.perf_counter()
                result = analyze(project, False)
                solved = time.perf_counter()
                samples.append([catalog-start, read-catalog, solved-read])
        writer.writerow(["solids", "catalog_ms", "preview_ms", "cad_solve_ms", "Nm", "Km", "Ke"])
        writer.writerow([len(roles), *(round(statistics.median(x)*1000, 3) for x in zip(*samples)),
                         result["torque"], result["constants"]["km"], result["constants"]["ke"]])
        return
    if args.rayrai:
        from examples.motor_workbench.desktop import Session, native_module

        class FrameTimer(Session):
            def poll(self):
                now = time.perf_counter()
                if self.previous is not None:
                    self.times.append((now - self.previous) * 1000)
                self.previous = now

        module, font = native_module()
        session = FrameTimer(next(iter(EXAMPLES.values())), True)
        writer.writerow(["view", "projection", "frames", "median_ms"])
        with tempfile.TemporaryDirectory() as directory:
            for projection in ("perspective", "orthographic"):
                session.orthographic = projection == "orthographic"
                session.previous = None
                session.times = []
                module.run(session, font, "assembly", args.repetitions + 4,
                           str(Path(directory) / (projection + ".png")))
                writer.writerow(["Rayrai assembly", projection, args.repetitions,
                                 round(statistics.median(session.times[-args.repetitions:]), 3)])
        return
    writer.writerow(["design", "level", "median_ms", "triangles", "tetrahedra", "Nm",
                     "cogging_pp_Nm", "required_V", "peak_C"])
    designs = EXAMPLES
    if args.sections:
        designs = {k: dict(section=k, slots=15, poles=16, drive="six") for k in SECTIONS}
    for name, template in designs.items():
        for level in ([1, 2, 3] if name == "BLDC · external rotor" else [1]):
            durations = []
            for _ in range(args.repetitions):
                mesh.cache_clear()
                start = time.perf_counter()
                result = analyze(dict(template, mesh=level))
                durations.append((time.perf_counter() - start) * 1000)
            triangles = sum(len(result.get(k, {}).get("triangles", [])) for k in ("stator", "rotor"))
            heat = result.get("thermal", {})
            writer.writerow([name, level, round(statistics.median(durations), 2), triangles,
                             heat.get("tetrahedra"), result["torque"], result.get("cogging"),
                             result["volts"], heat.get("peak")])
        if not args.all and not args.sections:
            break


if __name__ == "__main__":
    main()
