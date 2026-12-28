"""RaiSim Motor Workbench for Rayrai and batch analysis."""
import argparse
import json
from pathlib import Path
import subprocess

from .cad import EXTENSIONS
from .design import EXAMPLES
from .performance import analyze
from .sections import SECTIONS


def encode(data):
    return json.dumps(data, allow_nan=False, separators=(",", ":"),
                      default=lambda x: x.tolist()).encode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--solve", type=Path, help="Solve a project JSON file in batch mode")
    group.add_argument("--template", metavar="SECTION", help="Solve a stator section in batch mode")
    group.add_argument("--example", choices=EXAMPLES, help="Solve a complete motor example")
    parser.add_argument("--section", choices=SECTIONS, help="Set a stator section independently of counts")
    for key in ("slots", "poles", "span"):
        parser.add_argument("--" + key, type=int)
    group.add_argument("--open", type=Path, help="Open a project, motor drawing folder or STEP/IGES assembly in Rayrai")
    parser.add_argument("--output", type=Path, help="Batch output JSON file")
    parser.add_argument("--magnetic-3d", type=float, metavar="DEGREES", help="3D field near this electrical angle")
    parser.add_argument("--nonlinear", action="store_true", help="Solve the steel saturation model")
    parser.add_argument("--no-heat", action="store_true", help="Skip the tetrahedral study")
    parser.add_argument("--view", choices=["assembly", "field", "thermal", "map", "volume"], default="assembly")
    parser.add_argument("--frames", type=int, default=0, help="Close after N native frames")
    parser.add_argument("--capture", type=Path, help="Save the final native frame as PNG")
    args = parser.parse_args()
    if args.frames < 0:
        parser.error("--frames must be nonnegative.")
    try:
        path = (args.solve or args.open).expanduser() if args.solve or args.open else None
        section = args.section
        example = args.example
        if args.template in EXAMPLES:
            example = args.template
        elif args.template:
            if section or args.template not in SECTIONS:
                parser.error("Choose one stator section from --help.")
            section = args.template
        data = (path if args.open and (path.is_dir() or path.suffix.lower() in EXTENSIONS) else
                json.loads(path.read_text(encoding="utf-8")) if path else
                EXAMPLES[example or next(iter(EXAMPLES))])
        overrides = {k: v for k, v in dict(section=section, slots=args.slots, poles=args.poles,
                                           span=args.span).items() if v is not None}
        if overrides:
            if (not isinstance(data, dict) or data.get("cad") is not None or
                    data.get("kind") in ("dc", "induction")):
                parser.error("Use section and count overrides with a parametric field model.")
            data = data | overrides
        if args.nonlinear or args.magnetic_3d is not None or args.view == "volume":
            if not isinstance(data, dict):
                parser.error("Assign the imported solids first, then use a saved project.")
            data = data.copy()
            if args.nonlinear:
                data["nonlinear"] = True
            if args.magnetic_3d is not None or args.view == "volume":
                data.update(magnetic3D=True, angle3D=args.magnetic_3d if args.magnetic_3d is not None
                            else data.get("angle3D", 0.))
        if args.solve or args.template or args.example:
            results = analyze(data, not args.no_heat)
            if args.output:
                args.output.write_bytes(encode(results))
            keys = ("torque", "shaft", "input", "efficiency", "losses", "constants", "saturation", "warnings")
            report = {k: results[k] for k in keys if k in results}
            if "ironLoss" in results:
                report["ironLoss"] = {k: v for k, v in results["ironLoss"].items() if k != "curve"}
            if "magnetic3D" in results:
                report["magnetic3D"] = {k: v for k, v in results["magnetic3D"].items() if isinstance(v, (int, float, str))}
            print(encode(report).decode())
        else:
            from .desktop import interactive, run
            if not path:
                data = interactive(data)
            if args.output:
                parser.error("Use --solve, --template or --example with --output.")
            run(data, not args.no_heat, args.view, args.frames or (5 if args.capture else 0),
                str(args.capture or ""))
    except (ValueError, TypeError, OSError, RuntimeError, OverflowError, subprocess.SubprocessError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
