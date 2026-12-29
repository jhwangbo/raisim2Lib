# Motor Workbench

Build the C++20 example from the raisim2Lib root with CMake 3.18 or newer.
It uses the SDK's RaiSim, Rayrai, SDL2, Eigen and fonts. On Linux use Clang 20.

```sh
cmake -S examples/motor_workbench -B build-motor -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=clang++-20
cmake --build build-motor --config Release -j12
./build-motor/motor_workbench
```

On macOS or Windows omit the compiler flag and use your platform's C++20
compiler. On Windows with SDL2 from vcpkg, pass
`-DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake`.
For multi-configuration generators look in the Release directory.
Use the SDK environment setup for shared libraries. If you extracted this
example separately, add `-DRAISIM_SDK=/path/to/raisim2Lib` when configuring.
The executable also accepts `RAISIM_SDK` at runtime for fonts and the
`raisim_fem_mesher` CAD reader. Set `RAISIM_FEM_MESHER` to override the reader.

## Using the workbench

The default machine is an external-rotor brushless motor. Use **Templates**
to pick a slot profile, **Examples** to load a complete machine, then
**Solve design** to update the field and charts. **File** saves editable
projects, solution JSON, CSV tables and eligible actuator XML. Drop a STEP
or IGES file, a folder of binary STL motor parts, or a project into the window.
CAD projects include the assigned cross-section. Import the assembly again
to change the section plane or solid assignments. For a drawing, keep the
four STL groups together in a single folder. Mixing active groups from
multiple folders is rejected. Older projects that only reference a CAD
path need a fresh import to store their measured section.

```sh
./build-motor/motor_workbench --list
./build-motor/motor_workbench --open motor.json
./build-motor/motor_workbench --view field --capture field.png
./build-motor/motor_workbench --example "BLDC · external rotor" --mesh 2 --samples 180 --output solution.json
./build-motor/motor_workbench --solve motor.json --no-heat
./build-motor/motor_workbench --benchmark 3 --mesh 2 --samples 180
ctest --test-dir build-motor -C Release -j12 --output-on-failure
```

Use just one of `--open`, `--solve`, `--template` or `--example`. Open CAD
interactively, assign solids and save the project before running batch solves.
Use a separate output name for the solution and a .png name for screenshots.
To exercise all five native views, configure with `-DMOTOR_UI_TESTS=ON` and
run CTest in an OpenGL environment. CTest runs those views serially.

Batch runs need no display. The benchmark reports wall time per solve with
one solver thread. Match the mesh level, cycle samples, thermal and nonlinear
settings before comparing timings. For imported geometry the mesh classifies
triangles using their centroids. Thin features need particular care. Verify
mesh and sample convergence before using predicted performance. The thermal
model extrudes a stator sector and omits the rotor and detailed end turns.

## WebAssembly

`Sources.cmake` lists the shared C++ analysis, session, geometry, plotting
and Rayrai UI sources. The RaiSim browser build compiles them with Emscripten
and calls `runMotorWorkbench`. The desktop executable calls the same interface
from `main`. Both run the analysis locally. The browser adapter in
`web/motor.mjs` handles file selection, downloads, fonts, screenshots and
delivery of CAD surfaces from the SDK's WebAssembly mesher.
Open **Web tools → Motor Workbench** on the documentation site. The
**Source code** link downloads this example. Extract it at the SDK root.

See the [workbench guide](../../docs/sections/MotorWorkbench.md) for the
model assumptions, input files and controls.
