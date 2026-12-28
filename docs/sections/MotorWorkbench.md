<script setup>
import BrowserTool from '../.vitepress/theme/components/BrowserTool.vue'
</script>

# Motor Workbench

Design a radial-flux machine, inspect its field over an electrical cycle and
estimate drive limits and stator temperature. The local workbench also exports
a simplified [RaiSim actuator](./Actuators.md) for robot simulation.

![External-rotor BLDC assembly in the native Rayrai Motor Workbench](../../rsc/docs/image/motor_workbench.png)

<BrowserTool tool="motor" title="Motor Workbench" />

## Run in the browser

Open the workbench from this page or from [Web tools](./Web.md). A recent
Chrome or Edge browser with GPU acceleration works best. The first visit
loads Rayrai, Python, NumPy and SciPy. The same controls, field solver
and geometry code run locally on both platforms. The browser opens with
the magnetic study. Enable **Heat → 3D thermal solve** for a template
before solving to include temperature.

On a phone, tap **Design** to open the inspector and **View motor** to
return to the model. The menu beside **Design** switches between the
assembly, flux density and other available views. Drag to orbit and pinch
to zoom. In a short landscape window, **Chart** opens a full-screen plot
and **Motor** returns to the model.

<div style="display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 12px; max-width: 540px">
  <img src="../../rsc/docs/image/motor_workbench_phone.png" alt="Portrait view of the motor, playback controls and torque chart" loading="lazy" />
  <img src="../../rsc/docs/image/motor_workbench_phone_slots.png" alt="Stator slot selector in the phone design panel" loading="lazy" />
</div>

Choose **Folder** beside **Templates** and select your motor directory.
Use **CAD** for one STEP or IGES file and **File → Open** for a saved
JSON project. The browser can read the files in the directory you select.
**File → Project** downloads your choices. When you reopen a CAD project,
choose the original geometry again so the workbench can verify it and
restore your dimensions. Keep the original files. The geometry stays on
your device.

## Launch on desktop

The example lives in `examples/motor_workbench` in raisim2Lib. The browser and
desktop versions share the Python solvers and the C++ Rayrai interface.
The source download includes both versions. To use it with an existing SDK,
extract the archive at the SDK root or set `RAISIM_SDK` to the SDK directory.

Run these commands from the root containing `examples`, using Python 3.10 or
newer in a virtual environment.

```sh
python -m pip install -r examples/motor_workbench/requirements.txt
python -B -m examples.motor_workbench
```

The command opens a native Rayrai window. It requires a desktop OpenGL context,
CMake 3.20+, a C++20 toolchain (Clang 20 on Linux), Python development headers
and the SDK with Rayrai, SDL2 and bundled nanobind.
The controls use [Uicons by Flaticon](https://www.flaticon.com/uicons).
The launcher builds the renderer in the user cache. Set `RAISIM_MOTOR_BUILD`
to use a prebuilt native module from the same Python environment.

All data stays local. The window runs the solver in a separate single-threaded
process when you change the design. You can orbit the last solution while the
new one runs. **Cancel** discards pending results. The current mesher or
solver step may finish before cancellation completes.

The 3D thermal study invokes `raisim_fem_mesher` in deterministic mode. Set
`RAISIM_FEM_MESHER` to the absolute executable path to override discovery.
The tool checks the SDK's `raisim/bin` directory and then PATH.
To run only the electromagnetic
study, clear **Heat → 3D thermal solve** and solve again.

## Choose a geometry source

**Templates** opens a library of 30 stator sections. Each template defines
one repeating slot with the adjacent tooth sides. The left sketch shows
one pitch unrolled, with copper in orange and iron in grey. The circular
preview repeats that section around the machine.

1. Choose a section, for example **Classic shoe**, **Open radial** or
   **Pear pocket**. Switch between **Inrunner** and **Outrunner** to move
   the rotor inside or outside the stator.
2. Open **Stator slots**. Pick any count from 3 to 72 in the grid.
   Teal numbers support a three-phase layout for at least one pole count.
   Select the coil span and mesh level below the grid. Switching stator
   sections preserves these settings.
3. Click any cell in a **Pick rotor poles** row. The table lists all
   even counts from 2 to 64 with recommendations in teal at the top.
   Pink marks the selected row. Changing the pole count preserves slots
   and coil span. Hover over an amber row marked **!** for the reason
   the solver cannot run. A dash means the winding factor is unavailable.
   Mesh limits can prevent a solve even when the winding factor is known.
4. **Apply and solve** updates the design and runs the study. **Apply to
   editor** keeps the inputs for further editing, even when the winding
   needs changes. Until the next successful solve, the main viewport
   continues to show the previous result.

The field solver requires even poles, a balanced three-phase winding
and a span that produces a fundamental. Switched reluctance uses 6/4 or
integer multiples with span 1. Reduce mesh level for large counts if the
air-gap reduction exceeds the memory budget.

![Stator section picker comparing four pole counts for 24 slots](../../rsc/docs/image/motor_workbench_catalog.png)

### Edit the section in millimetres

Drag a value beside the drawing, or Ctrl+click it to type an exact
measurement. Hover over a value to see what it measures and its range.
The section and circular preview update together. The flat drawing
shows the proportions of one slot pitch. Read the dimension labels for
the physical sizes.

Mouth, body and floor widths are arc lengths measured at the air gap,
end of the shoulder and slot root respectively. Changing the slot pitch
adjusts the stator radius and keeps the slot count. Changing radius,
depth or slot count rescales related dimensions to preserve the profile
proportions. Set these first, then fine-tune the opening and fillet.

**Reset dimensions** restores the selected profile and the motor sizes
from when you opened the picker. **Cancel** discards the draft. After
you apply an edited profile, reopening **Templates** restores its
measurements.

### Compare pole counts

The **Shape** panel has the same slot grid and pole table. Changing
slots leaves the pole count alone. On a custom profile, if the root
fillet becomes too large, the editor reduces it to fit and reports the
new radius. Named sections scale the fillet with the slot pitch.

![Stator slot dropdown with all counts from 3 to 72](../../rsc/docs/image/motor_workbench_dropdown.png)

Hover over a column heading for an explanation using the selected
motor. Hover over a value for a worked example using that row's pole
count. This lets you compare winding factor, symmetry, winding repeats,
frequency and order without changing your selection.

![Winding factor for a 12-slot, 14-pole motor with a one-slot coil span](../../rsc/docs/image/motor_workbench_help.png)

For a three-phase AC winding the menu recommends up to four choices
that pass the winding, geometry and mesh checks. The ranking uses a
fundamental winding factor of at least 0.80 and a coil span of 0.5–1.5
pole pitches. Among counts within 0.025 of the best remaining factor,
it prefers more geometric sectors, then more winding repeats, then
higher winding factor and finally fewer poles. These thresholds are
design heuristics. For example, at 24 slots and span 1, 20 and 28 poles
give four sectors and kw ≈ 0.933. They rank above 22 and 26 poles with
two sectors and kw ≈ 0.949.

**Examples** contains 33 complete motor projects including the compact fan,
gimbal, wheel hub, robot joint and spindle. Selecting one replaces all
parameters. The two circuit studies and imported solids have no editable
stator profile. Opening a section from those studies starts a new BLDC
design when you apply it.

| Column | How to use it |
| --- | --- |
| Span | A one-slot coil keeps end turns short. Check current density after winding. |
| Hz | PM machines have rpm × poles / 120 electrical Hz. The switched reluctance column uses rotor tooth passages per second. |
| kw | A larger [fundamental winding factor](https://www.emetor.com/glossary/winding-factor/) increases coupling. Check harmonics and voltage separately. |
| Symmetry | The greatest common divisor of slots and poles counts [repeating geometric sectors](https://info.ornl.gov/sites/publications/files/Pub26250.pdf#page=142). |
| Winding repeats | The greatest common divisor of slots and pole pairs counts [repeats preserving polarity](https://www.emetor.com/glossary/number-of-winding-symmetries/). |
| Order | For periodic PM designs the least common multiple of slots and poles gives nominal cogging periods per mechanical turn. Use the solved torque waveform for amplitude. |

For example, 12 slots and 10 or 14 poles both give a one-slot winding
factor near 0.933. At 2400 rpm the 10-pole motor runs at 200 electrical Hz
and the 14-pole at 280 Hz. Their cogging orders are 60 and 84. Compare
voltage, loss, torque and harmonics before selecting one. For winding
background see [the fractional-slot winding study](https://arts.units.it/bitstream/11368/2958612/4/2958612_IEEE%20TEC%202019-PostPrint.pdf).

In **Shape → Tooth shoe and root**, set the opening as a percentage of
slot body width, shoe and shoulder depths as percentages of the total
slot depth, and root fillet in mm. Floor width sets the width at the yoke
as a percentage of pitch. Zero follows the body width. Positive wall bow
widens the pocket in the middle. A section template scales the root fillet
to fit the slot pitch and depth. Editing the profile dimensions directly
turns it into a custom section with a fixed fillet in mm.
The opening above the copper is air.
The shoulder widens into the winding pocket and the fillet blends into
the yoke. These dimensions affect mesh boundaries, available wire area,
resistance and thermal material assignment. The rotor root fraction
controls the taper away from the gap.

### Motor-CAD drawing folders

Click **Folder** beside **Templates** and select the export directory.
The workbench looks for a complete drawing in that directory first,
then searches up to three subfolder levels for a single motor. If there
are several drawings, choose the specific motor folder. A directory with
one STEP or IGES assembly and no complete STL drawing opens the
[solid assignment view](#step-and-iges).

On desktops without a system folder picker, navigate to the directory
in the workbench and click **Open selection**. You can also drop the
directory onto the window or run
`python -B -m examples.motor_workbench --open "motor drawing"`.
Keep the exported binary STL files in millimetres in the same coordinate
system, with the shaft along Z. Provide one file for each active region.

| File | Interpretation |
| --- | --- |
| Stator_Lamination.stl | Stator iron, initial axis and active length from the bounding box |
| Rotor_Lamination.stl | Rotor iron and initial rotor stack length |
| Rotor_Magnet.stl | One disconnected solid per magnetic pole |
| Stator_Stator_Slot_Area.stl | One disconnected winding volume per slot |

The reader splits disconnected components at shared vertices and detects
slots, poles, rotor layout, stack lengths and air gap. Expand
**Setup → Detected files and dimensions** to see which files supplied
the four active regions. Where available, it also shows shaft diameter
and length, mounting plate dimensions, end winding heights and DXF
entity counts and units. These references stay outside the field solve.
**Solids** lets you review and change
assignments, center and section plane. Dimensions depend on the
STL tessellation. The indicated radial clearance is the difference
between the limiting radii of the assembled parts.

**Setup** has editable starting values for a three-phase star winding.
Set turns, span, additional wire length at each end, current, bus voltage
and speed. Choose six-step or sinusoidal commutation. Review **Wire size**
and **Materials** before **Solve CAD section**. STL files do not specify
turns, bare wire diameter, material grades or the operating point. These
start as estimates. Save the project as `motor.json` beside the four
STLs to restore your settings when you select that folder again.
The workbench verifies the geometry fingerprint before applying them.

### Resize a motor after import

Open **Setup → Dimensions** for a drawing folder. For STEP or IGES, assign
both iron cores first. Drag a value or Ctrl+click to type millimetres.
The assembly preview updates as you edit. Hover over a field to compare
the current value with the file measurement.

![Independent stator and rotor stack lengths in the import preview](../../rsc/docs/image/motor_workbench_dimensions.png)

After a solve or when reopening a project, use **Edit → Shape**. Choose
**Live preview and solids** to see changes before solving, or **Solve
design** to update the field, performance and assembly. **Reset to file**
restores the measured dimensions. Save with **File → Project**. The
project stores your edits and rebuilds the geometry from the original
files each time. Keep those files at the saved path.

| Dimension | What changes |
| --- | --- |
| Stator stack | Axial length of the stator and straight winding sides about the stator midplane |
| Rotor stack | Axial length of the rotor and magnets about the rotor midplane |
| Stator yoke | Radial iron behind the winding pockets, with the slot walls fixed |
| Rotor back iron | Radial iron behind the poles, with the magnet seats fixed |
| Stator gap radius | Radius of the stator face and the corresponding rotor position at constant nominal gap |
| Nominal air gap | Radial separation of the two faces. The minimum clearance depends on the surface facets. |
| Slot depth | Distance from the stator face to the winding pocket floor. Check wire fit again. |
| Magnet thickness | Radial pole depth. The iron follows the magnet base. |

Radial editing requires identifiable concentric layers with surface
magnets and winding pockets. The controls reshape the imported surface
mesh. For profiles without those layers, including buried magnets, use
the two axial controls. Inspect the section and clearance after large edits.

The 2D magnetic model uses the axial overlap for torque and back EMF.
For example, centered stacks of 24 and 18 mm have 18 mm of overlap.
Resistance uses the full stator length and rotor inertia uses the full
rotor length. The 2D cycle excludes axial fringing. In a template, **Match
stacks** links the rotor length to the stator length. Editing the rotor
length independently breaks the link.

### Wire size and placement

Open **Edit → Wire size** or choose **Wire size** in an import preview.
Choose **Cross-section** and enter bare dimensions for one strand in mm.

| Choice | Dimensions | Bare area per strand |
| --- | --- | --- |
| Round | Diameter d | πd²/4 |
| Square | Width w | w² |
| Rectangular | Tangential width w and radial height h | wh |
| Slot fill | Percentage of the available winding area | Uniform current over the slot |

Editing a wire dimension, insulation or strand count activates the last
selected wire shape. Insulation adds to both sides of each dimension.
For example, 0.80 mm wire with 0.035 mm insulation on each side has
an outside diameter of 0.87 mm. The sketch updates as you type.
For STEP and IGES files, assign the slot winding solids before opening
**Wire size**. In CAD previews, the assembly shows every packed strand
in its own slot. Orange marks outgoing wires and teal marks returns.
**Mesh** shows the strand outlines. **Coils** hides or shows the winding.
Open **Solids** to inspect the original winding blocks.

The wire surfaces follow the selected cross-section through the axial
extent of each winding solid. Insulation appears as a rim around each
bare conductor. The straight strands assume constant slot geometry
along the axis. Axial bends and end-turn routing are excluded.
After a solve, wire edits update the assembly preview. Solve again to
refresh the field, section mesh and results.

Set turns per coil, wire grade and slot liner clearance in the same tab.
Choose **Solve design** or **Solve CAD section** to recompute the results.
The slot sketch shows the outgoing coil side in orange and the return
in teal. The top faces away from the shaft in both rotor layouts.

#### Measured terminal resistance

Under **Terminal resistance override**, enter the DC resistance between two
motor leads in **Terminal R** (mΩ). Set **Measured at** to the winding
temperature when you took the reading. For a balanced star winding a
200 mΩ reading at 20 °C gives 100 mΩ per phase at 20 °C. The workbench
uses the wire material's resistance slope to convert the measurement to
20 °C and then to the operating temperature. **Results** shows both
terminal and phase resistance. Select **Use calculated resistance** or
enter zero to restore the estimate from conductor area, length and resistivity.

**Calculated at** shows the estimated resistance between those same leads.
It updates as you edit the wire size, material and winding geometry. It uses
20 °C by default and the measurement temperature when an override is active.
For example, enter 130 mΩ at 25 °C to compare the measured and calculated
terminal resistances at 25 °C. **Phase R at 20 °C** shows the phase value
derived from your measurement.

The override stays active through wire edits. It changes copper loss,
voltage drop, motor constant, L/R, and the thermal and startup calculations
where available. It does not rescale electromagnetic torque for a fixed
imposed current. Save the project to retain the measurement.

![Rectangular wire packing and terminal resistance override in an imported stator](../../rsc/docs/image/motor_workbench_wire.png)

#### Wire placement

Round wires support square and staggered grids. Square and rectangular
strands use aligned rows oriented to each slot. **Left first** winds the outgoing
conductors against the left tooth and the return conductors against the
right tooth. **Right first** reverses the assignment. **Inner first**
and **Outer first** start at the radial edges instead.

With both shifts at zero, the first layer follows each slot wall.
The insulated strand clears the wall by the liner thickness.
For flat wires, the fit check includes the corners and sloping walls. Subsequent layers build inward. A staggered layer
starts half a wire pitch along the wall from the previous layer.
Any unused space remains between the two coil sides.

A shift along the wall moves both rows. A shift across the slot moves
the trailing coil side by the specified distance. For example, a positive
tangential shift in **Left first** moves the left side to the right and
keeps the right side against the liner.
Set both shifts to zero to restore contact on both sides. The preview
sketch shows one slot. The assembly and solver check every assigned slot. A layout that fails the
grid check may fit with a different arrangement.

The solver uses the bare cross-sectional area of all parallel strands
to compute resistance, current density and conductor fill. It divides
current equally among parallel strands. For CAD motors, the planar
mesh follows the bare conductor boundary with 8, 12 or 16 segments
at mesh levels 1, 2 or 3. Flat wires retain their four corners. The solver distributes each strand's current over its
triangles in proportion to area. A 1 nm radial tolerance separates
touching bare conductors in the mesh. Choose **Assembly → Section →
Mesh** to inspect the elements. The 3D field grid samples the section
at cell centers and can miss thin wires. It projects the winding currents
onto cells within each slot. Template motors use line currents at strand
centers. Insulation and the liner affect fit. Skin and proximity losses and individual strand temperatures are
outside the model. Select **Slot fill** to specify a fill
percentage and distribute current uniformly over the slot.

### STEP and IGES

Choose **CAD**, drag a local file onto the window or use
`python -B -m examples.motor_workbench --open motor.step`. The RaiSim
mesher reads STEP, STP, IGES and IGS solids. The assembly view displays
the native surface tessellation with a requested tolerance of 0.01 mm.
Imported geometry is never fitted to a template.

1. Align the rotation axis with Z in CAD. Set X and Y to its coordinates
   in mm and Z to a section through the active stack. Assigning stator
   iron initializes the section and length from its bounding box.
2. Select solids in the list. The preview highlights the current part in
   amber. Hover over a solid to read its ID. **Assign similar solids**
   groups by surface area, axial length and radial location. Inspect the
   assignments and clear this option for individual corrections. To copy
   a role to matching solids later, enable the option and select the same
   role again.
3. Assign **Stator iron**, **Rotor iron**, one **Slot winding** block per
   slot, and one **Magnet** per pole. Use **Ignore** for inactive parts.
   The winding block represents a slot with a fill factor, including both
   coil sides. Subtract pockets from steel so regions do not overlap.
4. Set both stack lengths and coil span. Enable six-step commutation or
   clear the checkbox for sinusoidal drive, then **Solve CAD section**. Review the
   inferred gap and layout. Use **Wire size**, **Materials** and **Drive**
   to set physical inputs, then solve again.
5. Save the input project to keep the source path, file digest, assignments
   and properties. Reimport changed files so old solid IDs cannot silently
   apply to different parts. **Live preview and solids** reopens the assignments.

![Rayrai CAD assignment preview with 12 winding blocks and 10 magnets](../../rsc/docs/image/motor_workbench_cad.png)

The electromagnetic calculation uses the intersections of the assigned
solids with the selected plane. Its planar mesh recovers the contour
segments and fills the remaining space with air. Two circular traces
in the radial clearance couple stator and rotor. The model requires a
concentric radial-flux PM machine with evenly spaced winding blocks and
alternating radially magnetized poles. The rotor must repeat every pole
pair. In fill mode the narrowest slot determines wire size. The 2D cycle omits axial skew and end effects. Use the
3D magnetic study to estimate fringing for a constant section. The template thermal study is
disabled for imported assemblies.

### Material data

**Materials** provides seven permanent magnet, five wire and five iron
presets. Open **Edit properties** to enter measured data. The iron set
applies to both cores. Winding temperature and magnet temperature remain
separate operating inputs. A warning appears if the magnet exceeds its
rating. Presets are engineering estimates. Confirm grade, processing and
temperature with the supplier. Useful references include
[Arnold's NdFeB grades](https://www.arnoldmagnetics.com/products/neodymium-iron-boron-magnets/),
[Kanthal 1350 aluminum wire](https://www.kanthal.com/en/products/datasheets/material-datasheets/wire/conductive-wire/1350-aluminum/),
[ASM thermal properties for wrought aluminum](https://materialsdata.nist.gov/bitstream/handle/11115/179/Properties%20of%20Wrought%20Aluminum.pdf?sequence=3#page=5),
[Copper Development Association alloy data](https://alloys.copper.org/alloy/C10200)
and [thyssenkrupp electrical steel data](https://www.thyssenkrupp-steel.com/en/products/electrical-steel/electrical-steel-non-grain-oriented/powercore-a/powercore-a.html).
Batch inputs may specify `"magnet": "NdFeB · N42"`,
`"copper": "Annealed copper · 100% IACS"` or
`"iron": "Low-loss silicon steel"`. Explicit numerical keys take
precedence. Saved projects store the numerical values.

### Stator iron loss

For a template or an imported motor, open **Materials → Stator iron loss**.
Enable **Laminated steel** and enter **Sheet thickness** in millimetres.
For 0.20 mm steel, enter `0.20`. The stack length stays fixed.
Select the grade first. Changing grade resets the loss calibration and
keeps the sheet thickness you entered.

Open **Iron loss data** and enter the supplier's specific loss at 1 T and
50 Hz. **Reference sheet** is the thickness used in that test.
**Eddy share at 50 Hz** is the percentage of that rating attributable to
eddy currents. If your rating already applies to your actual thickness,
set both thickness fields to that value. A single W/kg measurement cannot
determine the split. The default 0.35 mm reference and 35% eddy share are
estimates. A rating at another frequency or peak flux needs conversion
or a fitted loss curve. The soft magnetic composite preset disables
sheet scaling.

![Sheet thickness and reference steel inputs](../../rsc/docs/image/motor_workbench_iron.png)

Choose **Solve design** and open **Results → Iron loss · stator** to see
watts, W/kg, active steel mass and electrical frequency. The heat study,
efficiency map and power balance use this estimate. The result excludes
rotor iron, magnet and switching losses. In the bottom chart choose
**Iron loss vs sheet** to compare gauges at the solved speed and current.
For a table with efficiency, use **Sweep → lamination** and export its CSV.
The comparison reuses one field solution. A grade change requires a new solve.

![Estimated total, hysteresis and eddy-current losses versus sheet thickness](../../rsc/docs/image/motor_workbench_iron_curve.png)

In project JSON, use `laminated`, `lamination` (mm), `loss` (W/kg),
`lossGauge` (mm) and `eddyShare` (%). The solution's `ironLoss` object
contains the breakdown. Its total is already included in `losses.steel`.
Induction and brushed DC circuit studies do not compute loss from sheet thickness.

## First design

1. Start with **BLDC · external rotor**. Its 12 stator slots face 14 magnets.
   **Shape** edits dimensions in mm. Gap radius is measured on the stator.
   Slot width and pole arc are fractions of their respective angular pitches.
   Back iron and pole layer extend away from the gap. On buried rotors an iron
   bridge covers the magnet layer. The remaining central bore must be at least
   1 mm in radius.
2. In **Wire size**, set turns per coil, span in slots, copper fill and magnet temperature.
   Each stator slot holds two coil sides. The winding table lists the outgoing
   and returning sides. A+, B− and similar labels show phase and axial direction.
   Use a slot count divisible by three after cancelling common factors with the
   number of pole pairs. A full electrical pitch of 360° cancels the fundamental.
3. In **Drive**, set the phase current, mechanical speed, bus voltage and
   winding temperature. Six-step drive conducts through two phases for each
   60° interval. The sine drive uses balanced peak phase currents.
   Positive advance moves excitation earlier. **Solve design** refreshes the
   displayed model. Changing the section preserves your operating inputs.
4. In **Assembly** drag to orbit, right-drag to pan and scroll to zoom.
   **Parts** isolates or separates the stator and rotor. For templates, **Coils** shows
   representative end-turn bundles to illustrate winding span. Their paths
   are schematic and do not check winding clearance. Choose **Axial** for
   an end view or **Fit** to recenter. Hover over a slot for its winding
   assignment or see **Results → Slot assignment**.
   The two cube icons at the bottom center switch the projection. The
   left icon selects **Perspective**, where nearby parts appear larger.
   The right selects **Orthographic**, which keeps parallel edges parallel.
   Pair **Orthographic** with **Axial** to compare slot widths and the
   air gap. The active icon is pink. Hover over either icon for help.
   Switching keeps the orbit center, viewing direction and scale at the
   center. The projection stays selected as you change views or open CAD
   geometry in the same session.
5. **Flux density** opens an axial section. Toggle **Section** to extrude
   the planar result along the stack. **Mesh** draws triangle edges in
   place of the flux contours. Choose **Play**, drag the slider or use the
   arrows to advance one saved field position. Hover over the mechanical
   angle for the step size. The chart cursor follows the rotor.
6. **Efficiency map** shows motoring efficiency over speed and peak phase
   current. Grey cells exceed the DC link voltage. Hover for values.
   Torque vs speed selects the highest feasible torque from 21 current levels
   at each speed. The commanded point and duty schedule always use imposed
   current, even if the required voltage exceeds the bus. Check **Results**.
7. **Sweep** runs evenly spaced parameter values without the thermal solve.
   Select a row to apply it and solve. Editing the swept parameter keeps
   the comparison available. Changing another design input clears the
   previous sweep so that its rows cannot be applied or exported by mistake.
   In **File**, select **Project** to
   save editable inputs, **Open** to load a project, **Tables** or **Sweep**
   for CSV, **Solution** for JSON, **Screenshot** for PNG or **Actuator**
   for eligible XML. Type a local path. You can also drop a project JSON
   file onto the window.

![Orthographic assembly view with the projection controls at the bottom center](../../rsc/docs/image/motor_workbench_orthographic.png)

Drag the grip above the bottom chart to resize it. Double-click the grip
to reset its height. **Expand** fills the work area with the chart.
Choose **Restore** or press **Esc** to return. Hover to read individual
values or drag across an electrical waveform to move the rotor.

**Step** solves the current inputs at the selected electrical angle interval.
For example, 1° gives 360 samples per electrical cycle. On a 30-pole BLDC
motor that moves the rotor by 1/15° mechanically. The finest step is 0.5°
electrical (720 samples). New drawing folders start at 1°, and the initial
BLDC example starts at 2°. Saved projects keep their own sample count.

Large models may keep fewer field positions to limit stored magnetic
potentials to 64 MiB. Hover over **Step** to compare saved positions
with solved samples. The waveform contains every solved sample.

![Expanded electrical torque chart with the values at the cursor](../../rsc/docs/image/motor_workbench_chart.png)

![Rayrai flux section with winding results and a position marker](../../rsc/docs/image/motor_workbench_field.png)

### Field display

The desktop starts most linear machines at mesh level 2. Large machines
and nonlinear examples start at level 1. Use **Flux density → Display**
to refine and solve again, change line density or adjust the color range.
The dark lines follow constant axial potential. The display bridges the
air gap by interpolating between the two solved traces. The analytical
gap calculation remains available in the **Air gap** plot.

Smoothing averages gradients only within each material. Disable it for
individual element colors. Probes use the element value in both modes.
Auto range uses the highest area-weighted 97.5th percentile of steel
field across the cycle. The legend marks clipping. Select **Full peak**
to see the entire range. Check the saturation warning before relying
on a linear result near a sharp tip.

### Steel saturation

Open **Edit → Field**. Choose the steel permeability and knee or select
an iron grade under **Materials**. **Nonlinear steel** applies the knee model
at every position and load, including the pure q-axis solve. This costs
more than a linear cycle. With it off, the workbench checks the linear
solution against the knee without limiting flux.

**Results → Steel saturation** reports the maximum flux density and
largest percentage of each lamination area above the knee. Hover for
the cycle average and angle. **Flux density → Above knee** marks affected
steel elements red. Use the **Steel above knee** and **Steel flux density**
charts to see the whole cycle, including positions skipped by playback.
The regional measurements are weighted by triangle area. Check convergence
of the area as well as the peak, especially at sharp corners.

### 3D magnetic field

![Rayrai cutaway showing computed 3D flux and the axial air-gap profile](../../rsc/docs/image/motor_workbench_volume.png)

Under **Edit → Field**, enable **3D magnetic field**, choose an electrical
angle and grid level, then solve. Choose **3D field** above the viewport.
The cutaway shows flux magnitude. **Axial |Bz|** isolates end leakage.
Enable **Slice** and move the layer slider to inspect the field through
the stack and surrounding air. The legend clips at the 99th percentile
of steel magnitude or the axial component in active materials. Probes
and exported values retain the full range. **3D air gap** plots radial
and axial RMS flux density against axial position.

The optional magnetostatic study uses one loaded position, at the nearest
cycle sample. A periodic cylindrical finite-volume system solves a scalar
potential for normal flux balance in radius, angle and height. It uses
the two stack lengths, axial offsets, radial magnetization and winding
currents. Axial currents close through idealized end sheets. The air box
has zero normal flux at the distant boundaries. Grid levels 1–3 refine
the volume independently from the 2D mesh within a 650,000 cell budget.
The solution includes all three field components, the residual and the
percentage of steel volume above the knee. Compare grid levels before
interpreting local peaks.

The volume uses an axially constant section even for imported assemblies.
Skew, detailed end turns and transient eddy currents are excluded. With
nonlinear steel enabled, the volume uses the local secant permeability
from the nonlinear 2D operating point, held fixed along the stack.
Torque, constants and losses still come from the 2D cycle. The separate
3D heat study uses the RaiSim tetrahedral mesher.

For batch work, add `--magnetic-3d 45 --nonlinear` to a field project
or example command. The project keys are `magnetic3D`, `angle3D`,
`grid3D` and `nonlinear`. The solution JSON stores the volume components
in tesla, ordered by axial layer, radial ring and angular sector.
The axial and radial edges are in millimetres. Sector zero starts on +X,
with angle increasing toward +Y.

### Motor constants

Open **Results → Motor constants** or export **Tables** or **Solution**.
The JSON `constants` object uses mechanical rad/s and SI units unless
specified. The table below describes the field models.

| Key | Definition |
| --- | --- |
| kt, ktRms | Mean electromagnetic torque per peak or RMS phase ampere. At zero current, use the projection of no-load EMF onto the commanded current waveform. |
| ktQ | Mean torque divided by mean q-axis current for the selected drive, in N·m/A. Omitted near zero mean Iq. |
| ktQOnly | Mean torque per peak ampere in a sinusoidal solve with Id = 0 and Iq set to the commanded phase peak. At zero current this uses the q-axis projection of no-load EMF. |
| idMean, iqMean | Cycle averages of rotor-frame direct and quadrature current, in A. |
| km | Torque divided by the square root of stator copper loss at the operating winding temperature, in N·m/√W. This excludes rotor excitation and iron loss. |
| km20 | The same torque with winding resistance referenced to 20 °C. The magnet temperature and drive remain unchanged. |
| ke, kePhase | Open-circuit line-to-line or phase RMS voltage per mechanical rad/s. Computed from the linkage derivative, including harmonics, also at standstill. |
| kePeak, keKrpm | Peak line-to-line V per rad/s and RMS line-to-line V per 1000 rpm. |
| kv | Ideal rpm per peak line-to-line volt when EMF is nonzero. |
| inductance, tau | Effective phase secant inductance projected along the drive current in H, and L/R in seconds. Omitted at zero current. |
| terminalR20, terminalR | Line-to-line resistance in Ω at 20 °C and operating temperature for star windings. |
| phaseRms, resistance20, frequency, currentDensity | RMS phase A, phase Ω at 20 °C, electrical Hz and peak A/mm². |

For a balanced star winding, compare Kt and Km at the same winding
temperature and on the same current basis. Let R be resistance between
two terminals in Ω. With 120° six-step conduction, copper loss is
I²R at line current I, so Km = Kt/√R. With balanced sine drive at peak
phase current I, copper loss is 0.75 I²R, so Km = Kt/√(0.75 R).
For Kt per phase RMS ampere, use Km = Kt/√(1.5 R). A peak q-axis current
equals peak phase current for a sinusoidal drive with Id = 0.


Use the **Rotor currents** and **Q-axis torque** charts to compare the driven
and pure q-axis cases. Both subtract open-circuit cogging torque. The
[amplitude-invariant Park transform](https://www.mathworks.com/help/simscape-electrical/ref/pmsm.html)
uses a factor of 2/3 and preserves sinusoidal phase peak amplitude.
The direct axis follows open-circuit flux at rotor zero, or the
maximum-inductance axis for synchronous reluctance machines.
Advance, six-step commutation and saturation can change these ratios.
These ratios describe the operating point. To measure a local slope, compare nearby currents.
Switched reluctance, induction and brushed DC studies omit these quantities.

These quantities depend on the operating point and drive. Reluctance torque
per ampere changes with load. Brushed DC uses armature quantities and
its specified torque constant. The induction circuit reports slip and
power factor. The top-level `kt` used by the actuator export retains the
equivalent DC convention described below.

## Machine models

| Template | Calculation |
| --- | --- |
| BLDC, internal or external | Radial surface magnets, six-step current |
| Surface PMSM | Surface magnets, sinusoidal current |
| Buried arc PMSM | Radial arc magnets under an iron bridge, nonlinear steel by default |
| Synchronous reluctance | Salient iron poles with interpole air and sinusoidal current |
| Wound-field synchronous | Alternating rotor field coils with prescribed ampere-turns and field loss |
| Switched reluctance | 6/4 slots and poles or integer multiples, independent tooth phases with one phase on for 120° per rotor pitch. Advance is the turn-off angle before alignment |
| Cage induction | Balanced per-phase steady-state equivalent circuit with stator and rotor leakage, magnetizing branch and iron-loss resistance. Specify RMS line voltage and rotor quantities referred to the stator |
| Brushed PMDC | Voltage and current limited armature with brush drop, resistance, back EMF and viscous drag |

Induction and brushed DC use circuit studies only. Both report shaft power,
losses and speed curves. Negative induction slip indicates generation.
The efficiency display is defined only for positive motoring input and output.

### Fields and losses

The solver integrates the axial magnetic vector potential on separate rotor
and stator meshes of linear triangles. Angular edges follow slots and poles.
Periodic piecewise-linear traces couple through the analytical Laplace solution
in the circular air gap. Rotor position changes the relative Fourier phases.
The inner bore has a natural boundary, and the far exterior has zero potential.
Steel uses constant relative permeability or a monotone saturation model.
Above the knee the nonlinear model adds `0.25 (B − Bknee)² / μ0` to field
strength, with flux densities in tesla. The solver uses damped Newton iterations.
Replace the default estimates with measured material and cooling data where possible.

The solver checks for repeated sectors in a template's geometry, winding
sources, rotor excitation and applied phase currents. When they match, it
solves one sector and rotates the fields and phase linkages into the other
sectors. Every requested angle contributes to the waveform and loss estimates.
Imported CAD models keep independent field solutions at every angle. The
linear solver reuses equivalent air-gap matrices and reconstructs several
positions together. These optimizations leave the mesh and sample count
unchanged.

Electromagnetic torque comes from the angular derivative of the gap energy.
Cycle average torque subtracts the sampled open-circuit mean, which is zero
over an exact period. Flux linkage uses the same coil weights as current density.
A periodic spectral derivative gives open-circuit EMF. At zero phase
current the reported voltage is the peak line-to-line EMF, independent
of commutation advance. At nonzero current, pulse drive voltage
uses within-sector differences and omits commutation spikes. The map interpolates
torque, induced voltage and stator loss at zero, half and full current at
fixed advance. No field weakening or switching control is optimized.

The stator loss estimate weights each steel element's mass by the squared
magnitude of its flux-density half-range relative to 1 T. Multiplying the
sum by the reference W/kg gives `P50` in watts. For frequency ratio
`r = electrical Hz / 50`, eddy fraction `e = eddyShare / 100` and sheet
ratio `g = lamination / lossGauge`, the model uses
`P_h = P50 × (1 − e) × r` and `P_e = P50 × e × (r × g)²`.
For nonlaminated material the ratio `g` stays at one. The thickness scaling
follows the [classical thin-sheet loss term](https://www.cadfem.net/fileadmin/user_upload/05-cadfem-informs/resource-library/2021_popescu_CADFEM_Techday2_electromagnetic_losses_modelled_in_motorcad.pdf#page=11).
This two-term estimate omits excess loss, minor loops and skin effects.
Check results against measured data at the actual operating frequency,
especially for high pole counts or speeds.

Coil length includes both active
sides and two chord-plus-allowance end turns. Default copper resistivity is
0.01724 Ω·mm²/m at 20 °C with coefficient 0.00393/K. Default magnet remanence changes
by −0.11%/K from 20 °C. These are engineering approximations. The model omits
axial leakage, skew, rotor eddy losses, switching losses, demagnetization history
and structural loads.

### Thermal study

The native RaiSim mesher tetrahedralizes one extruded stator pitch.
The surface subdivision limits the radial error of each straight chord to
5% of the stator build. Material and housing checks account for the chord
geometry when mapping mesh coordinates back to circular radii.
Tetrahedron centroids classify slot composite and steel. Both have anisotropic
conductivity. The slot has 1.5 W/(m·K) transverse conductivity and axial
conductivity defaulting to 385 times the copper fill fraction. Steel defaults to 24 in-plane
and 3 axially. The angular faces are insulated by symmetry. The housing
and end faces convect to ambient. The gap side uses 10 W/(m²·K).
Copper including end-turn loss and stator steel losses distribute over the
respective active volumes. The thermal study starts at ambient and updates
winding resistance from the previous time step. The separate magnetic operating
point uses the specified copper and magnet temperatures.

For a schedule, use **Heat → Add segment** for each row, with duration in
seconds, rpm and fraction of commanded peak current. For example

```text
60, 1500, 0.5
120, 2400, 1
180, 0, 0
```

The temperature plot records average slot, average steel and maximum nodal
temperature. **Temperature** shows the final 3D surface. Drag to rotate. The summary
reports the hottest node over the entire run. Individual end turns, rotor,
shaft and cooling jacket are outside this model.

### Startup and actuator export

At zero advance, positive-torque permanent-magnet designs use a DC equivalent
fitted to cycle torque and copper loss. Six-step equivalent current equals
peak phase current. Sine equivalent current equals √3/2 times phase peak.
The equivalent resistance is twice phase resistance. Torque constant is mean
torque divided by equivalent current. The velocity constant in rad/s/V is
its reciprocal. Rated commanded torque supplies the exported peak limit.
For brushed DC, the model deducts the brush drop from the available bus.

The **Start** plots use a one-quadrant averaged drive with current limiting.
For brushless designs the projected change in flux linkage estimates secant
inductance. Rotor steel and magnet volumes give inertia. Add shaft and reflected
load inertia in kg·cm². Torque and inertia inputs are on the rotor side.
The drive integrates the coupled electrical and mechanical equations with
constant resisting torque and viscous friction from rest. This estimate
excludes individual inverter switches, controller dynamics and core drag.

Save the actuator XML next to your robot description and add an element such as

```xml
<actuator joint="knee" file="actuator.xml"/>
```

The gear ratio only affects the exported actuator. The RaiSim equivalent
captures a torque-speed limit. It omits phase advance, inductance, temperature
evolution and torque ripple.

## Batch studies and checks

```sh
python -B -m examples.motor_workbench --open motor.json
python -B -m examples.motor_workbench --view field --capture field.png
python -B -m examples.motor_workbench --section "Pear pocket" --slots 15 --poles 16
python -B -m examples.motor_workbench --template "Classic shoe" --slots 21 --poles 22 --span 1 --output solution.json
python -B -m examples.motor_workbench --example "Surface PMSM" --output surface.json
python -B -m examples.motor_workbench --solve motor.json --no-heat
python -B -m unittest discover -s examples/motor_workbench/tests -p test_motor_workbench.py
python -B -m examples.motor_workbench.benchmark --cad
python -B -m examples.motor_workbench.benchmark --drawing
python -B -m examples.motor_workbench.benchmark --poles
python -B -m examples.motor_workbench.benchmark --picker
python -B -m examples.motor_workbench.benchmark --sections
python -B -m examples.motor_workbench.benchmark --all
python -B -m examples.motor_workbench.benchmark --rayrai --repetitions 20
```

Use `--section` to preview a profile in Rayrai or override the section of
a parametric project. Use `--template` for a batch section solve with the
default BLDC, or `--example` to load a complete example in batch mode.
Earlier commands that pass a motor example name to `--template` still work.
A JSON project can specify `"section": "Classic shoe"` alongside independent
`slots`, `poles` and `span`. Clear `section` to supply custom profile dimensions.

Pass a saved input project to `--solve`. The batch solution contains raw arrays,
including triangular connectivity, nodal potential in mWb/m, millimetre
coordinates, sampled waveforms and optional thermal surface data. Use the
electromagnetic design inputs to reproduce a run. Increase **Mesh level**
and **Cycle samples** separately and compare the metrics of interest. In
particular, choose a multiple of six from 12 to 720 for the cycle. When
cogging is undersampled, **Results** gives the minimum count needed to
resolve the first harmonic. For 69 slots and 64 poles this is 282 samples.
Use higher counts to check convergence of the amplitude. Peak fields at
sharp corners and cogging torque can remain sensitive
even after mean torque stabilizes. Validate against a dynamometer and
thermocouple data before making design decisions.

The study workflow draws on [Motor-CAD Lab](https://ansyshelp.ansys.com/public/Views/Secured/MotorCAD/v252/en/Motor-CAD_UG/MotorCAD/topics/lab.html)
and [Maxwell field outputs](https://ansyshelp.ansys.com/public/views/secured/electronics/v251/en/subsystems/maxwell/content/maxwell/TransientSolver.htm).
For background on rotor motion and sampling see the
[FEMM sliding-band benchmark](https://www.femm.info/doku/doku.php?id=slidingbandbenchmark).
