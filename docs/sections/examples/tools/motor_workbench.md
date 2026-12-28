# Motor Workbench

Use **Run on web** to explore a brushless motor with an external rotor. The
workbench opens with a solved machine. Drag to orbit it, then choose **Axial**
and **Orthographic** for a cross-section.

![External rotor and wound stator in the Rayrai Motor Workbench](../../../../rsc/docs/image/motor_workbench.png)

On a phone, tap **Design** to edit the motor and **View motor** to return.
Use the view menu beside **Design** to select **Flux density**. In landscape,
tap **Chart** to see the plot when it no longer fits below the motor.

## Run the SDK example

From the raisim2Lib root, install the Python dependencies and open the same
workbench in a native Rayrai window. The first run compiles the interface.
See the [desktop prerequisites](../../MotorWorkbench.md#launch-on-desktop).

```sh
python -m pip install -r examples/motor_workbench/requirements.txt
python -B -m examples.motor_workbench
```

## Compare windings and torque

1. In **Edit → Shape**, select 12 stator slots. Compare 10 and 14 poles in the
   table. Hover over the winding factor and symmetry headings for definitions.
2. Choose **Solve design** after each change. Open **Flux density** and move
   the angle slider to follow the field through a cycle.
3. Select **Torque** below the model and expand the graph. The cogging curve
   shows the torque with no phase current. The loaded curve also includes the
   winding excitation. Reduce the electrical angle step to check narrow peaks.
4. In **Results**, compare the mean torque and motor constant at the same
   current and winding temperature. Enable **Nonlinear steel** under
   **Edit → Field** to check saturation.

The [Motor Workbench guide](../../MotorWorkbench.md) covers CAD folders,
wire placement, materials, losses, exports and running the desktop tool.
For stresses and displacements in a mechanical part, use
[FEM Workbench](../rayrai/rayrai_fem_workbench.md).
