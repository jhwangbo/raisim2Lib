# Rayrai Example: Quality Lighting and FXAA

## Overview

A moving amber panel lights three objects and a plaster wall. Follow its
reflection on the floor and look for the indirect light on the wall.
The path tracer uses 14 samples per pixel and up to three bounces.

## Screenshot

![A moving amber panel lights a red cube, a blue sphere and a green cylinder beside a plaster wall](../../../../rsc/docs/image/rayrai_quality_lighting.png)

Pass `--direct` to limit the path tracer to one bounce. In raster mode the same option disables runtime irradiance.

On supported desktops this example uses [path tracing and OIDN](../../rayrai/Examples.md#interactive-rendering).
Pass `--benchmark` to measure frame times or `--raster` to compare the raster view.

## Target

CMake target: `rayrai_quality_lighting`.

## Run

Run the build-tree executable:

```bash
./build-examples/examples/rayrai_quality_lighting
```

On Windows, run `rayrai_quality_lighting.exe` instead.
This example renders in process with rayrai and does not need `rayrai_tcp_viewer`.

## Raster comparison

With `--raster`, the Ultra preset uses FXAA, planar ground reflections,
depth of field and shadow maps. Both modes share the point light, spotlight
and area light. The path tracer computes reflections and shadows from the
scene geometry and disables FXAA.
