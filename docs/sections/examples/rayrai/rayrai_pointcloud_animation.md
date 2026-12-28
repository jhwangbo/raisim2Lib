# Rayrai Example: Pointcloud Animation

## Overview

The rings demonstrate per-point color updates and dynamic buffer uploads. Rayrai draws the points over the denoised, path-traced ground so their colors and edges stay sharp.

## Screenshot

![rayrai_pointcloud_animation example](../../../../rsc/docs/image/rayrai_pointcloud_animation.png)

On supported desktops this example uses [path tracing and OIDN](../../rayrai/Examples.md#interactive-rendering).
Pass `--benchmark` to measure frame times or `--raster` to compare the raster view.

## Target

CMake target: `rayrai_pointcloud_animation`.

## Run

Run the build-tree executable:

```bash
./build-examples/examples/rayrai_pointcloud_animation
```

On Windows, run `rayrai_pointcloud_animation.exe` instead.
This example renders in process with rayrai and does not need `rayrai_tcp_viewer`.

## Details

- Builds a synthetic multi-ring point cloud with per-ring colors.
- Updates positions every frame to create an orbiting animation.
- Good for testing point-cloud upload and rendering.
