# Custom visuals, instancing, and scene helpers

The renderer mirrors RaiSim objects automatically; this page covers the
*extra* viewer-only entities you can add — visual primitives, instanced
visuals and dense foliage, custom meshes, point clouds, coordinate frames, and
the per-visual controls for visibility range, material override/overlay, and
shadow casting modes. CoACD mesh approximation is also covered here.

## CoACD mesh approximation visualization

The `rayrai_coacd_mesh_approximation` example
([Rayrai Example: CoACD Mesh Approximation](../examples/rayrai/rayrai_coacd_mesh_approximation.md)) visualizes CoACD
collision-mesh approximation for five YCB meshes. Each row shows the original
triangle mesh next to its CoACD convex parts. Both are RaiSim mesh objects
created with `World::addMesh`, not rayrai visuals: the parts form one object
drawn in a single translucent colour, and rayrai renders them like any other
world object.

```cpp
raisim::CoacdOptions options;
options.threshold = 0.04;
options.maxConvexHull = 12;

// Original mesh (left).
auto* original = world->addMesh(path, /*mass=*/1.0, /*scale=*/3.0, "",
                                raisim::MeshCollisionMode::ORIGINAL_MESH, 1, 0);
original->setPosition(-0.45, 0.0, 0.8);
original->setBodyType(raisim::BodyType::STATIC);

// CoACD convex parts (right), drawn translucent.
auto* coacd = world->addMesh(path, 1.0, 3.0, "",
                             raisim::MeshCollisionMode::CONVEXIFY, 1, 0, options);
coacd->setPosition(0.45, 0.0, 0.8);
coacd->setBodyType(raisim::BodyType::STATIC);
coacd->setAppearance("0.95,0.52,0.24,0.78");
```

## Examples

Rayrai examples are documented in [Examples](./Examples.md). Each example
page includes a short explanation, CMake target, and build-tree usage.

Quick map to selected rayrai targets:

- `rayrai_tcp_viewer`: source-built viewer for `raisim::RaisimServer`
  scenes.
- `rayrai_basic_scene`: minimal ImGui + SDL2 app with a robot on a ground
  plane, showing the standard update loop and the offscreen render texture.
- `rayrai_complete_showcase`: broad in-process scene that combines RGB/depth
  cameras, raw buffer readback, LiDAR visualization, camera frustums, and
  custom visuals.
- `rayrai_rgb_camera` / `rayrai_depth_camera` /
  `rayrai_lidar_pointcloud` / `rayrai_aruco_marker`: robot-attached sensor
  rendering, depth readback, point-cloud visualization, and marker rendering.
- `rayrai_custom_visuals` / `rayrai_instancing_grid` /
  `rayrai_pointcloud_animation`: visual primitives, instancing, and dynamic
  point-cloud streaming.
- `rayrai_pbr_material_grid` / `rayrai_pbr_texture_maps` /
  `rayrai_quality_lighting`: PBR materials, bundled glTF PBR sample assets,
  texture slots, quality presets, and additional-light configurations.
- `rayrai_visual_asset_support`: textured URDF visual assets (ANYmal C and
  YCB objects with OBJ/DAE meshes) whose visual and collision geometry stay
  separate.
- `rayrai_coacd_mesh_approximation`: in-process comparison of source meshes
  and CoACD convex approximation parts generated through `World::addMesh`.
- `rayrai_runtime_scene_editing`: runtime add/remove of RaiSim objects with
  stable ids, snapshots, collision filters, and cloning.
- `rayrai_rolling_spinning_friction` / `rayrai_swept_ccd`: physics-focused
  scenes that visualize rolling/spinning friction and swept CCD.
- `rayrai_forest`: a physics heightmap covered with instanced plants and
  rocks, loaded asynchronously behind a progress overlay; see
  [Rayrai Example: Forest](../examples/rayrai/rayrai_forest.md) and [Dense foliage](#dense-foliage) below.
  [Rayrai Example: Forest From .rscene](../examples/rayrai/rayrai_forest_from_rscene.md) loads the same world
  from its `.rscene` file, which a `RayraiWindow` on that world shows (new in v2.9.0;
  see [.rscene File](../RsceneFile.md)).
- OpenUSD visual meshes can be loaded through `RayraiWindow::addVisualMesh`;
  see [OpenUSD Loading](../OpenUSD.md) for importer scope and runtime layout.

## Custom visuals and instancing

rayrai renders two categories of content:

- **RaiSim objects**: The renderer mirrors the objects already in the world.
- **Custom visuals**: Extra visuals you add explicitly (spheres, boxes, meshes, etc.).

Custom visuals are created through `RayraiWindow` and returned as `Visuals`:

```cpp
auto box = viewer.addVisualBox("marker", 0.1, 0.1, 0.1,
  glm::vec4(0.2f, 0.6f, 1.0f, 1.0f));
box->setPosition(1.0, 0.0, 0.5);
```

The float-per-channel signatures (`addVisualSphere(name, radius, r, g, b, a)`
etc.) still exist for compatibility, but the `glm::vec4` colour overloads
are preferred in new code. `addVisualMesh` similarly accepts a
`glm::dvec3` scale + `glm::vec4` colour overload.

For repeated geometry, use `InstancedVisuals` to reduce draw overhead:

```cpp
auto instanced = viewer.addInstancedVisuals(
  "boxes", raisim::Shape::Box, glm::vec3(0.1f, 0.1f, 0.1f),
  glm::vec4(1.f, 0.2f, 0.2f, 1.f), glm::vec4(0.2f, 0.2f, 1.f, 1.f));
instanced->addInstance(glm::vec3(0.0f, 0.0f, 0.1f), 0.0f);
instanced->addInstance(glm::vec3(0.2f, 0.0f, 0.1f), 1.0f);
```

The last argument is the per-instance colour weight: `0` uses the first
colour, `1` the second, and values in between blend the two.

Quaternions passed as `glm::vec4` are in (w, x, y, z) order: `ori.x` is w
and `ori.w` is z. This applies to the `glm::vec4` overload of
`Visuals::setOrientation`, to `InstancedVisuals::addInstance` and
`InstancedVisuals::setOrientation(id, ori)`, and to
`InstancedVisuals::InstanceSpec::orientation`. The order matches the scalar
`setOrientation(w, x, y, z)` overload and the `getOrientation` getters, so
a value that is read back can be set again unchanged, and
`glm::vec4(1, 0, 0, 0)` is the identity.

::: info Note
In 2.6.1 and earlier, these `glm::vec4` arguments were read as
(x, y, z, w). Code that passed `glm::vec4(0, 0, 0, 1)` as the identity,
or built orientations in x, y, z, w order, must switch to w, x, y, z.
:::

If you want to load meshes once and share them across visuals, use
`raisin::RayraiGlobalAsset` and `addVisualCustomMesh`. A standalone
`RayraiGlobalAsset` imports asynchronously by default: `getMeshes` then
returns an empty list that is filled only by `pollAsyncLoads()` on that same
object, because the renderer polls only its own asset manager. Disable
asynchronous loading on a standalone manager when the meshes are needed
immediately:

```cpp
auto assets = std::make_shared<raisin::RayraiGlobalAsset>();
assets->setAsyncMeshLoadingEnabled(false);  // getMeshes loads before returning
auto meshes = assets->getMeshes("/path/to/model.obj");
auto custom = viewer.addVisualCustomMesh("custom", meshes, glm::vec4(0.9f, 0.9f, 1.0f, 1.0f));
custom->setPosition(0.0, 1.0, 0.5);
```

The shared mesh handle returned by `RayraiGlobalAsset::getMeshes` and the
`raisin::GenMesh*` helpers in `rayrai/helper.hpp` (`GenMeshCube`,
`GenMeshPlane`, `GenMeshSphere`, `GenMeshCylinder`, `GenMeshCapsule`,
`GenMeshHeightmapRaisim`) all use the type alias
`raisin::MeshList = std::shared_ptr<std::vector<std::shared_ptr<OpenGLMesh>>>`.
Prefer `MeshList` over the long nested type in new code.

`Visuals::approximateBounds(center, radius)` and
`InstancedVisuals::approximateBounds(center, radius)` expose the conservative
world-space bounds that the renderer uses for culling, picking, shadow planning,
and camera framing. `approximateRadius()` returns only the radius; the center
can differ from `getPosition()` for offset meshes, generated heightmaps,
articulated links, and deformables. Use `setCustomBounds(localCenter, localRadius)` when a
programmatically deformed visual needs a tighter or more stable bound than its
source mesh provides.

### Cluster LOD for large meshes

Automatic mesh LOD uses **a one-pixel cluster target by default** on eligible
mesh visuals created with `addVisualMesh` or `addVisualCustomMesh`.
When the perspective camera is close enough for the source level, Rayrai
selects detail independently in each visible region and rejects clusters
outside the frustum. When the whole-mesh selector chooses a reduced level,
Rayrai draws that level. Orthographic cameras use projected cluster error
without the perspective distance switch.

```cpp
auto terrain = viewer.addVisualCustomMesh("terrain", meshes, glm::vec4(1.f));
terrain->prepareClusterLod();  // Optional CPU preparation before rendering

// After rendering the camera
const auto stats = terrain->clusterLodStats();
std::cout << stats.triangles << " of " << stats.sourceTriangles << " triangles";
```

The default target is 1 px divided by the automatic LOD bias. Rayrai caps
that target at 1/256 of the projected bounding radius to protect small
silhouettes. Increasing the bias can retain finer detail. An explicit positive
target bypasses both the bias and the cap. `clusterLodPixelError()` returns
the configured target before the camera-dependent cap. A pixel target estimates geometric
error. Shading, alpha testing and silhouettes may change by more than that
amount.

| Setting | Effect on raster color passes |
| --- | --- |
| `setClusterLodPixelError(0.f)` | Disable cluster selection and retain conventional whole-mesh LOD. |
| `setClusterLodPixelError(1.f)` | Force a 1 px target even when a reduced whole-mesh level is available. |
| `resetClusterLodPixelError()` | Clear the explicit setting and follow automatic LOD again. |
| `setAutomaticMeshLodEnabled(false)` | Disable automatic clusters and whole-mesh levels. Explicit cluster targets still apply. |

Passing `false` as the final argument to `addVisualCustomMesh` also disables
automatic LOD. To use only clusters and skip generating a whole-mesh chain,
pass `false` and set an explicit positive pixel target.

![Automatic mesh detail on the robot dog](../../../rsc/docs/image/rayrai/showcase/139_cluster_robot.png)

In 40 standard views at 896 × 896, the default submitted an average of 61,649
of the robot's 173,656 triangles. Conventional LOD retained source detail in
these views. The benchmark used `--compare-lod --motion --prebuild --y-up`.
The [Robot dog](https://sketchfab.com/3d-models/robot-dog-4bcea11f2e394c2aac635ba752030a61)
by [anima_illustration](https://sketchfab.com/anima_illustration) is licensed
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The showcase
adaptation adjusts transforms, winding, normals, colors and metallic finishes.

![The canyon with a one-pixel cluster LOD target](../../../rsc/docs/image/rayrai/showcase/137_mesh_cluster_lod.png)

At the midpoint of `rayrai_mesh_cluster_lod_benchmark`, 33 full-detail clusters
and 131 coarser clusters submit 167,936 of the canyon's 524,288 triangles.
`leafClusters`, `coarseClusters` and `culledNodes` report the two cluster counts
and the number of rejected subtrees for the latest opaque color render.
The triangle counters cover eligible parts of the visual. They are zero when
a reduced whole-mesh level is used. Rayrai can submit an
eligible part at source detail when the selection saves less than 12% of its
triangles. This draw contributes triangles without adding cluster counts.

#### Foliage

![A wind-animated tree with a one-pixel cluster LOD target](../../../rsc/docs/image/rayrai/showcase/138_cluster_foliage.png)

Set up the foliage material and wind as usual before preparing the hierarchy.
Masked, hashed and foliage materials use a separate hierarchy that keeps
disconnected leaves together where possible. Simplification checks projected
area along three axes and restores pieces with excessive coverage loss.
Thin cards and needles can stay at full detail even at a distance. Wind expands
culling bounds and limits simplification. Shadows use full source geometry for
clustered meshes and follow the wind.

In mixed visuals, eligible opaque and cutout parts can use clusters while
blended parts keep their sorted draw path. Keep true translucency blended.
Use alpha masks for textures intended to cut holes in opaque leaves.
Repeated trees combine [instanced cluster selection](#per-instance-mesh-clusters) with foliage LOD and impostors.
The directional foliage baker includes the transformed bounds of each tree
when framing its captures, including offset, rotated and mirrored meshes.

#### Preparation and limits

- Rayrai subdivides eligible indexed triangle meshes with more than 256
  triangles per part. For visuals with multiple parts, Rayrai tests each
  eligible part against the camera frustum before setting up its material.
  Parts with 256 triangles or fewer count as single leaves and retain all
  their triangles when visible. Wind expands the visibility bounds.
  Material overlays, custom depth or stencil state, additional material
  passes, billboards, vertex displacement and borrowed index ranges can
  prevent clustering. The color pass and its depth prepass share the
  selection. Temporal rejection uses it for eligible rigid geometry.
  Sensor depth, segmentation and ray tracing keep their own geometry paths.
- On desktop, Rayrai caches hierarchies for static imported parts with at
  least 4,096 triangles in the `clusters` subdirectory of the mesh
  preprocessing cache. Set `RAYRAI_MESH_PREPROCESS_CACHE_DIR` to change
  the cache root. The key includes vertex and index data, vertex and index
  counts, the solid or foliage policy, and the format and simplifier versions.
  Missing or invalid entries are rebuilt. Smaller parts, custom meshes and
  edited geometry skip this disk cache.
- `visual->prepareClusterLod()` prepares eligible parts with the visual's material
  overrides and returns their count. `mesh->prepareClusterLod()` uses the
  mesh's own material. Both require exclusive access and no GL context.
  Call this during loading to avoid the synchronous cache read or build
  and write on the first eligible draw. Vertex and index updates invalidate it. Edited meshes skip
  implicit cluster builds to avoid rebuilding every frame. After editing, set
  a positive target to use clusters explicitly. Stale whole-mesh levels are
  ignored. After CPU-side edits, turn automatic LOD off and back on to rebuild
  those levels. A GPU-only vertex upload needs matching CPU geometry before
  new levels can be built.
- The CPU selects clusters and orders them front to back. A sideways camera
  move can reuse a selection if the entire part stays in view and the
  viewport, error target, wind bounds, linear transform and clip-space
  depth scale are unchanged. The GPU reuses the original vertex buffer and
  lazily allocates an index buffer per hierarchy. Solid and foliage draws
  of a shared mesh can require both hierarchies. The buffers stay resident
  when clustering is disabled. Use `mesh->gpuGeometryBytes()` to measure
  geometry memory. All geometry must fit in memory.

### Bulk instances and instanced LOD

`InstancedVisuals::addInstances` appends a span of `InstanceSpec` records
(`position`, `orientation`, `scale`, `colorWeight`) and marks the batch
for upload once, which is much cheaper than thousands of `addInstance` calls.
`reserveInstances` preallocates storage. The scale given to `addInstance`
or `InstanceSpec` is multiplied by the batch's base size, while
`setScale(id, s)` and `getScale(id)` use the final per-instance scale.

```cpp
auto pines = viewer.addInstancedVisuals(
  "pines", raisim::Shape::Mesh, glm::vec3(1.0f), glm::vec4(1.0f),
  glm::vec4(0.85f, 0.92f, 0.75f, 1.0f), "/path/pine.glb");
std::vector<raisin::InstancedVisuals::InstanceSpec> specs;
for (const auto& p : placements) {
  raisin::InstancedVisuals::InstanceSpec s;
  s.position = p.position;
  // Yaw about +z, in (w, x, y, z) order.
  s.orientation = glm::vec4(std::cos(0.5f * p.yaw), 0.0f, 0.0f,
                            std::sin(0.5f * p.yaw));
  s.scale = glm::vec3(p.scale);  // relative to the base size
  s.colorWeight = p.shade;        // 0 = first colour, 1 = second
  specs.push_back(s);
}
pines->reserveInstances(specs.size());
pines->addInstances(specs);
```

Draws can be thinned without changing the authored instances:

- `setMaxRenderedInstances(n)` draws at most `n` instances; `0` (the
  default) draws all of them.
- `setRenderedInstanceStride(k)` draws every `k`-th instance (default 1).
- `setProjectedLodPolicy(enabled, minProjectedRadiusPixels = 2, maxStride = 8)` raises the stride when instances project below the given
  radius. It is off by default, and the explicit stride stays a lower bound.
- Automatic mesh LOD (`setAutomaticMeshLodEnabled`, on by default, or the
  `automaticMeshLodEnabled` argument of `addInstancedVisuals`) generates
  simplified meshes for triangle-mesh batches (cached for file-backed ones)
  and picks a level from the projected size when drawing.
- `setDoubleBufferedInstanceUploads(true)` helps when full instance-buffer
  rebuilds are frequent, and `setSortTransparentInstances(true)` sorts
  transparent instances back to front (it reorders and uploads them again only
  when the camera changes their order). Both are off by default.

With asynchronous mesh loading (the default, see [Capture, diagnostics, and headless rendering](./Capture.md)) and automatic
mesh LOD enabled, a batch created while its mesh file is still importing prepares
its LOD chain on a worker thread. Batches using the same imported meshes and LOD
policy in the same asset store can share that work and the uploaded chain.
`pollAsyncMeshLoads` uploads at most one submesh per batch it polls, so a shared
chain can advance more than once per call. Each `update()` or external-camera render
uploads as many submeshes as fit in its loading time (see [Capture, diagnostics, and headless rendering](./Capture.md)).
The batch starts drawing after its chain is ready. `hasPendingAsyncMeshPreparation()` reports this
state, `RayraiWindow::pendingAsyncMeshLoadCount()` includes these jobs, and
every `update()`, external-camera render, or `pollAsyncMeshLoads` call
advances them. `InstancedVisuals::pollAsyncMeshPreparation(deadline)` uploads
until a `std::chrono::steady_clock` deadline passes.

#### Per-instance mesh clusters

The default settings in `rayrai_forest` select visible regions of trees
and rocks for each instance. Dense grass uses the prepared LOD chain
per plant and keeps the GPU visibility filter. Rebuild the viewer and
Rayrai together when upgrading an existing build.

![Instanced trees and rocks in the forest example](../../../rsc/docs/image/rayrai/showcase/140_instanced_forest.png)

Instances share the mesh hierarchy and vertex buffer. The CPU selects
visible regions for each transform and includes wind motion in the bounds.
On source meshes the automatic one-pixel target is capped at 1/256 of the
projected radius. Instances without grass or foliage wind settings also
have a 0.25 px cap to preserve close surface detail. On reduced levels
selected by the individual foliage LOD path,
Rayrai culls offscreen index ranges without simplifying the mesh again.
Compatible ranges share draw calls. GPUs with multi-draw indirect and base
instance support can submit many ranges in one call.

```cpp
pines->prepareClusterLod();          // Optional, after loading with exclusive mesh access
pines->setClusterLodPixelError(0.f); // Keep whole-mesh LOD only
pines->resetClusterLodPixelError();  // Restore the automatic policy
```

The default threshold is 4,096 triangles per part. With 256 or more
authored instances it rises to 16,384 triangles. An explicit positive
target accepts parts above 256 triangles and bypasses the automatic
error cap. The batch still selects its whole-mesh level first. Disabling
automatic mesh LOD also disables the default cluster policy. A positive
override can still select clusters on source geometry.

For foliage in a perspective view, the default also adjusts which
prepared levels the renderer can use. The candidate count includes the
instance cap and stride. These adjustments require automatic mesh LOD
and a compatible foliage chain. Use `setClusterLodPixelError(0.f)` to
disable them together with cluster selection.

**Dense plants.** Rayrai can choose a prepared mesh for each plant in
eligible single-part batches with 128 to 16,383 source triangles and at
least 1,024 candidates. Distance changes the thresholds continuously,
including when the batch would otherwise switch to a coarser level.
The renderer computes thresholds once per level and selects the
eligible mesh with the fewest triangles for each plant.

| Projected batch scale | Maximum projected error | Area budget |
| --- | --- | --- |
| Camera inside the batch bounds | 0.25 px | 112 |
| Conservative projected radius at most 40 px | 0.40 px | 264 |

The interpolation weight is the ratio of 40 px to the conservative
projected radius, clamped to the range from 0 to 1. For a plant of
diameter `d` pixels, the estimated error must fit both the pixel limit
and `area budget / (d × d)`. The first prepared level gradually switches
from the area test to an independent 0.25 px limit as the weight
approaches 1. Tighter user settings still apply.

The minimum relative error estimate is 0.2%. Rayrai considers levels
with a measured error up to 1%. Levels 4 through 6 may reach 2% if
they have fewer triangles than level 3. If no measurement qualifies,
the batch mesh stays in use. If measured levels exceed the screen
budget, the plant can return to source detail. Projected wind over half
a pixel prevents selecting fewer triangles than the batch mesh.

**Sparse plants.** For up to 16 candidates, the initial automatic
color budget is the source triangle count times the candidate count
divided by 134,217,728, clamped to 0.04–1 px. For sources of at least
16,384 triangles that support individual part selection, Rayrai uses
each visible part’s projected diameter. A single plant uses the initial budget regardless of
diameter. For individual parts the multiplier is the diameter divided by 112 px, clamped to
0.4–2.5. This helps distant branches keep their shape even when a
nearby plant is off screen. The adjusted budget cannot exceed 1 px or
drop by more than 0.1 px from the initial value. The limit blends back
toward the requested budget as the count increases from 16 to 32.
A few detailed trees can take longer to draw than with conventional LOD.

**Large foliage meshes.** For batches with at least 16,384 source
triangles and corresponding parts at each level, a part reduced to 1%
of its original triangle count or less can lose needles even with small
measured errors. For positive errors up to 1%, Rayrai applies the cluster
pixel target to such levels, relaxing the extra limit with the cost of
the nearest finer level. Repeated levels are skipped when estimating
that cost.

An explicit positive `setFoliageMeshLodPixelError()` setting or a valid
`RAYRAI_FOLIAGE_LOD_PIXEL_ERROR` overrides the automatic sparse and
large-mesh adjustments. The separate shadow and sensor policies remain
in effect. Authored capture geometry keeps its own selection path.

When `opaqueDepthPrepass` is enabled, a compatible foliage batch with
at least 1,024 candidate instances and 1,024 source triangles can
trigger the prepass even in a scene with few solid draws. This applies
to both whole-mesh LOD and clustered rendering and respects custom
depth and stencil states.

Large ordinary batches with 4,096 or more candidates after stride keep
their existing GPU culling path. Edited geometry, borrowed mesh ranges,
transparent batches and impostors keep their existing draw paths. Shadow
and sensor passes retain their own policies.

`prepareClusterLod()` returns the number of eligible source parts prepared.
After a color draw, `clusterLodStats().sourceTriangles` and `.triangles`
count the geometry tested and selected across instances, including reduced
foliage levels. Both counters exclude parts outside the cluster selector,
including plants that only switch between prepared meshes. The
`rayrai_instanced_forest_benchmark` executable also measures primitives
generated across a complete frame.

### Meshes prepared off the render thread

`OpenGLMesh::createCpuGeometry(vertices, indices, textures, baseColor)`
builds a mesh without any OpenGL call and computes missing tangents, so it can
run on a worker thread. Call `uploadPreparedGeometry()` later on the thread
that owns the GL context, then add the mesh to a `MeshList` for
`addVisualCustomMesh` or `addInstancedVisuals`.

`uploadPreparedGeometry()` (with its default `compactIndices = true`),
`OpenGLMesh::createWithCompactIndices`, and generated foliage LODs store
16-bit indices for triangle meshes whose largest index is below 65535 (0xFFFF
is reserved for primitive restart). Asynchronous file imports keep 32-bit
indices. Code that draws an `OpenGLMesh` VAO directly must use
`indexElementBytes()` (2 or 4) to choose `GL_UNSIGNED_SHORT` or
`GL_UNSIGNED_INT`.

## Dense foliage

An instanced mesh visual is treated as foliage when one of its materials is
not opaque (masked, hashed, or blended) or has a `FoliageType`, or when its
mesh path contains one of the words `foliage`, `grass`, `leaf`,
`leaves`, `bush`, `shrub`, `plant`, `flower`, `fern`, `pine`,
`sapling`, `twig`, or `vegetation`. The path test is a case-insensitive
substring match on the full path; batches created from a `MeshList` are
classified by their materials only. With asynchronous loading only the path is
known when the batch is created, so set the policies below explicitly when the
path does not identify the asset. [Foliage and forest rendering](./Foliage.md) covers dense vegetation in
more depth.

For foliage batches rayrai:

- enables shadow-only instance LOD, hierarchical cluster culling, and distant
  impostors when the batch is created;
- builds a seven-level LOD chain and selects levels from the projected
  simplification error, separately for the camera and for shadow maps, and
  culls instances individually in large batches;
- merges compatible opaque and alpha-masked batches that share a mesh, material,
  and wind settings, across visuals. Materials with custom depth or stencil
  state, a render priority, a non-default blend mode, billboarding, fixed size,
  or heightmap displacement are drawn separately;
- casts shadows like any other instanced visual. In 2.6.1 and earlier, foliage
  and grass batches turned shadow casting off automatically; call
  `setCastsShadows(false)` to keep that behaviour, for example for dense grass.

The policies can also be set explicitly:

- `setShadowFoliageLodPolicy(enabled, minProjectedRadiusPixels = 2.5, maxStride = 16, maxShadowDistance = 0)` thins instances in shadow passes
  only. A positive `maxShadowDistance` leaves the batch out of shadow maps
  when it is farther away than that.
- `setFoliageImpostorPolicy(enabled, maxProjectedRadiusPixels = 1.15, minInstanceCount = 1024)` draws camera-facing quads for batches whose source
  mesh projects below the radius.
- `setHierarchicalFoliageClustersPolicy(enabled, leafTargetInstances = 32, minInstanceCount = 256, minRejectionRatio = 0.08)` culls groups of instances
  against the view and shadow frusta.
- `configureFoliageWind(rootHeight, tipHeight, windStrength, stiffness = 0.5, flutterWeight = 0.15)` adds wind bending to the batch and also enables
  impostors, shadow LOD, and clusters. Call `setFoliageImpostorPolicy(false)`
  afterwards to keep impostors off.
- `configureGrassPatch(...)` marks the batch as a grass patch with a draw
  budget, fade distances, and wind response, and enables projected LOD, shadow
  LOD, and clusters. Instances are still authored with `addInstance` or
  `addInstances`.

`RAYRAI_FOLIAGE_LOD_PIXEL_ERROR` (default `2.25`, valid range `(0, 8]`)
sets the projected error budget in pixels for camera LODs, and
`RAYRAI_FOLIAGE_SHADOW_LOD_PIXEL_ERROR` (default `2.5`; it follows the
camera value when only that one is set) the budget for shadow maps. Invalid
values fall back to `2.25`. Both are read once per process.

GPU instance culling and indirect multi-draws need OpenGL 4.3. On older
contexts, such as OpenGL 4.1 on macOS, rayrai uses its CPU paths and prints a
one-time fallback warning. Hierarchical cluster culling always runs on the CPU.

Batches below the GPU-culling size (4096 instances) skip the instances whose
bounds lie outside a pass: the camera's view, in the colour and the transparent
pass alike, or for a shadow cascade the volume its casters must reach. After a
camera's opaque depth prepass, such batches (apart from foliage the renderer
collects into shared draws) also test each remaining instance's box against that
depth on the GPU, and the colour and transparent passes draw only the instances
that can show (OpenGL 4.3). Both keep the instances' order, back to front for a
sorted batch, and give the same image. For comparisons,
`RAYRAI_DEBUG_DISABLE_INSTANCE_BOUNDS_CULLING` turns both off and
`RAYRAI_DEBUG_DISABLE_INSTANCE_OCCLUSION` the depth test alone.

The per-batch diagnostics `shadowFoliageLodDiagnostics()`,
`foliageImpostorDiagnostics()`, and `hierarchicalFoliageClusterDiagnostics()`
and `RayraiWindow::foliageRenderDiagnostics()` describe the last rendered
frame; `grassPatchDiagnostics()` reports the settings passed to
`configureGrassPatch`. See [Capture, diagnostics, and headless rendering](./Capture.md). The wind clock can follow
simulation time with `viewer.setFoliageWindTimeSeconds(t)`; the global wind
field is described in [Weather and atmospherics](./Weather.md).

## Detectability and capture render passes

`VisualCategory` is a render-filter category for user-created visuals, not a
physics or collision concept. `Visuals`, `InstancedVisuals`, `PointCloud`,
and helpers built on top of `Visuals` default to
`VisualCategory::NotDetectable`. The normal interactive viewer still draws
non-detectable objects, which is intentional: debug axes, camera frustums,
selection helpers, labels, temporary probes, and other viewer-only geometry can
be visible to a human operator without contaminating external-camera or
generated capture images.

External camera scene-color renders filter custom visualization objects by this
category. When a pass requests detectable-only visualization objects,
`Visuals` and `InstancedVisuals` are included only after
`setDetectable(true)` or
`setCategory(VisualCategory::Detectable)`. Point clouds follow the same rule
in passes that request detectable-only point clouds. Reflection-probe captures
and supersampled documentation captures use the same external-camera machinery,
so custom helper geometry that should appear there must also be marked
detectable.

The RaiSim `RGBCamera` and `DepthCamera` overloads intentionally disable
rayrai custom visualization objects, point clouds, and coordinate frames,
regardless of detectability. Use detectability for external-camera/capture paths where
`RenderOverrides::drawVisualizationObjects` or
`RenderOverrides::drawPointClouds` is enabled.

Detectability does not create a RaiSim object, collision shape, dynamics body,
semantic label, or material id. RaiSim world objects are controlled by their
own wrappers and render-pass visibility rules; `VisualCategory` only applies
to rayrai-created visualization objects and point clouds.

Use this rule of thumb:

- call `setDetectable(true)` for custom props, targets, imported meshes, or
  point clouds that should appear in external camera, reflection-probe,
  or documentation captures;
- leave debug-only helpers non-detectable so they remain visible in the viewer
  but are skipped by detectable-only capture passes;
- use `RenderOverrides::drawVisualizationObjects` and
  `RenderOverrides::drawPointClouds` to enable those object families in an
  external render, but remember that those toggles still respect detectability
  filtering for custom visuals and point clouds.

```cpp
auto target = viewer.addVisualSphere("camera_target", 0.08,
                                     glm::vec4(1.0f, 0.2f, 0.1f, 1.0f));
target->setDetectable(true);   // Included in external-camera captures.

auto axisHelper = viewer.addVisualBox("debug_axis",
                                      0.02, 0.02, 1.0,
                                      glm::vec4(0.1f, 0.8f, 1.0f, 1.0f));
axisHelper->setDetectable(false); // Viewer helper; skipped by captures.
```

## Visual shadow casting, visibility range, and material overrides

`raisin::Visuals` exposes per-visual controls that go beyond position/colour
and are useful for authoring polished scenes:

- `setShadowCastingMode` (`ShadowCastingMode::Off` / `On` /
  `DoubleSided` / `ShadowsOnly`) — `ShadowsOnly` is useful for invisible
  proxy meshes that cast shadows for off-screen geometry; `DoubleSided` is
  intended for thin foliage cards.
- `setColorPassVisible(false)` — hide a visual from color rendering without
  changing the rest of its state. This is lower-level than `ShadowsOnly` and
  is used internally for TCP mesh-batch proxy visuals.
- `setVisibilityRange(begin, end, beginMargin, endMargin, VisibilityRangeFadeMode)` — draw the visual only while the camera's
  distance to its bounds center lies between `begin` and `end` (`0`
  disables that side). With `Self` the visual fades over
  `threshold ± margin`, a window centered on each threshold; `Disabled`
  (the default) cuts off hard. `Dependencies` is reserved and currently
  behaves like `Disabled`.
- `setMaterialOverride(material)` — replace all materials on this visual.
- `setMaterialRemap(sourceName, material)` — remap a specific imported
  material slot by name without touching the rest.
- `setMaterialOverlay(material)` — additional draw pass on top of the base
  material (selection outlines, x-ray decals, ghost previews).
- `setTwoSided` / `setFlatShading` / `setUseMeshColor` — quick toggles
  for inspection visuals. With `setUseMeshColor(true)` the alpha of the
  visual's `setColor` value still scales the mesh colour, so lowering it
  makes a textured mesh translucent.
- `setCategory` / `setDetectable` — assign the `VisualCategory` used by
  detectable-only external-camera, reflection-probe, documentation-capture, and
  point-cloud render filters. It is render metadata only, not physics or
  collision state.
- `setPbrEnvironment(pbrEnvironment)` / `setPbrEnvironment(envMap, brdfLut, strength)` / `setPbrEnvironment(envMap, irradianceMap, prefilteredMap, brdfLut, strength, boxProjection, probePosition, boxMin, boxMax)` — attach an HDR environment to a single visual when global IBL is
  not appropriate; see [Lighting, shadows, and HDR/IBL](./Lighting.md).
- `setTransparency`, `setTransparentSortOffset`,
  `setTransparentSortUsesBoundsCenter` — fine control of transparent draw
  order without enabling full OIT.
- `setAutomaticMeshLodEnabled` / `setAutomaticMeshLodBias` — generated LOD
  selection for imported meshes.
- `setCustomBounds(localCenter, localRadius)` — override the bounds used by
  frustum culling and shadow planning for skinned or programmatically-deformed
  meshes.

`raisin::InstancedVisuals` mirrors a subset of these (`setCastsShadows`,
`setUseMeshColor`, `setCategory` / `setDetectable`); its draw-cost
controls are described in [Bulk instances and instanced LOD](#bulk-instances-and-instanced-lod) above. Instanced
shadow casting is a plain on/off switch that defaults to on, foliage included;
there is no `ShadowCastingMode`, visibility range, or material override per
batch. For mesh instances, `setUseMeshColor(true)` preserves mesh-authored
base colors or texture colors instead of forcing the per-instance blend colors.

```cpp
// Two LODs of the same prop: high-detail near, low-poly far.
auto highLod = viewer.addVisualMesh("crate_hi", "/path/crate_hi.glb",
                                    glm::dvec3(1.0), glm::vec4(1.0f));
auto lowLod  = viewer.addVisualMesh("crate_lo", "/path/crate_lo.glb",
                                    glm::dvec3(1.0), glm::vec4(1.0f));

// High detail up to 10 m; it fades out between 9 m and 11 m.
highLod->setVisibilityRange(/*begin=*/0.0f, /*end=*/10.0f,
                            /*beginMargin=*/0.0f, /*endMargin=*/1.0f,
                            raisin::Visuals::VisibilityRangeFadeMode::Self);
// Low detail from 10 m (fading in between 9 m and 11 m) out to 80 m.
lowLod->setVisibilityRange(/*begin=*/10.0f, /*end=*/80.0f,
                           /*beginMargin=*/1.0f, /*endMargin=*/0.0f,
                           raisin::Visuals::VisibilityRangeFadeMode::Self);

// Stand-in proxy that casts shadows but never draws colour.
auto proxy = viewer.addVisualBox("offscreen_shadow_proxy",
                                 2.0, 2.0, 3.0, glm::vec4(0.0f));
proxy->setPosition(8.0, 0.0, 1.5);
proxy->setShadowCastingMode(raisin::Visuals::ShadowCastingMode::ShadowsOnly);

// Material override for inspection, plus an outline overlay for selection.
auto ghost = raisin::Material::unlitColor("inspect",
              glm::vec4(0.0f, 0.85f, 0.95f, 0.55f));
auto outline = raisin::Material::unlitColor("outline",
              glm::vec4(1.0f, 1.0f, 1.0f, 1.0f));
auto inspect = viewer.addVisualMesh("inspect_target", "/path/asset.glb",
                                    glm::dvec3(1.0), glm::vec4(1.0f));
inspect->setMaterialOverride(ghost);
inspect->setMaterialOverlay(outline);

// Remap a single material slot on a multi-material imported asset. Thin
// glass is see-through by transmission, so its alpha stays at one; see
// the glass section of the Materials page.
auto tinted = raisin::Material::glass("tinted_glass");  // thin pane
tinted.baseColorFactor = glm::vec4(0.1f, 0.4f, 0.8f, 1.0f);  // pane tint
inspect->setMaterialRemap(/*sourceName=*/"GlassPanes", tinted);
```

## Point clouds and coordinate frames

Point clouds and coordinate frames are lightweight debug aids:

```cpp
auto cloud = viewer.addPointCloud("scan");
auto frame = viewer.addCoordinateFrame("robot_frame");
```

These objects are rendered alongside the world and can be updated every frame.
Call `updatePointBuffer()` after changing point cloud data.

```cpp
cloud->positions = {glm::vec3(0, 0, 1), glm::vec3(0.2f, 0.1f, 1.1f)};
cloud->colors = {glm::vec4(0, 1, 0, 1), glm::vec4(1, 0, 0, 1)};
cloud->updatePointBuffer();
```

## Per-visual and per-light gallery

Each additional light exposes optional projector cookies, colour temperature,
distance fade for both lighting and shadows, and a per-light shadow toggle.
The renderer also supports *negative* lights that subtract instead of add —
useful for darkening or tinting a region, or carving artistic dark spots — and
arbitrary projector textures (gobos) that mask a spotlight's contribution.
See [Lighting, shadows, and HDR/IBL](./Lighting.md) for the full `AdditionalLight` API; this gallery
focuses on the per-visual treatment side.

The visibility-range / material override / shadow-casting-mode controls on
`Visuals` give per-visual treatment for the same authored mesh: a high-LOD
near visual fades into a low-LOD far one, an override material swaps the look
for inspection, and shadows-only proxies cast occlusion for off-screen
geometry without rendering colour.

```cpp
// Coloured spotlight with a temperature-driven warm tint and gobo cookie.
raisin::RayraiWindow::AdditionalLight gobo;
gobo.type = raisin::LightType::SPOT;
gobo.position = glm::vec3(1.5f, -1.5f, 3.0f);
gobo.direction = glm::normalize(glm::vec3(-1.0f, 1.0f, -1.5f));
gobo.diffuse = glm::vec3(1.6f);
gobo.spotInnerCos = std::cos(glm::radians(12.0f));
gobo.spotOuterCos = std::cos(glm::radians(28.0f));
gobo.temperatureEnabled = true;
gobo.temperatureKelvin = 3200.0f;        // warm tungsten
gobo.projectorMap = goboTextureId;       // RGBA8 cookie
gobo.projectorStrength = 1.0f;
gobo.distanceFadeEnabled = true;
gobo.distanceFadeBegin = 12.0f;   // camera 12-16 m away: light fades out
gobo.distanceFadeLength = 4.0f;
gobo.distanceFadeShadow = 10.0f;  // camera 10-14 m away: shadow fades out
gobo.castsShadows = true;
viewer.addAdditionalLight(gobo);

// A subtractive (negative) light that darkens a region; it removes more
// blue than red, so the region also turns warmer.
raisin::RayraiWindow::AdditionalLight dark;
dark.type = raisin::LightType::POINT;
dark.position = glm::vec3(-2.0f, 0.0f, 1.8f);
dark.diffuse = glm::vec3(0.10f, 0.16f, 0.32f);
dark.negative = true;
dark.constant = 1.0f; dark.linear = 0.5f; dark.quadratic = 0.20f;
viewer.addAdditionalLight(dark);
```

<table>
<thead>
<tr>
<th>Light colour temperature + distance fade</th>
<th>Negative lights</th>
</tr>
</thead>
<tbody>
<tr>
<td>

![Multiple lights at different colour temperatures](../../../rsc/docs/image/rayrai/showcase/122_light_temperature_distance_fade.png)

</td>
<td>

![Subtractive negative lights](../../../rsc/docs/image/rayrai/showcase/120_light_negative.png)

</td>
</tr>
<tr>
<td>Spotlight projectors (gobos)</td>
<td>Shadow casting modes</td>
</tr>
<tr>
<td>

![Spotlight cookie projector textures](../../../rsc/docs/image/rayrai/showcase/96_light_projectors.png)

</td>
<td>

![Off / On / DoubleSided / ShadowsOnly compared](../../../rsc/docs/image/rayrai/showcase/127_visual_shadow_casting_modes.png)

</td>
</tr>
<tr>
<td>Visibility range</td>
<td>Material override / overlay</td>
</tr>
<tr>
<td>

![Visuals fading at near and far range](../../../rsc/docs/image/rayrai/showcase/124_visual_visibility_range.png)

</td>
<td>

![Material override and material overlay on a single visual](../../../rsc/docs/image/rayrai/showcase/125_visual_material_override_overlay.png)

</td>
</tr>
</tbody>
</table>
