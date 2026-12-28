#include <cmath>
#include <memory>

#include "raisim/World.hpp"
#include "rayrai/PhysicsSnapshot.hpp"
#include "rayrai_realtime.hpp"
#include "rayrai_example_compat.hpp"

int main(int argc, char* argv[]) {
  raisim_examples::RealtimeRenderer renderer(argc, argv, 36);
  ExampleApp app;
  if (!app.init("rayrai_example_instancing", 1280, 720)) return -1;

  auto world = std::make_shared<raisim::World>();
  world->addGround();

  // The renderer owns an empty world; physics reaches it only through copied snapshots.
  raisin::PhysicsSnapshotCapture snapshotCapture;
  auto viewer = std::make_shared<raisin::RayraiWindow>(std::make_shared<raisim::World>(), 1280, 720);
  viewer->setRenderQualitySettings(raisin::RayraiWindow::defaultRenderQualitySettings(raisin::RayraiWindow::RenderQualityPreset::Balanced));
  raisim_examples::setRayraiBackgroundColorRgb255(*viewer, {60, 60, 70, 255});
  auto& camera = viewer->getCamera();
  camera.target = {18.94f, 15.44f, 0.15f};
  camera.position = {-0.8f, -4.25f, 2.1f};
  camera.yaw = 44.5f;
  camera.pitch = -15.5f;
  camera.zoom = 45.0f;

  auto instancedBoxes = viewer->addInstancedVisuals("instanced_boxes", raisim::Shape::Box, glm::vec3(0.1f, 0.1f, 0.1f), glm::vec4(1.f, 0.2f, 0.2f, 1.f), glm::vec4(0.2f, 0.2f, 1.f, 1.f));
  instancedBoxes->setDetectable(true);

  const int gridSize = 300;
  const float spacing = 0.12f;
  for (int x = 0; x < gridSize; ++x) {
    for (int y = 0; y < gridSize; ++y) {
      const float weight = gridSize > 1 ? float(x) / float(gridSize - 1) : 0.f;
      instancedBoxes->addInstance(glm::vec3(1.0f + x * spacing, -2.5f + y * spacing, 0.15f), weight);
    }
  }

  renderer.configure(*viewer);
  while (!app.quit) {
    app.processEvents();
    if (app.quit) break;

    world->integrate();
    // CPU-only copy immediately after physics; apply on the thread owning the GL context.
    const auto snapshot = snapshotCapture.capture(*world);
    const double t = snapshot->simTime;

    if (instancedBoxes && instancedBoxes->count() > 0) {
      instancedBoxes->setPosition(0, glm::vec3(1.0f, -2.5f, 0.15f + 0.15f * std::sin(t * 3.0)));
    }

    viewer->applyPhysicsSnapshot(snapshot);

    app.beginFrame();
    renderer.present(app, *viewer);
  }

  viewer.reset();
  app.shutdown();
  return 0;
}
